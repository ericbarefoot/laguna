"""Finds the gantry's home and limit switches by driving into them slowly.

Homing moves an axis toward its home switch, asks the controller over and over
whether the switch has triggered, and makes that position 0. Because this is done
in software, the zero is only as exact as the time between two readings. At the
default 10 mm/s that is around 1 mm. The switches are not wired to inputs that the
controller's own position capture can use.

Warning:
    Homing ignores fences, because positions mean nothing before it. +Z is up, and Z
    homes by driving down. Before you start, check by eye that the path of every axis
    is clear, including below the instruments.

    Start it from `GantryController.home()`, which respects `safe_mode` and halts.
    Brakes stay released afterwards.
"""

from __future__ import annotations

import time
import logging
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Iterator, Optional

from .commands import (
    MMCCommands, Axis, IOMap, X_AXIS, Y_AXIS, Z_AXIS, THETA_AXIS,
    _sleep_checking_halt, poll_until_move_finished, predicted_move_s,
)
from .connection import SnapMotionError
from .halt import MotionGuard, MotionHalted

logger = logging.getLogger(__name__)

#: Seconds to wait after commanding a brake release before moving the axis.
#: Matches the 0.5 s the old status-readback loop waited at most.
BRAKE_RELEASE_SETTLE_S = 0.5


@dataclass
class AxisHomingConfig:
    """Home switch of one axis.

    Attributes:
        input_index: Digital input that the switch is wired to.
        trip_on_high: True if the input reads high when the switch is triggered. The
            switches on this machine read low, and `GantryController.from_config()`
            defaults to False accordingly.
        homing_direction: -1 if the switch is at the negative end, or 1 if it is at
            the positive end. For Z, -1 is down.
        max_travel_mm: Full travel of the axis, in mm. Decides how long to search.
    """
    input_index: int                    # INB index of this axis's home/limit switch
    trip_on_high: bool = True           # True = switch reads HIGH when triggered; False = LOW
    homing_direction: float = -1.0      # -1 = jog toward negative limit (usual); +1 if inverted
    # Longest distance the switch search could have to cover, mm — the
    # axis's full throw. Sets the search timeout (see
    # HomingConfig.search_timeout_s); None falls back to
    # HomingConfig.default_timeout_s.
    max_travel_mm: Optional[float] = None


@dataclass
class HomingConfig:
    """Settings for homing.

    Attributes:
        homing_speed: Speed of the search, in mm/s. Faster is less exact.
        standoff_distance: How far from the switch to come to rest, in mm.
        poll_interval_s: Seconds between readings of the switch.
        switch_read_timeout_s: Seconds to wait for one reading. The axis moves
            unwatched while waiting, so this is short.
        timeout_margin: Factor on the time needed to cover the axis's full travel.
        timeout_slack_s: Seconds added to that.
        default_timeout_s: Seconds to search if the axis's travel is not known.
        backoff_timeout_s: Seconds allowed for stopping and for short moves.
        home_order: The axes to home, in order. By default Z goes first, which drives it
            down, and then X and Y move with Z near its lower end.
        axis_configs: Home switch of each axis. Needed for every axis being homed.
    """
    homing_speed: float = 10.0          # mm/s — slow enough to stop cleanly
    standoff_distance: float = 5.0      # mm to back off after zeroing
    poll_interval_s: float = 0.05       # 50 ms between switch polls
    # Reply timeout for each switch read during a search. The connection's
    # default (5 s) let a single stalled read leave the jog running unwatched
    # for 5 s — 50 mm at 10 mm/s (hardware, 2026-10-05). A normal read
    # answers in ~50 ms; a timeout aborts the axis (see _stop_on_failure).
    switch_read_timeout_s: float = 0.3
    # Switch-search timeout = timeout_margin * max_travel_mm / homing_speed
    # + timeout_slack_s. A flat 60 s used to time out before the switch on
    # any long axis: X's ~8000 mm throw takes ~800 s at 10 mm/s. A long
    # timeout only delays giving up — it adds no travel, since the switch
    # (and the controller's own limits) still stop the axis.
    timeout_margin: float = 1.5
    timeout_slack_s: float = 30.0
    default_timeout_s: float = 60.0     # for an axis with no max_travel_mm configured
    backoff_timeout_s: float = 10.0     # timeout when backing away from a pre-tripped switch
    home_order: tuple[Axis, ...] = field(
        default_factory=lambda: (Z_AXIS, X_AXIS, Y_AXIS)
    )
    # Per-axis switch config. Required for every axis in home_order —
    # home_axis() raises if an axis has none, since there is no other way
    # to know which INB bit to poll. Keys are Axis objects; values are
    # AxisHomingConfig.
    axis_configs: dict[Axis, AxisHomingConfig] = field(default_factory=dict)

    def axis_config(self, axis: Axis) -> Optional[AxisHomingConfig]:
        """Look up an axis's home switch.

        Args:
            axis: The axis.

        Returns:
            Its configuration, or None.
        """
        return self.axis_configs.get(axis)

    def search_timeout_s(self, axis_config: AxisHomingConfig) -> float:
        """Decide how long to search for an axis's switch.

        Args:
            axis_config: The axis's home switch.

        Returns:
            Seconds, from the axis's full travel and the homing speed. If the travel is
            unknown, `default_timeout_s`.
        """
        if axis_config.max_travel_mm is None or self.homing_speed <= 0:
            return self.default_timeout_s
        return (
            self.timeout_margin * abs(axis_config.max_travel_mm) / self.homing_speed
            + self.timeout_slack_s
        )


class HomingFailed(RuntimeError):
    """Raised when `GantryController.home()` did not home every axis."""


@dataclass
class HomingResult:
    """Outcome of `HomingProcedure.home_all()`.

    Attributes:
        success: Whether every axis was homed.
        axis_results: Final position of each homed axis, in mm, by axis name.
        error: What went wrong, or None.
    """

    success: bool
    axis_results: dict[str, float]  # axis name → final standoff position
    error: Optional[str] = None


class HomingProcedure:
    """Homes axes and locates limit switches.

    If anything goes wrong while an axis is moving, the axis is aborted.

    Call these through `GantryController`. Used directly, they ignore `safe_mode`,
    halts and anything else that is using the gantry.
    """

    def __init__(
        self,
        cmd: MMCCommands,
        config: HomingConfig,
        io_map: Optional[IOMap] = None,
    ):
        """Prepare without moving anything.

        Args:
            cmd: Command interface to the controller.
            config: Homing settings.
            io_map: Wiring of the brakes and limit switches. None uses the default
                `IOMap`.
        """
        self._cmd = cmd
        self._config = config
        self._io_map = io_map or IOMap()
        # Set by GantryController for the duration of one homing run — see
        # _issue()/_check_halt() and laguna.robot.macron.halt.
        self._guard: Optional[MotionGuard] = None

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def home_axis(self, axis: Axis) -> float:
        """Home one axis, which makes its switch the new zero.

        Releases the brake if there is one, backs away if the switch is already triggered,
        searches for it, and comes to rest `standoff_distance` from it. Blocks until done.

        Args:
            axis: The axis to home.

        Returns:
            The axis's final position, in mm.

        Raises:
            ValueError: If the axis has no home switch configured.
            SnapMotionError: If the switch is not found in time or the link fails.
            MotionHalted: If the gantry is halted meanwhile.
        """
        cfg = self._config
        ax_cfg = cfg.axis_config(axis)
        if ax_cfg is None:
            raise ValueError(
                f"No AxisHomingConfig for axis {axis.name} — set input_index "
                "(and trip_on_high) in HomingConfig.axis_configs before homing this axis."
            )

        logger.info("Homing axis %s", axis.name)

        is_tripped = lambda: self._switch_is_tripped(axis, ax_cfg)

        self._disengage_brake_if_needed(axis)

        with self._stop_on_failure(axis):
            return self._home_axis_moving(axis, ax_cfg, is_tripped)

    def _home_axis_moving(self, axis: Axis, ax_cfg: AxisHomingConfig, is_tripped) -> float:
        """Do the part of `home_axis()` in which the axis moves.

        Args:
            axis: The axis to home.
            ax_cfg: Its home switch.
            is_tripped: Returns True if the switch is triggered.

        Returns:
            The axis's final position, in mm.
        """
        cfg = self._config
        self._backoff_if_already_tripped(axis, is_tripped, ax_cfg.homing_direction)

        self._issue(lambda: self._cmd._jog(axis, ax_cfg.homing_direction * cfg.homing_speed))

        trip_pos = self._wait_for_switch_trip(axis, is_tripped, cfg.search_timeout_s(ax_cfg))

        # Controlled stop — gives a clean decel instead of a hard cut
        self._cmd.begin_stop(axis)
        self._wait_for_move_finished(axis, cfg.backoff_timeout_s)

        # Zero relative to trip_pos (the position read the instant polling
        # detected the switch), not the current (post-decel) position. A
        # controlled stop travels some distance past the trip point before
        # actually stopping, so setting ACP to a flat 0.0 here would zero
        # at wherever we happen to have stopped — not at the trip point.
        # Instead, compute how far we've travelled past the trip point
        # (current - trip) and zero relative to that, so the trip point
        # itself lands exactly on 0 in the new frame. Note trip_pos is only
        # as accurate as poll_interval_s + one round trip, not a hardware
        # timestamp — see this module's docstring.
        current_pos = self._cmd.get_actual_position(axis)
        self._cmd.set_actual_position(axis, current_pos - trip_pos)
        logger.info(
            "Axis %s: switch tripped at %.4f (software-polled), zeroed relative to trip point",
            axis.name, trip_pos,
        )

        # Move to standoff. Hardware-driven change, 2026-07/08:
        # non-blocking begin_move_to + poll, like the backoff move above —
        # move_to() (blocking MVT) is banned; see commands.py. Distance is
        # measured from the just-rezeroed frame, in which the trip point is
        # 0 and we're sitting `current_pos - trip_pos` past it.
        self._issue(lambda: self._cmd._begin_move_to(axis, cfg.standoff_distance))
        self._wait_for_move_finished(
            axis, cfg.backoff_timeout_s,
            predicted_s=predicted_move_s(
                abs(cfg.standoff_distance - (current_pos - trip_pos)), cfg.homing_speed
            ),
        )
        final_pos = self._cmd.get_actual_position(axis)
        logger.info("Axis %s homed. Standoff position: %.4f", axis.name, final_pos)
        return final_pos

    def locate_limit_switch(self, axis: Axis) -> float:
        """Find the limit switch at the far end of an axis, to measure its travel.

        Home the axis first, so that the result is relative to the home switch. The zero is
        not changed. Blocks until done, and leaves the axis `standoff_distance` from the
        switch.

        Warning:
            This assumes that the limit switch is at the opposite end from the home switch
            and triggers on the same level. If either is wrong, the axis runs until it
            hits something or the search times out. Watch it, with a hand on the
            emergency stop.

        Args:
            axis: The axis to search along.

        Returns:
            Position of the switch, in mm.

        Raises:
            ValueError: If the axis has no home switch configured, or `IOMap` has no limit
                switch for it.
            SnapMotionError: If the switch is not found in time or the link fails.
            MotionHalted: If the gantry is halted meanwhile.
        """
        cfg = self._config
        ax_cfg = cfg.axis_config(axis)
        if ax_cfg is None:
            raise ValueError(
                f"No AxisHomingConfig for axis {axis.name} — set input_index "
                "(and trip_on_high) in HomingConfig.axis_configs before locating "
                "this axis's limit switch."
            )

        logger.info("Locating limit switch on axis %s", axis.name)

        direction = -ax_cfg.homing_direction
        is_tripped = lambda: self._limit_switch_is_tripped(axis, ax_cfg.trip_on_high)

        self._disengage_brake_if_needed(axis)

        with self._stop_on_failure(axis):
            return self._locate_limit_switch_moving(axis, direction, is_tripped, ax_cfg)

    def _locate_limit_switch_moving(
        self, axis: Axis, direction: float, is_tripped, ax_cfg: AxisHomingConfig
    ) -> float:
        """Do the part of `locate_limit_switch()` in which the axis moves.

        Args:
            axis: The axis to search along.
            direction: Direction to search in, -1 or 1.
            is_tripped: Returns True if the switch is triggered.
            ax_cfg: The axis's home switch, used for its travel.

        Returns:
            Position of the switch, in mm.
        """
        cfg = self._config
        self._backoff_if_already_tripped(axis, is_tripped, direction)

        self._issue(lambda: self._cmd._jog(axis, direction * cfg.homing_speed))

        trip_pos = self._wait_for_switch_trip(axis, is_tripped, cfg.search_timeout_s(ax_cfg))

        # Controlled stop — gives a clean decel instead of a hard cut
        self._cmd.begin_stop(axis)
        self._wait_for_move_finished(axis, cfg.backoff_timeout_s)
        logger.info("Axis %s: limit switch located at %.4f", axis.name, trip_pos)

        # Back off standoff_distance the way we came, so the axis isn't
        # left resting against the hard stop. Relative move, unlike
        # home_axis()'s absolute one — there is no rezeroed frame here to
        # measure an absolute target from.
        self._issue(lambda: self._cmd._begin_move_by(axis, -direction * cfg.standoff_distance))
        self._wait_for_move_finished(
            axis, cfg.backoff_timeout_s,
            predicted_s=predicted_move_s(cfg.standoff_distance, cfg.homing_speed),
        )
        return trip_pos

    def home_all(self) -> HomingResult:
        """Home every axis in `HomingConfig.home_order`, stopping at the first failure.

        Returns:
            The outcome. A failure is reported in it and not raised.

        Raises:
            MotionHalted: If the gantry is halted meanwhile.
        """
        results: dict[str, float] = {}
        for axis in self._config.home_order:
            try:
                pos = self.home_axis(axis)
                results[axis.name] = pos
            except MotionHalted:
                # A pause/stop/estop isn't a homing failure to report and
                # move past — it has to reach the caller as what it is.
                raise
            except Exception as exc:
                logger.error("Homing failed on axis %s: %s", axis.name, exc)
                return HomingResult(success=False, axis_results=results, error=str(exc))
        return HomingResult(success=True, axis_results=results)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _check_halt(self) -> None:
        """Raise if the gantry has been halted since homing began.

        Raises:
            MotionHalted: If it has.
        """
        if self._guard is not None:
            self._guard.check()

    @contextmanager
    def _stop_on_failure(self, axis: Axis) -> Iterator[None]:
        """Abort an axis if the block raises, so that it does not keep moving.

        A halt is passed on as it is, because it stops the axis itself.

        Args:
            axis: The axis that is moving.

        Yields:
            None.
        """
        try:
            yield
        except MotionHalted:
            raise
        except BaseException:
            self._abort_until_acknowledged(axis)
            raise

    def _abort_until_acknowledged(self, axis: Axis, attempts: int = 3) -> None:
        """Abort an axis, and try again if the controller does not confirm.

        If it never does, the log warns that the axis may still be moving.

        Args:
            axis: The axis to abort.
            attempts: How many times to try.
        """
        for attempt in range(1, attempts + 1):
            try:
                self._cmd.abort(axis)
                logger.error("Axis %s: homing failed mid-motion — axis aborted", axis.name)
                return
            except Exception as exc:
                logger.critical(
                    "Axis %s: homing failed mid-motion and ABORT attempt %d/%d failed: %s",
                    axis.name, attempt, attempts, exc,
                )
                time.sleep(0.2)
        logger.critical(
            "Axis %s MAY STILL BE MOVING — could not confirm an abort. Stop it by hand "
            "(physical e-stop) and check the link to the controller.", axis.name,
        )

    def _issue(self, send) -> None:
        """Send one motion command, unless the gantry has been halted.

        Args:
            send: Sends the command.

        Raises:
            MotionHalted: If the gantry has been halted since homing began.
        """
        if self._guard is None:
            send()
            return
        with self._guard.issuing():
            send()

    def _disengage_brake_if_needed(self, axis: Axis) -> None:
        """Release the axis's brake, if it has one, and give it time to open.

        The brake's status cannot be read reliably, so this waits a fixed time. Moving
        against a closed brake stalls the motor and can upset the encoder.

        Args:
            axis: The axis.
        """
        if axis not in (Y_AXIS, Z_AXIS):
            return
        self._cmd.disengage_brake(axis, self._io_map)
        time.sleep(BRAKE_RELEASE_SETTLE_S)

    def _switch_is_tripped(self, axis: Axis, ax_cfg: AxisHomingConfig) -> bool:
        """Read an axis's home switch.

        Args:
            axis: The axis.
            ax_cfg: Its home switch.

        Returns:
            True if the switch is triggered.
        """
        state = self._cmd.read_input_bit(
            ax_cfg.input_index, timeout=self._config.switch_read_timeout_s
        )
        return state if ax_cfg.trip_on_high else not state

    def _limit_switch_is_tripped(self, axis: Axis, trip_on_high: bool) -> bool:
        """Read an axis's limit switch.

        Args:
            axis: The axis.
            trip_on_high: True if the input reads high when the switch is triggered.

        Returns:
            True if the switch is triggered.
        """
        state = self._cmd.read_limit_switch(
            axis, self._io_map, timeout=self._config.switch_read_timeout_s
        )
        return state if trip_on_high else not state

    def _backoff_if_already_tripped(self, axis: Axis, is_tripped, direction: float) -> None:
        """Move away from the switch by twice the standoff if it is already triggered.

        Args:
            axis: The axis.
            is_tripped: Returns True if the switch is triggered.
            direction: Direction toward the switch, -1 or 1.
        """
        if not is_tripped():
            return

        backoff = -direction * abs(self._config.standoff_distance) * 2
        logger.info(
            "Axis %s: switch already tripped at start, backing off %.1f mm",
            axis.name, backoff,
        )
        self._issue(lambda: self._cmd._begin_move_by(axis, backoff))
        self._wait_for_move_finished(
            axis, self._config.backoff_timeout_s,
            predicted_s=predicted_move_s(backoff, self._config.homing_speed),
        )

    def _wait_for_switch_trip(self, axis: Axis, is_tripped, timeout_s: float) -> float:
        """Wait for the switch while the axis moves toward it.

        Args:
            axis: The axis that is moving.
            is_tripped: Returns True if the switch is triggered.
            timeout_s: Seconds to search before the axis is aborted.

        Returns:
            The axis's position just after the switch triggered, in mm.

        Raises:
            SnapMotionError: If the switch did not trigger in time.
            MotionHalted: If the gantry is halted meanwhile.
        """
        cfg = self._config
        deadline = time.monotonic() + timeout_s
        while not is_tripped():
            if time.monotonic() > deadline:
                self._cmd.abort(axis)
                raise SnapMotionError(
                    0,
                    f"Homing timeout on axis {axis.name} after {timeout_s:.0f} s "
                    f"— switch not reached. Check wiring, input_index, and that "
                    f"max_travel_mm covers the axis's full throw.",
                )
            _sleep_checking_halt(cfg.poll_interval_s, self._check_halt if self._guard else None)
            self._check_halt()
        return self._cmd.get_actual_position(axis)

    def _wait_for_move_finished(self, axis: Axis, timeout_s: float, predicted_s: float = 0.0) -> None:
        """Wait for a short move to end. On a timeout, abort it and only log a warning.

        Args:
            axis: The axis that is moving.
            timeout_s: Seconds to wait.
            predicted_s: How long the move should take, in seconds. 0 if unknown.

        Raises:
            MotionHalted: If the gantry is halted meanwhile.
        """
        if not poll_until_move_finished(
            lambda: self._cmd.move_is_finished(axis), predicted_s=predicted_s, timeout_s=timeout_s,
            check_halt=self._check_halt if self._guard else None,
        ):
            self._cmd.abort(axis)
            logger.warning(
                "Axis %s: move-finished timeout after %.1f s, aborted",
                axis.name, timeout_s,
            )
