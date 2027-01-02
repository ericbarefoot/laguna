"""Typed wrapper around the Macron SnapMotion controller's ASCII commands.

`MMCCommands` turns method calls into command strings and converts between real
millimetres and the controller's own units. `AxisHandle` offers the harmless part
of it for one axis.

Commands look like `A1 SPD 20` for one axis, `C1 BMT 10 20` for a coordinated
group, or `INB 3` for the controller itself.

The machine has two controller nodes that share one command link. X (1) and Y (2)
are on the commander. Z (5) and Theta (6) are on the responder. Slots 3, 4, 7 and 8
hold only encoders and cannot be moved.

Warning:
    Nothing in this module checks fences, `safe_mode` or the halt state. Move the
    gantry through `GantryController`.

Three things this controller cannot tolerate, and that the code works around:

- Asking often whether a group move has finished makes it stop answering. All
  waiting goes through `poll_until_move_finished()`, which asks rarely.
- The `ENA` command crashes the responder node, so it is refused for every axis.
- Blocking move commands hold the link until the move ends, so they are refused.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Optional
import logging

from .connection import SnapConnection, SnapMotionError

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Token format — confirmed against the vendor's ASCII interpreter source
# ---------------------------------------------------------------------------
AXIS_TOKEN_FMT = "A{n}"   # single-axis commands
GROUP_TOKEN_FMT = "C{n}"  # coordinated-group commands

# Uninitialized/garbage software limits observed on this hardware are large
# (~±8.2e8); anything beyond this threshold is treated as "not really set".
GARBAGE_LIMIT_THRESHOLD = 1e6


# ---------------------------------------------------------------------------
# Move-completion polling
# ---------------------------------------------------------------------------
#
# Confirmed on hardware 2026-07-31: that polling MIF in a tight loop while a coordinated
# group move is in flight destabilizes this controller. A C1 INI/BMT
# oscillation test polling C1 MIF every 0.05s failed reproducibly on its
# 6th move (~13s in) — the Pi-side agent logged a >5s serial read timeout
# on C1 MIF, i.e. the controller stopped answering the wire entirely, not
# a network/SSH fault. The identical test polling sparsely (one check near
# the predicted finish time, then every 0.5s) ran 60 moves over 142s with
# zero failures. Single-axis (A<n> BMT/MIF) moves polled at the same 0.05s
# never failed across 15 cycles, so the trigger is specifically
# high-frequency querying *during group interpolation*, not query rate
# alone and not motion alone.
#
# Every wait-for-move loop in this driver therefore sleeps through most of
# the move's predicted duration before its first query, then polls slowly.
# Both knobs are module-level so tests can zero them out (see
# tests/conftest.py) rather than sleeping in real time.
SPARSE_POLL_INTERVAL_S = 0.5

# Fraction of a move's predicted duration to sleep through before the first
# query. Below 1.0 so that a slightly-optimistic prediction (accel/decel
# ramps make real moves run longer than distance/speed) still lands the
# first poll before completion rather than long after it.
PREDICTED_SLEEP_FRACTION = 0.85

# Default timeout_s for poll_until_move_finished, when the caller doesn't
# pass an explicit one: max(MIN_TIMEOUT_S, predicted_s * TIMEOUT_MARGIN).
# A flat 30s regardless of the move's own expected duration meant a short
# move that actually got stuck wasn't caught for up to 30s, while a
# legitimately long/slow move could get aborted just for taking longer
# than an arbitrary constant. Scaling with predicted_s fixes both: short
# moves still get MIN_TIMEOUT_S of slack (predicted_s already undercounts
# by excluding accel/decel ramp time — see predicted_move_s — so some
# floor is still needed even for a short move), and long moves get
# proportionally more room instead of racing a fixed ceiling. Doesn't
# touch the sparse-polling shape above (initial predicted sleep, then
# SPARSE_POLL_INTERVAL_S) — only how far out the deadline sits.
MIN_TIMEOUT_S = 10.0
TIMEOUT_MARGIN = 1.2


def resolve_timeout_s(predicted_s: float, timeout_s: Optional[float]) -> float:
    """Decide how long to wait for a move.

    Args:
        predicted_s: How long the move should take, in seconds.
        timeout_s: An explicit timeout, or None.

    Returns:
        `timeout_s` if given. Otherwise the prediction plus a margin of 20%, and at
        least 10 s.
    """
    return timeout_s if timeout_s is not None else max(MIN_TIMEOUT_S, predicted_s * TIMEOUT_MARGIN)


def predicted_move_s(distance: float, speed: Optional[float]) -> float:
    """Estimate how long a move takes, ignoring acceleration.

    Real moves take longer than this.

    Args:
        distance: Distance to travel, in mm. The sign does not matter.
        speed: Speed, in mm/s, or None if unknown.

    Returns:
        The estimate in seconds, or 0 if the speed is unknown or not positive.
    """
    if not speed or speed <= 0:
        return 0.0
    return abs(distance) / speed


def ramp_distance_mm(feed_rate_mm_s: Optional[float], accel_mm_s2: Optional[float]) -> float:
    """Distance needed to reach a speed from standstill.

    Use it to add a run-up, so that a scan begins at constant speed.

    Args:
        feed_rate_mm_s: Speed to reach, in mm/s.
        accel_mm_s2: Acceleration, in mm/s².

    Returns:
        The distance in mm, or 0 if either value is missing or not positive.
    """
    if not feed_rate_mm_s or feed_rate_mm_s <= 0 or not accel_mm_s2 or accel_mm_s2 <= 0:
        return 0.0
    return (feed_rate_mm_s**2) / (2.0 * accel_mm_s2)


def ramp_time_s(feed_rate_mm_s: Optional[float], accel_mm_s2: Optional[float]) -> float:
    """Time needed to reach a speed from standstill.

    Args:
        feed_rate_mm_s: Speed to reach, in mm/s.
        accel_mm_s2: Acceleration, in mm/s².

    Returns:
        The time in seconds, or 0 if either value is missing or not positive.
    """
    if not feed_rate_mm_s or feed_rate_mm_s <= 0 or not accel_mm_s2 or accel_mm_s2 <= 0:
        return 0.0
    return feed_rate_mm_s / accel_mm_s2


def poll_until_move_finished(
    is_finished: Callable[[], bool],
    predicted_s: float = 0.0,
    timeout_s: Optional[float] = None,
    check_halt: Optional[Callable[[], None]] = None,
) -> bool:
    """Wait for a move, asking the controller as rarely as possible.

    Sleeps through most of the predicted time, then asks every 0.5 s. Do not replace
    this with a tight loop: frequent queries during a group move make this controller
    stop answering.

    Args:
        is_finished: Returns True once the move is over. Each call sends one query.
        predicted_s: How long the move should take, in seconds. With 0, the first
            query is sent at once.
        timeout_s: Seconds to wait in total. None derives it from `predicted_s`.
        check_halt: Called often while waiting, without using the link. It raises
            to abandon the wait when the gantry is halted.

    Returns:
        True if the move finished, or False if the wait timed out. A timed-out move
        may still be running.
    """
    timeout_s = resolve_timeout_s(predicted_s, timeout_s)
    deadline = time.monotonic() + timeout_s
    initial_sleep = max(0.0, min(predicted_s * PREDICTED_SLEEP_FRACTION, timeout_s))
    _sleep_checking_halt(initial_sleep, check_halt)
    while True:
        if check_halt is not None:
            check_halt()
        if is_finished():
            return True
        if time.monotonic() > deadline:
            return False
        _sleep_checking_halt(SPARSE_POLL_INTERVAL_S, check_halt)


#: Granularity of the halt check during a poll's sleeps. Pure Python, no
#: wire traffic — only bounds how long a cancelled move's thread lingers.
_HALT_CHECK_INTERVAL_S = 0.05


def _sleep_checking_halt(duration: float, check_halt: Optional[Callable[[], None]]) -> None:
    """Sleep, calling a halt check every 50 ms.

    Args:
        duration: Seconds to sleep.
        check_halt: Called repeatedly, and raises to end the sleep. None just sleeps.
    """
    if duration <= 0:
        return
    if check_halt is None:
        time.sleep(duration)
        return
    end = time.monotonic() + duration
    while True:
        check_halt()
        remaining = end - time.monotonic()
        if remaining <= 0:
            return
        time.sleep(min(_HALT_CHECK_INTERVAL_S, remaining))


# ---------------------------------------------------------------------------
# Axis enumeration
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Axis:
    """One motion axis of the gantry. Axes with equal fields compare equal.

    Attributes:
        name: Axis name: `"X"`, `"Y"`, `"Z"` or `"Theta"`.
        index: The controller's number for the axis, starting at 1.
    """
    name: str
    index: int

    def token(self) -> str:
        """Return the axis prefix used in commands, such as `"A1"`."""
        return AXIS_TOKEN_FMT.format(n=self.index)


# X/Y are on the commander (local controller); Z/Theta are on the
# responder (second networked PLC node), addressed transparently through
# the same ASCII grammar. Confirmed via the vendor's developers and live
# hardware queries on 2026-07-17 (A5/A6 ACP returned real position values;
# A1/A2/A5 PLT returned sane soft-limit numbers rather than uninitialized
# garbage). Slots 3/4/7/8 are internal encoder-only slots on their
# respective nodes — not exposed/commandable motion axes — so they are not
# modeled as Axis objects here.
X_AXIS = Axis("X", 1)
Y_AXIS = Axis("Y", 2)
Z_AXIS = Axis("Z", 5)
THETA_AXIS = Axis("Theta", 6)

ALL_AXES = (X_AXIS, Y_AXIS, Z_AXIS, THETA_AXIS)


# ---------------------------------------------------------------------------
# State dataclasses
# ---------------------------------------------------------------------------

@dataclass
class AxisState:
    """Snapshot of everything the controller reports about one axis.

    Linear axes are in mm, mm/s and mm/s². Theta is in the controller's own units.

    Attributes:
        actual_position: Where the controller believes the axis is. It follows the
            commanded motion, so it also changes if the motor is off.
        commanded_position: Most recent commanded position.
        destination_position: Target of the current or last move.
        encoder_position: Position measured by the encoder.
        speed: Speed setting for moves.
        accel: Acceleration setting.
        decel: Deceleration setting.
        motor_on: Whether the motor is powered.
        enabled: Never filled in, because reading it crashes the controller.
        move_is_finished: Whether the axis is done moving.
        capture_bit: Present level of the capture input.
        capture_position: Position recorded when the capture tripped.
        capture_has_tripped: Whether the capture has tripped since it was armed.
        negative_limit: Lower soft limit.
        positive_limit: Upper soft limit.
        errors: Error message for each field that could not be read, by field name.
    """
    actual_position: float = 0.0       # ACP — stepper/commanded tracker
    commanded_position: float = 0.0    # COP — last commanded setpoint
    destination_position: float = 0.0  # DEP — target of current move
    encoder_position: float = 0.0      # ENP — raw encoder count (closed-loop feedback)
    speed: float = 0.0                 # SPD
    accel: float = 0.0                 # ACL
    decel: float = 0.0                 # DCL
    motor_on: bool = False             # MTR
    # ENA is banned (see _ENA_BANNED) — reading it crashes the responder
    # node. This field is never populated by read_axis_state() and stays at
    # its default; kept so existing callers don't break on attribute access.
    enabled: bool = False              # ENA — NEVER POPULATED, see above
    move_is_finished: bool = True      # MIF
    capture_bit: bool = False          # CAB — live state of capture input
    capture_position: float = 0.0      # CAP — position latched at capture event
    capture_has_tripped: bool = False  # CAT — latch flag (cleared by ArmCapture)
    negative_limit: float = 0.0        # NLT — software negative travel limit
    positive_limit: float = 0.0        # PLT — software positive travel limit
    errors: Dict[str, str] = field(default_factory=dict)  # field name -> error, if that query failed


@dataclass
class GroupState:
    """State of a coordinated group. Nothing in this package fills one in yet.

    Attributes:
        speed: Group speed, in mm/s.
        accel: Group acceleration, in mm/s².
        decel: Group deceleration, in mm/s².
        motor_on: Whether the motors are powered.
        move_is_finished: Whether the group is done moving.
        commanded_position: Most recent commanded position of each axis, in mm.
        destination_position: Target of the current or last move.
    """
    speed: float = 0.0
    accel: float = 0.0
    decel: float = 0.0
    motor_on: bool = False
    move_is_finished: bool = True
    commanded_position: tuple[float, ...] = field(default_factory=tuple)
    destination_position: float = 0.0


@dataclass
class IOMap:
    """Which digital inputs and outputs the brakes and switches are wired to.

    The defaults match this machine. A channel set to None is not available.

    Home switches read low when triggered. The controller has eight native inputs.
    Number 8 carries the Y brake's status, but it proved unreliable and is not used.
    Theta's limit switch is wired to the responder node, whose inputs cannot be read
    with ASCII commands.

    Attributes:
        y_brake_output: Output that releases the Y brake.
        z_brake_output: Output that releases the Z brake.
        x_home_input: Input of the X home switch.
        x_limit_input: Input of the X limit switch.
        y_home_input: Input of the Y home switch.
        y_limit_input: Input of the Y limit switch.
        z_home_input: Input of the Z home switch.
        z_limit_input: Input of the Z limit switch.
        theta_limit_input: Input of the Theta limit switch. None on this machine.
    """
    y_brake_output: Optional[int] = 4    # SOB 4 — confirmed (eab-2026-07-16/17.dsm)
    z_brake_output: Optional[int] = 5    # SOB 5 — confirmed (eab-2026-07-16/17.dsm)

    x_home_input: Optional[int] = 1      # INB 1 — confirmed (eab-2026-07-16/17.dsm)
    x_limit_input: Optional[int] = 2     # INB 2 — confirmed (eab-2026-07-16/17.dsm)
    y_home_input: Optional[int] = 3      # INB 3 — confirmed (eab-2026-07-16/17.dsm)
    y_limit_input: Optional[int] = 4     # INB 4 — confirmed (eab-2026-07-16/17.dsm)
    z_home_input: Optional[int] = 5      # INB 5 — confirmed (eab-2026-07-16/17.dsm)
    z_limit_input: Optional[int] = 6     # INB 6 — confirmed (eab-2026-07-16/17.dsm)
    theta_limit_input: Optional[int] = None  # on responder — unreachable via ASCII, see above


# ---------------------------------------------------------------------------
# Command interface
# ---------------------------------------------------------------------------

# blocking motion
# primitives (MVT/MVB, single-axis and group) are banned outright — they
# hold the wire's request/response round trip open until the firmware
# reports the physical move complete, for however long that takes,
# including axes that are already at the requested target (e.g.
# GantryController.move_to()'s old unconditional Theta-branch MVT, which
# fired on every vector move regardless of whether Theta had actually
# moved). Every caller now uses the non-blocking begin_move_to/begin_move_by
# (+ move_is_finished polling) instead, which never leaves a
# request/response pair open for an unbounded stretch — see also
# GCodeExecutor's Z/XY split, which was migrated the same way. No caller
# in this codebase used the blocking group forms at all.
_BLOCKING_MOTION_BANNED = (
    "{blocking}() is banned — it blocks on the wire until the physical move "
    "completes (or the read times out), for however long that takes, even "
    "for a zero-distance move to an already-current position. Internally the "
    "non-blocking {nonblocking}() plus sparse MIF polling replaces it; from "
    "outside, move with GantryController.move_to() (fence-checked) or, "
    "deliberately, move_to_unfenced()."
)


# ---------------------------------------------------------------------------
# ENA is banned outright — it crashes this controller
# ---------------------------------------------------------------------------
#
# Confirmed on hardware 2026-08-02, reproduced three times independently,
# including from a bare `tio` terminal with no laguna code in the loop:
# addressing ENA on a responder-node axis (A5/Z, A6/Theta) kills the
# responder. Every subsequent command to A5/A6 — including a plain `ACP`
# position read that worked moments earlier — returns error 70, which is a
# ~575 ms timeout of the commander waiting on the inter-node link. The node
# does not recover on its own and the program has to be reflashed.
#
#     tio session, 2026-08-02, human-typed, seconds apart:
#         a5 acp   ->  0 0.005 >     healthy
#         a5 ena   ->  70 >          <-- crashes here
#         a5 acp   ->  70 >          previously-working read now dead
#
# Note the crashing form is a bare *read* with no argument, so this is not
# "enabling the axis does something dangerous" — merely addressing the ENA
# register on those axes is enough. That makes it a controller firmware
# fault, not a driver bug, and nothing this codebase can do except refuse
# to emit the command.
#
# Banned for ALL axes, not just A5/A6. The evidence only covers the
# responder, but per the DSM program currently running on the commander the
# axes are already enabled at power-up, so no laguna workflow needs ENA at
# all. Given the blast radius, a blanket refusal is the right trade until
# the vendor explains the fault.
#
# Enforced in three independent layers, deliberately duplicated the same
# way the safe_mode allowlist is:
#   1. here, so the typed API cannot construct it
#   2. pi_bridge.PiGantryConnection.send(), so a raw string send is refused
#      client-side regardless of safe_mode
#   3. gantry_agent.py on the Pi, so nothing reaches the wire even if the
#      PC-side layers are bypassed
_ENA_BANNED = (
    "{call}() is banned: sending ENA to a responder-node axis (A5/Z, A6/Theta) "
    "crashes this controller — the node stops answering entirely (error 70 on "
    "every subsequent command, including reads that worked a moment earlier) "
    "and has to be reflashed. Confirmed on hardware 2026-08-02, reproduced "
    "from a bare serial terminal with no laguna code involved, using a bare "
    "ENA *read*. The axes are already enabled at power-up by the controller's "
    "own DSM program, so nothing here needs this command."
)


class MMCCommands:
    """Sends individual commands to the motion controller and converts the units.

    Positions, speeds and accelerations of linear axes go in and come out in real mm,
    mm/s and mm/s². Theta is passed through in the controller's own units. Every call
    sends one command and waits for the answer.

    Methods raise `SnapMotionError` if the controller reports an error, and whatever
    the connection raises if the link fails.

    Warning:
        These methods skip the fence check, `safe_mode` and the halt state. That is
        why the ones that start motion are private.
    """

    def __init__(
        self,
        connection: SnapConnection,
        group_index: int = 1,
        mm_per_unit: float = 1.0,
        axis_mm_per_unit: Optional[Dict[str, float]] = None,
        coordinate_offset_mm: Optional[Dict[str, float]] = None,
        group_axes: tuple[Axis, ...] = (X_AXIS, Y_AXIS, Z_AXIS),
    ):
        """Wrap an open or not yet opened connection. Nothing is sent.

        Args:
            connection: Link to the controller.
            group_index: Number of the coordinated group used by the `group_*` methods.
            mm_per_unit: Real mm per controller unit, for axes without their own value.
            axis_mm_per_unit: Real mm per controller unit, by axis name. On this machine
                Z differs from X and Y.
            coordinate_offset_mm: Offset in mm added to each axis's position, by axis
                name. It applies to positions only, not to distances or speeds.
            group_axes: The group's axes, in the order that `group_*` positions are
                given. Must match the axes passed to `init_group()`.
        """
        self._conn = connection
        self._group = group_index
        self._mm_per_unit = mm_per_unit
        self._axis_mm_per_unit = axis_mm_per_unit or {}
        self._offset = coordinate_offset_mm or {}
        self._group_axes = group_axes

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _resolve_axis(axis: "Axis | AxisHandle") -> Axis:
        """Return the `Axis` behind an `AxisHandle`, or the `Axis` itself.

        Args:
            axis: The axis or handle.
        """
        return getattr(axis, "_axis", axis)

    def _ax(self, axis: Axis) -> str:
        """Return the command prefix of an axis, such as `"A1"`.

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        return axis.token()

    def _gx(self) -> str:
        """Return the command prefix of the coordinated group, such as `"C1"`."""
        return GROUP_TOKEN_FMT.format(n=self._group)

    def _send(self, cmd: str, timeout: Optional[float] = None) -> float:
        """Send a command and read its answer as a number.

        Args:
            cmd: The full command.
            timeout: Seconds to wait for the answer. None uses the connection's default.

        Returns:
            The number the controller answered with.

        Raises:
            SnapMotionError: If the controller reports an error or answers with
                something that is not a number.
        """
        raw = self._conn.send(cmd) if timeout is None else self._conn.send(cmd, timeout=timeout)
        try:
            return float(raw)
        except ValueError:
            raise SnapMotionError(0, f"Non-numeric response to {cmd!r}: {raw!r}")

    def _fmt_params(self, *values: float) -> str:
        """Format numbers for a command, with six significant digits.

        Args:
            *values: The numbers.

        Returns:
            The numbers, separated by spaces.
        """
        return " ".join(f"{v:.6g}" for v in values)

    # ------------------------------------------------------------------
    # Unit conversion — real mm <-> raw controller units (linear axes only)
    # ------------------------------------------------------------------

    @staticmethod
    def _is_linear(axis: Axis) -> bool:
        """Return True for an axis measured in mm, which is every axis except Theta.

        Args:
            axis: The axis.
        """
        return axis.name != "Theta"

    def _unit_for(self, axis: Axis) -> float:
        """Return the real mm per controller unit for an axis.

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        return self._axis_mm_per_unit.get(axis.name, self._mm_per_unit)

    def _pos_to_raw(self, axis: Axis, value_mm: float) -> float:
        """Convert a position from mm to controller units, including the offset.

        Args:
            axis: The axis or handle. Theta is passed through unchanged.
            value_mm: Position, in mm.

        Returns:
            The position in controller units.
        """
        axis = self._resolve_axis(axis)
        if not self._is_linear(axis):
            return value_mm
        return (value_mm - self._offset.get(axis.name, 0.0)) / self._unit_for(axis)

    def _pos_to_mm(self, axis: Axis, value_raw: float) -> float:
        """Convert a position from controller units to mm, including the offset.

        Args:
            axis: The axis or handle. Theta is passed through unchanged.
            value_raw: Position, in controller units.

        Returns:
            The position in mm.
        """
        axis = self._resolve_axis(axis)
        if not self._is_linear(axis):
            return value_raw
        return value_raw * self._unit_for(axis) + self._offset.get(axis.name, 0.0)

    def _delta_to_raw(self, axis: Axis, value_mm: float) -> float:
        """Convert a distance, speed or acceleration from mm to controller units.

        Args:
            axis: The axis or handle. Theta is passed through unchanged.
            value_mm: The value in mm, mm/s or mm/s².

        Returns:
            The value in controller units.
        """
        axis = self._resolve_axis(axis)
        if not self._is_linear(axis):
            return value_mm
        return value_mm / self._unit_for(axis)

    def _delta_to_mm(self, axis: Axis, value_raw: float) -> float:
        """Convert a distance, speed or acceleration from controller units to mm.

        Args:
            axis: The axis or handle. Theta is passed through unchanged.
            value_raw: The value in controller units.

        Returns:
            The value in mm, mm/s or mm/s².
        """
        axis = self._resolve_axis(axis)
        if not self._is_linear(axis):
            return value_raw
        return value_raw * self._unit_for(axis)

    def _group_pos_to_raw(self, *positions: float) -> tuple:
        """Convert one position per group axis from mm to controller units.

        Args:
            *positions: Positions in mm, in the order of the group's axes.

        Returns:
            The positions in controller units.
        """
        return tuple(self._pos_to_raw(axis, v) for axis, v in zip(self._group_axes, positions))

    def _group_delta_to_raw(self, *deltas: float) -> tuple:
        """Convert one distance per group axis from mm to controller units.

        Args:
            *deltas: Distances in mm, in the order of the group's axes.

        Returns:
            The distances in controller units.
        """
        return tuple(self._delta_to_raw(axis, v) for axis, v in zip(self._group_axes, deltas))

    # ------------------------------------------------------------------
    # Motor & enable
    # ------------------------------------------------------------------

    def set_motor(self, axis: "Axis | AxisHandle", on: bool) -> bool:
        """Switch an axis's motor on or off (`MTR`).

        Warning:
            A motor that is off holds nothing. Engage the brake first on Y or Z. While
            the motor is off, the controller still accepts moves and updates its
            position, but the axis does not move.

        Args:
            axis: The axis or handle.
            on: True to power the motor.

        Returns:
            The motor state that the controller reports.
        """
        axis = self._resolve_axis(axis)
        val = 1 if on else 0
        return bool(self._send(f"{self._ax(axis)} MTR {val}"))

    def get_motor(self, axis: "Axis | AxisHandle") -> bool:
        """Return True if an axis's motor is on (`MTR`).

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        return bool(self._send(f"{self._ax(axis)} MTR"))

    def set_motor_group(self, on: bool) -> bool:
        """Switch the motors of the whole group on or off (`MTR`).

        Args:
            on: True to power the motors.

        Returns:
            The motor state that the controller reports.
        """
        val = 1 if on else 0
        return bool(self._send(f"{self._gx()} MTR {val}"))

    def set_enable(self, axis: "Axis | AxisHandle", enabled: bool) -> bool:
        """Always refuse. The `ENA` command crashes this controller.

        The axes are already enabled when the controller powers up, so nothing needs it.
        Use `set_motor()` to switch a motor.

        Args:
            axis: Not used.
            enabled: Not used.

        Raises:
            RuntimeError: Always.
        """
        axis = self._resolve_axis(axis)
        raise RuntimeError(_ENA_BANNED.format(call="set_enable"))

    def get_enable(self, axis: "Axis | AxisHandle") -> bool:
        """Always refuse. Even reading `ENA` crashes this controller.

        Args:
            axis: Not used.

        Raises:
            RuntimeError: Always.
        """
        axis = self._resolve_axis(axis)
        raise RuntimeError(_ENA_BANNED.format(call="get_enable"))

    # ------------------------------------------------------------------
    # Position & kinematics — single axis
    # ------------------------------------------------------------------

    def get_actual_position(self, axis: "Axis | AxisHandle") -> float:
        """Read where the controller believes an axis is (`ACP`).

        This follows the commanded motion, not the encoder. It is wrong if the axis was
        moved by hand or stalled.

        Args:
            axis: The axis or handle.

        Returns:
            Position, in mm.
        """
        axis = self._resolve_axis(axis)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} ACP"))

    def set_actual_position(self, axis: "Axis | AxisHandle", value: float) -> float:
        """Declare an axis's present position without moving it (`ACP`).

        Args:
            axis: The axis or handle.
            value: The position to declare, in mm.

        Returns:
            The position that the controller reports, in mm.
        """
        axis = self._resolve_axis(axis)
        raw = self._pos_to_raw(axis, value)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} ACP {raw:.6g}"))

    def get_encoder_position(self, axis: "Axis | AxisHandle") -> float:
        """Read an axis's encoder (`ENP`).

        Args:
            axis: The axis or handle.

        Returns:
            Position, in mm.
        """
        axis = self._resolve_axis(axis)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} ENP"))

    def set_encoder_position(self, axis: "Axis | AxisHandle", value: float) -> float:
        """Declare an axis's present encoder position without moving it (`ENP`).

        Args:
            axis: The axis or handle.
            value: The position to declare, in mm.

        Returns:
            The position that the controller reports, in mm.
        """
        axis = self._resolve_axis(axis)
        raw = self._pos_to_raw(axis, value)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} ENP {raw:.6g}"))

    def get_commanded_position(self, axis: "Axis | AxisHandle") -> float:
        """Read an axis's most recent commanded position (`COP`).

        Args:
            axis: The axis or handle.

        Returns:
            Position, in mm.
        """
        axis = self._resolve_axis(axis)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} COP"))

    def get_destination_position(self, axis: "Axis | AxisHandle") -> float:
        """Read the target of an axis's current or last move (`DEP`).

        Args:
            axis: The axis or handle.

        Returns:
            Position, in mm.
        """
        axis = self._resolve_axis(axis)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} DEP"))

    def set_speed(self, axis: "Axis | AxisHandle", value: float) -> float:
        """Set the speed for an axis's next moves (`SPD`). It stays set.

        Args:
            axis: The axis or handle.
            value: Speed, in mm/s.

        Returns:
            The speed that the controller reports, in mm/s.
        """
        axis = self._resolve_axis(axis)
        raw = self._delta_to_raw(axis, value)
        return self._delta_to_mm(axis, self._send(f"{self._ax(axis)} SPD {raw:.6g}"))

    def get_speed(self, axis: "Axis | AxisHandle") -> float:
        """Read an axis's speed setting (`SPD`).

        Args:
            axis: The axis or handle.

        Returns:
            Speed, in mm/s.
        """
        axis = self._resolve_axis(axis)
        return self._delta_to_mm(axis, self._send(f"{self._ax(axis)} SPD"))

    def set_accel(self, axis: "Axis | AxisHandle", value: float) -> float:
        """Set an axis's acceleration (`ACL`). It stays set.

        Args:
            axis: The axis or handle.
            value: Acceleration, in mm/s².

        Returns:
            The acceleration that the controller reports, in mm/s².
        """
        axis = self._resolve_axis(axis)
        raw = self._delta_to_raw(axis, value)
        return self._delta_to_mm(axis, self._send(f"{self._ax(axis)} ACL {raw:.6g}"))

    def get_accel(self, axis: "Axis | AxisHandle") -> float:
        """Read an axis's acceleration setting (`ACL`).

        Args:
            axis: The axis or handle.

        Returns:
            Acceleration, in mm/s².
        """
        axis = self._resolve_axis(axis)
        return self._delta_to_mm(axis, self._send(f"{self._ax(axis)} ACL"))

    def set_decel(self, axis: "Axis | AxisHandle", value: float) -> float:
        """Set an axis's deceleration (`DCL`). It stays set.

        Args:
            axis: The axis or handle.
            value: Deceleration, in mm/s².

        Returns:
            The deceleration that the controller reports, in mm/s².
        """
        axis = self._resolve_axis(axis)
        raw = self._delta_to_raw(axis, value)
        return self._delta_to_mm(axis, self._send(f"{self._ax(axis)} DCL {raw:.6g}"))

    def get_decel(self, axis: "Axis | AxisHandle") -> float:
        """Read an axis's deceleration setting (`DCL`).

        Args:
            axis: The axis or handle.

        Returns:
            Deceleration, in mm/s².
        """
        axis = self._resolve_axis(axis)
        return self._delta_to_mm(axis, self._send(f"{self._ax(axis)} DCL"))

    def set_negative_limit(self, axis: "Axis | AxisHandle", value: float) -> float:
        """Set an axis's lower soft limit (`NLT`).

        Args:
            axis: The axis or handle.
            value: Limit, in mm.

        Returns:
            The limit that the controller reports, in mm.
        """
        axis = self._resolve_axis(axis)
        raw = self._pos_to_raw(axis, value)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} NLT {raw:.6g}"))

    def get_negative_limit(self, axis: "Axis | AxisHandle") -> float:
        """Read an axis's lower soft limit (`NLT`).

        Args:
            axis: The axis or handle.

        Returns:
            Limit, in mm.
        """
        axis = self._resolve_axis(axis)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} NLT"))

    def set_positive_limit(self, axis: "Axis | AxisHandle", value: float) -> float:
        """Set an axis's upper soft limit (`PLT`).

        Args:
            axis: The axis or handle.
            value: Limit, in mm.

        Returns:
            The limit that the controller reports, in mm.
        """
        axis = self._resolve_axis(axis)
        raw = self._pos_to_raw(axis, value)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} PLT {raw:.6g}"))

    def get_positive_limit(self, axis: "Axis | AxisHandle") -> float:
        """Read an axis's upper soft limit (`PLT`).

        Args:
            axis: The axis or handle.

        Returns:
            Limit, in mm.
        """
        axis = self._resolve_axis(axis)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} PLT"))

    def validate_soft_limits(
        self, axes: tuple[Axis, ...] = ALL_AXES
    ) -> dict[str, tuple[float, float]]:
        """Check that soft limits have been set to believable values.

        A limit beyond 1,000,000 mm either way is taken to be uninitialized memory. X and Y
        have been seen in that state, in which the controller does not limit them at all.

        Args:
            axes: The axes to check.

        Returns:
            The lower and upper limit of each axis, in mm, by axis name.

        Raises:
            SnapMotionError: If any limit looks uninitialized. The message names the axes.
        """
        results: dict[str, tuple[float, float]] = {}
        bad: list[str] = []
        for axis in axes:
            neg = self.get_negative_limit(axis)
            pos = self.get_positive_limit(axis)
            results[axis.name] = (neg, pos)
            if abs(neg) > GARBAGE_LIMIT_THRESHOLD or abs(pos) > GARBAGE_LIMIT_THRESHOLD:
                bad.append(axis.name)
        if bad:
            raise SnapMotionError(
                0,
                f"Uninitialized/garbage software position limits on axes: {', '.join(bad)}. "
                "Soft-limit protection is NOT active for these axes until PLT/NLT are set "
                "to real values.",
            )
        return results

    # ------------------------------------------------------------------
    # Single-axis motion
    #
    # The motion-*starting* primitives below (_begin_move_to, _begin_move_by,
    # _jog, and their group counterparts) are private on purpose. Nothing
    # here fence-checks, checks safe_mode, or checks the halt latch, so the
    # only legitimate callers are the layers that do: GCodeExecutor (fenced
    # moves), HomingProcedure (no frame to fence against yet), and
    # GantryController's own move_to_unfenced()/jog_unfenced()/scan-move
    # methods. Stopping primitives stay public — stopping is always allowed.
    # ------------------------------------------------------------------

    def _begin_move_to(self, axis: "Axis | AxisHandle", position: float) -> None:
        """Start moving an axis to a position, without waiting (`BMT`).

        Args:
            axis: The axis or handle.
            position: Target, in mm.
        """
        axis = self._resolve_axis(axis)
        raw = self._pos_to_raw(axis, position)
        self._send(f"{self._ax(axis)} BMT {raw:.6g}")

    def _begin_move_by(self, axis: "Axis | AxisHandle", delta: float) -> None:
        """Start moving an axis by a distance, without waiting (`BMB`).

        Args:
            axis: The axis or handle.
            delta: Signed distance, in mm.
        """
        axis = self._resolve_axis(axis)
        raw = self._delta_to_raw(axis, delta)
        self._send(f"{self._ax(axis)} BMB {raw:.6g}")

    def move_to(self, axis: "Axis | AxisHandle", position: float) -> None:
        """Always refuse. A blocking move would tie up the link until it ends.

        Use `GantryController.move_to()`.

        Args:
            axis: Not used.
            position: Not used.

        Raises:
            RuntimeError: Always.
        """
        axis = self._resolve_axis(axis)
        raise RuntimeError(_BLOCKING_MOTION_BANNED.format(blocking="move_to", nonblocking="_begin_move_to"))

    def move_by(self, axis: "Axis | AxisHandle", delta: float) -> None:
        """Always refuse. A blocking move would tie up the link until it ends.

        Use `GantryController.move_to()`.

        Args:
            axis: Not used.
            delta: Not used.

        Raises:
            RuntimeError: Always.
        """
        axis = self._resolve_axis(axis)
        raise RuntimeError(_BLOCKING_MOTION_BANNED.format(blocking="move_by", nonblocking="_begin_move_by"))

    def _jog(self, axis: "Axis | AxisHandle", speed: float) -> float:
        """Start moving an axis at a constant speed until it is stopped (`JOG`).

        Warning:
            The controller does not apply soft limits to a jog.

        Args:
            axis: The axis or handle.
            speed: Signed speed, in mm/s.

        Returns:
            The speed that the controller reports, in mm/s.
        """
        axis = self._resolve_axis(axis)
        raw = self._delta_to_raw(axis, speed)
        return self._delta_to_mm(axis, self._send(f"{self._ax(axis)} JOG {raw:.6g}"))

    def begin_stop(self, axis: "Axis | AxisHandle") -> None:
        """Start slowing an axis to a stop, without waiting (`BST`).

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        self._send(f"{self._ax(axis)} BST")

    def abort(self, axis: "Axis | AxisHandle") -> None:
        """Stop an axis at once, without slowing down first (`ABT`).

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        self._send(f"{self._ax(axis)} ABT")

    def stop(self, axis: "Axis | AxisHandle") -> None:
        """Slow an axis to a stop, and wait until it has stopped (`STP`).

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        self._send(f"{self._ax(axis)} STP")

    def move_is_finished(self, axis: "Axis | AxisHandle") -> bool:
        """Return True if an axis is done moving (`MIF`).

        To wait for a move, use `poll_until_move_finished()` instead of calling this in a
        loop.

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        return bool(self._send(f"{self._ax(axis)} MIF"))

    # ------------------------------------------------------------------
    # Group motion (coordinated multi-axis)
    # ------------------------------------------------------------------

    def init_group(self, *axis_indices: int) -> None:
        """Choose which axes belong to the coordinated group (`INI`).

        Needed before the first group move, and again after the controller restarts.

        Args:
            *axis_indices: Controller numbers of up to six axes, such as `1, 2`.

        Raises:
            ValueError: If there are more than six.
        """
        if len(axis_indices) > 6:
            raise ValueError(
                f"A coordinated group can hold at most 6 axes, got {len(axis_indices)}"
            )
        indices = " ".join(str(i) for i in axis_indices)
        self._send(f"{self._gx()} INI {indices}")

    def _group_begin_move_to(self, *positions: float) -> None:
        """Start a coordinated move to a position, without waiting (`BMT`).

        Args:
            *positions: Target of each group axis, in mm, in the group's order.
        """
        self._send(f"{self._gx()} BMT {self._fmt_params(*self._group_pos_to_raw(*positions))}")

    def _group_begin_move_by(self, *deltas: float) -> None:
        """Start a coordinated move by a distance, without waiting (`BMB`).

        Args:
            *deltas: Signed distance of each group axis, in mm, in the group's order.
        """
        self._send(f"{self._gx()} BMB {self._fmt_params(*self._group_delta_to_raw(*deltas))}")

    def group_move_to(self, *positions: float) -> None:
        """Always refuse. A blocking move would tie up the link until it ends.

        Use `GantryController.move_to()`.

        Args:
            *positions: Not used.

        Raises:
            RuntimeError: Always.
        """
        raise RuntimeError(
            _BLOCKING_MOTION_BANNED.format(blocking="group_move_to", nonblocking="_group_begin_move_to")
        )

    def group_move_by(self, *deltas: float) -> None:
        """Always refuse. A blocking move would tie up the link until it ends.

        Use `GantryController.move_to()`.

        Args:
            *deltas: Not used.

        Raises:
            RuntimeError: Always.
        """
        raise RuntimeError(
            _BLOCKING_MOTION_BANNED.format(blocking="group_move_by", nonblocking="_group_begin_move_by")
        )

    # -- Curve buffer (AMT/AMB/ARC/CLR/LNK/BMC) — CONFIRMED NON-FUNCTIONAL --
    # ------------------------------------------------------------------
    # Do not build on any of the six methods below. Curve-buffer motion is
    # an optional vendor firmware feature this controller does not have
    # installed — link_curve_buffer() (LNK) fails with SnapMotion error 33
    # ("Option Not Present") on real hardware every time, before an ARC
    # segment is ever reached. Confirmed via sandbox/probe_arc.py on
    # 2026-08-25: `C1 LNK` refused outright, no motion occurred.
    #
    # This also explains why none of these mnemonics appear anywhere in
    # the vendor's OEM package (AsciiHelp.chm/BlockHelp.chm/TextHelp.chm,
    # nor any example .DSM) — they were never omitted from documentation,
    # they're gated behind an option this hardware variant doesn't have.
    # The method bodies below were reverse-engineered from the ASCII
    # interpreter's own Pascal source (bk_ar/bk_ln/bk_bm in e.g. "MMC
    # RS232 Ascii Command Interpreter 003.DSM") purely to run that probe;
    # kept here, unused, as a record so a future session doesn't redo this
    # investigation. G2/G3 arcs stay tessellated into ordinary fence-checked
    # line segments in gcode.py — see that module's docstring — which is
    # the only arc-motion path that actually works on this controller.

    def append_move_to(self, *positions: float) -> None:
        """Add a target to the curve buffer (`AMT`). Does not work on this machine.

        The controller lacks the curve buffer option, so a buffered path can never run.

        Args:
            *positions: Target of each group axis, in mm, in the group's order.
        """
        self._send(f"{self._gx()} AMT {self._fmt_params(*self._group_pos_to_raw(*positions))}")

    def append_move_by(self, *deltas: float) -> None:
        """Add a relative move to the curve buffer (`AMB`). Does not work on this machine.

        The controller lacks the curve buffer option, so a buffered path can never run.

        Args:
            *deltas: Signed distance of each group axis, in mm, in the group's order.
        """
        self._send(f"{self._gx()} AMB {self._fmt_params(*self._group_delta_to_raw(*deltas))}")

    def append_arc(self, radius: float, theta: float, phi: float, extra: Optional[float] = None) -> None:
        """Add an arc to the curve buffer (`ARC`). Does not work on this machine.

        The controller lacks the curve buffer option, so a buffered path can never run.
        The geometric meaning of the values is not known, and they are sent without any
        conversion from mm.

        Args:
            radius: First value sent.
            theta: Second value sent.
            phi: Third value sent.
            extra: Fourth value sent, if given.
        """
        if extra is not None:
            self._send(f"{self._gx()} ARC {radius:.6g} {theta:.6g} {phi:.6g} {extra:.6g}")
        else:
            self._send(f"{self._gx()} ARC {radius:.6g} {theta:.6g} {phi:.6g}")

    def clear_curve_buffer(self) -> None:
        """Empty the curve buffer (`CLR`). Does not work on this machine.

        The controller lacks the curve buffer option.
        """
        self._send(f"{self._gx()} CLR")

    def link_curve_buffer(self) -> None:
        """Prepare the curve buffer for motion (`LNK`). Does not work on this machine.

        The controller lacks the curve buffer option and answers with error 33, "Option
        Not Present".
        """
        self._send(f"{self._gx()} LNK")

    def _begin_move_along_curve(self) -> None:
        """Start moving along the curve buffer (`BMC`). Does not work on this machine.

        The controller lacks the curve buffer option.
        """
        self._send(f"{self._gx()} BMC")

    def group_begin_stop(self) -> None:
        """Start slowing the group to a stop, without waiting (`BST`)."""
        self._send(f"{self._gx()} BST")

    def group_abort(self) -> None:
        """Stop the group at once, without slowing down first (`ABT`)."""
        self._send(f"{self._gx()} ABT")

    def group_stop(self) -> None:
        """Slow the group to a stop, and wait until it has stopped (`STP`)."""
        self._send(f"{self._gx()} STP")

    def group_move_is_finished(self) -> bool:
        """Return True if the group is done moving (`MIF`).

        Warning:
            Calling this often during a move makes the controller stop answering. To
            wait for a move, use `poll_until_move_finished()`.
        """
        return bool(self._send(f"{self._gx()} MIF"))

    def group_set_speed(self, value: float) -> float:
        """Set the speed for the group's next moves (`SPD`). It stays set.

        The group has a single speed, converted with the first axis's mm per unit. It is
        wrong if the group's axes do not share that value.

        Args:
            value: Speed, in mm/s.

        Returns:
            The speed that the controller reports, in mm/s.
        """
        raw = self._delta_to_raw(self._group_axes[0], value) if self._group_axes else value
        result = self._send(f"{self._gx()} SPD {raw:.6g}")
        return self._delta_to_mm(self._group_axes[0], result) if self._group_axes else result

    def group_get_speed(self) -> float:
        """Read the group's speed setting (`SPD`).

        Returns:
            Speed, in mm/s, converted with the first axis's mm per unit.
        """
        result = self._send(f"{self._gx()} SPD")
        return self._delta_to_mm(self._group_axes[0], result) if self._group_axes else result

    def group_set_accel(self, value: float) -> float:
        """Set the group's acceleration (`ACL`). It stays set.

        Args:
            value: Acceleration, in mm/s², converted with the first axis's mm per unit.

        Returns:
            The acceleration that the controller reports, in mm/s².
        """
        raw = self._delta_to_raw(self._group_axes[0], value) if self._group_axes else value
        result = self._send(f"{self._gx()} ACL {raw:.6g}")
        return self._delta_to_mm(self._group_axes[0], result) if self._group_axes else result

    def group_get_accel(self) -> float:
        """Read the group's acceleration setting (`ACL`).

        Returns:
            Acceleration, in mm/s², converted with the first axis's mm per unit.
        """
        result = self._send(f"{self._gx()} ACL")
        return self._delta_to_mm(self._group_axes[0], result) if self._group_axes else result

    def group_set_decel(self, value: float) -> float:
        """Set the group's deceleration (`DCL`). It stays set.

        Args:
            value: Deceleration, in mm/s², converted with the first axis's mm per unit.

        Returns:
            The deceleration that the controller reports, in mm/s².
        """
        raw = self._delta_to_raw(self._group_axes[0], value) if self._group_axes else value
        result = self._send(f"{self._gx()} DCL {raw:.6g}")
        return self._delta_to_mm(self._group_axes[0], result) if self._group_axes else result

    def group_get_decel(self) -> float:
        """Read the group's deceleration setting (`DCL`).

        Returns:
            Deceleration, in mm/s², converted with the first axis's mm per unit.
        """
        result = self._send(f"{self._gx()} DCL")
        return self._delta_to_mm(self._group_axes[0], result) if self._group_axes else result

    def group_set_actual_position(self, *positions: float) -> None:
        """Declare the present position of every group axis without moving (`ACP`).

        Args:
            *positions: Position of each group axis, in mm, in the group's order.
        """
        self._send(f"{self._gx()} ACP {self._fmt_params(*self._group_pos_to_raw(*positions))}")

    # ------------------------------------------------------------------
    # Capture mechanism — precise limit-switch / event position latching
    # ------------------------------------------------------------------

    def set_capture_source(self, axis: "Axis | AxisHandle", source_index: int) -> None:
        """Choose the input that triggers an axis's position capture (`SCS`).

        Args:
            axis: The axis or handle.
            source_index: Number of the digital input.
        """
        axis = self._resolve_axis(axis)
        self._send(f"{self._ax(axis)} SCS {source_index}")

    def set_capture_trip(self, axis: "Axis | AxisHandle", trip_on_high: bool) -> None:
        """Choose which input level triggers an axis's position capture (`SCT`).

        Args:
            axis: The axis or handle.
            trip_on_high: True to trigger when the input reads high, False when low.
        """
        axis = self._resolve_axis(axis)
        val = 1 if trip_on_high else 0
        self._send(f"{self._ax(axis)} SCT {val}")

    def arm_capture(self, axis: "Axis | AxisHandle") -> None:
        """Clear an axis's last capture and wait for the next one (`AIC`).

        When the input triggers, the controller records the axis's position at that
        moment. Choose the input and level first.

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        self._send(f"{self._ax(axis)} AIC")

    def get_capture_bit(self, axis: "Axis | AxisHandle") -> bool:
        """Return the present level of an axis's capture input (`CAB`).

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        return bool(self._send(f"{self._ax(axis)} CAB"))

    def get_capture_position(self, axis: "Axis | AxisHandle") -> float:
        """Read the position recorded by the last capture (`CAP`).

        Only meaningful if `capture_has_tripped()` is True.

        Args:
            axis: The axis or handle.

        Returns:
            Position, in mm.
        """
        axis = self._resolve_axis(axis)
        return self._pos_to_mm(axis, self._send(f"{self._ax(axis)} CAP"))

    def capture_has_tripped(self, axis: "Axis | AxisHandle") -> bool:
        """Return True if the capture has triggered since it was armed (`CAT`).

        Args:
            axis: The axis or handle.
        """
        axis = self._resolve_axis(axis)
        return bool(self._send(f"{self._ax(axis)} CAT"))

    # ------------------------------------------------------------------
    # Digital IO — brakes and general-purpose inputs/outputs
    # ------------------------------------------------------------------

    def read_input_bit(self, index: int, timeout: Optional[float] = None) -> bool:
        """Read a digital input (`INB`).

        Args:
            index: Number of the input. This controller has inputs 1 to 8.
            timeout: Seconds to wait for the answer. None uses the connection's default.

        Returns:
            True if the input is high.

        Raises:
            TypeError: If `index` is not an integer.
            SnapMotionError: If the controller has no such input (error 31).
        """
        if isinstance(index, bool) or not isinstance(index, int):
            # A string like "INB 3" used to go out as "INB INB 3" and come
            # back as an opaque escape 31 (Parameter Out Of Range).
            raise TypeError(f"read_input_bit() takes the input number, e.g. 3 — got {index!r}")
        return bool(self._send(f"INB {index}", timeout=timeout))

    def read_home_switch(self, axis: "Axis | AxisHandle", io_map: IOMap) -> bool:
        """Read the level of an axis's home switch.

        This is the electrical level. On this machine, a triggered home switch reads low,
        which is False.

        Args:
            axis: The axis or handle. Theta has no home switch.
            io_map: Wiring of the switches.

        Returns:
            True if the input is high.

        Raises:
            ValueError: If the axis has no home switch or `io_map` has no channel for it.
        """
        axis = self._resolve_axis(axis)
        if axis == X_AXIS:
            index = io_map.x_home_input
        elif axis == Y_AXIS:
            index = io_map.y_home_input
        elif axis == Z_AXIS:
            index = io_map.z_home_input
        else:
            raise ValueError(f"Axis {axis.name} has no home switch")
        if index is None:
            raise ValueError(
                f"io_map.{axis.name.lower()}_home_input is not set — probe the native INB channel first"
            )
        return self.read_input_bit(index)

    def read_limit_switch(
        self, axis: "Axis | AxisHandle", io_map: IOMap, timeout: Optional[float] = None
    ) -> bool:
        """Read the level of an axis's limit switch.

        This is the electrical level, not whether the switch is triggered.

        Args:
            axis: The axis or handle.
            io_map: Wiring of the switches.
            timeout: Seconds to wait for the answer. None uses the connection's default.

        Returns:
            True if the input is high.

        Raises:
            ValueError: If `io_map` has no channel for the axis.
            NotImplementedError: For Theta, whose switch cannot be read with ASCII
                commands on this machine.
        """
        axis = self._resolve_axis(axis)
        if axis == X_AXIS:
            index = io_map.x_limit_input
        elif axis == Y_AXIS:
            index = io_map.y_limit_input
        elif axis == Z_AXIS:
            index = io_map.z_limit_input
        elif axis == THETA_AXIS:
            if io_map.theta_limit_input is None:
                raise NotImplementedError(
                    "Theta's limit switch lives on the responder node's own input bank "
                    "(TNamedIO ModuleNumber=1, index 2 in eab-2026-07-16/17.dsm) and "
                    "is not reachable via the plain ASCII INB command from the "
                    "commander — there is no node-scoped addressing in this "
                    "firmware's ASCII grammar. Needs Named IO GUI config or the "
                    "Binary Commands node protocol to expose this value; see "
                    "docs/MACRON_GANTRY.md on the archive/docs-pre-rework branch."
                )
            index = io_map.theta_limit_input
        else:
            raise ValueError(f"Unknown axis {axis.name}")
        if index is None:
            raise ValueError(
                f"io_map.{axis.name.lower()}_limit_input is not set — probe the native INB channel first"
            )
        return self.read_input_bit(index, timeout=timeout)

    def set_output_bit(self, index: int, state: bool) -> None:
        """Switch a digital output (`SOB`).

        Warning:
            The brakes are on these outputs. See `IOMap`.

        Args:
            index: Number of the output.
            state: True to switch it on.
        """
        val = 1 if state else 0
        self._send(f"SOB {index} {val}")

    def read_iso_input(self, index: int) -> bool:
        """Read an input on an isolated I/O board (`ISI`). This machine has no such board.

        Args:
            index: Number of the input.

        Returns:
            True if the input is high.
        """
        return bool(self._send(f"ISI {index}"))

    def set_iso_output(self, index: int, state: bool) -> None:
        """Switch an output on an isolated I/O board (`ISO`). This machine has no such board.

        Args:
            index: Number of the output.
            state: True to switch it on.
        """
        val = 1 if state else 0
        self._send(f"ISO {index} {val}")

    # ------------------------------------------------------------------
    # Brake control helpers (uses IOMap indices)
    # ------------------------------------------------------------------

    def disengage_brake(self, axis: "Axis | AxisHandle", io_map: IOMap) -> None:
        """Release the brake on Y or Z. Does nothing for other axes.

        Warning:
            Switch the motor on first. Z can drop if neither the motor nor the brake is
            holding it.

        Args:
            axis: The axis or handle.
            io_map: Wiring of the brakes. Switching the output on releases the brake.

        Raises:
            ValueError: If `io_map` has no channel for the brake.
        """
        axis = self._resolve_axis(axis)
        if axis == Y_AXIS:
            if io_map.y_brake_output is None:
                raise ValueError("io_map.y_brake_output is not set — probe the native SOB channel first")
            self.set_output_bit(io_map.y_brake_output, True)
        elif axis == Z_AXIS:
            if io_map.z_brake_output is None:
                raise ValueError("io_map.z_brake_output is not set — probe the native SOB channel first")
            self.set_output_bit(io_map.z_brake_output, True)

    def engage_brake(self, axis: "Axis | AxisHandle", io_map: IOMap) -> None:
        """Apply the brake on Y or Z. Does nothing for other axes.

        Do not move the axis while its brake is on, because the motor would stall.

        Args:
            axis: The axis or handle.
            io_map: Wiring of the brakes. Switching the output off applies the brake.

        Raises:
            ValueError: If `io_map` has no channel for the brake.
        """
        axis = self._resolve_axis(axis)
        if axis == Y_AXIS:
            if io_map.y_brake_output is None:
                raise ValueError("io_map.y_brake_output is not set — probe the native SOB channel first")
            self.set_output_bit(io_map.y_brake_output, False)
        elif axis == Z_AXIS:
            if io_map.z_brake_output is None:
                raise ValueError("io_map.z_brake_output is not set — probe the native SOB channel first")
            self.set_output_bit(io_map.z_brake_output, False)

    # ------------------------------------------------------------------
    # Full axis state snapshot
    # ------------------------------------------------------------------

    def read_axis_state(self, axis: "Axis | AxisHandle") -> AxisState:
        """Read everything the controller reports about an axis, for troubleshooting.

        A value that cannot be read keeps its default, and its error goes into
        `AxisState.errors`. Sends 14 queries, so don't call it during a move.

        Args:
            axis: The axis or handle.

        Returns:
            The snapshot.
        """
        axis = self._resolve_axis(axis)
        state = AxisState()
        queries: Dict[str, Callable[[], Any]] = {
            "actual_position": lambda: self.get_actual_position(axis),
            "commanded_position": lambda: self.get_commanded_position(axis),
            "destination_position": lambda: self.get_destination_position(axis),
            "encoder_position": lambda: self.get_encoder_position(axis),
            "speed": lambda: self.get_speed(axis),
            "accel": lambda: self.get_accel(axis),
            "decel": lambda: self.get_decel(axis),
            "motor_on": lambda: self.get_motor(axis),
            # "enabled" deliberately absent — ENA is banned, see _ENA_BANNED
            "move_is_finished": lambda: self.move_is_finished(axis),
            "capture_bit": lambda: self.get_capture_bit(axis),
            "capture_position": lambda: self.get_capture_position(axis),
            "capture_has_tripped": lambda: self.capture_has_tripped(axis),
            "negative_limit": lambda: self.get_negative_limit(axis),
            "positive_limit": lambda: self.get_positive_limit(axis),
        }
        for field_name, query in queries.items():
            try:
                setattr(state, field_name, query())
            except SnapMotionError as exc:
                state.errors[field_name] = str(exc)
        return state

    # ------------------------------------------------------------------
    # Startup sequence
    # ------------------------------------------------------------------

    def startup(self, axes: tuple[Axis, ...] = ALL_AXES) -> None:
        """Switch motors on. Brakes are left as they are.

        Args:
            axes: The axes to switch on.
        """
        for axis in axes:
            self.set_motor(axis, True)
            logger.debug("Motor enabled: %s", axis.name)

    def shutdown(self, axes: tuple[Axis, ...] = ALL_AXES, io_map: Optional[IOMap] = None) -> None:
        """Abort all motion, apply the brakes, then switch the motors off.

        Errors are logged and never stop the remaining steps.

        Args:
            axes: The axes to abort and switch off.
            io_map: Wiring of the brakes. With None, no brake is applied.
        """
        for axis in axes:
            try:
                self.abort(axis)
            except Exception as exc:
                logger.error("shutdown: could not abort %s: %s", axis.name, exc)
        if io_map:
            for axis in (Y_AXIS, Z_AXIS):
                try:
                    self.engage_brake(axis, io_map)
                except ValueError:
                    pass
                except Exception as exc:
                    logger.error("shutdown: could not engage %s's brake: %s", axis.name, exc)
        for axis in axes:
            try:
                self.set_motor(axis, False)
            except Exception as exc:
                logger.error("shutdown: could not disable %s's motor: %s", axis.name, exc)


# ---------------------------------------------------------------------------
# Per-axis convenience handle
# ---------------------------------------------------------------------------


class AxisHandle:
    """One gantry axis: reading, settings, brake and stopping.

    Get one from the gantry, such as `lab.gantry.y`. It has no methods that start
    motion. Use `GantryController.move_to()`, which checks the fences.

    Linear axes are in mm, mm/s and mm/s². Theta is in the controller's own units.
    """

    def __init__(
        self,
        cmd: MMCCommands,
        axis: Axis,
        io_map: Optional[IOMap] = None,
    ):
        """Wrap one axis. Nothing is sent.

        Args:
            cmd: Command interface to use.
            axis: The axis.
            io_map: Wiring of the brakes and switches. None uses the default `IOMap`.
        """
        self._cmd = cmd
        self._axis = axis
        self._io_map = io_map or IOMap()

    @property
    def name(self) -> str:
        """The axis's name, such as `"Y"`."""
        return self._axis.name

    @property
    def index(self) -> int:
        """The controller's number for the axis."""
        return self._axis.index

    # -- speed / accel / decel -----------------------------------------

    def get_speed(self) -> float:
        """Return the speed setting, in mm/s."""
        return self._cmd.get_speed(self._axis)

    def set_speed(self, value: float) -> float:
        """Set the speed for the axis's next moves. It stays set.

        Args:
            value: Speed, in mm/s.

        Returns:
            The speed that the controller reports, in mm/s.
        """
        return self._cmd.set_speed(self._axis, value)

    def get_accel(self) -> float:
        """Return the acceleration setting, in mm/s²."""
        return self._cmd.get_accel(self._axis)

    def set_accel(self, value: float) -> float:
        """Set the acceleration. It stays set.

        Args:
            value: Acceleration, in mm/s².

        Returns:
            The acceleration that the controller reports, in mm/s².
        """
        return self._cmd.set_accel(self._axis, value)

    def get_decel(self) -> float:
        """Return the deceleration setting, in mm/s²."""
        return self._cmd.get_decel(self._axis)

    def set_decel(self, value: float) -> float:
        """Set the deceleration. It stays set.

        Args:
            value: Deceleration, in mm/s².

        Returns:
            The deceleration that the controller reports, in mm/s².
        """
        return self._cmd.set_decel(self._axis, value)

    # -- position --------------------------------------------------------

    def get_position(self) -> float:
        """Return where the controller believes the axis is, in mm.

        This follows the commanded motion. For the measured position, see
        `get_encoder_position()`.
        """
        return self._cmd.get_actual_position(self._axis)

    def get_commanded_position(self) -> float:
        """Return the most recent commanded position, in mm."""
        return self._cmd.get_commanded_position(self._axis)

    def get_destination_position(self) -> float:
        """Return the target of the current or last move, in mm."""
        return self._cmd.get_destination_position(self._axis)

    def get_encoder_position(self) -> float:
        """Return the position measured by the encoder, in mm."""
        return self._cmd.get_encoder_position(self._axis)

    def get_negative_limit(self) -> float:
        """Return the lower soft limit, in mm."""
        return self._cmd.get_negative_limit(self._axis)

    def get_positive_limit(self) -> float:
        """Return the upper soft limit, in mm."""
        return self._cmd.get_positive_limit(self._axis)

    # -- motor -------------------------------------------------------------
    # No enable/disable-drive (ENA) counterpart: addressing ENA on a
    # responder-node axis crashes the controller — see _ENA_BANNED. MTR is
    # the whole story here, and the axes are drive-enabled at power-up by
    # the controller's own DSM program anyway.

    def enable(self) -> None:
        """Switch the motor on. The brake is left as it is."""
        self._cmd.set_motor(self._axis, True)

    def disable(self) -> None:
        """Switch the motor off.

        Warning:
            The motor then holds nothing. Engage the brake first on Y or Z.

            The gantry is not told about this, so it will still accept moves, which
            change the recorded position while the axis stands still. Use
            `GantryController.disable()` to have moves refused.
        """
        self._cmd.set_motor(self._axis, False)

    def get_motor(self) -> bool:
        """Return True if the motor is on."""
        return self._cmd.get_motor(self._axis)

    # -- stopping (never gated) ------------------------------------------

    def stop(self) -> None:
        """Slow the axis to a stop, and wait until it has stopped. Always allowed."""
        self._cmd.stop(self._axis)

    def abort(self) -> None:
        """Stop the axis at once, without slowing down first. Always allowed."""
        self._cmd.abort(self._axis)

    def is_move_finished(self) -> bool:
        """Return True if the axis is done moving."""
        return self._cmd.move_is_finished(self._axis)

    def state(self) -> AxisState:
        """Read everything the controller reports about the axis, for troubleshooting.

        Returns:
            The snapshot. See `MMCCommands.read_axis_state()`.
        """
        return self._cmd.read_axis_state(self._axis)

    # -- brakes (Y/Z only) -------------------------------------------------

    def _require_brake(self) -> None:
        """Raise unless this axis has a brake.

        Raises:
            ValueError: If the axis is not Y or Z.
        """
        if self._axis not in (Y_AXIS, Z_AXIS):
            raise ValueError(
                f"Axis {self._axis.name!r} has no brake — only Y and Z do "
                "(see IOMap in commands.py)"
            )

    def disengage_brake(self) -> None:
        """Release the axis's brake.

        Warning:
            Switch the motor on first. Z can drop if neither the motor nor the brake is
            holding it.

        Raises:
            ValueError: If the axis is not Y or Z, or its brake channel is not set.
        """
        self._require_brake()
        self._cmd.disengage_brake(self._axis, self._io_map)

    def engage_brake(self) -> None:
        """Apply the axis's brake.

        Do not move the axis while its brake is on, because the motor would stall.

        Raises:
            ValueError: If the axis is not Y or Z, or its brake channel is not set.
        """
        self._require_brake()
        self._cmd.engage_brake(self._axis, self._io_map)

    # -- home / limit switches ---------------------------------------------

    def read_home_switch(self) -> bool:
        """Read the electrical level of the home switch.

        Returns:
            True if the input is high. On this machine a triggered switch reads low.

        Raises:
            ValueError: If the axis has no home switch or its channel is not set.
        """
        return self._cmd.read_home_switch(self._axis, self._io_map)

    def read_limit_switch(self) -> bool:
        """Read the electrical level of the limit switch.

        Returns:
            True if the input is high.

        Raises:
            ValueError: If the axis's channel is not set.
            NotImplementedError: For Theta, whose switch cannot be read on this machine.
        """
        return self._cmd.read_limit_switch(self._axis, self._io_map)
