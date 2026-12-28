"""Step jog: one pendant wheel click, one fixed gantry step (laguna#74).

Moves use ``GantryController.step_unfenced()``: **no fence check**. The
controller's soft limits (NLT/PLT) still apply, as do ``safe_mode`` and the
halt latch.

The rule everything here serves: motion never outlives the operator's hand by
more than the one step in progress. Clicks are never queued or summed, and any
click that could be old (made during a move, or while nobody was polling) is
thrown away.

With the axis knob on A the wheel moves nothing; it steps the move speed up or
down instead, never above the maximum the caller gave. The LCD's first row then
shows the speed and the second the maximum, both in m/s.

This is not yet the whole safety story: arming preconditions, pendant Stop and
Reset, and the soft-limit override are laguna#75. ``enable()`` is only the
minimal gate so that nothing moves until a script or the REPL asks for it.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any, Collection

from ..robot.macron.connection import SnapMotionError
from ..robot.macron.halt import MotionHalted
from ..robot.motion_arbiter import MotionBusyError
from .events import (
    STEP_SIZE_M,
    AxisChanged,
    Button,
    ButtonPressed,
    Connected,
    Disconnected,
    DisplayMode,
    Event,
    PendantInput,
    WheelTurned,
)

logger = logging.getLogger(__name__)

_MM_PER_M = 1000.0
_AXES = ("X", "Y", "Z")
_SPEED_KNOB_AXIS = "A"
#: Selectable speeds in mm/s; those above the caller's maximum are not offered.
_SPEED_LADDER_MM_S = (0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0)
#: A gap between polls longer than this means buffered clicks may be old.
_STALE_POLL_S = 0.5


class StepJogController:
    """Turns pendant wheel clicks into single fixed-size gantry steps."""

    def __init__(
        self,
        pendant: PendantInput,
        gantry: Any,
        speed_mm_s: float,
        max_speed_mm_s: float,
        inverted_axes: Collection[str] = (),
    ) -> None:
        """Set up, disabled.

        Args:
            pendant: An already connected pendant driver.
            gantry: A ``GantryController``.
            speed_mm_s: Speed of steps after each ``enable()``. It stays set on
                the axis afterwards, as with any ``speed=`` gantry move.
            max_speed_mm_s: Highest speed the pendant can select. Neither speed
                has a default on purpose: they are motion limits.
            inverted_axes: Axes whose wheel direction is reversed.

        Raises:
            ValueError: A speed is not positive and finite, the starting speed
                exceeds the maximum, or an axis is unknown.
        """
        for name, value in (("speed_mm_s", speed_mm_s), ("max_speed_mm_s", max_speed_mm_s)):
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f"{name} must be positive, got {value!r}")
        if speed_mm_s > max_speed_mm_s:
            raise ValueError(f"speed_mm_s {speed_mm_s} exceeds max_speed_mm_s {max_speed_mm_s}")
        unknown = set(inverted_axes) - set(_AXES)
        if unknown:
            raise ValueError(f"unknown axes to invert: {sorted(unknown)}")
        self._pendant = pendant
        self._gantry = gantry
        self._start_speed = speed_mm_s
        self._speed = speed_mm_s
        self._max_speed = max_speed_mm_s
        self._axis: str | None = None
        self._inverted = frozenset(inverted_axes)
        self._enabled = False
        self._interruptions = 0
        self._mode = DisplayMode.CON
        self._move: Any = None
        self._coords_m = [0.0, 0.0, 0.0]
        self._last_poll = -math.inf
        self._disabled_reason = "never enabled"
        self._last_error: str | None = None

    @property
    def enabled(self) -> bool:
        """True while wheel clicks may move the gantry (in step mode)."""
        return self._enabled

    def enable(self) -> None:
        """Let the pendant move the gantry. The operator must then press Step.

        Raises:
            RuntimeError: No report has been received from the pendant.
        """
        self.disable("re-enabling")  # a refusal below must not leave an old enable live
        self._interruptions = self._gantry.motion_interruptions
        self._pendant.read(0.0)  # anything clicked before now does not count
        if not self._pendant.connected:
            raise RuntimeError("pendant not connected: turn a knob on it, then enable()")
        self._enabled = True
        self._mode = DisplayMode.CON
        self._speed = self._start_speed
        self._last_poll = -math.inf  # the first poll only clears the backlog
        self._last_error = None
        self._refresh_display()
        logger.info("Step jog enabled; press Step on the pendant")

    def disable(self, reason: str = "disable()") -> None:
        """Stop acting on the wheel. A step already in progress still finishes."""
        if self._enabled:
            logger.info("Step jog disabled: %s", reason)
        self._enabled = False
        self._disabled_reason = reason

    def get_status(self) -> dict:
        """Return the controller state."""
        return {
            "enabled": self._enabled,
            "mode": self._mode.name,
            "moving": self._move is not None and not self._move.done,
            "speed_mm_s": self._speed,
            "disabled_reason": None if self._enabled else self._disabled_reason,
            "last_error": self._last_error,
        }

    def run(self, stop: threading.Event, poll_s: float = 0.05) -> None:
        """Poll until ``stop`` is set, then disable."""
        try:
            while not stop.is_set():
                self.update(poll_s)
        finally:
            self.disable("run loop ended")

    def update(self, timeout_s: float = 0.05) -> None:
        """Handle whatever the pendant has sent; start at most one step.

        Not thread-safe: call ``enable()`` and ``update()``/``run()`` from one thread.
        """
        stale = time.monotonic() - self._last_poll > _STALE_POLL_S
        busy = self._move is not None
        if busy and self._move.done:
            self._finish_move()
            timeout_s = 0.0  # just empty the backlog built up during the move
        events = self._pendant.read(timeout_s)
        self._last_poll = time.monotonic()
        self._handle(events, may_move=not (busy or stale))

    def _handle(self, events: list[Event], may_move: bool) -> None:
        redraw = False
        if self._enabled and self._gantry.motion_interruptions != self._interruptions:
            self.disable("the gantry was halted, disconnected or put in safe_mode")
        # A loss anywhere in the batch voids its clicks, even ones sent before it.
        may_move = may_move and not any(isinstance(e, Disconnected) for e in events)
        for event in events:
            match event:
                case Disconnected(reason=reason):
                    self.disable(reason.value)
                case Connected():
                    redraw = True
                case AxisChanged(axis=axis):
                    self._axis, redraw = axis, True
                case ButtonPressed(button=Button.STEP):
                    self._mode, redraw = DisplayMode.STEP, True
                case ButtonPressed(button=Button.CONTINUOUS):
                    self._mode, redraw = DisplayMode.CON, True
                case WheelTurned(axis="A") if may_move and self._enabled:
                    self._change_speed(event.ticks)
                    may_move, redraw = False, True
                case WheelTurned() if may_move:
                    if self._step(event):
                        may_move = False  # one step per poll, however many reports
        if redraw:
            self._draw()

    def _step(self, click: WheelTurned) -> bool:
        """Start one step for this click if allowed. True if a move started."""
        if not (self._enabled and self._mode is DisplayMode.STEP and self._pendant.connected):
            return False
        if click.axis not in _AXES or click.speed not in STEP_SIZE_M:
            return False
        direction = 1 if click.ticks > 0 else -1
        if click.axis in self._inverted:
            direction = -direction
        step_mm = direction * STEP_SIZE_M[click.speed] * _MM_PER_M
        try:
            self._move = self._gantry.step_unfenced(click.axis, step_mm, speed=self._speed)
        except MotionBusyError as exc:
            self._report(exc)
            return False
        except (SnapMotionError, MotionHalted) as exc:
            self._report(exc)
            self.disable(str(exc))
            return False
        return True

    def _change_speed(self, ticks: int) -> None:
        """Go one rung up or down the speed ladder, however far the wheel spun."""
        rungs = [r for r in _SPEED_LADDER_MM_S if r < self._max_speed] + [self._max_speed]
        if ticks > 0:
            self._speed = next((r for r in rungs if r > self._speed), self._max_speed)
        else:
            self._speed = next((r for r in reversed(rungs) if r < self._speed), self._speed)
        logger.info("Step jog speed set to %g mm/s", self._speed)

    def _finish_move(self) -> None:
        error, self._move = self._move.error, None
        if error is not None:
            self._report(error)
            self.disable(f"move failed: {error}")
        self._refresh_display()

    def _refresh_display(self) -> None:
        try:
            self._coords_m = [
                self._gantry.cmd.get_actual_position(self._gantry.axis(name)) / _MM_PER_M
                for name in _AXES
            ]
        except SnapMotionError as exc:
            self._report(exc)
            self.disable(f"could not read position: {exc}")
        self._draw()

    def _draw(self) -> None:
        values = self._coords_m
        if self._axis == _SPEED_KNOB_AXIS:
            values = [self._speed / _MM_PER_M, self._max_speed / _MM_PER_M, 0.0]
        self._pendant.write_display(self._mode, values)

    def _report(self, error: BaseException) -> None:
        self._last_error = str(error)
        logger.warning("Step jog: %s", error)
