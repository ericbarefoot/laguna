"""Step jogging and safety buttons on the wireless pendant.

One click of the wheel moves one axis by one step. `arm()` must first be called
at the keyboard, then Macro-1 on the pendant starts manual mode. The speed knob
sets the step: 1, 10, 100 or 1000 mm. With the axis knob on A, the wheel
changes the speed instead.

Warning:
    Pendant steps are not checked against the exclusion zones (fences). The
    controller's soft limits still apply, unless they are switched off with
    Fn + Macro-10.

These buttons work as long as the pendant is polled, armed or not:

| Button | Effect |
| --- | --- |
| Start/Pause | Pause. Pressed again, resume. |
| Stop | Stop and end the run. Needs Reset. |
| Fn + Stop | E-stop. Needs Reset. |
| Reset | Turn a stop or e-stop into a pause, with the gantry in safe mode. |

In manual mode, Start/Pause stops the step and switches the wheel off.
Pressed again, it switches the wheel back on.

Start does not resume a pause that the pendant did not make. The operator must
first enter and leave manual mode with Macro-1, or resume at the keyboard.

Warning:
    These buttons depend on a radio link and on this program. They do not
    replace the hardware e-stop.

The label on the screen shows the state:

| Label | Meaning |
| --- | --- |
| STP | The wheel moves the gantry. |
| CON | Manual mode, with the wheel off. |
| a percentage | Not in manual mode. |
| RESET | Stopped or e-stopped. Press Reset. |

Old input never causes motion. Clicks are not queued, and those made during a
step are dropped. Halt buttons always count, however old the press.

One thread reads the pendant and another talks to the gantry, so a slow
command cannot delay a Stop.
"""

from __future__ import annotations

import contextlib
import logging
import math
import threading
import time
from collections import deque
from typing import Any, Callable, Collection

from ..robot.macron.connection import SnapMotionError, SoftLimitExceeded
from ..robot.macron.halt import MotionHalted
from ..robot.motion_arbiter import MotionBusyError
from .events import (
    STEP_SIZE_M,
    AxisChanged,
    Button,
    ButtonPressed,
    ButtonReleased,
    Connected,
    Disconnected,
    DisplayMode,
    Event,
    PendantInput,
    WheelTurned,
)
from .rig_controls import ESTOP, PAUSE, STOP, RigControls

logger = logging.getLogger(__name__)

_MM_PER_M = 1000.0
_AXES = ("X", "Y", "Z")
_SPEED_KNOB_AXIS = "A"
#: Selectable speeds in mm/s; those above the caller's maximum are not offered.
_SPEED_LADDER_MM_S = (0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0)
#: A gap between polls longer than this means buffered input may be old.
_STALE_POLL_S = 0.5
#: Resume and Reset are ignored this soon after a halt button, so that a
#: double press of Start/Pause cannot restart what it just paused.
_HALT_SETTLE_S = 1.0
#: One position query per this interval; see "Move-completion polling" in commands.py.
_POSITION_POLL_S = 0.5
#: Send the screen again this often: it travels by radio and may not arrive.
_REDRAW_S = 0.3
#: After a cut-short step, keep watching that axis this long: it is still slowing down.
_SETTLE_WATCH_S = 5.0
#: How long close() waits for a step in progress.
_CLOSE_WAIT_S = 5.0
#: The controller cuts SPD to three decimals of its raw unit, so a speed reads
#: back up to 0.001 lower than it was set.
_SPEED_READBACK_RAW = 0.002
#: Between attempts to put axis speeds back.
_SPEED_RETRY_S = 5.0


class StepJogController:
    """Moves the gantry in steps from a pendant, and runs its safety buttons.

    `JoystickSubsystem` creates this for a lab.

    Example:
        >>> jog = StepJogController(pendant, gantry, speed_mm_s=10, max_speed_mm_s=50)
        >>> jog.start()   # the safety buttons work from here
        >>> jog.arm()     # now Macro-1 can start manual mode
        >>> jog.close()
    """

    def __init__(
        self,
        pendant: PendantInput,
        gantry: Any,
        speed_mm_s: float,
        max_speed_mm_s: float,
        inverted_axes: Collection[str] = (),
        lab: Any = None,
    ) -> None:
        """Create the controller. It does nothing until it is polled.

        Args:
            pendant: Pendant driver. Connect it separately.
            gantry: The gantry to move.
            speed_mm_s: Speed of the steps at the start, in mm/s.
            max_speed_mm_s: Highest speed that the pendant can select, in mm/s.
            inverted_axes: Axes that move the other way for the same wheel direction.
            lab: The `FlumeLab`. With one, the buttons halt the whole rig and events
                are logged.

        Raises:
            ValueError: If a speed is not positive, the speed is above the maximum, or
                an axis is unknown.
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
        self._rig = RigControls(gantry, lab)
        self._fitted = [name for name in _AXES if self._has_axis(name)]
        self._speed = speed_mm_s
        self._max_speed = max_speed_mm_s
        self._inverted = frozenset(inverted_axes)

        self._lock = threading.RLock()  # one of: acting on input, arm(), disarm()
        self._input_lock = threading.Lock()  # reading the pendant; taken after _lock
        #: Batches read but not acted on, as (read at, stale, [(event, chord)]).
        self._inbox: deque[tuple[float, bool, list[tuple[Event, str | None]]]] = deque()
        self._input_ready = threading.Event()
        self._thread: threading.Thread | None = None
        self._closing = threading.Event()

        self._armed = False
        self._armed_losses = 0  # the gantry's permission_losses when armed
        self._disarm_reason = "never armed"
        self._manual = False
        self._suspended = False  # manual mode, but Start/Pause has switched the wheel off
        self._manual_ended = "never started"
        self._interruptions = 0  # the gantry's count when the wheel last became live
        # Set by other threads, carried out by _check_permission():
        self._disarm_request: str | None = None
        self._leave_request: str | None = None
        self._suspend_request = False
        self._suspend_sent = False  # its pause is on its way, so _halting covers it
        self._online_request: str | None = None  # "paused" or "resumed": what the rig is to be
        self._was_paused = False  # when manual mode started: not Start/Pause's to resume
        #: Axis speeds to put back after manual mode: name -> (before, those the pendant set).
        self._borrowed: dict[str, tuple[float, set[float]]] = {}
        self._speed_retry_at = -math.inf
        self._last_error: str | None = None
        self._mode = DisplayMode.CON
        self._dirty = False  # LCD needs a redraw
        self._drawn: tuple[DisplayMode, bool, int] | None = None
        self._drawn_at = -math.inf
        self._axis: str | None = None
        self._held: set[Button] = set()
        self._move: Any = None
        self._coords_m = [0.0, 0.0, 0.0]
        self._last_query = -math.inf
        self._next_axis = 0
        self._moved_axis: str | None = None
        self._watch_until = -math.inf
        self._last_poll = -math.inf
        self._restore_due = False
        self._halts: list[threading.Thread] = []
        self._recovery: threading.Thread | None = None
        self._last_halt = -math.inf

    def _has_axis(self, name: str) -> bool:
        try:
            self._gantry.axis(name)
        except ValueError:
            return False
        return True

    # -- polling -----------------------------------------------------------

    def start(self, poll_s: float = 0.05) -> None:
        """Poll the pendant in the background. The safety buttons work from here.

        Does nothing if polling already runs.

        Args:
            poll_s: Longest wait for input, in seconds.
        """
        if self._thread is not None and self._thread.is_alive():
            return
        self._closing.clear()
        self._thread = threading.Thread(
            target=self.run, args=(self._closing, poll_s), daemon=True, name="pendant"
        )
        self._thread.start()

    def close(self) -> None:
        """Stop polling and disarm. The safety buttons no longer work after this.

        If a step is in progress, the gantry is paused and stays paused. Soft limits
        and axis speeds are put back.
        """
        self._closing.set()
        thread, self._thread = self._thread, None
        if thread is None:
            self._wind_down("closed")
            return
        thread.join(4 * _CLOSE_WAIT_S)
        if thread.is_alive():
            logger.critical("Pendant did not shut down; the gantry may still be moving")

    def run(self, stop: threading.Event, poll_s: float = 0.05) -> None:
        """Poll the pendant until told to stop, then shut down as `close()` describes.

        `start()` runs this in the background.

        Args:
            stop: Set this to end polling.
            poll_s: Longest wait for input, in seconds.
        """
        reading_done = threading.Event()
        reader = threading.Thread(
            target=self._read_until, args=(reading_done, poll_s), daemon=True, name="pendant-reader"
        )
        reader.start()
        logger.info("Pendant safety buttons are live")
        try:
            while not stop.is_set():
                self._input_ready.wait(poll_s)
                self._input_ready.clear()
                try:
                    with self._lock:
                        self._act(busy=self._note_finished_move())
                except Exception as exc:
                    logger.exception("Pendant update failed")
                    self.request_disarm(f"internal error: {exc!r}")
                    stop.wait(poll_s)
                stop.wait(0.001)  # let a waiting arm()/disarm() have the lock
        finally:
            self._wind_down("polling ended")  # with the buttons still live
            reading_done.set()
            reader.join(_CLOSE_WAIT_S)
            logger.warning("Pendant safety buttons are no longer live")

    def _read_until(self, done: threading.Event, poll_s: float) -> None:
        while not done.is_set():
            try:
                self._read_input(poll_s)
            except Exception as exc:
                # Keep reading: this loop is what makes Stop work.
                logger.exception("Reading the pendant failed")
                self.request_disarm(f"internal error: {exc!r}")
                done.wait(poll_s)
            done.wait(0.001)  # let arm() have the input lock

    def _wind_down(self, reason: str) -> None:
        if self._moving:
            logger.warning("Pendant closing during a step: pausing the gantry, which stays paused")
            try:
                self._gantry.pause()
            except Exception:
                logger.critical("Could not pause the gantry; STOP IT BY HAND", exc_info=True)
        with self._lock:
            if self._move is not None:
                with contextlib.suppress(Exception):  # already logged by the move itself
                    self._move.wait(_CLOSE_WAIT_S)
            for halt in self._halts:
                halt.join(_CLOSE_WAIT_S)
            self._disarm(reason)
            self._tend_limits(force=True)
            with contextlib.suppress(SnapMotionError):  # already logged
                self._return_speeds(force=True)
            if self._borrowed:
                logger.warning("Axis speeds left as the pendant set them: %s", self._borrowed)
            self._draw()
            if self._gantry.soft_limits_overridden:
                logger.critical("Pendant closed with soft limits NOT confirmed restored")

    def update(self, timeout_s: float = 0.05) -> None:
        """Read the pendant once and act on it.

        An alternative to `start()` for a program with its own loop. Call it often. If
        more than 0.5 s passes between calls, the input in between cannot cause motion.

        Args:
            timeout_s: Longest wait for input, in seconds.
        """
        with self._lock:
            busy = self._note_finished_move()
            # After a move, just empty the backlog built up during it.
            self._read_input(0.0 if busy and self._move is None else timeout_s)
            self._act(busy)

    def _note_finished_move(self) -> bool:
        """Clean up after a step that has ended.

        Returns:
            True if a step was in progress at the start of this call.
        """
        if self._move is None:
            return False
        if self._move.done:
            self._finish_move()
        return True

    def _read_input(self, timeout_s: float) -> None:
        """Read the pendant and act on the safety buttons at once.

        Everything else is left for `_act()`. This must never wait for the gantry or
        for `_lock`, because that would delay the next Stop.

        Args:
            timeout_s: Longest wait for input, in seconds.
        """
        with self._input_lock:
            stale = time.monotonic() - self._last_poll > _STALE_POLL_S
            events = self._pendant.read(timeout_s)
            self._last_poll = time.monotonic()
            if not events:
                return
            # A loss anywhere in the batch voids its other input, even what was
            # sent before it. Halts are honoured however old, and come first.
            trusted = not stale and not any(isinstance(e, Disconnected) for e in events)
            chords = [self._chord(event) for event in events]
            for tier in chords:
                if tier in (STOP, ESTOP):
                    self._halt(tier)
            for chord in chords:
                if chord == "start/pause":
                    self._start_pause(trusted)
                elif chord == "reset":
                    self._reset(trusted)
            self._inbox.append((self._last_poll, stale, list(zip(events, chords))))
            self._input_ready.set()

    def _act(self, busy: bool) -> None:
        """Act on the input read so far, then do the regular upkeep.

        Args:
            busy: True if a step was in progress, so that clicks are dropped.
        """
        now, stale, events = time.monotonic(), False, []
        while self._inbox:
            read_at, was_stale, batch = self._inbox.popleft()
            stale |= was_stale or now - read_at > _STALE_POLL_S
            events += batch
        self._check_permission()
        self._handle(events, busy=busy, stale=stale)
        self._tend_limits()
        with contextlib.suppress(SnapMotionError):  # already logged; tried again later
            self._return_speeds()
        self._follow_position()
        overdue = self._pendant.connected and time.monotonic() - self._drawn_at >= _REDRAW_S
        if self._dirty or overdue or self._drawn != self._screen():
            self._draw()

    # -- arming ------------------------------------------------------------

    @property
    def armed(self) -> bool:
        """Whether Macro-1 on the pendant is allowed to start manual mode."""
        return (
            self._armed
            and self._disarm_request is None
            and self._gantry.permission_losses == self._armed_losses
        )

    @property
    def manual(self) -> bool:
        """Whether manual mode is on. True also while Start/Pause has the wheel off."""
        return self._manual and self.armed and self._leave_request is None

    @property
    def _live(self) -> bool:
        """Whether a click of the wheel would move the gantry now."""
        return (
            self.manual
            and not (self._suspended or self._suspend_request)
            and self._mode is DisplayMode.STEP
            and self._pendant.connected
            and self._gantry.motion_interruptions == self._interruptions
            and not (self._halting or self._recovering or self._rig.experiment_running)
        )

    def arm(self) -> None:
        """Allow the operator to start manual mode with Macro-1.

        This moves nothing itself. It lasts through pauses, and ends with a stop, an
        e-stop, a gantry disconnection or safe mode. The pendant must have sent a
        report, so turn a knob on it first.

        Warning:
            Once manual mode is on, each click of the wheel moves the gantry without a
            fence check.

        Raises:
            RuntimeError: If the gantry is disconnected, in safe mode or stopped, or if
                the pendant is not ready. The message lists every reason.
        """
        with self._lock:
            self._disarm("re-arming")  # a refusal below must not leave an old arm live
            self._disarm_request = None
            losses = self._gantry.permission_losses
            self._last_poll = -math.inf  # whatever is buffered was not meant for this arm
            self.update(0.0)
            self._tend_limits(force=True)
            problems = self._arm_refusals()
            if problems:
                self._disarm_reason = "arm() refused: " + "; ".join(problems)
                self._rig.log("arm", "refused", "; ".join(problems))
                raise RuntimeError("pendant not armed: " + "; ".join(problems))
            self._armed = True
            self._armed_losses = losses
            self._last_error = None
            self._rig.log("arm", notes="Macro-1 on the pendant starts manual mode")
            if self._may_query():
                self._refresh_display()

    def disarm(self, reason: str = "disarm()") -> None:
        """End manual mode and forbid it.

        Soft limits are put back. A step in progress is not stopped.

        Args:
            reason: Reason for the log.
        """
        with self._lock:
            self._disarm(reason)
            self._tend_limits()
            self._draw()

    def request_disarm(self, reason: str) -> None:
        """Disarm at the next poll, without waiting. Safe to call from any thread.

        Args:
            reason: Reason for the log.
        """
        self._disarm_request = reason

    def note_pause(self) -> None:
        """End manual mode at the next poll, because the rig was paused.

        Does nothing if the pendant's own Start/Pause made the pause.
        """
        if not self._suspend_request:
            self._leave_request = "the rig was paused"

    def release(self) -> None:
        """Hand the gantry over to an experiment.

        Ends manual mode, stops a step in progress, and puts back the soft limits and
        axis speeds.

        Raises:
            RuntimeError: If any of that could not be confirmed. Do not start the
                experiment then.
        """
        with self._lock:
            self._leave("the experiment takes the gantry")
            if self._moving:
                logger.warning("Stopping the pendant's step: the experiment needs the gantry")
                self._gantry.soft_stop()
                with contextlib.suppress(Exception):
                    self._move.wait(_CLOSE_WAIT_S)
                if self._moving:
                    raise RuntimeError("the pendant's step is still moving the gantry")
            if not self._gantry.restore_soft_limits():
                raise RuntimeError("soft limits are off and could not be confirmed restored")
            self._restore_due = False
            try:
                self._return_speeds(force=True)
            except SnapMotionError as exc:
                raise RuntimeError(f"axis speeds could not be put back: {exc}") from exc

    def get_status(self) -> dict:
        """Report the state of the pendant control.

        Returns:
            Dict with `armed`, `manual`, `wheel_live`, `polling`, `mode`, `axis`,
            `moving`, `speed_mm_s` (mm/s), `soft_limits_overridden`, `halted`,
            `disarm_reason`, `manual_ended` and `last_error`.
        """
        return {
            "armed": self.armed,
            "manual": self.manual,
            "wheel_live": self._live,
            "polling": time.monotonic() - self._last_poll < _STALE_POLL_S,
            "mode": self._mode.name,
            "axis": self._axis,
            "moving": self._moving,
            "speed_mm_s": self._speed,
            "soft_limits_overridden": self._gantry.soft_limits_overridden,
            "halted": self._rig.halted,
            "disarm_reason": None if self.armed else self._disarm_request or self._disarm_reason,
            "manual_ended": None if self.manual else self._leave_request or self._manual_ended,
            "last_error": self._last_error,
        }

    @property
    def _moving(self) -> bool:
        return self._move is not None and not self._move.done

    def _arm_refusals(self) -> list[str]:
        gantry, halted = self._gantry, self._rig.halted
        checks = [
            (not gantry.is_connected, "gantry not connected"),
            (gantry.safe_mode, "gantry is in safe_mode"),
            (halted in (STOP, ESTOP), f"rig is halted ({halted}); reset it first"),
            (self._halting or self._recovering, "a safety button is still being carried out"),
            (not self._pendant.connected, "no report from the pendant yet: turn a knob on it"),
            (self._moving, "a step is still in progress"),
            (self._disarm_request is not None, "a halt was requested just now"),
            (self._closing.is_set(), "the pendant is closed"),
            (gantry.soft_limits_overridden, "soft limits are not confirmed restored"),
        ]
        return [text for failed, text in checks if failed]

    def _disarm(self, reason: str) -> None:
        self._leave(reason)
        if self._armed:
            self._rig.log("disarm", notes=reason)
            self._disarm_reason = reason
        self._armed = False

    def _leave(self, reason: str) -> None:
        """End manual mode but stay armed.

        Args:
            reason: Reason for the log.
        """
        if self._manual:
            moving = ", a step still moving" if self._moving else ""
            self._rig.log("manual_off", notes=f"{reason}; gantry at {self._where()}{moving}")
            self._manual_ended = reason
        self._manual = self._suspended = False
        self._leave_request, self._suspend_request, self._online_request = None, False, None
        self._wheel_off()

    def _wheel_off(self) -> None:
        self._mode, self._dirty = DisplayMode.CON, True
        if self._gantry.soft_limits_overridden:
            self._restore_due = True

    def _where(self) -> str:
        x, y, z = (value * _MM_PER_M for value in self._coords_m)
        return f"X={x:.1f} Y={y:.1f} Z={z:.1f} mm"

    def _check_permission(self) -> None:
        """Disarm or leave manual mode if the rig's state calls for it.

        Also carries out requests made by other threads.
        """
        gantry = self._gantry
        if self._armed:
            if self._disarm_request is not None:
                self._disarm(self._disarm_request)
                self._disarm_request = None
            elif self._rig.halted in (STOP, ESTOP):
                self._disarm("the rig was stopped")
            elif gantry.permission_losses != self._armed_losses:
                self._disarm("the gantry was disconnected or put in safe_mode")
        if not self._manual:
            self._leave_request, self._suspend_request, self._online_request = None, False, None
        elif self._leave_request is not None:
            self._leave(self._leave_request)
        elif self._rig.experiment_running:
            self._leave("the experiment is running")
        elif self._other_motion:
            self._leave(f"something else is moving the gantry: {gantry.arbiter.holder}")
        elif self._suspend_request:
            if not self._suspended:
                self._suspended = True
                self._wheel_off()
            if self._suspend_sent and not self._halting:
                self._suspend_request = False
                if gantry.motion_interruptions == self._interruptions + 1:
                    self._interruptions += 1
                else:
                    self._leave("the gantry was halted by something else as well")
        elif gantry.motion_interruptions != self._interruptions:
            self._leave("the gantry was halted")
        elif self._online_request and not (self._halting or self._recovering):
            wanted, self._online_request = self._online_request, None
            if wanted == "paused" or self._rig.halted is None:
                self._suspended = False
                self._mode, self._dirty = DisplayMode.STEP, True

    def _toggle_manual(self, may_start: bool) -> None:
        if self._manual:
            self._rig.acknowledge(self._interruptions)  # Start may now resume a script's pause
            self._leave("Macro-1")  # the safe direction: never too old or too busy
            return
        interruptions, halted = self._gantry.motion_interruptions, self._rig.halted
        checks = [
            (not self.armed, "arm() at the keyboard first"),
            (not may_start, "the press may be old, or a step is still ending; press again"),
            (self._axis is None, "turn the axis knob from OFF, where the LCD is frozen"),
            (halted in (STOP, ESTOP), f"rig is halted ({halted})"),
            (self._rig.experiment_running, "an experiment is running; pause it first"),
            (self._other_motion, f"the gantry is busy ({self._gantry.arbiter.holder}); press again"),
            (self._halting or self._recovering, "a safety button is still being carried out"),
            (self._gantry.soft_limits_overridden, "soft limits are not confirmed restored"),
        ]
        problems = "; ".join(text for failed, text in checks if failed)
        if problems:
            self._refuse("manual", problems)
            return
        self._interruptions = interruptions
        self._was_paused = halted is not None
        self._manual = True
        self._mode = DisplayMode.STEP
        self._last_error = None
        self._refresh_display()
        if self._manual:  # reading the position did not fail
            during = "experiment paused" if self._rig.experiment_active else "no experiment"
            self._rig.log(
                "manual_on", notes=f"{during}; unfenced, {self._speed:g} mm/s; gantry at {self._where()}"
            )

    # -- events ------------------------------------------------------------

    def _handle(self, events: list[tuple[Event, str | None]], busy: bool, stale: bool) -> None:
        lost = any(isinstance(event, Disconnected) for event, _ in events)
        may_move = not (stale or lost or busy)
        redraw = False
        for event, chord in events:
            if chord == "manual":
                self._toggle_manual(may_start=may_move)
                may_move, redraw = False, True
            elif chord == "limits":
                if self._gantry.soft_limits_overridden:
                    self._restore_due = True  # the safe direction: never too old or too busy
                elif may_move:
                    self._limits_off()
                    may_move, redraw = False, True
            match event:
                case Disconnected(reason=reason):
                    self._leave(reason.value)
                case Connected():
                    if self._may_query():
                        self._refresh_display()  # never show made-up zeros
                case AxisChanged(axis=axis):
                    self._axis, redraw = axis, True
                case ButtonPressed(button=Button.STEP):
                    if self.manual and not self._suspended and self._axis is not None:
                        self._mode, redraw = DisplayMode.STEP, True
                    else:
                        self._refuse("step_mode", "needs manual mode (Macro-1) and an axis selected")
                case ButtonPressed(button=Button.CONTINUOUS):
                    self._mode, redraw = DisplayMode.CON, True
                    # Limits are off only for steps being made on purpose, so
                    # leaving step mode switches them back on.
                    self._restore_due |= self._gantry.soft_limits_overridden
                case WheelTurned(axis="A") if may_move and self.manual:
                    self._change_speed(event.ticks)
                    may_move, redraw = False, True
                case WheelTurned() if may_move:
                    if self._step(event):
                        may_move = False  # one step per poll, however many reports
        if redraw:
            self._draw()

    def _chord(self, event: Event) -> str | None:
        """Keep track of held buttons and recognise button combinations.

        Args:
            event: The next event.

        Returns:
            `"stop"`, `"estop"`, `"start/pause"`, `"reset"`, `"manual"`, `"limits"`, or
            None.
        """
        match event:
            case ButtonReleased(button=button):
                self._held.discard(button)
            case Connected() | Disconnected():
                self._held.clear()
            case ButtonPressed(button=button):
                self._held.add(button)
                fn = Button.FN in self._held
                # In either order: one report can carry both presses at once.
                if button in (Button.STOP, Button.FN) and Button.STOP in self._held:
                    return ESTOP if fn else STOP
                if button is Button.START:
                    return "start/pause"
                if button is Button.RESET:
                    return "reset"
                if button is Button.MACRO_1 and not fn:
                    return "manual"
                if button in (Button.MACRO_10, Button.FN) and Button.MACRO_10 in self._held and fn:
                    return "limits"
        return None

    # -- safety buttons ----------------------------------------------------

    @property
    def _halting(self) -> bool:
        return any(halt.is_alive() for halt in self._halts)

    @property
    def _recovering(self) -> bool:
        return self._recovery is not None and self._recovery.is_alive()

    def _halt(self, tier: str) -> None:
        # The halt goes out before anything that touches a disk or the wire.
        self._last_halt = time.monotonic()
        halt = self._worker(tier, lambda: self._rig.halt(tier))
        # Listed before it starts, so that its effects are never seen while
        # _halting still says that nothing is under way.
        self._halts = [t for t in self._halts if t.is_alive()] + [halt]
        halt.start()
        if tier in (STOP, ESTOP):
            self.request_disarm(f"pendant {tier}")
        self._rig.log(f"button_{tier}")

    def _start_pause(self, trusted: bool) -> None:
        halted = self._rig.halted
        if self._manual and halted not in (STOP, ESTOP):
            self._start_pause_in_manual(trusted)
        elif halted is None or self._recovering or self._rig.clock_running:
            # During a resume, a press means "no, stop". An experiment started on a
            # rig still paused after a Reset runs its clock: that is to be paused too.
            self._halt(PAUSE)
        elif halted == PAUSE:
            if not self._may_recover("resume", trusted):
                return  # first: who made the pause is only known once it is done
            if self._moving:
                self._refuse("resume", "a step is still in progress")
            elif not self._rig.pause_acknowledged:
                self._refuse(
                    "resume",
                    "the pendant did not make this pause; check why, then press Macro-1 twice "
                    "(manual mode on and off) or resume at the keyboard",
                )
            elif self._gantry.soft_limits_overridden:
                self._refuse("resume", "soft limits are not confirmed restored")
            else:
                self._recover("resume", self._rig.resume, trusted)
        else:
            self._refuse("resume", f"rig is halted ({halted}); press Reset")

    def _start_pause_in_manual(self, trusted: bool) -> None:
        """Handle Start/Pause in manual mode: switch the wheel off, or back on.

        Switching it on never resumes an experiment, nor a pause that is older than
        manual mode.

        Args:
            trusted: False if the press could be old. It can then only switch off.
        """
        if self._recovering or not (self._suspended or self._suspend_request):
            self._online_request = None
            self._suspend_sent = False
            self._suspend_request = True  # before the halt: note_pause() looks at it
            self._halt(PAUSE)
            self._suspend_sent = True
        elif self._gantry.soft_limits_overridden:
            self._refuse("wheel_on", "soft limits are not confirmed restored")
        elif self._was_paused or self._rig.experiment_active:
            if self._may_recover("wheel_on", trusted):
                self._online_request = "paused"
                self._rig.log("button_wheel_on")
        elif self._recover("resume", self._rig.resume, trusted):
            self._online_request = "resumed"

    def _reset(self, trusted: bool) -> None:
        if self._rig.halted in (STOP, ESTOP):
            self._recover("rearm", self._rig.rearm, trusted)
        else:
            self._refuse("rearm", "nothing to reset")

    def _recover(self, name: str, action: Callable[[], Any], trusted: bool) -> bool:
        if not self._may_recover(name, trusted):
            return False
        self._recovery = self._worker(name, action)
        self._recovery.start()
        self._rig.log(f"button_{name}")
        return True

    def _may_recover(self, name: str, trusted: bool) -> bool:
        settling = time.monotonic() - self._last_halt < _HALT_SETTLE_S
        if not trusted:
            self._refuse(name, "the press may be old; press again")
        elif self._halting or settling:
            self._refuse(name, "a halt has only just been pressed; press again")
        elif self._recovering:
            self._refuse(name, "already recovering")
        else:
            return True
        return False

    def _refuse(self, name: str, why: str) -> None:
        self._last_error = f"{name} refused: {why}"
        self._rig.log(f"button_{name}", "refused", why)

    def _worker(self, name: str, action: Callable[[], Any]) -> threading.Thread:
        def _run() -> None:
            try:
                if action() is False:
                    self._last_error = f"{name} did not succeed; see the log"
                    self._rig.log(f"button_{name}", "failed")
            except Exception as exc:
                self._last_error = f"{name} failed: {exc}"
                logger.critical("Pendant %s FAILED: %s", name, exc, exc_info=True)
                self._rig.log(f"button_{name}", f"error: {exc}")

        return threading.Thread(target=_run, daemon=True, name=f"pendant-{name}")

    # -- soft-limit override -----------------------------------------------

    def _limits_off(self) -> None:
        if not (self._live and self._axis is not None):
            self._refuse("soft_limits_off", "needs manual mode, step mode and an axis selected")
            return
        try:
            self._gantry.override_soft_limits(paused_permit=self._interruptions)
        except (SnapMotionError, MotionHalted, MotionBusyError, OSError) as exc:
            self._restore_due |= self._gantry.soft_limits_overridden
            self._refuse("soft_limits_off", str(exc))
            return
        self._rig.log("soft_limits_off", notes="unfenced and without travel limits")

    def _tend_limits(self, force: bool = False) -> None:
        """Put the soft limits back if they are due and the gantry is free.

        Disarms if that fails.

        Args:
            force: If True, put them back even if nobody asked.
        """
        due = self._restore_due or (force and self._gantry.soft_limits_overridden)
        if not due or self._moving or self._halting or self._recovering:
            return
        try:
            with self._gantry.arbiter.hold("restore soft limits (pendant)", timeout_s=0):
                restored = self._gantry.restore_soft_limits()
        except MotionBusyError:
            return  # still due; tried again on the next poll
        self._restore_due = False
        if restored:
            self._rig.log("soft_limits_on")
        else:
            self._last_error = "soft limits could not be restored; see the log"
            self._rig.log("soft_limits_on", "failed", "limits NOT confirmed")
            self._disarm("soft limits could not be restored")
            self._restore_due = False
        self._draw()

    # -- motion ------------------------------------------------------------

    def _step(self, click: WheelTurned) -> bool:
        """Start one step for a click of the wheel.

        Warning:
            This moves the gantry without a fence check.

        Args:
            click: The wheel event. However many clicks it holds, this makes one step.

        Returns:
            True if a step started.
        """
        if not self._live:
            return False
        if self._restore_due or click.axis not in self._fitted or click.speed not in STEP_SIZE_M:
            return False
        direction = 1 if click.ticks > 0 else -1
        if click.axis in self._inverted:
            direction = -direction
        step_mm = direction * STEP_SIZE_M[click.speed] * _MM_PER_M
        try:
            self._borrow_speed(click.axis)
            self._move = self._gantry.step_unfenced(
                click.axis, step_mm, speed=self._speed, paused_permit=self._interruptions
            )
        except (MotionBusyError, SoftLimitExceeded) as exc:
            self._report(exc)
            return False
        except (SnapMotionError, MotionHalted) as exc:
            self._report(exc)
            self._leave(str(exc))
            return False
        self._moved_axis = click.axis
        self._last_query = time.monotonic()
        return True

    @property
    def _other_motion(self) -> bool:
        """Whether something other than the pendant holds the gantry."""
        return self._gantry.arbiter.is_held and self._move is None

    def _borrow_speed(self, name: str) -> None:
        """Remember an axis's speed before the pendant changes it.

        Args:
            name: Axis name.
        """
        if name not in self._borrowed:
            with self._gantry.arbiter.hold("read axis speed (pendant)", timeout_s=0):
                before = self._gantry.cmd.get_speed(self._gantry.axis(name))
            self._borrowed[name] = (before, set())
        self._borrowed[name][1].add(self._speed)

    def _return_speeds(self, force: bool = False) -> None:
        """Put back the axis speeds from before manual mode.

        An axis whose speed something else has changed since is left alone. Does
        nothing while manual mode is on or a step is moving.

        Args:
            force: If True, wait for the gantry and ignore the delay between attempts.

        Raises:
            SnapMotionError: If a speed could not be read or set.
        """
        gantry, now = self._gantry, time.monotonic()
        if not self._borrowed or self._manual or self._moving or not gantry.is_connected:
            return
        if gantry.safe_mode or (not force and (now < self._speed_retry_at or not self._may_query())):
            return
        try:
            with gantry.arbiter.hold("put axis speeds back (pendant)", timeout_s=_CLOSE_WAIT_S if force else 0):
                for name, (before, ours) in list(self._borrowed.items()):
                    axis = gantry.axis(name)
                    current = gantry.cmd.get_speed(axis)
                    tolerance = gantry.cmd._delta_to_mm(axis, _SPEED_READBACK_RAW)
                    if any(abs(current - speed) <= tolerance for speed in ours):
                        gantry.cmd.set_speed(axis, before)
                    del self._borrowed[name]
        except MotionBusyError as exc:
            if force:
                raise SnapMotionError(0, str(exc)) from exc
        except SnapMotionError as exc:
            self._speed_retry_at = now + _SPEED_RETRY_S
            self._report(exc)
            raise

    def _change_speed(self, ticks: int) -> None:
        """Select the next higher or lower speed, up to the maximum.

        Args:
            ticks: Wheel clicks. Only the sign counts.
        """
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
            if not isinstance(error, MotionHalted):  # _check_permission() handles halts
                self._leave(f"move failed: {error}")
        if error is not None or self._gantry.halted:  # it can finish just as a halt lands
            self._watch_until = time.monotonic() + _SETTLE_WATCH_S
        if self._may_query():
            self._refresh_display()

    # -- display -----------------------------------------------------------

    def _may_query(self) -> bool:
        """Whether asking the controller for a position is safe and will not block."""
        return (
            self._gantry.is_connected
            and self._gantry.connection.is_connected  # a dead link would block on reconnecting
            and not (self._halting or self._recovering)
            and (self._moving or not self._gantry.arbiter.is_held)
        )

    def _follow_position(self) -> None:
        """Keep the position on the screen up to date.

        Asks for one axis at a time, at most every 0.5 s, which the controller is known
        to handle.
        """
        now = time.monotonic()
        due = now - self._last_query >= _POSITION_POLL_S
        if not due or not self._fitted or not self._pendant.connected:
            return
        if not self._may_query():
            return
        self._last_query = now
        if self._moved_axis is not None and (self._moving or now < self._watch_until):
            index = _AXES.index(self._moved_axis)
        else:
            index = _AXES.index(self._fitted[self._next_axis])
            self._next_axis = (self._next_axis + 1) % len(self._fitted)
        axis = self._gantry.axis(_AXES[index])
        try:
            position = self._gantry.cmd.get_actual_position(axis) / _MM_PER_M
        except SnapMotionError as exc:
            self._report(exc)
            return
        if position != self._coords_m[index]:
            self._coords_m[index] = position
            self._draw()

    def _refresh_display(self) -> None:
        try:
            self._coords_m = [
                self._gantry.cmd.get_actual_position(self._gantry.axis(name)) / _MM_PER_M
                if name in self._fitted
                else 0.0
                for name in _AXES
            ]
        except SnapMotionError as exc:
            self._report(exc)
            self._leave(f"could not read position: {exc}")
        self._draw()

    def _draw(self) -> None:
        self._dirty = False
        values = self._coords_m
        if self._axis == _SPEED_KNOB_AXIS:
            values = [self._speed / _MM_PER_M, self._max_speed / _MM_PER_M, 0.0]
        self._drawn = label, limits_off, feed = self._screen()
        self._drawn_at = time.monotonic()
        self._pendant.write_display(label, values, numbered=limits_off, feed=feed)

    def _screen(self) -> tuple[DisplayMode, bool, int]:
        """Work out what the screen should show, apart from the coordinates.

        Returns:
            Tuple of the label, whether soft limits are off (shown by rows X1, Y1 and
            Z1), and the feed value, which is 0 while the wheel is off.
        """
        if self._rig.halted in (STOP, ESTOP):
            label = DisplayMode.RESET
        elif not self.manual:
            label = DisplayMode.PERCENT
        else:
            label = self._mode
        feed = max(1, round(self._speed)) if self._live else 0  # 0.5 mm/s must not read as off
        return label, self._gantry.soft_limits_overridden, feed

    def _report(self, error: BaseException) -> None:
        self._last_error = str(error)
        logger.warning("Step jog: %s", error)
