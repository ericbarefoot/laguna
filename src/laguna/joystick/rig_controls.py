"""What the pendant needs from the gantry, with or without a lab.

With a lab, its buttons halt and resume the whole rig. Without one, they act on
the gantry alone.
"""

from __future__ import annotations

import logging
from typing import Any

logger = logging.getLogger(__name__)

PAUSE, STOP, ESTOP = "pause", "stop", "estop"
_SEVERITY = {None: 0, PAUSE: 1, STOP: 2, ESTOP: 3}
_LAB_HALT = {PAUSE: "pause", STOP: "end_run", ESTOP: "estop"}  # lab.stop() is only a pause
_LAB_STATE = {"running": None, "paused": PAUSE, "stopped": STOP, "estopped": ESTOP}
_REASON = "pendant"


class RigControls:
    """Halts, resumes and observes the rig for the pendant."""

    def __init__(self, gantry: Any, lab: Any = None) -> None:
        """Create the controls.

        Args:
            gantry: The gantry.
            lab: The `FlumeLab`, or None to control only the gantry.
        """
        self._gantry = gantry
        self._lab = lab
        #: The gantry's interruption count after the last halt or reset the
        #: operator is known to be behind. Any halt since then changes the count.
        self._acknowledged: int | None = None

    @property
    def halted(self) -> str | None:
        """Strongest halt in force: `"pause"`, `"stop"`, `"estop"` or None."""
        levels = [self._gantry.halted]
        if self._lab is not None:
            levels.append(_LAB_STATE[self._lab.safety_state.value])
        return max(levels, key=_SEVERITY.__getitem__)

    @property
    def experiment_active(self) -> bool:
        """Whether an experiment has started and not ended. True while paused."""
        lab = self._lab
        return lab is not None and bool(lab.clock.is_running or lab.scheduler.is_running)

    @property
    def experiment_running(self) -> bool:
        """Whether an experiment is running, or about to, and not paused."""
        lab = self._lab
        if lab is None:
            return False
        frozen = lab.clock.is_paused and self._lab.safety_state.value != "running"
        return bool(
            lab.taking_gantry or lab.scheduler.is_running or (lab.clock.is_running and not frozen)
        )

    @property
    def clock_running(self) -> bool:
        """Whether experiment time is passing, or about to."""
        lab = self._lab
        return lab is not None and bool(
            lab.taking_gantry or (lab.clock.is_running and not lab.clock.is_paused)
        )

    @property
    def pause_acknowledged(self) -> bool:
        """Whether the operator knows of the latest halt.

        True if the pendant made it, or if the operator has accepted it with
        `acknowledge()`.
        """
        return self._acknowledged == self._gantry.motion_interruptions

    def acknowledge(self, interruptions: int) -> None:
        """Record that the operator knows of the halts so far.

        Args:
            interruptions: The gantry's `motion_interruptions` count that they have
                seen.
        """
        self._acknowledged = interruptions

    def halt(self, tier: str) -> None:
        """Halt the rig. If the lab fails to, halt the gantry directly.

        Args:
            tier: `"pause"`, `"stop"` (which ends the run) or `"estop"`.
        """
        ours = self.halted is None or self.pause_acknowledged
        before = self._gantry.motion_interruptions
        self._halt(tier)
        # More than one interruption means that somebody else halted it as well.
        if ours and self._gantry.motion_interruptions == before + 1:
            self._acknowledged = before + 1

    def _halt(self, tier: str) -> None:
        if self._lab is not None:
            try:
                getattr(self._lab, _LAB_HALT[tier])(reason=_REASON)
                return
            except Exception:
                logger.exception("Pendant %s through the lab failed; halting the gantry directly", tier)
        getattr(self._gantry, tier)()

    def resume(self) -> bool:
        """End a pause, for the whole lab if it is halted.

        Warning:
            With a lab, this continues the experiment, which can move the gantry.

        Returns:
            True if nothing is halted any more.
        """
        if self._lab is not None and _LAB_STATE[self._lab.safety_state.value] is not None:
            self._lab.resume()
        else:
            self._gantry.resume()
        return self.halted is None

    def rearm(self) -> bool:
        """Turn a stop or e-stop into a pause.

        The gantry is in safe mode afterwards.

        Returns:
            True if it worked.
        """
        if not (self._gantry if self._lab is None else self._lab).rearm():
            return False
        self._acknowledged = self._gantry.motion_interruptions
        return True

    def log(self, event: str, result: str = "ok", notes: str = "") -> None:
        """Write a pendant event to the logs. Never raises.

        Args:
            event: What happened.
            result: How it ended.
            notes: More detail.
        """
        logger.info("Pendant: %s %s %s", event, result, notes)
        if self._lab is None:
            return
        try:
            self._lab.event_log.log(
                self._lab.clock.elapsed(), "joystick", event, result=result, notes=notes
            )
        except Exception:
            logger.exception("Could not write pendant event %r to the event log", event)
