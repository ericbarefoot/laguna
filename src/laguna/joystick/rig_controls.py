"""What the pendant's safety buttons act on: the whole lab, or a gantry alone.

With a lab, every verb goes through ``FlumeLab`` so that the pump, valves,
scheduler and clock halt together with the gantry. Without one (a bare
positioning session) the same verbs go to the gantry.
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
    """Halts and recovers the rig, and reports what state it is in."""

    def __init__(self, gantry: Any, lab: Any = None) -> None:
        """Bind to a gantry and, if there is one, the lab it belongs to."""
        self._gantry = gantry
        self._lab = lab
        #: The gantry's interruption count after the last halt or reset the
        #: operator is known to be behind. Any halt since then changes the count.
        self._acknowledged: int | None = None

    @property
    def halted(self) -> str | None:
        """The most severe halt in force: "pause", "stop", "estop" or None."""
        levels = [self._gantry.halted]
        if self._lab is not None:
            levels.append(_LAB_STATE[self._lab.safety_state.value])
        return max(levels, key=_SEVERITY.__getitem__)

    @property
    def experiment_active(self) -> bool:
        """True from the start of an experiment until its clock stops, pauses included."""
        lab = self._lab
        return lab is not None and bool(lab.clock.is_running or lab.scheduler.is_running)

    @property
    def experiment_running(self) -> bool:
        """True while an experiment may move the gantry: running, starting or resuming."""
        lab = self._lab
        if lab is None:
            return False
        frozen = lab.clock.is_paused and self._lab.safety_state.value != "running"
        return bool(
            lab.taking_gantry or lab.scheduler.is_running or (lab.clock.is_running and not frozen)
        )

    @property
    def clock_running(self) -> bool:
        """True while experiment time passes, or is about to, whatever the rig's state says."""
        lab = self._lab
        return lab is not None and bool(
            lab.taking_gantry or (lab.clock.is_running and not lab.clock.is_paused)
        )

    @property
    def pause_acknowledged(self) -> bool:
        """True if the operator made the current pause, or has taken over since it.

        False for one a script or a safety check made: something may have
        failed, so resuming it blind from the pendant is refused.
        """
        return self._acknowledged == self._gantry.motion_interruptions

    def acknowledge(self, interruptions: int) -> None:
        """Accept the pause in force at that ``motion_interruptions`` count, and no later one."""
        self._acknowledged = interruptions

    def halt(self, tier: str) -> None:
        """Apply "pause", "stop" or "estop". Falls back to the gantry if the lab's verb fails."""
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
        """Undo a pause. During an experiment this restarts the schedule, and so motion.

        Returns:
            False if the rig is still halted afterwards.
        """
        if self._lab is not None and _LAB_STATE[self._lab.safety_state.value] is not None:
            self._lab.resume()
        else:
            self._gantry.resume()
        return self.halted is None

    def rearm(self) -> bool:
        """Clear a stop or e-stop. Always leaves the gantry in safe_mode."""
        if not (self._gantry if self._lab is None else self._lab).rearm():
            return False
        self._acknowledged = self._gantry.motion_interruptions
        return True

    def log(self, event: str, result: str = "ok", notes: str = "") -> None:
        """Record a pendant event in the lab's event log (if any) and the Python log."""
        logger.info("Pendant: %s %s %s", event, result, notes)
        if self._lab is None:
            return
        try:
            self._lab.event_log.log(
                self._lab.clock.elapsed(), "joystick", event, result=result, notes=notes
            )
        except Exception:
            logger.exception("Could not write pendant event %r to the event log", event)
