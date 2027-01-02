"""Shared safety vocabulary: pause, stop and estop, and the triggers that demand them.

Every subsystem answers the same four verbs, described by `Quiescible`:

===========  ==============================================================
Verb         Meaning
===========  ==============================================================
`pause()`    Hold in a resumable state. A scan in progress is discarded and a
             move in progress is cancelled. `resume()` repeats neither.
`resume()`   Undo a `pause()`. It does not undo a `stop()` or an `estop()`.
`stop()`     End the activity in an orderly way. It is not resumable.
`estop()`    Make safe now, whatever the cost to the data being collected.
===========  ==============================================================

Each verb returns None when it did everything asked of it, and otherwise a
short note for the operator, such as data that was discarded or a pump that
may still be running. `FlumeLab` writes the notes to the event log. Verbs
report problems this way instead of raising, so that one failing subsystem
cannot keep the others from being made safe.

At rig level, `FlumeLab.pause()`, `FlumeLab.end_run()` and
`FlumeLab.estop()` call these verbs on every subsystem and record the outcome
as a `SafetyState`. `FlumeLab.stop()` is another name for the rig-level
*pause*, not for the subsystem-level `stop()`.

`SafetyMonitor` watches for outside demands for one of the tiers: a file
created by another process (`SentinelFileTrigger`) or any Python condition
(`CallableTrigger`). It can only halt the rig. Nothing in this module
restarts anything.

This is a software stop. It depends on a running Python process and on working
links to the hardware, so it does not replace a physical emergency stop.
"""

from __future__ import annotations

import enum
import logging
import threading
from pathlib import Path
from typing import Callable, List, Optional, Protocol, Tuple, runtime_checkable

logger = logging.getLogger(__name__)

#: How often trigger sources are polled, seconds.
TRIGGER_POLL_S = 0.1

#: Default sentinel filenames, one per tier. Creating one demands that action.
DEFAULT_SENTINELS = {
    "pause": "./PAUSE",
    "stop": "./STOP",
    "estop": "./ESTOP",
}


class SafetyTier(enum.Enum):
    """How strong a demanded halt is.

    The values name the keys accepted by `FlumeLab.watch_for_safety()`.

    Attributes:
        PAUSE: Hold in a resumable state.
        STOP: End the run in an orderly way.
        ESTOP: Make everything safe immediately.
    """

    PAUSE = "pause"
    STOP = "stop"
    ESTOP = "estop"

    @property
    def severity(self) -> int:
        """Rank of the tier, from 0 for `PAUSE` to 2 for `ESTOP`."""
        return {"pause": 0, "stop": 1, "estop": 2}[self.value]


class SafetyState(enum.Enum):
    """What state the whole rig is in.

    Scheduled actions fire only while the rig is `RUNNING`.

    Attributes:
        RUNNING: Normal operation. This is also the state before a run starts.
        PAUSED: Held, and can continue with `FlumeLab.resume()`.
        STOPPED: The run was ended by `FlumeLab.end_run()` and cannot be resumed.
        ESTOPPED: Emergency stopped. `FlumeLab.rearm()` is needed before anything else.
    """

    RUNNING = "running"
    PAUSED = "paused"
    STOPPED = "stopped"
    ESTOPPED = "estopped"

    @property
    def severity(self) -> int:
        """Rank of the state, from 0 for `RUNNING` to 3 for `ESTOPPED`.

        A halt can raise the state but never lower it.
        """
        return {"running": 0, "paused": 1, "stopped": 2, "estopped": 3}[self.value]


@runtime_checkable
class Quiescible(Protocol):
    """The safety verbs that every subsystem implements.

    A subsystem does not need to inherit from this class. Having the four methods
    is enough, and `isinstance(obj, Quiescible)` checks for them. `FlumeLab` logs
    a warning for a subsystem that lacks the verb being called, because that
    subsystem was not made safe.

    Implementations should not raise. They should return a note instead.
    """

    def pause(self) -> Optional[str]:
        """Hold in a state that `resume()` can continue from.

        Returns:
            A note for the operator, or None if there is nothing to report.
        """

    def resume(self) -> Optional[str]:
        """Continue after a `pause()`.

        Returns:
            None if the subsystem is running again, or a note saying why it is not.
        """

    def stop(self) -> Optional[str]:
        """End the current activity in an orderly way, with no resume.

        Returns:
            A note for the operator, or None if there is nothing to report.
        """

    def estop(self) -> Optional[str]:
        """Make the subsystem safe as quickly as possible.

        This must work, without raising, even if the subsystem is not connected.

        Returns:
            A note about anything that could not be made safe, or None.
        """


# ----------------------------------------------------------------------
# Triggers
# ----------------------------------------------------------------------


class SentinelFileTrigger:
    """Trips while a file exists.

    This lets another terminal, an SSH session or a script halt the rig with a
    plain `touch ESTOP`, even if the Python prompt is busy. The contents of the
    file do not matter. The trigger stays tripped until the file is removed.

    Attributes:
        path: The file being watched, as a `Path`.
        tier: The halt demanded when the file exists.
        name: Label used in log messages and in the event log.
    """

    def __init__(
        self,
        path: str,
        tier: SafetyTier = SafetyTier.ESTOP,
        name: Optional[str] = None,
    ) -> None:
        """Watch for a file.

        Args:
            path: File to watch. A relative path is resolved against the working
                directory of the Python process.
            tier: Halt to demand while the file exists.
            name: Label for logs. Defaults to `"<tier>_file:<filename>"`.
        """
        self.path = Path(path)
        self.tier = tier
        self.name = name or f"{tier.value}_file:{self.path.name}"

    @property
    def hint(self) -> str:
        """Instruction to the operator for clearing this trigger."""
        return f"remove {self.path}"

    def is_tripped(self) -> bool:
        """Return True if the file exists."""
        return self.path.exists()

    def clear(self) -> bool:
        """Delete the file.

        Returns:
            True if the file was deleted, or False if there was none.
        """
        try:
            self.path.unlink()
            return True
        except FileNotFoundError:
            return False

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        """Return the path and tier, for debugging."""
        return f"SentinelFileTrigger({str(self.path)!r}, {self.tier.name})"


class CallableTrigger:
    """Trips while a function returns something truthy.

    Use this for conditions that are not files, such as a sensor reading above a
    limit.

    Warning:
        If the function raises, the trigger counts as *not* tripped and the error
        is logged only at DEBUG level. A broken check therefore looks the same as
        a safe one.

    Attributes:
        tier: The halt demanded when the function returns something truthy.
        name: Label used in log messages and in the event log.
    """

    def __init__(
        self,
        predicate: Callable[[], bool],
        tier: SafetyTier = SafetyTier.ESTOP,
        name: str = "callable",
        hint: Optional[str] = None,
    ) -> None:
        """Watch a condition.

        Args:
            predicate: Function of no arguments that returns True to demand a halt.
                The monitor's polling thread calls it about every `TRIGGER_POLL_S`
                seconds, so it must be quick and safe to call from another thread.
                While it blocks, no other trigger is checked.
            tier: Halt to demand.
            name: Label for logs.
            hint: Instruction to the operator for clearing the condition.
        """
        self._predicate = predicate
        self.tier = tier
        self.name = name
        self._hint = hint

    @property
    def hint(self) -> str:
        """Instruction to the operator for clearing this trigger."""
        return self._hint or f"resolve whatever '{self.name}' is checking"

    def is_tripped(self) -> bool:
        """Return True if the function returned something truthy, False if it raised."""
        try:
            return bool(self._predicate())
        except Exception as exc:
            logger.debug("Safety trigger %r could not be read: %s", self.name, exc)
            return False


class SafetyMonitor:
    """Polls a set of triggers from a background thread and reports new trips.

    Each tier fires at most once. After a trigger fires, only a *more severe* one
    fires again, until `rearm()` is called. A leftover PAUSE file therefore cannot
    fire repeatedly, and cannot interfere with an ESTOP.

    The handler runs on a thread of its own, so a slow pause does not stop the
    monitor from seeing an estop that follows it.

    `FlumeLab` owns one of these. Use `FlumeLab.watch_for_safety()` to add
    triggers and start it.

    Attributes:
        triggers: The triggers being watched.
    """

    def __init__(
        self,
        triggers: Optional[List] = None,
        on_trip: Optional[Callable[[SafetyTier, str], None]] = None,
        poll_s: float = TRIGGER_POLL_S,
    ) -> None:
        """Create a monitor. It does nothing until `start()` is called.

        Args:
            triggers: Objects with `name`, `tier` and `is_tripped()`, such as
                `SentinelFileTrigger` and `CallableTrigger`. An optional `hint`
                attribute tells the operator how to clear the trigger.
            on_trip: Called with the tier and the trigger's name when a halt is
                demanded. With None, trips are only logged.
            poll_s: Seconds between checks.
        """
        self.triggers: List = list(triggers or [])
        self._on_trip = on_trip
        self._poll_s = poll_s
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._fired_at: Optional[int] = None    # highest severity already fired

    def add(self, trigger) -> "SafetyMonitor":
        """Add a trigger.

        Adding a trigger does not start the monitor.

        Args:
            trigger (Any): Object with `name`, `tier` and `is_tripped()`.

        Returns:
            This monitor, so that calls can be chained.
        """
        self.triggers.append(trigger)
        return self

    def tripped(self) -> Optional[Tuple[SafetyTier, str]]:
        """Check every trigger now and find the most severe one that is tripped.

        A trigger that raises is skipped.

        Returns:
            The tier and name of the most severe tripped trigger, or None if none is
            tripped. Among equals, the one added first wins.
        """
        worst: Optional[Tuple[SafetyTier, str]] = None
        for trigger in self.triggers:
            try:
                if not trigger.is_tripped():
                    continue
            except Exception as exc:  # pragma: no cover - defensive
                logger.debug("Safety trigger %r failed: %s", trigger.name, exc)
                continue
            if worst is None or trigger.tier.severity > worst[0].severity:
                worst = (trigger.tier, trigger.name)
        return worst

    def tripped_by(self, tier: Optional[SafetyTier] = None) -> Optional[str]:
        """Find the first tripped trigger, in the order they were added.

        Args:
            tier: Only consider triggers of this tier. None considers all of them.

        Returns:
            The trigger's name, or None if none is tripped.
        """
        for trigger in self.triggers:
            try:
                if trigger.is_tripped() and (tier is None or trigger.tier is tier):
                    return trigger.name
            except Exception:  # pragma: no cover - defensive
                continue
        return None

    def hint_for(self, name: str) -> str:
        """Look up how to clear a trigger.

        Args:
            name: The trigger's name, as returned by `tripped_by()`.

        Returns:
            The trigger's hint, or a general instruction if it has none or the name is
            unknown.
        """
        for trigger in self.triggers:
            if trigger.name == name:
                return getattr(trigger, "hint", "clear whatever tripped it")
        return "clear whatever tripped it"

    def start(self) -> None:
        """Start polling in a daemon thread.

        Does nothing if the monitor is already running or has no triggers. A trigger
        that is already tripped fires on the first poll.
        """
        if self._thread is not None or not self.triggers:
            return
        self._stop.clear()
        self._fired_at = None
        self._thread = threading.Thread(
            target=self._run, daemon=True, name="safety-monitor"
        )
        self._thread.start()
        logger.info(
            "Safety monitor watching: %s",
            ", ".join(f"{t.name}({t.tier.value})" for t in self.triggers),
        )

    def stop(self) -> None:
        """Stop polling and wait briefly for the thread to exit."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=self._poll_s * 20)
            self._thread = None

    def rearm(self) -> None:
        """Forget which tiers have fired, so that they can fire again.

        A trigger that is still tripped fires again on the next poll.
        """
        self._fired_at = None

    def _run(self) -> None:
        """Poll the triggers until `stop()` is called. Runs in the monitor thread."""
        while not self._stop.is_set():
            found = self.tripped()
            if found is not None:
                tier, name = found
                # Escalate only. A lingering PAUSE file must never undo an
                # ESTOP that has already fired.
                if self._fired_at is None or tier.severity > self._fired_at:
                    self._fired_at = tier.severity
                    logger.critical("%s demanded by trigger %r", tier.name, name)
                    if self._on_trip is not None:
                        # On its own thread, not this one: a handler stuck on
                        # a blocking call (a pause() waiting on a serial
                        # read) used to stop this loop polling, so an ESTOP
                        # file touched meanwhile went unseen until the pause
                        # returned — the very blocking-call problem this
                        # thread exists to avoid.
                        threading.Thread(
                            target=self._dispatch, args=(tier, name), daemon=True,
                            name=f"safety-{tier.value}",
                        ).start()
            self._stop.wait(self._poll_s)

    def _dispatch(self, tier: SafetyTier, name: str) -> None:
        """Call the trip handler and log anything it raises.

        Args:
            tier: The halt demanded.
            name: Name of the trigger that demanded it.
        """
        try:
            self._on_trip(tier, name)
        except Exception:  # pragma: no cover - defensive
            logger.exception("Safety handler itself failed")


__all__ = [
    "SafetyTier",
    "SafetyState",
    "Quiescible",
    "SentinelFileTrigger",
    "CallableTrigger",
    "SafetyMonitor",
    "DEFAULT_SENTINELS",
    "TRIGGER_POLL_S",
]
