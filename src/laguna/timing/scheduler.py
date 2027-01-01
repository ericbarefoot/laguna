"""Run actions at set experiment times."""

import logging
import threading
import time
from typing import Any, Callable, Collection, List, Optional, Set

from .clock import ExperimentClock
from .event_log import EventLog

logger = logging.getLogger(__name__)


class Scheduler:
    """Fires repeating and one-time actions against an `ExperimentClock`.

    Each firing during `run()` gets its own daemon thread, so a slow action does
    not delay the others. It also means that firings of the same action can
    overlap if it takes longer than its interval.

    An action that raises is logged, and the schedule carries on.

    Warning:
        Do not schedule gantry motion. Motion must be started by a person.

    Attributes:
        gate: Called before each firing. Returns None to allow it, or the reason
            to skip it. If the gate itself raises, the firing is skipped.
    """

    _POLL = 0.05        # real seconds between schedule checks at speed 1.0
    _MIN_POLL = 0.001   # floor, so a fast clock doesn't spin the CPU
    _MAX_CATCHUP = 100  # firings per poll before declaring the backlog lost

    def __init__(
        self,
        clock: ExperimentClock,
        event_log: Optional[EventLog] = None,
    ) -> None:
        """Create a scheduler with nothing registered.

        Args:
            clock: Clock that decides when actions are due.
            event_log: Log for failures, skipped firings and stops.
        """
        self._clock = clock
        self._event_log = event_log
        self._recurring: List[dict] = []
        self._oneshot: List[dict] = []
        # Serialises preroll(): start()'s thread and a resume() during its
        # pre-roll would otherwise both fire the same T=0 action.
        self._preroll_lock = threading.Lock()
        # One Event per run() call, not one shared Event that run() clears:
        # with a shared one, a quick pause-then-resume cleared it before the
        # old loop's next poll saw it set, and two loops ran at once,
        # double-firing every action.
        self._stop_event = threading.Event()
        self._run_lock = threading.Lock()
        # Set whenever no run() loop is active; see wait_stopped().
        self._idle = threading.Event()
        self._idle.set()
        # Threads of dispatched actions that have not finished. Registered
        # before the thread starts, so a firing that has not yet reached its
        # gate check still counts as in flight.
        self._inflight: set = set()
        self._inflight_lock = threading.Lock()
        self._running = False
        #: Asked immediately before every firing; a non-None return is the
        #: reason to skip it. FlumeLab sets this to refuse firings unless the
        #: rig is RUNNING — closing the window where an action dispatched
        #: just before a pause/estop ran just after it.
        self.gate: Optional[Callable[[], Optional[str]]] = None

    # ------------------------------------------------------------------
    # Registration
    # ------------------------------------------------------------------

    def repeat(
        self,
        every: float,
        action: Callable,
        subsystem: str = "scheduler",
        name: str = "",
    ) -> None:
        """Register an action that repeats.

        The first firing is one interval after the schedule first runs, not at once.
        Later firings keep to the original timing, and pauses do not reset it. If the
        scheduler falls behind it catches up, but gives up on a backlog of more than
        100 firings and logs how many it skipped.

        Args:
            every: Interval in experiment seconds.
            action: Callable with no arguments.
            subsystem: Subsystem name for the event log.
            name: Action name for the event log. Defaults to the callable's name.
        """
        self._recurring.append(
            {"every": every, "action": action, "subsystem": subsystem,
             "name": name or action.__name__, "_next": None}
        )

    def at(
        self,
        runtime_s: float,
        action: Callable,
        subsystem: str = "scheduler",
        name: str = "",
    ) -> None:
        """Register an action that fires once.

        If the time has already passed when the schedule runs, the action fires
        straight away.

        Args:
            runtime_s: Experiment time to fire at, in seconds.
            action: Callable with no arguments.
            subsystem: Subsystem name for the event log.
            name: Action name for the event log. Defaults to the callable's name.
        """
        self._oneshot.append(
            {"runtime_s": runtime_s, "action": action, "subsystem": subsystem,
             "name": name or action.__name__, "_fired": False}
        )

    # ------------------------------------------------------------------
    # Execution
    # ------------------------------------------------------------------

    @property
    def is_running(self) -> bool:
        """Whether a `run()` is active."""
        return self._running

    def wait_stopped(self, timeout: float = 2.0) -> bool:
        """Wait for a run that has been told to stop.

        Does not wait for actions that have already been dispatched.

        Args:
            timeout: Longest wait in real seconds.

        Returns:
            True if no run is stopping any more. Also True at once if the scheduler
            is idle or has not been told to stop.
        """
        if not self._running or not self._stop_event.is_set():
            return True
        return self._idle.wait(timeout)

    def run(
        self,
        duration: float,
        on_complete: Optional[Callable[[], Any]] = None,
        cancelled: Optional[Callable[[], bool]] = None,
    ) -> None:
        """Run the schedule and block until it ends.

        When the duration is up, this waits for actions still in progress before it
        finishes. Actions due at exactly the end still fire. The clock is paused on
        the way out, however the run ended.

        An error inside the scheduler loop is logged, and the run then ends without
        raising.

        Args:
            duration: Length of the run from now, in experiment seconds.
            on_complete: Called if the run reached its full duration. Not called
                after a stop or an error.
            cancelled: Checked at the start. If it returns True, the run ends without
                firing anything.

        Raises:
            RuntimeError: If a run is already active, or if the clock is not started
                or is paused. A paused clock is not resumed automatically.
        """
        with self._run_lock:
            if self._running:
                raise RuntimeError("Scheduler is already running — stop() it first")
            if not self._clock.is_running:
                raise RuntimeError("Scheduler.run() needs a started clock")
            if self._clock.is_paused:
                if cancelled is not None and cancelled():
                    return
                raise RuntimeError(
                    "Clock is paused — resume it (lab.resume()) before running the schedule"
                )
            self._running = True
            self._idle.clear()
            stop_event = threading.Event()
            self._stop_event = stop_event
            if cancelled is not None and cancelled():
                stop_event.set()
                self._running = False
                self._idle.set()
                return

        natural = False
        try:
            natural = self._loop(duration, stop_event)
            if natural:
                # Let actions dispatched up to the end (a long scan, a capture
                # scheduled at exactly `duration`) finish before the run is
                # reported over: on_complete ends the run, which would abort
                # them and discard their data. A pause/stop/estop cuts the wait.
                natural = self._drain(stop_event)
        except Exception as exc:
            # A crashed loop used to vanish silently with the clock still
            # running, so the run looked alive while nothing was collected.
            logger.exception("Scheduler loop crashed")
            if self._event_log:
                self._event_log.log(
                    self._clock.elapsed(), "scheduler", "run", f"error: {exc}"
                )
        finally:
            # This run's own token, not self._stop_event — so ending this run
            # can never stop a newer one.
            stop_event.set()
            self._pause_clock()
            self._running = False
            self._idle.set()
        if natural and on_complete is not None:
            on_complete()

    def _loop(self, duration: float, stop_event: threading.Event) -> bool:
        """Poll the clock and fire what is due.

        Args:
            duration: Length of the run in experiment seconds.
            stop_event: Set to end this run early.

        Returns:
            True if the full duration passed without a stop.
        """
        current = self._clock.elapsed()
        end_runtime = current + duration

        # Each repeat keeps its phase across pause/resume — runtime doesn't
        # advance while paused, so nothing piles up. Resetting every interval
        # on each run() (the old behaviour) meant pause/resume cycles shorter
        # than the interval could postpone a capture forever.
        for entry in self._recurring:
            if entry["_next"] is None:
                entry["_next"] = current + entry["every"]

        # Keep the *effective* time resolution constant however fast the
        # clock runs, so an accelerated rehearsal schedules like the real run
        # rather than in coarse jumps. Floored so a very high speed factor
        # doesn't turn this into a spin loop.
        poll = max(self._MIN_POLL, self._POLL / self._clock.speed_factor)

        while not stop_event.is_set():
            now = self._clock.elapsed()
            # Fire everything due up to the end of the run *before* deciding
            # the run is over: an action scheduled at exactly `duration`
            # (an end-of-run capture) used to be dropped.
            due_by = min(now, end_runtime)

            for entry in self._recurring:
                # Advance by `every` rather than rebasing on `now`. Rebasing
                # made every firing drift late by however long the poll
                # happened to overshoot, and the error accumulated over a
                # run. The while-loop catches up when more than one interval
                # elapsed between polls — otherwise a fast clock silently
                # fires fewer times than the real run would, which would make
                # a rehearsal under-report.
                fired = 0
                while (
                    due_by >= entry["_next"] and fired < self._MAX_CATCHUP
                    and not stop_event.is_set()
                ):
                    self._fire(entry["action"], entry["subsystem"], entry["name"], now, stop_event)
                    entry["_next"] += entry["every"]
                    fired += 1
                if fired >= self._MAX_CATCHUP and due_by >= entry["_next"]:
                    skipped = int((due_by - entry["_next"]) // entry["every"]) + 1
                    logger.warning(
                        "%s/%s fell more than %d intervals behind; skipping %d firing(s). "
                        "The schedule is denser than this machine can dispatch — lower "
                        "speed_factor or lengthen the interval.",
                        entry["subsystem"], entry["name"], self._MAX_CATCHUP, skipped,
                    )
                    if self._event_log:
                        self._event_log.log(
                            now, entry["subsystem"], entry["name"],
                            result=f"skipped: {skipped} firing(s) from runtime "
                                   f"{entry['_next']:.3f}s — scheduler fell behind",
                        )
                    entry["_next"] += skipped * entry["every"]

            for entry in self._oneshot:
                if stop_event.is_set():
                    break
                if not entry["_fired"] and due_by >= entry["runtime_s"]:
                    self._fire(entry["action"], entry["subsystem"], entry["name"], now, stop_event)
                    entry["_fired"] = True

            if now >= end_runtime:
                return not stop_event.is_set()
            time.sleep(poll)
        return False

    def pending(self, subsystems: Collection[str], up_to: float = 0.0) -> Set[str]:
        """List subsystems that still have one-time actions waiting.

        Waits for any `preroll()` in progress first.

        Args:
            subsystems: Subsystem names to look for.
            up_to: Latest scheduled time to include, in experiment seconds.

        Returns:
            Names from `subsystems` with at least one unfired action.
        """
        with self._preroll_lock:
            pass
        return {
            e["subsystem"] for e in self._oneshot
            if not e["_fired"] and e["subsystem"] in subsystems and e["runtime_s"] <= up_to
        }

    def preroll(
        self,
        subsystems: Collection[str],
        up_to: float = 0.0,
        gate: Optional[Callable[[], Optional[str]]] = None,
    ) -> List[str]:
        """Fire early one-time actions now, one at a time on this thread.

        Used before the main run, for example to start the flow and let it settle.
        An action that succeeds will not fire again in `run()`. One that fails or is
        skipped stays pending.

        Args:
            subsystems: Names of the subsystems whose actions to fire.
            up_to: Latest scheduled time to include, in experiment seconds.
            gate: Check to use in place of the scheduler's own `gate`.

        Returns:
            One message for each action that was skipped or failed. Empty if all went
            out.
        """
        with self._preroll_lock:
            return self._preroll_locked(subsystems, up_to, gate)

    def _preroll_locked(
        self,
        subsystems: Collection[str],
        up_to: float,
        gate: Optional[Callable[[], Optional[str]]],
    ) -> List[str]:
        problems: List[str] = []
        now = self._clock.elapsed()
        for entry in self._oneshot:
            if entry["_fired"] or entry["subsystem"] not in subsystems:
                continue
            if entry["runtime_s"] > up_to:
                continue
            label = f"{entry['subsystem']}/{entry['name']}"
            reason = None
            check = gate if gate is not None else self.gate
            if check is not None:
                try:
                    reason = check()
                except Exception as exc:  # fail closed
                    reason = f"gate check failed: {exc}"
            if reason is not None:
                problems.append(f"{label} skipped: {reason}")
                continue
            try:
                entry["action"]()
                entry["_fired"] = True
            except Exception as exc:
                logger.warning("Pre-roll action %s failed: %s", label, exc)
                problems.append(f"{label} failed: {exc}")
                if self._event_log:
                    self._event_log.log(now, entry["subsystem"], entry["name"], f"error: {exc}")
        return problems

    def _drain(self, stop_event: threading.Event, poll: float = 0.05) -> bool:
        """Wait for dispatched actions to finish.

        Args:
            stop_event: Set to give up waiting.
            poll: Real seconds between checks.

        Returns:
            True if they all finished without a stop.
        """
        announced = False
        while True:
            with self._inflight_lock:
                busy = [t.name for t in self._inflight]
            if not busy:
                return not stop_event.is_set()
            if stop_event.is_set():
                return False
            if not announced:
                announced = True
                logger.info("Duration elapsed; waiting for %d action(s) in flight: %s",
                            len(busy), ", ".join(sorted(busy)))
                if self._event_log:
                    self._event_log.log(
                        self._clock.elapsed(), "scheduler", "waiting_for_actions",
                        notes=", ".join(sorted(busy)),
                    )
            time.sleep(poll)

    def stop(self) -> None:
        """End the current run and pause the clock.

        Returns without waiting; use `wait_stopped()`. Actions that are already
        running are not interrupted.
        """
        self._stop_event.set()
        self._pause_clock()

    def _pause_clock(self) -> None:
        if self._clock.is_running and not self._clock.is_paused:
            if self._event_log:
                self._event_log.log(self._clock.elapsed(), "scheduler", "stop", "ok")
            self._clock.pause()

    def run_async(
        self,
        duration: float,
        on_complete: Optional[Callable[[], Any]] = None,
        cancelled: Optional[Callable[[], bool]] = None,
    ) -> threading.Thread:
        """Run the schedule on a background thread.

        Args:
            duration: Length of the run from now, in experiment seconds.
            on_complete: See `run()`. Called on the background thread.
            cancelled: See `run()`.

        Returns:
            The started daemon thread.

        Raises:
            RuntimeError: If a run is already active, or if the clock is not started
                or is paused.
        """
        if self._running:
            raise RuntimeError("Scheduler is already running — stop() it first")
        halted = cancelled is not None and cancelled()
        if not self._clock.is_running or (self._clock.is_paused and not halted):
            raise RuntimeError(
                "Scheduler.run_async() needs a started, unpaused clock — resume it first"
            )
        t = threading.Thread(
            target=self.run,
            args=(duration,),
            kwargs={"on_complete": on_complete, "cancelled": cancelled},
            daemon=True,
            name="scheduler-main",
        )
        t.start()
        return t

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _fire(
        self,
        action: Callable,
        subsystem: str,
        name: str,
        runtime_s: float,
        stop_event: Optional[threading.Event] = None,
    ) -> None:
        """Run one action on a new daemon thread.

        The thread checks for a stop and then the gate just before it acts. Skips and
        failures go to the event log.

        Args:
            action: Callable with no arguments.
            subsystem: Subsystem name for the event log.
            name: Action name for the event log.
            runtime_s: Experiment time to record for a skip or failure, in seconds.
            stop_event: The current run's stop signal.
        """
        def _run():
            try:
                _run_checked()
            finally:
                with self._inflight_lock:
                    self._inflight.discard(threading.current_thread())

        def _run_checked():
            reason = None
            if stop_event is not None and stop_event.is_set():
                reason = "scheduler stopped"
            elif self.gate is not None:
                try:
                    reason = self.gate()
                except Exception as exc:  # fail closed
                    reason = f"gate check failed: {exc}"
            if reason is not None:
                logger.warning("Skipped scheduled %s/%s: %s", subsystem, name, reason)
                if self._event_log:
                    self._event_log.log(runtime_s, subsystem, name, f"skipped: {reason}")
                return
            try:
                action()
            except Exception as exc:
                logger.warning("Scheduled action %s/%s failed: %s", subsystem, name, exc)
                if self._event_log:
                    try:
                        self._event_log.log(runtime_s, subsystem, name, f"error: {exc}")
                    except Exception:
                        logger.exception("Could not record %s/%s's failure", subsystem, name)

        thread = threading.Thread(target=_run, daemon=True, name=f"sched-{subsystem}-{name}")
        with self._inflight_lock:
            self._inflight.add(thread)
        thread.start()
