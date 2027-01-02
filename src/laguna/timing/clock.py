"""Experiment clock that can be paused."""

import logging
import threading
import time
from typing import Callable, Optional, Tuple

logger = logging.getLogger(__name__)


class ExperimentClock:
    """Clock that measures experiment time separately from wall time.

    Runtime starts at 0 when the clock starts, stands still while the clock is
    paused and keeps its final value after `stop()`. It is safe to use from
    several threads.

    It is based on the system clock, so a change to the system time during a run
    shifts the runtime too.

    Attributes:
        on_pause: Called with no arguments after each pause. None to disable.
        on_resume: Called with no arguments after each resume. None to disable.
    """

    def __init__(self, speed_factor: float = 1.0) -> None:
        """Create a stopped clock.

        Args:
            speed_factor: Experiment seconds per real second. Use values other than 1
                only for rehearsals, because real hardware does not speed up.

        Raises:
            ValueError: If `speed_factor` is not positive.
        """
        if speed_factor <= 0:
            raise ValueError(
                f"speed_factor must be positive, got {speed_factor}"
            )
        self._speed = float(speed_factor)
        #: Called on every pause/resume transition, whoever caused it.
        #: RunContext subscribes so the piecewise runtime<->wall mapping is
        #: recorded no matter which code path paused the clock — Scheduler.
        #: stop() pauses it directly, so a FlumeLab-only hook silently missed
        #: those intervals and left the saved timeline wrong.
        self.on_pause: Optional[Callable[[], None]] = None
        self.on_resume: Optional[Callable[[], None]] = None
        self._lock = threading.RLock()
        self._start_wall: Optional[float] = None
        self._pause_offset: float = 0.0      # total seconds spent paused
        self._pause_start: Optional[float] = None
        self._stop_wall: Optional[float] = None
        self._running: bool = False
        self._paused: bool = False

    @property
    def speed_factor(self) -> float:
        """Experiment seconds per real second."""
        return self._speed

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Start the clock from a runtime of 0. This discards any earlier run.

        Raises:
            RuntimeError: If the clock is already running.
        """
        with self._lock:
            if self._running:
                raise RuntimeError("Clock is already running. Call stop() first.")
            self._start_wall = time.time()
            self._pause_offset = 0.0
            self._pause_start = None
            self._stop_wall = None
            self._running = True
            self._paused = False

    def stop(self) -> None:
        """Stop the clock and freeze its runtime. Does nothing if not running."""
        with self._lock:
            if not self._running:
                return
            now = time.time()
            if self._paused:
                self._pause_offset += now - self._pause_start
                self._pause_start = None
            self._stop_wall = now
            self._running = False
            self._paused = False

    def pause(self) -> None:
        """Hold the runtime where it is. Does nothing if already paused.

        Raises:
            RuntimeError: If the clock is not running.
        """
        with self._lock:
            if not self._running:
                raise RuntimeError("Clock is not running.")
            if self._paused:
                return
            self._pause_start = time.time()
            self._paused = True
        self._notify(self.on_pause)

    def resume(self) -> None:
        """Let the runtime advance again. Does nothing if not paused.

        Raises:
            RuntimeError: If the clock is not running.
        """
        with self._lock:
            if not self._running:
                raise RuntimeError("Clock is not running.")
            if not self._paused:
                return
            self._pause_offset += time.time() - self._pause_start
            self._pause_start = None
            self._paused = False
        self._notify(self.on_resume)

    @staticmethod
    def _notify(hook: Optional[Callable[[], None]]) -> None:
        """Call an observer, logging any exception instead of raising it.

        Args:
            hook: `on_pause` or `on_resume`. May be None.
        """
        if hook is None:
            return
        try:
            hook()
        except Exception:  # pragma: no cover - defensive
            logger.exception("Clock observer failed")

    # ------------------------------------------------------------------
    # Reading time
    # ------------------------------------------------------------------

    def _runtime_at(self, wall: float) -> float:
        """Convert a wall time to runtime. The caller must hold the lock.

        Args:
            wall: Unix time. Ignored while paused or stopped.

        Returns:
            Runtime in experiment seconds, or 0.0 if never started.
        """
        if self._start_wall is None:
            return 0.0
        if not self._running:
            end = self._stop_wall if self._stop_wall is not None else wall
            return (end - self._start_wall - self._pause_offset) * self._speed
        if self._paused:
            return (self._pause_start - self._start_wall - self._pause_offset) * self._speed
        return (wall - self._start_wall - self._pause_offset) * self._speed

    def elapsed(self) -> float:
        """Return the current runtime.

        Returns:
            Experiment seconds since the start, without paused time. 0.0 if the clock
            was never started.
        """
        with self._lock:
            return self._runtime_at(time.time())

    def wall_time(self) -> float:
        """Return the current wall time.

        Returns:
            Unix time in seconds.
        """
        return time.time()

    def now(self) -> Tuple[float, float]:
        """Return wall time and runtime for the same instant.

        Returns:
            Tuple of Unix time and runtime, both in seconds.
        """
        with self._lock:
            w = time.time()
            return w, self._runtime_at(w)

    @property
    def is_running(self) -> bool:
        """Whether the clock has started and not stopped. True while paused."""
        return self._running

    @property
    def is_paused(self) -> bool:
        """Whether the clock is paused."""
        return self._paused

    # ------------------------------------------------------------------
    # Blocking wait
    # ------------------------------------------------------------------

    def wait_until(self, runtime_s: float, poll_interval: float = 0.01) -> None:
        """Block until the runtime reaches a value.

        Runtime does not advance while paused, so a pause extends the wait. If the
        clock is stopped before the target is reached, this never returns.

        Args:
            runtime_s: Target runtime in experiment seconds.
            poll_interval: Real seconds between checks.

        Raises:
            RuntimeError: If the clock is not running when called.
        """
        if not self._running:
            raise RuntimeError("Clock is not running. Call start() first.")
        while self.elapsed() < runtime_s:
            time.sleep(poll_interval)
