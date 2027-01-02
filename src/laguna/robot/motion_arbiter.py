"""Lets only one activity use the gantry at a time.

The gantry controller, the scanner and the profiler each drive the same machine,
and scheduled actions run in separate threads. Without this, a move from one thread
could interrupt a scan from another. Whoever wants to move reserves the gantry for
the whole activity, and anyone else waits or is refused.

This only prevents interference. Stops do not go through it, so they never wait.
"""

from __future__ import annotations

import logging
import threading
from contextlib import contextmanager
from typing import Iterator, Optional

logger = logging.getLogger(__name__)

#: How long to wait for the gantry by default, seconds. Generous enough to
#: outlast a normal move, short enough that a wedged holder surfaces quickly.
DEFAULT_TIMEOUT_S = 120.0


class MotionBusyError(RuntimeError):
    """Raised when something else is using the gantry."""


class MotionArbiter:
    """A reservation on the gantry, held by one thread at a time.

    The same thread can reserve it again, so a scan can call an ordinary move.
    """

    def __init__(self, timeout_s: float = DEFAULT_TIMEOUT_S) -> None:
        """Create a free reservation.

        Args:
            timeout_s: How long `hold()` waits by default, in seconds.
        """
        self._lock = threading.RLock()
        self._timeout_s = timeout_s
        self._holder: Optional[str] = None
        self._owner: Optional[int] = None
        self._depth = 0

    @property
    def holder(self) -> Optional[str]:
        """What is using the gantry, in words, or None."""
        return self._holder

    @property
    def is_held(self) -> bool:
        """True if something is using the gantry."""
        return self._holder is not None

    def held_by_current_thread(self) -> bool:
        """Return True if the calling thread has reserved the gantry."""
        return self._owner == threading.get_ident()

    @contextmanager
    def hold(
        self,
        description: str,
        timeout_s: Optional[float] = None,
    ) -> Iterator[None]:
        """Reserve the gantry for the length of a `with` block.

        Args:
            description: The activity, in words. Shown to anyone who is refused.
            timeout_s: Seconds to wait for the gantry. 0 refuses at once, and None uses
                the arbiter's own default.

        Yields:
            None.

        Raises:
            MotionBusyError: If the gantry did not become free in time.
        """
        timeout = self._timeout_s if timeout_s is None else timeout_s
        if not self._lock.acquire(timeout=timeout):
            raise MotionBusyError(
                f"Could not start {description!r}: the gantry is already in use "
                f"by {self._holder!r} and did not free up within {timeout:.0f}s. "
                "Scheduled motion actions serialise through a single arbiter — "
                "either the holder is stuck, or two actions are scheduled too "
                "close together for both to run."
            )
        outermost = self._depth == 0
        self._depth += 1
        if outermost:
            self._holder = description
            self._owner = threading.get_ident()
            logger.debug("Gantry acquired for %s", description)
        try:
            yield
        finally:
            self._depth -= 1
            if self._depth == 0:
                self._holder = None
                self._owner = None
                logger.debug("Gantry released after %s", description)
            self._lock.release()


#: Process-wide arbiter. There is one physical gantry, and the subsystems that
#: drive it (GantryController, GocatorScanner, TopographicProfiler) are
#: constructed independently and have no reference to each other — so a shared
#: default is what actually makes the guarantee hold. Pass an explicit arbiter
#: instead if a process ever drives two machines.
DEFAULT_ARBITER = MotionArbiter()


__all__ = [
    "MotionArbiter",
    "MotionBusyError",
    "DEFAULT_ARBITER",
    "DEFAULT_TIMEOUT_S",
]
