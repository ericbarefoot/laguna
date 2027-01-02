"""Keeps the gantry halted after a pause, stop or estop, until someone clears it.

Stopping the motors is not enough on its own: a move made of several steps would
go on to its next step. `HaltLatch` remembers that the gantry was halted, and each
move holds a `MotionGuard` that fails once any halt has happened since the move
began.

The command that starts motion is sent while holding the latch's lock, which a
halt also takes. So either the halt comes first and the command is never sent, or
the command goes out first and the halt's own stop command follows it.
"""

from __future__ import annotations

import enum
import logging
import threading
from contextlib import contextmanager
from typing import Iterator, Optional

logger = logging.getLogger(__name__)

#: Longest trip() waits for an in-flight motion command to finish being
#: issued. Past this, it bumps the generation anyway — a halt must never
#: queue behind a hung transport. The halt's own stop commands follow, so a
#: BMT that slips through in that window is still stopped.
TRIP_LOCK_TIMEOUT_S = 1.0


class MotionHalted(RuntimeError):
    """Raised when motion is refused or cancelled because the gantry was halted."""


class HaltLevel(enum.IntEnum):
    """How the gantry was halted, in increasing order of severity.

    Attributes:
        PAUSE: Cleared by `GantryController.resume()`.
        STOP: Cleared by `GantryController.rearm()`, or by a new `connect()`.
        ESTOP: Cleared only by `GantryController.rearm()`.
    """

    PAUSE = 1
    STOP = 2
    ESTOP = 3


class HaltLatch:
    """Remembers the most severe halt since it was last cleared."""

    def __init__(self) -> None:
        """Create a latch that allows motion."""
        self._lock = threading.Lock()
        self._generation = 0
        self._level: Optional[HaltLevel] = None
        self._reason: Optional[str] = None

    @property
    def level(self) -> Optional[HaltLevel]:
        """The halt in force, or None if motion is allowed."""
        return self._level

    @property
    def reason(self) -> Optional[str]:
        """What caused the halt in force, or None if there is none."""
        return self._reason

    @property
    def generation(self) -> int:
        """How many times the gantry has been halted. It never goes down."""
        return self._generation

    def trip(self, level: HaltLevel, reason: str) -> None:
        """Halt the gantry, and void every guard handed out so far.

        A milder halt does not replace a more severe one. This waits up to
        `TRIP_LOCK_TIMEOUT_S` for a motion command that is being sent, then goes ahead
        regardless. It sends no stop command. The caller must do that afterwards.

        Args:
            level: How severe the halt is.
            reason: What caused it, for error messages.
        """
        acquired = self._lock.acquire(timeout=TRIP_LOCK_TIMEOUT_S)
        if not acquired:
            logger.warning(
                "Halt latch lock still held after %.1fs — tripping without it",
                TRIP_LOCK_TIMEOUT_S,
            )
        try:
            self._generation += 1
            if self._level is None or level > self._level:
                self._level = level
                self._reason = reason
        finally:
            if acquired:
                self._lock.release()

    def clear(self, up_to: HaltLevel) -> bool:
        """Allow motion again, unless the halt is too severe.

        Moves that were under way when the halt came stay cancelled.

        Args:
            up_to: The most severe halt that may be cleared.

        Returns:
            True if motion is now allowed, or False if a more severe halt is in force.
        """
        with self._lock:
            if self._level is not None and self._level > up_to:
                return False
            self._level = None
            self._reason = None
            return True

    def require_clear(self, description: str, allow_paused: bool = False) -> None:
        """Raise if the gantry is halted.

        Args:
            description: The refused action, for the error message.
            allow_paused: Accept a pause, but not a stop or estop.

        Raises:
            MotionHalted: If a halt is in force. The message says how to clear it.
        """
        if self._level is not None and not (allow_paused and self._level is HaltLevel.PAUSE):
            raise MotionHalted(
                f"{description} refused: gantry is halted ({self._level.name.lower()}: "
                f"{self._reason}). "
                + (
                    "Call resume() to continue after a pause."
                    if self._level is HaltLevel.PAUSE
                    else "Call rearm() once the cause is cleared."
                )
            )

    def guard(self, description: str, allow_paused: bool = False) -> "MotionGuard":
        """Hand out a guard for a move that is about to begin.

        Args:
            description: The move, for error messages.
            allow_paused: Accept a pause, but not a stop or estop.

        Returns:
            The guard. Any later halt voids it, including another pause.

        Raises:
            MotionHalted: If a halt is in force.
        """
        generation = self._generation  # first: a halt landing after this must void the guard
        self.require_clear(description, allow_paused)
        return MotionGuard(self, generation, description)


class MotionGuard:
    """One move's permission to continue. Any halt ends it for good.

    Get one from `HaltLatch.guard()`.
    """

    def __init__(self, latch: HaltLatch, generation: int, description: str) -> None:
        """Tie the guard to a latch.

        Args:
            latch: The latch to watch.
            generation: The latch's `generation` when the move began.
            description: The move, for error messages.
        """
        self._latch = latch
        self._generation = generation
        self._description = description

    def check(self) -> None:
        """Raise if the gantry has been halted since the move began.

        Raises:
            MotionHalted: If it has, even if the halt has been cleared since.
        """
        if self._latch._generation != self._generation:
            raise MotionHalted(
                f"{self._description} cancelled: gantry was halted mid-move "
                f"({self._latch.reason})"
            )

    @contextmanager
    def issuing(self) -> Iterator[None]:
        """Check for a halt, and keep halts out while a motion command is sent.

        Send exactly one command that starts motion inside this block, and nothing slow.

        Yields:
            None.

        Raises:
            MotionHalted: If the gantry has been halted since the move began.
        """
        with self._latch._lock:
            self.check()
            yield


__all__ = [
    "HaltLatch",
    "HaltLevel",
    "MotionGuard",
    "MotionHalted",
    "TRIP_LOCK_TIMEOUT_S",
]
