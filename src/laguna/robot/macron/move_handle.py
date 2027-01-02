"""`MoveHandle`, which is returned by every gantry move."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any, Callable, Optional

logger = logging.getLogger(__name__)


class MoveHandle:
    """A gantry move that runs in the background.

    The call that starts a move returns as soon as the move has been checked. Call
    `wait()` to find out how it ended. Without that, a failure after the start shows up
    only in the log.

    Losing the handle does not stop the move. Use the gantry's `pause()` for that.

    Example:
        >>> move = lab.gantry.move_to(X=100.0)
        >>> move.wait()
        >>> move = lab.gantry.home().wait()

    Attributes:
        description: The move, in words.
        result: What the move returned. None until it is done, and for plain moves.
    """

    def __init__(self, description: str) -> None:
        """Create a handle for a move that has not finished.

        Args:
            description: The move, in words.
        """
        self.description = description
        self.result: Any = None
        self._done = threading.Event()
        self._error: Optional[BaseException] = None
        self._started_at = time.monotonic()
        self._finished_at: Optional[float] = None

    @property
    def done(self) -> bool:
        """True once the move has ended, whether or not it succeeded."""
        return self._done.is_set()

    @property
    def error(self) -> Optional[BaseException]:
        """The exception that ended the move, or None."""
        return self._error

    @property
    def succeeded(self) -> bool:
        """True if the move ended without an error."""
        return self.done and self._error is None

    def wait(self, timeout: Optional[float] = None) -> "MoveHandle":
        """Block until the move ends, and raise its error if it failed.

        Args:
            timeout: Seconds to wait. None waits for as long as it takes.

        Returns:
            This handle, so that you can write `move.wait().result`.

        Raises:
            TimeoutError: If the move is still running. It is not stopped.
            BaseException: Whatever ended the move, such as `MotionHalted`.
        """
        if not self._done.wait(timeout):
            raise TimeoutError(
                f"{self.description} still running after {timeout:.0f}s — it was not "
                "stopped; call pause() to halt it"
            )
        if self._error is not None:
            raise self._error
        return self

    def _finish(self, error: Optional[BaseException] = None) -> None:
        """Record that the move ended, and release anyone waiting.

        Args:
            error: What ended it, or None if it succeeded.
        """
        self._error = error
        self._finished_at = time.monotonic()
        self._done.set()

    def __bool__(self) -> bool:
        """Refuse to be used as a condition.

        A handle says nothing about success, so `if gantry.home():` would always pass.

        Raises:
            TypeError: Always.
        """
        raise TypeError(
            f"{self.description}: a MoveHandle has no truth value — call .wait() "
            "(and read .result) to find out how the move ended"
        )

    def __repr__(self) -> str:
        """Return the move's description, state and duration."""
        if not self.done:
            state = f"running {time.monotonic() - self._started_at:.1f}s"
        elif self._error is not None:
            state = f"failed: {type(self._error).__name__}: {self._error}"
        else:
            state = f"done in {self._finished_at - self._started_at:.1f}s"
        return f"<MoveHandle {self.description} — {state}>"

    @classmethod
    def run_inline(cls, description: str, body: Callable[[], Any]) -> "MoveHandle":
        """Run a move on the calling thread, and return when it is over.

        Used when the calling thread already holds the gantry, as a scan does.

        Args:
            description: The move, in words.
            body: Checks and carries out the move.

        Returns:
            A finished handle.

        Raises:
            BaseException: Whatever `body` raised.
        """
        handle = cls(description)
        try:
            handle.result = body()
        except BaseException as exc:
            handle._finish(exc)
            raise
        handle._finish()
        return handle

    @classmethod
    def run_in_background(
        cls,
        description: str,
        prepare: Callable[[], Callable[[], Any]],
        hold: Callable[[], "object"],
    ) -> "MoveHandle":
        """Check a move, then carry it out on a background thread.

        Returns once the checks are over, so that a refused move raises here instead of
        later.

        Args:
            description: The move, in words.
            prepare: Checks the move and returns a function that carries it out.
            hold: Returns a context manager that reserves the gantry. It is held during
                both the checks and the move.

        Returns:
            A handle for the running move.

        Raises:
            BaseException: Whatever `hold` or `prepare` raised. Nothing has moved then.
        """
        handle = cls(description)
        prepared = threading.Event()
        setup_error: list = []

        def _worker() -> None:
            try:
                with hold():
                    try:
                        execute = prepare()
                    except BaseException as exc:
                        setup_error.append(exc)
                        prepared.set()
                        return
                    prepared.set()
                    handle.result = execute()
            except BaseException as exc:
                if not prepared.is_set():
                    setup_error.append(exc)
                    prepared.set()
                    return
                logger.error("%s failed: %s", description, exc)
                handle._finish(exc)
                return
            handle._finish()

        threading.Thread(target=_worker, daemon=True, name=f"gantry-{description}").start()
        prepared.wait()
        if setup_error:
            handle._finish(setup_error[0])
            raise setup_error[0]
        return handle


__all__ = ["MoveHandle"]
