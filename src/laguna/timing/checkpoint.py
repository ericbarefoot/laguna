"""Record which experiment events finished, so a crashed run can resume."""

import json
import logging
import os
import threading
import time
from pathlib import Path
from typing import Any, List, Optional

logger = logging.getLogger(__name__)


class CheckpointCorruptError(RuntimeError):
    """An existing checkpoint file could not be read.

    The file is kept and renamed. The message gives its new name.
    """


class CheckpointStore:
    """List of completed events, saved to a JSON file after every change.

    Each write goes to a temporary file that is flushed to disk and then renamed,
    so a crash or power cut cannot leave a half-written checkpoint.

    An existing checkpoint is never deleted. It is renamed with a timestamp and a
    `.bak` or `.corrupt` suffix.
    """

    def __init__(self, path: str, resume: bool = False) -> None:
        """Open a checkpoint.

        Args:
            path: JSON file to use.
            resume: If True, load the existing file, or start empty if there is none.
                If False, start empty and rename any existing file to `.bak`.

        Raises:
            CheckpointCorruptError: If `resume` is True and the file is unreadable.
                It is renamed to `.corrupt` first.
        """
        self._path = Path(path)
        self._events: List[dict] = []
        self._meta: dict = {}
        self._lock = threading.Lock()

        if resume and self._path.exists():
            try:
                data = json.loads(self._path.read_text())
                events = data["events"]
                if not isinstance(events, list):
                    raise TypeError(f"'events' is a {type(events).__name__}, not a list")
                self._events = events
                meta = data.get("meta", {})
                if not isinstance(meta, dict):
                    raise TypeError(f"'meta' is a {type(meta).__name__}, not a dict")
                self._meta = meta
            except (json.JSONDecodeError, KeyError, TypeError, AttributeError) as exc:
                kept = self._set_aside("corrupt")
                raise CheckpointCorruptError(
                    f"Checkpoint {self._path} is unreadable ({exc}); moved to {kept}. "
                    "Nothing was deleted — check it to see which passes completed."
                ) from exc
        elif not resume and self._path.exists():
            kept = self._set_aside("bak")
            logger.warning(
                "Starting a fresh checkpoint; the previous one was moved to %s "
                "(pass resume=True to continue from it instead)", kept,
            )

    def mark_complete(
        self,
        event_id: int,
        runtime_s: float,
        wall_time: float,
        name: str = "",
    ) -> None:
        """Record a completed event and save.

        Args:
            event_id: Identifier of the event within the experiment.
            runtime_s: Experiment time of completion, in seconds.
            wall_time: Unix time of completion.
            name: Label for people reading the file.
        """
        with self._lock:
            self._events.append(
                {"id": event_id, "runtime_s": runtime_s, "wall_time": wall_time, "name": name}
            )
            self._write()

    @property
    def meta(self) -> dict:
        """Copy of the run-level metadata."""
        with self._lock:
            return dict(self._meta)

    def set_meta(self, key: str, value: Any) -> None:
        """Store one metadata value and save.

        Args:
            key: Metadata name.
            value: Any value that JSON can hold.
        """
        with self._lock:
            self._meta[key] = value
            self._write()

    def is_complete(self, event_id: int) -> bool:
        """Check whether an event has been recorded as complete.

        Args:
            event_id: Identifier of the event.

        Returns:
            True if it has.
        """
        return any(e["id"] == event_id for e in self._events)

    def last_completed(self) -> Optional[int]:
        """Return the highest completed event ID.

        Lower IDs are not necessarily complete; use `is_complete()` for those.

        Returns:
            The ID, or None if nothing has completed.
        """
        if not self._events:
            return None
        return max(e["id"] for e in self._events)

    def clear(self) -> None:
        """Forget all events and metadata, and rename the file to `.bak`."""
        with self._lock:
            self._events = []
            self._meta = {}
            if self._path.exists():
                kept = self._set_aside("bak")
                logger.warning("Checkpoint cleared; the previous one was moved to %s", kept)

    def _set_aside(self, kind: str) -> Path:
        """Rename the checkpoint file without overwriting an earlier one.

        Args:
            kind: Suffix for the new name, `"bak"` or `"corrupt"`.

        Returns:
            The new path.
        """
        stamp = time.strftime("%Y%m%d-%H%M%S")
        target = self._path.with_name(f"{self._path.name}.{stamp}.{kind}")
        n = 1
        while target.exists():
            target = self._path.with_name(f"{self._path.name}.{stamp}-{n}.{kind}")
            n += 1
        os.replace(self._path, target)
        return target

    def _write(self) -> None:
        """Save the current state atomically. The caller must hold the lock."""
        tmp = self._path.with_name(self._path.name + ".tmp")
        self._path.parent.mkdir(parents=True, exist_ok=True)
        with open(tmp, "w") as f:
            f.write(json.dumps({"events": self._events, "meta": self._meta}, indent=2))
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self._path)
