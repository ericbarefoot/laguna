"""Append-only CSV record of what happened during an experiment."""

import csv
import os
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional


_HEADER = [
    "event_id", "wall_time_iso", "wall_time_unix", "runtime_s",
    "subsystem", "event_type", "result", "notes", "refers_to",
]


def _last_event_id(path: Path) -> int:
    """Find the last event ID in an existing log.

    Skips rows without a valid ID, such as one cut short by a crash.

    Args:
        path: Event log file.

    Returns:
        The ID, or 0 if there is none.
    """
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    for row in reversed(rows):
        if row:
            try:
                return int(row[0])
            except ValueError:
                continue
    return 0


def _ends_with_newline(path: Path) -> bool:
    """Check whether a file ends with a line break.

    Args:
        path: File to check.

    Returns:
        True if it does, or if it is empty.
    """
    with open(path, "rb") as f:
        f.seek(0, os.SEEK_END)
        if f.tell() == 0:
            return True
        f.seek(-1, os.SEEK_END)
        return f.read(1) in (b"\n", b"\r")


class EventLog:
    """Thread-safe event log written to a CSV file.

    Each row is flushed to disk before `log()` returns, so it survives a power
    cut. Opening an existing file adds to it and continues its numbering.

    The columns are `event_id`, `wall_time_iso` (UTC), `wall_time_unix`,
    `runtime_s`, `subsystem`, `event_type`, `result`, `notes` and `refers_to`.
    """

    def __init__(self, path: str) -> None:
        """Open a log, creating the file and its directory if needed.

        If a crash left the last row without a line break, one is added so that the
        next row stays separate.

        Args:
            path: CSV file to append to.
        """
        self._path = Path(path)
        self._lock = threading.Lock()
        self._path.parent.mkdir(parents=True, exist_ok=True)
        write_header = not self._path.exists() or self._path.stat().st_size == 0
        self._next_id = 1 if write_header else _last_event_id(self._path) + 1
        needs_newline = not write_header and not _ends_with_newline(self._path)
        self._open()
        if needs_newline:
            self._fh.write("\n")
        if write_header:
            self._writer.writerow(_HEADER)
        self._sync()

    def _open(self) -> None:
        self._fh = open(self._path, "a", newline="")
        self._writer = csv.writer(self._fh)

    def _sync(self) -> None:
        # fsync, not just flush: rows are seconds apart at most, and a
        # power cut otherwise loses whatever the OS hadn't written back yet
        # — exactly the rows describing what led up to it.
        self._fh.flush()
        os.fsync(self._fh.fileno())

    def log(
        self,
        runtime_s: float,
        subsystem: str,
        event_type: str,
        result: str = "ok",
        notes: str = "",
        refers_to: Optional[int] = None,
    ) -> int:
        """Append one event.

        The wall time is taken now. A log that has been closed is reopened, so late
        events are kept.

        Args:
            runtime_s: Experiment time of the event, in seconds.
            subsystem: Name of the subsystem that acted.
            event_type: What happened, such as `"go_to_elevation"`.
            result: Outcome. `"ok"`, or text such as `"error: ..."`.
            notes: Free text.
            refers_to: ID of an earlier event that this one is about.

        Returns:
            The new event's ID.
        """
        now = time.time()
        iso = datetime.fromtimestamp(now, tz=timezone.utc).isoformat()
        with self._lock:
            if self._fh.closed:
                # A late row (a scheduled action finishing, a disconnect)
                # after close() used to raise in whatever thread logged it
                # and be lost. Reopen and keep it.
                self._open()
            event_id = self._next_id
            self._next_id += 1
            self._writer.writerow([
                event_id, iso, f"{now:.6f}", f"{runtime_s:.3f}", subsystem,
                event_type, result, notes, "" if refers_to is None else refers_to,
            ])
            self._sync()
        return event_id

    def close(self) -> None:
        """Flush and close the file. Safe to call twice."""
        with self._lock:
            if self._fh.closed:
                return
            self._sync()
            self._fh.close()
