"""Identity, output directory and timeline of one experiment run.

Everything that a run produces goes under `<root>/<run_id>/`. Its `run.json`
lists the output files and records when the run started, paused and ended, so
wall times and experiment times can be converted later.
"""

from __future__ import annotations

import json
import logging
import os
import secrets
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)

MANIFEST_NAME = "run.json"


def new_run_id() -> str:
    """Create a run identifier that sorts by time.

    Returns:
        UTC time and four random hex digits, such as `20260102T030405Z-9f1c`.
    """
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return f"{stamp}-{secrets.token_hex(2)}"


#: Serialises write(). It's called from clock pause/resume hooks, scheduler
#: threads (record_output) and the main thread at once, and two overlapping
#: writes to the one shared temp file could publish a spliced, unparseable
#: run.json — the runtime↔wall timeline a resume depends on.
_WRITE_LOCK = threading.Lock()


class RunContext:
    """One run's outputs and its timeline.

    Attributes:
        run_id: Identifier of the run.
        speed_factor: Experiment seconds per real second.
        root: Directory that holds run directories. None to write nothing.
        started_wall: Unix time of the start, or None.
        ended_wall: Unix time of the end, or None.
        pauses: `[paused, resumed]` pairs of Unix times. `resumed` is None while
            the pause is still open.
        outputs: One dict for each recorded output.
    """

    def __init__(
        self,
        root: Optional[str] = None,
        run_id: Optional[str] = None,
        speed_factor: float = 1.0,
    ) -> None:
        """Describe a run without writing anything.

        Args:
            root: Directory that holds run directories. None turns off the run
                directory and the manifest.
            run_id: Identifier to use. Generated if omitted.
            speed_factor: Experiment seconds per real second. Not 1 only for
                rehearsals.
        """
        self.run_id = run_id or new_run_id()
        #: Experiment seconds per real second, so runtime_at()/wall_at() stay
        #: correct for an accelerated rehearsal. Recorded in the manifest
        #: because a file written during one is otherwise indistinguishable
        #: from a real run's, and its timestamps would convert wrongly.
        self.speed_factor = float(speed_factor)
        self.root = Path(root) if root else None
        self.started_wall: Optional[float] = None
        self.ended_wall: Optional[float] = None
        #: (paused_at_wall, resumed_at_wall); the tail may be open.
        self.pauses: List[List[Optional[float]]] = []
        self.outputs: List[Dict[str, Any]] = []

    # ------------------------------------------------------------------

    @property
    def directory(self) -> Optional[Path]:
        """This run's directory, created on first use. None without a root."""
        if self.root is None:
            return None
        path = self.root / self.run_id
        path.mkdir(parents=True, exist_ok=True)
        return path

    def path_for(
        self, subsystem: str, default_dir: str, configured_dir: Optional[str] = None
    ) -> Path:
        """Choose the output directory for a subsystem.

        A directory set by the user wins. Otherwise it is a folder in the run
        directory, or `default_dir` if the run has no directory.

        Args:
            subsystem: Subsystem name, used as the folder name.
            default_dir: Directory to use when the run has no root.
            configured_dir: Directory from the user's config. Pass None if it came
                from a built-in default, otherwise it overrides the run directory.

        Returns:
            The directory. It is created only when inside the run directory.
        """
        if configured_dir is not None:
            if self.directory is not None:
                logger.info(
                    "[%s] keeping configured output_dir %s instead of the run directory",
                    subsystem, configured_dir,
                )
            return Path(configured_dir)
        directory = self.directory
        if directory is None:
            return Path(default_dir)
        path = directory / subsystem
        path.mkdir(parents=True, exist_ok=True)
        return path

    # ------------------------------------------------------------------
    # Timeline
    # ------------------------------------------------------------------

    def started(self) -> None:
        """Record the start time as now and save."""
        self.started_wall = time.time()
        self.write()

    def paused(self) -> None:
        """Record the start of a pause and save. Ignored if already paused."""
        # Guard against a double pause leaving two open intervals, which
        # would make the mapping ambiguous rather than merely wrong.
        if self.pauses and self.pauses[-1][1] is None:
            return
        self.pauses.append([time.time(), None])
        self.write()

    def resumed(self) -> None:
        """Record the end of the open pause and save. Ignored if not paused."""
        if self.pauses and self.pauses[-1][1] is None:
            self.pauses[-1][1] = time.time()
            self.write()

    def ended(self) -> None:
        """Record the end time, close any open pause and save."""
        self.ended_wall = time.time()
        if self.pauses and self.pauses[-1][1] is None:
            self.pauses[-1][1] = self.ended_wall
        self.write()

    def paused_before(self, wall: float) -> float:
        """Add up the time spent paused before an instant.

        Args:
            wall: Unix time.

        Returns:
            Paused time in real seconds.
        """
        total = 0.0
        for start, end in self.pauses:
            if start >= wall:
                break
            total += min(end if end is not None else wall, wall) - start
        return total

    def runtime_at(self, wall: float) -> float:
        """Convert a wall time to experiment time.

        Args:
            wall: Unix time.

        Returns:
            Experiment time in seconds. Negative before the start.

        Raises:
            RuntimeError: If the run has no recorded start time.
        """
        if self.started_wall is None:
            raise RuntimeError("this run has no recorded start time")
        return (wall - self.started_wall - self.paused_before(wall)) * self.speed_factor

    def wall_at(self, runtime_s: float) -> float:
        """Convert an experiment time to wall time.

        A time that falls exactly on a pause maps to the moment the pause began.

        Args:
            runtime_s: Experiment time in seconds.

        Returns:
            Unix time.

        Raises:
            RuntimeError: If the run has no recorded start time.
        """
        if self.started_wall is None:
            raise RuntimeError("this run has no recorded start time")
        wall = self.started_wall + runtime_s / self.speed_factor
        for start, end in self.pauses:
            if start >= wall:
                break
            wall += (end if end is not None else start) - start
        return wall

    # ------------------------------------------------------------------

    def record_output(
        self,
        subsystem: str,
        path: Any,
        runtime_s: Optional[float] = None,
        **extra: Any,
    ) -> None:
        """Add an output file to the manifest and save.

        Args:
            subsystem: Subsystem that produced it.
            path: Location of the file.
            runtime_s: Experiment time of the data, in seconds.
            **extra: More fields to store. Values must be valid in JSON.
        """
        self.outputs.append(
            {
                "subsystem": subsystem,
                "path": str(path),
                "runtime_s": runtime_s,
                "wall_time": time.time(),
                **extra,
            }
        )
        self.write()

    def stamp(self, runtime_s: Optional[float] = None) -> Dict[str, Any]:
        """Return the fields that tie a data file to this run.

        Args:
            runtime_s: Experiment time of the data, in seconds.

        Returns:
            Dict with `run_id`, `runtime_s` and `wall_time` (Unix time, now).
        """
        return {
            "run_id": self.run_id,
            "runtime_s": runtime_s,
            "wall_time": time.time(),
        }

    def to_dict(self) -> Dict[str, Any]:
        """Return the manifest's contents.

        Returns:
            Dict that `load()` can read once it is saved as JSON.
        """
        return {
            "run_id": self.run_id,
            "speed_factor": self.speed_factor,
            "started_wall": self.started_wall,
            "ended_wall": self.ended_wall,
            "pauses": [list(p) for p in self.pauses],
            "outputs": self.outputs,
        }

    def write(self) -> Optional[Path]:
        """Save the manifest atomically. Never raises.

        Returns:
            Path of `run.json`. None if the run has no root, or if saving failed; a
            failure is logged.
        """
        try:
            directory = self.directory
            if directory is None:
                return None
            path = directory / MANIFEST_NAME
            tmp = path.with_suffix(".tmp")
            with _WRITE_LOCK:
                with open(tmp, "w") as f:
                    f.write(json.dumps(self.to_dict(), indent=2))
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(tmp, path)
            return path
        except Exception as exc:
            # Broad on purpose, and the mkdir is inside the try: a bad root
            # raises ValueError rather than OSError. Bookkeeping trouble must
            # never take down a running experiment.
            logger.warning("Could not write the run manifest: %s", exc)
            return None

    @classmethod
    def load(cls, path: str) -> "RunContext":
        """Read a run back from its manifest.

        Args:
            path: The `run.json` file or the run directory.

        Returns:
            The run, with its timeline and outputs.

        Raises:
            OSError: If the manifest cannot be read.
        """
        p = Path(path)
        if p.is_dir():
            p = p / MANIFEST_NAME
        data = json.loads(p.read_text())
        ctx = cls(root=str(p.parent.parent), run_id=data["run_id"],
                  speed_factor=data.get("speed_factor", 1.0))
        ctx.started_wall = data.get("started_wall")
        ctx.ended_wall = data.get("ended_wall")
        ctx.pauses = [list(x) for x in data.get("pauses", [])]
        ctx.outputs = list(data.get("outputs", []))
        return ctx

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        """Return a short description for debugging."""
        return f"RunContext({self.run_id!r}, outputs={len(self.outputs)})"


__all__ = ["RunContext", "new_run_id", "MANIFEST_NAME"]
