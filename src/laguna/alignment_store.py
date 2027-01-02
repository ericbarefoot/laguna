"""Save and reload the results of a Gocator alignment.

Each run has its own folder under `calibration/results/`, apart from the
experiment data. Nothing in this module moves the gantry.
"""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path
from typing import Any, Dict, Optional, Sequence, Union

import numpy as np

from .scanner.pointcloud import SurfaceScan

logger = logging.getLogger(__name__)

#: Where alignment/calibration runs are written, kept separate from experiment
#: data (``data/``) on purpose. Relative to the working directory, like ``data/``.
CALIBRATION_RESULTS_DIR = Path("calibration/results")

#: Names of the three alignment passes, in acquisition order.
PASS_NAMES = ("P1", "P2", "P3")

_BLOCK_FILE = "block_location.json"
_CORNERS_FILE = "block_corners.json"
_SOLUTION_FILE = "alignment.json"
_SOURCE_FILE = "loaded_from.json"


def _plain(value: Any) -> Any:
    """Convert NumPy values to plain Python ones for JSON.

    Args:
        value: Any nested value.

    Returns:
        The same structure without NumPy types. Tuples become lists.
    """
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    return value


class AlignmentStore:
    """Files from one alignment run.

    The folder is created at the first save, so opening an old run for reading
    changes nothing. Saving the same item again overwrites it.

    Attributes:
        directory: Folder that holds the run.
    """

    def __init__(self, directory: Union[str, Path]) -> None:
        """Point at a run's folder without creating it.

        Args:
            directory: Folder of an existing or a new run.
        """
        self.directory = Path(directory)

    @classmethod
    def new_run(
        cls, root: Union[str, Path] = CALIBRATION_RESULTS_DIR, prefix: str = "seam_test"
    ) -> "AlignmentStore":
        """Choose a folder for a new run, named with the current time.

        Args:
            root: Folder that holds all runs.
            prefix: Start of the folder name.

        Returns:
            The store. Its folder does not exist yet.
        """
        return cls(Path(root) / time.strftime(f"{prefix}_%Y%m%d_%H%M%S"))

    # -- helpers -----------------------------------------------------------

    def _write_json(self, name: str, payload: Dict[str, Any]) -> Path:
        self.directory.mkdir(parents=True, exist_ok=True)
        path = self.directory / name
        path.write_text(json.dumps(_plain(payload), indent=2))
        return path

    def _read_json(self, name: str) -> Optional[Dict[str, Any]]:
        path = self.directory / name
        if not path.exists():
            return None
        return json.loads(path.read_text())

    # -- the block's position (WTT12L scan) ----------------------------------

    def save_block(
        self,
        block_center_gantry: Sequence[float],
        transects: Optional[Dict[str, Dict[str, float]]] = None,
        block_size_mm: Optional[Sequence[float]] = None,
    ) -> Path:
        """Save the calibration block's position.

        Args:
            block_center_gantry: Block centre in gantry coordinates, in mm. Only X and
                Y are kept.
            transects: Details of the rangefinder transects that found it.
            block_size_mm: Block dimensions in mm.

        Returns:
            The file written.
        """
        return self._write_json(_BLOCK_FILE, {
            "block_center_gantry_mm": [float(v) for v in block_center_gantry][:2],
            "reverse_positions_fixed": True,
            "transects": transects or {},
            "block_size_mm": list(block_size_mm) if block_size_mm is not None else None,
            "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
        })

    def load_block(self) -> Optional[np.ndarray]:
        """Load the block centre.

        Logs a warning if the run comes from before the reverse-scan position fix.

        Returns:
            Gantry X and Y in mm, or None if it was not saved.
        """
        data = self._read_json(_BLOCK_FILE)
        if data is None:
            # Older runs only wrote it inside the solution file.
            data = self._read_json(_SOLUTION_FILE)
            if not data or "B_W" not in data:
                return None
            self._warn_if_unfixed(None)
            return np.asarray(data["B_W"], dtype=float)
        self._warn_if_unfixed(data)
        return np.asarray(data["block_center_gantry_mm"], dtype=float)

    def _warn_if_unfixed(self, block_file: Optional[Dict[str, Any]]) -> None:
        """Warn if a stored block position is probably wrong.

        Runs saved before 2026-10-08 labelled reverse scans with the wrong positions.
        Their block centre is off by about half a scan length on each axis.

        Args:
            block_file: Contents of the block file, or None if the run has none.
        """
        if block_file is None or not block_file.get("reverse_positions_fixed"):
            logger.warning(
                "block position in %s was saved before the reverse-scan position fix "
                "(2026-10-08) and is probably off by about half a scan length in each axis; "
                "re-scan, or give the block centre explicitly (B_W_KNOWN)", self.directory,
            )

    # -- the three Gocator passes --------------------------------------------

    def save_pass(self, name: str, scan: SurfaceScan) -> Path:
        """Save one alignment scan.

        Args:
            name: `"P1"`, `"P2"` or `"P3"`.
            scan: The scan.

        Returns:
            The file written.

        Raises:
            ValueError: If the name is not one of those.
        """
        if name not in PASS_NAMES:
            raise ValueError(f"pass name must be one of {PASS_NAMES}, got {name!r}")
        return scan.save_npz(self.directory / f"align_{name}.npz")

    def load_passes(self) -> Dict[str, SurfaceScan]:
        """Load the alignment scans that were saved.

        Returns:
            Scans by pass name. Missing passes are left out.
        """
        out: Dict[str, SurfaceScan] = {}
        for name in PASS_NAMES:
            path = self.directory / f"align_{name}.npz"
            if path.exists():
                out[name] = SurfaceScan.from_npz(path)
        return out

    # -- picked block corners ------------------------------------------------

    def save_corners(self, corners: Dict[str, Sequence[float]]) -> Path:
        """Save the block corners picked in the scans.

        Args:
            corners: Coordinates in mm by corner name.

        Returns:
            The file written.
        """
        return self._write_json(_CORNERS_FILE, {k: [float(v) for v in c] for k, c in corners.items()})

    def load_corners(self) -> Dict[str, tuple]:
        """Load the picked block corners.

        Returns:
            Coordinates in mm by corner name. Empty if none were saved.
        """
        data = self._read_json(_CORNERS_FILE) or {}
        return {k: tuple(float(v) for v in c) for k, c in data.items()}

    # -- the solved alignment -------------------------------------------------

    def save_solution(
        self,
        block_center_gantry: Sequence[float],
        mounting: Dict[str, str],
        translation: Sequence[float],
        transects: Optional[Dict[str, Dict[str, float]]] = None,
    ) -> Path:
        """Save the solved alignment.

        Args:
            block_center_gantry: Block centre in gantry coordinates, in mm. Only X and
                Y are kept.
            mounting: Axis map, in the form that `SensorMounting.to_dict()` returns.
            translation: Gocator offset in mm, for `frames.instruments.gocator`.
            transects: Details of the rangefinder transects.

        Returns:
            The file written.
        """
        return self._write_json(_SOLUTION_FILE, {
            "B_W": [float(v) for v in block_center_gantry][:2],
            "mounting": dict(mounting),
            "translation": [float(v) for v in translation],
            "wtt12l": transects or {},
        })

    def load_solution(self) -> Optional[Dict[str, Any]]:
        """Load the solved alignment.

        Returns:
            Dict with `B_W` (block centre, mm), `mounting`, `translation` (mm) and
            `wtt12l` (transect details), or None if it was not saved.
        """
        return self._read_json(_SOLUTION_FILE)

    # -- provenance ---------------------------------------------------------------

    def note_loaded_from(self, source: "AlignmentStore", what: Sequence[str]) -> Path:
        """Record that this run reuses results from another one.

        Args:
            source: Run the results came from.
            what: Names of the items reused.

        Returns:
            The file written.
        """
        return self._write_json(_SOURCE_FILE, {
            "source": str(source.directory),
            "reused": list(what),
            "when": time.strftime("%Y-%m-%d %H:%M:%S"),
        })

    @staticmethod
    def latest(
        root: Union[str, Path] = CALIBRATION_RESULTS_DIR,
        having: str = "block",
        pattern: str = "seam_test_*",
    ) -> Optional["AlignmentStore"]:
        """Find the newest run that holds a given result.

        Runs are ordered by folder name.

        Args:
            root: Folder that holds all runs.
            having: `"block"`, `"passes"` (all three) or `"solution"`.
            pattern: Glob pattern for run folders.

        Returns:
            The run, or None if there is no match.

        Raises:
            ValueError: If `having` is not one of those.
        """
        checks = {
            "block": lambda s: s.load_block() is not None,
            "passes": lambda s: len(s.load_passes()) == len(PASS_NAMES),
            "solution": lambda s: s.load_solution() is not None,
        }
        if having not in checks:
            raise ValueError(f"having must be one of {sorted(checks)}, got {having!r}")
        for folder in sorted(Path(root).glob(pattern), reverse=True):
            if folder.is_dir():
                store = AlignmentStore(folder)
                if checks[having](store):
                    return store
        return None
