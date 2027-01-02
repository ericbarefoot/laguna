"""Saves the gantry's position to a file, to survive a power cycle.

The controller forgets its position when it loses power. See
`GantryController.restore_last_position()`.
"""

from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Any, Dict, Optional


class GantryPositionStore:
    """A JSON file with the last known position of each axis.

    The file is replaced in one step, so a crash cannot leave half of it.
    """

    def __init__(self, path: str) -> None:
        """Choose the file. It is not read or created yet.

        Args:
            path: File to use.
        """
        self._path = Path(path)

    def save(self, positions: Dict[str, float]) -> None:
        """Save positions along with the current time, replacing the earlier ones.

        Args:
            positions: Position in mm by axis name.

        Raises:
            OSError: If the file cannot be written.
        """
        tmp = self._path.with_suffix(".tmp")
        self._path.parent.mkdir(parents=True, exist_ok=True)
        tmp.write_text(json.dumps({"positions": positions, "wall_time": time.time()}, indent=2))
        os.replace(tmp, self._path)

    def load(self) -> Optional[Dict[str, Any]]:
        """Read the saved positions.

        Returns:
            A dict with `positions` (mm by axis name) and `wall_time` (Unix time of the
            save). None if the file is missing or unreadable.
        """
        if not self._path.exists():
            return None
        try:
            data = json.loads(self._path.read_text())
        except (json.JSONDecodeError, OSError):
            return None
        if not isinstance(data, dict) or "positions" not in data:
            return None
        return data
