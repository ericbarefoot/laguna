"""Turn saved scans into clean elevation maps (DEMs).

Each scan is clipped to a region, cleared of noise, reduced to ground points
and gridded. This uses LAStools, which must be installed separately. The
`laguna-postprocess` command does the same from a terminal.

Example:
    >>> cfg = load_postprocess_config("postprocess.yaml")
    >>> results = run(["scans/"], cfg)
"""

from .config import (
    ORIENT_MODES,
    DemParams,
    GroundParams,
    NoiseParams,
    PostprocessConfig,
    load_postprocess_config,
    save_postprocess_config,
)
from .lastools import LastoolsError
from .orient import oriented_points, scan_files, source_file
from .pipeline import ScanResult, find_scans, is_current, output_paths, process_scan, run
from .regions import Circle, Polygon, Rect

__all__ = [
    "ORIENT_MODES",
    "Circle",
    "DemParams",
    "GroundParams",
    "LastoolsError",
    "NoiseParams",
    "Polygon",
    "PostprocessConfig",
    "Rect",
    "ScanResult",
    "find_scans",
    "is_current",
    "load_postprocess_config",
    "oriented_points",
    "output_paths",
    "process_scan",
    "run",
    "save_postprocess_config",
    "scan_files",
    "source_file",
]
