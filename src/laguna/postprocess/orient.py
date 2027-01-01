"""Find a scan's files and read its points in the configured coordinates."""

from __future__ import annotations

from pathlib import Path

import laspy
import numpy as np

from ..frames import orient_scan
from ..scanner.pointcloud import SurfaceScan
from .config import PostprocessConfig

POINT_SUFFIXES = (".laz", ".las")
SCAN_SUFFIXES = POINT_SUFFIXES + (".npz",)


def scan_base(scan: str | Path) -> Path:
    """Remove the scan suffix from a path.

    Only `.laz`, `.las` and `.npz` are removed, so a name like `pass_0.5m` stays
    whole.

    Args:
        scan: Path of a scan, with or without a suffix.

    Returns:
        The path without the suffix.
    """
    scan = Path(scan)
    if scan.suffix.lower() in SCAN_SUFFIXES:
        return scan.with_name(scan.stem)
    return scan


def _sibling(base: Path, suffix: str) -> Path:
    return base.with_name(base.name + suffix)


def scan_files(scan: str | Path) -> dict[str, Path | None]:
    """Find the files that belong to a scan.

    Args:
        scan: Path of any of its files, or without a suffix.

    Returns:
        Dict with `points` (`.laz` or `.las`) and `npz`. None for a missing one.
    """
    base = scan_base(scan)
    points = next((p for p in (_sibling(base, s) for s in POINT_SUFFIXES) if p.exists()), None)
    npz = _sibling(base, ".npz")
    return {"points": points, "npz": npz if npz.exists() else None}


def source_file(scan: str | Path, cfg: PostprocessConfig | None = None) -> Path:
    """Choose the file to read for a scan.

    Args:
        scan: Path of any of its files, or without a suffix.
        cfg: Settings. With `orient: metadata`, this is always the `.npz`.

    Returns:
        The file. Otherwise the point file is preferred.

    Raises:
        FileNotFoundError: If the needed file does not exist.
    """
    files = scan_files(scan)
    if cfg is not None and cfg.orient == "metadata":
        if files["npz"] is None:
            raise FileNotFoundError(
                f"orient: metadata needs {_sibling(scan_base(scan), '.npz').name}, which "
                "holds the gantry position; only the point file was found"
            )
        return files["npz"]
    src = files["points"] or files["npz"]
    if src is None:
        raise FileNotFoundError(f"no .laz, .las or .npz for {scan_base(scan)}")
    return src


def oriented_points(scan: str | Path, cfg: PostprocessConfig | None = None) -> np.ndarray:
    """Read a scan's points in the configured coordinates.

    Args:
        scan: Path of any of its files, or without a suffix.
        cfg: Settings. Without them, the points are returned as saved.

    Returns:
        Array of x, y and z in mm, one row for each point.

    Raises:
        FileNotFoundError: If the needed file does not exist.
    """
    src = source_file(scan, cfg)
    if src.suffix == ".npz":
        surface = SurfaceScan.from_npz(src)
        if cfg is not None and cfg.orient == "metadata":
            surface = orient_scan(surface, frames=cfg.frames)
        # float32, as save_scan uses for the .laz: the ground filter is sensitive
        # enough that float64 points move ~6% of DEM cells by up to 1 mm.
        xyz = surface.to_points(drop_invalid=True, dtype=np.float32).astype(np.float64)
    else:
        las = laspy.read(src)
        xyz = np.column_stack([las.x, las.y, las.z])
    if cfg is None or cfg.transform.is_identity:
        return xyz
    return cfg.transform.apply(xyz)


def write_points(xyz: np.ndarray, path: Path) -> None:
    """Write points to a LAS or LAZ file, to the nearest 0.0001 mm.

    Args:
        xyz: Array of x, y and z in mm.
        path: File to write.
    """
    header = laspy.LasHeader(point_format=0, version="1.4")
    header.scales = np.array([1e-4] * 3)
    header.offsets = np.floor(xyz.min(axis=0)) if len(xyz) else np.zeros(3)
    las = laspy.LasData(header)
    las.x, las.y, las.z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    las.write(path)


def prepare_points(scan: str | Path, cfg: PostprocessConfig, tmp: Path) -> tuple[Path, int]:
    """Provide a point file that LAStools can read.

    Args:
        scan: Path of any of the scan's files, or without a suffix.
        cfg: Settings.
        tmp: Folder for a new file, if one is needed.

    Returns:
        Tuple of the file and its number of points.

    Raises:
        FileNotFoundError: If the needed file does not exist.
    """
    src = source_file(scan, cfg)
    if src.suffix in POINT_SUFFIXES and cfg.orient == "scanner":
        with laspy.open(src) as f:
            return src, f.header.point_count
    xyz = oriented_points(scan, cfg)
    write_points(xyz, tmp / "oriented.laz")
    return tmp / "oriented.laz", len(xyz)
