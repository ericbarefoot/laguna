"""Find a raised rectangular block in a point cloud."""

from __future__ import annotations

from typing import Any, Dict, Optional, Sequence

import numpy as np

try:  # scipy is a core dependency of the scanner stack; guard only for clarity of the error
    from scipy import ndimage
except ImportError as exc:  # pragma: no cover
    raise ImportError("laguna.scanner.block_finder needs scipy") from exc

#: Cells the block's footprint may span relative to the expected area before a
#: blob is rejected as "not the block" (a wall, a ledge, a speck).
_AREA_TOLERANCE = (0.25, 4.0)


def find_block(
    points: np.ndarray,
    *,
    expected_size_mm: Optional[Sequence[float]] = None,
    min_height_mm: float = 20.0,
    cell_mm: float = 5.0,
    background_mm: float = 500.0,
    roi_mask: Optional[np.ndarray] = None,
    edge_percentile: float = 0.5,
) -> Optional[Dict[str, Any]]:
    """Locate a block that stands above the surrounding bed.

    The bed height is estimated locally, so a sloping or uneven bed is allowed.
    The block's sides should run along X and Y, because its extent is measured on
    those axes.

    Args:
        points: Points of shape (N, 3), in mm. Extra columns are ignored.
        expected_size_mm: Block size in X and Y, in mm. The candidate closest in
            area is chosen, and ones below a quarter or above four times the area
            are rejected. Without it the largest candidate is chosen.
        min_height_mm: Smallest height above the bed, in mm. Keep it well below
            the block's height.
        cell_mm: Grid cell size in mm.
        background_mm: Width of the window used to estimate the bed, in mm. It
            should be much wider than the block.
        roi_mask: True for points where the block may be. One value for each
            point.
        edge_percentile: Percentage of points trimmed at each edge before the
            extent is measured.

    Returns:
        Dict in mm, or None if no block was found. `center`, `size`, `lo` and `hi`
        are X and Y pairs, `bed_z` and `top_z` are heights, and `n` is the number
        of points on the block.
    """
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] < 3 or len(pts) < 100:
        return None
    keep = np.isfinite(pts[:, :3]).all(axis=1)
    pts = pts[keep]
    if roi_mask is not None:
        roi_mask = np.asarray(roi_mask, dtype=bool)[keep]
    if len(pts) < 100:
        return None

    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    x0, y0 = x.min(), y.min()

    # Local bed on a coarse grid (cheap median), looked up per fine cell.
    bg_cell = max(cell_mm, 20.0)
    bx, by = ((x - x0) // bg_cell).astype(int), ((y - y0) // bg_cell).astype(int)
    coarse_sum = np.zeros((bx.max() + 1, by.max() + 1))
    coarse_n = np.zeros_like(coarse_sum)
    np.add.at(coarse_sum, (bx, by), z)
    np.add.at(coarse_n, (bx, by), 1.0)
    with np.errstate(invalid="ignore", divide="ignore"):
        coarse = coarse_sum / coarse_n
    coarse[coarse_n == 0] = np.nanmedian(coarse)
    window = max(3, int(round(background_mm / bg_cell)) | 1)
    bed_coarse = ndimage.median_filter(coarse, size=window, mode="nearest")

    fx, fy = ((x - x0) // cell_mm).astype(int), ((y - y0) // cell_mm).astype(int)
    shape = (fx.max() + 1, fy.max() + 1)
    fine_sum = np.zeros(shape)
    fine_n = np.zeros(shape)
    np.add.at(fine_sum, (fx, fy), z)
    np.add.at(fine_n, (fx, fy), 1.0)
    with np.errstate(invalid="ignore", divide="ignore"):
        fine = fine_sum / fine_n
    ci = np.minimum((np.arange(shape[0]) * cell_mm // bg_cell).astype(int), bed_coarse.shape[0] - 1)
    cj = np.minimum((np.arange(shape[1]) * cell_mm // bg_cell).astype(int), bed_coarse.shape[1] - 1)
    bed = bed_coarse[np.ix_(ci, cj)]

    high = (fine_n > 0) & ((fine - bed) > min_height_mm)
    if roi_mask is not None:
        roi_cells = np.zeros(shape, bool)
        roi_cells[fx[roi_mask], fy[roi_mask]] = True
        high &= ndimage.binary_dilation(roi_cells, iterations=1)
    high = ndimage.binary_opening(ndimage.binary_closing(high, iterations=2), iterations=2)
    labels, count = ndimage.label(high)
    if count == 0:
        return None

    areas = ndimage.sum(high, labels, range(1, count + 1)) * cell_mm**2
    if expected_size_mm is not None:
        target = float(expected_size_mm[0]) * float(expected_size_mm[1])
        ratio = areas / target
        ok = (ratio >= _AREA_TOLERANCE[0]) & (ratio <= _AREA_TOLERANCE[1])
        if not ok.any():
            return None
        pick = int(np.argmin(np.where(ok, np.abs(np.log(np.maximum(ratio, 1e-9))), np.inf)))
    else:
        pick = int(np.argmax(areas))
    chosen = labels[fx, fy] == pick + 1
    if roi_mask is not None:
        chosen &= roi_mask
    blob = pts[chosen]
    if len(blob) < 50:
        return None

    lo = np.percentile(blob[:, :2], edge_percentile, axis=0)
    hi = np.percentile(blob[:, :2], 100.0 - edge_percentile, axis=0)
    cells = labels == pick + 1
    return {
        "center": (lo + hi) / 2, "size": hi - lo, "lo": lo, "hi": hi,
        "bed_z": float(np.median(bed[cells])), "top_z": float(np.median(blob[:, 2])),
        "n": int(len(blob)),
    }
