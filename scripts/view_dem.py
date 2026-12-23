"""View DEMs written by ``laguna.postprocess``.

Needs the ``postprocess`` extra (``pip install -e ".[postprocess]"``).

Examples:
    python scripts/view_dem.py tmp/rig_validation/postprocess/postprocessed/dem
    python scripts/view_dem.py a.tif b.tif --diff
    python scripts/view_dem.py a.tif --save a.png
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import rasterio
from matplotlib.colors import LightSource


def load(path: Path) -> tuple[np.ndarray, list[float]]:
    """Read a DEM, with empty cells as NaN, and its (left, right, bottom, top) in mm."""
    with rasterio.open(path) as src:
        z = src.read(1).astype(float)
        if src.nodata is not None:
            z[z == src.nodata] = np.nan
        b = src.bounds
    return z, [b.left, b.right, b.bottom, b.top]


def data_window(z: np.ndarray, extent: list[float]) -> tuple[list[float], list[float]]:
    """X and Y limits around the cells that hold data, with a small margin."""
    rows, cols = np.nonzero(np.isfinite(z))
    left, right, bottom, top = extent
    dx, dy = (right - left) / z.shape[1], (top - bottom) / z.shape[0]
    xlim = [left + cols.min() * dx - 10, left + (cols.max() + 1) * dx + 10]
    ylim = [top - (rows.max() + 1) * dy - 10, top - rows.min() * dy + 10]
    return xlim, ylim


def draw(ax, z: np.ndarray, extent: list[float], title: str, *, diff: bool, exaggerate: float):
    """Plot one DEM (hillshaded) or one difference map on `ax`."""
    if not np.isfinite(z).any():
        ax.set_title(f"{title}\nNO DATA")
        return
    lo, hi = np.nanpercentile(z, [1, 99])  # a few spikes must not flatten the colour scale
    if diff:
        hi = max(abs(lo), abs(hi)) or 1.0
        lo, cmap = -hi, plt.get_cmap("RdBu_r")
    else:
        cmap = plt.get_cmap("viridis")
    norm = plt.Normalize(lo, hi if hi > lo else lo + 1.0)
    if diff:
        image = cmap(norm(z))
    else:
        filled = np.where(np.isfinite(z), z, np.nanmedian(z))
        image = LightSource(azdeg=315, altdeg=45).shade(
            filled, cmap=cmap, norm=norm, vert_exag=exaggerate, blend_mode="soft"
        )
    image[~np.isfinite(z)] = (0.85, 0.85, 0.85, 1.0)  # empty cells: grey
    ax.imshow(image, extent=extent, interpolation="nearest")
    xlim, ylim = data_window(z, extent)
    ax.set_xlim(xlim)
    ax.set_ylim(ylim)
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title(f"{title}\n{np.nanmin(z):.1f} to {np.nanmax(z):.1f} mm")
    ax.figure.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=cmap), ax=ax, label="mm", shrink=0.8)


def main() -> None:
    """Parse the command line and show or save the plot."""
    ap = argparse.ArgumentParser(description="View DEM GeoTIFFs.")
    ap.add_argument("inputs", nargs="+", type=Path, help=".tif files or folders of them")
    ap.add_argument(
        "--diff", action="store_true", help="plot second minus first (exactly two DEMs)"
    )
    ap.add_argument("--exaggerate", type=float, default=5.0, help="hillshade vertical exaggeration")
    ap.add_argument("--save", type=Path, help="write a PNG instead of opening a window")
    args = ap.parse_args()

    files = []
    for p in args.inputs:
        files += sorted(p.glob("*.tif")) if p.is_dir() else [p]
    if not files:
        ap.error("no .tif files found")
    dems = [load(f) for f in files]

    if args.diff:
        if len(dems) != 2 or dems[0][0].shape != dems[1][0].shape or dems[0][1] != dems[1][1]:
            ap.error("--diff needs exactly two DEMs on the same grid")
        delta = dems[1][0] - dems[0][0]
        if not np.isfinite(delta).any():
            ap.error("the two DEMs share no cells with data")
        dems, titles = [(delta, dems[0][1])], [f"{files[1].stem} minus {files[0].stem}"]
    else:
        titles = [f.stem for f in files]

    fig, axes = plt.subplots(
        1, len(dems), figsize=(6 * len(dems), 8), squeeze=False, layout="constrained"
    )
    for ax, (z, extent), title in zip(axes[0], dems, titles):
        draw(ax, z, extent, title, diff=args.diff, exaggerate=args.exaggerate)
    if args.save:
        fig.savefig(args.save, dpi=150)
        print(f"wrote {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
