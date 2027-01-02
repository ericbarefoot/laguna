"""Plot scans, survey plans and calibration results.

Plots are in experiment coordinates, in mm. They need matplotlib, which comes
with the `laguna[viz]` extra.

Exclusion fences are not drawn. They limit the gantry's commanded point and do
not show the space that the machine itself takes up.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Iterable, Optional, Sequence, Tuple, Union

import numpy as np

if TYPE_CHECKING:
    import pandas as pd
    from matplotlib.figure import Figure

    from .robot.macron.profiler import ProfileResult
    from .scanner.pointcloud import SurfaceScan
    from .survey import Pass, Survey

logger = logging.getLogger(__name__)

#: (row index, col index, row axis name, col axis name) for each projection.
_PLANES: dict = {
    "xy": (0, 1, "X", "Y"),
    "xz": (0, 2, "X", "Z"),
    "yz": (1, 2, "Y", "Z"),
}

#: Default per-panel point budget — ~400x1200, the historical heatmap-panel
#: figure — now applied uniformly to every panel via max_points/
#: sample_fraction on plot_acquisition().
_DEFAULT_MAX_POINTS = 400 * 1200


def _resolve_target_points(
    total: int, max_points: int, sample_fraction: Optional[float]
) -> int:
    """Decide how many points a panel may draw.

    Args:
        total: Points available.
        max_points: Limit to use when there is no fraction.
        sample_fraction: Share of the points to draw, above 0 and up to 1.

    Returns:
        Number of points.

    Raises:
        ValueError: If the value used is out of range.
    """
    if sample_fraction is not None:
        if not 0 < sample_fraction <= 1:
            raise ValueError(
                f"sample_fraction must be in (0, 1], got {sample_fraction!r}"
            )
        return max(1, round(total * sample_fraction))
    if max_points <= 0:
        raise ValueError(f"max_points must be positive, got {max_points!r}")
    return max_points


def _stride_for(total: int, target: int) -> int:
    """Work out how many points to skip to reach about a target number.

    Args:
        total: Points available.
        target: Points wanted.

    Returns:
        Step between points to draw, at least 1.
    """
    return max(1, total // target) if target > 0 else 1


@dataclass
class Landmark:
    """Named box to draw for reference, such as a flume wall or an obstacle.

    Landmarks are only drawn. They do not keep the gantry away from anything.

    Attributes:
        name: Name of the landmark.
        x_min: Lowest experiment X, in mm.
        x_max: Highest experiment X, in mm.
        y_min: Lowest experiment Y, in mm.
        y_max: Highest experiment Y, in mm.
        z_min: Lowest experiment Z, in mm.
        z_max: Highest experiment Z, in mm.
    """

    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float


def plot_acquisition(
    data: Union["SurfaceScan", "ProfileResult", "pd.DataFrame"],
    *,
    landmarks: Optional[Sequence[Landmark]] = None,
    fig: Optional["Figure"] = None,
    title: Optional[str] = None,
    max_points: int = _DEFAULT_MAX_POINTS,
    sample_fraction: Optional[float] = None,
    figsize: Tuple[float, float] = (11, 9),
    cmap: str = "viridis",
) -> Tuple["Figure", Any]:
    """Plot where a scan or profile lies, and what it measured.

    Draws the XY, XZ and YZ views, and a fourth panel with a height map or a
    height profile.

    Args:
        data: Surface scan from `orient_scan()`, or a profile or DataFrame from
            `orient_profile()`. A scan that is not oriented is plotted with a
            warning.
        landmarks: Boxes to draw for reference.
        fig: Empty figure to draw on. A new one is made if omitted.
        title: Figure title.
        max_points: Most points to draw in each panel, approximately.
        sample_fraction: Share of the points to draw, in place of `max_points`.
        figsize: Size of a new figure, in inches.
        cmap: Matplotlib colour map for the height map.

    Returns:
        Tuple of the figure and its 2x2 array of axes.

    Raises:
        ImportError: If matplotlib is not installed.
        TypeError: If `data` is of another type.
        ValueError: If a profile has no experiment coordinates, or if a sampling
            value is out of range.
    """
    try:
        import matplotlib.pyplot as plt
    except ImportError as e:
        raise ImportError(
            "laguna.viz.plot_acquisition() needs matplotlib, an optional "
            "dependency: pip install 'laguna[viz]'"
        ) from e

    points, panel = _extract(data, max_points=max_points, sample_fraction=sample_fraction, cmap=cmap)
    # Validated and applied here, before creating any figure, so a bad
    # max_points/sample_fraction fails fast rather than after a figure is
    # already allocated.
    footprint_target = _resolve_target_points(len(points), max_points, sample_fraction)
    footprint_points = points[::_stride_for(len(points), footprint_target)]

    if fig is None:
        fig = plt.figure(figsize=figsize)
    axes = fig.subplots(2, 2)
    ax_xy, ax_xz = axes[0]
    ax_yz, ax_data = axes[1]

    _plot_plane(ax_xy, footprint_points, landmarks, "xy")
    _plot_plane(ax_xz, footprint_points, landmarks, "xz")
    _plot_plane(ax_yz, footprint_points, landmarks, "yz")
    panel(ax_data)

    fig.suptitle(title or _default_title(data, points))
    fig.tight_layout()
    return fig, axes


def plot_survey_plan(
    survey: Union["Survey", Iterable["Pass"]],
    frames: Optional[Any] = None,
    *,
    lab: Optional[Any] = None,
    swath_mm: Optional[float] = None,
    gantry_limits: Optional[dict] = None,
    landmarks: Optional[Sequence[Landmark]] = None,
    ax: Optional[Any] = None,
    title: Optional[str] = None,
) -> Tuple["Figure", Any]:
    """Draw a survey from above before running it.

    Shows numbered passes, swaths, ramps and the gantry's soft limits. With a lab,
    it also shows the path of the gantry and the footprint from the scanner's real
    mounting and active area. Nothing moves.

    Passes must travel along X or Y.

    Args:
        survey: Survey or passes to draw.
        frames: Registry with the experiment frame. Defaults to the lab's.
        lab: Lab to take the frames, limits and scanner state from.
        swath_mm: Swath width in mm, for surveys that do not set one.
        gantry_limits: `(low, high)` in mm for `"X"` and `"Y"`. Defaults to the
            soft limits in the lab's config.
        landmarks: Boxes to draw for reference.
        ax: Axes to draw on. New ones are made if omitted.
        title: Plot title.

    Returns:
        Tuple of the figure and the axes.

    Raises:
        ImportError: If matplotlib is not installed.
        ValueError: If there are no passes, or if there are neither frames nor a
            lab.
    """
    try:
        import matplotlib.pyplot as plt
        from matplotlib import colormaps
        from matplotlib.lines import Line2D
        from matplotlib.patches import Patch, Polygon
    except ImportError as e:
        raise ImportError(
            "laguna.viz.plot_survey_plan() needs matplotlib, an optional "
            "dependency: pip install 'laguna[viz]'"
        ) from e

    passes = list(survey)
    if not passes:
        raise ValueError("plot_survey_plan(): no passes to plot")
    if frames is None and lab is not None:
        frames = lab.frames
    if frames is None:
        raise ValueError("plot_survey_plan() needs `frames` or a `lab` to take them from")

    swath = getattr(survey, "swath_mm", None) or swath_mm
    runner = None
    if lab is not None:
        from .survey import SurveyRunner

        runner = SurveyRunner(lab, survey)
        if gantry_limits is None:
            gantry_limits = {
                a["name"]: (a.get("soft_negative_limit_mm", -np.inf),
                            a.get("soft_positive_limit_mm", np.inf))
                for a in lab.config.get("gantry")["axes"]
            }

    if ax is None:
        _, ax = plt.subplots(figsize=(10, 7))
    fig = ax.figure
    colors = colormaps["tab10"](np.arange(len(passes)) % 10)
    legend: list = []

    def to_exp(gantry_xy) -> np.ndarray:
        return frames.gantry_to_experiment(np.array([*gantry_xy, 0.0]))[:2]

    # -- origins and gantry envelope ------------------------------------
    ax.plot(0, 0, "k+", ms=14, mew=2)
    ax.annotate("experiment origin", (0, 0), textcoords="offset points", xytext=(8, 8), fontsize=9)
    g0 = to_exp((0.0, 0.0))
    ax.plot(*g0, "kx", ms=11, mew=2)
    ax.annotate("gantry origin (0, 0)", g0, textcoords="offset points", xytext=(8, -14), fontsize=9)
    legend += [Line2D([], [], marker="+", c="k", ls="", ms=10, label="experiment origin"),
               Line2D([], [], marker="x", c="k", ls="", ms=9, label="gantry origin")]

    if gantry_limits and all(np.isfinite(gantry_limits.get(a, (np.nan,))[0]) and
                             np.isfinite(gantry_limits.get(a, (np.nan, np.nan))[1]) for a in "XY"):
        (xl, xh), (yl, yh) = gantry_limits["X"], gantry_limits["Y"]
        env = np.array([to_exp(c) for c in ((xl, yl), (xh, yl), (xh, yh), (xl, yh))])
        ax.add_patch(Polygon(env, closed=True, fill=False, ec="0.45", ls="--", lw=1))
        legend.append(Line2D([], [], c="0.45", ls="--", label="gantry soft limits"))

    # -- passes -----------------------------------------------------------
    for p, c in zip(passes, colors):
        ti = {"X": 0, "Y": 1}[p.axis]
        si = 1 - ti
        ms, end, st = np.array(p.measure_start[:2]), np.array(p.end[:2]), np.array(p.start[:2])
        edge = p.edge_align and p.step_axis is not None
        if swath:
            # edge_align: the step coordinate names the near edge, swath runs +step.
            lo, hi = (ms[si], ms[si] + swath) if edge else (ms[si] - swath / 2, ms[si] + swath / 2)
            t0, t1 = sorted((ms[ti], end[ti]))
            corners = [(t0, lo), (t1, lo), (t1, hi), (t0, hi)] if ti == 0 else [(lo, t0), (hi, t0), (hi, t1), (lo, t1)]
            ax.add_patch(Polygon(corners, closed=True, fc=c, ec=c, alpha=0.18, lw=0.5))
            centre = (lo + hi) / 2
        else:
            centre = ms[si]
        a = np.array([ms[0], ms[1]]); b = np.array([end[0], end[1]])
        a[si] = b[si] = centre
        if not np.allclose(st, ms):
            lead = st.copy(); lead[si] = centre
            ax.plot([lead[0], a[0]], [lead[1], a[1]], ":", c=c, lw=1.5)
        if p.overrun_end is not None:
            out = np.array(p.overrun_end[:2], dtype=float); out[si] = centre
            ax.plot([b[0], out[0]], [b[1], out[1]], ":", c=c, lw=1.5)
        ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="->", color=c, lw=1.8))
        mid = (a + b) / 2
        ax.annotate(str(p.index), mid, textcoords="offset points", xytext=(0, 6), ha="center",
                    fontsize=10, color=c, fontweight="bold")

        if runner is not None:
            ref = runner._resolve_reference_point(p)
            def gantry_pos(point):
                return frames.gantry_target_for(p.instrument, list(point), reference_point=ref)
            gs, gm, ge = gantry_pos(p.start), gantry_pos(p.measure_start), gantry_pos(p.end)
            gstop = gantry_pos(p.commanded_end)
            carriage = np.array([to_exp(gs[:2]), to_exp(gstop[:2])])
            ax.plot(carriage[:, 0], carriage[:, 1], "--", c=c, lw=1, alpha=0.8)
            scanner = getattr(lab, p.instrument, None)
            if scanner is not None and hasattr(scanner, "get_active_area"):
                area = scanner.get_active_area()
                frame = frames.frame_for(p.instrument)
                x_a, x_b = area["x_mm"], area["x_mm"] + area["width_mm"]
                quad = []
                for g, x in ((gm, x_a), (ge, x_a), (ge, x_b), (gm, x_b)):
                    delta = scanner.mounting.apply_to_points(np.array([[x, 0.0, 0.0]]))[0]
                    quad.append(to_exp((g + frame.offset + delta)[:2]))
                ax.add_patch(Polygon(quad, closed=True, fill=False, ec=c, lw=1.4))

    legend += [Line2D([], [], c="0.2", lw=1.8, label="sensor path (numbered)"),
               Line2D([], [], c="0.2", ls=":", lw=1.5, label="lead-in / lead-out ramp"),
               Patch(fc="0.5", alpha=0.25, label="planned swath")]
    if runner is not None:
        legend += [Line2D([], [], c="0.2", ls="--", lw=1, label="gantry carriage path"),
                   Patch(fc="none", ec="0.2", label="actual footprint (live mounting + active area)")]

    _draw_landmarks(ax, landmarks, "xy")
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.set_xlabel("experiment X (mm)")
    ax.set_ylabel("experiment Y (mm)")
    ax.grid(True, alpha=0.3)
    ax.legend(handles=legend, loc="best", fontsize=8)
    ax.set_title(title or f"survey plan — {len(passes)} passes")
    return fig, ax


def plot_trigger_delay(
    speeds_mm_s: Sequence[float],
    offsets_mm: Sequence[float],
    *,
    tol_mm: float = 2.0,
    title: Optional[str] = None,
) -> Tuple["Figure", Any]:
    """Plot a trigger-delay calibration.

    The left panel shows the shift between forward and reverse scans against
    speed, with the fit. The right panel shows the delay that each pair implies.

    Args:
        speeds_mm_s: Scan speed of each forward and reverse pair, in mm/s.
        offsets_mm: Reverse position minus forward position of the block, in mm.
            NaN values are left out.
        tol_mm: Half-width of the shaded tolerance band, in mm.
        title: Figure title.

    Returns:
        Tuple of the figure and its two axes.

    Raises:
        ImportError: If matplotlib is not installed.
        ValueError: If the inputs are empty or differ in length.
    """
    try:
        import matplotlib.pyplot as plt
    except ImportError as e:
        raise ImportError(
            "laguna.viz.plot_trigger_delay() needs matplotlib, an optional "
            "dependency: pip install 'laguna[viz]'"
        ) from e
    from .scanner.trigger_delay import fit_trigger_delay, summarize_trigger_delay

    v, d = np.asarray(speeds_mm_s, dtype=float), np.asarray(offsets_mm, dtype=float)
    if v.shape != d.shape or v.size == 0:
        raise ValueError("speeds_mm_s and offsets_mm must be equal-length and non-empty")
    ok = np.isfinite(d)
    v, d = v[ok], d[ok]
    fit = fit_trigger_delay(v, d)
    uniq = np.unique(v)
    stats = {u: summarize_trigger_delay(u, d[v == u]) for u in uniq}
    mean_delay = float(np.mean(-d / (2.0 * v)))

    fig, (ax, bx) = plt.subplots(1, 2, figsize=(12, 4.4))
    vv = np.linspace(0, v.max() * 1.1, 100)
    ax.axhspan(-tol_mm, tol_mm, color="g", alpha=0.12, label=f"±{tol_mm:g} mm tolerance")
    ax.plot(v, d, "o", ms=7, alpha=0.8, label=f"measured, n={v.size}")
    if uniq.size > 1:
        ax.plot(vv, -2 * vv * fit["delay_s"] + fit["constant_mm"], "-", c="C1",
                label=f"fit: {fit['delay_s'] * 1000:.1f} ms, {fit['constant_mm']:+.2f} mm")
    ax.plot(vv, -2 * vv * mean_delay, "--", c="gray", label=f"mean delay {mean_delay * 1000:.1f} ms")
    ax.axhline(0, c="k", lw=0.5)
    ax.set_xlabel("scan speed, mm/s"); ax.set_ylabel("block shift, reverse − forward, mm")
    ax.set_title("seam offset vs speed"); ax.legend(fontsize=8); ax.grid(alpha=0.3)

    rng = np.random.default_rng(0)
    for k, u in enumerate(uniq):
        st = stats[u]
        ys = np.asarray(st["samples_s"]) * 1000
        ax_x = k + rng.uniform(-0.12, 0.12, ys.size)
        bx.plot(ax_x, ys, "o", c="C0", alpha=0.7)
        sd = 0.0 if np.isnan(st["std_s"]) else st["std_s"] * 1000
        bx.errorbar([k], [st["delay_s"] * 1000], yerr=[sd], fmt="s", c="C3", capsize=6, ms=8, zorder=3)
        note = (f"mean {st['delay_s'] * 1000:.1f} ms\n±{sd:.1f} ms (1σ)\nseam ±{st['seam_sigma_mm']:.1f} mm"
                if st["n"] > 1 else f"{st['delay_s'] * 1000:.1f} ms\n(n=1)")
        bx.annotate(note, (k, ys.min()), textcoords="offset points", xytext=(0, -42), ha="center", fontsize=8)
    bx.set_xticks(range(uniq.size)); bx.set_xticklabels([f"{u:g}" for u in uniq])
    bx.set_xlim(-0.6, uniq.size - 0.4)
    lo, hi = bx.get_ylim(); bx.set_ylim(lo - (hi - lo) * 0.35, hi)
    bx.set_xlabel("scan speed, mm/s"); bx.set_ylabel("implied trigger delay, ms")
    bx.set_title("delay each pair implies (calibrate at your scan speed)"); bx.grid(alpha=0.3, axis="y")
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    return fig, (ax, bx)


def plot_trajectory(
    data: Union["Survey", Iterable["Pass"]],
    *,
    landmarks: Optional[Sequence[Landmark]] = None,
    fig: Optional["Figure"] = None,
    title: Optional[str] = None,
) -> Tuple["Figure", Any]:
    """Plot the paths of a survey in the XY, XZ and YZ views.

    Each line runs from `Pass.start` to `Pass.end`. The path covers the
    instrument's measuring point and not the machine's moving parts. A fourth
    panel lists the passes.

    Args:
        data: Survey or passes to draw.
        landmarks: Boxes to draw for reference.
        fig: Empty figure to draw on. A new one is made if omitted.
        title: Figure title.

    Returns:
        Tuple of the figure and its 2x2 array of axes.

    Raises:
        ImportError: If matplotlib is not installed.
        ValueError: If there are no passes.
    """
    try:
        import matplotlib.pyplot as plt
        from matplotlib import colormaps
    except ImportError as e:
        raise ImportError(
            "laguna.viz.plot_trajectory() needs matplotlib, an optional "
            "dependency: pip install 'laguna[viz]'"
        ) from e

    passes = list(data)
    if not passes:
        raise ValueError("plot_trajectory(): no passes to plot")

    if fig is None:
        fig = plt.figure(figsize=(11, 9))
    axes = fig.subplots(2, 2)
    ax_xy, ax_xz = axes[0]
    ax_yz, ax_data = axes[1]

    colors = colormaps["viridis"](np.linspace(0, 1, len(passes)))
    _plot_trajectory_plane(ax_xy, passes, colors, landmarks, "xy")
    _plot_trajectory_plane(ax_xz, passes, colors, landmarks, "xz")
    _plot_trajectory_plane(ax_yz, passes, colors, landmarks, "yz")
    _plot_trajectory_panel(ax_data, passes)

    fig.suptitle(title or f"planned trajectory — {len(passes)} passes")
    fig.tight_layout()
    return fig, axes


# ---------------------------------------------------------------------------
# Per-input-type extraction (plot_acquisition)
# ---------------------------------------------------------------------------


def _extract(
    data: Any, max_points: int, sample_fraction: Optional[float], cmap: str
):
    """Get the points and the data-panel function for an input.

    Args:
        data: Surface scan, profile or DataFrame.
        max_points: Most points to draw in the data panel.
        sample_fraction: Share of the points to draw instead.
        cmap: Colour map for a height map.

    Returns:
        Tuple of an (N, 3) array in mm and a function that draws on an axes.

    Raises:
        TypeError: If `data` is of another type.
    """
    from .robot.macron.profiler import ProfileResult
    from .scanner.pointcloud import SurfaceScan

    if isinstance(data, SurfaceScan):
        if not data.mounting.is_identity:
            logger.warning(
                "plot_acquisition(): this SurfaceScan's mounting is not "
                "identity — it doesn't look like it's been run through "
                "frames.orient_scan() yet, so its coordinates are not "
                "experiment-frame and the landmark overlay will not line up "
                "with the data"
            )
        points = data.to_points(drop_invalid=True, dtype=np.float64)
        return points, lambda ax: _plot_surface_panel(
            ax, data, max_points=max_points, sample_fraction=sample_fraction, cmap=cmap
        )

    if isinstance(data, ProfileResult):
        return _extract_profile(data.df, max_points, sample_fraction)

    try:
        import pandas as pd
    except ImportError:
        pd = None
    if pd is not None and isinstance(data, pd.DataFrame):
        return _extract_profile(data, max_points, sample_fraction)

    raise TypeError(
        f"plot_acquisition() doesn't know how to handle {type(data)!r} — "
        "expected a SurfaceScan, ProfileResult, or DataFrame"
    )


def _extract_profile(
    df: Optional["pd.DataFrame"], max_points: int, sample_fraction: Optional[float]
):
    if df is None:
        raise ValueError("plot_acquisition(): no DataFrame available on this ProfileResult")
    required = ("experiment_x_mm", "experiment_y_mm", "experiment_z_mm")
    missing = [c for c in required if c not in df.columns]
    if missing:
        raise ValueError(
            f"plot_acquisition() needs {missing} — run this through "
            "laguna.robot.macron.profiler.orient_profile() first"
        )
    points = df[list(required)].to_numpy(dtype=float)
    return points, lambda ax: _plot_profile_panel(
        ax, df, max_points=max_points, sample_fraction=sample_fraction
    )


# ---------------------------------------------------------------------------
# XY/XZ/YZ projections
# ---------------------------------------------------------------------------


def _plot_plane(
    ax: Any,
    points: np.ndarray,
    landmarks: Optional[Sequence[Landmark]],
    plane: str,
) -> None:
    i, j, label_i, label_j = _PLANES[plane]
    ax.scatter(points[:, i], points[:, j], s=2, alpha=0.4, color="tab:blue", label="data")
    _draw_landmarks(ax, landmarks, plane)
    ax.set_xlabel(f"{label_i} (mm)")
    ax.set_ylabel(f"{label_j} (mm)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)


def _plot_trajectory_plane(
    ax: Any,
    passes: Sequence["Pass"],
    colors: np.ndarray,
    landmarks: Optional[Sequence[Landmark]],
    plane: str,
) -> None:
    i, j, label_i, label_j = _PLANES[plane]
    for p, color in zip(passes, colors):
        start, end = p.start, p.end
        ax.plot(
            [start[i], end[i]], [start[j], end[j]],
            color=color, linewidth=1.5, marker="o", markersize=3,
        )
    _draw_landmarks(ax, landmarks, plane)
    ax.set_xlabel(f"{label_i} (mm)")
    ax.set_ylabel(f"{label_j} (mm)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)


def _draw_landmarks(ax: Any, landmarks: Optional[Sequence[Landmark]], plane: str) -> None:
    if not landmarks:
        return
    from matplotlib.patches import Rectangle

    _, _, label_i, label_j = _PLANES[plane]
    bounds_by_axis = {
        "X": lambda lm: (lm.x_min, lm.x_max),
        "Y": lambda lm: (lm.y_min, lm.y_max),
        "Z": lambda lm: (lm.z_min, lm.z_max),
    }
    for lm in landmarks:
        lo_i, hi_i = bounds_by_axis[label_i](lm)
        lo_j, hi_j = bounds_by_axis[label_j](lm)
        ax.add_patch(Rectangle(
            (lo_i, lo_j), hi_i - lo_i, hi_j - lo_j,
            fill=False, edgecolor="darkorange", linestyle="--", linewidth=1.5,
            label="landmark",
        ))


# ---------------------------------------------------------------------------
# Data panels
# ---------------------------------------------------------------------------


def _plot_surface_panel(
    ax: Any,
    scan: "SurfaceScan",
    max_points: int = _DEFAULT_MAX_POINTS,
    sample_fraction: Optional[float] = None,
    cmap: str = "viridis",
) -> None:
    """Draw a surface scan as a height map.

    A scan with even spacing is drawn as an image. One with a position for every
    cell is drawn as coloured points. Colours cover the 1st to the 99th percentile
    of height.

    Args:
        ax: Axes to draw on.
        scan: The scan.
        max_points: Most cells to draw, approximately.
        sample_fraction: Share of the cells to draw instead.
        cmap: Matplotlib colour map.
    """
    z, x, y = scan.z_mm, scan.x_mm, scan.y_mm
    non_uniform_xy = x.ndim == 2

    valid = ~np.isnan(z)
    valid_frac = valid.sum() / z.size if z.size else 0.0
    if not valid.any():
        ax.text(0.5, 0.5, "no valid points", ha="center", va="center", transform=ax.transAxes)
        return
    vmin, vmax = np.nanpercentile(z, 1), np.nanpercentile(z, 99)

    if non_uniform_xy:
        # A single flat stride over every cell, not a separate row/col
        # stride — scatter doesn't care about grid shape, and a row/col
        # split silently caps the total plotted points at the column
        # budget alone for any grid with few rows (e.g. Tile.stitch()'s
        # (1, N) merge), however large N actually is.
        target = _resolve_target_points(z.size, max_points, sample_fraction)
        stride = _stride_for(z.size, target)
        zd, xd, yd = z.ravel()[::stride], x.ravel()[::stride], y.ravel()[::stride]
        # A point can be a valid Z return but still carry a NaN x/y (or the
        # reverse) — plot only where all three are finite.
        valid_d = ~np.isnan(zd) & ~np.isnan(xd) & ~np.isnan(yd)
        im = ax.scatter(
            xd[valid_d], yd[valid_d], c=zd[valid_d], s=1, marker=".",
            cmap=cmap, vmin=vmin, vmax=vmax,
        )
        ax.set_aspect("equal")
        ax.set_facecolor("black")
    else:
        # Two strides, not one flat stride, so imshow's 2D structure (and
        # its extent, derived from xd/yd) stays valid — scaled off the
        # default 400x1200 split so a custom max_points/sample_fraction
        # still lands near its target cell count while keeping that
        # row:col ratio.
        target = _resolve_target_points(z.shape[0] * z.shape[1], max_points, sample_fraction)
        scale = (target / _DEFAULT_MAX_POINTS) ** 0.5
        row_stride = max(1, z.shape[0] // max(1, round(400 * scale)))
        col_stride = max(1, z.shape[1] // max(1, round(1200 * scale)))
        zd = z[::row_stride, ::col_stride]
        xd = x[::col_stride]
        yd = y[::row_stride]
        im = ax.imshow(
            zd, aspect="equal", origin="lower",
            extent=[np.nanmin(xd), np.nanmax(xd), np.nanmin(yd), np.nanmax(yd)],
            cmap=cmap, vmin=vmin, vmax=vmax,
        )
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_title(f"Z heatmap (downsampled) — {valid_frac * 100:.1f}% valid returns")
    ax.figure.colorbar(im, ax=ax, label="Z (mm)")


def _plot_profile_panel(
    ax: Any,
    df: "pd.DataFrame",
    max_points: int = _DEFAULT_MAX_POINTS,
    sample_fraction: Optional[float] = None,
) -> None:
    if "height_mm" in df.columns:
        y_col, y_label = "height_mm", "calibrated height (mm)"
    elif "pos_mm" in df.columns:
        # No calibration applied — still show something rather than nothing.
        y_col, y_label = "experiment_z_mm", "Z, mount offset only (mm) — no calibration"
    else:
        ax.text(0.5, 0.5, "no data columns found", ha="center", va="center", transform=ax.transAxes)
        return
    target = _resolve_target_points(len(df), max_points, sample_fraction)
    df = df.iloc[::_stride_for(len(df), target)]
    x = df["pos_mm"] if "pos_mm" in df.columns else range(len(df))
    ax.plot(x, df[y_col], color="tab:blue", linewidth=1)
    ax.set_xlabel("travel position (mm)" if "pos_mm" in df.columns else "sample")
    ax.set_ylabel(y_label)
    ax.grid(True, alpha=0.3)


def _plot_trajectory_panel(ax: Any, passes: Sequence["Pass"]) -> None:
    """List the passes in a table.

    Args:
        ax: Axes to draw on.
        passes: Passes to list.
    """
    ax.axis("off")
    rows = [
        [str(p.index), p.instrument, p.axis, f"{p.length_mm:.0f}", f"{p.scan_speed or '-'}"]
        for p in passes
    ]
    table = ax.table(
        cellText=rows,
        colLabels=["#", "instrument", "axis", "length (mm)", "scan speed"],
        loc="center",
    )
    table.auto_set_font_size(False)
    table.set_fontsize(8)
    ax.set_title(f"{len(passes)} passes")


# ---------------------------------------------------------------------------


def _default_title(data: Any, points: np.ndarray) -> str:
    kind = type(data).__name__
    return f"{kind} — {len(points)} points"
