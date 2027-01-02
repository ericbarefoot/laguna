"""Measure the delay between commanding a move and capturing the scan.

If capture and motion are out of step by a fixed time, a scan is shifted along
travel by speed times delay. A forward and a reverse scan shift in opposite
directions, so the distance between them is twice that.
"""

from __future__ import annotations

from typing import Any, Dict, Optional, Sequence

import numpy as np

from .block_finder import find_block


def block_travel_offset(
    forward_points: np.ndarray,
    reverse_points: np.ndarray,
    travel_axis: int,
    expected_size_mm: Optional[Sequence[float]] = None,
    **find_kwargs: Any,
) -> Optional[float]:
    """Measure how far a block moves between a forward and a reverse scan.

    Args:
        forward_points: Forward scan in experiment coordinates, (N, 3), in mm.
        reverse_points: Reverse scan over the same block.
        travel_axis: Column of the travel axis: 0, 1 or 2. Only 0 and 1 work,
            because the block is located in X and Y.
        expected_size_mm: Block size in X and Y, in mm.
        **find_kwargs: Other options for `find_block()`.

    Returns:
        Reverse position minus forward position, in mm. None if the block was not
        found in both scans.
    """
    fwd = find_block(forward_points, expected_size_mm=expected_size_mm, **find_kwargs)
    rev = find_block(reverse_points, expected_size_mm=expected_size_mm, **find_kwargs)
    if fwd is None or rev is None:
        return None
    return float(rev["center"][travel_axis] - fwd["center"][travel_axis])


def fit_trigger_delay(
    speeds_mm_s: Sequence[float],
    offsets_mm: Sequence[float],
) -> Dict[str, Any]:
    """Fit a delay to shifts measured at one or more speeds.

    The model is `offset = -2 * delay * speed + constant`. With only one speed the
    constant is taken as 0.

    Args:
        speeds_mm_s: Scan speed of each pair, in mm/s.
        offsets_mm: Reverse position minus forward position, in mm.

    Returns:
        Dict with `delay_s` (s), `constant_mm` (mm), `rms_residual_mm` (mm), `n`
        and `per_speed_delay_s`, the delay that each pair implies on its own (s).

    Raises:
        ValueError: If the inputs are empty, differ in length, or contain a speed
            that is not positive.
    """
    v = np.asarray(speeds_mm_s, dtype=float)
    d = np.asarray(offsets_mm, dtype=float)
    if v.shape != d.shape or v.ndim != 1 or v.size == 0:
        raise ValueError("speeds_mm_s and offsets_mm must be equal-length, non-empty 1-D sequences")
    if np.any(v <= 0):
        raise ValueError("speeds must be positive")
    per_speed = -d / (2.0 * v)
    if v.size == 1 or np.allclose(v, v[0]):
        delay, constant = float(np.mean(per_speed)), 0.0
    else:
        slope, constant = np.polyfit(v, d, 1)
        delay, constant = float(-slope / 2.0), float(constant)
    residual = d - (-2.0 * delay * v + constant)
    return {
        "delay_s": delay,
        "constant_mm": constant,
        "rms_residual_mm": float(np.sqrt(np.mean(residual**2))),
        "n": int(v.size),
        "per_speed_delay_s": per_speed.tolist(),
    }


def summarize_trigger_delay(speed_mm_s: float, offsets_mm: Sequence[float]) -> Dict[str, Any]:
    """Summarise repeated measurements at one speed.

    Args:
        speed_mm_s: Scan speed in mm/s.
        offsets_mm: Reverse position minus forward position, in mm. NaN values are
            left out.

    Returns:
        Dict with the mean `delay_s`, `std_s`, `sem_s`, the half-width of the 95%
        confidence interval `ci95_s`, `n`, `samples_s`, `seam_sigma_mm` (expected
        spread of the shift between passes, mm) and `mean_offset_mm`. Spreads are
        NaN for a single measurement.

    Raises:
        ValueError: If the speed is not positive, or if no value is usable.
    """
    v = float(speed_mm_s)
    d = np.asarray(offsets_mm, dtype=float)
    d = d[np.isfinite(d)]
    if v <= 0:
        raise ValueError("speed must be positive")
    if d.size == 0:
        raise ValueError("need at least one measurement")
    samples = -d / (2.0 * v)
    n = int(samples.size)
    std = float(np.std(samples, ddof=1)) if n > 1 else float("nan")
    sem = std / np.sqrt(n) if n > 1 else float("nan")
    if n > 1:
        from scipy import stats

        ci95 = float(stats.t.ppf(0.975, n - 1) * sem)
    else:
        ci95 = float("nan")
    return {
        "delay_s": float(np.mean(samples)), "std_s": std, "sem_s": float(sem), "ci95_s": ci95,
        "n": n, "samples_s": samples.tolist(), "seam_sigma_mm": float(2.0 * v * std) if n > 1 else float("nan"),
        "mean_offset_mm": float(np.mean(d)),
    }
