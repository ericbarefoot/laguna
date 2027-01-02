"""Measured pump calibration: drive frequency (Hz) against discharge (L/min).

A `PumpCalibration` is a quadratic fitted to measured points,
`discharge = a * Hz**2 + b * Hz + c`. Save it as a CSV file and name that file
in the `flow.calibration_file` setting to have `SaflFlowController` use it.
"""

from __future__ import annotations

import ast
import csv
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence, Union

import numpy as np


@dataclass
class PumpCalibrationPoint:
    """One measurement: the discharge produced at one drive frequency.

    Attributes:
        freq_hz: Drive frequency, in Hz.
        discharge_lpm: Measured discharge, in L/min.
    """

    freq_hz: float
    discharge_lpm: float


@dataclass
class PumpCalibration:
    """A quadratic relation between drive frequency and discharge.

    Build one with `fit()` or load one with `from_csv()`.

    Attributes:
        device: Name of the pump that was calibrated.
        coeffs: `[a, b, c]` in `discharge_lpm = a * hz**2 + b * hz + c`.
        hz_max: Highest drive frequency the calibration may return, in Hz.
        r_squared: Goodness of fit. NaN if unknown.
        points: The measurements behind the fit.
        created_at: Local time of the fit, as `YYYY-MM-DDTHH:MM:SS`.
    """

    device: str
    coeffs: List[float]
    hz_max: float = 60.0
    r_squared: float = float("nan")
    points: List[PumpCalibrationPoint] = field(default_factory=list)
    created_at: str = ""

    def lpm_for_hz(self, freq_hz: float) -> float:
        """Predict the discharge at a drive frequency.

        The result is not limited to the measured range.

        Args:
            freq_hz: Drive frequency, in Hz.

        Returns:
            Discharge, in L/min.
        """
        a, b, c = self.coeffs
        return a * freq_hz**2 + b * freq_hz + c

    def hz_for_lpm(self, discharge_lpm: float) -> float:
        """Find the drive frequency that gives a discharge.

        Only frequencies from 0 to `hz_max` are considered, and only where discharge
        increases with frequency. If two qualify, the lower one is returned.

        Args:
            discharge_lpm: Wanted discharge, in L/min.

        Returns:
            Drive frequency, in Hz.

        Raises:
            ValueError: If no such frequency exists. This includes a discharge of 0 if
                the fitted curve never reaches 0 within the range.
        """
        a, b, c = self.coeffs
        roots = np.roots([a, b, c - discharge_lpm])
        rising = [
            float(r.real)
            for r in roots
            if abs(r.imag) < 1e-6
            and 0.0 <= float(r.real) <= self.hz_max
            and 2.0 * a * float(r.real) + b >= 0.0
        ]
        if not rising:
            raise ValueError(
                f"No frequency in [0, {self.hz_max}] Hz produces "
                f"{discharge_lpm} L/min on a rising part of this calibration "
                f"({self.device!r})"
            )
        return min(rising)

    def residuals_lpm(self) -> List[float]:
        """Compare the fit with the measurements.

        Residuals that follow a pattern instead of scattering around 0 mean that a
        quadratic does not describe the pump well.

        Returns:
            Predicted minus measured discharge for each point, in L/min.
        """
        return [self.lpm_for_hz(p.freq_hz) - p.discharge_lpm for p in self.points]

    @classmethod
    def fit(
        cls,
        device: str,
        points: Sequence[PumpCalibrationPoint],
        hz_max: float = 60.0,
    ) -> "PumpCalibration":
        """Fit a calibration to measurements by least squares.

        Args:
            device: Name of the pump.
            points: At least three measurements.
            hz_max: Highest drive frequency the calibration may return, in Hz.

        Returns:
            The fitted calibration, stamped with the current local time.

        Raises:
            ValueError: If there are fewer than three points.
        """
        if len(points) < 3:
            raise ValueError(
                f"Need at least 3 calibration points to fit a quadratic, got {len(points)}"
            )
        hz = np.array([p.freq_hz for p in points], dtype=float)
        lpm = np.array([p.discharge_lpm for p in points], dtype=float)
        coeffs = np.polyfit(hz, lpm, 2)
        predicted = np.polyval(coeffs, hz)
        ss_res = float(np.sum((lpm - predicted) ** 2))
        ss_tot = float(np.sum((lpm - np.mean(lpm)) ** 2))
        r_squared = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
        return cls(
            device=device,
            coeffs=[float(c) for c in coeffs],
            hz_max=hz_max,
            r_squared=r_squared,
            points=list(points),
            created_at=time.strftime("%Y-%m-%dT%H:%M:%S"),
        )

    def to_csv(self, path: Union[str, Path]) -> None:
        """Save the calibration, including its points, replacing any existing file.

        Args:
            path: File to write. Its directory must exist.
        """
        path = Path(path)
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["# laguna pump calibration"])
            writer.writerow(["device", self.device])
            writer.writerow(["coeffs", repr(self.coeffs)])
            writer.writerow(["hz_max", repr(self.hz_max)])
            writer.writerow(["r_squared", repr(self.r_squared)])
            writer.writerow(["created_at", self.created_at])
            writer.writerow([])
            writer.writerow(["freq_hz", "discharge_lpm"])
            for p in self.points:
                writer.writerow([repr(p.freq_hz), repr(p.discharge_lpm)])

    @classmethod
    def from_csv(cls, path: Union[str, Path]) -> "PumpCalibration":
        """Load a calibration saved by `to_csv()`.

        Args:
            path: File to read.

        Returns:
            The calibration. A missing `hz_max` is read as 60 Hz.

        Raises:
            ValueError: If the file has no `coeffs` row or a number cannot be parsed.
        """
        path = Path(path)
        with path.open("r", newline="") as f:
            rows = [row for row in csv.reader(f)]

        i = 1 if rows and rows[0] and rows[0][0].startswith("#") else 0
        meta = {}
        while i < len(rows) and rows[i]:
            key, *rest = rows[i]
            meta[key] = rest[0] if rest else ""
            i += 1
        i += 1  # skip the blank separator line
        if i < len(rows) and rows[i][:1] == ["freq_hz"]:
            i += 1  # skip the points header row

        if "coeffs" not in meta:
            raise ValueError(f"{path} does not look like a calibration file written by to_csv()")

        points = [
            PumpCalibrationPoint(freq_hz=float(row[0]), discharge_lpm=float(row[1]))
            for row in rows[i:]
            if row
        ]
        return cls(
            device=meta.get("device", "unknown"),
            coeffs=[float(c) for c in ast.literal_eval(meta["coeffs"])],
            hz_max=float(meta["hz_max"]) if meta.get("hz_max") else 60.0,
            r_squared=float(meta["r_squared"]) if meta.get("r_squared") else float("nan"),
            points=points,
            created_at=meta.get("created_at", ""),
        )
