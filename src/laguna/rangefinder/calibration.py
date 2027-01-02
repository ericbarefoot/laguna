"""Straight-line calibration from raw rangefinder values to known heights."""

from __future__ import annotations

import csv
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Sequence, Union

import numpy as np


@dataclass
class CalibrationPoint:
    """One calibration measurement.

    Attributes:
        known_height_mm: Independently measured height in mm.
        raw_value: Sensor value at that height, in the sensor's raw unit (mm for
            the OD2000, mA for the WTT12L).
    """

    known_height_mm: float
    raw_value: float


@dataclass
class LinearCalibration:
    """Linear fit from raw sensor values to heights in mm.

    Height is `slope * raw + intercept`.

    Attributes:
        device: Name of the calibrated sensor.
        slope: Height change in mm per raw unit.
        intercept: Height in mm at a raw value of zero.
        r_squared: Coefficient of determination of the fit.
        points: Measurements the line was fitted to.
        created_at: Local time of the fit, as `YYYY-mm-ddTHH:MM:SS`.
    """

    device: str
    slope: float
    intercept: float
    r_squared: float
    points: List[CalibrationPoint] = field(default_factory=list)
    created_at: str = ""

    def apply(self, raw_value: float) -> float:
        """Convert one raw value to a height.

        Args:
            raw_value: Sensor value, in the unit used for the fit.

        Returns:
            Height in mm.
        """
        return self.slope * raw_value + self.intercept

    def residuals_mm(self) -> List[float]:
        """Return the fitted height minus the known height at each point.

        Returns:
            Residuals in mm, in the order of `points`.
        """
        return [self.apply(p.raw_value) - p.known_height_mm for p in self.points]

    @classmethod
    def fit(cls, device: str, points: Sequence[CalibrationPoint]) -> "LinearCalibration":
        """Fit a line to calibration points by least squares.

        Args:
            device: Name to store with the calibration.
            points: At least two measurements, at different raw values.

        Returns:
            The fitted calibration. `r_squared` is 1.0 if all the known heights are
            equal.

        Raises:
            ValueError: If there are fewer than two points.
        """
        if len(points) < 2:
            raise ValueError(
                f"Need at least 2 calibration points to fit a line, got {len(points)}"
            )
        raw = np.array([p.raw_value for p in points], dtype=float)
        known = np.array([p.known_height_mm for p in points], dtype=float)
        slope, intercept = np.polyfit(raw, known, 1)
        predicted = slope * raw + intercept
        ss_res = float(np.sum((known - predicted) ** 2))
        ss_tot = float(np.sum((known - np.mean(known)) ** 2))
        r_squared = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
        return cls(
            device=device,
            slope=float(slope),
            intercept=float(intercept),
            r_squared=r_squared,
            points=list(points),
            created_at=time.strftime("%Y-%m-%dT%H:%M:%S"),
        )

    def to_csv(self, path: Union[str, Path]) -> None:
        """Write the calibration to a CSV file, replacing any existing file.

        Args:
            path: File to write.
        """
        path = Path(path)
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["# laguna rangefinder calibration"])
            writer.writerow(["device", self.device])
            writer.writerow(["slope", repr(self.slope)])
            writer.writerow(["intercept", repr(self.intercept)])
            writer.writerow(["r_squared", repr(self.r_squared)])
            writer.writerow(["created_at", self.created_at])
            writer.writerow([])
            writer.writerow(["known_height_mm", "raw_value"])
            for p in self.points:
                writer.writerow([repr(p.known_height_mm), repr(p.raw_value)])

    @classmethod
    def from_csv(cls, path: Union[str, Path]) -> "LinearCalibration":
        """Read a calibration written by `to_csv()`.

        Args:
            path: File to read.

        Returns:
            The stored calibration. Fields missing from the file get placeholder
            values, such as `"unknown"` for the device.

        Raises:
            ValueError: If the file has no slope or intercept.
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
        if i < len(rows) and rows[i][:1] == ["known_height_mm"]:
            i += 1  # skip the points header row

        if "slope" not in meta or "intercept" not in meta:
            raise ValueError(f"{path} does not look like a calibration file written by to_csv()")

        points = [
            CalibrationPoint(known_height_mm=float(row[0]), raw_value=float(row[1]))
            for row in rows[i:]
            if row
        ]
        return cls(
            device=meta.get("device", "unknown"),
            slope=float(meta["slope"]),
            intercept=float(meta["intercept"]),
            r_squared=float(meta["r_squared"]) if meta.get("r_squared") else float("nan"),
            points=points,
            created_at=meta.get("created_at", ""),
        )
