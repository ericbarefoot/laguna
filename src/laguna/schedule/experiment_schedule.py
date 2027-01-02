"""Table of planned settings over time."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Callable, Dict, Optional, Tuple, Union

if TYPE_CHECKING:
    import numpy as np
    import pandas as pd


def _require_deps() -> Tuple["np", "pd", Callable]:
    """Import the packages that schedules need.

    They are optional, so that laguna can be imported on a Pi without them.

    Returns:
        Tuple of numpy, pandas and `CubicSpline`.

    Raises:
        ImportError: If one is not installed.
    """
    try:
        import numpy as np
        import pandas as pd
        from scipy.interpolate import CubicSpline
    except ImportError as exc:
        raise ImportError(
            "ExperimentSchedule requires numpy, scipy, and pandas. "
            "Install them with: pip install numpy scipy pandas"
        ) from exc
    return np, pd, CubicSpline


REQUIRED_COLUMNS = ["time_s"]


class ExperimentSchedule:
    """Settings as functions of experiment time.

    The table needs a `time_s` column, in seconds. These columns are optional:

    | Column | Unit | Between rows |
    | --- | --- | --- |
    | `weir_elevation_mm` | mm | smooth curve (`spline`) |
    | `pump_flow_lpm` | L/min | straight line (`linear`) |
    | `qin_open` | true or false | holds the last value (`step`) |
    | `qaux_open` | true or false | holds the last value (`step`) |

    Warning:
        A spline can rise above or fall below the values in the table, between rows
        and especially outside the table's time range. Linear and step columns keep
        their first or last value there.

    Example:
        >>> schedule = ExperimentSchedule.from_csv("schedule.csv")
        >>> schedule.weir_elevation(90.0)   # mm at 90 s

    Attributes:
        INTERP_DEFAULTS: Interpolation by column name.
    """

    INTERP_DEFAULTS = {
        "weir_elevation_mm": "spline",
        "pump_flow_lpm": "linear",
        "qin_open": "step",
        "qaux_open": "step",
    }

    def __init__(self, df: pd.DataFrame, interpolation: Optional[Dict[str, str]] = None):
        """Create a schedule from a table.

        Args:
            df: Table with a `time_s` column.
            interpolation: `"spline"`, `"linear"` or `"step"` by column name, to replace
                or add to the defaults.

        Raises:
            ImportError: If numpy, scipy or pandas is not installed.
            ValueError: If times are not increasing, or a column has blank cells.
        """
        _require_deps()
        interp_modes = {**self.INTERP_DEFAULTS, **(interpolation or {})}
        times = df["time_s"].to_numpy(dtype=float)
        self._validate(df, times, [col for col in interp_modes if col in df.columns])

        self._df = df
        self._interpolators: Dict[str, Callable] = {}
        for col, mode in interp_modes.items():
            if col in df.columns:
                values = df[col].to_numpy()
                if mode == "spline":
                    self._interpolators[col] = self._build_spline(times, values.astype(float))
                elif mode == "linear":
                    self._interpolators[col] = self._build_linear(times, values.astype(float))
                elif mode == "step":
                    self._interpolators[col] = self._build_step(times, values)

    @classmethod
    def from_csv(cls, path: Union[str, Path], interpolation: Optional[Dict[str, str]] = None) -> "ExperimentSchedule":
        """Read a schedule from a CSV file.

        Args:
            path: The file.
            interpolation: Interpolation by column name, to replace the defaults.

        Returns:
            The schedule.

        Raises:
            ValueError: If the table is not valid.
        """
        pd = _require_deps()[1]
        df = pd.read_csv(path)
        return cls.from_dataframe(df, interpolation=interpolation)

    @classmethod
    def from_excel(cls, path: Union[str, Path], sheet: Union[int, str] = 0, interpolation: Optional[Dict[str, str]] = None) -> "ExperimentSchedule":
        """Read a schedule from an Excel file.

        Args:
            path: The file.
            sheet: Sheet name, or position counted from 0.
            interpolation: Interpolation by column name, to replace the defaults.

        Returns:
            The schedule.

        Raises:
            ValueError: If the table is not valid.
        """
        pd = _require_deps()[1]
        df = pd.read_excel(path, sheet_name=sheet)
        return cls.from_dataframe(df, interpolation=interpolation)

    @classmethod
    def from_dataframe(cls, df: pd.DataFrame, interpolation: Optional[Dict[str, str]] = None) -> "ExperimentSchedule":
        """Create a schedule from a pandas table.

        Args:
            df: Table with a `time_s` column.
            interpolation: Interpolation by column name, to replace the defaults.

        Returns:
            The schedule.

        Raises:
            ValueError: If the table is not valid.
        """
        missing = [c for c in REQUIRED_COLUMNS if c not in df.columns]
        if missing:
            raise ValueError(
                f"ExperimentSchedule dataframe is missing required columns: {missing}. "
                f"Required: {REQUIRED_COLUMNS}"
            )
        return cls(df, interpolation=interpolation)

    @property
    def weir_elevation(self) -> Callable[[float], float]:
        """Function that gives the weir elevation in mm at a time in seconds.

        Raises:
            AttributeError: If the table has no `weir_elevation_mm` column.
        """
        return self._get_interpolator("weir_elevation_mm")

    @property
    def pump_flow(self) -> Callable[[float], float]:
        """Function that gives the pump flow in L/min at a time in seconds.

        Raises:
            AttributeError: If the table has no `pump_flow_lpm` column.
        """
        return self._get_interpolator("pump_flow_lpm")

    @property
    def qin_open(self) -> Callable[[float], bool]:
        """Function that tells if the `qin` valve is open at a time in seconds.

        Raises:
            AttributeError: If the table has no `qin_open` column.
        """
        return self._get_interpolator("qin_open")

    @property
    def qaux_open(self) -> Callable[[float], bool]:
        """Function that tells if the `qaux` valve is open at a time in seconds.

        Raises:
            AttributeError: If the table has no `qaux_open` column.
        """
        return self._get_interpolator("qaux_open")

    def _get_interpolator(self, col: str) -> Callable:
        """Look up the function for a column.

        Args:
            col: Column name.

        Returns:
            Function of time in seconds.

        Raises:
            AttributeError: If the table has no such column.
        """
        if col not in self._interpolators:
            raise AttributeError(
                f"No interpolator for column '{col}'. "
                f"Ensure the schedule dataframe contains this column."
            )
        return self._interpolators[col]

    @staticmethod
    def _validate(df: pd.DataFrame, times: np.ndarray, columns: list) -> None:
        """Check the table for mistakes that would give wrong values without an error.

        Args:
            df: The table.
            times: Its times in seconds.
            columns: Columns that will be interpolated.

        Raises:
            ValueError: If times are not finite and increasing, or if a cell is blank.
        """
        np = _require_deps()[0]
        bad = np.flatnonzero(~np.isfinite(times))
        if bad.size:
            raise ValueError(f"time_s must be finite; check rows {bad.tolist()}")
        if times.size > 1:
            out_of_order = np.flatnonzero(np.diff(times) <= 0)
            if out_of_order.size:
                raise ValueError(
                    "time_s must be strictly increasing (no repeats); check rows "
                    f"{(out_of_order + 1).tolist()}"
                )
        for col in columns:
            missing = np.flatnonzero(df[col].isna().to_numpy())
            if missing.size:
                raise ValueError(f"Column {col!r} has blank cells at rows {missing.tolist()}")

    @staticmethod
    def _build_spline(times: np.ndarray, values: np.ndarray) -> Callable[[float], float]:
        """Build a cubic spline through the values.

        Args:
            times: Times in seconds.
            values: Value at each time.

        Returns:
            Function of time. It extrapolates outside the range.
        """
        cubic_spline = _require_deps()[2]
        cs = cubic_spline(times, values)
        return lambda t: float(cs(t))

    @staticmethod
    def _build_linear(times: np.ndarray, values: np.ndarray) -> Callable[[float], float]:
        """Build straight lines between the values.

        Args:
            times: Times in seconds.
            values: Value at each time.

        Returns:
            Function of time. It keeps the end values outside the range.
        """
        np = _require_deps()[0]
        return lambda t: float(np.interp(t, times, values))

    @staticmethod
    def _build_step(times: np.ndarray, values: np.ndarray) -> Callable:
        """Build a function that holds each value until the next time.

        Args:
            times: Times in seconds.
            values: Value at each time.

        Returns:
            Function of time. It gives the first value before the first time.
        """
        np = _require_deps()[0]

        def step_interp(t):
            idx = np.searchsorted(times, t, side="right") - 1
            idx = max(0, min(idx, len(values) - 1))
            return values[idx]
        return step_interp
