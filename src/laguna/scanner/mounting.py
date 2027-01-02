"""How the Gocator's axes map onto the gantry's axes.

The sensor reports X across the laser line, Y along travel and Z as height. On
the gantry, those may point along other axes or the opposite way.

The mapping depends on how the sensor is bolted on, so check it for each rig.
To check, scan an object that is not symmetrical, plot the result of
`orient_scan()` and make sure that it is not a mirror image.
"""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import numpy as np

#: Gantry axis order used for the (N, 3) point columns and for `axis_index`.
GANTRY_AXES = ("X", "Y", "Z")

#: Sensor axis keys, in the order they appear in a config mapping.
SENSOR_AXES = ("scan_x", "scan_y", "scan_z")


def _parse_target(spec: Any, key: str) -> Tuple[int, float]:
    """Parse a signed gantry axis name.

    Args:
        spec: Text such as `"+Y"`, `"-X"` or `"Z"`.
        key: Name of the sensor axis, for error messages.

    Returns:
        Tuple of the gantry column number and the sign.

    Raises:
        ValueError: If the text is not a signed axis name.
    """
    if not isinstance(spec, str):
        raise ValueError(
            f"mounting.{key}={spec!r} must be a string like '+Y', '-X' or 'Z'"
        )
    text = spec.strip().upper()
    sign = 1.0
    if text.startswith(("+", "-")):
        sign = -1.0 if text[0] == "-" else 1.0
        text = text[1:]
    if text not in GANTRY_AXES:
        raise ValueError(
            f"mounting.{key}={spec!r} must name a gantry axis "
            f"({', '.join(GANTRY_AXES)}), optionally signed"
        )
    return GANTRY_AXES.index(text), sign


class SensorMounting:
    """Rotation from sensor axes to gantry axes, in steps of 90 degrees.

    Attributes:
        spec: The axis names as given.
        axis_index: Gantry column for each of the sensor's X, Y and Z.
        signs: Direction of each sensor axis, 1.0 or -1.0.
        matrix: The 3x3 rotation from sensor to gantry axes.
    """

    def __init__(
        self,
        scan_x: str = "+X",
        scan_y: str = "+Y",
        scan_z: str = "+Z",
    ) -> None:
        """Define the mapping.

        Args:
            scan_x: Gantry direction of sensor +X, such as `"+Y"`.
            scan_y: Gantry direction of sensor +Y.
            scan_z: Gantry direction of sensor +Z.

        Raises:
            ValueError: If a name is invalid, if two sensor axes share a gantry axis,
                or if the mapping mirrors the data. Swapping two axes mirrors it
                unless one sign is flipped as well.
        """
        self.spec: Dict[str, str] = {
            "scan_x": scan_x,
            "scan_y": scan_y,
            "scan_z": scan_z,
        }
        targets = [_parse_target(v, k) for k, v in self.spec.items()]
        #: gantry column index for each sensor axis, in scan_x/y/z order
        self.axis_index: Tuple[int, int, int] = tuple(t[0] for t in targets)
        #: sign applied to each sensor axis
        self.signs: Tuple[float, float, float] = tuple(t[1] for t in targets)

        if len(set(self.axis_index)) != 3:
            used = [GANTRY_AXES[i] for i in self.axis_index]
            raise ValueError(
                f"mounting maps two sensor axes onto the same gantry axis "
                f"({used}); each of {GANTRY_AXES} must be used exactly once"
            )

        matrix = np.zeros((3, 3))
        for sensor_i, (gantry_i, sign) in enumerate(zip(self.axis_index, self.signs)):
            matrix[gantry_i, sensor_i] = sign
        self.matrix = matrix

        det = float(np.linalg.det(matrix))
        if det < 0:
            raise ValueError(
                f"mounting {self.spec} mirrors the data (determinant {det:+.0f}) "
                "rather than rotating it. A bare axis swap does this: swapping "
                "two axes flips handedness, so real geometry would come back "
                "reflected. A physical mounting is always a proper rotation — "
                "flip the sign of exactly one axis (e.g. use '-Y' instead of "
                "'+Y') to fix it."
            )

    # ------------------------------------------------------------------

    @property
    def is_identity(self) -> bool:
        """Whether the sensor's axes match the gantry's."""
        return self.axis_index == (0, 1, 2) and self.signs == (1.0, 1.0, 1.0)

    def gantry_axis_of(self, sensor_axis: str) -> str:
        """Return the gantry direction of a sensor axis.

        Args:
            sensor_axis: `"scan_x"`, `"scan_y"` or `"scan_z"`.

        Returns:
            Signed axis name, such as `"-X"`.

        Raises:
            ValueError: If the sensor axis is unknown.
        """
        i = SENSOR_AXES.index(sensor_axis)
        sign = "-" if self.signs[i] < 0 else "+"
        return f"{sign}{GANTRY_AXES[self.axis_index[i]]}"

    def to_dict(self) -> Dict[str, str]:
        """Return a form that `from_config()` can read.

        Returns:
            Dict of sensor axis to gantry direction.
        """
        return dict(self.spec)

    @classmethod
    def from_config(cls, config: Optional[Dict[str, Any]]) -> "SensorMounting":
        """Build a mounting from a config section.

        Args:
            config: Any of `scan_x`, `scan_y` and `scan_z`. Empty or None gives the
                identity.

        Returns:
            The mounting.

        Raises:
            ValueError: If a key is unknown or the mapping is invalid.
        """
        if not config:
            return cls()
        unknown = [k for k in config if k not in SENSOR_AXES]
        if unknown:
            raise ValueError(
                f"unknown mounting key(s) {unknown}; expected any of "
                f"{list(SENSOR_AXES)}"
            )
        return cls(**{k: config[k] for k in SENSOR_AXES if k in config})

    # ------------------------------------------------------------------

    def apply_to_points(self, sensor_points: np.ndarray) -> np.ndarray:
        """Turn points from sensor axes to gantry axes.

        This does not add any position offset.

        Args:
            sensor_points: Array of shape (N, 3).

        Returns:
            Turned points. For an identity mounting this is the input array itself.
        """
        if self.is_identity:
            return sensor_points
        out = np.empty_like(sensor_points)
        for sensor_i, (gantry_i, sign) in enumerate(zip(self.axis_index, self.signs)):
            out[:, gantry_i] = sensor_points[:, sensor_i]
            if sign < 0:
                out[:, gantry_i] *= -1
        return out

    def grid_axes(self) -> Tuple[str, str]:
        """Return the gantry axes that a scan's rows and columns run along.

        Returns:
            Tuple of the row axis (travel) and the column axis (across the laser),
            without signs.
        """
        return (
            GANTRY_AXES[self.axis_index[1]],   # rows  <- sensor Y
            GANTRY_AXES[self.axis_index[0]],   # cols  <- sensor X
        )
