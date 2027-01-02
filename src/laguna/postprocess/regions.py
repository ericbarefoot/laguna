"""Shapes that select the part of a scan to keep.

Coordinates are in mm. The same shapes are applied to the points and to the
finished DEM, so a removed area is not filled in again by the grid.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from matplotlib.path import Path


@dataclass
class Rect:
    """Rectangle along the axes.

    Attributes:
        xmin: Lowest x in mm.
        ymin: Lowest y in mm.
        xmax: Highest x in mm.
        ymax: Highest y in mm.
        label: Optional name.
    """

    xmin: float
    ymin: float
    xmax: float
    ymax: float
    label: str = ""

    def __post_init__(self):
        """Check the limits.

        Raises:
            ValueError: If the rectangle has no area.
        """
        self.xmin, self.ymin = float(self.xmin), float(self.ymin)
        self.xmax, self.ymax = float(self.xmax), float(self.ymax)
        if self.xmin >= self.xmax or self.ymin >= self.ymax:
            raise ValueError(f"degenerate rectangle: {self}")

    def contains(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Find the points inside. The edge counts as inside.

        Args:
            x: x of each point in mm.
            y: y of each point in mm.

        Returns:
            True or False for each point.
        """
        return (x >= self.xmin) & (x <= self.xmax) & (y >= self.ymin) & (y <= self.ymax)

    def to_dict(self) -> dict:
        """Return the shape as plain values for YAML.

        Returns:
            Dict that `shape_from_dict()` can read.
        """
        d = {
            "type": "rect",
            "xmin": self.xmin,
            "ymin": self.ymin,
            "xmax": self.xmax,
            "ymax": self.ymax,
        }
        if self.label:
            d["label"] = self.label
        return d


@dataclass
class Circle:
    """Circle.

    Attributes:
        x: Centre x in mm.
        y: Centre y in mm.
        r: Radius in mm.
        label: Optional name.
    """

    x: float
    y: float
    r: float
    label: str = ""

    def __post_init__(self):
        """Check the radius.

        Raises:
            ValueError: If it is not positive.
        """
        self.x, self.y, self.r = float(self.x), float(self.y), float(self.r)
        if self.r <= 0:
            raise ValueError(f"circle radius must be positive: {self}")

    def contains(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Find the points inside. The edge counts as inside.

        Args:
            x: x of each point in mm.
            y: y of each point in mm.

        Returns:
            True or False for each point.
        """
        return (x - self.x) ** 2 + (y - self.y) ** 2 <= self.r**2

    def to_dict(self) -> dict:
        """Return the shape as plain values for YAML.

        Returns:
            Dict that `shape_from_dict()` can read.
        """
        d = {"type": "circle", "x": self.x, "y": self.y, "r": self.r}
        if self.label:
            d["label"] = self.label
        return d


@dataclass
class Polygon:
    """Polygon. The last corner is joined to the first.

    Attributes:
        points: Corners as (x, y) in mm.
        label: Optional name.
    """

    points: list[tuple[float, float]] = field(default_factory=list)
    label: str = ""

    def __post_init__(self):
        """Check the corners.

        Raises:
            ValueError: If there are fewer than three.
        """
        self.points = [(float(px), float(py)) for px, py in self.points]
        if len(self.points) < 3:
            raise ValueError("polygon needs at least 3 vertices")

    def contains(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Find the points inside. Points on the edge can go either way.

        Args:
            x: x of each point in mm.
            y: y of each point in mm.

        Returns:
            True or False for each point.
        """
        return Path(np.asarray(self.points)).contains_points(np.column_stack([x, y]))

    def to_dict(self) -> dict:
        """Return the shape as plain values for YAML, rounded to 0.001 mm.

        Returns:
            Dict that `shape_from_dict()` can read.
        """
        d = {"type": "polygon", "points": [[round(px, 3), round(py, 3)] for px, py in self.points]}
        if self.label:
            d["label"] = self.label
        return d


Shape = Rect | Circle | Polygon

_SHAPES = {"rect": Rect, "circle": Circle, "polygon": Polygon}


def shape_from_dict(d: dict) -> Shape:
    """Build a shape from plain values.

    Args:
        d: Dict with `type` (`rect`, `circle` or `polygon`) and the shape's values.

    Returns:
        The shape.

    Raises:
        ValueError: If the type is unknown or the shape is not valid.
    """
    d = dict(d)
    kind = d.pop("type", None)
    if kind not in _SHAPES:
        raise ValueError(f"unknown shape type {kind!r}; expected one of {sorted(_SHAPES)}")
    return _SHAPES[kind](**d)


def keep_mask(
    x: np.ndarray, y: np.ndarray, roi: Rect, include: list[Shape], exclude: list[Shape]
) -> np.ndarray:
    """Find the points to keep.

    Args:
        x: x of each point in mm.
        y: y of each point in mm.
        roi: Region of interest.
        include: If not empty, points must be inside one of these.
        exclude: Points inside any of these are dropped, even if included.

    Returns:
        True or False for each point.
    """
    keep = roi.contains(x, y)
    if include:
        inc = np.zeros_like(keep)
        for s in include:
            inc |= s.contains(x, y)
        keep &= inc
    for s in exclude:
        keep &= ~s.contains(x, y)
    return keep
