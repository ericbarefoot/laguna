"""Exclusion zones, and the check that a move stays out of them.

`GantryController.move_to()` checks each move's whole path before it starts. All
coordinates are gantry positions in mm.

Warning:
    Only the gantry's own X, Y, Z position is checked, as a point. Make fences
    larger by the size of whatever the gantry carries. Theta is not checked.

    Homing, jogging and the methods named `*_unfenced` do not use fences.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from datetime import datetime
from typing import Optional, Sequence

Point3D = tuple[float, float, float]


# ---------------------------------------------------------------------------
# Fence types
# ---------------------------------------------------------------------------

class Fence(ABC):
    """A region that the gantry must not enter. Its boundary belongs to it."""

    @property
    @abstractmethod
    def name(self) -> str:
        """Name of the fence, unique within a registry."""
        ...

    @abstractmethod
    def contains(self, x: float, y: float, z: float) -> bool:
        """Return True if a point is inside the fence or on its boundary.

        Args:
            x: X position, in mm.
            y: Y position, in mm.
            z: Z position, in mm.
        """
        ...

    @abstractmethod
    def describe(self) -> str:
        """Return the fence's shape and name, for error messages."""
        ...

    @abstractmethod
    def first_hit_on_ribbon(
        self, start: Point3D, end: Point3D, z_lo: float, z_hi: float
    ) -> Optional[Point3D]:
        """Find where a move would enter the fence if Z may be anywhere in a range.

        On this gantry Z does not move in step with X and Y. During a move that changes
        both, every height between the two ends is possible at every point of the path.

        Args:
            start: Start of the move, in mm. Its Z is not used.
            end: End of the move, in mm. Its Z is not used.
            z_lo: Lowest Z during the move, in mm.
            z_hi: Highest Z during the move, in mm.

        Returns:
            The first point inside the fence, or None if the move stays clear of it.
        """
        ...

    @abstractmethod
    def first_hit_on_segment(self, start: Point3D, end: Point3D) -> Optional[Point3D]:
        """Find where a straight line enters the fence.

        Args:
            start: Start of the line, in mm.
            end: End of the line, in mm.

        Returns:
            The first point inside the fence, or None if the line stays clear of it.
        """
        ...


def _clip_slab(p: float, d: float, lo: float, hi: float, t0: float, t1: float) -> Optional[tuple[float, float]]:
    """Narrow a line's parameter range to where one coordinate is within bounds.

    Args:
        p: The coordinate at the start of the line.
        d: How much it changes along the whole line.
        lo: Lower bound.
        hi: Upper bound.
        t0: Start of the range so far, as a fraction of the line.
        t1: End of the range so far.

    Returns:
        The narrowed range, or None if nothing is left.
    """
    if d == 0.0:
        return (t0, t1) if lo <= p <= hi else None
    ta = (lo - p) / d
    tb = (hi - p) / d
    if ta > tb:
        ta, tb = tb, ta
    t0 = max(t0, ta)
    t1 = min(t1, tb)
    return (t0, t1) if t0 <= t1 else None


def _clip_disc(
    px: float, py: float, dx: float, dy: float, cx: float, cy: float, r: float,
    t0: float, t1: float,
) -> Optional[tuple[float, float]]:
    """Narrow a line's parameter range to where it is inside a circle.

    Args:
        px: X at the start of the line.
        py: Y at the start of the line.
        dx: Change in X along the whole line.
        dy: Change in Y along the whole line.
        cx: X of the circle's center.
        cy: Y of the circle's center.
        r: Radius of the circle.
        t0: Start of the range so far, as a fraction of the line.
        t1: End of the range so far.

    Returns:
        The narrowed range, or None if nothing is left.
    """
    fx, fy = px - cx, py - cy
    a = dx * dx + dy * dy
    c = fx * fx + fy * fy - r * r
    if a == 0.0:
        return (t0, t1) if c <= 0.0 else None
    b = 2.0 * (fx * dx + fy * dy)
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    root = math.sqrt(disc)
    t0 = max(t0, (-b - root) / (2.0 * a))
    t1 = min(t1, (-b + root) / (2.0 * a))
    return (t0, t1) if t0 <= t1 else None


def _at(start: Point3D, end: Point3D, t: float) -> Point3D:
    """Return the point at a fraction of the way along a line.

    Args:
        start: Start of the line.
        end: End of the line.
        t: Fraction, from 0 to 1.
    """
    return (
        start[0] + t * (end[0] - start[0]),
        start[1] + t * (end[1] - start[1]),
        start[2] + t * (end[2] - start[2]),
    )


@dataclass
class BoxFence(Fence):
    """A box with its sides along the gantry's axes. Bounds are in mm.

    Warning:
        A box whose minimum is above its maximum contains nothing. This is not
        reported.

    Example:
        >>> BoxFence("weir", x_min=0, x_max=200, y_min=0, y_max=900, z_min=-50, z_max=150)

    Attributes:
        x_min: Lowest X.
        x_max: Highest X.
        y_min: Lowest Y.
        y_max: Highest Y.
        z_min: Lowest Z.
        z_max: Highest Z.
    """
    _name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    @property
    def name(self) -> str:
        """Name of the fence."""
        return self._name

    def contains(self, x: float, y: float, z: float) -> bool:
        """Return True if a point is inside the box or on its surface.

        Args:
            x: X position, in mm.
            y: Y position, in mm.
            z: Z position, in mm.
        """
        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
            and self.z_min <= z <= self.z_max
        )

    def first_hit_on_segment(self, start: Point3D, end: Point3D) -> Optional[Point3D]:
        """Find where a straight line enters the box.

        Args:
            start: Start of the line, in mm.
            end: End of the line, in mm.

        Returns:
            The first point inside the box, or None if the line stays clear of it.
        """
        span: Optional[tuple[float, float]] = (0.0, 1.0)
        for i, (lo, hi) in enumerate(
            ((self.x_min, self.x_max), (self.y_min, self.y_max), (self.z_min, self.z_max))
        ):
            span = _clip_slab(start[i], end[i] - start[i], lo, hi, *span)
            if span is None:
                return None
        return _at(start, end, span[0])

    def first_hit_on_ribbon(
        self, start: Point3D, end: Point3D, z_lo: float, z_hi: float
    ) -> Optional[Point3D]:
        """Find where a move would enter the box if Z may be anywhere in a range.

        Args:
            start: Start of the move, in mm. Its Z is not used.
            end: End of the move, in mm. Its Z is not used.
            z_lo: Lowest Z during the move, in mm.
            z_hi: Highest Z during the move, in mm.

        Returns:
            The first point inside the box, or None if the move stays clear of it.
        """
        if z_hi < self.z_min or z_lo > self.z_max:
            return None
        span: Optional[tuple[float, float]] = (0.0, 1.0)
        for i, (lo, hi) in enumerate(((self.x_min, self.x_max), (self.y_min, self.y_max))):
            span = _clip_slab(start[i], end[i] - start[i], lo, hi, *span)
            if span is None:
                return None
        x, y, _ = _at(start, end, span[0])
        return (x, y, min(max(z_lo, self.z_min), self.z_max))

    def describe(self) -> str:
        """Return the box's name and bounds, for error messages."""
        return (
            f"BoxFence({self._name!r} "
            f"x=[{self.x_min},{self.x_max}] "
            f"y=[{self.y_min},{self.y_max}] "
            f"z=[{self.z_min},{self.z_max}])"
        )


@dataclass
class CylinderFence(Fence):
    """An upright cylinder, for posts and probes. Dimensions are in mm.

    Attributes:
        center_x: X of the axis.
        center_y: Y of the axis.
        radius: Radius.
        z_min: Lowest Z.
        z_max: Highest Z.
    """
    _name: str
    center_x: float
    center_y: float
    radius: float
    z_min: float
    z_max: float

    @property
    def name(self) -> str:
        """Name of the fence."""
        return self._name

    def contains(self, x: float, y: float, z: float) -> bool:
        """Return True if a point is inside the cylinder or on its surface.

        Args:
            x: X position, in mm.
            y: Y position, in mm.
            z: Z position, in mm.
        """
        return (
            math.hypot(x - self.center_x, y - self.center_y) <= self.radius
            and self.z_min <= z <= self.z_max
        )

    def first_hit_on_segment(self, start: Point3D, end: Point3D) -> Optional[Point3D]:
        """Find where a straight line enters the cylinder.

        Args:
            start: Start of the line, in mm.
            end: End of the line, in mm.

        Returns:
            The first point inside the cylinder, or None if the line stays clear of it.
        """
        span = _clip_slab(start[2], end[2] - start[2], self.z_min, self.z_max, 0.0, 1.0)
        if span is None:
            return None
        span = _clip_disc(
            start[0], start[1], end[0] - start[0], end[1] - start[1],
            self.center_x, self.center_y, self.radius, *span,
        )
        return None if span is None else _at(start, end, span[0])

    def first_hit_on_ribbon(
        self, start: Point3D, end: Point3D, z_lo: float, z_hi: float
    ) -> Optional[Point3D]:
        """Find where a move would enter the cylinder if Z may be anywhere in a range.

        Args:
            start: Start of the move, in mm. Its Z is not used.
            end: End of the move, in mm. Its Z is not used.
            z_lo: Lowest Z during the move, in mm.
            z_hi: Highest Z during the move, in mm.

        Returns:
            The first point inside the cylinder, or None if the move stays clear of it.
        """
        if z_hi < self.z_min or z_lo > self.z_max:
            return None
        span = _clip_disc(
            start[0], start[1], end[0] - start[0], end[1] - start[1],
            self.center_x, self.center_y, self.radius, 0.0, 1.0,
        )
        if span is None:
            return None
        x, y, _ = _at(start, end, span[0])
        return (x, y, min(max(z_lo, self.z_min), self.z_max))

    def describe(self) -> str:
        """Return the cylinder's name and dimensions, for error messages."""
        return (
            f"CylinderFence({self._name!r} "
            f"center=({self.center_x},{self.center_y}) "
            f"r={self.radius} "
            f"z=[{self.z_min},{self.z_max}])"
        )


# ---------------------------------------------------------------------------
# Registry
# ---------------------------------------------------------------------------

class FenceRegistry:
    """The set of fences in force. Changes apply to the next move that is planned."""

    def __init__(self) -> None:
        """Create an empty registry."""
        self._fences: dict[str, Fence] = {}

    def add(self, fence: Fence) -> None:
        """Put a fence in force.

        Args:
            fence: The fence.

        Raises:
            ValueError: If there is already a fence with that name.
        """
        if fence.name in self._fences:
            raise ValueError(f"A fence named {fence.name!r} already exists. Remove it first.")
        self._fences[fence.name] = fence

    def remove(self, name: str) -> None:
        """Take a fence out of force.

        Args:
            name: Name of the fence.

        Raises:
            KeyError: If there is no such fence.
        """
        if name not in self._fences:
            raise KeyError(f"No fence named {name!r}")
        del self._fences[name]

    def get(self, name: str) -> Fence:
        """Look up a fence.

        Args:
            name: Name of the fence.

        Returns:
            The fence.

        Raises:
            KeyError: If there is no such fence.
        """
        return self._fences[name]

    def list(self) -> list[Fence]:
        """Return all fences, in the order they were added."""
        return list(self._fences.values())

    def __len__(self) -> int:
        """Return the number of fences."""
        return len(self._fences)

    def __contains__(self, name: str) -> bool:
        """Return True if there is a fence with this name.

        Args:
            name: Name of the fence.
        """
        return name in self._fences


# ---------------------------------------------------------------------------
# Violation type
# ---------------------------------------------------------------------------

class FenceViolation(Exception):
    """Raised when a move would enter a fence.

    Attributes:
        fence: The fence.
        point: The first position inside it, in mm.
        segment: Start and end of the move that enters it, or None for a single point.
    """

    def __init__(
        self,
        fence: Fence,
        point: Point3D,
        segment: tuple[Point3D, Point3D] | None = None,
    ):
        """Describe the violation.

        Args:
            fence: The fence.
            point: The first position inside it, in mm.
            segment: Start and end of the move that enters it, if any.
        """
        self.fence = fence
        self.point = point
        self.segment = segment
        loc = f"point {point}" if segment is None else f"segment {segment[0]}→{segment[1]}"
        super().__init__(
            f"Trajectory enters exclusion zone {fence.describe()} at {loc} "
            f"(x={point[0]:.3f}, y={point[1]:.3f}, z={point[2]:.3f})"
        )


# ---------------------------------------------------------------------------
# Checked trajectory — the type GCodeExecutor requires
# ---------------------------------------------------------------------------

@dataclass
class CheckedTrajectory:
    """A path that has been checked against the fences.

    `GCodeExecutor.execute()` accepts only this, so an unchecked path cannot be run.
    Get one from `TrajectoryChecker.check_and_wrap()`.

    The check is not repeated. If fences are added afterwards, plan again.

    Attributes:
        waypoints: The corners of the path, in mm.
        checked_at: Local time of the check.
        violations: The fences that the path enters. Empty for a safe path.
    """
    waypoints: list[Point3D]
    checked_at: datetime
    violations: list[FenceViolation] = field(default_factory=list)

    @property
    def is_safe(self) -> bool:
        """True if the path enters no fence."""
        return len(self.violations) == 0


# ---------------------------------------------------------------------------
# Trajectory checker
# ---------------------------------------------------------------------------

def _require_finite(*points: Point3D) -> None:
    """Raise unless every point has three finite coordinates.

    A NaN would compare as outside every fence and pass the check.

    Args:
        *points: The points.

    Raises:
        ValueError: If a point does not have three finite coordinates.
    """
    for point in points:
        if len(point) != 3 or not all(math.isfinite(v) for v in point):
            raise ValueError(f"Fence check needs finite (x, y, z) coordinates, got {point!r}")


class TrajectoryChecker:
    """Checks points and paths against the fences in a registry."""

    def __init__(self, registry: FenceRegistry):
        """Check against a registry.

        Args:
            registry: The fences. Later changes to it are seen.
        """
        self._registry = registry

    def check_point(self, x: float, y: float, z: float) -> list[FenceViolation]:
        """Find the fences that contain a point.

        Args:
            x: X position, in mm.
            y: Y position, in mm.
            z: Z position, in mm.

        Returns:
            One violation for each fence. Empty if the point is clear.

        Raises:
            ValueError: If a coordinate is not finite.
        """
        _require_finite((x, y, z))
        return [
            FenceViolation(f, (x, y, z))
            for f in self._registry.list()
            if f.contains(x, y, z)
        ]

    def check_segment(self, p1: Point3D, p2: Point3D) -> list[FenceViolation]:
        """Find the fences that a straight line enters.

        The check is exact, so a thin fence cannot be stepped over.

        Args:
            p1: Start of the line, in mm.
            p2: End of the line, in mm.

        Returns:
            One violation for each fence. Empty if the line is clear.

        Raises:
            ValueError: If a coordinate is not finite.
        """
        _require_finite(p1, p2)
        violations: list[FenceViolation] = []
        for fence in self._registry.list():
            hit = fence.first_hit_on_segment(p1, p2)
            if hit is not None:
                violations.append(FenceViolation(fence, hit, (p1, p2)))
        return violations

    def check_ribbon(self, p1: Point3D, p2: Point3D) -> list[FenceViolation]:
        """Find the fences that a move could enter if Z runs independently of X and Y.

        This covers every height between the two ends, all along the path. It is stricter
        than `check_segment()`.

        Args:
            p1: Start of the move, in mm.
            p2: End of the move, in mm.

        Returns:
            One violation for each fence. Empty if the move is clear.

        Raises:
            ValueError: If a coordinate is not finite.
        """
        _require_finite(p1, p2)
        z_lo, z_hi = min(p1[2], p2[2]), max(p1[2], p2[2])
        violations: list[FenceViolation] = []
        for fence in self._registry.list():
            hit = fence.first_hit_on_ribbon(p1, p2, z_lo, z_hi)
            if hit is not None:
                violations.append(FenceViolation(fence, hit, (p1, p2)))
        return violations

    def check_trajectory(
        self, waypoints: Sequence[Point3D], independent_z: bool = False
    ) -> list[FenceViolation]:
        """Find the fences that a path enters.

        Args:
            waypoints: The corners of the path, in mm. A single one is checked as a
                point.
            independent_z: Assume that Z runs independently of X and Y, as it does on
                this gantry.

        Returns:
            The violations of each leg, in order. Empty if the path is clear.

        Raises:
            ValueError: If a coordinate is not finite.
        """
        if len(waypoints) < 2:
            if len(waypoints) == 1:
                return self.check_point(*waypoints[0])
            return []

        check = self.check_ribbon if independent_z else self.check_segment
        violations: list[FenceViolation] = []
        for i in range(len(waypoints) - 1):
            violations.extend(check(waypoints[i], waypoints[i + 1]))
        return violations

    def check_and_wrap(
        self, waypoints: Sequence[Point3D], independent_z: bool = False
    ) -> CheckedTrajectory:
        """Check a path, and certify it if it is clear.

        Args:
            waypoints: The corners of the path, in mm.
            independent_z: Assume that Z runs independently of X and Y, as it does on
                this gantry.

        Returns:
            The certified path.

        Raises:
            FenceViolation: If the path enters a fence. Only the first is reported.
            ValueError: If a coordinate is not finite.
        """
        violations = self.check_trajectory(waypoints, independent_z=independent_z)
        if violations:
            raise violations[0]
        return CheckedTrajectory(
            waypoints=list(waypoints),
            checked_at=datetime.now(),
        )
