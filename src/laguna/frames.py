"""Convert between gantry, instrument and experiment coordinates.

All lengths are in mm. Two kinds of transform are kept apart:

- A mount belongs to one instrument. It gives the position of its measuring
  point relative to the gantry's commanded point, and how its axes are turned.
- The experiment frame places the origin and axes that you plan in, relative to
  the gantry's axes.

Only rotations and translations are allowed, because a scale or a mirror would
distort the measured shape.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, Iterable, List, Optional, Sequence, Union

import numpy as np

if TYPE_CHECKING:
    from .scanner.pointcloud import SurfaceScan
    from .scanner.profile import GocatorProfile

logger = logging.getLogger(__name__)

#: Tolerance for calling a matrix rigid — generous enough for values written
#: by hand in a config file, tight enough to catch a real scale/shear.
_RIGID_TOL = 1e-6


def _axis_index(name: str) -> int:
    """Return the column number of an axis.

    Args:
        name: `"X"`, `"Y"` or `"Z"`.

    Returns:
        0, 1 or 2.

    Raises:
        ValueError: If the name is anything else.
    """
    try:
        return "XYZ".index(name)
    except ValueError:
        raise ValueError(f"axis must be 'X', 'Y' or 'Z', got {name!r}") from None


class AffineTransform:
    """Rotation and translation in 3-D, held as a 4x4 matrix.

    `a @ b` applies `b` first, then `a`.

    Attributes:
        matrix: The 4x4 homogeneous matrix. The translation is in mm.
    """

    def __init__(self, matrix: Optional[np.ndarray] = None) -> None:
        """Wrap a matrix after checking that it is a rigid transform.

        Args:
            matrix: 4x4 homogeneous matrix. Identity if omitted.

        Raises:
            ValueError: If the matrix has the wrong shape or bottom row, or if it
                scales, shears or mirrors.
        """
        m = np.eye(4) if matrix is None else np.asarray(matrix, dtype=float)
        if m.shape != (4, 4):
            raise ValueError(f"transform matrix must be 4x4, got {m.shape}")
        if not np.allclose(m[3], [0.0, 0.0, 0.0, 1.0], atol=_RIGID_TOL):
            raise ValueError(
                f"transform matrix bottom row must be [0, 0, 0, 1], got {m[3]}"
            )
        rot = m[:3, :3]
        if not np.allclose(rot @ rot.T, np.eye(3), atol=_RIGID_TOL):
            raise ValueError(
                "transform rotation is not orthonormal, so it scales or shears "
                "the data. Only rigid transforms (rotation + translation) are "
                "allowed here — a scale would silently distort real geometry."
            )
        det = float(np.linalg.det(rot))
        if det < 0:
            raise ValueError(
                f"transform mirrors the data (rotation determinant {det:+.3f}). "
                "A reflection cannot describe a physical mounting or a change "
                "of origin — check for a swapped pair of axes without a "
                "compensating sign flip."
            )
        self.matrix = m

    # -- constructors ---------------------------------------------------

    @classmethod
    def identity(cls) -> "AffineTransform":
        """Return the transform that changes nothing.

        Returns:
            The identity transform.
        """
        return cls()

    @classmethod
    def from_translation(cls, xyz: Sequence[float]) -> "AffineTransform":
        """Build a pure translation.

        Args:
            xyz: Offset in mm.

        Returns:
            The transform.

        Raises:
            ValueError: If there are not exactly three values.
        """
        vec = np.asarray(xyz, dtype=float).ravel()
        if vec.size != 3:
            raise ValueError(f"translation must have 3 values, got {vec.size}")
        m = np.eye(4)
        m[:3, 3] = vec
        return cls(m)

    @classmethod
    def from_rotation_z(cls, degrees: float) -> "AffineTransform":
        """Build a rotation about the Z axis.

        Args:
            degrees: Angle, counter-clockwise when seen from +Z.

        Returns:
            The transform.
        """
        c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
        m = np.eye(4)
        m[:2, :2] = [[c, -s], [s, c]]
        return cls(m)

    @classmethod
    def from_axis_map(cls, **axes: str) -> "AffineTransform":
        """Build a rotation from a map of sensor axes to gantry axes.

        Args:
            **axes: `scan_x`, `scan_y` and `scan_z`, each a signed axis name such as
                `"-X"`. See `SensorMounting`.

        Returns:
            The transform.

        Raises:
            ValueError: If the map is invalid or mirrors the data.
        """
        from .scanner.mounting import SensorMounting

        mounting = SensorMounting.from_config(axes)
        m = np.eye(4)
        m[:3, :3] = mounting.matrix
        return cls(m)

    @classmethod
    def from_config(cls, config: Optional[Dict[str, Any]]) -> "AffineTransform":
        """Build a transform from a config section.

        The parts are applied in this order: `axes`, `rotation_deg`, then the
        translation.

        Args:
            config: Any of these keys. Empty or None gives the identity.

                - `matrix`: full 4x4 matrix. The other keys are then ignored.
                - `axes`: axis map, as in `from_axis_map()`.
                - `rotation_deg`: rotation about Z in degrees.
                - `translation`: where the source origin lands in the target frame,
                  in mm.
                - `origin`: the source-frame point that becomes the target origin, in
                  mm. Unlike `translation`, it keeps its meaning when the rotation
                  changes.

        Returns:
            The transform.

        Raises:
            ValueError: If a key is unknown, if both `translation` and `origin` are
                given, or if a value is invalid.
        """
        if not config:
            return cls.identity()
        unknown = set(config) - {"matrix", "axes", "rotation_deg", "translation", "origin"}
        if unknown:
            raise ValueError(
                f"unknown transform key(s) {sorted(unknown)}; expected any of "
                "matrix, axes, rotation_deg, translation, origin"
            )
        if config.get("translation") is not None and config.get("origin") is not None:
            raise ValueError(
                "give either translation or origin, not both: origin is the same "
                "thing stated the other way round (translation = -rotation @ origin)"
            )
        if "matrix" in config:
            return cls(np.asarray(config["matrix"], dtype=float))

        transform = cls.identity()
        if config.get("axes"):
            transform = cls.from_axis_map(**config["axes"])
        if config.get("rotation_deg"):
            transform = cls.from_rotation_z(float(config["rotation_deg"])) @ transform
        if config.get("translation") is not None:
            transform = cls.from_translation(config["translation"]) @ transform
        elif config.get("origin") is not None:
            origin = np.asarray(config["origin"], dtype=float).ravel()
            if origin.size != 3:
                raise ValueError(f"origin must have 3 values, got {origin.size}")
            transform = cls.from_translation(-(transform.matrix[:3, :3] @ origin)) @ transform
        return transform

    # -- algebra --------------------------------------------------------

    def __matmul__(self, other: "AffineTransform") -> "AffineTransform":
        """Combine two transforms.

        Args:
            other: Transform to apply first.

        Returns:
            The combined transform.
        """
        return AffineTransform(self.matrix @ other.matrix)

    def inverse(self) -> "AffineTransform":
        """Return the transform that undoes this one.

        Returns:
            The inverse transform.
        """
        rot = self.matrix[:3, :3]
        inv = np.eye(4)
        inv[:3, :3] = rot.T
        inv[:3, 3] = -rot.T @ self.matrix[:3, 3]
        return AffineTransform(inv)

    @property
    def translation(self) -> np.ndarray:
        """Copy of the translation, as `[x, y, z]` in mm."""
        return self.matrix[:3, 3].copy()

    @property
    def is_identity(self) -> bool:
        """Whether this transform changes nothing."""
        return bool(np.allclose(self.matrix, np.eye(4), atol=_RIGID_TOL))

    def apply(self, points: np.ndarray) -> np.ndarray:
        """Transform one or more points.

        Args:
            points: Array of shape (3,) or (N, 3), in mm.

        Returns:
            New array of the same shape.

        Raises:
            ValueError: If the shape is anything else.
        """
        pts = np.asarray(points, dtype=float)
        single = pts.ndim == 1
        if single:
            pts = pts.reshape(1, 3)
        if pts.ndim != 2 or pts.shape[1] != 3:
            raise ValueError(f"points must be (3,) or (N, 3), got {pts.shape}")
        out = pts @ self.matrix[:3, :3].T
        out += self.matrix[:3, 3]
        return out[0] if single else out

    def to_dict(self) -> Dict[str, Any]:
        """Return a form that `from_config()` can read.

        Returns:
            Dict with the key `matrix`.
        """
        return {"matrix": self.matrix.tolist()}

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        """Return a short description that shows the translation only."""
        t = self.translation
        return f"AffineTransform(translation=[{t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}])"


class InstrumentFrame:
    """Where one instrument measures, relative to the gantry's commanded point.

    Attributes:
        name: Instrument name.
        mount: Transform from instrument coordinates to gantry-aligned axes.
        reference_point: The point in instrument coordinates that should land on
            a target, in mm.
        carried_by: Gantry axes that move this instrument.
    """

    def __init__(
        self,
        name: str,
        mount: Optional[AffineTransform] = None,
        reference_point: Sequence[float] = (0.0, 0.0, 0.0),
        carried_by: Sequence[str] = ("X", "Y", "Z"),
    ) -> None:
        """Describe an instrument's mount.

        Args:
            name: Instrument name, such as `"gocator"`.
            mount: Transform from instrument coordinates to gantry-aligned axes.
                Identity if omitted.
            reference_point: Measuring point in instrument coordinates, in mm.
            carried_by: Gantry axes that move the instrument. Leave out Z, for
                example, for an instrument that is not on the Z arm.

        Raises:
            ValueError: If `reference_point` does not have three values, or if an axis
                name is not X, Y or Z.
        """
        self.name = name
        self.mount = mount or AffineTransform.identity()
        self.reference_point = np.asarray(reference_point, dtype=float).ravel()
        if self.reference_point.size != 3:
            raise ValueError(
                f"{name}: reference_point must have 3 values, got "
                f"{self.reference_point.size}"
            )
        self.carried_by = tuple(str(a).upper() for a in carried_by)
        for axis in self.carried_by:
            _axis_index(axis)
        self._carried_mask = np.array([a in self.carried_by for a in "XYZ"], dtype=float)

    def carried_position(self, gantry_position: Sequence[float]) -> np.ndarray:
        """Keep the parts of a gantry position that move this instrument.

        Args:
            gantry_position: Gantry X, Y, Z in mm.

        Returns:
            The position, with 0 for the axes that do not carry it.
        """
        # where(), not a multiply: a NaN in a non-carried axis (what
        # gantry_target_for() returns there) must become 0, not stay NaN.
        return np.where(self._carried_mask.astype(bool), np.asarray(gantry_position, dtype=float), 0.0)

    @property
    def offset(self) -> np.ndarray:
        """Measuring point relative to the gantry's commanded point, in mm."""
        return self.mount.apply(self.reference_point)

    @classmethod
    def from_config(cls, name: str, config: Optional[Dict[str, Any]]) -> "InstrumentFrame":
        """Build a frame from one entry under `frames.instruments`.

        Args:
            name: Instrument name.
            config: `reference_point`, `carried_by` and the keys that
                `AffineTransform.from_config()` takes.

        Returns:
            The frame.

        Raises:
            ValueError: If a key or value is invalid.
        """
        config = dict(config or {})
        reference_point = config.pop("reference_point", (0.0, 0.0, 0.0))
        carried_by = config.pop("carried_by", ("X", "Y", "Z"))
        return cls(
            name=name,
            mount=AffineTransform.from_config(config),
            reference_point=reference_point,
            carried_by=carried_by,
        )

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        """Return a short description that shows the offset."""
        o = self.offset
        return f"InstrumentFrame({self.name!r}, offset=[{o[0]:.3f}, {o[1]:.3f}, {o[2]:.3f}])"


class FrameRegistry:
    """The experiment frame and every instrument's mount.

    `FlumeLab` exposes one as `lab.frames`.

    Attributes:
        experiment_from_gantry: Transform from gantry to experiment coordinates.
        instruments: `InstrumentFrame` by name.
    """

    def __init__(
        self,
        experiment_from_gantry: Optional[AffineTransform] = None,
        instruments: Optional[Dict[str, InstrumentFrame]] = None,
    ) -> None:
        """Create a registry.

        Args:
            experiment_from_gantry: Transform from gantry to experiment coordinates.
                Identity if omitted.
            instruments: `InstrumentFrame` by name.
        """
        self.experiment_from_gantry = experiment_from_gantry or AffineTransform.identity()
        self.instruments: Dict[str, InstrumentFrame] = dict(instruments or {})

    @classmethod
    def from_config(cls, config: Optional[Dict[str, Any]]) -> "FrameRegistry":
        """Build a registry from the `frames` config section.

        Args:
            config: Section with optional `experiment` and `instruments` keys.

        Returns:
            The registry.

        Raises:
            ValueError: If a key or value is invalid.
        """
        config = config or {}
        unknown = set(config) - {"experiment", "instruments"}
        if unknown:
            raise ValueError(
                f"unknown frames key(s) {sorted(unknown)}; expected 'experiment' "
                "and/or 'instruments'"
            )
        instruments = {
            name: InstrumentFrame.from_config(name, spec)
            for name, spec in (config.get("instruments") or {}).items()
        }
        return cls(
            experiment_from_gantry=AffineTransform.from_config(config.get("experiment")),
            instruments=instruments,
        )

    # ------------------------------------------------------------------

    def add(self, frame: InstrumentFrame) -> "FrameRegistry":
        """Add or replace an instrument.

        Args:
            frame: The instrument's frame.

        Returns:
            This registry, so calls can be chained.
        """
        self.instruments[frame.name] = frame
        return self

    def frame_for(self, instrument: str) -> InstrumentFrame:
        """Look up an instrument's frame.

        Warning:
            An instrument with no entry gets a zero offset. This is logged only at
            DEBUG level, so a misspelled name can go unnoticed.

        Args:
            instrument: Instrument name.

        Returns:
            Its frame, or a new one with a zero offset.
        """
        frame = self.instruments.get(instrument)
        if frame is None:
            logger.debug(
                "No frame configured for %r; assuming it measures at the "
                "gantry's commanded point (zero offset)",
                instrument,
            )
            return InstrumentFrame(instrument)
        return frame

    # -- forward: observations -> experiment frame ----------------------

    def to_experiment(
        self,
        instrument: str,
        points: np.ndarray,
        gantry_position: Sequence[float] = (0.0, 0.0, 0.0),
    ) -> np.ndarray:
        """Convert an instrument's measurements to experiment coordinates.

        Args:
            instrument: Instrument that made them.
            points: Points in instrument coordinates, (3,) or (N, 3), in mm.
            gantry_position: Gantry X, Y, Z when they were measured, in mm.

        Returns:
            Points in experiment coordinates, in the same shape.
        """
        frame = self.frame_for(instrument)
        gantry_points = frame.mount.apply(points) + frame.carried_position(gantry_position)
        return self.experiment_from_gantry.apply(gantry_points)

    def gantry_axis_for(self, experiment_axis: str) -> str:
        """Find the gantry axis that runs along an experiment axis.

        The direction may be reversed; only the axis is returned.

        Args:
            experiment_axis: `"X"`, `"Y"` or `"Z"`.

        Returns:
            The gantry axis name.

        Raises:
            ValueError: If the experiment frame is not rotated by a multiple of 90
                degrees, so that no single axis matches.
        """
        i = _axis_index(experiment_axis)
        # experiment = R @ gantry + t: experiment axis i's gantry direction is row i of R.
        return "XYZ"[self._axis_of(self.experiment_from_gantry.matrix[i, :3], f"experiment {experiment_axis}")]

    def experiment_axis_for(self, gantry_axis: str) -> str:
        """Find the experiment axis that runs along a gantry axis.

        The direction may be reversed; only the axis is returned.

        Args:
            gantry_axis: `"X"`, `"Y"` or `"Z"`.

        Returns:
            The experiment axis name.

        Raises:
            ValueError: If the experiment frame is not rotated by a multiple of 90
                degrees, so that no single axis matches.
        """
        j = _axis_index(gantry_axis)
        # gantry axis j moves along column j of R in experiment coordinates.
        return "XYZ"[self._axis_of(self.experiment_from_gantry.matrix[:3, j], f"gantry {gantry_axis}")]

    @staticmethod
    def _axis_of(direction: np.ndarray, name: str) -> int:
        idx = int(np.argmax(np.abs(direction)))
        if not np.isclose(abs(direction[idx]), 1.0, atol=1e-6):
            raise ValueError(
                f"{name} is diagonal in the other frame (direction {np.round(direction, 3).tolist()}): "
                "the experiment frame is rotated by something other than a multiple of 90 "
                "degrees, and a single-axis scan can only follow one axis. Use a multiple of 90."
            )
        return idx

    def gantry_to_experiment(self, points: np.ndarray) -> np.ndarray:
        """Convert gantry coordinates to experiment coordinates.

        Instrument offsets are not applied.

        Args:
            points: Points of shape (3,) or (N, 3), in mm.

        Returns:
            Converted points in the same shape.
        """
        return self.experiment_from_gantry.apply(points)

    def experiment_to_gantry(self, points: np.ndarray) -> np.ndarray:
        """Convert experiment coordinates to gantry coordinates.

        Instrument offsets are not applied.

        Args:
            points: Points of shape (3,) or (N, 3), in mm.

        Returns:
            Converted points in the same shape.
        """
        return self.experiment_from_gantry.inverse().apply(points)

    # -- inverse: where do I send the robot? ----------------------------

    def gantry_target_for(
        self,
        instrument: str,
        experiment_point: Sequence[float],
        reference_point: Optional[Sequence[float]] = None,
    ) -> np.ndarray:
        """Find the gantry position that puts an instrument on an experiment point.

        Warning:
            The result holds NaN for each axis that does not carry the instrument.
            Never send NaN to a move. `lab.place()` leaves those axes alone.

        Args:
            instrument: Instrument to position.
            experiment_point: Target in experiment coordinates, in mm.
            reference_point: Point in instrument coordinates to put on the target, in
                place of the instrument's own.

        Returns:
            Gantry X, Y, Z in mm.
        """
        target_gantry = self.experiment_to_gantry(
            np.asarray(experiment_point, dtype=float)
        )
        frame = self.frame_for(instrument)
        offset = (
            frame.mount.apply(np.asarray(reference_point, dtype=float))
            if reference_point is not None
            else frame.offset
        )
        target = target_gantry - offset
        target[~frame._carried_mask.astype(bool)] = np.nan
        return target

    def experiment_point_for(
        self,
        instrument: str,
        gantry_position: Sequence[float],
    ) -> np.ndarray:
        """Find the experiment point an instrument is measuring.

        This reverses `gantry_target_for()`.

        Args:
            instrument: Instrument name.
            gantry_position: Gantry X, Y, Z in mm.

        Returns:
            Experiment X, Y, Z in mm.
        """
        frame = self.frame_for(instrument)
        measured_gantry = frame.carried_position(gantry_position) + frame.offset
        return self.gantry_to_experiment(measured_gantry)

    def retarget(
        self,
        from_instrument: str,
        to_instrument: str,
        gantry_position: Sequence[float],
    ) -> np.ndarray:
        """Find the gantry position that puts a second instrument where the first is.

        Args:
            from_instrument: Instrument that is on the point now.
            to_instrument: Instrument to put there instead.
            gantry_position: Current gantry position in mm. Values after X, Y, Z are
                copied unchanged.

        Returns:
            Gantry position in mm, with NaN for X, Y or Z axes that do not carry the
            second instrument.
        """
        src, dst = self.frame_for(from_instrument), self.frame_for(to_instrument)
        out = np.asarray(gantry_position, dtype=float).copy()
        out[:3] = src.carried_position(out[:3]) + src.offset - dst.offset
        out[:3][~dst._carried_mask.astype(bool)] = np.nan
        return out

    def describe(self) -> Dict[str, Any]:
        """Summarise the registry for logging.

        Returns:
            Dict with `experiment_translation_mm`, `experiment_is_identity` and
            `instruments`, which holds each instrument's offset in mm.
        """
        return {
            "experiment_translation_mm": self.experiment_from_gantry.translation.tolist(),
            "experiment_is_identity": self.experiment_from_gantry.is_identity,
            "instruments": {
                name: frame.offset.tolist()
                for name, frame in sorted(self.instruments.items())
            },
        }


def orient_scan(
    scan: "SurfaceScan",
    *,
    instrument: str = "gocator",
    frames: FrameRegistry,
    gantry_start: Optional[Sequence[float]] = None,
    dtype: Any = np.float32,
    output: Optional[Union[str, Path]] = None,
) -> "SurfaceScan":
    """Place a Gocator surface scan in experiment coordinates.

    The sensor has no encoder, so its travel axis only says in what order rows
    were captured. This puts the first captured row at the position where the
    pass began and runs the rest in the direction that the gantry moved. It then
    applies the instrument offset and the experiment frame.

    The input scan is not changed.

    Args:
        scan: Scan from `GocatorScanner`, with its travel metadata.
        instrument: Instrument name in `frames`.
        frames: Registry with the mounts and the experiment frame.
        gantry_start: Gantry X, Y, Z where the pass began, in mm. Read from the
            scan's metadata if omitted.
        dtype: Type of the output arrays.
        output: File to write the result to. The suffix sets the format: `.csv`,
            `.las`, `.laz`, `.ply` or `.npz`.

    Returns:
        New scan with x, y and z stored for every cell. Invalid cells are kept as
        NaN.

    Raises:
        ValueError: If the starting position is unknown, if the travel axis does
            not carry the instrument, if the scan's mounting and the frame both
            rotate the data, or if the output suffix is unknown.
    """
    from .scanner.pointcloud import SensorMounting, SurfaceScan

    origin = {"X": 0, "Y": 1, "Z": 2}
    axis = scan.metadata.get("gantry_axis")
    travel_col = origin.get(axis)

    if gantry_start is None:
        full_start = scan.metadata.get("gantry_start")
        if full_start is not None:
            # The two static axes' real position, not just the travel axis
            # — see scan_with_gantry()'s metadata. Falls back below only for
            # scans made before this was recorded.
            gantry_start = list(full_start)
        else:
            start = scan.metadata.get("gantry_start_mm")
            if axis is None or start is None:
                raise ValueError(
                    "orient_scan() needs the gantry position where the pass "
                    "began; the scan's metadata has no 'gantry_start' (or, "
                    "for older scans, 'gantry_axis'/'gantry_start_mm' — only "
                    "scan_with_gantry() records these), so pass "
                    "gantry_start=[x, y, z] explicitly."
                )
            if travel_col is None:
                raise ValueError(
                    f"scan metadata names gantry axis {axis!r}, which is not "
                    "one of X/Y/Z — pass gantry_start explicitly."
                )
            # Static axes assumed 0 here, since only the travel axis's real
            # position was ever recorded for scans this old — pass
            # gantry_start explicitly for a scan where that assumption is
            # wrong (it very often is).
            gantry_start = [0.0, 0.0, 0.0]
            gantry_start[travel_col] = float(start)
    else:
        gantry_start = list(gantry_start)

    # The scan's points are already gantry-*oriented*: SurfaceScan applies
    # its own mounting rotation in to_points(). So this instrument frame
    # must supply the translation only — a rotation here as well would
    # apply the sensor's turn twice, silently.
    frame = frames.frame_for(instrument)
    if axis is not None and axis not in frame.carried_by:
        raise ValueError(
            f"the scan travelled along gantry {axis}, but frames.instruments."
            f"{instrument}.carried_by is {list(frame.carried_by)}; an axis that "
            "doesn't carry the sensor can't have moved it"
        )
    scan_rotated = not getattr(scan, "mounting", None) or not scan.mounting.is_identity
    frame_rotates = not np.allclose(frame.mount.matrix[:3, :3], np.eye(3), atol=_RIGID_TOL)
    if scan_rotated and frame_rotates:
        raise ValueError(
            f"the scan is already rotated into gantry orientation by its "
            f"own mounting, and frames.instruments.{instrument} also "
            "specifies a rotation ('axes'/'rotation_deg') — applying both "
            "would turn the data twice. Keep the axis map in one place: "
            f"gocator.mounting for the scan, and give "
            f"frames.instruments.{instrument} only a translation."
        )

    # Two flattenings: valid-only to find the anchor (same "first acquired"
    # semantics orient_scan() always used), full-grid (NaNs kept) to build
    # the returned scan without silently dropping cells.
    valid_points = scan.to_points(drop_invalid=True, dtype=np.float64)
    full_points = scan.to_points(drop_invalid=False, dtype=np.float64)

    if travel_col is not None and full_points.shape[0] > 0:
        end = scan.metadata.get("gantry_end_mm")
        start_for_sign = scan.metadata.get("gantry_start_mm")
        if end is not None and start_for_sign is not None:
            travel_sign = 1.0 if float(end) >= float(start_for_sign) else -1.0
        else:
            travel_sign = 1.0
            logger.warning(
                "orient_scan(): scan metadata has 'gantry_axis' but not "
                "both 'gantry_start_mm'/'gantry_end_mm', so the direction "
                "this pass actually traveled can't be determined — "
                "assuming positive. Geometry will be mirrored along %s "
                "if that assumption is wrong.", axis,
            )
        # anchor is the first-ACQUIRED point, i.e. from the valid-only
        # flattening (drop_invalid=True walks cells in acquisition order —
        # see the original note this replaced). Falls back to the full
        # grid's own first cell only if literally every cell is invalid,
        # since there's nothing else to anchor to then.
        if valid_points.shape[0] > 0:
            anchor = float(valid_points[0, travel_col])
        else:
            anchor = float(full_points[0, travel_col])
        # The mounting's sign on the travel axis must not leak into the
        # direction: sensor Y is acquisition order, so how far along the pass
        # a row sits is (Y - Y_first), and which way that points is the
        # gantry's start->end direction alone. The mount is a rigid rotation,
        # so a physical mount can force sensor Y -> -X (see mounting.py's
        # determinant argument); applying that -1 here as well would put a
        # forward pass *behind* its start point and a reverse pass beyond it.
        mount_sign = 1.0
        mounting = getattr(scan, "mounting", None)
        if mounting is not None and mounting.matrix[travel_col, 1] != 0:
            mount_sign = float(np.sign(mounting.matrix[travel_col, 1]))
        full_points[:, travel_col] = (
            float(gantry_start[travel_col])
            + travel_sign * mount_sign * (full_points[:, travel_col] - anchor)
        )
        # This axis is now fully resolved above — the flat offset below
        # must not add gantry_start[travel_col] a second time.
        gantry_start[travel_col] = 0.0

    offset = frame.offset + frame.carried_position(gantry_start)
    transformed = frames.experiment_from_gantry.apply(full_points + offset)

    rows, cols = scan.z_mm.shape
    grid = transformed.reshape(rows, cols, 3).astype(dtype, copy=False)
    oriented = SurfaceScan(
        x_mm=grid[:, :, 0],
        y_mm=grid[:, :, 1],
        z_mm=grid[:, :, 2],
        metadata=dict(scan.metadata),
        is_uniform=False,
        mounting=SensorMounting(),
    )

    if output is not None:
        output_path = Path(output)
        suffix = output_path.suffix.lower()
        writers = {
            ".csv": oriented.save_csv,
            ".las": oriented.save_las,
            ".laz": oriented.save_las,
            ".ply": oriented.save_ply,
            ".npz": lambda p: oriented.save_npz(p),
        }
        writer = writers.get(suffix)
        if writer is None:
            raise ValueError(
                f"orient_scan(): unknown output format {suffix!r} "
                f"(expected one of {sorted(writers)})"
            )
        writer(output_path)

    return oriented


def orient_gocator_profile(
    profile: "GocatorProfile",
    *,
    instrument: str = "gocator",
    frames: FrameRegistry,
    gantry_position: Optional[Sequence[float]] = None,
    dtype: Any = np.float64,
    output: Optional[Union[str, Path]] = None,
) -> np.ndarray:
    """Place a single Gocator profile in experiment coordinates.

    Args:
        profile: Profile from `GocatorScanner.scan_profile()`.
        instrument: Instrument name in `frames`.
        frames: Registry with the mounts and the experiment frame.
        gantry_position: Gantry X, Y, Z at capture, in mm. Read from
            `profile.metadata["gantry_position"]` if omitted.
        dtype: Type of the returned array.
        output: File to write, `.csv` or `.npz`.

    Returns:
        Valid points only, of shape (N, 3), in mm.

    Raises:
        ValueError: If the position is unknown, if the profile's mounting and the
            frame both rotate the data, or if the output suffix is unknown.
    """
    if gantry_position is None:
        stamped = profile.metadata.get("gantry_position")
        if stamped is None:
            raise ValueError(
                "orient_gocator_profile() needs the gantry position the "
                "profile was captured at. Pass gantry_position=[x, y, z], "
                "or stamp it into metadata at capture time — "
                "scan_profile(metadata={'gantry_position': gantry.get_status()"
                "['positions']})."
            )
        gantry_position = (
            [stamped[a] for a in ("X", "Y", "Z")]
            if isinstance(stamped, dict)
            else list(stamped)
        )

    frame = frames.frame_for(instrument)
    profile_rotated = not profile.mounting.is_identity
    frame_rotates = not np.allclose(frame.mount.matrix[:3, :3], np.eye(3), atol=_RIGID_TOL)
    if profile_rotated and frame_rotates:
        raise ValueError(
            f"the profile is already rotated into gantry orientation by its "
            f"own mounting, and frames.instruments.{instrument} also "
            "specifies a rotation — applying both would turn the data "
            f"twice. Keep the axis map in gocator.mounting only, and give "
            f"frames.instruments.{instrument} just a translation."
        )

    gantry_points = profile.to_points(drop_invalid=True, dtype=np.float64, frame="gantry")
    offset = frame.offset + frame.carried_position(gantry_position)
    experiment_points = frames.experiment_from_gantry.apply(gantry_points + offset)
    experiment_points = experiment_points.astype(dtype, copy=False)

    if output is not None:
        output_path = Path(output)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        suffix = output_path.suffix.lower()
        if suffix == ".csv":
            import csv

            with open(output_path, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["x_mm", "y_mm", "z_mm"])
                writer.writerows(experiment_points)
        elif suffix == ".npz":
            np.savez_compressed(
                output_path,
                points=experiment_points,
                metadata=np.array([repr(profile.metadata)], dtype=object),
            )
        else:
            raise ValueError(
                f"orient_gocator_profile(): unknown output format {suffix!r} "
                "(expected .csv or .npz)"
            )

    return experiment_points


__all__ = [
    "AffineTransform",
    "InstrumentFrame",
    "FrameRegistry",
    "orient_scan",
    "orient_gocator_profile",
]
