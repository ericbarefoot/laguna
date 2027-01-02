"""Gocator surface scans and their conversion from SDK messages.

The SDK sends heights as 16-bit integers with a resolution and an offset. A
raw value of -32768 means that the laser had no return. It becomes NaN here.

Sensor X runs across the laser line, Y along travel and Z is height. These are
not always the gantry's X, Y and Z; see `laguna.scanner.mounting`.
"""

from __future__ import annotations

import csv
import re
from ctypes import c_void_p
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, Optional

import numpy as np

from .mounting import SensorMounting

if TYPE_CHECKING:
    from .gosdk import GoSdkLib

NM_TO_MM = 1e-6
UM_TO_MM = 1e-3

#: Raw 16-bit sentinel for "no data" — see module docstring.
INVALID_RANGE_16BIT = -32768


@dataclass
class SurfaceScan:
    """A height map from the Gocator, in mm.

    Rows follow travel and columns follow the laser line.

    Attributes:
        z_mm: Heights, of shape (rows, columns). NaN where there was no return.
        x_mm: Positions across the laser. One value for each column if
            `is_uniform`, otherwise one for each cell.
        y_mm: Positions along travel. One value for each row if `is_uniform`,
            otherwise one for each cell.
        metadata: Sensor settings, gantry positions and run details.
        is_uniform: True if the sensor resampled to even spacing.
        mounting: How the sensor's axes map to the gantry's.
    """

    z_mm: np.ndarray
    x_mm: np.ndarray
    y_mm: np.ndarray
    metadata: Dict[str, Any] = field(default_factory=dict)
    is_uniform: bool = True
    mounting: SensorMounting = field(default_factory=SensorMounting)

    # ------------------------------------------------------------------
    # Gantry frame
    # ------------------------------------------------------------------

    @property
    def grid_axes(self) -> tuple:
        """Gantry axes along the rows and the columns, as a tuple of names."""
        return self.mounting.grid_axes()

    @property
    def gantry_travel_mm(self) -> np.ndarray:
        """Positions along travel, with the sign that the gantry uses."""
        return self.y_mm * self.mounting.signs[1] if self.mounting.signs[1] < 0 else self.y_mm

    @property
    def gantry_across_mm(self) -> np.ndarray:
        """Positions across the laser line, with the sign that the gantry uses."""
        return self.x_mm * self.mounting.signs[0] if self.mounting.signs[0] < 0 else self.x_mm

    @property
    def gantry_height_mm(self) -> np.ndarray:
        """Heights, with the sign that the gantry uses."""
        return self.z_mm * self.mounting.signs[2] if self.mounting.signs[2] < 0 else self.z_mm

    # ------------------------------------------------------------------
    # Derived views
    # ------------------------------------------------------------------

    @property
    def shape(self) -> tuple:
        """Grid size as (rows, columns)."""
        return tuple(self.z_mm.shape)

    @property
    def valid_count(self) -> int:
        """Number of cells with a laser return."""
        return int(np.count_nonzero(~np.isnan(self.z_mm)))

    def to_points(
        self,
        drop_invalid: bool = True,
        dtype: Any = np.float64,
        frame: str = "gantry",
    ) -> np.ndarray:
        """Flatten the scan to a list of points, in the order they were captured.

        Args:
            drop_invalid: If True, leave out cells without a return.
            dtype: Type of the output array.
            frame: `"gantry"` to turn points to gantry axes, or `"sensor"`. No gantry
                position is added in either case; use `orient_scan()` for that.

        Returns:
            Array of shape (N, 3), in mm.

        Raises:
            ValueError: If `frame` is anything else.
        """
        if frame not in ("gantry", "sensor"):
            raise ValueError(f"frame must be 'gantry' or 'sensor', got {frame!r}")

        # Which output column each sensor axis lands in, and its sign.
        if frame == "sensor" or self.mounting.is_identity:
            cols_for = (0, 1, 2)
            signs = (1.0, 1.0, 1.0)
        else:
            cols_for = self.mounting.axis_index
            signs = self.mounting.signs

        if not drop_invalid:
            if self.is_uniform:
                xx, yy = np.meshgrid(self.x_mm, self.y_mm)
            else:
                xx, yy = self.x_mm, self.y_mm
            components = (xx.ravel(), yy.ravel(), self.z_mm.ravel())
            points = np.empty((components[0].size, 3), dtype=dtype)
        else:
            valid = ~np.isnan(self.z_mm)
            rows, cols = np.nonzero(valid)
            if self.is_uniform:
                components = (self.x_mm[cols], self.y_mm[rows], self.z_mm[valid])
            else:
                components = (self.x_mm[valid], self.y_mm[valid], self.z_mm[valid])
            points = np.empty((rows.size, 3), dtype=dtype)

        for sensor_i, (out_col, sign) in enumerate(zip(cols_for, signs)):
            points[:, out_col] = components[sensor_i]
            if sign < 0:
                points[:, out_col] *= -1
        return points

    # ------------------------------------------------------------------
    # Export
    # ------------------------------------------------------------------

    def save_csv(
        self,
        path: str | Path,
        drop_invalid: bool = True,
        points: Optional[np.ndarray] = None,
    ) -> Path:
        """Write points to a CSV file, replacing any existing file.

        CSV is slow and large for a full scan. Prefer `save_las()` with a `.laz` path.

        Args:
            path: File to write.
            drop_invalid: If True, leave out cells without a return.
            points: Points to write in place of the scan's own.

        Returns:
            The file written.
        """
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if points is None:
            points = self.to_points(drop_invalid=drop_invalid)
        with open(path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["x_mm", "y_mm", "z_mm"])
            writer.writerows(points)
        return path

    def save_las(
        self,
        path: str | Path,
        compressed: Optional[bool] = None,
        scale_mm: float = 1e-4,
        points: Optional[np.ndarray] = None,
    ) -> Path:
        """Write valid points to a LAS or LAZ file, replacing any existing file.

        LAZ is compressed and is usually the smallest and fastest format. LAS has no
        field for the unit, so readers must be told that the values are in mm.

        Args:
            path: File to write.
            compressed: True for LAZ. Decided by the suffix if omitted.
            scale_mm: Step that coordinates are rounded to, in mm.
            points: Points to write in place of the scan's own.

        Returns:
            The file written.

        Raises:
            ImportError: If laspy is not installed. It comes with `laguna[scanner]`.
        """
        try:
            import laspy
        except ImportError as e:  # pragma: no cover - depends on env
            raise ImportError(
                "save_las() needs laspy, an optional dependency: "
                "pip install 'laguna[scanner]'  (or \"laspy[lazrs]\" for LAZ)"
            ) from e

        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if compressed is None:
            compressed = path.suffix.lower() == ".laz"
        if points is None:
            points = self.to_points(drop_invalid=True, dtype=np.float32)

        header = laspy.LasHeader(point_format=0, version="1.4")
        header.scales = np.array([scale_mm] * 3)
        # Offsets must make every scaled coordinate fit in int32. Flooring
        # the minimum keeps the stored integers small and positive-ish; an
        # empty cloud has no minimum, so fall back to the origin.
        if len(points):
            header.offsets = np.floor(points.min(axis=0)).astype(np.float64)
        else:
            header.offsets = np.zeros(3)
        # LAS caps this field at 32 bytes; laspy truncates (with a warning)
        # anything longer, so keep it short enough to survive intact.
        header.generating_software = "laguna.scanner; units=mm"

        las = laspy.LasData(header)
        las.x = points[:, 0]
        las.y = points[:, 1]
        las.z = points[:, 2]
        las.write(str(path), do_compress=compressed)
        return path

    def save_ply(
        self,
        path: str | Path,
        binary: bool = True,
        points: Optional[np.ndarray] = None,
    ) -> Path:
        """Write valid points to a PLY file, replacing any existing file.

        Args:
            path: File to write.
            binary: True for binary, False for text.
            points: Points to write in place of the scan's own.

        Returns:
            The file written.
        """
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if points is None:
            points = self.to_points(drop_invalid=True, dtype=np.float32)
        points = points.astype(np.float32, copy=False)

        fmt = "binary_little_endian 1.0" if binary else "ascii 1.0"
        header = (
            "ply\n"
            f"format {fmt}\n"
            f"comment generated by laguna.scanner (Gocator)\n"
            f"element vertex {len(points)}\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "end_header\n"
        )
        with open(path, "wb") as f:
            f.write(header.encode("ascii"))
            if binary:
                f.write(points.tobytes())
            else:
                for x, y, z in points:
                    f.write(f"{x} {y} {z}\n".encode("ascii"))
        return path

    def save_npz(self, path: str | Path) -> Path:
        """Write the whole scan to a compressed NumPy file.

        This is the only format that `from_npz()` can load again. Keep one for any
        scan that you may want to reprocess.

        Args:
            path: File to write. Give it the `.npz` suffix; NumPy adds one if it is
                missing, and the returned path then does not match.

        Returns:
            `path`.
        """
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        metadata = _plain(dict(self.metadata))
        metadata.setdefault("mounting", self.mounting.to_dict())
        metadata.setdefault("grid_axes", list(self.grid_axes))
        np.savez_compressed(
            path,
            z_mm=self.z_mm,
            x_mm=self.x_mm,
            y_mm=self.y_mm,
            is_uniform=self.is_uniform,
            metadata=np.array([repr(metadata)], dtype=object),
        )
        return path

    @classmethod
    def from_npz(cls, path: str | Path) -> "SurfaceScan":
        """Load a scan written by `save_npz()`.

        Warning:
            Loading uses pickle, which can run code. Only open files that you trust.

        Args:
            path: File to read.

        Returns:
            The scan.
        """
        import ast

        path = Path(path)
        with np.load(path, allow_pickle=True) as data:
            # Files written before save_npz() converted numpy scalars hold
            # reprs like ``np.float64(303.3)``, which literal_eval rejects.
            text = re.sub(r"np\.\w+\(([^()]*)\)", r"\1", str(data["metadata"][0]))
            metadata = ast.literal_eval(text)
            mounting_dict = metadata.pop("mounting", None)
            metadata.pop("grid_axes", None)  # derived from mounting, not stored state
            return cls(
                z_mm=data["z_mm"],
                x_mm=data["x_mm"],
                y_mm=data["y_mm"],
                metadata=metadata,
                is_uniform=bool(data["is_uniform"]),
                mounting=SensorMounting.from_config(mounting_dict),
            )

    def rescale_y(self, actual_speed_mm_s: float) -> "SurfaceScan":
        """Correct the travel axis for the speed the gantry really moved at.

        The sensor spaces rows by the travel speed it was told. If the real speed was
        different, the scan is stretched or squashed along travel. Use this on a scan
        straight from the sensor, before `orient_scan()`.

        Args:
            actual_speed_mm_s: Measured speed during the pass, in mm/s.

        Returns:
            New scan with corrected travel positions. The metadata records the change.

        Raises:
            ValueError: If either speed is missing or not positive.
        """
        configured = self.metadata.get("travel_speed_mm_s")
        if not configured or configured <= 0 or actual_speed_mm_s <= 0:
            raise ValueError(
                "rescale_y() needs a positive 'travel_speed_mm_s' in metadata "
                f"and a positive actual speed; got configured={configured!r}, "
                f"actual={actual_speed_mm_s!r}"
            )
        factor = actual_speed_mm_s / configured
        metadata = dict(self.metadata)
        metadata.update(
            {
                "travel_speed_mm_s": actual_speed_mm_s,
                "y_rescaled_from_mm_s": configured,
                "y_rescale_factor": factor,
            }
        )
        return SurfaceScan(
            z_mm=self.z_mm.copy(),
            x_mm=self.x_mm.copy(),
            y_mm=self.y_mm * factor,
            metadata=metadata,
            is_uniform=self.is_uniform,
            mounting=self.mounting,
        )


# ----------------------------------------------------------------------
# Message -> SurfaceScan conversion
# ----------------------------------------------------------------------


def _plain(value: Any) -> Any:
    """Convert NumPy values in metadata to plain Python ones.

    Args:
        value: Any nested value.

    Returns:
        The same structure without NumPy types.
    """
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return type(value)(_plain(v) for v in value)
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    return value


def _scale(raw: np.ndarray, resolution_nm: int, offset_um: int) -> np.ndarray:
    """Convert raw 16-bit values to mm.

    Args:
        raw: Raw values.
        resolution_nm: Size of one raw step, in nm.
        offset_um: Offset in µm.

    Returns:
        Values in mm, with NaN where there was no return.
    """
    out = raw.astype(np.float64)
    out[raw == INVALID_RANGE_16BIT] = np.nan
    return offset_um * UM_TO_MM + resolution_nm * NM_TO_MM * out


def uniform_surface_to_scan(
    lib: "GoSdkLib",
    msg: c_void_p,
    metadata: Optional[Dict[str, Any]] = None,
    mounting: Optional[SensorMounting] = None,
) -> SurfaceScan:
    """Convert an evenly spaced SDK surface message.

    The data is copied, so the message can be freed afterwards.

    Args:
        lib: Loaded SDK.
        msg: Handle of a uniform surface message.
        metadata: Extra metadata to store.
        mounting: How the sensor is mounted.

    Returns:
        The scan.
    """
    import ctypes

    go = lib.go
    rows = int(go.GoUniformSurfaceMsg_Length(msg))
    cols = int(go.GoUniformSurfaceMsg_Width(msg))

    x_res = int(go.GoUniformSurfaceMsg_XResolution(msg))
    y_res = int(go.GoUniformSurfaceMsg_YResolution(msg))
    z_res = int(go.GoUniformSurfaceMsg_ZResolution(msg))
    x_off = int(go.GoUniformSurfaceMsg_XOffset(msg))
    y_off = int(go.GoUniformSurfaceMsg_YOffset(msg))
    z_off = int(go.GoUniformSurfaceMsg_ZOffset(msg))

    raw = np.empty((rows, cols), dtype=np.int16)
    for row in range(rows):
        row_ptr = go.GoUniformSurfaceMsg_RowAt(msg, row)
        if not row_ptr:
            # Defensive: a NULL row would otherwise fault inside numpy. Treat
            # the whole row as "no data" rather than losing the scan.
            raw[row, :] = INVALID_RANGE_16BIT
            continue
        # Copy immediately — the buffer belongs to the message, which the
        # caller destroys via GoDestroy once the dataset is released.
        raw[row, :] = np.ctypeslib.as_array(
            ctypes.cast(row_ptr, ctypes.POINTER(ctypes.c_int16)), shape=(cols,)
        )

    z_mm = _scale(raw, z_res, z_off)
    x_mm = x_off * UM_TO_MM + x_res * NM_TO_MM * np.arange(cols, dtype=np.float64)
    y_mm = y_off * UM_TO_MM + y_res * NM_TO_MM * np.arange(rows, dtype=np.float64)

    meta: Dict[str, Any] = {
        "message_type": "uniform_surface",
        "rows": rows,
        "cols": cols,
        "x_resolution_nm": x_res,
        "y_resolution_nm": y_res,
        "z_resolution_nm": z_res,
        "x_offset_um": x_off,
        "y_offset_um": y_off,
        "z_offset_um": z_off,
        "x_spacing_mm": x_res * NM_TO_MM,
        "y_spacing_mm": y_res * NM_TO_MM,
    }
    if metadata:
        meta.update(metadata)

    return SurfaceScan(
        z_mm=z_mm, x_mm=x_mm, y_mm=y_mm, metadata=meta, is_uniform=True,
        mounting=mounting or SensorMounting(),
    )


def surface_point_cloud_to_scan(
    lib: "GoSdkLib",
    msg: c_void_p,
    metadata: Optional[Dict[str, Any]] = None,
    mounting: Optional[SensorMounting] = None,
) -> SurfaceScan:
    """Convert an SDK surface message that has a position for every point.

    The data is copied, so the message can be freed afterwards.

    Args:
        lib: Loaded SDK.
        msg: Handle of a surface point cloud message.
        metadata: Extra metadata to store.
        mounting: How the sensor is mounted.

    Returns:
        The scan.
    """
    import ctypes

    from .gosdk import kPoint3d16s

    go = lib.go
    rows = int(go.GoSurfacePointCloudMsg_Length(msg))
    cols = int(go.GoSurfacePointCloudMsg_Width(msg))

    x_res = int(go.GoSurfacePointCloudMsg_XResolution(msg))
    y_res = int(go.GoSurfacePointCloudMsg_YResolution(msg))
    z_res = int(go.GoSurfacePointCloudMsg_ZResolution(msg))
    x_off = int(go.GoSurfacePointCloudMsg_XOffset(msg))
    y_off = int(go.GoSurfacePointCloudMsg_YOffset(msg))
    z_off = int(go.GoSurfacePointCloudMsg_ZOffset(msg))

    raw_x = np.empty((rows, cols), dtype=np.int16)
    raw_y = np.empty((rows, cols), dtype=np.int16)
    raw_z = np.empty((rows, cols), dtype=np.int16)

    # kPoint3d16s is three contiguous int16s, so a row of them views cleanly
    # as an (cols, 3) int16 array.
    for row in range(rows):
        row_ptr = go.GoSurfacePointCloudMsg_RowAt(msg, row)
        if not row_ptr:
            raw_x[row, :] = raw_y[row, :] = raw_z[row, :] = INVALID_RANGE_16BIT
            continue
        flat = np.ctypeslib.as_array(
            ctypes.cast(row_ptr, ctypes.POINTER(ctypes.c_int16)), shape=(cols * 3,)
        ).reshape(cols, 3)
        raw_x[row, :] = flat[:, 0]
        raw_y[row, :] = flat[:, 1]
        raw_z[row, :] = flat[:, 2]

    z_mm = _scale(raw_z, z_res, z_off)
    x_mm = _scale(raw_x, x_res, x_off)
    y_mm = _scale(raw_y, y_res, y_off)

    meta: Dict[str, Any] = {
        "message_type": "surface_point_cloud",
        "rows": rows,
        "cols": cols,
        "x_resolution_nm": x_res,
        "y_resolution_nm": y_res,
        "z_resolution_nm": z_res,
        "x_offset_um": x_off,
        "y_offset_um": y_off,
        "z_offset_um": z_off,
    }
    if metadata:
        meta.update(metadata)

    return SurfaceScan(
        z_mm=z_mm, x_mm=x_mm, y_mm=y_mm, metadata=meta, is_uniform=False,
        mounting=mounting or SensorMounting(),
    )


# Keep kPoint3d16s importable from this module for callers that only touch
# the conversion layer.
__all__ = [
    "SurfaceScan",
    "SensorMounting",
    "uniform_surface_to_scan",
    "surface_point_cloud_to_scan",
    "INVALID_RANGE_16BIT",
]
