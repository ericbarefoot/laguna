"""Single-line Gocator profiles and their conversion from SDK messages."""

from __future__ import annotations

import csv
import logging
from ctypes import c_void_p
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, Optional

import numpy as np

from .mounting import SensorMounting
from .pointcloud import INVALID_RANGE_16BIT, NM_TO_MM, UM_TO_MM, _scale

if TYPE_CHECKING:
    from .gosdk import GoSdkLib

logger = logging.getLogger(__name__)


@dataclass
class GocatorProfile:
    """One laser line: height against position across the line.

    Attributes:
        z_mm: Heights in mm. NaN where the laser had no return.
        x_mm: Positions along the laser line, in mm.
        metadata: Sensor settings and capture details.
        is_uniform: True if the sensor resampled to even spacing.
        mounting: How the sensor's axes map to the gantry's.
    """

    z_mm: np.ndarray
    x_mm: np.ndarray
    metadata: Dict[str, Any] = field(default_factory=dict)
    is_uniform: bool = True
    mounting: SensorMounting = field(default_factory=SensorMounting)

    @property
    def valid_count(self) -> int:
        """Number of samples with a laser return."""
        return int(np.count_nonzero(~np.isnan(self.z_mm)))

    def to_points(
        self,
        drop_invalid: bool = True,
        dtype: Any = np.float64,
        frame: str = "gantry",
    ) -> np.ndarray:
        """Return the profile as 3-D points. The coordinate along travel is 0.

        Args:
            drop_invalid: If True, leave out samples without a return.
            dtype: Type of the output array.
            frame: `"gantry"` to turn points to gantry axes, or `"sensor"`. No gantry
                position is added in either case.

        Returns:
            Array of shape (N, 3), in mm.

        Raises:
            ValueError: If `frame` is anything else.
        """
        if frame not in ("gantry", "sensor"):
            raise ValueError(f"frame must be 'gantry' or 'sensor', got {frame!r}")

        if drop_invalid:
            valid = ~np.isnan(self.z_mm)
            x, z = self.x_mm[valid], self.z_mm[valid]
        else:
            x, z = self.x_mm, self.z_mm

        sensor_points = np.zeros((z.size, 3), dtype=np.float64)
        sensor_points[:, 0] = x
        sensor_points[:, 2] = z

        if frame == "sensor" or self.mounting.is_identity:
            points = sensor_points
        else:
            points = self.mounting.apply_to_points(sensor_points)
        return points.astype(dtype, copy=False)

    def save_csv(
        self,
        path: str | Path,
        drop_invalid: bool = True,
        points: Optional[np.ndarray] = None,
    ) -> Path:
        """Write points to a CSV file, replacing any existing file.

        Args:
            path: File to write.
            drop_invalid: If True, leave out samples without a return.
            points: Points to write in place of the profile's own, such as the result
                of `orient_gocator_profile()`.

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

    def save_npz(self, path: str | Path) -> Path:
        """Write the whole profile to a compressed NumPy file.

        Use this to keep a profile that you want to load again.

        Args:
            path: File to write. Give it the `.npz` suffix; NumPy adds one if it is
                missing, and the returned path then does not match.

        Returns:
            `path`.
        """
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        metadata = dict(self.metadata)
        metadata.setdefault("mounting", self.mounting.to_dict())
        np.savez_compressed(
            path,
            z_mm=self.z_mm,
            x_mm=self.x_mm,
            is_uniform=self.is_uniform,
            metadata=np.array([repr(metadata)], dtype=object),
        )
        return path

    @classmethod
    def from_npz(cls, path: str | Path) -> "GocatorProfile":
        """Load a profile written by `save_npz()`.

        Warning:
            Loading uses pickle, which can run code. Only open files that you trust.

        Args:
            path: File to read.

        Returns:
            The profile.
        """
        import ast

        path = Path(path)
        with np.load(path, allow_pickle=True) as data:
            metadata = ast.literal_eval(str(data["metadata"][0]))
            mounting_dict = metadata.pop("mounting", None)
            return cls(
                z_mm=data["z_mm"],
                x_mm=data["x_mm"],
                metadata=metadata,
                is_uniform=bool(data["is_uniform"]),
                mounting=SensorMounting.from_config(mounting_dict),
            )


# ----------------------------------------------------------------------
# Message -> GocatorProfile conversion
# ----------------------------------------------------------------------


def uniform_profile_to_scan(
    lib: "GoSdkLib",
    msg: c_void_p,
    metadata: Optional[Dict[str, Any]] = None,
    mounting: Optional[SensorMounting] = None,
) -> GocatorProfile:
    """Convert an evenly spaced SDK profile message.

    The data is copied, so the message can be freed afterwards. Only the first
    profile in the message is used.

    Args:
        lib: Loaded SDK.
        msg: Handle of a uniform profile message.
        metadata: Extra metadata to store.
        mounting: How the sensor is mounted.

    Returns:
        The profile.
    """
    import ctypes

    go = lib.go
    width = int(go.GoUniformProfileMsg_Width(msg))
    x_res = int(go.GoUniformProfileMsg_XResolution(msg))
    z_res = int(go.GoUniformProfileMsg_ZResolution(msg))
    x_off = int(go.GoUniformProfileMsg_XOffset(msg))
    z_off = int(go.GoUniformProfileMsg_ZOffset(msg))

    # A message can in principle batch several profiles (multi-line/
    # multiplexed sensors); the 2690 emits one per exposure. Take the first
    # and log if that assumption doesn't hold, rather than silently
    # discarding the rest.
    count = int(go.GoUniformProfileMsg_Count(msg))
    if count != 1:
        logger.warning(
            "GoUniformProfileMsg reports %d profiles in one message; "
            "using only the first (index 0).",
            count,
        )

    row_ptr = go.GoUniformProfileMsg_At(msg, 0)
    if not row_ptr:
        raw = np.full(width, INVALID_RANGE_16BIT, dtype=np.int16)
    else:
        raw = np.ctypeslib.as_array(
            ctypes.cast(row_ptr, ctypes.POINTER(ctypes.c_int16)), shape=(width,)
        ).copy()  # copy immediately — buffer belongs to the message

    z_mm = _scale(raw, z_res, z_off)
    x_mm = x_off * UM_TO_MM + x_res * NM_TO_MM * np.arange(width, dtype=np.float64)

    meta: Dict[str, Any] = {
        "message_type": "uniform_profile",
        "width": width,
        "x_resolution_nm": x_res,
        "z_resolution_nm": z_res,
        "x_offset_um": x_off,
        "z_offset_um": z_off,
        "x_spacing_mm": x_res * NM_TO_MM,
    }
    if metadata:
        meta.update(metadata)

    return GocatorProfile(
        z_mm=z_mm, x_mm=x_mm, metadata=meta, is_uniform=True,
        mounting=mounting or SensorMounting(),
    )


def profile_point_cloud_to_scan(
    lib: "GoSdkLib",
    msg: c_void_p,
    metadata: Optional[Dict[str, Any]] = None,
    mounting: Optional[SensorMounting] = None,
) -> GocatorProfile:
    """Convert an SDK profile message that has a position for every point.

    The data is copied, so the message can be freed afterwards. Only the first
    profile in the message is used.

    Args:
        lib: Loaded SDK.
        msg: Handle of a profile point cloud message.
        metadata: Extra metadata to store.
        mounting: How the sensor is mounted.

    Returns:
        The profile.
    """
    import ctypes

    go = lib.go
    width = int(go.GoProfilePointCloudMsg_Width(msg))
    x_res = int(go.GoProfilePointCloudMsg_XResolution(msg))
    z_res = int(go.GoProfilePointCloudMsg_ZResolution(msg))
    x_off = int(go.GoProfilePointCloudMsg_XOffset(msg))
    z_off = int(go.GoProfilePointCloudMsg_ZOffset(msg))

    # See uniform_profile_to_scan()'s matching comment — same "batches
    # several profiles, 2690 emits one" caveat.
    count = int(go.GoProfilePointCloudMsg_Count(msg))
    if count != 1:
        logger.warning(
            "GoProfilePointCloudMsg reports %d profiles in one message; "
            "using only the first (index 0).",
            count,
        )

    row_ptr = go.GoProfilePointCloudMsg_At(msg, 0)
    if not row_ptr:
        raw_x = np.full(width, INVALID_RANGE_16BIT, dtype=np.int16)
        raw_y = np.full(width, INVALID_RANGE_16BIT, dtype=np.int16)
    else:
        # Each row entry is a kPoint16s {x, y} pair — two contiguous int16s
        # — so the row views cleanly as a (width, 2) int16 array, same
        # trick surface_point_cloud_to_scan() uses for kPoint3d16s rows.
        flat = np.ctypeslib.as_array(
            ctypes.cast(row_ptr, ctypes.POINTER(ctypes.c_int16)),
            shape=(width * 2,),
        ).reshape(width, 2).copy()  # copy immediately — buffer belongs to the message
        raw_x = flat[:, 0]
        raw_y = flat[:, 1]

    x_mm = _scale(raw_x, x_res, x_off)
    z_mm = _scale(raw_y, z_res, z_off)

    meta: Dict[str, Any] = {
        "message_type": "profile_point_cloud",
        "width": width,
        "x_resolution_nm": x_res,
        "z_resolution_nm": z_res,
        "x_offset_um": x_off,
        "z_offset_um": z_off,
    }
    if metadata:
        meta.update(metadata)

    return GocatorProfile(
        z_mm=z_mm, x_mm=x_mm, metadata=meta, is_uniform=False,
        mounting=mounting or SensorMounting(),
    )


__all__ = [
    "GocatorProfile",
    "uniform_profile_to_scan",
    "profile_point_cloud_to_scan",
]
