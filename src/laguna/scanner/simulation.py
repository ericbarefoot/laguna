"""Stand-in for the Gocator SDK, used in rehearsals.

Settings can be written and read back, and scans return data at once. The data
is a smooth synthetic ramp with a small gap, and says nothing about a real bed.
"""

from __future__ import annotations

import ctypes
import logging
from typing import Any, Dict, Optional

import numpy as np

from . import gosdk as _g

logger = logging.getLogger(__name__)

#: Shape of the synthetic surface. Small enough to keep a rehearsal quick,
#: large enough that downsampling and export paths behave realistically.
SIM_ROWS = 200
SIM_COLS = 400

#: Width of the synthetic profile — same order of magnitude as one row of
#: the synthetic surface, for the same "small but realistic" reason.
SIM_PROFILE_WIDTH = 400


class _SimGo:
    """Fake `libGoSdk`, with a method for each SDK function that matters.

    Any other SDK function succeeds and does nothing.
    """

    def __init__(self) -> None:
        self.travel_speed = 20.0
        self.frame_rate = 200.0
        self.frame_rate_limit_max = 443.127
        self.frame_rate_limit_min = 0.001
        self.fixed_length = 200.0
        self.length_limit_min, self.length_limit_max = 1.0, 5000.0
        self.scan_mode = _g.GO_MODE_SURFACE
        self.trigger_source = _g.GO_TRIGGER_TIME
        self.generation_type = _g.GO_SURFACE_GENERATION_TYPE_FIXED_LENGTH
        self.start_trigger = _g.GO_SURFACE_GENERATION_START_TRIGGER_SOFTWARE
        self.uniform_spacing = True
        self.x_subsampling = 1
        self.z_subsampling = 1
        self.spacing_interval = 0.124
        self.spacing_interval_type = 0
        self.active_area = {
            "x": -1000.0, "y": 0.0, "z": -10.0,
            "width": 2000.0, "length": 200.0, "height": 300.0,
        }
        self._grid = self._make_surface()
        self._profile = self._make_profile()

    @staticmethod
    def _make_surface() -> np.ndarray:
        """Build the synthetic surface.

        Returns:
            Raw 16-bit heights. A small patch holds the no-return value.
        """
        rows = np.linspace(-2000, 2000, SIM_ROWS, dtype=np.float64)
        cols = np.linspace(-1000, 1000, SIM_COLS, dtype=np.float64)
        grid = (rows[:, None] * 0.1 + cols[None, :] * 0.05).astype(np.int16)
        # A patch of no-return, so NaN handling is genuinely exercised.
        grid[10:20, 10:30] = -32768
        return grid

    @staticmethod
    def _make_profile() -> np.ndarray:
        """Build the synthetic profile.

        Returns:
            Raw 16-bit heights. A short stretch holds the no-return value.
        """
        cols = np.linspace(-1000, 1000, SIM_PROFILE_WIDTH, dtype=np.float64)
        profile = (cols * 0.05).astype(np.int16)
        profile[10:20] = -32768
        return profile

    # -- everything else answers plausibly ------------------------------

    def __getattr__(self, name: str):
        def stub(*args):
            return _g.kOK

        return stub

    # handles
    def GoSensor_Setup(self, sensor):
        return 1

    def GoSensor_Transform(self, sensor):
        return 1

    def GoSetup_SurfaceGeneration(self, setup):
        return 1

    # getters the subsystem reads back
    def GoTransform_Speed(self, t):
        return self.travel_speed

    def GoSetup_FrameRate(self, s):
        return self.frame_rate

    def GoSetup_FrameRateLimitMax(self, s):
        return self.frame_rate_limit_max

    def GoSetup_FrameRateLimitMin(self, s):
        return self.frame_rate_limit_min

    def GoSetup_ScanMode(self, s):
        return self.scan_mode

    def GoSetup_TriggerSource(self, s):
        return self.trigger_source

    def GoSurfaceGeneration_GenerationType(self, s):
        return self.generation_type

    def GoSurfaceGenerationFixedLength_StartTrigger(self, s):
        return self.start_trigger

    def GoSurfaceGenerationFixedLength_Length(self, s):
        return self.fixed_length

    def GoSurfaceGenerationFixedLength_LengthLimitMin(self, s):
        return self.length_limit_min

    def GoSurfaceGenerationFixedLength_LengthLimitMax(self, s):
        return self.length_limit_max

    def GoSetup_UniformSpacingEnabled(self, s):
        return _g.kTRUE if self.uniform_spacing else _g.kFALSE

    def GoSetup_SpacingInterval(self, s, role):
        return self.spacing_interval

    def GoSetup_SpacingIntervalLimitMin(self, s, role):
        return 0.123

    def GoSetup_SpacingIntervalLimitMax(self, s, role):
        return 1.1

    def GoSetup_SpacingIntervalSystemValue(self, s, role):
        return 0.261

    def GoSetup_SpacingIntervalType(self, s, role):
        return self.spacing_interval_type

    def GoSetup_SpacingIntervalUsed(self, s, role):
        return _g.kFALSE

    def GoSetup_XSubsampling(self, s, role):
        return self.x_subsampling

    def GoSetup_ZSubsampling(self, s, role):
        return self.z_subsampling

    def GoSetup_XSubsamplingOptionCount(self, s, role):
        return 3

    def GoSetup_ZSubsamplingOptionCount(self, s, role):
        return 4

    def GoSetup_XSubsamplingOptionAt(self, s, role, i):
        return [1, 2, 4][int(getattr(i, "value", i))]

    def GoSetup_ZSubsamplingOptionAt(self, s, role, i):
        return [1, 2, 4, 8][int(getattr(i, "value", i))]

    def GoSetup_XSubsamplingSystemValue(self, s, role):
        return 1

    def GoSetup_ZSubsamplingSystemValue(self, s, role):
        return 1

    def GoSetup_XSubsamplingUsed(self, s, role):
        return _g.kTRUE

    def GoSetup_ZSubsamplingUsed(self, s, role):
        return _g.kFALSE

    # setters that matter for readback
    def GoSetup_SetScanMode(self, s, mode):
        self.scan_mode = int(getattr(mode, "value", mode))
        return _g.kOK

    def GoSetup_SetTriggerSource(self, s, source):
        self.trigger_source = int(getattr(source, "value", source))
        return _g.kOK

    def GoSetup_SetFrameRate(self, s, rate):
        self.frame_rate = float(getattr(rate, "value", rate))
        return _g.kOK

    def GoTransform_SetSpeed(self, t, v):
        self.travel_speed = float(getattr(v, "value", v))
        return _g.kOK

    def GoSurfaceGenerationFixedLength_SetLength(self, s, v):
        self.fixed_length = float(getattr(v, "value", v))
        return _g.kOK

    def GoSetup_EnableUniformSpacing(self, s, v):
        self.uniform_spacing = bool(getattr(v, "value", v))
        return _g.kOK

    def GoSetup_SetXSubsampling(self, s, role, v):
        self.x_subsampling = int(getattr(v, "value", v))
        return _g.kOK

    def GoSetup_SetZSubsampling(self, s, role, v):
        self.z_subsampling = int(getattr(v, "value", v))
        return _g.kOK

    # active area
    def __getattribute__(self, name: str):
        if name.startswith("GoSetup_") and "ActiveArea" in name:
            return object.__getattribute__(self, "_active_area_accessor")(name)
        return object.__getattribute__(self, name)

    def _active_area_accessor(self, name: str):
        import re

        m = re.fullmatch(
            r"GoSetup_(Set)?ActiveArea(X|Y|Z|Width|Length|Height)(LimitMin|LimitMax)?", name
        )
        if not m:
            return lambda *a: _g.kOK
        setter, field, limit = m.group(1), m.group(2).lower(), m.group(3)
        area = object.__getattribute__(self, "active_area")
        if setter:
            def _set(setup, role, value):
                area[field] = float(getattr(value, "value", value))
                return _g.kOK

            return _set

        def _get(setup, role):
            if limit == "LimitMin":
                return -2000.0 if field in ("x", "y", "z") else 0.0
            if limit == "LimitMax":
                return 2000.0
            return area[field]

        return _get

    # data channel
    def GoSystem_ReceiveData(self, system, dataset_ptr, timeout):
        dataset_ptr._obj.value = 1
        return _g.kOK

    def GoDataSet_Count(self, dataset):
        return 1

    def GoDataSet_At(self, dataset, i):
        return 1

    def GoDataMsg_Type(self, msg):
        if self.scan_mode == _g.GO_MODE_PROFILE:
            return (
                _g.GO_DATA_MESSAGE_TYPE_UNIFORM_PROFILE
                if self.uniform_spacing
                else _g.GO_DATA_MESSAGE_TYPE_PROFILE_POINT_CLOUD
            )
        return _g.GO_DATA_MESSAGE_TYPE_UNIFORM_SURFACE

    # -- profile (GO_MODE_PROFILE) ---------------------------------------
    # Real GoSdk names (GoUniformProfileMsg/GoProfilePointCloudMsg) —
    # confirmed against the vendor SDK source 2026-08-13, see gosdk.py.

    def GoUniformProfileMsg_Width(self, msg):
        return SIM_PROFILE_WIDTH

    def GoUniformProfileMsg_Count(self, msg):
        return 1

    def GoUniformProfileMsg_XResolution(self, msg):
        return 124000

    def GoUniformProfileMsg_ZResolution(self, msg):
        return 24300

    def GoUniformProfileMsg_XOffset(self, msg):
        return -1000000

    def GoUniformProfileMsg_ZOffset(self, msg):
        return 0

    def GoUniformProfileMsg_At(self, msg, row):
        data = object.__getattribute__(self, "_profile")
        return ctypes.cast(
            (ctypes.c_int16 * len(data))(*data.tolist()),
            ctypes.POINTER(ctypes.c_int16),
        )

    def GoProfilePointCloudMsg_Width(self, msg):
        return SIM_PROFILE_WIDTH

    def GoProfilePointCloudMsg_Count(self, msg):
        return 1

    def GoProfilePointCloudMsg_XResolution(self, msg):
        return 124000

    def GoProfilePointCloudMsg_ZResolution(self, msg):
        return 24300

    def GoProfilePointCloudMsg_XOffset(self, msg):
        return -1000000

    def GoProfilePointCloudMsg_ZOffset(self, msg):
        return 0

    def GoProfilePointCloudMsg_At(self, msg, row):
        # kPoint16s{x, y} pairs — x is a synthetic index-derived lateral
        # count, y reuses the same synthetic Z ramp as the resampled path.
        z = object.__getattribute__(self, "_profile")
        n = len(z)
        flat = np.empty(n * 2, dtype=np.int16)
        flat[0::2] = np.arange(n, dtype=np.int16)
        flat[1::2] = z
        return ctypes.cast(
            (ctypes.c_int16 * len(flat))(*flat.tolist()),
            ctypes.POINTER(ctypes.c_int16),
        )

    def GoUniformSurfaceMsg_Length(self, msg):
        return SIM_ROWS

    def GoUniformSurfaceMsg_Width(self, msg):
        return SIM_COLS

    def GoUniformSurfaceMsg_XResolution(self, msg):
        return 124000

    def GoUniformSurfaceMsg_YResolution(self, msg):
        return 250000

    def GoUniformSurfaceMsg_ZResolution(self, msg):
        return 24300

    def GoUniformSurfaceMsg_XOffset(self, msg):
        return -1000000

    def GoUniformSurfaceMsg_YOffset(self, msg):
        return -100000

    def GoUniformSurfaceMsg_ZOffset(self, msg):
        return 0

    def GoUniformSurfaceMsg_RowAt(self, msg, row):
        grid = object.__getattribute__(self, "_grid")
        data = grid[int(getattr(row, "value", row))]
        return ctypes.cast(
            (ctypes.c_int16 * len(data))(*data.tolist()),
            ctypes.POINTER(ctypes.c_int16),
        )

    def GoDestroy(self, obj):
        return _g.kOK


class SimulatedGoSdkLib:
    """Drop-in replacement for `GoSdkLib` that needs no SDK or sensor.

    Attributes:
        lib_dir: The text `<simulated>`.
        go: The fake SDK functions.
    """

    def __init__(self, lib_dir: Optional[str] = None) -> None:
        """Create a simulated SDK.

        Args:
            lib_dir: Ignored. Present to match `GoSdkLib`.
        """
        self.lib_dir = "<simulated>"
        self.go = _SimGo()

    def call(self, name: str, *args) -> None:
        """Call a fake SDK function. Never reports an error.

        Args:
            name: SDK function name.
            *args (Any): Arguments for it.
        """
        getattr(self.go, name)(*args)

    def handle(self, name: str, *args) -> int:
        """Call a fake SDK function that returns a handle.

        Args:
            name: SDK function name.
            *args (Any): Arguments for it.

        Returns:
            A dummy handle.
        """
        return getattr(self.go, name)(*args)

    def parse_ip(self, ip: str) -> Any:
        """Return an empty address. The text is not checked.

        Args:
            ip: Ignored.

        Returns:
            An empty `kIpAddress`.
        """
        return _g.kIpAddress() if hasattr(_g, "kIpAddress") else ctypes.c_int(0)


__all__ = ["SimulatedGoSdkLib", "SIM_ROWS", "SIM_COLS"]
