"""Tests for the Gocator 2690 scanner subsystem.

No hardware and no built GoSdk required: the ctypes layer is replaced with a
fake that records calls and serves synthetic surface messages. What's being
tested is laguna's *policy* — that the encoderless recipe is applied with the
right constants in the right order, that raw counts are scaled correctly, and
that the scan lifecycle cleans up after itself.

Hardware assumptions encoded here (a failure on real hardware means the
assumption is wrong, not the test):

  - Surface Y spacing comes from GoTransform travel speed (mm/s), not from any
    GoSetup accessor. Confirmed on hardware 2026-07-30; see
    archive/docs-pre-rework:docs/archive/gocator/GOCATOR_CONCEPTS.md §2c.
  - The encoderless recipe is TIME trigger + FIXED_LENGTH surface generation +
    SOFTWARE start trigger, with the trigger fired mid-move.
  - Surface resolutions are nanometres, offsets micrometres, grid values
    16-bit signed counts, and 0x8000 (-32768) means "no data".
  - GoTransform_SetSpeed writes to flash, so it must not be re-issued when the
    value is unchanged.
"""

from __future__ import annotations

import ctypes
import logging
import re
import time

import numpy as np
import pytest

from laguna.scanner import gosdk as g
from laguna.scanner.gocator import GocatorScanner, ScanNotPossibleError, UniformSpacingRequiredError
from laguna.scanner.mounting import SensorMounting
from laguna.scanner.pointcloud import SurfaceScan
from laguna.scanner.profile import GocatorProfile

# ---------------------------------------------------------------------------
# Fake GoSdk
# ---------------------------------------------------------------------------

_HANDLE = 0x1000  # any non-NULL pointer value


def _val(x):
    """Unwrap a ctypes scalar to its Python value (plain values pass through).

    The production code wraps arguments in ctypes scalars (c_int32, c_double,
    ...), which real ctypes would coerce at the FFI boundary; the fake has to
    do that unwrapping itself.
    """
    return x.value if hasattr(x, "value") else x


class FakeGo:
    """Stand-in for the libGoSdk CDLL object.

    Unknown attributes resolve to a recording stub returning kOK, so the
    subsystem can be exercised without enumerating every SDK symbol.
    """

    def __init__(self, owner: "FakeLib"):
        self._owner = owner
        # Sensor-side state the subsystem reads back.
        self.travel_speed = 0.0
        self.frame_rate = 0.0
        self.max_frame_rate_enabled = False
        self.trigger_source = -1
        self.scan_mode = -1
        self.generation_type = -1
        self.start_trigger = -1
        self.fixed_length = 0.0
        self.length_limit_min = 1.0
        self.length_limit_max = 5000.0
        # Mirrors the real 2690's live-queried ceiling (~443 Hz at stock
        # FOV/exposure), not the datasheet headline rate.
        self.frame_rate_limit_min = 0.001
        self.frame_rate_limit_max = 443.127
        # Active area (mm): origin + extents, plus per-field limits. Roughly
        # the 2690's full field of view, so shrinking it in tests is realistic.
        self.active_area = {
            "x": 0.0, "y": 0.0, "z": 500.0,
            "width": 2000.0, "length": 200.0, "height": 1550.0,
        }
        # Subsampling: the divider options this "sensor" offers, matching the
        # real 2690 read on 2026-08-02 (X: 1/2/4, Z: 1/2/4/8).
        self.x_subsampling = 1
        self.z_subsampling = 1
        self.x_subsampling_options = [1, 2, 4]
        self.z_subsampling_options = [1, 2, 4, 8]
        self.uniform_spacing_enabled = True
        self.spacing_interval = 0.124
        self.spacing_interval_type = g.GO_SPACING_INTERVAL_TYPE_MAX_RES
        self.spacing_interval_limits = (0.123, 1.1)
        # filter name -> [enabled, window_mm]; limits mirror the real unit's.
        self.filters = {
            f"{a}{k}": [False, 5.0]
            for a in ("X", "Y")
            for k in ("Smoothing", "Median", "Decimation", "GapFilling")
        }
        self.filter_window_limits = (0.261, 2001.087)
        self.active_area_limits = {
            "x": (-1000.0, 1000.0), "y": (-1000.0, 1000.0), "z": (0.0, 2000.0),
            "width": (1.0, 2000.0), "length": (1.0, 5000.0), "height": (1.0, 1550.0),
        }
        #: Datasets to serve from GoSystem_ReceiveData, one per call.
        self.datasets: list = []
        self._dataset_index = 0

    # -- recording ------------------------------------------------------

    def _record(self, name, args):
        self._owner.calls.append((name, args))

    # -- uniform spacing / subsampling / spacing interval / filters --------

    def GoSetup_EnableUniformSpacing(self, setup, enabled):
        self._record("GoSetup_EnableUniformSpacing", (setup, enabled))
        self.uniform_spacing_enabled = bool(_val(enabled))
        return g.kOK

    def GoSetup_UniformSpacingEnabled(self, setup):
        return g.kTRUE if self.uniform_spacing_enabled else g.kFALSE

    def GoSetup_SetXSubsampling(self, setup, role, value):
        self._record("GoSetup_SetXSubsampling", (setup, role, value))
        self.x_subsampling = int(_val(value))
        return g.kOK

    def GoSetup_SetZSubsampling(self, setup, role, value):
        self._record("GoSetup_SetZSubsampling", (setup, role, value))
        self.z_subsampling = int(_val(value))
        return g.kOK

    def GoSetup_XSubsampling(self, setup, role):
        return self.x_subsampling

    def GoSetup_ZSubsampling(self, setup, role):
        return self.z_subsampling

    def GoSetup_XSubsamplingOptionCount(self, setup, role):
        return len(self.x_subsampling_options)

    def GoSetup_ZSubsamplingOptionCount(self, setup, role):
        return len(self.z_subsampling_options)

    def GoSetup_XSubsamplingOptionAt(self, setup, role, index):
        return self.x_subsampling_options[int(_val(index))]

    def GoSetup_ZSubsamplingOptionAt(self, setup, role, index):
        return self.z_subsampling_options[int(_val(index))]

    def GoSetup_XSubsamplingSystemValue(self, setup, role):
        return 1

    def GoSetup_ZSubsamplingSystemValue(self, setup, role):
        return 1

    def GoSetup_SetSpacingInterval(self, setup, role, value):
        self._record("GoSetup_SetSpacingInterval", (setup, role, value))
        self.spacing_interval = float(_val(value))
        return g.kOK

    def GoSetup_SpacingInterval(self, setup, role):
        return self.spacing_interval

    def GoSetup_SetSpacingIntervalType(self, setup, role, value):
        self._record("GoSetup_SetSpacingIntervalType", (setup, role, value))
        self.spacing_interval_type = int(_val(value))
        return g.kOK

    def GoSetup_SpacingIntervalType(self, setup, role):
        return self.spacing_interval_type

    def GoSetup_SpacingIntervalLimitMin(self, setup, role):
        return self.spacing_interval_limits[0]

    def GoSetup_SpacingIntervalLimitMax(self, setup, role):
        return self.spacing_interval_limits[1]

    def GoSetup_SpacingIntervalSystemValue(self, setup, role):
        return 0.261

    def GoSetup_SpacingIntervalUsed(self, setup, role):
        return g.kFALSE

    def __getattr__(self, name):
        # Only reached for names not defined below.
        active_area = self._active_area_accessor(name)
        if active_area is not None:
            return active_area

        filt = self._filter_accessor(name)
        if filt is not None:
            return filt

        def stub(*args):
            self._record(name, args)
            return g.kOK

        return stub

    def _filter_accessor(self, name):
        """Serve the 56 GoSetup_*<filter>* entry points from a dict.

        Crucially, ``*Used`` tracks uniform spacing — that is the real
        sensor's behaviour (measured 2026-08-02: every Used flag flips 0 -> 1
        with uniform spacing), and it's what the scanner's guard relies on.
        Note these take NO GoRole, unlike subsampling/active area.
        """
        m = re.fullmatch(
            r"GoSetup_(Enable|Set)?(X|Y)(Smoothing|Median|Decimation|GapFilling)"
            r"(Enabled|Used|Window|WindowLimitMin|WindowLimitMax)?",
            name,
        )
        if not m:
            return None
        verb, axis, kind, prop = m.groups()
        key = f"{axis}{kind}"

        if verb == "Enable" and prop is None:
            def enable(setup, enabled):
                self._record(name, (setup, enabled))
                self.filters[key][0] = bool(_val(enabled))
                return g.kOK

            return enable

        if verb == "Set" and prop == "Window":
            def set_window(setup, window):
                self._record(name, (setup, window))
                self.filters[key][1] = float(_val(window))
                return g.kOK

            return set_window

        if verb is not None:
            return None

        def getter(setup):
            if prop == "Enabled":
                return g.kTRUE if self.filters[key][0] else g.kFALSE
            if prop == "Used":
                return g.kTRUE if self.uniform_spacing_enabled else g.kFALSE
            if prop == "Window":
                return self.filters[key][1]
            if prop == "WindowLimitMin":
                return self.filter_window_limits[0]
            if prop == "WindowLimitMax":
                return self.filter_window_limits[1]
            return None

        return getter if prop else None

    def _active_area_accessor(self, name):
        """Serve the 24 GoSetup_*ActiveArea* entry points from a dict.

        Six fields x {set, get, limit min, limit max} is a lot of near-identical
        stubs; matching the name keeps the fake honest about the real SDK's
        shape (every one takes a GoRole and works in mm) without the bulk.
        """
        m = re.fullmatch(
            r"GoSetup_(Set)?ActiveArea(X|Y|Z|Width|Length|Height)(LimitMin|LimitMax)?",
            name,
        )
        if not m:
            return None
        is_setter, field, limit = m.group(1), m.group(2).lower(), m.group(3)

        if is_setter:
            if limit:  # no such thing as a settable limit
                return None

            def setter(setup, role, value):
                self._record(name, (setup, role, value))
                self.active_area[field] = float(_val(value))
                return g.kOK

            return setter

        def getter(setup, role):
            if limit == "LimitMin":
                return self.active_area_limits[field][0]
            if limit == "LimitMax":
                return self.active_area_limits[field][1]
            return self.active_area[field]

        return getter

    # -- handle accessors ------------------------------------------------

    def GoSensor_Setup(self, sensor):
        self._record("GoSensor_Setup", (sensor,))
        return _HANDLE

    def GoSensor_Transform(self, sensor):
        self._record("GoSensor_Transform", (sensor,))
        return _HANDLE

    def GoSetup_SurfaceGeneration(self, setup):
        self._record("GoSetup_SurfaceGeneration", (setup,))
        return _HANDLE

    # -- setters ---------------------------------------------------------

    def GoSetup_SetScanMode(self, setup, mode):
        self._record("GoSetup_SetScanMode", (setup, mode))
        self.scan_mode = int(_val(mode))
        return g.kOK

    def GoSetup_SetTriggerSource(self, setup, source):
        self._record("GoSetup_SetTriggerSource", (setup, source))
        self.trigger_source = int(_val(source))
        return g.kOK

    def GoSetup_SetFrameRate(self, setup, rate):
        self._record("GoSetup_SetFrameRate", (setup, rate))
        self.frame_rate = float(_val(rate))
        return g.kOK

    def GoSetup_EnableMaxFrameRate(self, setup, enabled):
        self._record("GoSetup_EnableMaxFrameRate", (setup, enabled))
        self.max_frame_rate_enabled = bool(_val(enabled))
        if self.max_frame_rate_enabled:
            # Mirrors real hardware: enabling max-frame-rate mode snaps the
            # sensor's actual rate to its current ceiling.
            self.frame_rate = self.frame_rate_limit_max
        return g.kOK

    def GoTransform_SetSpeed(self, transform, value):
        self._record("GoTransform_SetSpeed", (transform, value))
        self.travel_speed = float(_val(value))
        return g.kOK

    def GoSurfaceGenerationFixedLength_SetLength(self, surface, length):
        self._record("GoSurfaceGenerationFixedLength_SetLength", (surface, length))
        self.fixed_length = float(_val(length))
        return g.kOK

    def GoSurfaceGeneration_SetGenerationType(self, surface, gen_type):
        self._record("GoSurfaceGeneration_SetGenerationType", (surface, gen_type))
        self.generation_type = int(_val(gen_type))
        return g.kOK

    def GoSurfaceGenerationFixedLength_SetStartTrigger(self, surface, trigger):
        self._record(
            "GoSurfaceGenerationFixedLength_SetStartTrigger", (surface, trigger)
        )
        self.start_trigger = int(_val(trigger))
        return g.kOK

    # -- getters ---------------------------------------------------------

    def GoTransform_YAngle(self, transform, role):
        return 2.0

    def GoTransform_X(self, transform, role):
        return 10.0

    def GoTransform_Z(self, transform, role):
        return -20.0

    def GoTransform_Speed(self, transform):
        return self.travel_speed

    def GoSetup_FrameRate(self, setup):
        return self.frame_rate

    def GoSetup_TriggerSource(self, setup):
        return self.trigger_source

    def GoSetup_ScanMode(self, setup):
        return self.scan_mode

    def GoSurfaceGenerationFixedLength_LengthLimitMin(self, surface):
        return self.length_limit_min

    def GoSurfaceGenerationFixedLength_LengthLimitMax(self, surface):
        return self.length_limit_max

    def GoSetup_FrameRateLimitMin(self, setup):
        return self.frame_rate_limit_min

    def GoSetup_FrameRateLimitMax(self, setup):
        return self.frame_rate_limit_max

    def GoSetup_MaxFrameRateEnabled(self, setup):
        return self.max_frame_rate_enabled

    def GoSurfaceGeneration_GenerationType(self, surface):
        return self.generation_type

    def GoSurfaceGenerationFixedLength_StartTrigger(self, surface):
        return self.start_trigger

    def GoSurfaceGenerationFixedLength_Length(self, surface):
        return self.fixed_length

    # -- data channel ----------------------------------------------------

    def GoSystem_ReceiveData(self, system, dataset_ptr, timeout):
        self._record("GoSystem_ReceiveData", (system, timeout))
        if self._dataset_index >= len(self.datasets):
            # The real SDK blocks for the requested timeout before reporting
            # one; emulate that (capped) so the retry loop doesn't busy-spin.
            time.sleep(min(_val(timeout) / 1_000_000.0, 0.25))
            return g.kERROR_TIMEOUT
        current = self.datasets[self._dataset_index]
        self._dataset_index += 1
        self._owner.current_dataset = current
        # Hand back a non-NULL "handle"; the fake ignores its value.
        dataset_ptr._obj.value = _HANDLE
        return g.kOK

    def GoDataSet_Count(self, dataset):
        return len(self._owner.current_dataset)

    def GoDataSet_At(self, dataset, index):
        # Encode the message index in the returned pointer so message
        # accessors can find their own data.
        return _HANDLE + int(_val(index))

    def GoDataMsg_Type(self, msg):
        return self._owner._msg(msg)["type"]

    def GoDestroy(self, obj):
        self._record("GoDestroy", (obj,))
        return g.kOK

    # -- stamp -----------------------------------------------------------

    def GoStampMsg_Count(self, msg):
        return 1

    def GoStampMsg_At(self, msg, index):
        stamp = g.GoStamp()
        stamp.frameIndex = 7
        stamp.timestamp = 1024
        stamp.ptpTime = 123456
        return ctypes.pointer(stamp)

    # -- uniform surface -------------------------------------------------

    def GoUniformSurfaceMsg_Length(self, msg):
        return self._owner._msg(msg)["rows"]

    def GoUniformSurfaceMsg_Width(self, msg):
        return self._owner._msg(msg)["cols"]

    def GoUniformSurfaceMsg_XResolution(self, msg):
        return self._owner._msg(msg)["x_res"]

    def GoUniformSurfaceMsg_YResolution(self, msg):
        return self._owner._msg(msg)["y_res"]

    def GoUniformSurfaceMsg_ZResolution(self, msg):
        return self._owner._msg(msg)["z_res"]

    def GoUniformSurfaceMsg_XOffset(self, msg):
        return self._owner._msg(msg)["x_off"]

    def GoUniformSurfaceMsg_YOffset(self, msg):
        return self._owner._msg(msg)["y_off"]

    def GoUniformSurfaceMsg_ZOffset(self, msg):
        return self._owner._msg(msg)["z_off"]

    def GoUniformSurfaceMsg_RowAt(self, msg, row):
        data = self._owner._msg(msg)["data"]
        buf = (ctypes.c_int16 * data.shape[1])(*data[int(_val(row))].tolist())
        # Keep a reference so the buffer outlives this call.
        self._owner._buffers.append(buf)
        return ctypes.cast(buf, ctypes.POINTER(ctypes.c_int16))

    # -- resampled profile (GO_DATA_MESSAGE_TYPE_UNIFORM_PROFILE) --------
    # Real GoSdk names confirmed against the vendor SDK source
    # (Gocator/GoSdk/GoSdk/Messages/GoDataTypes.c) 2026-08-13 —
    # GoUniformProfileMsg/GoProfilePointCloudMsg, not the deprecated
    # GoResampledProfileMsg/GoProfileMsg aliases first guessed here.

    def GoUniformProfileMsg_Width(self, msg):
        return self._owner._msg(msg)["width"]

    def GoUniformProfileMsg_Count(self, msg):
        return self._owner._msg(msg).get("count", 1)

    def GoUniformProfileMsg_XResolution(self, msg):
        return self._owner._msg(msg)["x_res"]

    def GoUniformProfileMsg_ZResolution(self, msg):
        return self._owner._msg(msg)["z_res"]

    def GoUniformProfileMsg_XOffset(self, msg):
        return self._owner._msg(msg)["x_off"]

    def GoUniformProfileMsg_ZOffset(self, msg):
        return self._owner._msg(msg)["z_off"]

    def GoUniformProfileMsg_At(self, msg, row):
        data = self._owner._msg(msg)["data"]
        buf = (ctypes.c_int16 * len(data))(*data.tolist())
        self._owner._buffers.append(buf)
        return ctypes.cast(buf, ctypes.POINTER(ctypes.c_int16))

    # -- raw profile point cloud (GO_DATA_MESSAGE_TYPE_PROFILE_POINT_CLOUD)

    def GoProfilePointCloudMsg_Width(self, msg):
        return self._owner._msg(msg)["width"]

    def GoProfilePointCloudMsg_Count(self, msg):
        return self._owner._msg(msg).get("count", 1)

    def GoProfilePointCloudMsg_XResolution(self, msg):
        return self._owner._msg(msg)["x_res"]

    def GoProfilePointCloudMsg_ZResolution(self, msg):
        return self._owner._msg(msg)["z_res"]

    def GoProfilePointCloudMsg_XOffset(self, msg):
        return self._owner._msg(msg)["x_off"]

    def GoProfilePointCloudMsg_ZOffset(self, msg):
        return self._owner._msg(msg)["z_off"]

    def GoProfilePointCloudMsg_At(self, msg, row):
        # kPoint16s{x, y} pairs, flattened: [x0, y0, x1, y1, ...].
        points = self._owner._msg(msg)["points"]
        flat = points.reshape(-1)
        buf = (ctypes.c_int16 * len(flat))(*flat.tolist())
        self._owner._buffers.append(buf)
        return ctypes.cast(buf, ctypes.POINTER(ctypes.c_int16))


class FakeLib:
    """Stand-in for laguna.scanner.gosdk.GoSdkLib."""

    def __init__(self):
        self.calls: list = []
        self.go = FakeGo(self)
        self.kapi = None
        self.lib_dir = "/fake/lib"
        self.current_dataset: list = []
        self._buffers: list = []

    def _msg(self, msg):
        """Resolve a fake message 'pointer' back to its dict."""
        value = int(_val(msg))
        return self.current_dataset[value - _HANDLE]

    # Mirror GoSdkLib's helper API.

    def check(self, name, status):
        if status == g.kOK:
            return status
        if status == g.kERROR_TIMEOUT:
            raise g.GoSdkTimeout(name, status)
        raise g.GoSdkError(name, status)

    def call(self, name, *args):
        fn = getattr(self.go, name)
        return self.check(name, fn(*args))

    def handle(self, name, *args):
        result = getattr(self.go, name)(*args)
        if not result:
            raise g.GoSdkError(name, g.kERROR)
        return ctypes.c_void_p(result)

    def parse_ip(self, ip):
        return g.kIpAddress()

    def call_names(self):
        return [name for name, _ in self.calls]


def make_surface_msg(rows=3, cols=4, z_res=1000, z_off=0, y_res=50_000, x_res=125_000):
    """Build a synthetic UNIFORM_SURFACE message dict.

    Raw counts ascend 0,1,2,... so scaled values are trivially predictable.
    """
    data = np.arange(rows * cols, dtype=np.int16).reshape(rows, cols)
    return {
        "type": g.GO_DATA_MESSAGE_TYPE_UNIFORM_SURFACE,
        "rows": rows,
        "cols": cols,
        "x_res": x_res,
        "y_res": y_res,
        "z_res": z_res,
        "x_off": 0,
        "y_off": 0,
        "z_off": z_off,
        "data": data,
    }


def make_stamp_msg():
    return {"type": g.GO_DATA_MESSAGE_TYPE_STAMP}


def make_uniform_profile_msg(width=6, z_res=1000, z_off=0, x_res=125_000):
    """Build a synthetic UNIFORM_PROFILE message dict.

    Raw counts ascend 0,1,2,... so scaled values are trivially predictable.
    """
    data = np.arange(width, dtype=np.int16)
    return {
        "type": g.GO_DATA_MESSAGE_TYPE_UNIFORM_PROFILE,
        "width": width,
        "x_res": x_res,
        "z_res": z_res,
        "x_off": 0,
        "z_off": z_off,
        "data": data,
    }


def make_profile_point_cloud_msg(n=6, z_res=1000, z_off=0, x_res=125_000):
    """Build a synthetic PROFILE_POINT_CLOUD message dict.

    Each point is a raw (x, y) pair — x ascends 0,1,2,..., y (height)
    ascends 10,11,12,... so the two axes are distinguishable in assertions.
    """
    points = np.stack(
        [np.arange(n, dtype=np.int16), np.arange(10, 10 + n, dtype=np.int16)],
        axis=1,
    )
    return {
        "type": g.GO_DATA_MESSAGE_TYPE_PROFILE_POINT_CLOUD,
        "width": n,
        "x_res": x_res,
        "z_res": z_res,
        "x_off": 0,
        "z_off": z_off,
        "points": points,
    }


@pytest.fixture
def scanner(monkeypatch):
    """A connected GocatorScanner backed by FakeLib."""
    fake = FakeLib()
    monkeypatch.setattr(
        "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
    )
    s = GocatorScanner(
        {
            "ip": "192.168.1.10",
            "travel_speed_mm_s": 20.0,
            "frame_rate_hz": 400.0,
            "fixed_length_mm": 200.0,
            "output_dir": "/tmp/laguna_test_scans",
        }
    )
    assert s.connect() is True
    s._fake = fake  # test convenience
    return s


# ---------------------------------------------------------------------------
# Connection lifecycle
# ---------------------------------------------------------------------------


class TestConnect:
    def test_connect_constructs_and_finds_sensor_by_ip(self, scanner):
        """connect() builds the SDK objects and resolves the sensor by IP."""
        names = scanner._fake.call_names()
        assert "GoSdk_Construct" in names
        assert "GoSystem_Construct" in names
        assert "GoSystem_FindSensorByIpAddress" in names
        assert "GoSensor_Connect" in names
        # FindSensorByIpAddress must precede Connect.
        assert names.index("GoSystem_FindSensorByIpAddress") < names.index(
            "GoSensor_Connect"
        )
        assert scanner.get_status()["is_connected"] is True

    def test_connect_is_idempotent(self, scanner):
        """A second connect() is a no-op, not a second construction."""
        before = len(scanner._fake.calls)
        assert scanner.connect() is True
        assert len(scanner._fake.calls) == before

    def test_missing_sdk_returns_false_not_raises(self, monkeypatch):
        """A missing SDK must not break lab.connect_all()."""

        def boom(lib_dir=None):
            raise FileNotFoundError("no libGoSdk.so")

        monkeypatch.setattr("laguna.scanner.gocator.GoSdkLib", boom)
        s = GocatorScanner({"ip": "192.168.1.10"})
        assert s.connect() is False
        assert s.get_status()["is_connected"] is False

    def test_sdk_error_on_connect_returns_false(self, monkeypatch):
        """An unreachable sensor surfaces as False, not an exception."""
        fake = FakeLib()

        def fail_connect(sensor):
            raise g.GoSdkError("GoSensor_Connect", -1)

        fake.go.GoSensor_Connect = fail_connect
        monkeypatch.setattr(
            "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
        )
        s = GocatorScanner({"ip": "192.168.1.10"})
        assert s.connect() is False

    def test_disconnect_destroys_handles(self, scanner):
        scanner.disconnect()
        assert scanner.get_status()["is_connected"] is False
        assert "GoSensor_Disconnect" in scanner._fake.call_names()

    def test_operations_require_connection(self):
        s = GocatorScanner({"ip": "192.168.1.10"})
        with pytest.raises(RuntimeError, match="not connected"):
            s.configure()


# ---------------------------------------------------------------------------
# The encoderless recipe
# ---------------------------------------------------------------------------


class TestConfigure:
    def test_applies_surface_mode_and_time_trigger(self, scanner):
        """Surface mode + TIME trigger — the encoderless acquisition path."""
        scanner.configure()
        assert scanner._fake.go.scan_mode == g.GO_MODE_SURFACE
        assert scanner._fake.go.trigger_source == g.GO_TRIGGER_TIME

    def test_applies_fixed_length_software_start_trigger(self, scanner):
        """FIXED_LENGTH generation with a SOFTWARE start trigger, not CONTINUOUS."""
        scanner.configure()
        calls = dict(
            (name, args)
            for name, args in scanner._fake.calls
            if name.startswith("GoSurfaceGeneration")
        )
        gen_type = _val(calls["GoSurfaceGeneration_SetGenerationType"][1])
        start_trigger = _val(calls["GoSurfaceGenerationFixedLength_SetStartTrigger"][1])
        assert gen_type == g.GO_SURFACE_GENERATION_TYPE_FIXED_LENGTH
        assert start_trigger == g.GO_SURFACE_GENERATION_START_TRIGGER_SOFTWARE

    def test_travel_speed_goes_to_gotransform(self, scanner):
        """Y scaling comes from GoTransform travel speed, in mm/s."""
        scanner.configure(travel_speed_mm_s=12.5)
        assert scanner._fake.go.travel_speed == pytest.approx(12.5)

    def test_travel_speed_not_rewritten_when_unchanged(self, scanner):
        """GoTransform_SetSpeed writes flash — don't re-issue it needlessly."""
        scanner.configure(travel_speed_mm_s=20.0)
        first = scanner._fake.call_names().count("GoTransform_SetSpeed")
        scanner.configure(travel_speed_mm_s=20.0)
        second = scanner._fake.call_names().count("GoTransform_SetSpeed")
        assert first == 1
        assert second == 1, "unchanged speed must not trigger a second flash write"

    def test_frame_rate_disables_max_rate_first(self, scanner):
        """A specific frame rate requires leaving max-frame-rate mode."""
        scanner.configure(frame_rate_hz=300.0)
        names = scanner._fake.call_names()
        assert names.index("GoSetup_EnableMaxFrameRate") < names.index(
            "GoSetup_SetFrameRate"
        )
        assert scanner._fake.go.frame_rate == pytest.approx(300.0)

    def test_frame_rate_above_sensor_limit_rejected(self, scanner):
        """The real ceiling is FOV/exposure-dependent (~443 Hz here), not the
        datasheet's headline 10 kHz — reject before the scan, not during."""
        with pytest.raises(ValueError, match="outside the sensor's current supported"):
            scanner.configure(frame_rate_hz=5000.0)

    def test_frame_rate_rechecked_after_flush(self, scanner):
        """The ceiling is dynamic: observed on hardware dropping by half once
        max-frame-rate mode was disabled. A rate that passed the pre-write
        check must still be caught if the post-flush ceiling moved below it,
        because an unachievable rate silently corrupts Y spacing."""
        fake = scanner._fake.go
        original_flush = fake.GoSensor_Flush

        def flush_and_drop_ceiling(sensor):
            fake.frame_rate_limit_max = 221.563   # ceiling halves post-flush
            return original_flush(sensor)

        fake.GoSensor_Flush = flush_and_drop_ceiling
        with pytest.raises(ValueError, match="cannot deliver that rate|maximum frame rate"):
            scanner.configure(frame_rate_hz=400.0)

    def test_frame_rate_readback_mismatch_is_trusted_over_request(self, scanner):
        """If the sensor reports a different rate than requested, believe the
        sensor — Y-spacing bookkeeping depends on the real value."""
        fake = scanner._fake.go
        original_set = fake.GoSetup_SetFrameRate

        def set_but_clamp(setup, rate):
            original_set(setup, rate)
            fake.frame_rate = 180.0   # sensor clamps to something else
            return g.kOK

        fake.GoSetup_SetFrameRate = set_but_clamp
        applied = scanner.configure(frame_rate_hz=200.0)
        assert applied["frame_rate_hz"] == pytest.approx(180.0)

    def test_frame_rate_max_enables_mode_and_reads_back_achieved_rate(self, scanner):
        """frame_rate_max=True must explicitly (re-)enable max-frame-rate
        mode rather than assume it's already on, and use whatever the
        sensor reports afterward for Y-spacing bookkeeping — not a fixed
        assumed number, since the ceiling is dynamic."""
        applied = scanner.configure(frame_rate_max=True)
        assert scanner._fake.go.max_frame_rate_enabled is True
        assert applied["frame_rate_max"] is True
        assert applied["frame_rate_hz"] == pytest.approx(
            scanner._fake.go.frame_rate_limit_max
        )
        assert not any(
            name == "GoSetup_SetFrameRate" for name in scanner._fake.call_names()
        )

    def test_frame_rate_max_reflected_in_status(self, scanner):
        scanner.configure(frame_rate_max=True)
        status = scanner.get_status()
        assert status["frame_rate_max"] is True

    def test_frame_rate_max_overrides_a_prior_explicit_rate(self, scanner):
        """A previous configure(frame_rate_hz=...) call must not leak into a
        later frame_rate_max=True call via self._frame_rate_hz."""
        scanner.configure(frame_rate_hz=300.0)
        applied = scanner.configure(frame_rate_max=True)
        assert applied["frame_rate_max"] is True
        assert applied["frame_rate_hz"] == pytest.approx(
            scanner._fake.go.frame_rate_limit_max
        )

    def test_frame_rate_hz_and_frame_rate_max_are_mutually_exclusive(self, scanner):
        with pytest.raises(ValueError, match="mutually exclusive"):
            scanner.configure(frame_rate_hz=200.0, frame_rate_max=True)

    @pytest.mark.parametrize("enabled", [True, False])
    def test_uniform_spacing_kwarg_reaches_the_sensor(self, scanner, enabled):
        """uniform_spacing selects the message type the sensor emits —
        UNIFORM_SURFACE (resampled heightmap) vs SURFACE_POINT_CLOUD (native
        per-point x/y/z) — so it must be settable per call, not config-only."""
        scanner.configure(uniform_spacing=enabled)
        calls = dict(
            (name, args)
            for name, args in scanner._fake.calls
            if name == "GoSetup_EnableUniformSpacing"
        )
        assert _val(calls["GoSetup_EnableUniformSpacing"][1]) == (
            g.kTRUE if enabled else g.kFALSE
        )
        assert scanner.get_status()["uniform_spacing"] is enabled

    def test_uniform_spacing_untouched_when_not_given(self, scanner):
        scanner.configure()
        assert not any(
            name == "GoSetup_EnableUniformSpacing"
            for name, _ in scanner._fake.calls
        )

    def test_flush_pushes_config_last(self, scanner):
        """GoSensor_Flush must come after the setters that need pushing."""
        scanner.configure()
        names = scanner._fake.call_names()
        assert names.index("GoSetup_SetTriggerSource") < names.index("GoSensor_Flush")

    def test_fixed_length_outside_sensor_limits_rejected(self, scanner):
        """A length the sensor can't do fails loudly before the scan."""
        scanner._fake.go.length_limit_max = 100.0
        with pytest.raises(ValueError, match="outside the sensor's supported range"):
            scanner.configure(fixed_length_mm=500.0)

    def test_status_reports_the_whole_recipe_in_words(self, scanner):
        """Status must show start trigger and generation type, not just the
        trigger source — those two are what make the recipe encoderless, and
        reading them back is how you confirm configure() actually landed."""
        scanner.configure()
        status = scanner.get_status()
        assert status["sensor_scan_mode"] == "surface"
        assert status["sensor_trigger_source"] == "time"
        assert status["sensor_surface_generation"] == "fixed_length"
        assert status["sensor_start_trigger"] == "software"
        assert status["sensor_fixed_length_mm"] == pytest.approx(200.0)

    def test_status_labels_unknown_enum_values(self, scanner):
        """An unrecognized enum must be visible, not silently mislabeled."""
        scanner.configure()
        scanner._fake.go.start_trigger = 99
        assert scanner.get_status()["sensor_start_trigger"] == "unknown(99)"

    def test_config_defaults_used_when_args_omitted(self, scanner):
        applied = scanner.configure()
        assert applied["travel_speed_mm_s"] == pytest.approx(20.0)
        assert applied["fixed_length_mm"] == pytest.approx(200.0)
        assert applied["start_trigger"] == "software"


class TestFrameRate:
    """Standalone frame-rate getter/setter, split out of configure() so a
    caller can change just the rate without re-running the rest of the
    encoderless recipe."""

    def test_get_reports_rate_limits_and_max_mode(self, scanner):
        fr = scanner.get_frame_rate()
        assert fr["hz"] == pytest.approx(scanner._fake.go.frame_rate)
        assert fr["limit_min"] == pytest.approx(scanner._fake.go.frame_rate_limit_min)
        assert fr["limit_max"] == pytest.approx(scanner._fake.go.frame_rate_limit_max)
        assert fr["max_mode"] is False

    def test_set_explicit_rate(self, scanner):
        applied = scanner.set_frame_rate(hz=100.0)
        assert scanner._fake.go.frame_rate == pytest.approx(100.0)
        assert applied["frame_rate_hz"] == pytest.approx(100.0)
        assert applied["frame_rate_max"] is False
        assert "GoSetup_EnableMaxFrameRate" in scanner._fake.call_names()  # disabled first

    def test_set_max_mode_reads_back_achieved_rate(self, scanner):
        applied = scanner.set_frame_rate(max_mode=True)
        assert scanner._fake.go.max_frame_rate_enabled is True
        assert applied["frame_rate_max"] is True
        assert applied["frame_rate_hz"] == pytest.approx(scanner._fake.go.frame_rate_limit_max)

    def test_hz_and_max_mode_are_mutually_exclusive(self, scanner):
        with pytest.raises(ValueError, match="mutually exclusive"):
            scanner.set_frame_rate(hz=100.0, max_mode=True)

    def test_neither_given_raises(self, scanner):
        with pytest.raises(ValueError, match="needs hz="):
            scanner.set_frame_rate()

    def test_rate_above_sensor_limit_rejected(self, scanner):
        with pytest.raises(ValueError, match="outside the sensor's current supported"):
            scanner.set_frame_rate(hz=99999.0)

    def test_flush_can_be_deferred(self, scanner):
        scanner.set_frame_rate(hz=100.0, flush=False)
        assert "GoSensor_Flush" not in scanner._fake.call_names()

    def test_direct_call_is_not_clobbered_by_a_later_unrelated_configure(self, scanner):
        """Same cache-desync bug as TestActiveArea's matching test: without
        updating self._frame_rate_hz/self._frame_rate_max here,
        configure() re-applying them on every call (regardless of what
        this particular call is actually about) would silently revert a
        direct set_frame_rate() call.
        """
        scanner.configure(frame_rate_hz=50.0)
        scanner.set_frame_rate(hz=120.0)  # direct call, bypassing configure()
        scanner.configure(exposure_us=500.0)  # unrelated setting
        assert scanner._fake.go.frame_rate == pytest.approx(120.0)

    def test_configure_still_applies_frame_rate_hz(self, scanner):
        """configure() keeps its own frame_rate_hz/frame_rate_max kwargs —
        set_frame_rate() is an addition, not a replacement."""
        applied = scanner.configure(frame_rate_hz=150.0)
        assert applied["frame_rate_hz"] == pytest.approx(150.0)
        assert scanner._fake.go.frame_rate == pytest.approx(150.0)


# ---------------------------------------------------------------------------
# Scan lifecycle
# ---------------------------------------------------------------------------


class TestScanLifecycle:
    def test_trigger_requires_start(self, scanner):
        with pytest.raises(RuntimeError, match="call start\\(\\) before trigger"):
            scanner.trigger()

    def test_start_enables_data_then_starts(self, scanner):
        scanner.start()
        names = scanner._fake.call_names()
        assert names.index("GoSystem_EnableData") < names.index("GoSystem_Start")
        assert scanner.get_status()["is_running"] is True

    def test_receive_surface_returns_scan_and_destroys_dataset(self, scanner):
        scanner._fake.go.datasets = [[make_stamp_msg(), make_surface_msg()]]
        scanner.start()
        scan = scanner.receive_surface(timeout_s=1.0)
        assert isinstance(scan, SurfaceScan)
        assert scan.shape == (3, 4)
        assert "GoDestroy" in scanner._fake.call_names()

    def test_receive_surface_keeps_polling_past_non_surface_datasets(self, scanner):
        """Stamp-only datasets don't end the wait — keep polling for a surface."""
        scanner._fake.go.datasets = [
            [make_stamp_msg()],
            [make_stamp_msg()],
            [make_surface_msg()],
        ]
        scanner.start()
        scan = scanner.receive_surface(timeout_s=2.0)
        assert scan.shape == (3, 4)
        assert scanner._fake.call_names().count("GoSystem_ReceiveData") == 3

    def test_receive_surface_times_out_with_actionable_message(self, scanner):
        """No surface at all → TimeoutError naming the likely causes."""
        scanner._fake.go.datasets = []
        scanner.start()
        with pytest.raises(TimeoutError, match="software trigger"):
            scanner.receive_surface(timeout_s=0.2)

    def test_stamp_metadata_attached_to_scan(self, scanner):
        scanner._fake.go.datasets = [[make_stamp_msg(), make_surface_msg()]]
        scanner.start()
        scan = scanner.receive_surface(timeout_s=1.0)
        assert scan.metadata["frame_index"] == 7
        # timestamp is in internal units; true µs = value / 1.024
        assert scan.metadata["timestamp_us"] == pytest.approx(1000.0)

    def test_scan_configures_triggers_and_stops(self, scanner):
        """scan() runs the whole sequence and leaves acquisition stopped."""
        scanner._fake.go.datasets = [[make_surface_msg()]]
        scan = scanner.scan(timeout_s=1.0)
        names = scanner._fake.call_names()
        for expected in (
            "GoSetup_SetTriggerSource",
            "GoSystem_Start",
            "GoSensor_Trigger",
            "GoSystem_ReceiveData",
            "GoSystem_Stop",
        ):
            assert expected in names, expected
        assert names.index("GoSensor_Trigger") < names.index("GoSystem_ReceiveData")
        assert scanner.get_status()["is_running"] is False
        assert scan.metadata["travel_speed_mm_s"] == pytest.approx(20.0)

    def test_successful_scan_does_not_report_a_discard(self, scanner, monkeypatch):
        """A completed scan's own cleanup must go through _end_acquisition(),
        not the stop() safety verb — the two `def stop()` bodies used to
        shadow each other, so every successful scan logged a false
        "DISCARDED a part-captured surface" note via _abort_acquisition()."""
        aborts = []
        monkeypatch.setattr(
            scanner, "_abort_acquisition", lambda: aborts.append(1) or None
        )
        scanner._fake.go.datasets = [[make_surface_msg()]]
        scanner.scan(timeout_s=1.0)
        assert aborts == [], "a successful scan must not go through _abort_acquisition()"

    def test_scan_stops_acquisition_even_on_timeout(self, scanner):
        """A failed scan must not leave the sensor running."""
        scanner._fake.go.datasets = []
        with pytest.raises(TimeoutError):
            scanner.scan(timeout_s=0.2)
        assert scanner.get_status()["is_running"] is False
        assert "GoSystem_Stop" in scanner._fake.call_names()

    def test_default_timeout_from_length_and_speed(self, scanner):
        """200 mm at 20 mm/s = 10 s of travel, +50% headroom."""
        assert scanner._default_timeout_s() == pytest.approx(15.0)

    def test_scan_count_tracked(self, scanner):
        scanner._fake.go.datasets = [[make_surface_msg()], [make_surface_msg()]]
        scanner.scan(timeout_s=1.0)
        scanner.scan(timeout_s=1.0)
        assert scanner.get_status()["scan_count"] == 2


# ---------------------------------------------------------------------------
# Gantry coordination
# ---------------------------------------------------------------------------


class FakeAxisHandle:
    """Stand-in for macron.commands.AxisHandle (gantry.axis("X")).

    The real AxisHandle has no motion methods; begin_move_to here only
    records the BMT that FakeGantry.begin_scan_move stands in for, gated
    on safe_mode the way GantryController.begin_scan_move is.
    """

    def __init__(self, name, calls, safe_mode=False, position=0.0):
        self.name = name
        self._calls = calls
        self._safe_mode = safe_mode
        self._position = position
        self._order: list = []   # replaced by FakeGantry so poll/resync order is visible

    def get_position(self):
        return self._position

    def is_move_finished(self):
        self.finished_polls = getattr(self, "finished_polls", 0) + 1
        self._order.append("is_move_finished")
        return True

    def set_speed(self, value):
        self._calls.append(("set_speed", self.name, value))
        return value

    def begin_move_to(self, position):
        if self._safe_mode:
            raise RuntimeError(
                f"begin_move_to blocked by safe_mode (axis={self.name!r})"
            )
        self._calls.append(("begin_move_to", self.name, position))


class _NeverHaltedGuard:
    def check(self):
        pass


class FakeGantry:
    def __init__(self, safe_mode=False, positions=None):
        from laguna.robot.macron.commands import Axis

        self.calls: list = []
        positions = positions or {}
        self._handles = {
            name: FakeAxisHandle(name, self.calls, safe_mode, positions.get(name, 0.0))
            for name in ("X", "Y")
        }
        self._axes = [Axis(name, i + 1) for i, name in enumerate(self._handles)]
        #: Order of post-pass housekeeping: "is_move_finished" polls, then "resync".
        self.order: list = []
        for handle in self._handles.values():
            handle._order = self.order
        self.resync_error = None

    def resync_position(self, source):
        self.order.append("resync")
        if self.resync_error is not None:
            raise self.resync_error

    def begin_scan_move(self, axis, end_mm, feed_rate_mm_s):
        """Mirror of GantryController.begin_scan_move: gated, then non-blocking."""
        handle = self.axis(axis)
        handle.set_speed(feed_rate_mm_s)
        handle.begin_move_to(end_mm)
        return _NeverHaltedGuard()

    def axis(self, name):
        try:
            return self._handles[name]
        except KeyError:
            raise KeyError(
                f"Axis {name!r} is not configured (configured: {list(self._handles)})"
            ) from None

    # Present but never used by the scanner — its presence would let an
    # accidental regression to the ungated path go unnoticed, so it raises.
    @property
    def cmd(self):
        raise AssertionError(
            "scan_with_gantry must start the pass via gantry.begin_scan_move() "
            "(fence-checked, safe_mode- and halt-gated), not the raw gantry.cmd path"
        )


class TestScanWithGantry:
    def test_motion_starts_before_trigger(self, scanner):
        """The trigger must fire mid-move, after a non-blocking begin_move_to."""
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry()
        scan = scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0
        )
        assert [c[0] for c in gantry.calls] == ["set_speed", "begin_move_to"]
        names = scanner._fake.call_names()
        assert names.index("GoSystem_Start") < names.index("GoSensor_Trigger")
        assert scan.metadata["gantry_axis"] == "X"
        assert scan.metadata["gantry_feed_rate_mm_s"] == pytest.approx(20.0)

    def _sleeps(self, scanner, monkeypatch, **kw):
        slept = []
        monkeypatch.setattr("laguna.scanner.gocator.time.sleep", lambda d: slept.append(d))
        scanner._fake.go.datasets = [[make_surface_msg()]]
        scan = scanner.scan_with_gantry(
            FakeGantry(), axis="X", end_mm=200.0, feed_rate_mm_s=20.0, **kw
        )
        return slept, scan

    def test_the_trigger_waits_for_the_settle_plus_the_configured_delay(self, scanner, monkeypatch):
        """The command-to-motion latency the settle time can't know about: without
        it the trigger fires early and forward/reverse passes are displaced in
        opposite directions along travel."""
        scanner._trigger_delay_s = 0.066
        slept, scan = self._sleeps(scanner, monkeypatch, settle_s=0.667)
        assert slept[0] == pytest.approx(0.667 + 0.066)
        assert scan.metadata["trigger_settle_s"] == pytest.approx(0.667)
        assert scan.metadata["trigger_delay_s"] == pytest.approx(0.066)

    def test_the_default_delay_is_zero_so_nothing_changes_until_calibrated(self, scanner, monkeypatch):
        slept, scan = self._sleeps(scanner, monkeypatch, settle_s=0.5)
        assert scanner.trigger_delay_s == 0.0 and slept[0] == pytest.approx(0.5)
        assert scan.metadata["trigger_delay_s"] == 0.0

    def test_a_per_call_delay_overrides_the_configured_one(self, scanner, monkeypatch):
        scanner._trigger_delay_s = 0.066
        slept, _ = self._sleeps(scanner, monkeypatch, settle_s=0.5, trigger_delay_s=0.0)
        assert slept[0] == pytest.approx(0.5)

    @pytest.mark.parametrize("bad", [-0.01, 1.5])
    def test_an_out_of_range_delay_is_refused_before_anything_moves(self, scanner, monkeypatch, bad):
        gantry = FakeGantry()
        with pytest.raises(ValueError, match="trigger_delay_s"):
            scanner.scan_with_gantry(gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0,
                                     settle_s=0.0, trigger_delay_s=bad)
        assert gantry.calls == []

    def test_the_config_key_is_read_and_validated(self):
        assert GocatorScanner({"trigger_delay_s": 0.07}).trigger_delay_s == pytest.approx(0.07)
        with pytest.raises(ValueError, match="trigger_delay_s"):
            GocatorScanner({"trigger_delay_s": 5.0})

    def test_metadata_records_full_gantry_position(self, scanner):
        """gantry_start_mm alone only records the travel axis — orient_scan()
        otherwise has no way to know the static axis's real position and
        silently assumes 0, which is almost never true (the actual bug this
        guards: a scan's Y coordinates landing off in experiment space)."""
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry(positions={"X": 100.0, "Y": 250.0})
        scan = scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0
        )
        assert scan.metadata["gantry_start"] == [100.0, 250.0]

    def test_cruise_start_mm_becomes_gantry_start_mm_not_the_live_read(self, scanner):
        """Issue #58 fix: cruise_start_mm, not a live read, anchors the scan.

        A caller with a ramp lead-in tells the scanner where the true
        swath boundary is (cruise_start_mm) — that value, not the live
        pre-motion position, becomes gantry_start_mm, the anchor
        orient_scan() uses for dead reckoning. The live read is preserved
        separately, not discarded.
        """
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry(positions={"X": 40.0, "Y": 250.0})  # ramp start
        scan = scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0,
            cruise_start_mm=42.0,  # the true swath boundary, ahead of the ramp start
        )
        assert scan.metadata["gantry_start_mm"] == pytest.approx(42.0)
        assert scan.metadata["ramp_start_measured_mm"] == pytest.approx(40.0)
        # Only the travel axis substitutes — the static Y axis's live read
        # is unaffected, since it never moved.
        assert scan.metadata["gantry_start"] == [42.0, 250.0]

    def test_cruise_start_mm_sizes_the_capture_window(self, scanner):
        """With a lead-in, fixed_length spans cruise start to end only.

        The trigger fires at the cruise start, so measuring from the live
        ramp-start position would make the sensor keep generating surface
        for the length of the ramp after the axis has stopped at end_mm.
        """
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry(positions={"X": 40.0})  # ramp start
        scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0,
            cruise_start_mm=42.0,
        )
        assert scanner._fake.go.fixed_length == pytest.approx(158.0)  # not 160

    def test_capture_end_sizes_the_window_to_the_region_while_the_axis_runs_on(self, scanner, caplog):
        """Lead-out: the axis is sent past the region of interest so it is still at
        speed at the region's end, but the surface covers only the region."""
        import logging

        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry(positions={"X": 40.0})                    # ramp start
        with caplog.at_level(logging.WARNING, logger="laguna.scanner.gocator"):
            scan = scanner.scan_with_gantry(
                gantry, axis="X", end_mm=220.0, capture_end_mm=200.0, feed_rate_mm_s=20.0,
                settle_s=0.0, cruise_start_mm=42.0,
            )
        assert ("begin_move_to", "X", 220.0) in gantry.calls            # the axis goes to the stop...
        assert scanner._fake.go.fixed_length == pytest.approx(158.0)    # ...the capture ends at the region's end
        assert scan.metadata["gantry_end_mm"] == pytest.approx(200.0)   # where the surface ends (orient_scan's direction)
        assert scan.metadata["gantry_stop_mm"] == pytest.approx(220.0)  # where the axis was sent
        assert "fixed_length_mm" not in caplog.text                     # not the "you gave a mismatching length" warning

    def test_without_capture_end_the_stop_is_the_end(self, scanner):
        scanner._fake.go.datasets = [[make_surface_msg()]]
        scan = scanner.scan_with_gantry(FakeGantry(), axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0)
        assert scan.metadata["gantry_end_mm"] == scan.metadata["gantry_stop_mm"] == pytest.approx(200.0)

    def test_the_receive_timeout_covers_the_whole_run_not_just_the_capture(self, scanner, monkeypatch):
        scanner._fake.go.datasets = [[make_surface_msg()]]
        seen = {}
        orig = scanner.receive_surface
        monkeypatch.setattr(scanner, "receive_surface",
                            lambda timeout_s=None, metadata=None: seen.setdefault("t", timeout_s) and orig(timeout_s=timeout_s, metadata=metadata))
        scanner.scan_with_gantry(FakeGantry(positions={"X": 0.0}), axis="X", end_mm=1000.0, capture_end_mm=10.0,
                                 feed_rate_mm_s=10.0, settle_s=0.0)
        assert seen["t"] >= 1000.0 / 10.0 * 1.5            # 100 s of travel, not the 1 s the capture needs

    def test_without_cruise_start_mm_behavior_is_unchanged(self, scanner):
        """Omitting cruise_start_mm reproduces pre-#58 behavior exactly.

        Every non-Tile caller today omits it — gantry_start_mm stays the
        live pre-motion read, same as ramp_start_measured_mm.
        """
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry(positions={"X": 40.0, "Y": 250.0})
        scan = scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0
        )
        assert scan.metadata["gantry_start_mm"] == pytest.approx(40.0)
        assert scan.metadata["ramp_start_measured_mm"] == pytest.approx(40.0)
        assert scan.metadata["gantry_start"] == [40.0, 250.0]

    def test_feed_rate_becomes_sensor_travel_speed(self, scanner):
        """The whole scheme depends on these two matching."""
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry()
        scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=7.5, settle_s=0.0
        )
        assert scanner._fake.go.travel_speed == pytest.approx(7.5)
        assert gantry.calls[0] == ("set_speed", "X", 7.5)

    def test_fixed_length_derived_from_end_mm_and_start_position(self, scanner):
        """fixed_length_mm must track the actual commanded distance, not
        whatever gocator.fixed_length_mm the config happened to have — the
        fixture's config default is 200.0, FakeGantry starts every axis at
        0.0, so end_mm=80.0 implies 80.0 mm of travel and must override it."""
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry()
        scanner.scan_with_gantry(
            gantry, axis="X", end_mm=80.0, feed_rate_mm_s=20.0, settle_s=0.0
        )
        assert scanner._fake.go.fixed_length == pytest.approx(80.0)

    def test_explicit_fixed_length_overrides_derivation(self, scanner):
        """An explicit fixed_length_mm wins over the end_mm-derived value —
        for deliberately scanning only part of a longer traverse."""
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry()
        scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0,
            fixed_length_mm=50.0,
        )
        assert scanner._fake.go.fixed_length == pytest.approx(50.0)

    def test_unknown_axis_rejected(self, scanner):
        gantry = FakeGantry()
        with pytest.raises(KeyError, match="not configured"):
            scanner.scan_with_gantry(
                gantry, axis="Q", end_mm=10.0, feed_rate_mm_s=5.0
            )

    def test_safe_mode_blocks_the_move(self, scanner):
        """The scanner must not be a way around the gantry's safe_mode gate."""
        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry(safe_mode=True)
        with pytest.raises(RuntimeError, match="safe_mode"):
            scanner.scan_with_gantry(
                gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0
            )
        # And acquisition is left stopped, not running.
        assert scanner.get_status()["is_running"] is False

    def test_the_pass_is_fence_checked_before_anything_moves(self, scanner):
        """scan_with_gantry() used to start the pass with no fence check."""
        from laguna.robot.macron.controller import GantryController
        from laguna.robot.macron.fences import BoxFence, FenceViolation
        from tests.macron_fixtures import FakeSnapConnection

        scanner._fake.go.datasets = [[make_surface_msg()]]
        conn = FakeSnapConnection({"A1 ACP": "0", "A2 ACP": "0", "A5 ACP": "0", "A6 ACP": "0"})
        gantry = GantryController(
            connection=conn, mm_per_unit=1.0,
            fences=[BoxFence("post", 100, 110, -5, 5, -5, 5)],
        )
        gantry._is_connected = True
        gantry._safe_mode = False
        with pytest.raises(FenceViolation):
            scanner.scan_with_gantry(
                gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0
            )
        assert not any("BMT" in c for c in conn.sent)
        assert scanner.get_status()["is_running"] is False

    def test_a_halt_during_settle_skips_the_trigger(self, scanner):
        from laguna.robot.macron.halt import MotionHalted

        class HaltedGuard:
            def check(self):
                raise MotionHalted("paused")

        scanner._fake.go.datasets = [[make_surface_msg()]]
        gantry = FakeGantry()
        gantry.begin_scan_move = lambda axis, end_mm, feed: HaltedGuard()
        with pytest.raises(MotionHalted):
            scanner.scan_with_gantry(
                gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0
            )
        assert "GoSensor_Trigger" not in scanner._fake.call_names()

    def test_stops_acquisition_when_scan_fails(self, scanner):
        scanner._fake.go.datasets = []
        gantry = FakeGantry()
        with pytest.raises(TimeoutError):
            scanner.scan_with_gantry(
                gantry,
                axis="X",
                end_mm=200.0,
                feed_rate_mm_s=20.0,
                settle_s=0.0,
                timeout_s=0.2,
            )
        assert scanner.get_status()["is_running"] is False


# ---------------------------------------------------------------------------
# Raw-count scaling
# ---------------------------------------------------------------------------


class TestSurfaceScaling:
    def test_z_scaling_offset_plus_resolution(self, scanner):
        """z_mm = z_off_um/1000 + z_res_nm/1e6 * raw_count."""
        scanner._fake.go.datasets = [
            [make_surface_msg(rows=2, cols=2, z_res=1_000_000, z_off=5_000)]
        ]
        scanner.start()
        scan = scanner.receive_surface(timeout_s=1.0)
        # z_res 1e6 nm = 1 mm/count; z_off 5000 µm = 5 mm.
        # Raw counts are 0,1,2,3 → 5,6,7,8 mm.
        np.testing.assert_allclose(scan.z_mm, [[5.0, 6.0], [7.0, 8.0]])

    def test_x_and_y_axes_from_resolution(self, scanner):
        """Uniform surface X/Y are implied by index * resolution."""
        scanner._fake.go.datasets = [
            [make_surface_msg(rows=3, cols=4, x_res=125_000, y_res=50_000)]
        ]
        scanner.start()
        scan = scanner.receive_surface(timeout_s=1.0)
        # 125_000 nm = 0.125 mm per column; 50_000 nm = 0.05 mm per row.
        np.testing.assert_allclose(scan.x_mm, [0.0, 0.125, 0.25, 0.375])
        np.testing.assert_allclose(scan.y_mm, [0.0, 0.05, 0.10])

    def test_invalid_points_become_nan(self, scanner):
        """0x8000 raw means no laser return, and must not scale to a height."""
        msg = make_surface_msg(rows=2, cols=2, z_res=1_000_000, z_off=0)
        msg["data"] = np.array(
            [[0, g.INVALID_RANGE_16BIT], [2, 3]], dtype=np.int16
        )
        scanner._fake.go.datasets = [[msg]]
        scanner.start()
        scan = scanner.receive_surface(timeout_s=1.0)
        assert np.isnan(scan.z_mm[0, 1])
        assert scan.valid_count == 3

    def test_y_spacing_recorded_in_metadata(self, scanner):
        scanner._fake.go.datasets = [[make_surface_msg(y_res=50_000)]]
        scanner.start()
        scan = scanner.receive_surface(timeout_s=1.0)
        assert scan.metadata["y_spacing_mm"] == pytest.approx(0.05)


# ---------------------------------------------------------------------------
# SurfaceScan — pure, no SDK involved
# ---------------------------------------------------------------------------


def make_scan(**meta) -> SurfaceScan:
    z = np.array([[1.0, 2.0], [np.nan, 4.0]])
    return SurfaceScan(
        z_mm=z,
        x_mm=np.array([0.0, 1.0]),
        y_mm=np.array([0.0, 2.0]),
        metadata=meta,
        is_uniform=True,
    )


class TestActiveArea:
    """Active area (region of interest) — the main lever for scan speed.

    Shrinking it, especially in Z, raises the frame-rate ceiling because the
    camera reads out fewer rows per profile. GoSetup_*ActiveArea* takes a
    GoRole and works in mm; introduced in firmware 4.0.10.27.
    """

    def test_get_reports_values_and_live_limits(self, scanner):
        area = scanner.get_active_area()
        assert area["height_mm"] == pytest.approx(1550.0)
        assert area["z_mm"] == pytest.approx(500.0)
        # Limits must come from the sensor, not a hardcoded datasheet figure.
        assert area["height_limit_max"] == pytest.approx(1550.0)
        assert area["width_limit_min"] == pytest.approx(1.0)

    def test_set_writes_only_the_given_fields(self, scanner):
        scanner.set_active_area(height=200.0, z=300.0)
        names = scanner._fake.call_names()
        assert "GoSetup_SetActiveAreaHeight" in names
        assert "GoSetup_SetActiveAreaZ" in names
        assert "GoSetup_SetActiveAreaWidth" not in names
        assert scanner._fake.go.active_area["height"] == pytest.approx(200.0)
        assert scanner._fake.go.active_area["width"] == pytest.approx(2000.0)

    def test_set_passes_go_role_main(self, scanner):
        """Every active-area entry point takes a GoRole; the main sensor is 0."""
        scanner.set_active_area(height=100.0)
        args = dict(
            (name, a) for name, a in scanner._fake.calls
            if name == "GoSetup_SetActiveAreaHeight"
        )["GoSetup_SetActiveAreaHeight"]
        assert _val(args[1]) == g.GO_ROLE_MAIN

    def test_set_flushes_by_default(self, scanner):
        scanner.set_active_area(height=100.0)
        assert "GoSensor_Flush" in scanner._fake.call_names()

    def test_set_can_defer_the_flush(self, scanner):
        scanner.set_active_area(height=100.0, flush=False)
        assert "GoSensor_Flush" not in scanner._fake.call_names()

    def test_value_outside_sensor_limits_rejected(self, scanner):
        with pytest.raises(ValueError, match="outside the sensor's supported range"):
            scanner.set_active_area(height=5000.0)   # limit max is 1550

    def test_nothing_written_when_any_value_is_invalid(self, scanner):
        """Validate all fields before writing any — a half-applied ROI would
        silently clip the scan instead of failing outright."""
        with pytest.raises(ValueError):
            scanner.set_active_area(height=200.0, width=99999.0)
        assert not any(
            n.startswith("GoSetup_SetActiveArea") for n in scanner._fake.call_names()
        )
        assert scanner._fake.go.active_area["height"] == pytest.approx(1550.0)

    def test_no_fields_given_raises(self, scanner):
        with pytest.raises(ValueError, match="at least one of"):
            scanner.set_active_area()

    def test_returns_the_readback_not_the_request(self, scanner):
        applied = scanner.set_active_area(height=250.0)
        assert applied["height_mm"] == pytest.approx(250.0)
        assert "height_limit_max" in applied

    def test_configure_applies_active_area_from_kwarg(self, scanner):
        scanner.configure(active_area={"height": 150.0, "z": 400.0})
        assert scanner._fake.go.active_area["height"] == pytest.approx(150.0)
        assert scanner._fake.go.active_area["z"] == pytest.approx(400.0)

    def test_direct_call_is_not_clobbered_by_a_later_unrelated_configure(self, scanner):
        """configure() re-applies self._active_area on every call (so a
        configure() that only changes frame_rate doesn't lose a
        previously-configured active area). Before this fix, a direct
        set_active_area() call never updated that cache — only configure()
        itself did — so the next configure() call for anything else
        silently reverted to whatever configure() last knew about.
        """
        scanner.configure(active_area={"height": 150.0, "z": 400.0})
        scanner.set_active_area(height=250.0)  # direct call, bypassing configure()

        scanner.configure(frame_rate_hz=100.0)  # unrelated setting

        assert scanner._fake.go.active_area["height"] == pytest.approx(250.0)
        assert scanner._fake.go.active_area["z"] == pytest.approx(400.0)  # untouched field preserved

    def test_direct_call_before_any_configure_is_not_clobbered_either(self, scanner):
        """Same bug, simpler trigger: no configure(active_area=...) ever
        happened, so self._active_area started at None/{} — a later
        configure() for anything else must not reset the area back to
        whatever the sensor's own default was.
        """
        scanner.set_active_area(height=250.0)
        scanner.configure(frame_rate_hz=100.0)
        assert scanner._fake.go.active_area["height"] == pytest.approx(250.0)

    def test_configure_applies_active_area_from_config(self, monkeypatch):
        fake = FakeLib()
        monkeypatch.setattr(
            "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
        )
        s = GocatorScanner(
            {"ip": "192.168.1.10", "active_area": {"height": 120.0}}
        )
        assert s.connect() is True
        s.configure()
        assert fake.go.active_area["height"] == pytest.approx(120.0)

    def test_configure_sets_active_area_before_frame_rate(self, scanner):
        """The frame-rate ceiling depends on the active area, so validating
        the rate against a pre-shrink limit would check the wrong number."""
        scanner.configure(active_area={"height": 100.0}, frame_rate_hz=300.0)
        names = scanner._fake.call_names()
        assert names.index("GoSetup_SetActiveAreaHeight") < names.index(
            "GoSetup_SetFrameRate"
        )

    def test_configure_leaves_active_area_alone_when_unset(self, scanner):
        scanner.configure()
        assert not any(
            n.startswith("GoSetup_SetActiveArea") for n in scanner._fake.call_names()
        )

    def test_status_reports_the_active_area(self, scanner):
        """It governs the frame-rate ceiling status already reports, so the
        two belong together."""
        scanner.set_active_area(height=180.0)
        area = scanner.get_status()["sensor_active_area_mm"]
        assert area["height"] == pytest.approx(180.0)
        assert set(area) == {"x", "y", "z", "width", "length", "height"}


class TestSubsampling:
    """X/Z resolution dividers. Measured on hardware 2026-08-02: x=2 and x=4
    scale the frame-rate ceiling by exactly 2.000x/4.000x, in BOTH uniform
    and point-cloud modes; z subsampling had no effect on rate at all."""

    def test_get_reports_current_and_supported_options(self, scanner):
        sub = scanner.get_subsampling()
        assert sub["x"] == 1
        assert sub["x_options"] == [1, 2, 4]
        assert sub["z_options"] == [1, 2, 4, 8]

    def test_set_applies_dividers(self, scanner):
        scanner.set_subsampling(x=4, z=2)
        assert scanner._fake.go.x_subsampling == 4
        assert scanner._fake.go.z_subsampling == 2

    def test_unsupported_divider_rejected_against_live_options(self, scanner):
        with pytest.raises(ValueError, match="not offered by this sensor"):
            scanner.set_subsampling(x=3)

    def test_works_in_point_cloud_mode(self, scanner):
        """Deliberately NOT gated on uniform spacing — confirmed on hardware
        to scale the ceiling with uniform spacing off too."""
        scanner.configure(uniform_spacing=False)
        scanner.set_subsampling(x=2)
        assert scanner._fake.go.x_subsampling == 2

    def test_no_args_raises(self, scanner):
        with pytest.raises(ValueError, match="needs x="):
            scanner.set_subsampling()

    def test_configure_applies_subsampling(self, scanner):
        scanner.configure(subsampling={"x": 4})
        assert scanner._fake.go.x_subsampling == 4

    def test_direct_call_is_not_clobbered_by_a_later_unrelated_configure(self, scanner):
        """See TestActiveArea's matching test — same cache-desync bug,
        same fix, applies identically to every configure()-tracked setter.
        """
        scanner.configure(subsampling={"x": 4})
        scanner.set_subsampling(x=2)  # direct call, bypassing configure()
        scanner.configure(frame_rate_hz=100.0)  # unrelated setting
        assert scanner._fake.go.x_subsampling == 2


class TestSpacingInterval:
    def test_get_reports_type_as_words_and_limits(self, scanner):
        si = scanner.get_spacing_interval()
        assert si["type"] == "max_res"
        assert si["limit_max"] == pytest.approx(1.1)
        assert si["available"] is True

    def test_set_preset_type(self, scanner):
        applied = scanner.set_spacing_interval(type="max_speed")
        assert applied["type"] == "max_speed"

    def test_value_implies_custom_type(self, scanner):
        applied = scanner.set_spacing_interval(value_mm=0.5)
        assert applied["type"] == "custom"
        assert applied["value_mm"] == pytest.approx(0.5)

    def test_value_outside_limits_rejected(self, scanner):
        with pytest.raises(ValueError, match="outside the sensor's supported range"):
            scanner.set_spacing_interval(value_mm=99.0)

    def test_unknown_type_rejected(self, scanner):
        with pytest.raises(ValueError, match="unknown"):
            scanner.set_spacing_interval(type="turbo")

    def test_raises_in_point_cloud_mode(self, scanner):
        scanner.configure(uniform_spacing=False)
        with pytest.raises(UniformSpacingRequiredError, match="point-cloud mode"):
            scanner.set_spacing_interval(type="balanced")

    def test_direct_call_is_not_clobbered_by_a_later_unrelated_configure(self, scanner):
        """See TestActiveArea's matching test — same cache-desync bug,
        same fix, applies identically to every configure()-tracked setter.
        """
        scanner.configure(spacing_interval={"type": "balanced"})
        scanner.set_spacing_interval(type="max_speed")  # direct call
        scanner.configure(frame_rate_hz=100.0)  # unrelated setting
        assert scanner.get_spacing_interval()["type"] == "max_speed"


class TestFilters:
    """All eight filters run on the resampled X grid, so all require uniform
    spacing. The sensor's own GoSetup_*Used flag reports that, and flips 0->1
    with uniform spacing (verified on hardware 2026-08-02)."""

    def test_get_reports_every_filter_with_windows_and_limits(self, scanner):
        f = scanner.get_filters()
        assert set(f) == {
            "x_smoothing", "x_median", "x_decimation", "x_gap_filling",
            "y_smoothing", "y_median", "y_decimation", "y_gap_filling",
        }
        assert f["x_smoothing"]["available"] is True
        assert f["x_smoothing"]["enabled"] is False
        assert f["y_median"]["window_limit_max"] == pytest.approx(2001.087)

    def test_bool_enables_keeping_window(self, scanner):
        before = scanner.get_filters()["x_median"]["window_mm"]
        applied = scanner.set_filters(x_median=True)
        assert applied["x_median"]["enabled"] is True
        assert applied["x_median"]["window_mm"] == pytest.approx(before)

    def test_number_enables_and_sets_window(self, scanner):
        applied = scanner.set_filters(y_smoothing=2.5)
        assert applied["y_smoothing"]["enabled"] is True
        assert applied["y_smoothing"]["window_mm"] == pytest.approx(2.5)

    def test_false_disables(self, scanner):
        scanner.set_filters(x_gap_filling=True)
        applied = scanner.set_filters(x_gap_filling=False)
        assert applied["x_gap_filling"]["enabled"] is False

    def test_several_at_once(self, scanner):
        applied = scanner.set_filters(x_smoothing=1.0, y_median=True)
        assert applied["x_smoothing"]["enabled"] is True
        assert applied["y_median"]["enabled"] is True

    def test_window_outside_limits_rejected(self, scanner):
        with pytest.raises(ValueError, match="outside the sensor's supported range"):
            scanner.set_filters(x_smoothing=99999.0)

    def test_nothing_written_when_any_window_invalid(self, scanner):
        with pytest.raises(ValueError):
            scanner.set_filters(x_smoothing=1.0, y_median=99999.0)
        assert scanner._fake.go.filters["XSmoothing"][0] is False

    def test_unknown_filter_name_rejected(self, scanner):
        with pytest.raises(ValueError, match="unknown filter"):
            scanner.set_filters(x_sharpening=True)

    def test_no_filters_given_raises(self, scanner):
        with pytest.raises(ValueError, match="at least one of"):
            scanner.set_filters()

    def test_raises_in_point_cloud_mode(self, scanner):
        scanner.configure(uniform_spacing=False)
        with pytest.raises(UniformSpacingRequiredError, match="point-cloud mode"):
            scanner.set_filters(x_smoothing=1.0)

    def test_unavailable_when_uniform_spacing_off(self, scanner):
        scanner.configure(uniform_spacing=False)
        assert scanner.get_filters()["x_smoothing"]["available"] is False

    def test_direct_call_is_not_clobbered_by_a_later_unrelated_configure(self, scanner):
        """See TestActiveArea's matching test — same cache-desync bug,
        same fix, applies identically to every configure()-tracked setter.
        """
        scanner.configure(filters={"x_median": True})
        scanner.set_filters(x_median=False)  # direct call, bypassing configure()
        scanner.configure(frame_rate_hz=100.0)  # unrelated setting
        assert scanner.get_filters()["x_median"]["enabled"] is False


class TestUniformSpacingGuardInConfigure:
    """configure() must reject uniform-spacing-only settings against the
    value THIS call applies, not the sensor's current state — otherwise
    turning uniform spacing off and passing filters in one call slips past."""

    def test_filters_with_uniform_spacing_false_raises(self, scanner):
        with pytest.raises(UniformSpacingRequiredError, match="filters"):
            scanner.configure(uniform_spacing=False, filters={"x_smoothing": 1.0})

    def test_spacing_interval_with_uniform_spacing_false_raises(self, scanner):
        with pytest.raises(UniformSpacingRequiredError, match="spacing_interval"):
            scanner.configure(
                uniform_spacing=False, spacing_interval={"type": "balanced"}
            )

    def test_reports_both_conflicts_at_once(self, scanner):
        with pytest.raises(UniformSpacingRequiredError, match="filters and spacing_interval"):
            scanner.configure(
                uniform_spacing=False,
                filters={"x_smoothing": 1.0},
                spacing_interval={"type": "balanced"},
            )

    def test_guard_fires_before_any_write(self, scanner):
        """Not even the unrelated parts of the recipe (scan mode, trigger
        source) should land — the call must be rejected outright, not
        half-applied."""
        with pytest.raises(UniformSpacingRequiredError):
            scanner.configure(uniform_spacing=False, filters={"x_smoothing": 1.0})
        wrote = [n for n in scanner._fake.call_names() if n.startswith("GoSetup_")]
        assert wrote == []
        assert "GoSensor_Flush" not in scanner._fake.call_names()

    def test_config_level_uniform_spacing_false_also_guarded(self, monkeypatch):
        """The conflict can come from config rather than the call."""
        fake = FakeLib()
        monkeypatch.setattr(
            "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
        )
        s = GocatorScanner({"ip": "1.2.3.4", "uniform_spacing": False})
        assert s.connect() is True
        with pytest.raises(UniformSpacingRequiredError):
            s.configure(filters={"x_smoothing": 1.0})

    def test_subsampling_is_not_guarded(self, scanner):
        """Subsampling works in both modes — gating it would be wrong."""
        applied = scanner.configure(
            uniform_spacing=False, subsampling={"x": 4}
        )
        assert applied["uniform_spacing"] is False
        assert scanner._fake.go.x_subsampling == 4

    def test_filters_applied_after_uniform_spacing_is_enabled(self, scanner):
        """Enabling uniform spacing and setting filters in one call must
        work: the filters' own availability check has to see the new state."""
        applied = scanner.configure(
            uniform_spacing=True, filters={"x_smoothing": 1.5}
        )
        assert applied["uniform_spacing"] is True
        assert scanner._fake.go.filters["XSmoothing"] == [True, 1.5]
        names = scanner._fake.call_names()
        assert names.index("GoSetup_EnableUniformSpacing") < names.index(
            "GoSetup_EnableXSmoothing"
        )


class TestSolveScanRates:
    """feed_rate = frame_rate * y_spacing. Give any two, get the third;
    give fewer and the sensor fills in the rest."""

    def test_solves_feed_rate_from_frame_rate_and_spacing(self, scanner):
        r = scanner.solve_scan_rates(frame_rate_hz=200.0, y_spacing_mm=0.1)
        assert r["feed_rate_mm_s"] == pytest.approx(20.0)

    def test_solves_frame_rate_from_feed_and_spacing(self, scanner):
        r = scanner.solve_scan_rates(feed_rate_mm_s=20.0, y_spacing_mm=0.1)
        assert r["frame_rate_hz"] == pytest.approx(200.0)

    def test_solves_spacing_from_feed_and_frame_rate(self, scanner):
        r = scanner.solve_scan_rates(feed_rate_mm_s=20.0, frame_rate_hz=200.0)
        assert r["y_spacing_mm"] == pytest.approx(0.1)

    def test_no_args_gives_fastest_isotropic_feed(self, scanner):
        """Default: Y spacing == X resolution at the live ceiling, which is
        the fastest feed that still samples travel at least as finely as
        across the laser."""
        r = scanner.solve_scan_rates()
        ceiling = scanner._fake.go.frame_rate_limit_max
        x_res = scanner._fake.go.spacing_interval
        assert r["frame_rate_hz"] == pytest.approx(ceiling)
        assert r["y_spacing_mm"] == pytest.approx(x_res)
        assert r["feed_rate_mm_s"] == pytest.approx(ceiling * x_res)
        assert r["isotropic"] is True

    def test_feed_only_uses_the_live_ceiling(self, scanner):
        r = scanner.solve_scan_rates(feed_rate_mm_s=20.0)
        assert r["frame_rate_hz"] == pytest.approx(
            scanner._fake.go.frame_rate_limit_max
        )

    def test_reports_the_gantry_travel_axis_not_sensor_y(self, scanner):
        """The returned feed rate is commanded on a gantry axis, so it must
        say which one — with the rig's mounting that's X, not Y."""
        scanner._mounting = SensorMounting(scan_x="-Y", scan_y="+X", scan_z="+Z")
        assert scanner.solve_scan_rates()["travel_axis"] == "X"

    def test_default_travel_axis_is_y(self, scanner):
        assert scanner.solve_scan_rates()["travel_axis"] == "Y"

    def test_frame_rate_above_live_ceiling_warns_but_still_returns(self, scanner, caplog):
        """Purely informative — unlike configure()/set_frame_rate(), this
        writes nothing to the sensor, so an over-ceiling result is worth
        flagging loudly, not failing on."""
        with caplog.at_level(logging.WARNING):
            r = scanner.solve_scan_rates(frame_rate_hz=99999.0, y_spacing_mm=0.1)
        assert r["frame_rate_hz"] == pytest.approx(99999.0)
        assert "exceeds the sensor's live ceiling" in caplog.text

    def test_inconsistent_triple_rejected(self, scanner):
        with pytest.raises(ValueError, match="inconsistent"):
            scanner.solve_scan_rates(
                feed_rate_mm_s=1.0, frame_rate_hz=10.0, y_spacing_mm=5.0
            )

    def test_consistent_triple_accepted(self, scanner):
        r = scanner.solve_scan_rates(
            feed_rate_mm_s=20.0, frame_rate_hz=200.0, y_spacing_mm=0.1
        )
        assert r["y_spacing_mm"] == pytest.approx(0.1)

    @pytest.mark.parametrize(
        "kwargs",
        [{"feed_rate_mm_s": -1.0}, {"frame_rate_hz": 0.0}, {"y_spacing_mm": -0.5}],
    )
    def test_non_positive_values_rejected(self, scanner, kwargs):
        with pytest.raises(ValueError, match="must be positive"):
            scanner.solve_scan_rates(**kwargs)

    def test_aspect_ratio_flags_anisotropic_sampling(self, scanner):
        x_res = scanner._fake.go.spacing_interval
        r = scanner.solve_scan_rates(frame_rate_hz=100.0, y_spacing_mm=x_res * 4)
        assert r["aspect_ratio"] == pytest.approx(4.0)
        assert r["isotropic"] is False

    def test_explicit_x_resolution_overrides_the_sensor(self, scanner):
        r = scanner.solve_scan_rates(frame_rate_hz=100.0, x_resolution_mm=0.5)
        assert r["x_resolution_mm"] == pytest.approx(0.5)
        assert r["y_spacing_mm"] == pytest.approx(0.5)


class TestSaveScan:
    """GocatorScanner.save_scan() format dispatch."""

    def _scanner(self, tmp_path, monkeypatch):
        fake = FakeLib()
        monkeypatch.setattr(
            "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
        )
        return GocatorScanner({"ip": "192.168.1.10", "output_dir": str(tmp_path)})

    def test_default_formats_are_npz_and_laz(self, tmp_path, monkeypatch):
        """CSV used to be in example_08's default set: ~55 s and 1.2 GB for a
        24M-point scan, versus ~0.5 s and 14 MB for LAZ."""
        pytest.importorskip("laspy")
        pytest.importorskip("lazrs")
        written = self._scanner(tmp_path, monkeypatch).save_scan(make_scan())
        assert set(written) == {"npz", "laz"}
        assert all(p.exists() for p in written.values())

    def test_unknown_format_rejected_before_writing_anything(
        self, tmp_path, monkeypatch
    ):
        """Validate up front — a bad name in the list must not leave a
        half-written set of files behind."""
        scanner = self._scanner(tmp_path, monkeypatch)
        with pytest.raises(ValueError, match="Unknown scan format"):
            scanner.save_scan(make_scan(), formats=("npz", "nope"))
        assert list(tmp_path.glob("*")) == []

    def test_bare_string_format_is_one_format_not_its_characters(self, tmp_path, monkeypatch):
        """formats="laz" is a str, which is itself a Sequence[str] — without
        normalizing it, tuple("laz") silently became ('l', 'a', 'z') and
        raised "Unknown scan format: 'l'" instead of saving one LAZ file."""
        pytest.importorskip("laspy")
        pytest.importorskip("lazrs")
        written = self._scanner(tmp_path, monkeypatch).save_scan(make_scan(), formats="laz")
        assert set(written) == {"laz"}

    def test_point_formats_share_one_to_points_call(self, tmp_path, monkeypatch):
        """The flattened array runs to hundreds of MB on a real scan, so it
        must be built once and passed to each writer, not per format."""
        scanner = self._scanner(tmp_path, monkeypatch)
        scan = make_scan()
        calls = {"n": 0}
        original = scan.to_points

        def counting(*a, **kw):
            calls["n"] += 1
            return original(*a, **kw)

        scan.to_points = counting
        scanner.save_scan(scan, formats=("npz", "ply", "csv"))
        assert calls["n"] == 1

    def test_npz_only_skips_building_points_entirely(self, tmp_path, monkeypatch):
        scanner = self._scanner(tmp_path, monkeypatch)
        scan = make_scan()
        scan.to_points = lambda *a, **kw: pytest.fail(
            "npz writes the grid directly; it must not flatten to points"
        )
        scanner.save_scan(scan, formats=("npz",))

    def test_two_scans_in_the_same_second_do_not_collide(self, tmp_path, monkeypatch):
        """Auto-generated names used to have only second resolution — two
        scans saved within the same wall-clock second silently overwrote
        each other. Exercised for real (no name= given), not just checked
        for a '%f' in the format string.

        Resolution is milliseconds, not microseconds (see save_scan()), so a
        short sleep guarantees the two calls land in different milliseconds
        — without it this is a race between two back-to-back in-memory
        writes and the boundary they need to cross.
        """
        import time

        scanner = self._scanner(tmp_path, monkeypatch)
        first = scanner.save_scan(make_scan(), formats=("npz",))
        time.sleep(0.005)
        second = scanner.save_scan(make_scan(), formats=("npz",))
        assert first["npz"] != second["npz"]
        assert first["npz"].exists() and second["npz"].exists()


class TestSurfaceScan:
    def test_to_points_drops_invalid_by_default(self):
        points = make_scan().to_points()
        assert points.shape == (3, 3)
        assert not np.isnan(points).any()

    def test_to_points_can_keep_invalid(self):
        points = make_scan().to_points(drop_invalid=False)
        assert points.shape == (4, 3)

    def test_to_points_pairs_xy_correctly(self):
        """Row index drives Y, column index drives X."""
        points = make_scan().to_points()
        # z=2.0 sits at row 0, col 1 → (x=1.0, y=0.0)
        row = points[np.isclose(points[:, 2], 2.0)][0]
        assert row[0] == pytest.approx(1.0)
        assert row[1] == pytest.approx(0.0)
        # z=4.0 sits at row 1, col 1 → (x=1.0, y=2.0)
        row = points[np.isclose(points[:, 2], 4.0)][0]
        assert row[0] == pytest.approx(1.0)
        assert row[1] == pytest.approx(2.0)

    def test_save_csv_writes_header_and_valid_rows(self, tmp_path):
        path = make_scan().save_csv(tmp_path / "scan.csv")
        lines = path.read_text().strip().splitlines()
        assert lines[0] == "x_mm,y_mm,z_mm"
        assert len(lines) == 4  # header + 3 valid points

    def test_save_ply_ascii_roundtrip(self, tmp_path):
        path = make_scan().save_ply(tmp_path / "scan.ply", binary=False)
        text = path.read_text()
        assert text.startswith("ply\n")
        assert "element vertex 3" in text

    def test_save_ply_binary_size_matches_vertex_count(self, tmp_path):
        path = make_scan().save_ply(tmp_path / "scan.ply", binary=True)
        raw = path.read_bytes()
        header_end = raw.index(b"end_header\n") + len(b"end_header\n")
        assert len(raw) - header_end == 3 * 3 * 4  # 3 points * xyz * float32

    def test_save_npz_preserves_nans_and_grid(self, tmp_path):
        path = make_scan().save_npz(tmp_path / "scan.npz")
        loaded = np.load(path, allow_pickle=True)
        assert loaded["z_mm"].shape == (2, 2)
        assert np.isnan(loaded["z_mm"][1, 0])

    def test_from_npz_round_trips_grid_metadata_and_mounting(self, tmp_path):
        """The only save format with a loader — SurveyRunner discards the
        SurfaceScan once a pass finishes, so .npz is the sole way to get a
        scan back for orient_scan() or any other reprocessing later."""
        mounting = SensorMounting(scan_x="-Y", scan_y="+X", scan_z="+Z")
        scan = SurfaceScan(
            z_mm=np.array([[1.0, 2.0], [np.nan, 4.0]]),
            x_mm=np.array([0.0, 1.0]),
            y_mm=np.array([0.0, 2.0]),
            metadata={"gantry_axis": "X", "gantry_start_mm": 700.0, "gantry_end_mm": 1000.0},
            is_uniform=True,
            mounting=mounting,
        )
        path = scan.save_npz(tmp_path / "scan.npz")
        loaded = SurfaceScan.from_npz(path)

        np.testing.assert_array_equal(loaded.z_mm, scan.z_mm)
        np.testing.assert_array_equal(loaded.x_mm, scan.x_mm)
        np.testing.assert_array_equal(loaded.y_mm, scan.y_mm)
        assert loaded.is_uniform == scan.is_uniform
        assert loaded.mounting.to_dict() == scan.mounting.to_dict()
        assert loaded.metadata["gantry_axis"] == "X"
        assert loaded.metadata["gantry_start_mm"] == 700.0
        assert loaded.metadata["gantry_end_mm"] == 1000.0
        assert "mounting" not in loaded.metadata  # restored to .mounting, not left duplicated
        assert "grid_axes" not in loaded.metadata  # derived, not stored state

    def test_numpy_scalars_in_metadata_survive_a_round_trip(self, tmp_path):
        """repr(np.float64(1.0)) is 'np.float64(1.0)' on numpy 2, which
        literal_eval can't read — a scan aimed with array-derived positions
        (as the notebooks do) must still reload."""
        scan = make_scan()
        scan.metadata.update(gantry_start_mm=np.float64(303.5), gantry_end_mm=np.float32(903.0))
        loaded = SurfaceScan.from_npz(scan.save_npz(tmp_path / "scan.npz"))
        assert loaded.metadata["gantry_start_mm"] == pytest.approx(303.5)
        assert loaded.metadata["gantry_end_mm"] == pytest.approx(903.0)

    def test_from_npz_reads_files_saved_with_numpy_scalar_reprs(self, tmp_path):
        """Scans written before save_npz() converted numpy scalars."""
        scan = make_scan()
        path = tmp_path / "old.npz"
        np.savez_compressed(
            path, z_mm=scan.z_mm, x_mm=scan.x_mm, y_mm=scan.y_mm, is_uniform=scan.is_uniform,
            metadata=np.array(["{'gantry_start_mm': np.float64(303.5), 'mounting': None}"], dtype=object),
        )
        assert SurfaceScan.from_npz(path).metadata["gantry_start_mm"] == pytest.approx(303.5)

    def test_from_npz_default_mounting_round_trips_as_identity(self, tmp_path):
        path = make_scan().save_npz(tmp_path / "scan.npz")
        loaded = SurfaceScan.from_npz(path)
        assert loaded.mounting.is_identity

    def test_to_points_matches_the_meshgrid_path_it_replaced(self):
        """to_points() indexes x/y by valid cell instead of building full
        meshgrids and masking after. Pin the equivalence, since the old way
        is the obviously-correct-but-memory-hungry reference."""
        scan = make_scan()
        expected = np.column_stack(
            [
                np.meshgrid(scan.x_mm, scan.y_mm)[0].ravel(),
                np.meshgrid(scan.x_mm, scan.y_mm)[1].ravel(),
                scan.z_mm.ravel(),
            ]
        )
        expected = expected[~np.isnan(expected[:, 2])]
        np.testing.assert_array_equal(scan.to_points(), expected)

    def test_to_points_honours_dtype(self):
        assert make_scan().to_points(dtype=np.float32).dtype == np.float32
        assert make_scan().to_points().dtype == np.float64

    def test_to_points_on_a_non_uniform_point_cloud(self):
        """A SURFACE_POINT_CLOUD scan carries per-cell 2-D x/y, so those are
        masked directly rather than indexed by row/column."""
        scan = SurfaceScan(
            z_mm=np.array([[1.0, np.nan], [3.0, 4.0]]),
            x_mm=np.array([[10.0, 11.0], [12.0, 13.0]]),
            y_mm=np.array([[20.0, 21.0], [22.0, 23.0]]),
            is_uniform=False,
        )
        points = scan.to_points()
        assert points.shape == (3, 3)
        # The NaN cell (row 0, col 1) and its x/y must both be dropped.
        assert 11.0 not in points[:, 0]
        np.testing.assert_array_equal(points[0], [10.0, 20.0, 1.0])

    def test_save_las_roundtrips_through_laspy(self, tmp_path):
        laspy = pytest.importorskip("laspy")
        scan = make_scan()
        path = scan.save_las(tmp_path / "scan.las")
        back = laspy.read(str(path))
        assert len(back.x) == 3
        got = np.column_stack([back.x, back.y, back.z])
        # Sorted compare: LAS preserves order, but the quantisation makes an
        # exact elementwise compare fragile — assert within the 1e-4 mm scale.
        np.testing.assert_allclose(got, scan.to_points(), atol=1e-4)

    def test_save_las_infers_compression_from_suffix(self, tmp_path):
        pytest.importorskip("lazrs")
        laspy = pytest.importorskip("laspy")
        path = make_scan().save_las(tmp_path / "scan.laz")
        assert path.suffix == ".laz"
        # A readable LAZ proves compression actually engaged.
        assert len(laspy.read(str(path)).x) == 3

    def test_save_las_handles_an_empty_cloud(self, tmp_path):
        """min() over zero points would raise — an all-NaN scan must still
        produce a valid (empty) file rather than blowing up the save."""
        pytest.importorskip("laspy")
        scan = SurfaceScan(
            z_mm=np.full((2, 2), np.nan),
            x_mm=np.array([0.0, 1.0]),
            y_mm=np.array([0.0, 1.0]),
        )
        path = scan.save_las(tmp_path / "empty.las")
        assert path.exists()

    def test_rescale_y_scales_travel_axis(self):
        """Correcting the assumed velocity rescales Y without a re-scan."""
        scan = make_scan(travel_speed_mm_s=10.0)
        rescaled = scan.rescale_y(20.0)
        np.testing.assert_allclose(rescaled.y_mm, [0.0, 4.0])
        np.testing.assert_allclose(rescaled.x_mm, scan.x_mm)
        assert rescaled.metadata["y_rescale_factor"] == pytest.approx(2.0)
        assert rescaled.metadata["travel_speed_mm_s"] == pytest.approx(20.0)

    def test_rescale_y_leaves_original_untouched(self):
        scan = make_scan(travel_speed_mm_s=10.0)
        scan.rescale_y(20.0)
        np.testing.assert_allclose(scan.y_mm, [0.0, 2.0])

    def test_rescale_y_needs_configured_speed(self):
        with pytest.raises(ValueError, match="travel_speed_mm_s"):
            make_scan().rescale_y(20.0)


# ---------------------------------------------------------------------------
# SDK library discovery
# ---------------------------------------------------------------------------


class TestFindLibDir:
    @pytest.fixture(autouse=True)
    def _clear_env(self, monkeypatch):
        """Keep these tests hermetic — a real SDK install must not leak in."""
        monkeypatch.delenv("LAGUNA_GOSDK_LIB_DIR", raising=False)
        monkeypatch.delenv("LAGUNA_GOSDK_DIR", raising=False)

    def _install(self, path):
        """Create `path` (if needed) holding both required libraries."""
        path.mkdir(parents=True, exist_ok=True)
        (path / "libGoSdk.so").touch()
        (path / "libkApi.so").touch()
        return path

    def test_explicit_dir_wins(self, tmp_path):
        assert g.find_lib_dir(str(self._install(tmp_path))) == tmp_path

    def test_env_var_used(self, tmp_path, monkeypatch):
        monkeypatch.setenv("LAGUNA_GOSDK_LIB_DIR", str(self._install(tmp_path)))
        assert g.find_lib_dir() == tmp_path

    def test_sdk_root_env_var_appends_lib_subdir(self, tmp_path, monkeypatch):
        lib_dir = self._install(tmp_path / g._DEFAULT_LIB_SUBDIR)
        monkeypatch.setenv("LAGUNA_GOSDK_DIR", str(tmp_path))
        assert g.find_lib_dir() == lib_dir

    def test_partial_install_not_accepted(self, tmp_path, monkeypatch):
        """libGoSdk.so alone isn't enough — kApi is required too."""
        (tmp_path / "libGoSdk.so").touch()
        monkeypatch.setenv("LAGUNA_GOSDK_LIB_DIR", str(tmp_path))
        # A real install elsewhere must not rescue an explicitly-set bad path.
        monkeypatch.setattr(g, "_DEFAULT_SDK_DIRS", (str(self._install(tmp_path / "real")),))
        with pytest.raises(FileNotFoundError, match="set explicitly"):
            g.find_lib_dir()

    def test_explicit_bad_path_does_not_fall_back_to_defaults(self, tmp_path, monkeypatch):
        """Silently loading a different SDK build than the one asked for is a trap."""
        root = tmp_path / "root"
        self._install(root / g._DEFAULT_LIB_SUBDIR)
        monkeypatch.setattr(g, "_DEFAULT_SDK_DIRS", (str(root),))
        with pytest.raises(FileNotFoundError, match="no default locations were searched"):
            g.find_lib_dir(str(tmp_path / "does-not-exist"))

    def test_defaults_searched_when_nothing_explicit(self, tmp_path, monkeypatch):
        """_DEFAULT_SDK_DIRS entries are SDK roots — the lib subdir is appended."""
        root = tmp_path / "root"
        lib_dir = self._install(root / g._DEFAULT_LIB_SUBDIR)
        monkeypatch.setattr(g, "_DEFAULT_SDK_DIRS", (str(tmp_path / "nope"), str(root)))
        assert g.find_lib_dir() == lib_dir

    def test_error_names_the_build_script(self, monkeypatch, tmp_path):
        monkeypatch.setattr(g, "_DEFAULT_SDK_DIRS", (str(tmp_path / "nope"),))
        with pytest.raises(FileNotFoundError, match="scripts/build_gosdk.sh"):
            g.find_lib_dir()


class TestErrorTypes:
    def test_timeout_status_raises_timeout_subclass(self):
        lib = FakeLib()
        with pytest.raises(g.GoSdkTimeout):
            lib.check("GoSystem_ReceiveData", g.kERROR_TIMEOUT)

    def test_kerror_is_zero_not_falsy_success(self):
        """kOK is 1 and kERROR is 0 — a truthiness check would invert this."""
        lib = FakeLib()
        with pytest.raises(g.GoSdkError):
            lib.check("GoSensor_Connect", g.kERROR)
        assert lib.check("GoSensor_Connect", g.kOK) == g.kOK


# ---------------------------------------------------------------------------
# Profile mode (GO_MODE_PROFILE) — single stationary instantaneous exposure
# ---------------------------------------------------------------------------


def make_profile(**meta) -> GocatorProfile:
    z = np.array([1.0, 2.0, np.nan, 4.0])
    return GocatorProfile(
        z_mm=z, x_mm=np.array([0.0, 1.0, 2.0, 3.0]), metadata=meta, is_uniform=True
    )


class TestProfileMode:
    def test_default_mode_is_surface(self, scanner):
        assert scanner.get_status()["mode"] == "surface"

    def test_invalid_mode_rejected_at_construction(self):
        with pytest.raises(ValueError, match="mode"):
            GocatorScanner({"ip": "1.2.3.4", "mode": "video"})

    def test_configure_rejects_unknown_mode(self, scanner):
        with pytest.raises(ValueError, match="mode"):
            scanner.configure(mode="video")

    def test_configure_profile_sets_scan_mode_and_software_trigger(self, scanner):
        applied = scanner.configure(mode="profile")
        assert scanner._fake.go.scan_mode == g.GO_MODE_PROFILE
        assert scanner._fake.go.trigger_source == g.GO_TRIGGER_SOFTWARE
        assert applied["mode"] == "profile"
        assert applied["trigger_source"] == "software"
        assert scanner.get_status()["mode"] == "profile"

    def test_configure_profile_skips_surface_generation_and_travel_speed(self, scanner):
        scanner.configure(mode="profile")
        names = scanner._fake.call_names()
        for surface_only in (
            "GoSetup_SurfaceGeneration",
            "GoSurfaceGeneration_SetGenerationType",
            "GoSurfaceGenerationFixedLength_SetStartTrigger",
            "GoTransform_SetSpeed",
        ):
            assert surface_only not in names, surface_only

    def test_configure_profile_rejects_fixed_length_mm(self, scanner):
        with pytest.raises(ValueError, match="fixed_length_mm"):
            scanner.configure(mode="profile", fixed_length_mm=100.0)

    def test_configure_profile_rejects_travel_speed(self, scanner):
        with pytest.raises(ValueError, match="travel_speed_mm_s"):
            scanner.configure(mode="profile", travel_speed_mm_s=10.0)

    def test_configure_surface_mode_unaffected(self, scanner):
        """Regression: mode=None (default) must still run the full surface
        recipe — the mode branch must not have swallowed the existing path."""
        scanner.configure()
        names = scanner._fake.call_names()
        assert "GoSurfaceGeneration_SetGenerationType" in names
        assert scanner._fake.go.scan_mode == g.GO_MODE_SURFACE
        assert scanner._fake.go.trigger_source == g.GO_TRIGGER_TIME

    def test_receive_profile_requires_start(self, scanner):
        with pytest.raises(RuntimeError, match=r"call start\(\) before receive_profile"):
            scanner.receive_profile()

    def test_receive_profile_times_out_with_actionable_message(self, scanner):
        scanner._fake.go.datasets = []
        scanner.configure(mode="profile")
        scanner.start()
        with pytest.raises(TimeoutError, match="profile"):
            scanner.receive_profile(timeout_s=0.2)

    def test_scan_profile_uniform_flavor(self, scanner):
        scanner._fake.go.datasets = [[make_uniform_profile_msg(width=6)]]
        profile = scanner.scan_profile(timeout_s=1.0)
        assert isinstance(profile, GocatorProfile)
        assert profile.is_uniform is True
        assert profile.z_mm.shape == (6,)
        assert profile.x_mm.shape == (6,)
        names = scanner._fake.call_names()
        assert "GoSensor_Trigger" in names
        assert "GoSurfaceGeneration_SetGenerationType" not in names
        assert scanner.get_status()["is_running"] is False

    def test_scan_profile_raw_point_cloud_flavor(self, scanner):
        scanner._fake.go.datasets = [[make_profile_point_cloud_msg(n=5)]]
        profile = scanner.scan_profile(timeout_s=1.0)
        assert isinstance(profile, GocatorProfile)
        assert profile.is_uniform is False
        assert profile.z_mm.shape == (5,)
        assert profile.x_mm.shape == (5,)

    def test_scan_profile_carries_scanner_mounting(self, monkeypatch):
        """A profile from a rotated-mount sensor must carry that mounting —
        without it, orient_gocator_profile() (laguna.frames) has no way to
        know sensor X/Z land in different gantry axes."""
        fake = FakeLib()
        monkeypatch.setattr(
            "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
        )
        s = GocatorScanner(
            {
                "ip": "192.168.1.10",
                "mounting": {"scan_x": "-Y", "scan_y": "+X", "scan_z": "+Z"},
            }
        )
        assert s.connect() is True
        fake.go.datasets = [[make_uniform_profile_msg(width=4)]]
        profile = s.scan_profile(timeout_s=1.0)
        assert profile.mounting.gantry_axis_of("scan_x") == "-Y"
        np.testing.assert_array_equal(profile.mounting.matrix, s.mounting.matrix)

    def test_scan_profile_uniform_scaling(self, scanner):
        """value_mm = offset_um/1000 + resolution_nm/1e6 * raw_count."""
        msg = make_uniform_profile_msg(width=4, z_res=1000, z_off=500, x_res=125_000)
        scanner._fake.go.datasets = [[msg]]
        profile = scanner.scan_profile(timeout_s=1.0)
        expected_z = 500 / 1000 + 1000 / 1e6 * np.arange(4)
        np.testing.assert_allclose(profile.z_mm, expected_z)
        expected_x = 125_000 / 1e6 * np.arange(4)
        np.testing.assert_allclose(profile.x_mm, expected_x)

    def test_scan_profile_uniform_nan_at_invalid_sentinel(self, scanner):
        msg = make_uniform_profile_msg(width=4)
        msg["data"] = np.array([0, 1, -32768, 3], dtype=np.int16)
        scanner._fake.go.datasets = [[msg]]
        profile = scanner.scan_profile(timeout_s=1.0)
        assert np.isnan(profile.z_mm).tolist() == [False, False, True, False]

    def test_scan_profile_point_cloud_scaling(self, scanner):
        msg = make_profile_point_cloud_msg(n=3, z_res=2000, z_off=100, x_res=125_000)
        scanner._fake.go.datasets = [[msg]]
        profile = scanner.scan_profile(timeout_s=1.0)
        # x raw counts are 0,1,2 (offset 0); y (height) raw counts are 10,11,12
        expected_x = 125_000 / 1e6 * np.array([0, 1, 2])
        expected_z = 100 / 1000 + 2000 / 1e6 * np.array([10, 11, 12])
        np.testing.assert_allclose(profile.x_mm, expected_x)
        np.testing.assert_allclose(profile.z_mm, expected_z)

    def test_scan_profile_stamp_metadata_attached(self, scanner):
        scanner._fake.go.datasets = [[make_stamp_msg(), make_uniform_profile_msg()]]
        profile = scanner.scan_profile(timeout_s=1.0)
        assert profile.metadata["frame_index"] == 7
        assert profile.metadata["timestamp_us"] == pytest.approx(1000.0)


class TestSaveProfile:
    """GocatorScanner.save_profile() format dispatch."""

    def _scanner(self, tmp_path, monkeypatch):
        fake = FakeLib()
        monkeypatch.setattr(
            "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
        )
        return GocatorScanner({"ip": "192.168.1.10", "output_dir": str(tmp_path)})

    def test_default_formats_are_npz_and_csv(self, tmp_path, monkeypatch):
        written = self._scanner(tmp_path, monkeypatch).save_profile(make_profile())
        assert set(written) == {"npz", "csv"}
        assert all(p.exists() for p in written.values())

    def test_unknown_format_rejected(self, tmp_path, monkeypatch):
        scanner = self._scanner(tmp_path, monkeypatch)
        with pytest.raises(ValueError, match="Unknown profile format"):
            scanner.save_profile(make_profile(), formats=("npz", "nope"))
        assert list(tmp_path.glob("*")) == []

    def test_no_las_or_ply_support(self, tmp_path, monkeypatch):
        """A single X-Z line has no meaningful 3-D point-cloud
        representation — LAS/PLY are deliberately not offered."""
        scanner = self._scanner(tmp_path, monkeypatch)
        with pytest.raises(ValueError, match="Unknown profile format"):
            scanner.save_profile(make_profile(), formats=("ply",))

    def test_npz_round_trip(self, tmp_path, monkeypatch):
        scanner = self._scanner(tmp_path, monkeypatch)
        profile = make_profile(exposure_us=200)
        written = scanner.save_profile(profile, formats=("npz",))
        loaded = GocatorProfile.from_npz(written["npz"])
        np.testing.assert_array_equal(loaded.z_mm, profile.z_mm)
        np.testing.assert_array_equal(loaded.x_mm, profile.x_mm)
        assert loaded.is_uniform == profile.is_uniform
        assert loaded.metadata == profile.metadata


class TestAcquireDispatch:
    """acquire() dispatches on self.mode — see GocatorScanner.acquire()."""

    def _connected(self, tmp_path, monkeypatch, **config):
        fake = FakeLib()
        monkeypatch.setattr(
            "laguna.scanner.gocator.GoSdkLib", lambda lib_dir=None: fake
        )
        s = GocatorScanner(
            {"ip": "192.168.1.10", "output_dir": str(tmp_path), **config}
        )
        assert s.connect() is True
        s._fake = fake
        return s

    def test_profile_mode_dispatches_without_a_gantry(self, tmp_path, monkeypatch):
        s = self._connected(tmp_path, monkeypatch, mode="profile")
        s._fake.go.datasets = [[make_uniform_profile_msg(width=4)]]
        result = s.acquire()  # no gantry passed — must not raise
        assert isinstance(result, GocatorProfile)

    def test_profile_mode_saves_when_formats_given(self, tmp_path, monkeypatch):
        s = self._connected(
            tmp_path, monkeypatch, mode="profile", scan={"formats": "npz"}
        )
        s._fake.go.datasets = [[make_uniform_profile_msg(width=4)]]
        s.acquire()
        assert list(tmp_path.glob("*.npz"))

    def test_profile_mode_raises_if_not_connected(self, tmp_path):
        s = GocatorScanner(
            {"ip": "192.168.1.10", "mode": "profile", "output_dir": str(tmp_path)}
        )
        with pytest.raises(ScanNotPossibleError, match="not connected"):
            s.acquire()

    def test_surface_mode_still_requires_a_scan_spec(self, scanner):
        """Regression: splitting acquire() into _acquire_surface() must not
        change surface mode's existing no-spec/no-gantry behavior."""
        with pytest.raises(ScanNotPossibleError, match="scan:"):
            scanner.acquire()


# ---------------------------------------------------------------------------
# refresh(): the SDK serves get_* from a local cache loaded at connect()
# ---------------------------------------------------------------------------


def _gui_edits_on_refresh(scanner, **area):
    """Make the fake sensor apply `area` (mm) to its cache on GoSensor_Refresh.

    Stands in for a change made in the web GUI after connect(): invisible to
    the SDK's cached copy until GoSensor_Refresh re-reads it.
    """
    go = scanner._fake.go

    def refresh(sensor):
        scanner._fake.calls.append(("GoSensor_Refresh", (sensor,)))
        go.active_area.update(area)
        return g.kOK

    go.GoSensor_Refresh = refresh


class TestRefresh:
    """Public get_*/set_* re-sync from the sensor first; internals never do."""

    def _count(self, scanner, name="GoSensor_Refresh"):
        return scanner._fake.call_names().count(name)

    def test_get_active_area_sees_a_gui_change_made_after_connect(self, scanner):
        _gui_edits_on_refresh(scanner, height=321.0)
        assert scanner.get_active_area()["height_mm"] == pytest.approx(321.0)

    @pytest.mark.parametrize(
        "getter",
        ["get_active_area", "get_subsampling", "get_spacing_interval",
         "get_filters", "get_frame_rate"],
    )
    def test_every_get_refreshes_before_reading(self, scanner, getter):
        scanner._fake.calls.clear()
        getattr(scanner, getter)()
        names = scanner._fake.call_names()
        assert names[0] == "GoSensor_Refresh"
        assert names.count("GoSensor_Refresh") == 1

    def test_set_refreshes_once_at_the_start_not_in_its_own_readback(self, scanner):
        """set_*'s post-write read-back must not refresh: that would discard
        the write it is reporting on (flush=False has not pushed it yet)."""
        scanner._fake.calls.clear()
        scanner.set_active_area(height=200.0)
        names = scanner._fake.call_names()
        assert names.count("GoSensor_Refresh") == 1
        assert names.index("GoSensor_Refresh") < names.index("GoSetup_SetActiveAreaHeight")
        assert scanner._fake.go.active_area["height"] == pytest.approx(200.0)

    def test_staged_unflushed_edits_are_not_discarded_by_a_get(self, scanner, caplog):
        scanner.set_active_area(height=200.0, flush=False)
        scanner._fake.calls.clear()
        with caplog.at_level(logging.WARNING):
            area = scanner.get_active_area()
        assert self._count(scanner) == 0
        assert area["height_mm"] == pytest.approx(200.0)
        assert "unflushed" in caplog.text

    def test_discard_unflushed_forces_the_refresh(self, scanner):
        scanner.set_active_area(height=200.0, flush=False)
        scanner._fake.calls.clear()
        assert scanner.refresh() is False
        assert scanner.refresh(discard_unflushed=True) is True
        assert self._count(scanner) == 1
        assert scanner._unflushed is False

    def test_flush_clears_the_pending_flag(self, scanner):
        scanner.set_active_area(height=200.0, flush=False)
        assert scanner._unflushed is True
        scanner.set_active_area(width=1000.0)          # flush=True pushes both
        assert scanner._unflushed is False

    def test_no_refresh_while_acquiring(self, scanner):
        scanner._is_running = True
        scanner._fake.calls.clear()
        assert scanner.refresh() is False
        scanner.get_active_area()
        assert self._count(scanner) == 0

    def test_refresh_requires_a_connection(self):
        s = GocatorScanner({"ip": "192.168.1.10"})
        with pytest.raises(RuntimeError):
            s.refresh()

    def test_configure_refreshes_once_before_its_first_write(self, scanner):
        scanner._fake.calls.clear()
        scanner.configure(active_area={"height": 300.0}, frame_rate_hz=100.0)
        names = scanner._fake.call_names()
        assert names.count("GoSensor_Refresh") == 1
        first_write = min(i for i, n in enumerate(names) if n.startswith("GoSetup_Set"))
        assert names.index("GoSensor_Refresh") < first_write
        assert scanner._unflushed is False

    def test_configure_is_authoritative_over_a_gui_edit_it_specifies(self, scanner):
        """A GUI edit to a field the config sets is overwritten by the config;
        a field the config leaves alone keeps the sensor's (GUI) value."""
        _gui_edits_on_refresh(scanner, height=999.0, width=777.0)
        scanner.configure(active_area={"height": 200.0})
        area = scanner._fake.go.active_area
        assert area["height"] == pytest.approx(200.0)   # config wins
        assert area["width"] == pytest.approx(777.0)    # untouched: GUI value survives

    def test_a_failed_configure_discards_its_partial_edits(self, scanner):
        scanner._fake.calls.clear()
        with pytest.raises(ValueError, match="outside the sensor's current supported"):
            scanner.configure(active_area={"height": 200.0}, frame_rate_hz=1e9)
        assert scanner._unflushed is False
        # once at the start, once to discard the half-applied cache
        assert self._count(scanner) == 2

    def test_configure_argument_errors_still_raise_when_disconnected(self):
        s = GocatorScanner({"ip": "192.168.1.10"})
        with pytest.raises(ValueError, match="mutually exclusive"):
            s.configure(frame_rate_hz=100.0, frame_rate_max=True)


class TestGetStatusRefreshes:
    def test_status_reflects_a_gui_change_made_after_connect(self, scanner):
        _gui_edits_on_refresh(scanner, height=321.0)
        area = scanner.get_status()["sensor_active_area_mm"]
        assert area["height"] == pytest.approx(321.0)

    def test_status_refreshes_before_taking_handles(self, scanner):
        scanner._fake.calls.clear()
        scanner.get_status()
        names = scanner._fake.call_names()
        assert names.index("GoSensor_Refresh") < names.index("GoSensor_Setup") if "GoSensor_Setup" in names else True
        assert names[0] == "GoSensor_Refresh"

    def test_status_does_not_refresh_mid_scan(self, scanner):
        scanner._is_running = True
        scanner._fake.calls.clear()
        scanner.get_status()
        assert "GoSensor_Refresh" not in scanner._fake.call_names()


class TestScanResyncsGantryPosition:
    """scan_with_gantry() moves the axis directly, bypassing the G-code
    executor that keeps the gantry's planning position honest — so the next
    move_to() used to plan from the pre-scan position (a move back to the
    start silently no-opped, and was fence-checked along the wrong path)."""

    def _scan(self, scanner, gantry, **kw):
        scanner._fake.go.datasets = [[make_surface_msg()]]
        return scanner.scan_with_gantry(
            gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0, settle_s=0.0, **kw
        )

    def test_waits_for_the_move_then_resyncs(self, scanner):
        gantry = FakeGantry()
        self._scan(scanner, gantry)
        assert gantry.order == ["is_move_finished", "resync"]

    def test_resyncs_even_when_the_scan_fails(self, scanner):
        gantry = FakeGantry()
        scanner._fake.go.datasets = []            # nothing to receive -> times out
        with pytest.raises(Exception):
            scanner.scan_with_gantry(
                gantry, axis="X", end_mm=200.0, feed_rate_mm_s=20.0,
                settle_s=0.0, timeout_s=0.05,
            )
        assert gantry.order[-1] == "resync"

    def test_a_failed_resync_does_not_mask_the_scan(self, scanner, caplog):
        gantry = FakeGantry()
        gantry.resync_error = RuntimeError("link down")
        with caplog.at_level(logging.WARNING):
            scan = self._scan(scanner, gantry)
        assert scan is not None
        assert "Could not resync gantry position" in caplog.text

    def test_a_gantry_without_resync_still_scans(self, scanner):
        """Not every gantry double (or older gantry) has resync_position()."""

        class NoResyncGantry(FakeGantry):
            @property
            def resync_position(self):
                raise AttributeError("resync_position")

        assert self._scan(scanner, NoResyncGantry()) is not None


class TestAlignment:
    """The web UI alignment transform, read back from the sensor."""

    def test_get_alignment_reads_transform_with_go_role_main(self, scanner):
        al = scanner.get_alignment()
        assert al["y_angle_deg"] == pytest.approx(2.0)
        assert al["x_mm"] == pytest.approx(10.0)
        assert al["z_mm"] == pytest.approx(-20.0)
