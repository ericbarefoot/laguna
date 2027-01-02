"""Gocator laser scanner subsystem.

The sensor connects to the lab computer by Ethernet and has no encoder. A
surface scan relies on the gantry moving at a known, constant speed: the
gantry starts, a software trigger starts the capture, and the sensor spaces
rows by the travel speed it was given.
"""

from __future__ import annotations

import ctypes
import logging
import time
from ctypes import byref
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, Optional

import numpy as np

if TYPE_CHECKING:
    from ..config import Config
    from ..robot.macron.controller import GantryController

from . import gosdk as _g
from .gosdk import GoSdkError, GoSdkLib, GoSdkTimeout
from ..robot.macron.commands import poll_until_move_finished
from ..robot.motion_arbiter import DEFAULT_ARBITER
from .mounting import SensorMounting
from .pointcloud import (
    SurfaceScan,
    surface_point_cloud_to_scan,
    uniform_surface_to_scan,
)
from .profile import (
    GocatorProfile,
    profile_point_cloud_to_scan,
    uniform_profile_to_scan,
)
# The configuration half of this subsystem lives in settings.py; it is mixed
# in below so the public API is unchanged. FILTER_NAMES and
# UniformSpacingRequiredError are re-exported here because callers and tests
# have always imported them from this module.
from .settings import (  # noqa: F401  (re-exported for backwards compatibility)
    FILTER_NAMES,
    GocatorSettingsMixin,
    UniformSpacingRequiredError,
    _name,
)

logger = logging.getLogger(__name__)

#: Upper bound accepted for ``trigger_delay_s``. Real motion-start latencies are
#: tens to a few hundred ms; anything near a second is a settle time mistaken
#: for a latency and would silently shift every scan by a hundred mm.
_MAX_TRIGGER_DELAY_S = 1.0

#: Default poll timeout for GoSystem_ReceiveData, in seconds. The SDK samples
#: use 20 s; a scan pass is bounded by the gantry move, so callers normally
#: pass an explicit timeout derived from distance/feed rate.
DEFAULT_RECEIVE_TIMEOUT_S = 20.0

# Enum value -> label, so get_status() reads as words rather than magic ints.
_SCAN_MODES = {0: "video", 1: "range", 2: "profile", 3: "surface"}
_TRIGGER_SOURCES = {0: "time", 1: "encoder", 2: "input", 3: "software"}
_GENERATION_TYPES = {
    0: "continuous",
    1: "fixed_length",
    2: "variable_length",
    3: "rotational",
}
_START_TRIGGERS = {0: "sequential", 1: "digital", 2: "software"}


class ScanNotPossibleError(RuntimeError):
    """A scan cannot run, because of the configuration or the connections.

    Raised before any motion, so that missing data is noticed at once.
    """


class GocatorScanner(GocatorSettingsMixin):
    """LMI Gocator line scanner.

    `acquire()` and `scan_with_gantry()` move the gantry and return a
    `SurfaceScan`. `scan()` and `scan_profile()` capture without moving anything.

    A pause, stop or estop discards a surface that is still being captured,
    because a pass cut short is distorted. The gantry is halted separately.

    Attributes:
        subsystem_name: `"gocator"`.
    """

    subsystem_name = "gocator"

    def __init__(self, config: Dict[str, Any]):
        """Configure the scanner without connecting.

        Args:
            config: The `gocator` config section. Main keys:

                - `ip`: sensor address.
                - `mode`: `surface` or `profile`.
                - `travel_speed_mm_s`, `frame_rate_hz`, `frame_rate_max`,
                  `exposure_us`, `fixed_length_mm`, `uniform_spacing`,
                  `active_area`, `subsampling`, `spacing_interval`, `filters`: see
                  `configure()`.
                - `mounting`: see `SensorMounting`.
                - `scan`: defaults for `acquire()` and `scan_with_gantry()`.
                - `trigger_delay_s`: measured delay before the gantry moves, 0 to 1 s.
                - `output_dir`: folder for saved scans.
                - `sdk_lib_dir`: folder with the SDK libraries.
                - `data_capacity_bytes`: size of the SDK's data buffer.
                - `simulated`: True to return synthetic data.

        Raises:
            ValueError: If the mode, the mounting or the trigger delay is invalid.
        """
        self._mode = config.get("mode", "surface")
        if self._mode not in ("surface", "profile"):
            raise ValueError(
                f"gocator config mode={self._mode!r} — must be 'surface' or "
                "'profile'."
            )
        self._ip = config.get("ip", "192.168.1.10")
        self._travel_speed_mm_s = config.get("travel_speed_mm_s")
        self._frame_rate_hz = config.get("frame_rate_hz")
        self._frame_rate_max = bool(config.get("frame_rate_max", False))
        self._exposure_us = config.get("exposure_us")
        self._fixed_length_mm = config.get("fixed_length_mm")
        self._uniform_spacing = config.get("uniform_spacing")
        self._active_area = config.get("active_area") or None
        # How the sensor sits on the gantry. Identity unless configured, so
        # existing setups are unaffected — see laguna.scanner.mounting.
        self._mounting = SensorMounting.from_config(config.get("mounting"))
        self._subsampling = config.get("subsampling") or None
        self._spacing_interval = config.get("spacing_interval") or None
        self._filters = config.get("filters") or None
        #: Scan spec for the zero-arg acquire() entry point — see that method.
        self._scan_spec = config.get("scan") or None
        #: Extra wait before the software trigger of a gantry pass, covering the
        #: time between commanding the move and the axis actually moving. See
        #: ``scan_with_gantry()``; calibrate it with
        #: :func:`laguna.scanner.trigger_delay.fit_trigger_delay`.
        self._trigger_delay_s = float(config.get("trigger_delay_s", 0.0))
        if not 0.0 <= self._trigger_delay_s <= _MAX_TRIGGER_DELAY_S:
            raise ValueError(
                f"gocator trigger_delay_s={self._trigger_delay_s} — must be between 0 and "
                f"{_MAX_TRIGGER_DELAY_S} s (a measured motion-start latency, not a settle time)"
            )
        self._data_capacity_bytes = config.get("data_capacity_bytes")
        self._sdk_lib_dir = config.get("sdk_lib_dir")
        #: Rehearsal mode — synthetic surfaces, no SDK and no sensor.
        self._simulated = bool(config.get("simulated", False))
        self._output_dir = Path(config.get("output_dir", "./data/scans"))

        self._lib: Optional[GoSdkLib] = None
        self._api = None      # kAssembly handle from GoSdk_Construct
        self._system = None   # GoSystem handle
        self._sensor = None   # GoSensor handle
        self._is_connected = False
        self._is_running = False
        self._scan_count = 0
        self._last_scan_meta: Dict[str, Any] = {}
        self._last_saved_path: Optional[str] = None
        #: Run id / runtime injected by FlumeLab so saved scans can be tied
        #: back to the experiment that produced them — see laguna.run_context.
        self._run_stamp: Dict[str, Any] = {}

    @property
    def trigger_delay_s(self) -> float:
        """Extra wait before the trigger of a gantry pass, in seconds."""
        return self._trigger_delay_s

    @property
    def configured_feed_rate_mm_s(self) -> Optional[float]:
        """Feed rate from the `scan` config, in mm/s, or None."""
        rate = (self._scan_spec or {}).get("feed_rate_mm_s")
        return None if rate is None else float(rate)

    @property
    def mounting(self) -> SensorMounting:
        """How the sensor's axes map to the gantry's."""
        return self._mounting

    # ------------------------------------------------------------------
    # Subsystem lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        """Load the SDK and connect to the sensor. Does nothing if connected.

        Returns:
            True if connected. False if the SDK is missing or the sensor cannot be
            reached; the reason is logged.
        """
        if self._is_connected:
            return True
        try:
            if self._simulated:
                from .simulation import SimulatedGoSdkLib

                self._lib = SimulatedGoSdkLib()
                logger.info("Gocator running SIMULATED — no SDK, no sensor")
            else:
                self._lib = GoSdkLib(self._sdk_lib_dir)
                logger.info("Loaded GoSdk from %s", self._lib.lib_dir)

            api = _g.kObject()
            self._lib.call("GoSdk_Construct", byref(api))
            self._api = api

            system = _g.kObject()
            self._lib.call("GoSystem_Construct", byref(system), None)
            self._system = system

            address = self._lib.parse_ip(self._ip)
            sensor = _g.kObject()
            self._lib.call(
                "GoSystem_FindSensorByIpAddress",
                self._system,
                byref(address),
                byref(sensor),
            )
            self._sensor = sensor

            self._lib.call("GoSensor_Connect", self._sensor)

            if self._data_capacity_bytes:
                self._lib.call(
                    "GoSystem_SetDataCapacity",
                    self._system,
                    _g.kSize(int(self._data_capacity_bytes)),
                )

            self._is_connected = True
            logger.info("Connected to Gocator at %s", self._ip)
            return True
        except (FileNotFoundError, GoSdkError, OSError, AttributeError) as e:
            # AttributeError covers a symbol this SDK build doesn't export —
            # gosdk._declare() tolerates that at load time, so the failure
            # surfaces here at first call instead.
            logger.warning("Gocator connect failed (%s): %s", type(e).__name__, e)
            self._teardown()
            return False

    def disconnect(self) -> None:
        """Stop any acquisition and release the SDK. Errors are only logged."""
        if self._is_running:
            try:
                self._end_acquisition()
            except GoSdkError as e:
                logger.warning("Error stopping Gocator during disconnect: %s", e)
        if self._lib and self._sensor is not None:
            try:
                self._lib.call("GoSensor_Disconnect", self._sensor)
            except GoSdkError as e:
                logger.warning("Error disconnecting Gocator sensor: %s", e)
        self._teardown()
        logger.info("Disconnected from Gocator")

    def _teardown(self) -> None:
        """Release the SDK handles and mark the scanner disconnected."""
        if self._lib:
            for handle_attr in ("_system", "_api"):
                handle = getattr(self, handle_attr)
                if handle is not None:
                    try:
                        self._lib.go.GoDestroy(handle)
                    except Exception as e:  # pragma: no cover - teardown path
                        logger.debug("GoDestroy(%s) failed: %s", handle_attr, e)
        self._sensor = None   # owned by the system, not separately destroyed
        self._system = None
        self._api = None
        self._lib = None
        self._is_connected = False
        self._is_running = False
        self._unflushed = False

    def get_status(self) -> Dict[str, Any]:
        """Report the scanner's state and, when connected, the sensor's settings.

        Returns:
            Dict with the connection and acquisition state, the scan count, the
            settings in use and the metadata of the last scan. When connected, keys
            that start with `sensor_` hold live values. If they could not be read,
            `status_read_error` says why.
        """
        status: Dict[str, Any] = {
            "is_connected": self._is_connected,
            "is_running": self._is_running,
            "mode": self._mode,
            "ip": self._ip,
            "scan_count": self._scan_count,
            "travel_speed_mm_s": self._travel_speed_mm_s,
            "frame_rate_hz": self._frame_rate_hz,
            "frame_rate_max": self._frame_rate_max,
            "fixed_length_mm": self._fixed_length_mm,
            "uniform_spacing": self._uniform_spacing,
            "last_scan": self._last_scan_meta or None,
        }
        if self._is_connected and self._lib:
            try:
                self.refresh()   # before taking handles: a refresh may replace them
                setup = self._lib.handle("GoSensor_Setup", self._sensor)
                transform = self._lib.handle("GoSensor_Transform", self._sensor)
                surface = self._lib.handle("GoSetup_SurfaceGeneration", setup)
                status.update(
                    {
                        "sensor_travel_speed_mm_s": float(
                            self._lib.go.GoTransform_Speed(transform)
                        ),
                        "sensor_frame_rate_hz": float(
                            self._lib.go.GoSetup_FrameRate(setup)
                        ),
                        "sensor_frame_rate_max_hz": float(
                            self._lib.go.GoSetup_FrameRateLimitMax(setup)
                        ),
                        "sensor_scan_mode": _name(
                            _SCAN_MODES, self._lib.go.GoSetup_ScanMode(setup)
                        ),
                        "sensor_trigger_source": _name(
                            _TRIGGER_SOURCES, self._lib.go.GoSetup_TriggerSource(setup)
                        ),
                        # The two settings that actually define the encoderless
                        # recipe — worth seeing at a glance, not just inferring.
                        "sensor_surface_generation": _name(
                            _GENERATION_TYPES,
                            self._lib.go.GoSurfaceGeneration_GenerationType(surface),
                        ),
                        "sensor_start_trigger": _name(
                            _START_TRIGGERS,
                            self._lib.go.GoSurfaceGenerationFixedLength_StartTrigger(
                                surface
                            ),
                        ),
                        "sensor_fixed_length_mm": float(
                            self._lib.go.GoSurfaceGenerationFixedLength_Length(surface)
                        ),
                        # The active area governs the frame-rate ceiling
                        # reported just above, so show them together.
                        "sensor_active_area_mm": {
                            f: round(
                                float(
                                    getattr(
                                        self._lib.go,
                                        f"GoSetup_ActiveArea{f.capitalize()}",
                                    )(setup, _g.k32s(_g.GO_ROLE_MAIN))
                                ),
                                3,
                            )
                            for f in self._ACTIVE_AREA_FIELDS
                        },
                    }
                )
            except GoSdkError as e:
                status["status_read_error"] = str(e)
        return status

    # ------------------------------------------------------------------
    # Configuration
    # ------------------------------------------------------------------


    def _require_connected(self) -> GoSdkLib:
        if not self._is_connected or self._lib is None:
            raise RuntimeError(
                "GocatorScanner is not connected — call connect() first"
            )
        return self._lib


    # ------------------------------------------------------------------
    # Scan lifecycle
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Open the data channel and wait for a trigger.

        Raises:
            RuntimeError: If not connected.
            GoSdkError: If the sensor refuses.
        """
        lib = self._require_connected()
        lib.call("GoSystem_EnableData", self._system, _g.kBool(_g.kTRUE))
        lib.call("GoSystem_Start", self._system)
        self._is_running = True
        logger.info("Gocator acquisition started (awaiting software trigger)")

    def trigger(self) -> None:
        """Fire the software trigger.

        Raises:
            RuntimeError: If not connected, or if `start()` was not called.
            GoSdkError: If the sensor refuses.
        """
        lib = self._require_connected()
        if not self._is_running:
            raise RuntimeError("call start() before trigger()")
        lib.call("GoSensor_Trigger", self._sensor)
        logger.info("Gocator software trigger fired")

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------

    def _end_acquisition(self) -> None:
        """Close the data channel after a finished scan.

        Does nothing if no acquisition is running. Errors are only logged.
        """
        if not self._is_running:
            return
        try:
            if self._lib is not None and self._system is not None:
                self._lib.call("GoSystem_Stop", self._system)
        except Exception as exc:
            logger.warning("Error closing the Gocator data channel: %s", exc)
        finally:
            self._is_running = False

    def _abort_acquisition(self) -> Optional[str]:
        """Cut an acquisition short for a safety verb. Never raises.

        Returns:
            A note that a partial surface was discarded, or None if no acquisition was
            running.
        """
        if not self._is_running:
            return None
        note = (
            "DISCARDED a part-captured surface — a pass interrupted mid-travel "
            "is distorted along Y (Y spacing assumes constant velocity), so it "
            "is not usable data. No scan file was written for this attempt."
        )
        logger.warning("Gocator: %s", note)
        try:
            if self._lib is not None and self._system is not None:
                self._lib.call("GoSystem_Stop", self._system)
        except Exception as exc:
            logger.error("Could not stop Gocator acquisition: %s", exc)
            note += f" (acquisition may still be running: {exc})"
        finally:
            self._is_running = False
        return note

    def pause(self) -> Optional[str]:
        """Discard any surface being captured.

        Returns:
            A note about discarded data, otherwise None.
        """
        return self._abort_acquisition()

    def resume(self) -> Optional[str]:
        """Do nothing. A discarded scan is not repeated.

        Returns:
            None.
        """
        return None

    def stop(self) -> Optional[str]:
        """Discard any surface being captured.

        Returns:
            A note about discarded data, otherwise None.
        """
        return self._abort_acquisition()

    def estop(self) -> Optional[str]:
        """Discard any surface being captured.

        Returns:
            A note about discarded data, otherwise None.
        """
        return self._abort_acquisition()

    def receive_surface(
        self,
        timeout_s: float = DEFAULT_RECEIVE_TIMEOUT_S,
        metadata: Optional[Dict[str, Any]] = None,
    ) -> SurfaceScan:
        """Wait for the next surface.

        Args:
            timeout_s: Longest wait in seconds.
            metadata: Extra metadata to store with the scan.

        Returns:
            The scan.

        Raises:
            RuntimeError: If not connected, or if `start()` was not called.
            TimeoutError: If no surface arrives in time.
        """
        lib = self._require_connected()
        if not self._is_running:
            raise RuntimeError("call start() before receive_surface()")

        deadline = time.monotonic() + timeout_s
        stamps: Dict[str, Any] = {}

        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"No Gocator surface message within {timeout_s:.1f} s. "
                    "Check that the software trigger fired, that "
                    "fixed_length_mm is reachable at the configured travel "
                    "speed, and that the gantry actually moved."
                )

            dataset = _g.kObject()
            try:
                lib.call(
                    "GoSystem_ReceiveData",
                    self._system,
                    byref(dataset),
                    _g.k64u(int(remaining * 1_000_000)),  # SDK wants µs
                )
            except GoSdkTimeout:
                continue

            try:
                scan = self._extract_surface(dataset, stamps, metadata)
            finally:
                lib.go.GoDestroy(dataset)

            if scan is not None:
                self._scan_count += 1
                self._last_scan_meta = dict(scan.metadata)
                return scan

    def _extract_surface(
        self,
        dataset,
        stamps: Dict[str, Any],
        metadata: Optional[Dict[str, Any]],
    ) -> Optional[SurfaceScan]:
        """Take the first surface from a batch of SDK messages.

        Args:
            dataset: SDK dataset handle.
            stamps: Time and frame details collected so far. Updated in place.
            metadata: Extra metadata to store.

        Returns:
            The scan, or None if the batch holds no surface.
        """
        lib = self._lib
        assert lib is not None
        go = lib.go

        count = int(go.GoDataSet_Count(dataset))
        for i in range(count):
            msg = go.GoDataSet_At(dataset, _g.kSize(i))
            if not msg:
                continue
            msg = ctypes.c_void_p(msg)
            msg_type = int(go.GoDataMsg_Type(msg))

            if msg_type == _g.GO_DATA_MESSAGE_TYPE_STAMP:
                stamps.update(self._read_first_stamp(msg))
                continue

            if msg_type in (
                _g.GO_DATA_MESSAGE_TYPE_UNIFORM_SURFACE,
                _g.GO_DATA_MESSAGE_TYPE_SURFACE_POINT_CLOUD,
            ):
                meta: Dict[str, Any] = {
                    "ip": self._ip,
                    "travel_speed_mm_s": self._travel_speed_mm_s,
                    "frame_rate_hz": self._frame_rate_hz,
                    "fixed_length_mm": self._fixed_length_mm,
                    "exposure_us": self._exposure_us,
                    "received_wall_time": time.time(),
                }
                meta.update(stamps)
                if metadata:
                    meta.update(metadata)

                if msg_type == _g.GO_DATA_MESSAGE_TYPE_UNIFORM_SURFACE:
                    return uniform_surface_to_scan(lib, msg, meta, self._mounting)
                return surface_point_cloud_to_scan(lib, msg, meta, self._mounting)

        return None

    def _read_first_stamp(self, msg) -> Dict[str, Any]:
        """Read the time and frame number from a stamp message.

        Args:
            msg: Handle of a stamp message.

        Returns:
            Dict with `frame_index`, `timestamp_us` and `ptp_time_us` (µs). Empty if
            it cannot be read.
        """
        lib = self._lib
        assert lib is not None
        try:
            if int(lib.go.GoStampMsg_Count(msg)) == 0:
                return {}
            stamp_ptr = lib.go.GoStampMsg_At(msg, _g.kSize(0))
            if not stamp_ptr:
                return {}
            stamp = stamp_ptr[0]
            return {
                "frame_index": int(stamp.frameIndex),
                # Header: true µs = timestamp / 1.024
                "timestamp_us": int(stamp.timestamp) / 1.024,
                "ptp_time_us": int(stamp.ptpTime),
            }
        except Exception as e:  # pragma: no cover - stamp is nice-to-have
            logger.debug("Could not read stamp: %s", e)
            return {}

    def receive_profile(
        self,
        timeout_s: float = DEFAULT_RECEIVE_TIMEOUT_S,
        metadata: Optional[Dict[str, Any]] = None,
    ) -> GocatorProfile:
        """Wait for the next profile.

        Args:
            timeout_s: Longest wait in seconds.
            metadata: Extra metadata to store with the profile.

        Returns:
            The profile.

        Raises:
            RuntimeError: If not connected, or if `start()` was not called.
            TimeoutError: If no profile arrives in time.
        """
        lib = self._require_connected()
        if not self._is_running:
            raise RuntimeError("call start() before receive_profile()")

        deadline = time.monotonic() + timeout_s
        stamps: Dict[str, Any] = {}

        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"No Gocator profile message within {timeout_s:.1f} s. "
                    "Check that mode='profile' was configured and that "
                    "trigger() was called."
                )

            dataset = _g.kObject()
            try:
                lib.call(
                    "GoSystem_ReceiveData",
                    self._system,
                    byref(dataset),
                    _g.k64u(int(remaining * 1_000_000)),  # SDK wants µs
                )
            except GoSdkTimeout:
                continue

            try:
                profile = self._extract_profile(dataset, stamps, metadata)
            finally:
                lib.go.GoDestroy(dataset)

            if profile is not None:
                self._scan_count += 1
                self._last_scan_meta = dict(profile.metadata)
                return profile

    def _extract_profile(
        self,
        dataset,
        stamps: Dict[str, Any],
        metadata: Optional[Dict[str, Any]],
    ) -> Optional[GocatorProfile]:
        """Take the first profile from a batch of SDK messages.

        Args:
            dataset: SDK dataset handle.
            stamps: Time and frame details collected so far. Updated in place.
            metadata: Extra metadata to store.

        Returns:
            The profile, or None if the batch holds no profile.
        """
        lib = self._lib
        assert lib is not None
        go = lib.go

        count = int(go.GoDataSet_Count(dataset))
        for i in range(count):
            msg = go.GoDataSet_At(dataset, _g.kSize(i))
            if not msg:
                continue
            msg = ctypes.c_void_p(msg)
            msg_type = int(go.GoDataMsg_Type(msg))

            if msg_type == _g.GO_DATA_MESSAGE_TYPE_STAMP:
                stamps.update(self._read_first_stamp(msg))
                continue

            if msg_type in (
                _g.GO_DATA_MESSAGE_TYPE_UNIFORM_PROFILE,
                _g.GO_DATA_MESSAGE_TYPE_PROFILE_POINT_CLOUD,
            ):
                meta: Dict[str, Any] = {
                    "ip": self._ip,
                    "exposure_us": self._exposure_us,
                    "received_wall_time": time.time(),
                }
                meta.update(stamps)
                if metadata:
                    meta.update(metadata)

                if msg_type == _g.GO_DATA_MESSAGE_TYPE_UNIFORM_PROFILE:
                    return uniform_profile_to_scan(lib, msg, meta, self._mounting)
                return profile_point_cloud_to_scan(lib, msg, meta, self._mounting)

        return None

    # ------------------------------------------------------------------
    # High-level scan
    # ------------------------------------------------------------------

    def scan(
        self,
        timeout_s: Optional[float] = None,
        metadata: Optional[Dict[str, Any]] = None,
        configure: bool = True,
    ) -> SurfaceScan:
        """Capture one surface without moving the gantry.

        The trigger fires at once, so the sensor or the target must already be moving.
        Use `scan_with_gantry()` for a coordinated pass. The scan is not saved.

        Args:
            timeout_s: Longest wait in seconds. By default 1.5 times the expected
                duration.
            metadata: Extra metadata to store with the scan.
            configure: If True, apply the current settings first. The mode stays as it
                was last set, and must be `surface`.

        Returns:
            The scan.

        Raises:
            RuntimeError: If not connected.
            TimeoutError: If no surface arrives in time.
        """
        if configure:
            self.configure()

        if timeout_s is None:
            timeout_s = self._default_timeout_s()

        started_here = not self._is_running
        if started_here:
            self.start()
        try:
            self.trigger()
            return self.receive_surface(timeout_s=timeout_s, metadata=metadata)
        finally:
            if started_here and self._is_running:
                try:
                    self._end_acquisition()
                except GoSdkError as e:
                    logger.warning("Error stopping after scan: %s", e)

    def _default_timeout_s(self) -> float:
        """Work out how long to wait for a surface.

        Returns:
            1.5 times the expected duration and at least 5 s, or 20 s if the length or
            the speed is not known.
        """
        if self._fixed_length_mm and self._travel_speed_mm_s:
            travel_s = float(self._fixed_length_mm) / float(self._travel_speed_mm_s)
            return max(5.0, travel_s * 1.5)
        return DEFAULT_RECEIVE_TIMEOUT_S

    def scan_profile(
        self,
        timeout_s: Optional[float] = None,
        metadata: Optional[Dict[str, Any]] = None,
        configure: bool = True,
    ) -> GocatorProfile:
        """Capture one laser line. Nothing needs to move.

        Warning:
            With `configure` True, this leaves the scanner in profile mode. Call
            `configure(mode="surface")` before the next surface scan or survey.

        Args:
            timeout_s: Longest wait in seconds.
            metadata: Extra metadata to store, such as `gantry_position`, which
                `orient_gocator_profile()` reads.
            configure: If True, switch the sensor to profile mode first.

        Returns:
            The profile.

        Raises:
            RuntimeError: If not connected.
            TimeoutError: If no profile arrives in time.
        """
        if configure:
            self.configure(mode="profile")

        started_here = not self._is_running
        if started_here:
            self.start()
        try:
            self.trigger()
            return self.receive_profile(
                timeout_s=timeout_s or DEFAULT_RECEIVE_TIMEOUT_S, metadata=metadata
            )
        finally:
            if started_here and self._is_running:
                try:
                    self._end_acquisition()
                except GoSdkError as e:
                    logger.warning("Error stopping after profile scan: %s", e)

    def scan_with_gantry(
        self,
        gantry: "GantryController",
        axis: Optional[str] = None,
        end_mm: Optional[float] = None,
        feed_rate_mm_s: Optional[float] = None,
        settle_s: Optional[float] = None,
        fixed_length_mm: Optional[float] = None,
        metadata: Optional[Dict[str, Any]] = None,
        timeout_s: Optional[float] = None,
        cruise_start_mm: Optional[float] = None,
        trigger_delay_s: Optional[float] = None,
        capture_end_mm: Optional[float] = None,
    ) -> SurfaceScan:
        """Move one gantry axis and scan along the way.

        The gantry is reserved until the scan is done. The sensor is set to the same
        speed as the gantry. The scan is returned and not saved.

        Values that are not given come from the `scan` config.

        Warning:
            This moves the gantry.

        Args:
            gantry: Connected gantry.
            axis: Gantry axis to move.
            end_mm: Position to move to, in mm.
            feed_rate_mm_s: Speed in mm/s.
            settle_s: Wait between commanding the move and triggering, in seconds, so
                the axis can reach its speed. Defaults to 0.5 s.
            fixed_length_mm: Length to capture, in mm. By default the distance from
                the start of capture to its end.
            metadata: Extra metadata to store with the scan.
            timeout_s: Longest wait for the surface, in seconds.
            cruise_start_mm: Position where the axis reaches its speed and capture
                begins, in mm. Give this when the move starts further back. By default
                the scan is taken to begin at the current position, which ignores the
                distance covered while speeding up.
            trigger_delay_s: Measured delay before the axis starts to move, in
                seconds, 0 to 1. Added to `settle_s`. Defaults to the configured value.
            capture_end_mm: Position where capture ends, in mm, if the move goes on
                past it to slow down.

        Returns:
            The scan, with gantry positions in its metadata.

        Raises:
            ValueError: If the trigger delay is out of range.
            ScanNotPossibleError: If the axis, end or speed is missing.
            TimeoutError: If no surface arrives in time.
        """
        # Fall back to the configured scan spec for anything not given, so
        # a rig configured once in file can scan without repeating itself —
        # and so acquire() is a thin wrapper rather than a second code path.
        spec = self._scan_spec or {}
        axis = axis if axis is not None else spec.get("axis")
        end_mm = end_mm if end_mm is not None else spec.get("end_mm")
        feed_rate_mm_s = (
            feed_rate_mm_s if feed_rate_mm_s is not None else spec.get("feed_rate_mm_s")
        )
        settle_s = settle_s if settle_s is not None else float(spec.get("settle_s", 0.5))
        trigger_delay_s = self._trigger_delay_s if trigger_delay_s is None else float(trigger_delay_s)
        if not 0.0 <= trigger_delay_s <= _MAX_TRIGGER_DELAY_S:
            raise ValueError(
                f"trigger_delay_s={trigger_delay_s} — must be between 0 and {_MAX_TRIGGER_DELAY_S} s"
            )
        missing = [
            n for n, v in (("axis", axis), ("end_mm", end_mm),
                           ("feed_rate_mm_s", feed_rate_mm_s)) if v is None
        ]
        if missing:
            raise ScanNotPossibleError(
                f"scan_with_gantry() is missing {missing} and the gocator.scan: "
                "config block does not supply it"
            )
        end_mm = float(end_mm)
        feed_rate_mm_s = float(feed_rate_mm_s)

        # Hold the gantry for the whole pass. Without this, a second
        # scheduled action could move an axis mid-traverse and the surface
        # would be silently wrong — Y spacing assumes constant velocity.
        # begin_scan_move() requires the caller to hold it for the whole pass.
        arbiter = getattr(gantry, "arbiter", DEFAULT_ARBITER)
        with arbiter.hold(f"gocator scan {axis} -> {end_mm:.1f}mm"):
            return self._scan_with_gantry(
                gantry, axis, end_mm, feed_rate_mm_s, settle_s,
                fixed_length_mm, metadata, timeout_s, cruise_start_mm, trigger_delay_s,
                capture_end_mm,
            )

    def _scan_with_gantry(
        self,
        gantry,
        axis: str,
        end_mm: float,
        feed_rate_mm_s: float,
        settle_s: float,
        fixed_length_mm: Optional[float],
        metadata: Optional[Dict[str, Any]],
        timeout_s: Optional[float],
        cruise_start_mm: Optional[float] = None,
        trigger_delay_s: float = 0.0,
        capture_end_mm: Optional[float] = None,
    ) -> SurfaceScan:
        """Run a coordinated pass. The gantry must already be reserved.

        Warning:
            This moves the gantry.

        Args:
            gantry: Connected gantry.
            axis: Gantry axis to move.
            end_mm: Position to move to, in mm.
            feed_rate_mm_s: Speed in mm/s.
            settle_s: Wait before the trigger, in seconds.
            fixed_length_mm: Length to capture, in mm, or None to work it out.
            metadata: Extra metadata to store.
            timeout_s: Longest wait for the surface, in seconds.
            cruise_start_mm: Position where capture begins, in mm.
            trigger_delay_s: Extra wait before the trigger, in seconds.
            capture_end_mm: Position where capture ends, in mm.

        Returns:
            The scan.
        """
        handle = gantry.axis(axis)

        start_mm = None
        try:
            start_mm = handle.get_position()
        except Exception as e:
            logger.debug("Could not read gantry start position: %s", e)

        # The sensor generates fixed_length_mm of surface from the trigger,
        # and the trigger fires at the cruise start, not where the axis is
        # now. Measuring from the ramp start would size the capture window
        # ramp_distance_mm too long, so it would keep stacking profiles
        # after the axis stopped at end_mm: garbage rows at the far edge.
        capture_from_mm = cruise_start_mm if cruise_start_mm is not None else start_mm
        capture_to_mm = end_mm if capture_end_mm is None else float(capture_end_mm)
        distance_mm = abs(capture_to_mm - capture_from_mm) if capture_from_mm is not None else None
        run_distance_mm = abs(end_mm - capture_from_mm) if capture_from_mm is not None else None

        if fixed_length_mm is None:
            if distance_mm is not None:
                fixed_length_mm = distance_mm
            else:
                fixed_length_mm = self._fixed_length_mm
                logger.warning(
                    "Could not read %s's current position, so fixed_length_mm "
                    "can't be derived from the capture end %.3f — falling back to the "
                    "already-configured value (%s mm). If that doesn't match "
                    "the actual travel distance, the sensor will stop "
                    "generating the surface before (or long after) the move "
                    "finishes.",
                    axis, capture_to_mm, self._fixed_length_mm,
                )
        elif distance_mm is not None and abs(fixed_length_mm - distance_mm) > 1e-6:
            logger.warning(
                "fixed_length_mm=%.3f mm was given explicitly, but %s "
                "%.3f -> %.3f mm implies %.3f mm of travel. The sensor stops "
                "generating the surface after fixed_length_mm regardless of "
                "how far the gantry actually goes — make sure that's what "
                "you want.",
                fixed_length_mm, axis, capture_from_mm, capture_to_mm, distance_mm,
            )

        self.configure(travel_speed_mm_s=feed_rate_mm_s, fixed_length_mm=fixed_length_mm)

        if timeout_s is None:
            timeout_s = self._default_timeout_s()
            run_mm = run_distance_mm if run_distance_mm is not None else distance_mm
            if run_mm and feed_rate_mm_s > 0:
                timeout_s = max(timeout_s, run_mm / feed_rate_mm_s * 1.5 + 5.0)

        meta: Dict[str, Any] = {
            "gantry_axis": axis,
            # The true anchor for dead reckoning: the caller's cruise_start_mm
            # when given (the swath boundary a ramp lead-in was planned
            # around), else the live pre-motion read — today's behavior.
            # The live read is always preserved separately below, never
            # discarded, even when overridden.
            "gantry_start_mm": start_mm if cruise_start_mm is None else cruise_start_mm,
            "ramp_start_measured_mm": start_mm,
            # Where the surface ends. The axis may have been sent further (a
            # lead-out past the region of interest): that is gantry_stop_mm.
            "gantry_end_mm": capture_to_mm,
            "gantry_stop_mm": end_mm,
            "gantry_feed_rate_mm_s": feed_rate_mm_s,
            "trigger_settle_s": settle_s,
            "trigger_delay_s": trigger_delay_s,
        }
        # Full commanded position, not just the travel axis — orient_scan()
        # otherwise has no way to know the two static axes' real position
        # and silently assumes 0, which is essentially never true. Same gap
        # as FlumeLab.acquire_scan() had on the rangefinder path (now fixed
        # there); best-effort since a live position read can fail without
        # invalidating the scan itself.
        try:
            axis_names = [a.name for a in gantry._axes]
            positions = {n: gantry.axis(n).get_position() for n in axis_names}
            if cruise_start_mm is not None:
                # Only the travel axis is wrong pre-substitution — the two
                # static axes didn't move, so their live read is already
                # accurate.
                positions[axis] = cruise_start_mm
            meta["gantry_start"] = [
                float(positions[n]) for n in ("X", "Y", "Z") if n in axis_names
            ]
        except Exception as e:
            logger.debug("Could not read full gantry position for scan metadata: %s", e)
        if metadata:
            meta.update(metadata)

        self.start()
        try:
            logger.info(
                "Starting gantry pass %s -> %.3f mm at %.3f mm/s",
                axis,
                end_mm,
                feed_rate_mm_s,
            )
            guard = gantry.begin_scan_move(axis, end_mm, feed_rate_mm_s)
            time.sleep(settle_s + trigger_delay_s)
            guard.check()
            self.trigger()
            return self.receive_surface(timeout_s=timeout_s, metadata=meta)
        finally:
            if self._is_running:
                try:
                    self._end_acquisition()
                except GoSdkError as e:
                    logger.warning("Error stopping after gantry scan: %s", e)
            self._resync_gantry_after_pass(gantry, handle, axis)

    @staticmethod
    def _resync_gantry_after_pass(gantry, handle, axis: str) -> None:
        """Wait for the axis to stop, then update the gantry's planned position.

        The scan moves the axis directly, so the gantry would otherwise plan its next
        move from an old position. Never raises; problems are logged.

        Args:
            gantry: The gantry.
            handle: Handle of the axis that moved.
            axis: Its name.
        """
        try:
            if not poll_until_move_finished(handle.is_move_finished, predicted_s=0.0):
                logger.warning(
                    "%s was still moving when the post-scan wait ran out; resyncing "
                    "anyway, the position recorded may be slightly early", axis,
                )
        except Exception as e:
            logger.warning("Could not confirm %s stopped after the scan pass: %s", axis, e)
        try:
            gantry.resync_position("scan_with_gantry()")
        except Exception as e:
            logger.warning("Could not resync gantry position after scan pass: %s", e)

    def acquire(
        self, gantry: Optional["GantryController"] = None, **overrides: Any
    ) -> Optional[Any]:
        """Run the scan described in the config and save it.

        In surface mode this is a coordinated pass. In profile mode it is one laser
        line. Files are written only if `formats` is set.

        Warning:
            In surface mode this moves the gantry.

        Args:
            gantry: Connected gantry. Needed in surface mode.
            **overrides: Values to use in place of the `scan` config: `axis`, `end_mm`,
                `feed_rate_mm_s`, `settle_s`, `cruise_start_mm`, `trigger_delay_s`,
                `capture_end_mm`, `formats`, and `return_to_start` to move the axis
                back afterwards.

        Returns:
            A `SurfaceScan` or a `GocatorProfile`.

        Raises:
            ScanNotPossibleError: If the scan is not fully described, or if the
                scanner or the gantry is missing.
            TimeoutError: If no data arrives in time.
        """
        if self._mode == "profile":
            return self._acquire_profile(**overrides)
        return self._acquire_surface(gantry, **overrides)

    def _acquire_profile(self, **overrides: Any) -> GocatorProfile:
        """Capture one profile and save it if formats are set.

        Args:
            **overrides: Values to use in place of the `scan` config. Only `formats`
                has an effect.

        Returns:
            The profile.

        Raises:
            ScanNotPossibleError: If not connected.
        """
        spec = dict(self._scan_spec or {})
        spec.update(overrides)
        formats = spec.get("formats")

        if not self._is_connected:
            raise ScanNotPossibleError(
                f"scanner at {self._ip} is not connected, so this profile "
                "capture would collect nothing"
            )

        profile = self.scan_profile()
        if formats:
            self.save_profile(profile, formats=formats)
        return profile

    def _acquire_surface(
        self, gantry: Optional["GantryController"] = None, **overrides: Any
    ) -> SurfaceScan:
        """Run one coordinated pass and save it if formats are set.

        Warning:
            This moves the gantry.

        Args:
            gantry: Connected gantry.
            **overrides: See `acquire()`.

        Returns:
            The scan.

        Raises:
            ScanNotPossibleError: If the scan is not fully described, or if the
                scanner or the gantry is missing.
        """
        spec = dict(self._scan_spec or {})
        spec.update(overrides)

        # Every one of these is a reason to bring the run down rather than
        # skip a scan. A scheduled experiment that quietly stops collecting
        # topography is producing an incomplete record of conditions nobody
        # will be able to reconstruct — missing data is as bad as a
        # stationary gantry, and both are worse than a paused run.
        if not spec:
            raise ScanNotPossibleError(
                "no 'scan:' config block and no overrides — the scanner cannot "
                "run a scheduled pass. Add gocator.scan.{axis, end_mm, "
                "feed_rate_mm_s}."
            )
        missing = [k for k in ("axis", "end_mm", "feed_rate_mm_s") if spec.get(k) is None]
        if missing:
            raise ScanNotPossibleError(
                f"scan spec is missing {missing}; needs axis, end_mm and "
                "feed_rate_mm_s to run a coordinated pass"
            )
        if gantry is None:
            raise ScanNotPossibleError(
                "no connected gantry — a scan with no motion produces a "
                "surface with no travel. Register a 'gantry:' section so the "
                "runner can supply one."
            )
        if not self._is_connected:
            raise ScanNotPossibleError(
                f"scanner at {self._ip} is not connected, so this pass would "
                "collect nothing"
            )

        return_to_start = spec.pop("return_to_start", False)
        formats = spec.pop("formats", None)
        start = gantry.axis(spec["axis"]).get_position() if return_to_start else None

        # Held across the scan AND the return-to-start move, not just the
        # scan — otherwise the arbiter is released between the two and
        # another scheduled action could move the axis in that gap before
        # the return move starts.
        arbiter = getattr(gantry, "arbiter", DEFAULT_ARBITER)
        with arbiter.hold(f"gocator acquire {spec['axis']} -> {spec['end_mm']}"):
            cruise_start_mm = spec.get("cruise_start_mm")
            scan = self.scan_with_gantry(
                gantry,
                axis=spec["axis"],
                end_mm=float(spec["end_mm"]),
                feed_rate_mm_s=float(spec["feed_rate_mm_s"]),
                settle_s=float(spec.get("settle_s", 0.5)),
                cruise_start_mm=float(cruise_start_mm) if cruise_start_mm is not None else None,
                **({"trigger_delay_s": float(spec["trigger_delay_s"])} if "trigger_delay_s" in spec else {}),
                **({"capture_end_mm": float(spec["capture_end_mm"])} if spec.get("capture_end_mm") is not None else {}),
            )
            if formats:
                self.save_scan(scan, formats=formats)
            if return_to_start:
                # Repeat scans of the same transect need the axis back where
                # it began, or each pass starts further along than the last.
                gantry.move_to(**{spec["axis"]: start})
        return scan

    # ------------------------------------------------------------------
    # Saving
    # ------------------------------------------------------------------

    #: Formats whose writers consume a flattened (N, 3) point array, so
    #: save_scan() can build it once and share it across all of them.
    _POINT_FORMATS = ("laz", "las", "ply", "csv")

    def save_scan(
        self,
        scan: SurfaceScan,
        name: Optional[str] = None,
        formats: tuple = ("npz", "laz"),
    ) -> Dict[str, Path]:
        """Save a surface in one or more formats.

        Adds the run's ID to the metadata if an experiment is running.

        Args:
            scan: The scan.
            name: File name without a suffix. By default the UTC time to the
                millisecond, and the run ID if there is one. An existing file with the
                same name is overwritten.
            formats: Any of `npz`, `laz`, `las`, `ply` and `csv`. Only `npz` can be
                loaded again with `SurfaceScan.from_npz()`.

        Returns:
            Files written, by format.

        Raises:
            ValueError: If a format is unknown.
        """
        import datetime as _dt

        if isinstance(formats, str):
            # str is itself a Sequence[str] — tuple("laz") would silently
            # split it into ('l', 'a', 'z') instead of treating it as one
            # format name.
            formats = (formats,)

        if name is None:
            # Millisecond resolution: two scans in the same second used to
            # produce the same filename and silently overwrite each other.
            name = "scan_" + _dt.datetime.now(_dt.timezone.utc).strftime(
                "%Y%m%d_%H%M%S_%f"
            )[:-3]
            if self._run_stamp:
                name = f"{name}_{self._run_stamp.get('run_id', '')}".rstrip("_")
        self._output_dir.mkdir(parents=True, exist_ok=True)
        base = self._output_dir / name

        unknown = [f for f in formats if f not in self._POINT_FORMATS + ("npz",)]
        if unknown:
            raise ValueError(f"Unknown scan format: {unknown[0]!r}")

        # float32 is ~6e-5 mm at 1000 mm — two orders finer than the
        # sensor's 12 µm Z repeatability, and halves the array.
        points = (
            scan.to_points(drop_invalid=True, dtype=np.float32)
            if any(f in self._POINT_FORMATS for f in formats)
            else None
        )

        # Stamp the run into the scan's own metadata, so a file found on its
        # own is still attributable without the manifest beside it.
        if self._run_stamp:
            scan.metadata.setdefault("run_id", self._run_stamp.get("run_id"))
            scan.metadata.setdefault("runtime_s", self._run_stamp.get("runtime_s"))

        written: Dict[str, Path] = {}
        for fmt in formats:
            if fmt == "npz":
                written["npz"] = scan.save_npz(base.with_suffix(".npz"))
            elif fmt in ("laz", "las"):
                written[fmt] = scan.save_las(
                    base.with_suffix("." + fmt), points=points
                )
            elif fmt == "ply":
                written["ply"] = scan.save_ply(base.with_suffix(".ply"), points=points)
            elif fmt == "csv":
                written["csv"] = scan.save_csv(base.with_suffix(".csv"), points=points)
        # Remembered so a scheduled run can put the output path in the event
        # log — otherwise the only cross-subsystem index has no idea a scan
        # happened. See experiment.runner and workstream 2 of
        # archive/docs-pre-rework:docs/archive/COSCRIPTING_ROADMAP.md.
        self._last_saved_path = str(next(iter(written.values()))) if written else None
        logger.info("Saved scan: %s", {k: str(v) for k, v in written.items()})
        return written

    def save_profile(
        self,
        profile: GocatorProfile,
        name: Optional[str] = None,
        formats: tuple = ("npz", "csv"),
    ) -> Dict[str, Path]:
        """Save a profile in one or more formats.

        Adds the run's ID to the metadata if an experiment is running.

        Args:
            profile: The profile.
            name: File name without a suffix. By default the UTC time to the
                millisecond, and the run ID if there is one. An existing file with the
                same name is overwritten.
            formats: Any of `npz` and `csv`. Only `npz` can be loaded again.

        Returns:
            Files written, by format.

        Raises:
            ValueError: If a format is unknown.
        """
        import datetime as _dt

        if isinstance(formats, str):
            formats = (formats,)

        if name is None:
            name = "profile_" + _dt.datetime.now(_dt.timezone.utc).strftime(
                "%Y%m%d_%H%M%S_%f"
            )[:-3]
            if self._run_stamp:
                name = f"{name}_{self._run_stamp.get('run_id', '')}".rstrip("_")
        self._output_dir.mkdir(parents=True, exist_ok=True)
        base = self._output_dir / name

        unknown = [f for f in formats if f not in ("npz", "csv")]
        if unknown:
            raise ValueError(f"Unknown profile format: {unknown[0]!r}")

        if self._run_stamp:
            profile.metadata.setdefault("run_id", self._run_stamp.get("run_id"))
            profile.metadata.setdefault("runtime_s", self._run_stamp.get("runtime_s"))

        written: Dict[str, Path] = {}
        for fmt in formats:
            if fmt == "npz":
                written["npz"] = profile.save_npz(base.with_suffix(".npz"))
            elif fmt == "csv":
                written["csv"] = profile.save_csv(base.with_suffix(".csv"))
        self._last_saved_path = str(next(iter(written.values()))) if written else None
        logger.info("Saved profile: %s", {k: str(v) for k, v in written.items()})
        return written

    @classmethod
    def from_config(cls, config: "Config") -> "GocatorScanner":
        """Build the scanner from the lab config.

        Args:
            config: Lab config with a `gocator` section.

        Returns:
            An unconnected scanner.
        """
        return cls(config.get("gocator"))
