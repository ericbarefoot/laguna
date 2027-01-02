"""Thin `ctypes` wrapper around the LMI Gocator SDK.

Loads `libkApi.so` and `libGoSdk.so`, declares the constants, structures and
functions that laguna uses, and turns error codes into exceptions. It makes no
decisions about how to scan; see `GocatorScanner` for that.

The SDK does not come with built Linux libraries. Build them with
`scripts/build_gosdk.sh`.
"""

from __future__ import annotations

import ctypes
import os
from ctypes import (
    POINTER,
    Structure,
    byref,
    c_char_p,
    c_double,
    c_int16,
    c_int32,
    c_int64,
    c_size_t,
    c_uint32,
    c_uint64,
    c_void_p,
)
from pathlib import Path
from typing import Any, List, Optional

# ----------------------------------------------------------------------
# kApi scalar type aliases (Platform/kApi/kApi/kApiDef.h)
# ----------------------------------------------------------------------

kStatus = c_int32
kBool = c_int32
kSize = c_size_t
k16s = c_int16
k32s = c_int32
k32u = c_uint32
k64s = c_int64
k64u = c_uint64
k64f = c_double
kObject = c_void_p  # every GoSdk handle (GoSystem, GoSensor, GoSetup, ...)

kOK = 1  # kApiDef.h:543 — note kERROR is 0, so "truthy" is NOT success
kERROR = 0
kERROR_TIMEOUT = -993  # kApiDef.h:523

kTRUE = 1
kFALSE = 0

kIP_VERSION_4 = 4  # Io/kNetwork.h:28

# ----------------------------------------------------------------------
# GoSdk enums (Gocator/GoSdk/GoSdk/GoSdkDef.h)
# ----------------------------------------------------------------------

GO_ROLE_MAIN = 0  # GoSdkDef.h:202

# GoSpacingIntervalType — the X-resampling bin-size presets the web UI shows
# as Resolution / Balanced / Speed, plus an explicit custom value.
GO_SPACING_INTERVAL_TYPE_MAX_RES = 0
GO_SPACING_INTERVAL_TYPE_BALANCED = 1
GO_SPACING_INTERVAL_TYPE_MAX_SPEED = 2
GO_SPACING_INTERVAL_TYPE_CUSTOM = 3

# GoMode
GO_MODE_PROFILE = 2  # GoSdkDef.h:281 — matches gocator.py's _SCAN_MODES label
GO_MODE_SURFACE = 3  # GoSdkDef.h:281

# GoTrigger — GoSdkDef.h:297-303
GO_TRIGGER_TIME = 0
GO_TRIGGER_ENCODER = 1
GO_TRIGGER_INPUT = 2
GO_TRIGGER_SOFTWARE = 3

# GoSurfaceGenerationType — GoSdkDef.h:2627-2633
GO_SURFACE_GENERATION_TYPE_CONTINUOUS = 0
GO_SURFACE_GENERATION_TYPE_FIXED_LENGTH = 1
GO_SURFACE_GENERATION_TYPE_VARIABLE_LENGTH = 2
GO_SURFACE_GENERATION_TYPE_ROTATIONAL = 3

# GoSurfaceGenerationStartTrigger — GoSdkDef.h:2644-2653
GO_SURFACE_GENERATION_START_TRIGGER_SEQUENTIAL = 0
GO_SURFACE_GENERATION_START_TRIGGER_DIGITAL = 1
GO_SURFACE_GENERATION_START_TRIGGER_SOFTWARE = 2

# GoDataMessageType — GoSdkDef.h:1975-2024
GO_DATA_MESSAGE_TYPE_STAMP = 0
GO_DATA_MESSAGE_TYPE_PROFILE_POINT_CLOUD = 5
GO_DATA_MESSAGE_TYPE_UNIFORM_PROFILE = 7
GO_DATA_MESSAGE_TYPE_UNIFORM_SURFACE = 8
GO_DATA_MESSAGE_TYPE_SURFACE_INTENSITY = 9
GO_DATA_MESSAGE_TYPE_SURFACE_POINT_CLOUD = 28

#: Gocator transmits ranges as 16-bit signed ints; 0x8000 means "no data"
#: (occlusion, no laser return). samples/C/ReceiveSurface/src/ReceiveSurface.c:20
INVALID_RANGE_16BIT = -32768


class GoSdkError(RuntimeError):
    """An SDK function reported a failure.

    Attributes:
        function: Name of the SDK function.
        status: Its `kStatus` code. Success is 1, and 0 is a general error.
    """

    def __init__(self, function: str, status: int):
        """Describe the failure.

        Args:
            function: Name of the SDK function.
            status: Its `kStatus` code.
        """
        self.function = function
        self.status = status
        super().__init__(f"{function} failed with kStatus={status}")


class GoSdkTimeout(GoSdkError):
    """An SDK call ran out of time, for example while waiting for scan data."""


# ----------------------------------------------------------------------
# Structs
# ----------------------------------------------------------------------


class kIpAddress(Structure):
    """IP address in the SDK's layout."""

    _fields_ = [
        ("version", k32s),
        ("address", ctypes.c_ubyte * 16),
    ]


class GoStamp(Structure):
    """Frame number, time and encoder values attached to scan data."""

    _fields_ = [
        ("frameIndex", k64u),
        ("timestamp", k64u),
        ("encoder", k64s),
        ("encoderAtZ", k64s),
        ("status", k64u),
        ("id", k32u),
        ("reserved32u", k32u),
        ("reserved64u", k64u),
        ("ptpTime", k64u),
    ]


class kPoint3d16s(Structure):
    """Raw point with 16-bit x, y and z, used in surface point clouds."""

    _fields_ = [("x", k16s), ("y", k16s), ("z", k16s)]


class kPoint16s(Structure):
    """Raw point with 16-bit x and y, used in profiles. Its y is the height."""

    _fields_ = [("x", k16s), ("y", k16s)]


# ----------------------------------------------------------------------
# Library discovery
# ----------------------------------------------------------------------

#: Relative to a GO_SDK root, where build_gosdk.sh puts a Release build.
_DEFAULT_LIB_SUBDIR = "lib/linux_x64"

_DEFAULT_SDK_DIRS = (
    "~/Downloads/14400-6.5.2.5_SOFTWARE_GO_SDK/GO_SDK",
    "/opt/GO_SDK",
    "/usr/local/GO_SDK",
)


def _has_libs(directory: Path) -> bool:
    return (directory / "libGoSdk.so").exists() and (directory / "libkApi.so").exists()


def find_lib_dir(explicit: Optional[str] = None) -> Path:
    """Find the folder that holds the two SDK libraries.

    If a location has been set explicitly, only explicit locations are searched, so
    a wrong setting fails and does not load a different SDK. They are tried in this
    order: the argument, `$LAGUNA_GOSDK_LIB_DIR`, then `$LAGUNA_GOSDK_DIR` with
    `lib/linux_x64` added. Otherwise a few usual install folders are tried.

    Args:
        explicit: Folder to use, from the `sdk_lib_dir` config key.

    Returns:
        The folder.

    Raises:
        FileNotFoundError: If no searched folder holds both libraries.
    """
    explicit_candidates: List[Path] = []
    if explicit:
        explicit_candidates.append(Path(explicit).expanduser())
    if os.environ.get("LAGUNA_GOSDK_LIB_DIR"):
        explicit_candidates.append(
            Path(os.environ["LAGUNA_GOSDK_LIB_DIR"]).expanduser()
        )
    if os.environ.get("LAGUNA_GOSDK_DIR"):
        explicit_candidates.append(
            Path(os.environ["LAGUNA_GOSDK_DIR"]).expanduser() / _DEFAULT_LIB_SUBDIR
        )

    if explicit_candidates:
        candidates = explicit_candidates
        hint = (
            "This location was set explicitly (sdk_lib_dir / $LAGUNA_GOSDK_LIB_DIR /\n"
            "$LAGUNA_GOSDK_DIR), so no default locations were searched. Build the\n"
            "libraries with scripts/build_gosdk.sh, or correct the setting."
        )
    else:
        candidates = [Path(root).expanduser() / _DEFAULT_LIB_SUBDIR for root in _DEFAULT_SDK_DIRS]
        hint = (
            "The vendor SDK ships no prebuilt x86_64 libraries — build them with\n"
            "  scripts/build_gosdk.sh\n"
            "then set LAGUNA_GOSDK_LIB_DIR (or the gocator config's sdk_lib_dir)."
        )

    for candidate in candidates:
        if _has_libs(candidate):
            return candidate

    searched = "\n  ".join(str(c) for c in candidates)
    raise FileNotFoundError(
        f"Could not find libGoSdk.so + libkApi.so. Searched:\n  {searched}\n{hint}"
    )


class GoSdkLib:
    """The loaded SDK, with typed functions and error checking.

    Attributes:
        lib_dir: Folder the libraries came from.
        kapi: The `libkApi.so` library.
        go: The `libGoSdk.so` library.
    """

    def __init__(self, lib_dir: Optional[str] = None):
        """Load both libraries.

        Args:
            lib_dir: Folder that holds them. See `find_lib_dir()` for the defaults.

        Raises:
            FileNotFoundError: If the libraries are not found.
            OSError: If a library cannot be loaded.
        """
        self.lib_dir = find_lib_dir(lib_dir)
        # kApi must be RTLD_GLOBAL: libGoSdk.so resolves kApi symbols at load.
        self.kapi = ctypes.CDLL(
            str(self.lib_dir / "libkApi.so"), mode=ctypes.RTLD_GLOBAL
        )
        self.go = ctypes.CDLL(
            str(self.lib_dir / "libGoSdk.so"), mode=ctypes.RTLD_GLOBAL
        )
        self._declare()

    # ------------------------------------------------------------------
    # Prototype declarations
    # ------------------------------------------------------------------

    def _declare(self) -> None:
        go, kapi = self.go, self.kapi

        def sig(lib: Any, name: str, restype: Any, *argtypes: Any) -> None:
            """Declare one function's types. Skips it if this SDK version lacks it.

            Args:
                lib: Library that holds the function.
                name: Function name.
                restype: Return type.
                *argtypes: Argument types.
            """
            try:
                fn = getattr(lib, name)
            except AttributeError:  # pragma: no cover - SDK version drift
                return
            fn.restype = restype
            fn.argtypes = list(argtypes)

        # --- kApi: Io/kNetwork.h ---
        sig(kapi, "kIpAddress_Parse", kStatus, POINTER(kIpAddress), c_char_p)

        # --- GoSdkLib.h / GoSdkDef.h ---
        sig(go, "GoSdk_Construct", kStatus, POINTER(kObject))
        sig(go, "GoDestroy", kStatus, kObject)

        # --- GoSystem.h ---
        sig(go, "GoSystem_Construct", kStatus, POINTER(kObject), kObject)
        sig(
            go,
            "GoSystem_FindSensorByIpAddress",
            kStatus,
            kObject,
            POINTER(kIpAddress),
            POINTER(kObject),
        )
        sig(go, "GoSystem_EnableData", kStatus, kObject, kBool)
        sig(go, "GoSystem_ReceiveData", kStatus, kObject, POINTER(kObject), k64u)
        sig(go, "GoSystem_Start", kStatus, kObject)
        sig(go, "GoSystem_Stop", kStatus, kObject)
        sig(go, "GoSystem_SetDataCapacity", kStatus, kObject, kSize)
        sig(go, "GoSystem_ClearData", kStatus, kObject)

        # --- GoSensor.h ---
        sig(go, "GoSensor_Connect", kStatus, kObject)
        sig(go, "GoSensor_Disconnect", kStatus, kObject)
        sig(go, "GoSensor_IsConnected", kBool, kObject)
        sig(go, "GoSensor_Flush", kStatus, kObject)
        sig(go, "GoSensor_Refresh", kStatus, kObject)
        sig(go, "GoSensor_Trigger", kStatus, kObject)
        sig(go, "GoSensor_Setup", kObject, kObject)
        sig(go, "GoSensor_Transform", kObject, kObject)
        sig(go, "GoSensor_Id", k32u, kObject)
        sig(go, "GoSensor_State", k32s, kObject)

        # --- GoSetup.h ---
        sig(go, "GoSetup_SetScanMode", kStatus, kObject, k32s)
        sig(go, "GoSetup_ScanMode", k32s, kObject)
        sig(go, "GoSetup_SetTriggerSource", kStatus, kObject, k32s)
        sig(go, "GoSetup_TriggerSource", k32s, kObject)
        sig(go, "GoSetup_EnableMaxFrameRate", kStatus, kObject, kBool)
        sig(go, "GoSetup_MaxFrameRateEnabled", kBool, kObject)
        sig(go, "GoSetup_SetFrameRate", kStatus, kObject, k64f)
        sig(go, "GoSetup_FrameRate", k64f, kObject)
        sig(go, "GoSetup_FrameRateLimitMin", k64f, kObject)
        sig(go, "GoSetup_FrameRateLimitMax", k64f, kObject)
        sig(go, "GoSetup_SetExposure", kStatus, kObject, k32s, k64f)
        sig(go, "GoSetup_Exposure", k64f, kObject, k32s)
        sig(go, "GoSetup_EnableUniformSpacing", kStatus, kObject, kBool)
        sig(go, "GoSetup_UniformSpacingEnabled", kBool, kObject)
        sig(go, "GoSetup_SurfaceGeneration", kObject, kObject)

        # Active area — the sensor's region of interest, in mm. Shrinking it
        # (especially in Z) is the documented way to raise the frame-rate
        # ceiling, since fewer camera rows have to be read out per profile.
        # Every one of these takes a GoRole (GO_ROLE_MAIN); introduced in
        # firmware 4.0.10.27.
        for _axis in ("X", "Y", "Z", "Width", "Length", "Height"):
            sig(go, f"GoSetup_SetActiveArea{_axis}", kStatus, kObject, k32s, k64f)
            sig(go, f"GoSetup_ActiveArea{_axis}", k64f, kObject, k32s)
            sig(go, f"GoSetup_ActiveArea{_axis}LimitMin", k64f, kObject, k32s)
            sig(go, f"GoSetup_ActiveArea{_axis}LimitMax", k64f, kObject, k32s)

        # Subsampling — the x/z resolution divider (1 = full, 2 = half,
        # 4 = quarter). Fewer pixels read out per profile, so like the active
        # area this raises the frame-rate ceiling. OptionCount/OptionAt
        # enumerate the divisors this sensor actually supports, so callers
        # never have to guess. Role-taking, unlike the filters below.
        for _axis in ("X", "Z"):
            sig(go, f"GoSetup_Set{_axis}Subsampling", kStatus, kObject, k32s, k32u)
            sig(go, f"GoSetup_{_axis}Subsampling", k32u, kObject, k32s)
            sig(go, f"GoSetup_{_axis}SubsamplingOptionCount", kSize, kObject, k32s)
            sig(go, f"GoSetup_{_axis}SubsamplingOptionAt", k32u, kObject, k32s, kSize)
            sig(go, f"GoSetup_{_axis}SubsamplingUsed", kBool, kObject, k32s)
            sig(go, f"GoSetup_{_axis}SubsamplingSystemValue", k32u, kObject, k32s)

        # Spacing interval — the X resampling bin size used when uniform
        # spacing is on. Type selects the MAX_RES/BALANCED/MAX_SPEED presets
        # or CUSTOM (then SetSpacingInterval gives the explicit value, mm).
        # NOTE the header marks SetSpacingInterval "Supported with G3"; this
        # 2690 is G2, so treat availability as a live question, not a given —
        # GoSetup_SpacingIntervalUsed answers it.
        sig(go, "GoSetup_SetSpacingInterval", kStatus, kObject, k32s, k64f)
        sig(go, "GoSetup_SpacingInterval", k64f, kObject, k32s)
        sig(go, "GoSetup_SpacingIntervalLimitMin", k64f, kObject, k32s)
        sig(go, "GoSetup_SpacingIntervalLimitMax", k64f, kObject, k32s)
        sig(go, "GoSetup_SpacingIntervalUsed", kBool, kObject, k32s)
        sig(go, "GoSetup_SpacingIntervalSystemValue", k64f, kObject, k32s)
        sig(go, "GoSetup_SetSpacingIntervalType", kStatus, kObject, k32s, k32s)
        sig(go, "GoSetup_SpacingIntervalType", k32s, kObject, k32s)
        sig(go, "GoSetup_SpacingIntervalTypeUsed", kBool, kObject, k32s)

        # Filters. These operate on the resampled grid, so they only apply
        # with uniform spacing on — GoSetup_*Used reports exactly that
        # ("whether <filter> can be used for the current scan mode and device
        # family"), which is what GocatorScanner checks before writing.
        # Windows are in mm. NOTE: unlike everything above, these take NO
        # GoRole — an easy signature to get wrong.
        for _axis in ("X", "Y"):
            for _filt in ("Smoothing", "Median", "Decimation", "GapFilling"):
                sig(go, f"GoSetup_Enable{_axis}{_filt}", kStatus, kObject, kBool)
                sig(go, f"GoSetup_{_axis}{_filt}Enabled", kBool, kObject)
                sig(go, f"GoSetup_{_axis}{_filt}Used", kBool, kObject)
                sig(go, f"GoSetup_Set{_axis}{_filt}Window", kStatus, kObject, k64f)
                sig(go, f"GoSetup_{_axis}{_filt}Window", k64f, kObject)
                sig(go, f"GoSetup_{_axis}{_filt}WindowLimitMin", k64f, kObject)
                sig(go, f"GoSetup_{_axis}{_filt}WindowLimitMax", k64f, kObject)

        # --- GoTransform.h (travel speed for encoderless scanning) ---
        sig(go, "GoTransform_SetSpeed", kStatus, kObject, k64f)
        sig(go, "GoTransform_Speed", k64f, kObject)
        sig(go, "GoTransform_SetEncoderResolution", kStatus, kObject, k64f)
        sig(go, "GoTransform_EncoderResolution", k64f, kObject)

        # Alignment transform written by the web UI's alignment calibration.
        # Offsets in mm, angles in degrees; all take a GoRole.
        for _comp in ("X", "Y", "Z", "XAngle", "YAngle", "ZAngle"):
            sig(go, f"GoTransform_{_comp}", k64f, kObject, k32s)

        # --- GoSurfaceGeneration.h ---
        sig(go, "GoSurfaceGeneration_SetGenerationType", kStatus, kObject, k32s)
        sig(go, "GoSurfaceGeneration_GenerationType", k32s, kObject)
        sig(
            go,
            "GoSurfaceGenerationFixedLength_SetStartTrigger",
            kStatus,
            kObject,
            k32s,
        )
        sig(go, "GoSurfaceGenerationFixedLength_StartTrigger", k32s, kObject)
        sig(go, "GoSurfaceGenerationFixedLength_SetLength", kStatus, kObject, k64f)
        sig(go, "GoSurfaceGenerationFixedLength_Length", k64f, kObject)
        sig(go, "GoSurfaceGenerationFixedLength_LengthLimitMin", k64f, kObject)
        sig(go, "GoSurfaceGenerationFixedLength_LengthLimitMax", k64f, kObject)

        # --- Messages/GoDataSet.h, Messages/GoDataTypes.h ---
        sig(go, "GoDataSet_Count", kSize, kObject)
        sig(go, "GoDataSet_At", kObject, kObject, kSize)
        sig(go, "GoDataMsg_Type", k32s, kObject)

        sig(go, "GoStampMsg_Count", kSize, kObject)
        sig(go, "GoStampMsg_At", POINTER(GoStamp), kObject, kSize)

        for prefix in ("GoUniformSurfaceMsg", "GoSurfacePointCloudMsg"):
            sig(go, f"{prefix}_Length", kSize, kObject)   # rows (Y / travel)
            sig(go, f"{prefix}_Width", kSize, kObject)    # cols (X / laser line)
            sig(go, f"{prefix}_XResolution", k32u, kObject)  # nm
            sig(go, f"{prefix}_YResolution", k32u, kObject)  # nm
            sig(go, f"{prefix}_ZResolution", k32u, kObject)  # nm
            sig(go, f"{prefix}_XOffset", k32s, kObject)      # µm
            sig(go, f"{prefix}_YOffset", k32s, kObject)      # µm
            sig(go, f"{prefix}_ZOffset", k32s, kObject)      # µm
            sig(go, f"{prefix}_Exposure", k32u, kObject)     # ns

        sig(go, "GoUniformSurfaceMsg_RowAt", POINTER(k16s), kObject, kSize)
        sig(go, "GoSurfacePointCloudMsg_RowAt", POINTER(kPoint3d16s), kObject, kSize)

        # Profile messages (GO_MODE_PROFILE) — confirmed against the real
        # SDK headers/source (Gocator/GoSdk/GoSdk/Messages/GoDataTypes.c,
        # GoDataTypes.h) in ~/Downloads/14400-6.5.2.5_SOFTWARE_GO_SDK,
        # 2026-08-13, after GoProfileMsg/GoResampledProfileMsg (this file's
        # first guess, by analogy to the Surface names) turned out to be
        # *deprecated aliases* that don't export a full symbol set — the
        # real, current types are GoProfilePointCloudMsg (raw/sparse) and
        # GoUniformProfileMsg (resampled), naming-symmetric with
        # GoSurfacePointCloudMsg/GoUniformSurfaceMsg above. Like the surface
        # messages, content is a 2-D array: Count = rows (profiles batched
        # in one message — 1 for the 2690), Width = points per profile;
        # _At(msg, row) returns that row's pointer, not a single point.
        for prefix in ("GoUniformProfileMsg", "GoProfilePointCloudMsg"):
            sig(go, f"{prefix}_Count", kSize, kObject)       # rows (profiles/message)
            sig(go, f"{prefix}_Width", kSize, kObject)       # cols (points/profile)
            sig(go, f"{prefix}_XResolution", k32u, kObject)  # nm
            sig(go, f"{prefix}_ZResolution", k32u, kObject)  # nm
            sig(go, f"{prefix}_XOffset", k32s, kObject)      # µm
            sig(go, f"{prefix}_ZOffset", k32s, kObject)      # µm
            sig(go, f"{prefix}_Exposure", k32u, kObject)     # ns

        sig(go, "GoUniformProfileMsg_At", POINTER(k16s), kObject, kSize)
        sig(go, "GoProfilePointCloudMsg_At", POINTER(kPoint16s), kObject, kSize)

    # ------------------------------------------------------------------
    # Call helpers
    # ------------------------------------------------------------------

    def check(self, name: str, status: int) -> int:
        """Raise if a status code is not success.

        Args:
            name: SDK function name, for the message.
            status: Its `kStatus` code.

        Returns:
            The status, if it is success.

        Raises:
            GoSdkTimeout: If the call timed out.
            GoSdkError: If it failed in any other way.
        """
        if status == kOK:
            return status
        if status == kERROR_TIMEOUT:
            raise GoSdkTimeout(name, status)
        raise GoSdkError(name, status)

    def call(self, name: str, *args: Any) -> int:
        """Call an SDK function and check its status.

        Args:
            name: SDK function name.
            *args: Arguments for it.

        Returns:
            The success status.

        Raises:
            GoSdkTimeout: If the call timed out.
            GoSdkError: If it failed in any other way.
        """
        fn = getattr(self.go, name)
        return self.check(name, fn(*args))

    def handle(self, name: str, *args: Any) -> c_void_p:
        """Call an SDK function that returns a handle.

        Args:
            name: SDK function name.
            *args: Arguments for it.

        Returns:
            The handle.

        Raises:
            GoSdkError: If the handle is null.
        """
        fn = getattr(self.go, name)
        result = fn(*args)
        if not result:
            raise GoSdkError(name, kERROR)
        return c_void_p(result)

    def parse_ip(self, ip: str) -> kIpAddress:
        """Parse an IPv4 address with the SDK.

        Args:
            ip: Address such as `"192.168.1.10"`.

        Returns:
            The address structure.

        Raises:
            GoSdkError: If the text is not a valid address.
        """
        address = kIpAddress()
        self.check(
            "kIpAddress_Parse",
            self.kapi.kIpAddress_Parse(byref(address), ip.encode()),
        )
        return address
