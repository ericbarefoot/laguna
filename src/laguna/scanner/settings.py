"""Gocator sensor settings.

`GocatorSettingsMixin` adds these methods to `GocatorScanner`. Settings are
read from the sensor each time, because its limits depend on one another.

What limits the frame rate most is how much the sensor has to read for each
profile. A smaller active area and X subsampling both raise it.
"""

from __future__ import annotations

import functools
import logging
from typing import Any, Dict, Optional

from . import gosdk as _g

logger = logging.getLogger(__name__)


_SPACING_INTERVAL_TYPES = {
    _g.GO_SPACING_INTERVAL_TYPE_MAX_RES: "max_res",
    _g.GO_SPACING_INTERVAL_TYPE_BALANCED: "balanced",
    _g.GO_SPACING_INTERVAL_TYPE_MAX_SPEED: "max_speed",
    _g.GO_SPACING_INTERVAL_TYPE_CUSTOM: "custom",
}
_SPACING_INTERVAL_TYPE_VALUES = {v: k for k, v in _SPACING_INTERVAL_TYPES.items()}

#: Post-processing filters, as ``python_name -> SDK infix``. All operate on
#: the resampled grid, so all require uniform spacing — see
#: GocatorScanner.set_filters().
_FILTERS = {
    "x_smoothing": "XSmoothing",
    "x_median": "XMedian",
    "x_decimation": "XDecimation",
    "x_gap_filling": "XGapFilling",
    "y_smoothing": "YSmoothing",
    "y_median": "YMedian",
    "y_decimation": "YDecimation",
    "y_gap_filling": "YGapFilling",
}

#: Public tuple of filter names accepted by GocatorScanner.set_filters().
FILTER_NAMES = tuple(_FILTERS)


class UniformSpacingRequiredError(RuntimeError):
    """The setting only works with uniform spacing, which is off.

    Filters and the spacing interval act on evenly spaced data. Without uniform
    spacing the sensor would ignore them. Subsampling works either way.
    """


def _name(mapping: Dict[int, str], value: Any) -> str:
    """Return the label for an SDK enum value.

    Args:
        mapping: Labels by value.
        value: The enum value.

    Returns:
        The label, or `unknown(N)`.
    """
    key = int(value)
    return mapping.get(key, f"unknown({key})")

def _stages_edits(fn):
    """Make a configure method start from, and fall back to, the sensor's state.

    Settings are first read again from the sensor. If the method fails, its unsent
    changes are discarded.

    Args:
        fn: Method that changes settings and then sends them.

    Returns:
        The wrapped method.
    """

    @functools.wraps(fn)
    def wrapper(self, *args, **kwargs):
        if not self._is_connected:
            return fn(self, *args, **kwargs)
        self.refresh(discard_unflushed=True)
        self._unflushed = True
        try:
            result = fn(self, *args, **kwargs)
        except BaseException:
            try:
                self.refresh(discard_unflushed=True)
            except Exception as exc:
                logger.warning(
                    "Could not discard a partly-applied configure() (%s) — call "
                    "refresh(discard_unflushed=True) once the sensor is reachable",
                    exc,
                )
            raise
        self._unflushed = False
        return result

    return wrapper


class GocatorSettingsMixin:
    """Methods that read and change Gocator settings.

    Every method needs a connected sensor and raises `RuntimeError` without one.

    The `set_*` methods take `flush`. With `flush=False` a change waits in the SDK
    and is not sent to the sensor until something flushes it.
    """

    #: Active-area fields, in the order the web UI presents them: an origin
    #: (x, y, z) and the extents from it (width, length, height), all mm.
    _ACTIVE_AREA_FIELDS = ("x", "y", "z", "width", "length", "height")

    #: True while set_*(flush=False) / configure() have written to the SDK's
    #: local cache but not yet pushed it with GoSensor_Flush. refresh() will
    #: not discard those edits unless told to.
    _unflushed = False

    def refresh(self, discard_unflushed: bool = False) -> bool:
        """Read the sensor's settings again, including changes made in its web page.

        Skipped during an acquisition, and when unsent changes would be lost.

        Args:
            discard_unflushed: If True, refresh even if that drops unsent changes.

        Returns:
            True if the settings were read.
        """
        lib = self._require_connected()
        if self._is_running:
            logger.debug("Skipping Gocator refresh: acquisition is running")
            return False
        if self._unflushed and not discard_unflushed:
            logger.warning(
                "Gocator refresh skipped: unflushed set_*(flush=False) edits are "
                "pending and would be discarded. Values read now reflect those "
                "staged edits, not the sensor. Flush them, or call "
                "refresh(discard_unflushed=True)."
            )
            return False
        lib.call("GoSensor_Refresh", self._sensor)
        self._unflushed = False
        return True

    def get_active_area(self) -> Dict[str, Any]:
        """Read the region that the sensor measures.

        Returns:
            Dict in mm, with `x_mm`, `y_mm` and `z_mm` for the corner and `width_mm`,
            `length_mm` and `height_mm` for the size. Each field also has a
            `<field>_limit_min` and a `<field>_limit_max`.
        """
        self.refresh()
        return self._read_active_area()

    def get_alignment(self) -> Dict[str, Any]:
        """Read the alignment stored by the sensor's own calibration.

        Returns:
            Dict with offsets `x_mm`, `y_mm` and `z_mm`, and angles `x_angle_deg`,
            `y_angle_deg` and `z_angle_deg`.
        """
        self.refresh()
        lib = self._require_connected()
        transform = lib.handle("GoSensor_Transform", self._sensor)
        role = _g.k32s(_g.GO_ROLE_MAIN)

        out: Dict[str, Any] = {}
        for comp, key in (("X", "x_mm"), ("Y", "y_mm"), ("Z", "z_mm"),
                          ("XAngle", "x_angle_deg"), ("YAngle", "y_angle_deg"),
                          ("ZAngle", "z_angle_deg")):
            out[key] = float(getattr(lib.go, f"GoTransform_{comp}")(transform, role))
        return out

    def _read_active_area(self) -> Dict[str, Any]:
        """Read the active area without refreshing first.

        Returns:
            See `get_active_area()`.
        """
        lib = self._require_connected()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        role = _g.k32s(_g.GO_ROLE_MAIN)

        area: Dict[str, Any] = {}
        for field in self._ACTIVE_AREA_FIELDS:
            name = field.capitalize()
            area[f"{field}_mm"] = float(
                getattr(lib.go, f"GoSetup_ActiveArea{name}")(setup, role)
            )
            area[f"{field}_limit_min"] = float(
                getattr(lib.go, f"GoSetup_ActiveArea{name}LimitMin")(setup, role)
            )
            area[f"{field}_limit_max"] = float(
                getattr(lib.go, f"GoSetup_ActiveArea{name}LimitMax")(setup, role)
            )
        return area

    def set_active_area(
        self,
        x: Optional[float] = None,
        y: Optional[float] = None,
        z: Optional[float] = None,
        width: Optional[float] = None,
        length: Optional[float] = None,
        height: Optional[float] = None,
        flush: bool = True,
    ) -> Dict[str, Any]:
        """Change the region that the sensor measures.

        A smaller region, above all a smaller height, allows a higher frame rate.
        Nothing outside the region is measured, so leave room for the tallest feature.

        Values that are not given stay as they are. Every value is checked before any
        is written. Later calls to `configure()` keep the new values.

        Args:
            x: Corner position across the laser, in mm.
            y: Corner position along travel, in mm.
            z: Corner height, in mm.
            width: Size across the laser, in mm.
            length: Size along travel, in mm.
            height: Size in height, in mm.
            flush: If True, send the change to the sensor now.

        Returns:
            The resulting area, as from `get_active_area()`.

        Raises:
            ValueError: If nothing is given, or if a value is outside the sensor's
                limits.
        """
        requested = {
            "x": x, "y": y, "z": z,
            "width": width, "length": length, "height": height,
        }
        given = {k: v for k, v in requested.items() if v is not None}
        if not given:
            raise ValueError(
                "set_active_area() needs at least one of "
                f"{', '.join(self._ACTIVE_AREA_FIELDS)}"
            )

        lib = self._require_connected()
        self.refresh()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        role = _g.k32s(_g.GO_ROLE_MAIN)

        # Validate everything before writing anything, so a bad value can't
        # leave the area half-applied — a partially-written ROI could silently
        # clip the scan rather than failing outright.
        for field, value in given.items():
            name = field.capitalize()
            lo = float(getattr(lib.go, f"GoSetup_ActiveArea{name}LimitMin")(setup, role))
            hi = float(getattr(lib.go, f"GoSetup_ActiveArea{name}LimitMax")(setup, role))
            if hi > lo and not (lo <= float(value) <= hi):
                raise ValueError(
                    f"active area {field}={value} mm is outside the sensor's "
                    f"supported range [{lo:.3f}, {hi:.3f}] mm. These limits are "
                    "model- and configuration-dependent, so read them live with "
                    "get_active_area() rather than assuming the datasheet's."
                )

        for field, value in given.items():
            lib.call(
                f"GoSetup_SetActiveArea{field.capitalize()}",
                setup,
                role,
                _g.k64f(float(value)),
            )

        if flush:
            lib.call("GoSensor_Flush", self._sensor)
        self._unflushed = not flush

        # configure() re-applies self._active_area on every call (any field
        # it's already tracking, not just ones this particular configure()
        # call touches) — without updating it here too, a direct
        # set_active_area() call would be silently reverted by the next
        # configure() call for an unrelated setting (e.g. just frame_rate),
        # back to whatever configure() last knew about. Merge rather than
        # replace, matching "only the fields you pass are written" above.
        self._active_area = {**(self._active_area or {}), **given}

        applied = self._read_active_area()
        logger.info(
            "Gocator active area set: %s -> %s",
            given,
            {f"{f}_mm": applied[f"{f}_mm"] for f in self._ACTIVE_AREA_FIELDS},
        )
        return applied

    # ------------------------------------------------------------------
    # Subsampling / spacing interval / filters
    # ------------------------------------------------------------------

    def _uniform_spacing_is_on(self) -> bool:
        """Check whether the sensor resamples to even spacing.

        Returns:
            True if it does.
        """
        lib = self._require_connected()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        return bool(lib.go.GoSetup_UniformSpacingEnabled(setup))

    def get_subsampling(self) -> Dict[str, Any]:
        """Read the subsampling dividers.

        Returns:
            Dict with the dividers `x` and `z`, the allowed values `x_options` and
            `z_options`, and the sensor's own `x_system_value` and `z_system_value`.
            A divider of 1 is full resolution.
        """
        self.refresh()
        return self._read_subsampling()

    def _read_subsampling(self) -> Dict[str, Any]:
        """Read the dividers without refreshing first.

        Returns:
            See `get_subsampling()`.
        """
        lib = self._require_connected()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        role = _g.k32s(_g.GO_ROLE_MAIN)

        out: Dict[str, Any] = {}
        for axis in ("x", "z"):
            a = axis.upper()
            count = int(getattr(lib.go, f"GoSetup_{a}SubsamplingOptionCount")(setup, role))
            out[axis] = int(getattr(lib.go, f"GoSetup_{a}Subsampling")(setup, role))
            out[f"{axis}_options"] = [
                int(
                    getattr(lib.go, f"GoSetup_{a}SubsamplingOptionAt")(
                        setup, role, _g.kSize(i)
                    )
                )
                for i in range(count)
            ]
            out[f"{axis}_system_value"] = int(
                getattr(lib.go, f"GoSetup_{a}SubsamplingSystemValue")(setup, role)
            )
        return out

    def set_subsampling(
        self,
        x: Optional[int] = None,
        z: Optional[int] = None,
        flush: bool = True,
    ) -> Dict[str, Any]:
        """Change the subsampling dividers.

        X subsampling raises the highest frame rate about in proportion, at the cost of
        resolution across the laser. It works with and without uniform spacing. Later
        calls to `configure()` keep the new values.

        Args:
            x: Divider across the laser.
            z: Divider in height.
            flush: If True, send the change to the sensor now.

        Returns:
            The resulting values, as from `get_subsampling()`.

        Raises:
            ValueError: If nothing is given, or if the sensor does not offer a value.
        """
        if x is None and z is None:
            raise ValueError("set_subsampling() needs x= and/or z=")

        lib = self._require_connected()
        self.refresh()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        role = _g.k32s(_g.GO_ROLE_MAIN)
        available = self._read_subsampling()

        for axis, value in (("x", x), ("z", z)):
            if value is None:
                continue
            options = available[f"{axis}_options"]
            if options and int(value) not in options:
                raise ValueError(
                    f"{axis}_subsampling={value} is not offered by this sensor; "
                    f"supported dividers are {options}"
                )

        for axis, value in (("x", x), ("z", z)):
            if value is None:
                continue
            lib.call(
                f"GoSetup_Set{axis.upper()}Subsampling",
                setup,
                role,
                _g.k32u(int(value)),
            )

        if flush:
            lib.call("GoSensor_Flush", self._sensor)
        self._unflushed = not flush

        # See set_active_area()'s matching comment: configure() re-applies
        # self._subsampling on every call, so a direct set_subsampling()
        # call has to update it too or the next unrelated configure() call
        # would silently revert it.
        given = {k: v for k, v in (("x", x), ("z", z)) if v is not None}
        self._subsampling = {**(self._subsampling or {}), **given}

        applied = self._read_subsampling()
        logger.info("Gocator subsampling set: x=%s z=%s", applied["x"], applied["z"])
        return applied

    def get_spacing_interval(self) -> Dict[str, Any]:
        """Read the spacing of resampled points across the laser.

        Returns:
            Dict with `type`, `value_mm`, `limit_min` and `limit_max` (mm),
            `system_value_mm`, `custom_value_in_use`, and `available`, which is True
            only with uniform spacing.
        """
        self.refresh()
        return self._read_spacing_interval()

    def _read_spacing_interval(self) -> Dict[str, Any]:
        """Read the spacing without refreshing first.

        Returns:
            See `get_spacing_interval()`.
        """
        lib = self._require_connected()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        role = _g.k32s(_g.GO_ROLE_MAIN)
        return {
            "type": _name(
                _SPACING_INTERVAL_TYPES, lib.go.GoSetup_SpacingIntervalType(setup, role)
            ),
            "value_mm": float(lib.go.GoSetup_SpacingInterval(setup, role)),
            "limit_min": float(lib.go.GoSetup_SpacingIntervalLimitMin(setup, role)),
            "limit_max": float(lib.go.GoSetup_SpacingIntervalLimitMax(setup, role)),
            "system_value_mm": float(
                lib.go.GoSetup_SpacingIntervalSystemValue(setup, role)
            ),
            "custom_value_in_use": bool(
                lib.go.GoSetup_SpacingIntervalUsed(setup, role)
            ),
            "available": self._uniform_spacing_is_on(),
        }

    def set_spacing_interval(
        self,
        type: Optional[str] = None,
        value_mm: Optional[float] = None,
        flush: bool = True,
    ) -> Dict[str, Any]:
        """Change the spacing of resampled points across the laser.

        Later calls to `configure()` keep the new values.

        Args:
            type: `"max_res"`, `"balanced"`, `"max_speed"` or `"custom"`. Defaults to
                custom when a value is given.
            value_mm: Spacing in mm.
            flush: If True, send the change to the sensor now.

        Returns:
            The resulting values, as from `get_spacing_interval()`. Check
            `custom_value_in_use`, because some models ignore a custom value.

        Raises:
            ValueError: If nothing is given, or if the type or value is not allowed.
            UniformSpacingRequiredError: If uniform spacing is off.
        """
        if type is None and value_mm is None:
            raise ValueError("set_spacing_interval() needs type= and/or value_mm=")
        if not self._uniform_spacing_is_on():
            raise UniformSpacingRequiredError(
                "set_spacing_interval() requires uniform spacing, but the sensor "
                "is in point-cloud mode (uniform_spacing=False). The spacing "
                "interval is the pitch of the resampled X grid, which doesn't "
                "exist when resampling is off. Enable uniform spacing first, or "
                "drop this setting."
            )
        if type is None:
            type = "custom"
        if type not in _SPACING_INTERVAL_TYPE_VALUES:
            raise ValueError(
                f"spacing interval type={type!r} unknown; expected one of "
                f"{sorted(_SPACING_INTERVAL_TYPE_VALUES)}"
            )

        lib = self._require_connected()
        self.refresh()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        role = _g.k32s(_g.GO_ROLE_MAIN)

        if value_mm is not None:
            lo = float(lib.go.GoSetup_SpacingIntervalLimitMin(setup, role))
            hi = float(lib.go.GoSetup_SpacingIntervalLimitMax(setup, role))
            if hi > lo and not (lo <= float(value_mm) <= hi):
                raise ValueError(
                    f"spacing interval {value_mm} mm is outside the sensor's "
                    f"supported range [{lo:.4f}, {hi:.4f}] mm"
                )

        lib.call(
            "GoSetup_SetSpacingIntervalType",
            setup,
            role,
            _g.k32s(_SPACING_INTERVAL_TYPE_VALUES[type]),
        )
        if value_mm is not None:
            lib.call(
                "GoSetup_SetSpacingInterval", setup, role, _g.k64f(float(value_mm))
            )

        if flush:
            lib.call("GoSensor_Flush", self._sensor)
        self._unflushed = not flush

        # See set_active_area()'s matching comment. Uses the resolved
        # `type` (defaulted to "custom" above when omitted), not the raw
        # parameter, so the cache reflects what was actually applied.
        given = {k: v for k, v in (("type", type), ("value_mm", value_mm)) if v is not None}
        self._spacing_interval = {**(self._spacing_interval or {}), **given}

        applied = self._read_spacing_interval()
        logger.info("Gocator spacing interval set: %s", applied)
        return applied

    def get_filters(self) -> Dict[str, Dict[str, Any]]:
        """Read the state of every filter.

        Returns:
            Dict by filter name. Each entry has `available`, `enabled`, `window_mm`,
            `window_limit_min` and `window_limit_max` (mm).
        """
        self.refresh()
        return self._read_filters()

    def _read_filters(self) -> Dict[str, Dict[str, Any]]:
        """Read the filters without refreshing first.

        Returns:
            See `get_filters()`.
        """
        lib = self._require_connected()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        out: Dict[str, Dict[str, Any]] = {}
        for name, infix in _FILTERS.items():
            out[name] = {
                "available": bool(getattr(lib.go, f"GoSetup_{infix}Used")(setup)),
                "enabled": bool(getattr(lib.go, f"GoSetup_{infix}Enabled")(setup)),
                "window_mm": float(getattr(lib.go, f"GoSetup_{infix}Window")(setup)),
                "window_limit_min": float(
                    getattr(lib.go, f"GoSetup_{infix}WindowLimitMin")(setup)
                ),
                "window_limit_max": float(
                    getattr(lib.go, f"GoSetup_{infix}WindowLimitMax")(setup)
                ),
            }
        return out

    def set_filters(self, flush: bool = True, **filters: Any) -> Dict[str, Dict[str, Any]]:
        """Switch the sensor's filters on or off.

        Every window is checked before anything is written. Later calls to
        `configure()` keep the new values.

        Args:
            flush: If True, send the change to the sensor now.
            **filters: Names from `FILTER_NAMES`. A number switches the filter on with
                that window in mm. True or False switches it on or off without
                changing its window. None leaves it alone.

        Returns:
            The state of every filter, as from `get_filters()`.

        Raises:
            ValueError: If nothing is given, if a name is unknown, or if a window is
                outside the sensor's limits.
            UniformSpacingRequiredError: If uniform spacing is off.
        """
        if not filters:
            raise ValueError(
                f"set_filters() needs at least one of: {', '.join(_FILTERS)}"
            )
        unknown = [k for k in filters if k not in _FILTERS]
        if unknown:
            raise ValueError(
                f"unknown filter(s) {unknown}; expected any of {sorted(_FILTERS)}"
            )
        if not self._uniform_spacing_is_on():
            raise UniformSpacingRequiredError(
                f"set_filters({', '.join(sorted(filters))}) requires uniform "
                "spacing, but the sensor is in point-cloud mode "
                "(uniform_spacing=False). These filters run on the resampled X "
                "grid, which doesn't exist when resampling is off — the sensor "
                "reports them unavailable and the writes would be silently "
                "ignored. Enable uniform spacing, or drop the filters."
            )

        lib = self._require_connected()
        self.refresh()
        setup = lib.handle("GoSensor_Setup", self._sensor)

        # Validate every window before writing any, so a bad value can't
        # leave half the filters applied.
        for name, spec in filters.items():
            if isinstance(spec, bool) or spec is None:
                continue
            infix = _FILTERS[name]
            lo = float(getattr(lib.go, f"GoSetup_{infix}WindowLimitMin")(setup))
            hi = float(getattr(lib.go, f"GoSetup_{infix}WindowLimitMax")(setup))
            if hi > lo and not (lo <= float(spec) <= hi):
                raise ValueError(
                    f"{name} window {spec} mm is outside the sensor's supported "
                    f"range [{lo:.4f}, {hi:.4f}] mm"
                )

        for name, spec in filters.items():
            infix = _FILTERS[name]
            if spec is None:
                continue
            enable = bool(spec) if isinstance(spec, bool) else True
            lib.call(
                f"GoSetup_Enable{infix}",
                setup,
                _g.kBool(_g.kTRUE if enable else _g.kFALSE),
            )
            if not isinstance(spec, bool):
                lib.call(f"GoSetup_Set{infix}Window", setup, _g.k64f(float(spec)))

        if flush:
            lib.call("GoSensor_Flush", self._sensor)
        self._unflushed = not flush

        # See set_active_area()'s matching comment.
        self._filters = {**(self._filters or {}), **filters}

        applied = self._read_filters()
        logger.info(
            "Gocator filters set: %s",
            {k: (applied[k]["enabled"], applied[k]["window_mm"]) for k in filters},
        )
        return applied

    def solve_scan_rates(
        self,
        feed_rate_mm_s: Optional[float] = None,
        frame_rate_hz: Optional[float] = None,
        y_spacing_mm: Optional[float] = None,
        x_resolution_mm: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Work out a matching feed rate, frame rate and row spacing.

        They are linked by `row spacing = feed rate / frame rate`. Give any of them
        and the rest are worked out. Anything still open uses the sensor's highest
        frame rate, and a row spacing equal to the X resolution.

        This only calculates. It changes no setting and moves nothing. A frame rate
        above the sensor's limit is logged as a warning, not refused.

        Args:
            feed_rate_mm_s: Gantry speed in mm/s.
            frame_rate_hz: Profiles per second.
            y_spacing_mm: Distance between rows in mm.
            x_resolution_mm: Point spacing across the laser in mm. Read from the
                sensor if omitted.

        Returns:
            Dict with the three rates, `x_resolution_mm`, `frame_rate_max_hz`,
            `travel_axis` (gantry axis), `aspect_ratio` (row spacing over X
            resolution), and `isotropic`, which is True if rows are at least as close
            together as columns.

        Raises:
            ValueError: If a value is not positive, if three given values disagree,
                or if there is too little information.
        """
        lib = self._require_connected()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        ceiling = float(lib.go.GoSetup_FrameRateLimitMax(setup))

        for label, value in (
            ("feed_rate_mm_s", feed_rate_mm_s),
            ("frame_rate_hz", frame_rate_hz),
            ("y_spacing_mm", y_spacing_mm),
            ("x_resolution_mm", x_resolution_mm),
        ):
            if value is not None and float(value) <= 0:
                raise ValueError(f"{label} must be positive, got {value!r}")

        if x_resolution_mm is None:
            # In uniform-spacing mode the spacing interval IS the X pitch —
            # 0.124 mm configured read back as x_resolution_nm=124000 in the
            # 2026-08-02 scans. In point-cloud mode X is non-uniform, so this
            # is a representative figure rather than an exact one.
            x_resolution_mm = float(lib.go.GoSetup_SpacingInterval(setup, _g.k32s(_g.GO_ROLE_MAIN)))

        given = sum(v is not None for v in (feed_rate_mm_s, frame_rate_hz, y_spacing_mm))
        if given == 3:
            implied = float(feed_rate_mm_s) / float(frame_rate_hz)
            if abs(implied - float(y_spacing_mm)) > 1e-9 * max(1.0, implied):
                raise ValueError(
                    f"feed_rate_mm_s={feed_rate_mm_s}, frame_rate_hz={frame_rate_hz} "
                    f"and y_spacing_mm={y_spacing_mm} are inconsistent: the first "
                    f"two imply {implied:.6g} mm. Give any two and let this solve "
                    "the third."
                )
        else:
            # Fill in from the sensor, then solve for whatever is still missing.
            if frame_rate_hz is None and (feed_rate_mm_s is None or y_spacing_mm is None):
                frame_rate_hz = ceiling if ceiling > 0 else None
            if y_spacing_mm is None and feed_rate_mm_s is None:
                y_spacing_mm = x_resolution_mm      # isotropic target

            if feed_rate_mm_s is None:
                if frame_rate_hz is None or y_spacing_mm is None:
                    raise ValueError(
                        "not enough information: give at least one of "
                        "feed_rate_mm_s / frame_rate_hz / y_spacing_mm, or "
                        "ensure the sensor reports a frame-rate ceiling"
                    )
                feed_rate_mm_s = float(frame_rate_hz) * float(y_spacing_mm)
            elif frame_rate_hz is None:
                frame_rate_hz = float(feed_rate_mm_s) / float(y_spacing_mm)
            elif y_spacing_mm is None:
                y_spacing_mm = float(feed_rate_mm_s) / float(frame_rate_hz)

        if ceiling > 0 and float(frame_rate_hz) > ceiling + 1e-6:
            # Informative only — this method writes nothing to the sensor,
            # so an over-ceiling result is something to flag loudly and let
            # the caller decide about, not fail on. configure()/
            # set_frame_rate() still raise for the same condition, since
            # those actually try to apply it.
            logger.warning(
                "solve_scan_rates: frame_rate_hz=%.3f exceeds the sensor's live "
                "ceiling of %.3f Hz in its current configuration. Raise the "
                "ceiling first — shrink the active area, use x subsampling, or "
                "enable uniform spacing (each measured to help; see "
                "docs/subsystems/scanner.md on the archive/docs-pre-rework branch) "
                "— or lower the feed rate.",
                float(frame_rate_hz), ceiling,
            )

        travel_axis = self._mounting.grid_axes()[0]
        result = {
            "feed_rate_mm_s": float(feed_rate_mm_s),
            "frame_rate_hz": float(frame_rate_hz),
            "y_spacing_mm": float(y_spacing_mm),
            "x_resolution_mm": float(x_resolution_mm),
            "frame_rate_max_hz": ceiling,
            "travel_axis": travel_axis,
            "isotropic": float(y_spacing_mm) <= float(x_resolution_mm) + 1e-12,
            "aspect_ratio": float(y_spacing_mm) / float(x_resolution_mm),
        }
        logger.info(
            "Scan rates: feed %.3f mm/s on gantry %s at %.3f Hz -> Y spacing "
            "%.4f mm (X resolution %.4f mm, ceiling %.1f Hz)",
            result["feed_rate_mm_s"], travel_axis, result["frame_rate_hz"],
            result["y_spacing_mm"], result["x_resolution_mm"], ceiling,
        )
        return result

    # ------------------------------------------------------------------
    # Frame rate
    # ------------------------------------------------------------------

    def get_frame_rate(self) -> Dict[str, Any]:
        """Read the frame rate.

        Returns:
            Dict with `hz`, `limit_min` and `limit_max` (Hz), and `max_mode`. The
            highest rate depends on the other settings.
        """
        self.refresh()
        return self._read_frame_rate()

    def _read_frame_rate(self) -> Dict[str, Any]:
        """Read the frame rate without refreshing first.

        Returns:
            See `get_frame_rate()`.
        """
        lib = self._require_connected()
        setup = lib.handle("GoSensor_Setup", self._sensor)
        return {
            "hz": float(lib.go.GoSetup_FrameRate(setup)),
            "limit_min": float(lib.go.GoSetup_FrameRateLimitMin(setup)),
            "limit_max": float(lib.go.GoSetup_FrameRateLimitMax(setup)),
            "max_mode": bool(lib.go.GoSetup_MaxFrameRateEnabled(setup)),
        }

    def set_frame_rate(
        self,
        hz: Optional[float] = None,
        max_mode: Optional[bool] = None,
        flush: bool = True,
    ) -> Dict[str, Any]:
        """Change the frame rate only.

        Later calls to `configure()` keep the new value.

        Args:
            hz: Profiles per second.
            max_mode: True to run as fast as the sensor allows.
            flush: If True, send the change to the sensor now.

        Returns:
            Dict with `frame_rate_hz`, as the sensor reports it, and
            `frame_rate_max`.

        Raises:
            ValueError: If both or neither are given, or if the rate is outside the
                sensor's current limits.
        """
        if hz is not None and max_mode:
            raise ValueError(
                "set_frame_rate() got both hz and max_mode=True — these are "
                "mutually exclusive. Pass an explicit rate, or max_mode=True "
                "to use the sensor's current maximum, not both."
            )
        if hz is None and not max_mode:
            raise ValueError("set_frame_rate() needs hz= and/or max_mode=True")

        lib = self._require_connected()
        self.refresh()
        setup = lib.handle("GoSensor_Setup", self._sensor)

        if max_mode:
            lib.call("GoSetup_EnableMaxFrameRate", setup, _g.kBool(_g.kTRUE))
        else:
            lo = float(lib.go.GoSetup_FrameRateLimitMin(setup))
            hi = float(lib.go.GoSetup_FrameRateLimitMax(setup))
            if hi > 0 and not (lo <= float(hz) <= hi):
                raise ValueError(
                    f"frame_rate hz={hz} is outside the sensor's current supported "
                    f"range [{lo:.3f}, {hi:.3f}] Hz. The upper limit depends on "
                    "field of view, exposure, and uniform spacing — lower the "
                    "rate, or relax those settings to raise the ceiling."
                )
            lib.call("GoSetup_EnableMaxFrameRate", setup, _g.kBool(_g.kFALSE))
            lib.call("GoSetup_SetFrameRate", setup, _g.k64f(float(hz)))

        if flush:
            lib.call("GoSensor_Flush", self._sensor)
        self._unflushed = not flush

        achieved = float(lib.go.GoSetup_FrameRate(setup))
        if not max_mode and abs(achieved - float(hz)) > 1e-3:
            logger.warning(
                "Sensor accepted frame rate %.3f Hz but reports %.3f Hz; "
                "using the reported value for Y-spacing bookkeeping.",
                float(hz), achieved,
            )

        # See set_active_area()'s matching comment: configure() re-applies
        # self._frame_rate_hz/self._frame_rate_max whenever a caller
        # doesn't explicitly override them, so this direct call has to
        # update both or the next unrelated configure() call would
        # silently revert the rate.
        self._frame_rate_hz = achieved
        self._frame_rate_max = bool(max_mode)

        logger.info(
            "Gocator frame rate set: hz=%s max_mode=%s -> %.3f Hz",
            hz, max_mode, achieved,
        )
        return {"frame_rate_hz": self._frame_rate_hz, "frame_rate_max": self._frame_rate_max}

    @_stages_edits
    def configure(
        self,
        mode: Optional[str] = None,
        travel_speed_mm_s: Optional[float] = None,
        frame_rate_hz: Optional[float] = None,
        frame_rate_max: Optional[bool] = None,
        fixed_length_mm: Optional[float] = None,
        exposure_us: Optional[float] = None,
        uniform_spacing: Optional[bool] = None,
        active_area: Optional[Dict[str, float]] = None,
        subsampling: Optional[Dict[str, int]] = None,
        spacing_interval: Optional[Dict[str, Any]] = None,
        filters: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Apply the settings for a surface scan or a single profile.

        Values that are not given come from the last call or the config. Settings that
        neither names keep the value the sensor has.

        In surface mode, a software trigger starts a surface of fixed length, and time
        spaces the rows. The sensor has no encoder, so it relies on
        `travel_speed_mm_s` to work out positions along travel. If that differs from
        the gantry's real speed, the scan is distorted.

        The travel speed is stored in the sensor's flash memory, so it is written only
        when it changes.

        If a check fails, unsent changes are dropped. The last check, on the highest
        frame rate, happens after the settings have been sent.

        Args:
            mode: `"surface"` or `"profile"`. Becomes the mode for later scans too.
            travel_speed_mm_s: Gantry speed during the scan, in mm/s. Surface only.
            frame_rate_hz: Profiles per second.
            frame_rate_max: True to run as fast as the sensor allows.
            fixed_length_mm: Length of the surface, in mm. Surface only.
            exposure_us: Exposure time in µs.
            uniform_spacing: True for even spacing, False for a point cloud.
            active_area: Options for `set_active_area()`.
            subsampling: Options for `set_subsampling()`.
            spacing_interval: Options for `set_spacing_interval()`.
            filters: Options for `set_filters()`.

        Returns:
            Dict of the settings now in use.

        Raises:
            ValueError: If values conflict or are outside the sensor's limits.
            UniformSpacingRequiredError: If filters or a spacing interval are given
                with uniform spacing off.
        """
        if frame_rate_hz is not None and frame_rate_max:
            raise ValueError(
                "configure() got both frame_rate_hz and frame_rate_max=True — "
                "these are mutually exclusive. Pass an explicit rate, or "
                "frame_rate_max=True to use the sensor's current maximum, "
                "not both."
            )

        effective_mode = mode if mode is not None else self._mode
        if effective_mode not in ("surface", "profile"):
            raise ValueError(
                f"configure() got mode={effective_mode!r} — must be "
                "'surface' or 'profile'."
            )
        if effective_mode == "profile":
            surface_only = [
                label
                for label, value in (
                    ("fixed_length_mm", fixed_length_mm),
                    ("travel_speed_mm_s", travel_speed_mm_s),
                )
                if value is not None
            ]
            if surface_only:
                raise ValueError(
                    f"configure() got {' and '.join(surface_only)} together "
                    "with mode='profile' — these are surface-generation-only "
                    "settings and don't apply to a single profile exposure. "
                    "Drop them, or use mode='surface'."
                )

        # Catch uniform-spacing-only settings against the value this call is
        # about to apply, before writing anything. Checking the live sensor
        # state instead would miss the common case: turning uniform spacing
        # off and passing filters in the same call.
        effective_uniform = (
            uniform_spacing if uniform_spacing is not None else self._uniform_spacing
        )
        if effective_uniform is False:
            conflicting = [
                label
                for label, value in (("filters", filters),
                                     ("spacing_interval", spacing_interval))
                if value
            ]
            if conflicting:
                raise UniformSpacingRequiredError(
                    f"configure() got {' and '.join(conflicting)} together with "
                    "uniform_spacing=False (point-cloud mode). These act on the "
                    "resampled X grid, which doesn't exist when resampling is "
                    "off — the sensor reports them unavailable and the writes "
                    "would be silently ignored. Either enable uniform spacing "
                    "or drop them. (Subsampling is unaffected and works in "
                    "both modes.)"
                )

        lib = self._require_connected()

        speed = travel_speed_mm_s if travel_speed_mm_s is not None else self._travel_speed_mm_s
        use_max = frame_rate_max if frame_rate_max is not None else self._frame_rate_max
        # Ignore any stale self._frame_rate_hz from an earlier explicit-rate
        # configure() call when max mode is what's actually being asked for
        # this time — otherwise frame_rate_max=True could still trip the
        # mutual-exclusivity intent via carried-over state.
        rate = None if use_max else (frame_rate_hz if frame_rate_hz is not None else self._frame_rate_hz)
        length = fixed_length_mm if fixed_length_mm is not None else self._fixed_length_mm
        exposure = exposure_us if exposure_us is not None else self._exposure_us
        if uniform_spacing is not None:
            self._uniform_spacing = bool(uniform_spacing)

        setup = lib.handle("GoSensor_Setup", self._sensor)

        # Active area first: it drives the frame-rate ceiling that the rate
        # logic below validates against, so applying it afterwards would
        # validate against a stale limit. Deferred flush — the one at the end
        # of this method covers it.
        if active_area is not None:
            self._active_area = dict(active_area)
        if self._active_area:
            self.set_active_area(flush=False, **self._active_area)

        lib.call(
            "GoSetup_SetScanMode",
            setup,
            _g.k32s(_g.GO_MODE_SURFACE if effective_mode == "surface" else _g.GO_MODE_PROFILE),
        )

        if effective_mode == "surface":
            # Time trigger: the encoderless path. Y spacing comes from travel speed.
            lib.call("GoSetup_SetTriggerSource", setup, _g.k32s(_g.GO_TRIGGER_TIME))
        else:
            # Software trigger: one GoSensor_Trigger() call = one profile
            # exposure (GoSensor_Trigger's doc comment: "will trigger
            # individual frames in Profile ... mode" — see
            # archive/docs-pre-rework:docs/archive/gocator/GOCATOR_SDK_NOTES.md §2). There's no
            # travel to space triggers against, so TIME's free-run has
            # nothing to offer here.
            lib.call("GoSetup_SetTriggerSource", setup, _g.k32s(_g.GO_TRIGGER_SOFTWARE))

        if use_max:
            # Explicitly requested, regardless of whether a previous
            # configure() call left max-frame-rate mode disabled in sensor
            # flash — the achieved rate is read back after flushing, below,
            # since GoSetup_FrameRateLimitMax is itself dynamic (depends on
            # FOV/exposure/uniform spacing, and on max-frame-rate mode being
            # enabled at all — see archive/docs-pre-rework:docs/subsystems/scanner.md).
            lib.call("GoSetup_EnableMaxFrameRate", setup, _g.kBool(_g.kTRUE))
            self._frame_rate_hz = None   # unknown until read back post-flush
            self._frame_rate_max = True
        elif rate:
            # The achievable max depends on FOV/exposure/spacing, so it's read
            # live rather than assumed from the datasheet — on this 2690 at
            # stock settings it's ~443 Hz, far below the datasheet's 10 kHz
            # headline figure (which needs reduced FOV + uniform spacing off).
            lo = float(lib.go.GoSetup_FrameRateLimitMin(setup))
            hi = float(lib.go.GoSetup_FrameRateLimitMax(setup))
            if hi > 0 and not (lo <= float(rate) <= hi):
                raise ValueError(
                    f"frame_rate_hz={rate} outside the sensor's current supported "
                    f"range [{lo:.3f}, {hi:.3f}] Hz. The upper limit depends on "
                    "field of view, exposure, and uniform spacing — lower the "
                    "rate, or relax those settings to raise the ceiling."
                )
            lib.call("GoSetup_EnableMaxFrameRate", setup, _g.kBool(_g.kFALSE))
            lib.call("GoSetup_SetFrameRate", setup, _g.k64f(float(rate)))
            self._frame_rate_hz = float(rate)
            self._frame_rate_max = False

        if exposure:
            lib.call(
                "GoSetup_SetExposure",
                setup,
                _g.k32s(_g.GO_ROLE_MAIN),
                _g.k64f(float(exposure)),
            )
            self._exposure_us = float(exposure)

        if self._uniform_spacing is not None:
            lib.call(
                "GoSetup_EnableUniformSpacing",
                setup,
                _g.kBool(_g.kTRUE if self._uniform_spacing else _g.kFALSE),
            )

        # Subsampling before the spacing interval and filters: it works in
        # both modes and shifts the X resolution those are then sized
        # against. Each defers its own flush to the single one below.
        if subsampling is not None:
            self._subsampling = dict(subsampling)
        if self._subsampling:
            self.set_subsampling(flush=False, **self._subsampling)

        # These two need uniform spacing, which was just applied above — so
        # their own live checks now see the intended state, not the previous
        # one. The guard at the top of this method has already rejected the
        # conflicting combination.
        if spacing_interval is not None:
            self._spacing_interval = dict(spacing_interval)
        if self._spacing_interval:
            self.set_spacing_interval(flush=False, **self._spacing_interval)

        if filters is not None:
            self._filters = dict(filters)
        if self._filters:
            self.set_filters(flush=False, **self._filters)

        if effective_mode == "surface":
            # Fixed-length surface, started by our software trigger. Neither
            # this state machine nor the travel-speed write below has any
            # profile-mode meaning — a profile is one instantaneous exposure,
            # not a sequence stitched together over travel.
            surface = lib.handle("GoSetup_SurfaceGeneration", setup)
            lib.call(
                "GoSurfaceGeneration_SetGenerationType",
                surface,
                _g.k32s(_g.GO_SURFACE_GENERATION_TYPE_FIXED_LENGTH),
            )
            lib.call(
                "GoSurfaceGenerationFixedLength_SetStartTrigger",
                surface,
                _g.k32s(_g.GO_SURFACE_GENERATION_START_TRIGGER_SOFTWARE),
            )
            if length:
                lo = float(lib.go.GoSurfaceGenerationFixedLength_LengthLimitMin(surface))
                hi = float(lib.go.GoSurfaceGenerationFixedLength_LengthLimitMax(surface))
                if hi > 0 and not (lo <= float(length) <= hi):
                    raise ValueError(
                        f"fixed_length_mm={length} outside the sensor's supported "
                        f"range [{lo}, {hi}] mm"
                    )
                lib.call(
                    "GoSurfaceGenerationFixedLength_SetLength",
                    surface,
                    _g.k64f(float(length)),
                )
                self._fixed_length_mm = float(length)

            # Travel speed lives on GoTransform and writes to flash — only
            # touch it when it actually changes.
            if speed:
                transform = lib.handle("GoSensor_Transform", self._sensor)
                current = float(lib.go.GoTransform_Speed(transform))
                if abs(current - float(speed)) > 1e-6:
                    logger.info(
                        "Updating Gocator travel speed %.4f -> %.4f mm/s (writes flash)",
                        current,
                        float(speed),
                    )
                    lib.call("GoTransform_SetSpeed", transform, _g.k64f(float(speed)))
                self._travel_speed_mm_s = float(speed)

        lib.call("GoSensor_Flush", self._sensor)
        self._unflushed = False

        if use_max:
            # There is no "requested" rate to validate against here — max
            # mode means "whatever the sensor can do," so just read it back
            # for Y-spacing bookkeeping (see the module docstring's
            # encoderless-scanning note: Y spacing = travel_speed /
            # frame_rate, so downstream code needs a real number here, not
            # None).
            self._frame_rate_hz = float(lib.go.GoSetup_FrameRate(setup))
            logger.info(
                "Max frame rate mode: sensor running at %.3f Hz",
                self._frame_rate_hz,
            )

        # Re-check the frame rate *after* flushing. The sensor's reported
        # ceiling is dynamic — observed on hardware 2026-07-30 dropping from
        # 443.127 Hz to 221.563 Hz once max-frame-rate mode was disabled — so
        # the pre-write check above can pass and still leave the sensor holding
        # an unachievable rate. That matters because Y spacing is
        # travel_speed / frame_rate: if the sensor silently runs slower than we
        # asked, the travel axis is scaled wrong and the scan is quietly
        # distorted rather than obviously broken. Only meaningful for the
        # explicit-rate path — use_max already read back the true rate above.
        if not use_max and self._frame_rate_hz:
            achieved = float(lib.go.GoSetup_FrameRate(setup))
            ceiling = float(lib.go.GoSetup_FrameRateLimitMax(setup))
            if ceiling > 0 and self._frame_rate_hz > ceiling + 1e-6:
                raise ValueError(
                    f"Sensor reports a maximum frame rate of {ceiling:.3f} Hz "
                    f"after applying this configuration, but frame_rate_hz is "
                    f"{self._frame_rate_hz:.3f} Hz. The sensor cannot deliver "
                    "that rate, so Y spacing (travel_speed / frame_rate) would "
                    f"be wrong. Set frame_rate_hz <= {ceiling:.3f}, or reduce "
                    "exposure / field of view / disable uniform spacing to "
                    "raise the ceiling. Note this ceiling is dynamic — it "
                    "depends on the rest of the configuration."
                )
            if abs(achieved - self._frame_rate_hz) > 1e-3:
                logger.warning(
                    "Sensor accepted frame rate %.3f Hz but reports %.3f Hz; "
                    "using the reported value for Y-spacing bookkeeping.",
                    self._frame_rate_hz,
                    achieved,
                )
                self._frame_rate_hz = achieved

        self._mode = effective_mode

        applied = {
            "mode": effective_mode,
            "travel_speed_mm_s": self._travel_speed_mm_s,
            "frame_rate_hz": self._frame_rate_hz,
            "frame_rate_max": use_max,
            "fixed_length_mm": self._fixed_length_mm,
            "uniform_spacing": self._uniform_spacing,
            "active_area": self._active_area,
            "subsampling": self._subsampling,
            "spacing_interval": self._spacing_interval,
            "filters": self._filters,
            "exposure_us": self._exposure_us,
            "trigger_source": "time" if effective_mode == "surface" else "software",
            "surface_generation": "fixed_length" if effective_mode == "surface" else None,
            "start_trigger": "software" if effective_mode == "surface" else None,
        }
        logger.info("Gocator configured: %s", applied)
        return applied
