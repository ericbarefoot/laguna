"""Build survey plans from the `surveys` config section.

Unknown keys are errors, so a misspelled setting cannot fall back to a default
without anyone noticing.
"""

from __future__ import annotations

import dataclasses
from typing import Any, Dict, Optional, Tuple

from .survey import Survey, Tile, Traverse

#: Keys that schedule or tune a survey rather than describe its geometry.
SCHEDULING_KEYS = ("interval_s", "trigger_at", "use_schedule")
RUNNER_KEYS = ("max_scan_speed_mm_s",)

_KINDS = {"tile": Tile, "traverse": Traverse}

#: Tile arguments a ``roi:`` entry derives itself, so spelling them out is a contradiction.
_ROI_DERIVED_KEYS = ("origin", "length_mm", "width_mm", "overlap", "step_axis")
_ROI_KEYS = ("x_mm", "y_mm", "z_mm")


def build_survey(name: str, spec: Dict[str, Any], lab: Optional[Any] = None) -> Tuple[Survey, Dict[str, Any]]:
    """Build one survey from its config entry.

    Without a lab this only checks the geometry, using a stand-in for values that
    have to come from the scanner. Build the survey again with a connected lab
    before running it.

    Args:
        name: Survey name, used in error messages.
        spec: Config entry. `kind` is `tile` or `traverse`; the other keys are the
            fields of `Tile` or `Traverse`. A tile can give a region as `roi` with
            `x_mm`, `y_mm` and `z_mm`, and `swath_mm: auto` to use the scanner's
            active area.
        lab: Connected lab, used for the live swath width and the frames.

    Returns:
        Tuple of the survey and the keyword options for `SurveyRunner`.

    Raises:
        ValueError: If the entry is invalid.
    """
    if not isinstance(spec, dict):
        raise ValueError(f"[surveys.{name}] must be a mapping, got {type(spec).__name__}")
    spec = dict(spec)
    kind = spec.pop("kind", None)
    if kind not in _KINDS:
        raise ValueError(f"[surveys.{name}] 'kind' must be one of {sorted(_KINDS)}, got {kind!r}")
    if spec.get("use_schedule"):
        raise ValueError(
            f"[surveys.{name}] 'use_schedule' isn't supported for surveys — "
            "use interval_s or trigger_at"
        )

    runner_options = {k: spec.pop(k) for k in RUNNER_KEYS if k in spec}
    for key in SCHEDULING_KEYS:
        spec.pop(key, None)

    cls = _KINDS[kind]
    if "roi" in spec:
        if kind != "tile":
            raise ValueError(f"[surveys.{name}] 'roi' is only valid for kind 'tile'")
        return _tile_from_roi(name, spec, lab), runner_options
    allowed = {f.name for f in dataclasses.fields(cls)}
    unknown = sorted(set(spec) - allowed)
    if unknown:
        raise ValueError(
            f"[surveys.{name}] unknown key(s) {unknown} for kind {kind!r}. "
            f"Allowed: {sorted(allowed | set(RUNNER_KEYS) | set(SCHEDULING_KEYS) | {'kind'})}"
        )

    if kind == "tile" and spec.get("swath_mm") == "auto":
        spec["swath_mm"] = _auto_swath(name, spec, lab)
    try:
        return cls(**spec), runner_options
    except TypeError as exc:                      # a required field is missing
        raise ValueError(f"[surveys.{name}] {exc}") from exc


def _tile_from_roi(name: str, spec: Dict[str, Any], lab: Optional[Any]) -> Tile:
    """Build a tile from an entry with a `roi` key.

    Args:
        name: Survey name, used in error messages.
        spec: Config entry without its scheduling and runner keys.
        lab: Connected lab, or None to check the geometry only.

    Returns:
        The tile.

    Raises:
        ValueError: If the entry is invalid, or sets a value that the region
            already determines.
    """
    spec = dict(spec)
    roi = spec.pop("roi")
    if not isinstance(roi, dict) or set(roi) != set(_ROI_KEYS):
        raise ValueError(
            f"[surveys.{name}] 'roi' must be a mapping with exactly the keys {list(_ROI_KEYS)}"
        )
    contradictory = sorted(set(spec) & set(_ROI_DERIVED_KEYS))
    if contradictory:
        raise ValueError(
            f"[surveys.{name}] {contradictory} come from 'roi' — remove them, or drop 'roi' "
            "to give the tile geometry by hand"
        )
    tile_fields = {f.name for f in dataclasses.fields(Tile)} - set(_ROI_DERIVED_KEYS)
    planner_keys = {"min_overlap", "gantry_axis", "center_single_pass"}
    unknown = sorted(set(spec) - tile_fields - planner_keys)
    if unknown:
        raise ValueError(
            f"[surveys.{name}] unknown key(s) {unknown} for a tile with 'roi'. "
            f"Allowed: {sorted(tile_fields | planner_keys | set(RUNNER_KEYS) | set(SCHEDULING_KEYS) | {'kind', 'roi'})}"
        )

    x_mm, y_mm = roi["x_mm"], roi["y_mm"]
    swath = spec.pop("swath_mm", None)
    if swath == "auto":
        swath = None
    if lab is None:
        # Setup-time check, before anything is connected: the real swath and
        # frames are only available per firing. Any positive stand-in
        # validates the region itself.
        if swath is None:
            swath = max(abs(float(hi) - float(lo)) for lo, hi in (x_mm, y_mm)) or 1.0
        if spec.get("gantry_axis") is not None and "axis" not in spec:
            spec.pop("gantry_axis")
            spec["axis"] = "X"
    try:
        return Tile.from_roi(x_mm, y_mm, roi["z_mm"], swath_mm=swath, lab=lab, **spec)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"[surveys.{name}] {exc}") from exc


def _auto_swath(name: str, spec: Dict[str, Any], lab: Optional[Any]) -> float:
    """Get the swath width for `swath_mm: auto`.

    Args:
        name: Survey name, used in error messages.
        spec: Tile config entry.
        lab: Connected lab, or None to use `width_mm` as a stand-in.

    Returns:
        Swath width in mm.

    Raises:
        ValueError: If the instrument cannot report an active area, or if
            `width_mm` is missing when there is no lab.
    """
    if lab is None:
        if "width_mm" not in spec:
            raise ValueError(f"[surveys.{name}] 'width_mm' is required")
        return float(spec["width_mm"])               # stand-in, geometry check only
    instrument = spec.get("instrument", "gocator")
    scanner = getattr(lab, instrument, None)
    if scanner is None or not hasattr(scanner, "get_active_area"):
        raise ValueError(
            f"[surveys.{name}] swath_mm: auto needs {instrument!r} to report an active "
            "area — set swath_mm to a number instead"
        )
    return float(scanner.get_active_area()["width_mm"])


def survey_instruments(survey: Survey) -> Tuple[str, ...]:
    """List the instruments that a survey uses.

    Args:
        survey: The survey.

    Returns:
        Instrument names without repeats, in order of first use.
    """
    seen: Dict[str, None] = {}
    for p in survey.passes():
        seen.setdefault(p.instrument)
    return tuple(seen)
