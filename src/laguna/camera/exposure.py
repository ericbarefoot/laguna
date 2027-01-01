"""Fixed exposure and white balance for the Raspberry Pi cameras.

The `pi_cameras.exposure` config section has three modes:

- `auto`: the camera decides for every frame, so frames can differ.
- `manual`: values written in the config, with optional values for each host.
- `calibrated`: values for each host from a calibration file.

The last two are locked modes. They never fall back to automatic exposure.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Optional, Tuple

MODES = ("auto", "manual", "calibrated")
CALIBRATION_FORMAT = 1

# Sanity bounds, not hardware limits: they catch a typo (seconds for
# microseconds, a swapped red/blue pair) before it ruins a run's frames.
MAX_EXPOSURE_US = 10_000_000
MAX_GAIN = 64.0
MAX_COLOUR_GAIN = 32.0

#: Relative difference between requested and reported values that raises an
#: ``exposure_mismatch`` warning. The sensor quantises exposure to whole
#: sensor lines and gain to its register steps, so exact equality is never
#: expected.
MISMATCH_TOLERANCE = 0.05


@dataclass(frozen=True)
class ExposureControls:
    """Fixed exposure values for one camera.

    Attributes:
        exposure_time_us: Exposure time in µs.
        analogue_gain: Sensor gain, 1 or more.
        awb_gains: White-balance gains for red and blue.
    """

    exposure_time_us: int
    analogue_gain: float
    awb_gains: Tuple[float, float]

    def __post_init__(self) -> None:
        """Check that the values are plausible.

        The limits catch typing errors. They are not the camera's own limits.

        Raises:
            ValueError: If a value is not a number or is out of range.
        """
        t, g = self.exposure_time_us, self.analogue_gain
        if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t):
            raise ValueError(f"exposure_time_us must be a number, got {t!r}")
        if not 1 <= t <= MAX_EXPOSURE_US:
            raise ValueError(f"exposure_time_us must be 1..{MAX_EXPOSURE_US}, got {t}")
        if isinstance(g, bool) or not isinstance(g, (int, float)) or not math.isfinite(g):
            raise ValueError(f"analogue_gain must be a number, got {g!r}")
        if not 1.0 <= g <= MAX_GAIN:
            raise ValueError(f"analogue_gain must be 1..{MAX_GAIN}, got {g}")
        try:
            r, b = self.awb_gains
        except (TypeError, ValueError):
            raise ValueError(f"awb_gains must be [red, blue], got {self.awb_gains!r}") from None
        for name, v in (("red", r), ("blue", b)):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValueError(f"awb_gains {name} must be a number, got {v!r}")
            if not 0 < v <= MAX_COLOUR_GAIN:
                raise ValueError(f"awb_gains {name} must be in (0, {MAX_COLOUR_GAIN}], got {v}")

    @classmethod
    def from_dict(cls, d: Mapping[str, Any], where: str = "exposure") -> "ExposureControls":
        """Build the values from a config or calibration entry.

        Args:
            d: Entry with `exposure_time_us`, `analogue_gain` and `awb_gains`.
            where: Name of the source, for error messages.

        Returns:
            The values.

        Raises:
            ValueError: If a value is missing or invalid.
        """
        missing = [k for k in ("exposure_time_us", "analogue_gain", "awb_gains") if k not in d]
        if missing:
            raise ValueError(f"{where}: missing {', '.join(missing)}")
        awb = d["awb_gains"]
        try:
            awb_t = (float(awb[0]), float(awb[1]))
            if len(awb) != 2:
                raise ValueError
        except (TypeError, ValueError, IndexError):
            raise ValueError(f"{where}: awb_gains must be [red, blue], got {awb!r}") from None
        try:
            return cls(
                exposure_time_us=int(round(d["exposure_time_us"])),
                analogue_gain=float(d["analogue_gain"]),
                awb_gains=awb_t,
            )
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{where}: {exc}") from None

    def to_dict(self) -> Dict[str, Any]:
        """Return the values in a form that JSON can hold.

        Returns:
            Dict that `from_dict()` and the Pi agent can read.
        """
        return {
            "exposure_time_us": int(self.exposure_time_us),
            "analogue_gain": float(self.analogue_gain),
            "awb_gains": [float(self.awb_gains[0]), float(self.awb_gains[1])],
        }


def compare_controls(
    expected: ExposureControls,
    exposure_time_us: Optional[float],
    analogue_gain: Optional[float],
    colour_gains: Optional[Iterable[float]],
    tolerance: float = MISMATCH_TOLERANCE,
) -> Optional[str]:
    """Compare the requested values with the ones a frame was taken with.

    Args:
        expected: Requested values.
        exposure_time_us: Reported exposure time in µs.
        analogue_gain: Reported gain.
        colour_gains: Reported gains for red and blue.
        tolerance: Largest relative difference to accept. Small differences are
            normal, because the sensor works in steps.

    Returns:
        Description of the differences, or None if there are none. A value that
        was not reported counts as a difference.
    """
    problems = []

    def _check(name: str, want: float, got: Optional[float]) -> None:
        if got is None or not math.isfinite(got):
            problems.append(f"{name} not reported (wanted {want:g})")
        elif abs(got - want) > tolerance * abs(want):
            problems.append(f"{name} {got:g} != {want:g}")

    _check("exposure_time_us", expected.exposure_time_us, exposure_time_us)
    _check("analogue_gain", expected.analogue_gain, analogue_gain)
    got_cg = list(colour_gains) if colour_gains is not None else [None, None]
    if len(got_cg) != 2:
        got_cg = [None, None]
    _check("colour_gain_red", expected.awb_gains[0], got_cg[0])
    _check("colour_gain_blue", expected.awb_gains[1], got_cg[1])
    return "; ".join(problems) if problems else None


@dataclass
class ExposureSettings:
    """The `pi_cameras.exposure` settings for the whole array.

    Attributes:
        mode: `"auto"`, `"manual"` or `"calibrated"`.
        manual: Values for every host, in manual mode.
        per_host: Values by host that replace `manual`.
        calibrated: Values by host from the calibration file.
        calibration_file: Path of that file.
        warmup_s: Settling time for a calibration, in seconds.
    """

    mode: str = "auto"
    manual: Optional[ExposureControls] = None
    per_host: Dict[str, ExposureControls] = field(default_factory=dict)
    calibrated: Dict[str, ExposureControls] = field(default_factory=dict)
    calibration_file: Optional[Path] = None
    warmup_s: float = 5.0

    @classmethod
    def from_config(cls, cfg: Optional[Mapping[str, Any]]) -> "ExposureSettings":
        """Read the settings from a config section.

        In calibrated mode, this also loads the calibration file.

        Args:
            cfg: The section. Empty or None means automatic.

        Returns:
            The settings.

        Raises:
            ValueError: If a setting is invalid, or if the calibration file is missing
                or unreadable.
        """
        cfg = dict(cfg or {})
        mode = cfg.get("mode", "auto")
        if mode not in MODES:
            raise ValueError(f"pi_cameras.exposure.mode must be one of {MODES}, got {mode!r}")
        warmup_s = float(cfg.get("warmup_s", 5.0))
        if not 1.0 <= warmup_s <= 120.0:
            raise ValueError(f"pi_cameras.exposure.warmup_s must be 1..120, got {warmup_s}")
        cal_file = cfg.get("calibration_file")
        settings = cls(
            mode=mode,
            calibration_file=Path(os.path.expanduser(cal_file)) if cal_file else None,
            warmup_s=warmup_s,
        )
        if mode == "manual":
            keys = ("exposure_time_us", "analogue_gain", "awb_gains")
            if any(k in cfg for k in keys):
                settings.manual = ExposureControls.from_dict(cfg, "pi_cameras.exposure")
            for host, hcfg in (cfg.get("per_host") or {}).items():
                merged = {k: cfg[k] for k in keys if k in cfg}
                merged.update(hcfg or {})
                settings.per_host[host] = ExposureControls.from_dict(
                    merged, f"pi_cameras.exposure.per_host.{host}"
                )
            if settings.manual is None and not settings.per_host:
                raise ValueError(
                    "pi_cameras.exposure.mode is 'manual' but no exposure_time_us / "
                    "analogue_gain / awb_gains are set"
                )
        elif mode == "calibrated":
            if settings.calibration_file is None:
                raise ValueError(
                    "pi_cameras.exposure.mode is 'calibrated' but calibration_file is not set"
                )
            settings.calibrated = load_calibration(settings.calibration_file)
        return settings

    @property
    def locked(self) -> bool:
        """Whether exposure is fixed."""
        return self.mode != "auto"

    def controls_for(self, host: str) -> Optional[ExposureControls]:
        """Return the fixed values for one host.

        Args:
            host: Hostname, written as in `pi_cameras.hosts`.

        Returns:
            The values, or None in auto mode.

        Raises:
            KeyError: If a locked mode has no values for the host.
        """
        if self.mode == "auto":
            return None
        if self.mode == "manual":
            controls = self.per_host.get(host, self.manual)
        else:
            controls = self.calibrated.get(host)
        if controls is None:
            raise KeyError(f"no {self.mode} exposure controls for host {host!r}")
        return controls

    def validate_hosts(self, hosts: Iterable[str]) -> None:
        """Check that a locked mode covers every camera.

        Args:
            hosts: Hostnames of the array.

        Raises:
            ValueError: If a host has no values, or if `per_host` names a host that is
                not in the array.
        """
        if self.mode == "auto":
            return
        hosts = list(hosts)
        unknown = sorted(set(self.per_host) - set(hosts))
        if unknown:
            raise ValueError(
                f"pi_cameras.exposure.per_host names {', '.join(unknown)}, "
                f"which is not in pi_cameras.hosts"
            )
        missing = []
        for host in hosts:
            try:
                self.controls_for(host)
            except KeyError:
                missing.append(host)
        if missing:
            where = f" in {self.calibration_file}" if self.mode == "calibrated" else ""
            raise ValueError(
                f"pi_cameras.exposure mode '{self.mode}': no controls{where} for "
                f"{', '.join(missing)}"
            )


def save_calibration(
    path: os.PathLike | str,
    controls_by_host: Mapping[str, ExposureControls],
    *,
    overwrite: bool = False,
    notes: Optional[Mapping[str, Any]] = None,
) -> Path:
    """Write a calibration file.

    The file is complete or absent, never partial. When an existing file is
    replaced, the old one is kept as a `.bak` file with a timestamp.

    Args:
        path: File to write.
        controls_by_host: Values by hostname.
        overwrite: If True, replace an existing file.
        notes: Extra details to store.

    Returns:
        The file written.

    Raises:
        ValueError: If there are no values.
        FileExistsError: If the file exists and `overwrite` is False.
    """
    path = Path(path)
    if not controls_by_host:
        raise ValueError("refusing to write an empty calibration")
    if path.exists() and not overwrite:
        raise FileExistsError(f"{path} already exists; pass overwrite=True to replace it")
    doc = {
        "format": CALIBRATION_FORMAT,
        "created_wall": time.time(),
        "hosts": {h: c.to_dict() for h, c in controls_by_host.items()},
    }
    if notes:
        doc["notes"] = dict(notes)
    path.parent.mkdir(parents=True, exist_ok=True)
    # Write to a temp file first so a crash never leaves half a calibration
    # where a run would later read it.
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=path.name, suffix=".tmp")
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(doc, f, indent=2)
            f.write("\n")
        if overwrite:
            if path.exists():
                _keep_backup(path)
            os.replace(tmp, path)
        else:
            # os.link fails if the destination exists, so two writers racing
            # past the check above cannot both win.
            try:
                os.link(tmp, path)
            except FileExistsError:
                raise FileExistsError(
                    f"{path} already exists; pass overwrite=True to replace it"
                ) from None
            except OSError:
                # Filesystem without hard links: fall back to check-then-rename.
                if path.exists():
                    raise FileExistsError(
                        f"{path} already exists; pass overwrite=True to replace it"
                    ) from None
                os.replace(tmp, path)
            Path(tmp).unlink(missing_ok=True)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise
    return path


def _keep_backup(path: Path) -> Path:
    """Keep a copy of a calibration file that is about to be replaced.

    Args:
        path: The file.

    Returns:
        Path of the copy.
    """
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    backup = path.with_name(f"{path.name}.{stamp}.bak")
    n = 1
    while backup.exists():
        backup = path.with_name(f"{path.name}.{stamp}-{n}.bak")
        n += 1
    try:
        os.link(path, backup)
    except OSError:
        shutil.copy2(path, backup)
    return backup


def load_calibration(path: os.PathLike | str) -> Dict[str, ExposureControls]:
    """Read a calibration file.

    Args:
        path: File written by `save_calibration()`.

    Returns:
        Values by hostname.

    Raises:
        ValueError: If the file is missing, unreadable or invalid.
    """
    path = Path(path)
    hint = "run `laguna-picam --config <config> calibrate` first"
    if not path.is_file():
        raise ValueError(f"pi camera calibration file {path} not found ({hint})")
    try:
        doc = json.loads(path.read_text())
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"pi camera calibration file {path} unreadable: {exc}") from None
    if not isinstance(doc, dict) or doc.get("format") != CALIBRATION_FORMAT:
        raise ValueError(f"{path}: unsupported calibration format ({hint})")
    hosts = doc.get("hosts")
    if not isinstance(hosts, dict) or not hosts:
        raise ValueError(f"{path}: no hosts in calibration ({hint})")
    return {
        host: ExposureControls.from_dict(entry, f"{path}[{host}]") for host, entry in hosts.items()
    }
