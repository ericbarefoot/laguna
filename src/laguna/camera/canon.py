"""Driver for one Canon DSLR over USB, through gphoto2.

Based on `CanonCamera` from https://github.com/yukms/dualcam-timelapse.

Cameras are found by body serial number. USB port names change whenever a
camera is unplugged or switched off, so a port cannot tell two bodies apart.

Each downloaded file is compared in size with the camera's copy. With
`capture_target="card"`, files also stay on the memory card until space runs
low. Only files that downloaded correctly are deleted from it.

Run `scripts/setup_dslr_udev.py` to list attached cameras and their serials.
"""

from __future__ import annotations

import logging
import os
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)

CANON_VENDOR_ID = "04a9"

#: Config widget values the pre-flight requires. The T7 reports these
#: strings; other EOS bodies may differ, hence named constants.
MANUAL_EXPOSURE_MODE = "Manual"
MANUAL_FOCUS_MODE = "Manual"
#: laguna's capture_target option -> the camera's capturetarget value.
#:
#: Not a camera setting: libgphoto2's ptp2 driver keeps ONE capturetarget
#: for the whole host (``ptp2=capturetarget=`` in ~/.config/gphoto/settings)
#: and pushes it to whichever body is about to shoot. Two cameras with
#: different targets therefore clobber each other — the last pre-flight wins
#: for both, and a cardless body told "card" blocks ~90 s per capture before
#: failing. Read-back can't catch it (it reads the same shared value), so
#: DslrCameraSubsystem only accepts one target for every camera.
CAPTURE_TARGETS = {"card": "Memory card", "ram": "Internal RAM"}
AUTO_POWER_OFF_DISABLED = ("Off", "Disable", "Disabled", "0")

#: How long to keep draining camera events after capture() for the second
#: file of a RAW+JPEG pair. The T7 reports it within ~1 s.
_EXTRA_FILE_WAIT_MS = 3000

#: After writing settings, wait for this long a gap in camera events (up to
#: SETTLE_MAX_S) before declaring the body ready.
SETTLE_QUIET_MS = 1000
SETTLE_MAX_S = 5.0

#: Pre-flight refuses with less free card space than this. A T7 with no
#: room (no card, a full card, or the lock tab on) blocks ~90 s per capture
#: before failing, so this has to be caught before the run, not during it.
MIN_FREE_SHOTS = 10

#: At most this many card shots are freed per capture, so one capture tick
#: can't stall for long behind a deletion backlog.
_MAX_FREE_PER_CAPTURE = 10

#: (offset, bytes) file signatures the download check accepts, by
#: lowercase extension. RAW files are checked only for their container
#: header (TIFF for CR2, ISO-BMFF for CR3).
_SIGNATURES = {
    ".jpg": (0, b"\xff\xd8"),
    ".jpeg": (0, b"\xff\xd8"),
    ".cr2": (0, b"II*\x00"),
    ".cr3": (4, b"ftyp"),
}


class DslrError(RuntimeError):
    """Base class for DSLR errors."""


class CameraIdentityError(DslrError):
    """No attached camera has the configured serial number."""


class CameraNotReadyError(DslrError):
    """The camera's state or settings are not fit for a run."""


class CaptureVerificationError(DslrError):
    """A downloaded file is not a good copy, or would replace an existing file."""


def _gp():
    """Import gphoto2 when it is first needed.

    Returns:
        The `gphoto2` module.
    """
    import gphoto2 as gp

    return gp


@dataclass
class Exposure:
    """Manual exposure, in the words that the camera uses.

    Attributes:
        iso: ISO value, such as `"100"`.
        aperture: f-number, such as `"8"`.
        shutter: Shutter time, such as `"1/60"`.
    """

    iso: str
    aperture: str
    shutter: str

    @classmethod
    def from_config(cls, cfg: Dict[str, Any]) -> "Exposure":
        """Read the exposure from a config section.

        Args:
            cfg: Section with `iso`, `aperture` and `shutter`.

        Returns:
            The exposure.

        Raises:
            ValueError: If one of them is missing.
        """
        missing = [k for k in ("iso", "aperture", "shutter") if k not in cfg]
        if missing:
            raise ValueError(f"exposure is missing {missing}")
        return cls(str(cfg["iso"]), str(cfg["aperture"]), str(cfg["shutter"]))

    def as_widgets(self) -> Dict[str, str]:
        """Return the values by gphoto2 setting name.

        Returns:
            Dict with `iso`, `aperture` and `shutterspeed`.
        """
        return {"iso": self.iso, "aperture": self.aperture, "shutterspeed": self.shutter}


@dataclass
class CaptureRecord:
    """Result of one trigger on one camera.

    Attributes:
        camera: Camera name.
        files: Downloaded files that passed the checks.
        card_files: (folder, name) of each file on the camera.
        error: What went wrong, or None.
    """

    camera: str
    files: List[Path] = field(default_factory=list)
    card_files: List[Tuple[str, str]] = field(default_factory=list)
    error: Optional[str] = None

    @property
    def ok(self) -> bool:
        """Whether every file arrived and passed the checks."""
        return self.error is None and bool(self.files)


@dataclass
class DetectedCamera:
    """A camera found on USB.

    Attributes:
        model: Model name.
        port: gphoto2 port, such as `usb:001,005`. Changes on reconnection.
        serial: Body serial number, or None if it could not be read.
        usb_path: Physical USB socket, such as `1-4.2`, or None.
    """

    model: str
    port: str
    serial: Optional[str]
    usb_path: Optional[str]


def port_from_device(device: str) -> Optional[str]:
    """Find the gphoto2 port behind a device path.

    Args:
        device: Path such as `/dev/cam_left`, made by a udev rule.

    Returns:
        Port such as `usb:001,005`, or None if the camera is not there.
    """
    try:
        real = Path(os.path.realpath(device))
    except OSError:
        return None
    if not real.exists() or real.parent.parent != Path("/dev/bus/usb"):
        return None
    return f"usb:{real.parent.name},{real.name}"


def usb_path_for_port(port: str, sysfs: str = "/sys/bus/usb/devices") -> Optional[str]:
    """Find the physical USB socket of a port.

    Args:
        port: gphoto2 port, such as `usb:001,005`.
        sysfs: Folder that lists USB devices.

    Returns:
        Path such as `1-4.2`, which stays the same for one socket, or None.
    """
    try:
        bus, dev = (int(x) for x in port.split(":", 1)[1].split(","))
    except (IndexError, ValueError):
        return None
    for entry in Path(sysfs).glob("*"):
        try:
            if (int((entry / "busnum").read_text()) == bus
                    and int((entry / "devnum").read_text()) == dev):
                return entry.name
        except (OSError, ValueError):
            continue
    return None


def detect_ports() -> List[Tuple[str, str]]:
    """List attached cameras without opening them.

    Returns:
        (model, port) pairs.
    """
    gp = _gp()
    found = gp.Camera.autodetect()
    return [(found.get_name(i), found.get_value(i)) for i in range(found.count())]


def open_camera(port: str):
    """Open the camera on one port.

    Args:
        port: gphoto2 port.

    Returns:
        handles (tuple): The gphoto2 camera and its context. Close it with
            `camera.exit(context)`.
    """
    gp = _gp()
    context = gp.Context()
    camera = gp.Camera()
    ports = gp.PortInfoList()
    ports.load()
    camera.set_port_info(ports[ports.lookup_path(port)])
    camera.init(context)
    return camera, context


def read_serial(camera, context) -> Optional[str]:
    """Read the body serial number.

    Args:
        camera (object): Open gphoto2 camera.
        context (object): Its context.

    Returns:
        The serial number, or None if it cannot be read.
    """
    try:
        return str(camera.get_config(context).get_child_by_name("eosserialnumber").get_value())
    except Exception:
        return None


def discover_cameras() -> List[DetectedCamera]:
    """List attached cameras with their serial numbers.

    Opens each camera for a moment, so do not call this while one is in use.

    Returns:
        The cameras. One that cannot be opened has no serial.
    """
    out = []
    for model, port in detect_ports():
        serial = None
        try:
            camera, context = open_camera(port)
            try:
                serial = read_serial(camera, context)
            finally:
                camera.exit(context)
        except Exception as exc:
            logger.warning("Could not open %s on %s: %s", model, port, exc)
        out.append(DetectedCamera(model, port, serial, usb_path_for_port(port)))
    return out


def _check_signature(path: Path) -> bool:
    signature = _SIGNATURES.get(path.suffix.lower())
    if signature is None:
        return True
    offset, expected = signature
    with open(path, "rb") as fh:
        fh.seek(offset)
        return fh.read(len(expected)) == expected


class CanonDslr:
    """One Canon DSLR, tied to its serial number.

    Not safe to use from two threads at once. `DslrCameraSubsystem` takes care of
    that.

    Attributes:
        name: Camera name, used in logs.
        serial: Body serial number.
        exposure: Exposure applied at connection.
        output_dir: Folder for downloaded files.
        imageformat: Image format setting, or None to keep the camera's.
        device: Device path to try first, or None.
        card_reserve_shots: Free space to keep on the card, in shots.
        capture_target: `"card"` or `"ram"`.
        port: Current gphoto2 port, or None.
    """

    def __init__(
        self,
        name: str,
        serial: str,
        exposure: Exposure,
        output_dir: str,
        imageformat: Optional[str] = None,
        device: Optional[str] = None,
        card_reserve_shots: int = 500,
        capture_target: str = "card",
    ) -> None:
        """Configure a camera without connecting.

        Args:
            name: Camera name.
            serial: Body serial number.
            exposure: Exposure to apply.
            output_dir: Folder for downloaded files.
            imageformat: gphoto2 image format. None keeps the camera's setting.
            device: Device path from a udev rule, tried before the other ports.
            card_reserve_shots: When fewer shots than this fit on the card, the oldest
                downloaded ones are deleted from it.
            capture_target: `"card"` keeps a copy on the memory card. `"ram"` keeps
                none, so a failed download loses the frame. gphoto2 has one setting
                for all cameras on a computer.

        Raises:
            ValueError: If `capture_target` is unknown.
        """
        if capture_target not in CAPTURE_TARGETS:
            raise ValueError(
                f"capture_target must be one of {sorted(CAPTURE_TARGETS)}, not {capture_target!r}"
            )
        self.name = name
        self.serial = str(serial)
        self.exposure = exposure
        self.output_dir = Path(output_dir).expanduser()
        self.imageformat = imageformat
        self.device = device
        self.card_reserve_shots = card_reserve_shots
        self.capture_target = capture_target
        self.port: Optional[str] = None
        self._camera = None
        self._context = None
        #: Card files (folder, name) per shot, oldest first, whose local
        #: copies have been verified — the only card files ever deleted.
        self._verified_on_card: Deque[List[Tuple[str, str]]] = deque()

    @property
    def is_connected(self) -> bool:
        """Whether the camera is open."""
        return self._camera is not None

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    def connect(self, skip_ports: Tuple[str, ...] = ()) -> None:
        """Find the camera by serial number, open it and check it.

        Args:
            skip_ports: Ports that other cameras already use.

        Raises:
            CameraIdentityError: If no attached camera has this serial number.
            CameraNotReadyError: If the camera fails `preflight()`.
        """
        if self.is_connected:
            return
        candidates = [p for _model, p in detect_ports() if p not in skip_ports]
        hint = port_from_device(self.device) if self.device else None
        if self.device and hint is None:
            logger.warning("[%s] device %s not present; scanning by serial", self.name, self.device)
        if hint in candidates:
            candidates.remove(hint)
            candidates.insert(0, hint)

        seen = []
        for port in candidates:
            try:
                camera, context = open_camera(port)
            except Exception as exc:
                logger.warning("[%s] could not open %s: %s", self.name, port, exc)
                seen.append(f"{port}=unopenable")
                continue
            serial = read_serial(camera, context)
            if serial == self.serial:
                self._camera, self._context, self.port = camera, context, port
                break
            seen.append(f"{port}={serial}")
            try:
                camera.exit(context)
            except Exception:
                pass
        else:
            raise CameraIdentityError(
                f"[{self.name}] no camera with serial {self.serial} attached "
                f"(saw: {', '.join(seen) or 'none'})"
            )
        if hint and self.port != hint:
            logger.warning(
                "[%s] found on %s, not at %s (%s) — check the udev rule or cabling",
                self.name, self.port, self.device, hint,
            )
        logger.info("[%s] connected on %s (serial %s)", self.name, self.port, self.serial)
        try:
            self._flush_events()
            self.preflight()
        except Exception:
            self.disconnect()
            raise

    def disconnect(self) -> None:
        """Close the camera. Never raises."""
        if self._camera is not None:
            try:
                self._camera.exit(self._context)
            except Exception as exc:
                logger.warning("[%s] error during disconnect: %s", self.name, exc)
        self._camera = None
        self._context = None
        self.port = None

    def _settle(self, max_s: float = SETTLE_MAX_S) -> None:
        """Wait until the camera stops sending events.

        Args:
            max_s: Longest wait in seconds.
        """
        gp = _gp()
        deadline = time.monotonic() + max_s
        while time.monotonic() < deadline:
            try:
                kind, _ = self._camera.wait_for_event(SETTLE_QUIET_MS, self._context)
            except Exception:
                return
            if kind == gp.GP_EVENT_TIMEOUT:
                return

    def _flush_events(self, timeout_ms: int = 500) -> None:
        try:
            self._camera.wait_for_event(timeout_ms, self._context)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Settings
    # ------------------------------------------------------------------

    def _config(self):
        return self._camera.get_config(self._context)

    def read_setting(self, key: str) -> Optional[str]:
        """Read one setting from the camera.

        Args:
            key: gphoto2 setting name.

        Returns:
            The value, or None if it cannot be read.
        """
        try:
            return str(self._config().get_child_by_name(key).get_value())
        except Exception:
            return None

    def _write_and_verify(self, key: str, value: str) -> None:
        config = self._config()
        try:
            widget = config.get_child_by_name(key)
        except Exception as exc:
            raise CameraNotReadyError(f"[{self.name}] camera has no '{key}' setting") from exc
        if str(widget.get_value()) != value:
            try:
                choices = [widget.get_choice(i) for i in range(widget.count_choices())]
            except Exception:
                choices = None
            if choices is not None and value not in choices:
                raise CameraNotReadyError(
                    f"[{self.name}] '{value}' is not a valid {key}; choices: {choices}"
                )
            widget.set_value(value)
            self._camera.set_config(config, self._context)
        actual = self.read_setting(key)
        if actual != value:
            raise CameraNotReadyError(
                f"[{self.name}] {key} read back as {actual!r} after setting {value!r}"
            )

    def preflight(self) -> None:
        """Check the camera and apply its settings.

        The mode dial must be on M, the lens on manual focus, and automatic power-off
        disabled. There must be room for at least 10 shots. This then sets the capture
        target, format and exposure, reads each one back, and sets the camera's clock.

        Raises:
            CameraNotReadyError: If a check fails or a setting does not stick.
        """
        problems = []
        mode = self.read_setting("autoexposuremode")
        if mode != MANUAL_EXPOSURE_MODE:
            problems.append(f"mode dial is {mode!r}; set it to M")
        focus = self.read_setting("focusmode")
        if focus != MANUAL_FOCUS_MODE:
            problems.append(f"focus is {focus!r}; set the lens switch to MF")
        apo = self.read_setting("autopoweroff")
        if apo is not None and apo not in AUTO_POWER_OFF_DISABLED:
            problems.append(f"auto power-off is {apo!r}; disable it in the camera menu")
        if problems:
            raise CameraNotReadyError(f"[{self.name}] " + "; ".join(problems))

        self._write_and_verify("capturetarget", CAPTURE_TARGETS[self.capture_target])
        if self.imageformat:
            self._write_and_verify("imageformat", self.imageformat)
        # After imageformat: the count is per shot at the current format. In
        # RAM mode it is the RAM buffer's room, so it matters there too.
        shots = self.available_shots()
        if shots is None or shots < MIN_FREE_SHOTS:
            where = (
                "card — is a card inserted, not full, and its lock tab off?"
                if self.capture_target == "card" else "camera RAM buffer"
            )
            raise CameraNotReadyError(f"[{self.name}] room for {shots} shots on the {where}")
        if self.capture_target == "card" and shots < self.card_reserve_shots:
            logger.warning(
                "[%s] card has room for %d shots, below card_reserve_shots=%d: each "
                "shot will be deleted from the card as soon as it is verified, so the "
                "card keeps no backup",
                self.name, shots, self.card_reserve_shots,
            )
        for key, value in self.exposure.as_widgets().items():
            self._write_and_verify(key, value)
        self._sync_clock()
        self._settle()
        logger.info(
            "[%s] pre-flight ok: ISO %s, f/%s, %s s, %s, to %s",
            self.name, self.exposure.iso, self.exposure.aperture,
            self.exposure.shutter, self.read_setting("imageformat"), self.capture_target,
        )

    def _sync_clock(self) -> None:
        """Set the camera's clock from this computer.

        A failure is only logged. It affects the times stored in the images, not the
        file names.
        """
        try:
            config = self._config()
            config.get_child_by_name("syncdatetime").set_value(1)
            self._camera.set_config(config, self._context)
        except Exception as exc:
            logger.warning(
                "[%s] could not sync the camera clock (EXIF times will be wrong): %s",
                self.name, exc,
            )
            return
        logger.info("[%s] camera clock synced from the PC", self.name)

    def available_shots(self) -> Optional[int]:
        """Read how many more shots fit.

        Returns:
            Number of shots at the current format, or None if it cannot be read.
        """
        value = self.read_setting("availableshots")
        try:
            return int(value) if value is not None else None
        except ValueError:
            return None

    # ------------------------------------------------------------------
    # Capture
    # ------------------------------------------------------------------

    def _expected_files(self) -> int:
        fmt = self.imageformat or self.read_setting("imageformat") or ""
        return 2 if "+" in fmt else 1

    def capture(self, stem: str) -> CaptureRecord:
        """Take one picture and download it.

        A failed download is tried once more. A file has a `.part` suffix until it has
        passed the checks. The camera can block for about 90 s if its card is missing
        or full.

        Args:
            stem: File name without a suffix. An existing file is never replaced.

        Returns:
            The record. Errors are reported in `error`, and the card then keeps its
            files.
        """
        gp = _gp()
        record = CaptureRecord(camera=self.name)
        if not self.is_connected:
            record.error = "not connected"
            return record
        expected = self._expected_files()
        try:
            first = self._camera.capture(gp.GP_CAPTURE_IMAGE, self._context)
            record.card_files.append((first.folder, first.name))
            deadline = time.monotonic() + _EXTRA_FILE_WAIT_MS / 1000
            while len(record.card_files) < expected and time.monotonic() < deadline:
                kind, data = self._camera.wait_for_event(250, self._context)
                if kind == gp.GP_EVENT_FILE_ADDED:
                    record.card_files.append((data.folder, data.name))
        except Exception as exc:
            record.error = f"capture failed: {exc}"
            return record

        if len(record.card_files) < expected:
            record.error = (
                f"expected {expected} files, camera reported {len(record.card_files)}: "
                f"{record.card_files}"
            )
        self.output_dir.mkdir(parents=True, exist_ok=True)
        errors = []
        for folder, name in record.card_files:
            # One retry: the shutter has already fired, so retrying the
            # transfer costs no timing — and in RAM mode it's the last chance.
            for attempt in (1, 2):
                try:
                    record.files.append(self._download(folder, name, stem))
                    break
                except Exception as exc:
                    if attempt == 2:
                        errors.append(f"download of {folder}/{name} failed: {exc}")
                    else:
                        logger.warning("[%s] download of %s/%s failed, retrying: %s",
                                       self.name, folder, name, exc)
        if errors:
            record.error = "; ".join(filter(None, [record.error, *errors]))
        if self.capture_target == "ram":
            # The camera's RAM buffer holds each shot until it is deleted;
            # release it whether or not the download succeeded — there is
            # no later chance to recover it from RAM anyway.
            for folder, name in record.card_files:
                try:
                    self._camera.file_delete(folder, name, self._context)
                except Exception as exc:
                    logger.debug("[%s] RAM release of %s/%s: %s", self.name, folder, name, exc)
            if record.error is not None:
                logger.error("[%s] %s (no card: this frame is lost)", self.name, record.error)
        elif record.error is None:
            self._verified_on_card.append(list(record.card_files))
            self._free_card_space()
        else:
            logger.error("[%s] %s (card copies kept)", self.name, record.error)
        return record

    def _download(self, folder: str, name: str, stem: str) -> Path:
        gp = _gp()
        target = self.output_dir / f"{stem}{Path(name).suffix.lower()}"
        if target.exists():
            raise CaptureVerificationError(f"{target} already exists; refusing to overwrite")
        part = target.with_name(target.name + ".part")
        card_size = self._camera.file_get_info(folder, name, self._context).file.size
        # The binding's 4th positional slot is an output CameraFile, not the
        # context — passing context there fails every download.
        cam_file = gp.CameraFile()
        self._camera.file_get(folder, name, gp.GP_FILE_TYPE_NORMAL, cam_file, self._context)
        cam_file.save(str(part))
        local_size = part.stat().st_size
        if local_size != card_size:
            raise CaptureVerificationError(
                f"size mismatch: card {card_size} B, local {local_size} B ({part})"
            )
        if not _check_signature(part):
            raise CaptureVerificationError(f"{part} does not look like a {part.suffix} file")
        os.replace(part, target)
        logger.info("[%s] saved %s", self.name, target)
        return target

    def _free_card_space(self) -> None:
        """Delete the oldest downloaded shots while the card is below its reserve.

        Only deletes shots that this object took and checked. Deletes at most 10 in one
        call.
        """
        freed = 0
        while self._verified_on_card and freed < _MAX_FREE_PER_CAPTURE:
            shots = self.available_shots()
            if shots is None or shots >= self.card_reserve_shots:
                return
            for folder, name in self._verified_on_card.popleft():
                try:
                    self._camera.file_delete(folder, name, self._context)
                except Exception as exc:
                    logger.warning("[%s] could not delete %s/%s: %s", self.name, folder, name, exc)
            freed += 1
        shots = self.available_shots()
        if shots is not None and shots < self.card_reserve_shots and not self._verified_on_card:
            logger.warning(
                "[%s] card has room for %d shots and nothing laguna may delete — "
                "free space on the card before it fills",
                self.name, shots,
            )


# ----------------------------------------------------------------------
# udev
# ----------------------------------------------------------------------

def udev_rule(name: str, usb_path: str) -> str:
    """Write a udev rule that names the camera in one USB socket.

    Args:
        name: Name to create under `/dev`.
        usb_path: Physical USB path, from `usb_path_for_port()`.

    Returns:
        The rule, as one line.
    """
    return (
        f'SUBSYSTEM=="usb", ENV{{DEVTYPE}}=="usb_device", '
        f'ATTR{{idVendor}}=="{CANON_VENDOR_ID}", KERNELS=="{usb_path}", '
        f'SYMLINK+="{name}"'
    )
