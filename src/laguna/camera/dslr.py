"""Canon DSLRs as one laguna subsystem."""

import logging
import threading
from pathlib import Path
from types import MappingProxyType
from typing import TYPE_CHECKING, Any, Dict, List, Mapping, Optional

from ..subsystem_logging import SubsystemLogging
from .canon import CanonDslr, CaptureRecord, DslrError, Exposure
from .naming import frame_stamp

if TYPE_CHECKING:
    from ..config import Config

logger = logging.getLogger(__name__)

#: Where a camera's files go when neither its own ``output_dir`` nor a run
#: directory says otherwise. The one definition, for real and simulated
#: cameras alike.
DEFAULT_OUTPUT_DIR_TEMPLATE = "./captures/{name}"


def default_output_dir(name: str) -> str:
    """Return the folder for a camera that has none configured.

    Args:
        name: Camera name.

    Returns:
        The folder, relative to the working directory.
    """
    return DEFAULT_OUTPUT_DIR_TEMPLATE.format(name=name)


class DslrCameraSubsystem(SubsystemLogging):
    """Set of Canon DSLRs that are triggered together.

    Each trigger is tried once. A frame that fails is recorded as
    `capture_failed` in the event log and is not taken again later, because the
    moment has passed.

    Example:
        >>> lab.add("dslr_cameras")
        >>> lab.connect_all()
        >>> records = lab.dslr_cameras.capture_all()

    Attributes:
        subsystem_name: `"dslr_cameras"`.
        cameras: `CanonDslr` by name. Empty when simulated.
        log_level: Level of the operational log for this subsystem.
        event_log_verbosity: Least severe level written to the event log.
    """

    subsystem_name = "dslr_cameras"

    def __init__(
        self,
        cameras: Optional[Dict[str, Dict[str, Any]]] = None,
        card_reserve_shots: int = 500,
        capture_target: str = "card",
        log_level: str = "INFO",
        event_log_verbosity: str = "INFO",
        simulated: bool = False,
    ) -> None:
        """Configure the cameras without connecting.

        Args:
            cameras: Settings by camera name. Each needs `serial` and `exposure`, and
                can have `output_dir`, `imageformat`, `device` and
                `card_reserve_shots`.
            card_reserve_shots: Free space to keep on each card, in shots.
            capture_target: `"card"` or `"ram"`, for all cameras.
            log_level: Level of the operational log.
            event_log_verbosity: Least severe level written to the event log.
            simulated: If True, touch no camera and return names of files that do not
                exist.

        Raises:
            ValueError: If a camera has no serial or an incomplete exposure, or sets
                its own `capture_target`.
        """
        self.log_level = log_level
        self.event_log_verbosity = event_log_verbosity
        self._simulated = simulated
        self._is_connected = False
        self._lock = threading.Lock()
        #: Set by stop()/estop() when they find a capture in flight.
        self._disconnect_when_idle = False
        self.cameras: Dict[str, CanonDslr] = {}
        self._camera_names: List[str] = list(cameras or {})
        #: Cameras whose output_dir was set on purpose; set_output_root()
        #: leaves these alone (GH #43).
        self._explicit_output = {n for n, c in (cameras or {}).items() if (c or {}).get("output_dir")}
        #: Stand-in output directories for a *simulated* subsystem only, which
        #: has camera names but no camera objects. A real subsystem never
        #: reads this: output_dirs asks each camera object, so there is one
        #: field per camera, not two that can drift apart.
        self._simulated_output_dirs: Dict[str, Path] = (
            {
                name: Path((cfg or {}).get("output_dir", default_output_dir(name))).expanduser()
                for name, cfg in (cameras or {}).items()
            }
            if simulated
            else {}
        )
        if simulated:
            return
        for name, cfg in (cameras or {}).items():
            if "capture_target" in cfg:
                raise ValueError(
                    f"dslr_cameras.{name}.capture_target: set capture_target once for "
                    "the whole dslr_cameras section — libgphoto2 keeps a single target "
                    "for every camera on the host, so per-camera values clobber each other"
                )
            if not cfg.get("serial"):
                raise ValueError(
                    f"dslr_cameras.{name} needs a serial — run "
                    "`python -m laguna.camera.canon` to list attached cameras"
                )
            self.cameras[name] = CanonDslr(
                name=name,
                serial=cfg["serial"],
                exposure=Exposure.from_config(cfg.get("exposure") or {}),
                output_dir=cfg.get("output_dir", default_output_dir(name)),
                imageformat=cfg.get("imageformat"),
                device=cfg.get("device"),
                card_reserve_shots=int(cfg.get("card_reserve_shots", card_reserve_shots)),
                capture_target=capture_target,
            )

    @classmethod
    def from_config(cls, config: "Config") -> "DslrCameraSubsystem":
        """Build the subsystem from the lab config.

        Relative output folders are resolved from the folder of the config file.

        Args:
            config: Lab config with a `dslr_cameras` section, loaded from a file.

        Returns:
            An unconnected subsystem.

        Raises:
            ValueError: If the config has no file, or if a camera is invalid.
        """
        dslr_cfg = config.get("dslr_cameras")
        if config.config_file is None:
            raise ValueError(
                "DslrCameraSubsystem.from_config() needs config.config_file "
                "to resolve output_dir paths — build the Config from a YAML "
                "file (FlumeLab(config_file=...) or Config(config_file=...))."
            )
        main_dir = Path(config.config_file).resolve().parent
        cameras: Dict[str, Dict[str, Any]] = {}
        for name, cam_cfg in (dslr_cfg.get("cameras") or {}).items():
            resolved = dict(cam_cfg or {})
            if "output_dir" in resolved:
                out = Path(resolved["output_dir"]).expanduser()
                if not out.is_absolute():
                    out = (main_dir / out).resolve()
                resolved["output_dir"] = str(out)
            cameras[name] = resolved
        return cls(
            cameras=cameras,
            card_reserve_shots=int(dslr_cfg.get("card_reserve_shots", 500)),
            capture_target=dslr_cfg.get("capture_target", "card"),
            log_level=dslr_cfg.get("log_level", "INFO"),
            event_log_verbosity=dslr_cfg.get("event_log_verbosity", "INFO"),
            simulated=dslr_cfg.get("simulated", False),
        )

    @property
    def camera_names(self) -> List[str]:
        """Names of the configured cameras."""
        return list(self._camera_names)

    @property
    def output_dirs(self) -> Mapping[str, Path]:
        """Output folder of each camera, as a read-only mapping."""
        return MappingProxyType(
            {
                name: (
                    self.cameras[name].output_dir
                    if name in self.cameras
                    else self._simulated_output_dirs[name]
                )
                for name in self._camera_names
            }
        )

    def set_output_root(self, root: Path) -> None:
        """Send each camera's files to a folder under a new root.

        Cameras with a configured `output_dir` keep it.

        Args:
            root: Folder that gets one subfolder for each camera.
        """
        root = Path(root)
        for name in self._camera_names:
            if name in self._explicit_output:
                logger.info("[%s] keeping configured output_dir %s", name, self.output_dirs[name])
                continue
            dest = root / name
            if name in self.cameras:
                self.cameras[name].output_dir = dest
            else:
                self._simulated_output_dirs[name] = dest

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        """Connect and check every camera.

        First makes the desktop release any camera that it has mounted. If one camera
        fails, all are disconnected.

        Returns:
            True if every camera is ready. Otherwise the reasons are logged.
        """
        if self._simulated:
            self._is_connected = True
            return True
        from .gvfs import release_gphoto_usb

        released = release_gphoto_usb()
        if released:
            logger.info("Released %d gvfsd-gphoto2 process(es)", released)
        problems = self._connect_each()
        if problems:
            for problem in problems:
                logger.error("%s", problem)
            self.log_event("connect", level="ERROR", result="error", problems="; ".join(problems))
            self.disconnect()
            return False
        self._is_connected = True
        self.log_event(
            "connect",
            cameras=",".join(f"{n}@{c.port}" for n, c in self.cameras.items()),
        )
        return True

    def _connect_each(self) -> List[str]:
        problems = []
        for name, cam in self.cameras.items():
            bound = tuple(c.port for c in self.cameras.values() if c.port)
            try:
                cam.connect(skip_ports=bound)
            except DslrError as exc:
                problems.append(str(exc))
            except Exception as exc:
                problems.append(f"[{name}] unexpected connect error: {exc}")
        return problems

    def disconnect(self) -> None:
        """Close every camera. Never raises.

        Do not call this during a capture. `stop()` handles that case.
        """
        for cam in self.cameras.values():
            cam.disconnect()
        self._is_connected = False

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # Nothing here is hazardous, but FlumeLab calls each subsystem's verb in
    # turn, so a verb that blocks delays every subsystem after it — the
    # gantry included. A capture can block for 90 s inside libgphoto2 (a
    # full card does exactly that), so no verb ever waits on one. Nor may a
    # verb close a camera another thread is mid-call on: libgphoto2 is not
    # safe for that and a crash would take the whole process — and every
    # later subsystem's halt — down with it. Instead the disconnect is
    # deferred to the end of the in-flight capture.

    def pause(self) -> Optional[str]:
        """Leave any capture to finish. Never waits.

        Returns:
            A note if a capture is in progress, otherwise None.
        """
        if self._lock.locked():
            return "a DSLR capture was in flight; it will finish (or fail) on its own"
        return None

    def resume(self) -> Optional[str]:
        """Reconnect every camera and check it again.

        Returns:
            A note if a capture is still in progress or a camera failed, otherwise
            None.
        """
        if self._simulated:
            return None
        if not self._lock.acquire(timeout=0):
            return "a DSLR capture is still in flight — resume again once it finishes"
        try:
            self._disconnect_when_idle = False
            self.disconnect()
            if not self.connect():
                return "DSLR cameras failed to reconnect — see the connect event for why"
        finally:
            self._lock.release()
        return None

    def stop(self) -> Optional[str]:
        """Disconnect the cameras. Never waits or raises.

        If a capture is in progress, they disconnect when it ends.

        Returns:
            A note if a capture is in progress or something failed, otherwise None.
        """
        return self._halt()

    def estop(self) -> Optional[str]:
        """Disconnect the cameras. Never waits or raises.

        If a capture is in progress, they disconnect when it ends.

        Returns:
            A note if a capture is in progress or something failed, otherwise None.
        """
        return self._halt()

    def _halt(self) -> Optional[str]:
        try:
            if not self._lock.acquire(timeout=0):
                self._disconnect_when_idle = True
                return "a DSLR capture was in flight; cameras disconnect when it ends"
            try:
                self.disconnect()
            finally:
                self._lock.release()
        except Exception as exc:
            return f"DSLR disconnect failed: {exc}"
        return None

    # ------------------------------------------------------------------
    # Capture
    # ------------------------------------------------------------------

    def capture_all(self, runtime_s: Optional[float] = None) -> Dict[str, CaptureRecord]:
        """Trigger every camera at once and wait for the downloads.

        If the previous capture is still running, this one is reported as missed.

        Args:
            runtime_s: Experiment time for the file names, in seconds. Defaults to the
                lab clock.

        Returns:
            One record for each camera. Check `ok` on each.
        """
        if runtime_s is None and self._clock is not None:
            runtime_s = self._clock.elapsed()
        stamp = frame_stamp(runtime_s)

        if self._simulated:
            records = {}
            for name in self._camera_names:
                record = CaptureRecord(camera=name)
                if self._is_connected:
                    # Under the routed directory so a rehearsal exercises the
                    # routing, but never created, and "_simulated" in the name:
                    # no pretending there is an image.
                    record.files = [self.output_dirs[name] / f"{name}_{stamp}_simulated.jpg"]
                else:
                    record.error = "not connected"
                records[name] = record
            self._log_records(records)
            return records

        # Never queue behind a capture that is still running: the frame this
        # trigger stands for can't be taken late, so report it missed now.
        if not self._lock.acquire(timeout=0):
            records = {
                name: CaptureRecord(camera=name, error="previous capture still in progress")
                for name in self._camera_names
            }
            self._log_records(records)
            return records
        try:
            records: Dict[str, CaptureRecord] = {}
            threads = [
                threading.Thread(
                    target=lambda n=name, c=cam: records.__setitem__(n, c.capture(f"{n}_{stamp}")),
                    name=f"dslr-{name}",
                    daemon=True,
                )
                for name, cam in self.cameras.items()
            ]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
            if self._disconnect_when_idle:
                self._disconnect_when_idle = False
                self.disconnect()
        finally:
            self._lock.release()
        self._log_records(records)
        return records

    def _log_records(self, records: Dict[str, CaptureRecord]) -> None:
        for name, record in records.items():
            if record.ok:
                # file= is the JPEG when there is one: FlumeLab's end-of-run
                # summary collects capture paths from that key alone.
                files = sorted(record.files, key=lambda p: p.suffix.lower() not in (".jpg", ".jpeg"))
                extra = {"raw": ",".join(str(p) for p in files[1:])} if len(files) > 1 else {}
                self.log_event("capture", camera=name, file=str(files[0]), **extra)
            else:
                card = ",".join(f"{f}/{n}" for f, n in record.card_files) or "none"
                self.log_event("capture_failed", level="ERROR", result="error",
                               camera=name, reason=record.error, card_files=card)

    def get_status(self) -> Dict[str, Any]:
        """Report the connection state.

        Returns:
            Dict with `is_connected`, `simulated` and, for each camera, its `serial`,
            `port` and `connected`.
        """
        return {
            "subsystem": self.subsystem_name,
            "is_connected": self._is_connected,
            "simulated": self._simulated,
            "cameras": {
                name: {"serial": cam.serial, "port": cam.port, "connected": cam.is_connected}
                for name, cam in self.cameras.items()
            },
        }
