"""Handle several camera arrays and local cameras together."""

import logging
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

from .network import DEFAULT_LEAD_TIME, CameraArray, CaptureResult, _resolve_passphrase
from .local import LocalCamera

logger = logging.getLogger(__name__)


class CameraManager:
    """Group of networked arrays and local cameras.

    This is not built by `FlumeLab.add(name)`. Create it and pass it to
    `lab.add()`.

    Example:
        >>> cameras = CameraManager([
        ...     {"name": "pi_array", "type": "network", "hosts": ["antares.laguna"]},
        ... ])
        >>> results = cameras.trigger_capture()
        >>> cameras.fetch_images(results)

    Attributes:
        subsystem_name: `"cameras"`, the attribute name on `FlumeLab`.
    """

    subsystem_name = "cameras"

    def __init__(self, configs: List[Dict[str, Any]]) -> None:
        """Create the cameras without starting them.

        An entry without a passphrase may ask for one at the terminal.

        Args:
            configs: One dict for each entry. `type` is `network` or `local` (the
                default); other types are skipped with a warning. Network entries take
                `hosts`, `ssh_user`, `ssh_key`, `ssh_passphrase`, `lead_time` (s) and
                `output_dir`. Exposure is always automatic for these arrays.
        """
        self._network: List[CameraArray] = []
        self._local: List[LocalCamera] = []
        self._lead_times: Dict[int, float] = {}
        self._output_dirs: Dict[int, Path] = {}

        for cfg in configs:
            cam_type = cfg.get("type", "local")
            if cam_type == "network":
                passphrase = _resolve_passphrase(cfg.get("ssh_passphrase"))
                array = CameraArray(
                    hosts=cfg.get("hosts", []),
                    ssh_user=cfg.get("ssh_user", "pi"),
                    ssh_key=cfg.get("ssh_key"),
                    ssh_passphrase=passphrase,
                )
                idx = len(self._network)
                self._lead_times[idx] = cfg.get("lead_time", DEFAULT_LEAD_TIME)
                self._output_dirs[idx] = Path(cfg.get("output_dir", "./captures"))
                self._network.append(array)
                logger.info(
                    "CameraManager: registered network array '%s' (%d hosts)",
                    cfg.get("name", f"network_{idx}"),
                    len(array.hosts),
                )
            elif cam_type == "local":
                self._local.append(LocalCamera(cfg))
            else:
                logger.warning("CameraManager: unknown camera type '%s', skipping", cam_type)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self) -> bool:
        """Start every local camera. Networked cameras need no start.

        Returns:
            True if all of them started.
        """
        ok = True
        for cam in self._local:
            if not cam.start():
                ok = False
        return ok

    def stop(self) -> None:
        """Stop every local camera."""
        for cam in self._local:
            cam.stop()

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # Cameras have nothing hazardous to quiesce — no motion, no hydraulics —
    # so every tier reduces to the same action: stop each local camera's
    # capture loop. Scheduled captures already stop when FlumeLab halts the
    # scheduler ahead of these calls; this only covers the persistent local
    # capture thread, which keeps running independently of the scheduler.

    def pause(self) -> Optional[str]:
        """Stop every local camera. Never raises.

        Returns:
            A note if a camera could not be stopped, otherwise None.
        """
        return self._halt_local()

    def resume(self) -> Optional[str]:
        """Start every local camera, including any that was not running before.

        Returns:
            A note if a camera did not start, otherwise None.
        """
        try:
            if not self.start():
                return "one or more local cameras failed to restart"
        except Exception as exc:
            logger.error("Could not restart local cameras: %s", exc)
            return f"local cameras may not have restarted: {exc}"
        return None

    def estop(self) -> Optional[str]:
        """Stop every local camera. Never raises.

        Returns:
            A note if a camera could not be stopped, otherwise None.
        """
        return self._halt_local()

    def _halt_local(self) -> Optional[str]:
        """Stop each local camera, carrying on after an error.

        Returns:
            A note that lists the errors, or None.
        """
        problems = []
        for cam in self._local:
            try:
                cam.stop()
            except Exception as exc:
                logger.error("Could not stop local camera: %s", exc)
                problems.append(str(exc))
        return f"could not stop: {'; '.join(problems)}" if problems else None

    # ------------------------------------------------------------------
    # Capture
    # ------------------------------------------------------------------

    def trigger_capture(
        self, lead_time: Optional[float] = None
    ) -> List[CaptureResult]:
        """Capture from every camera at about the same time.

        Args:
            lead_time: Time between the call and the networked capture, in seconds.
                Defaults to each array's own setting.

        Returns:
            One result for each camera. Results for local cameras have no file.
        """
        all_results: List[Optional[List[CaptureResult]]] = [None] * len(self._network)

        def _network_worker(idx: int, array: CameraArray) -> None:
            lt = lead_time if lead_time is not None else self._lead_times.get(idx, DEFAULT_LEAD_TIME)
            all_results[idx] = array.trigger_capture(lead_time=lt)

        threads = [
            threading.Thread(target=_network_worker, args=(i, arr), daemon=True)
            for i, arr in enumerate(self._network)
        ]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

        flat: List[CaptureResult] = []
        for result_list in all_results:
            if result_list:
                flat.extend(result_list)

        for cam in self._local:
            frame = cam.get_frame()
            flat.append(
                CaptureResult(
                    hostname=cam.name,
                    success=frame is not None or cam.is_recording,
                    filename=None,
                )
            )

        return flat

    def fetch_images(
        self,
        results: List[CaptureResult],
        output_dir: Optional[Union[str, Path]] = None,
    ) -> Dict[str, Path]:
        """Download the networked cameras' images.

        Args:
            results: Results from `trigger_capture()`.
            output_dir: Folder for all images. Defaults to each array's own.

        Returns:
            Local files by hostname.
        """
        combined: Dict[str, Path] = {}
        for idx, array in enumerate(self._network):
            dest = Path(output_dir) if output_dir else self._output_dirs.get(idx, Path("./captures"))
            combined.update(array.fetch_images(results, dest))
        return combined

    def report_simultaneity(self, results: List[CaptureResult]) -> List[dict]:
        """Report how close together each array captured.

        Args:
            results: Results from `trigger_capture()`.

        Returns:
            One summary for each array. See `CameraArray.report_simultaneity()`.
        """
        reports = []
        for array in self._network:
            relevant = [r for r in results if r.hostname in array.hosts]
            if relevant:
                reports.append(array.report_simultaneity(relevant))
        return reports

    # ------------------------------------------------------------------
    # Introspection
    # ------------------------------------------------------------------

    @property
    def is_recording(self) -> bool:
        """Whether any local camera is recording."""
        return any(c.is_recording for c in self._local)

    def get_frame_count(self) -> int:
        """Return the number of frames from all local cameras."""
        return sum(c.get_frame_count() for c in self._local)

    def get_status(self) -> dict:
        """Report the number of cameras and the recording state.

        Returns:
            Dict with the camera counts, `is_recording` and `frames_captured`.
        """
        return {
            "subsystem": self.subsystem_name,
            "num_cameras": len(self._network) + len(self._local),
            "num_network_arrays": len(self._network),
            "num_local_cameras": len(self._local),
            "is_recording": self.is_recording,
            "frames_captured": self.get_frame_count(),
        }
