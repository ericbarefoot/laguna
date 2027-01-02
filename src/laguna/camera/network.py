#!/usr/bin/env python3
"""Raspberry Pi cameras triggered together over SSH.

The lab computer measures how far each Pi's clock is off, gives every Pi the
same capture time in its own clock, and collects the images afterwards.
"""

import json
import logging
import os
import math
import os
import shlex
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, List, Optional

import paramiko

from ..subsystem_logging import SubsystemLogging
from .exposure import ExposureControls, ExposureSettings, compare_controls
from .naming import frame_stamp, safe_name

if TYPE_CHECKING:
    from ..config import Config

logger = logging.getLogger(__name__)


def assess_spread(spread_ms: float) -> str:
    """Rate how close together a set of captures was.

    Args:
        spread_ms: Time between the first and the last capture, in ms.

    Returns:
        `EXCELLENT` below 20 ms, `GOOD` below 50, `MARGINAL` below 200, otherwise
        a text that starts with `POOR`.
    """
    if spread_ms < 20:
        return "EXCELLENT"
    if spread_ms < 50:
        return "GOOD"
    if spread_ms < 200:
        return "MARGINAL"
    return "POOR — check NTP sync"

# Agent script lives alongside this file in the package.
AGENT_SCRIPT = Path(__file__).parent / "agent.py"
REMOTE_AGENT_PATH = "/tmp/laguna_camera_agent.py"
REMOTE_CAPTURE_DIR = "/tmp/laguna_captures"

#: Where fetched Pi frames go when neither ``pi_cameras.output_dir`` nor a run
#: directory says otherwise. The one definition: ``CameraArray`` and
#: ``setup_run()`` both read it from here.
DEFAULT_PI_OUTPUT_DIR = "./captures/pi"

DEFAULT_CAMERAS = ["antares.laguna", "sirius.laguna"]
DEFAULT_SSH_USER = "pi"
DEFAULT_LEAD_TIME = 5.0

#: Default lead time when exposure is locked. SSH connect and agent deploy use
#: part of the lead, and the Pi then needs time to open the camera and let the
#: fixed values take effect before the target; 5 s is not reliably enough.
LOCKED_LEAD_TIME = 10.0

#: A locked capture's exposure start may differ from the target by half a frame
#: duration (the agent asks for the first frame starting after target minus half
#: a frame) plus this slack, which covers clock-offset measurement error. Beyond
#: that the frame is flagged: cameras that are each off by a different amount
#: are no longer simultaneous.
TIMING_SLACK_MS = 50.0

#: Samples per host when measuring a Pi's clock offset; the lowest round trip wins.
CLOCK_SAMPLES = 8

# Persistent remote loop: one reply per input line, so interpreter start-up is
# paid once, before the first sample, instead of inside every measurement.
REMOTE_CLOCK_CMD = 'python3 -u -c "import sys,time; [print(time.time(), flush=True) for _ in sys.stdin]"'


@dataclass
class CaptureResult:
    """Result of one trigger on one Pi.

    Attributes:
        hostname: The Pi.
        success: Whether it captured a frame.
        filename: Path of the image on the Pi.
        target_time: Planned capture time on the Pi's clock, as Unix time.
        capture_time_mid: Middle of the exposure on the Pi's clock.
        capture_time_mid_pc: Middle of the exposure on the lab computer's clock.
        capture_duration_ms: Duration of the capture call in ms. Longer than the
            exposure.
        latency_ms: Start minus target in ms. Negative means early.
        clock_offset_s: Pi clock minus lab clock in seconds. 0 if it could not be
            measured.
        error: What went wrong, or None.
        exposure_mode: `"locked"` or `"auto"`.
        exposure_time_us: Exposure time used, in µs.
        analogue_gain: Gain used.
        colour_gains: White-balance gains used, red and blue.
        exposure_warning: Set if a locked frame was not taken with the requested
            values.
        timing_warning: Set if a locked frame was too far from its target time.
        timing_source: `"sensor"` if the times come from the sensor, or `"call"`
            for less exact times.
        frame_duration_us: Frame period in µs.
        runtime_s: Experiment time of the trigger, in seconds.
        target_pc: Planned capture time on the lab computer's clock.
    """

    hostname: str
    success: bool
    filename: Optional[str] = None
    target_time: Optional[float] = None
    capture_time_mid: Optional[float] = None       # in Pi's clock frame
    capture_time_mid_pc: Optional[float] = None    # converted to PC clock frame
    capture_duration_ms: Optional[float] = None
    latency_ms: Optional[float] = None
    clock_offset_s: Optional[float] = None         # Pi time − PC time
    error: Optional[str] = None
    exposure_mode: Optional[str] = None
    exposure_time_us: Optional[float] = None
    analogue_gain: Optional[float] = None
    colour_gains: Optional[List[float]] = None
    exposure_warning: Optional[str] = None
    timing_warning: Optional[str] = None
    timing_source: Optional[str] = None
    frame_duration_us: Optional[float] = None
    runtime_s: Optional[float] = None
    target_pc: Optional[float] = None


@dataclass
class CalibrationResult:
    """Result of calibrating one Pi's exposure.

    Attributes:
        hostname: The Pi.
        success: Whether values were measured.
        controls: The measured values.
        converged: Whether they had settled.
        spread: Relative variation while measuring.
        at_limit: Warnings that the scene is too dark for auto exposure.
        filename: Path of the preview on the Pi.
        local_preview: Path of the downloaded preview.
        error: What went wrong, or None.
    """

    hostname: str
    success: bool
    controls: Optional[ExposureControls] = None
    converged: bool = False
    spread: Optional[float] = None
    at_limit: List[str] = field(default_factory=list)
    filename: Optional[str] = None
    local_preview: Optional[Path] = None
    error: Optional[str] = None


class CameraArray(SubsystemLogging):
    """Raspberry Pi cameras that capture at the same moment.

    There is no lasting connection. Each capture opens SSH to every Pi, copies the
    agent there and runs it. SSH accepts unknown host keys without asking, so use
    this only on a trusted network.

    Attributes:
        subsystem_name: `"pi_cameras"`.
        hosts: Hostnames of the Pis.
        ssh_user: User name on the Pis.
        ssh_key: Private key file, or None.
        ssh_passphrase: Passphrase of the key, or None.
        exposure: Exposure settings.
        output_dir: Folder for downloaded frames.
        log_level: Level of the operational log for this subsystem.
        event_log_verbosity: Least severe level written to the event log.
    """

    subsystem_name = "pi_cameras"

    def __init__(
        self,
        hosts: List[str] = DEFAULT_CAMERAS,
        ssh_user: str = DEFAULT_SSH_USER,
        ssh_key: Optional[str] = None,
        ssh_passphrase: Optional[str] = None,
        log_level: str = "INFO",
        event_log_verbosity: str = "INFO",
        simulated: bool = False,
        exposure: Optional[ExposureSettings] = None,
        output_dir: Optional[str] = None,
    ):
        """Configure the array without contacting the Pis.

        Args:
            hosts: Hostnames of the Pis.
            ssh_user: User name on the Pis.
            ssh_key: Private key file.
            ssh_passphrase: Passphrase of the key.
            log_level: Level of the operational log.
            event_log_verbosity: Least severe level written to the event log.
            simulated: If True, contact no Pi and return placeholder results.
            exposure: Exposure settings. Automatic if omitted.
            output_dir: Folder for downloaded frames. `./captures/pi` if omitted.

        Raises:
            ValueError: If exposure is locked and a host has no values.
        """
        self.hosts = hosts
        self.ssh_user = ssh_user
        self.ssh_key = ssh_key
        self.ssh_passphrase = ssh_passphrase
        self.log_level = log_level
        self.event_log_verbosity = event_log_verbosity
        self._simulated = simulated
        self.exposure = exposure if exposure is not None else ExposureSettings()
        self.exposure.validate_hosts(self.hosts)
        #: Where fetched frames are written. Read at capture time, so changing
        #: it takes effect on the next capture. setup_run() routes it under
        #: the run directory unless ``output_dir`` was set on purpose.
        self.output_dir = Path(output_dir or DEFAULT_PI_OUTPUT_DIR).expanduser()

    @classmethod
    def from_config(cls, config: "Config") -> "CameraArray":
        """Build the array from the lab config.

        Without `hosts`, the array is empty. The default user is `ucrs`.

        Args:
            config: Lab config with a `pi_cameras` section.

        Returns:
            The array.

        Raises:
            ValueError: If the exposure settings are invalid.
        """
        pi_cfg = config.get("pi_cameras")
        return cls(
            hosts=pi_cfg.get("hosts", []),
            ssh_user=pi_cfg.get("ssh_user", "ucrs"),
            ssh_key=pi_cfg.get("ssh_key"),
            log_level=pi_cfg.get("log_level", "INFO"),
            event_log_verbosity=pi_cfg.get("event_log_verbosity", "INFO"),
            simulated=pi_cfg.get("simulated", False),
            exposure=ExposureSettings.from_config(pi_cfg.get("exposure")),
            output_dir=pi_cfg.get("output_dir"),
        )

    def _connect(self, hostname: str) -> paramiko.SSHClient:
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        kwargs: dict = {"username": self.ssh_user, "timeout": 10}
        if self.ssh_key:
            # paramiko does not tilde-expand key_filename — see pi_bridge.py.
            kwargs["key_filename"] = os.path.expanduser(self.ssh_key)
        if self.ssh_passphrase:
            kwargs["passphrase"] = self.ssh_passphrase
        client.connect(hostname, **kwargs)
        return client

    def _deploy_agent(self, client: paramiko.SSHClient) -> None:
        sftp = client.open_sftp()
        sftp.put(str(AGENT_SCRIPT), REMOTE_AGENT_PATH)
        sftp.close()

    def _log(self, hostname: str, msg: str) -> None:
        logger.debug("[%s] %s", hostname, msg)

    def _exec_agent(
        self, hostname: str, agent_args: str, timeout: float
    ) -> "tuple[Optional[dict], Optional[str]]":
        """Copy the agent to one Pi, run it and read its answer. Never raises.

        Args:
            hostname: The Pi.
            agent_args: Command line for the agent, quoted for the shell.
            timeout: Longest time the agent may run, in seconds.

        Returns:
            Tuple of the answer and an error text. One of the two is None.
        """
        self._log(hostname, "Connecting via SSH...")
        try:
            client = self._connect(hostname)
        except Exception as exc:
            self._log(hostname, f"SSH connect FAILED: {exc}")
            return None, f"SSH connect: {exc}"
        self._log(hostname, "Connected. Deploying agent script...")

        try:
            self._deploy_agent(client)
        except Exception as exc:
            self._log(hostname, f"Deploy FAILED: {exc}")
            client.close()
            return None, f"Deploy: {exc}"
        self._log(hostname, "Agent deployed. Launching...")

        try:
            cmd = f"python3 {REMOTE_AGENT_PATH} {agent_args}"
            _, _stdout_stream, _ = client.exec_command(cmd)
            channel = _stdout_stream.channel

            stdout_buf = b""
            stderr_buf = b""
            POLL_INTERVAL = 0.05
            deadline = time.time() + timeout
            while True:
                if channel.recv_ready():
                    stdout_buf += channel.recv(4096)
                if channel.recv_stderr_ready():
                    chunk = channel.recv_stderr(4096).decode(errors="replace")
                    stderr_buf += chunk.encode()
                    for line in chunk.splitlines():
                        self._log(hostname, line)
                if channel.exit_status_ready():
                    while channel.recv_ready():
                        stdout_buf += channel.recv(4096)
                    while channel.recv_stderr_ready():
                        chunk = channel.recv_stderr(4096).decode(errors="replace")
                        stderr_buf += chunk.encode()
                        for line in chunk.splitlines():
                            self._log(hostname, line)
                    break
                if time.time() > deadline:
                    self._log(hostname, f"TIMEOUT after {timeout:.0f}s — killing channel")
                    channel.close()
                    client.close()
                    return None, f"Agent timed out after {timeout:.0f}s"
                time.sleep(POLL_INTERVAL)

            exit_code = channel.recv_exit_status()
            raw_out = stdout_buf.decode(errors="replace").strip()
            self._log(hostname, f"Agent exited (code {exit_code}). stdout: {raw_out!r:.120}")
        except Exception as exc:
            self._log(hostname, f"exec FAILED: {exc}")
            client.close()
            return None, f"exec_command: {exc}"
        finally:
            client.close()

        if not raw_out:
            raw_err = stderr_buf.decode(errors="replace").strip()
            return None, f"No stdout from agent (exit {exit_code}). stderr: {raw_err}"

        try:
            data = json.loads(raw_out)
        except json.JSONDecodeError as exc:
            return None, f"JSON parse: {exc} — got: {raw_out!r}"

        if "error" in data:
            return None, data["error"]
        return data, None

    def _run_capture_on_host(
        self, hostname: str, target_time: float, timeout: float = 60.0
    ) -> CaptureResult:
        """Capture one frame on one Pi and check its exposure and timing.

        Args:
            hostname: The Pi.
            target_time: Capture time on the Pi's clock, as Unix time.
            timeout: Longest time the agent may run, in seconds.

        Returns:
            The result. A frame with the wrong exposure or timing is kept and marked.
        """
        try:
            controls = self.exposure.controls_for(hostname)
        except KeyError as exc:
            # Refuse rather than capture in auto mode.
            return CaptureResult(hostname=hostname, success=False, error=str(exc.args[0]))

        args = f"capture {target_time:.6f} {shlex.quote(REMOTE_CAPTURE_DIR)}"
        if controls is not None:
            args += f" --controls {shlex.quote(json.dumps(controls.to_dict()))}"
        data, error = self._exec_agent(hostname, args, timeout)
        if error is not None:
            return CaptureResult(hostname=hostname, success=False, error=error)

        self._log(hostname, "Capture successful.")
        result = CaptureResult(
            hostname=hostname,
            success=True,
            filename=data.get("filename"),
            target_time=data.get("target_time"),
            capture_time_mid=data.get("capture_time_mid"),
            capture_duration_ms=data.get("capture_duration_ms"),
            latency_ms=data.get("latency_ms"),
            timing_source=data.get("timing_source"),
            frame_duration_us=data.get("frame_duration_us"),
            exposure_mode=data.get("exposure_mode"),
            exposure_time_us=data.get("exposure_time_us"),
            analogue_gain=data.get("analogue_gain"),
            colour_gains=data.get("colour_gains"),
        )
        if controls is not None:
            if result.exposure_mode != "locked":
                result.exposure_warning = (
                    f"fixed exposure requested but agent reported mode {result.exposure_mode!r}"
                )
            else:
                result.exposure_warning = compare_controls(
                    controls, result.exposure_time_us, result.analogue_gain, result.colour_gains
                )
            # An off-target frame is still data, so it is kept and flagged.
            result.timing_warning = self._timing_warning(result)
        return result

    @staticmethod
    def _timing_warning(result: CaptureResult) -> Optional[str]:
        """Check whether a frame was close enough to its target time.

        Half a frame period plus 50 ms is allowed.

        Args:
            result: The capture.

        Returns:
            A warning, or None.
        """
        if result.latency_ms is None:
            return None
        frame_ms = (result.frame_duration_us or result.exposure_time_us or 0) / 1000
        limit = frame_ms / 2 + TIMING_SLACK_MS
        if abs(result.latency_ms) <= limit:
            return None
        way = "late" if result.latency_ms > 0 else "early"
        return (
            f"captured {abs(result.latency_ms):.0f} ms {way} "
            f"(limit {limit:.0f} ms) — check clock sync and lead time"
        )

    def calibrate(self, warmup_s: Optional[float] = None) -> Dict[str, CalibrationResult]:
        """Measure settled exposure values on every Pi at once.

        Run this under the experiment's lighting. It changes no settings; save the
        values with `save_calibration()`.

        Args:
            warmup_s: Settling time in seconds. Defaults to the configured one.

        Returns:
            One result for each host. When simulated, all of them are failures.
        """
        warmup = self.exposure.warmup_s if warmup_s is None else warmup_s
        if self._simulated:
            return {
                h: CalibrationResult(
                    hostname=h, success=False, error="simulated: no hardware to calibrate"
                )
                for h in self.hosts
            }

        results: Dict[str, CalibrationResult] = {}

        def worker(hostname: str) -> None:
            args = f"calibrate {shlex.quote(REMOTE_CAPTURE_DIR)} --warmup-s {warmup:.3f}"
            data, error = self._exec_agent(hostname, args, timeout=warmup + 60)
            if error is not None:
                results[hostname] = CalibrationResult(hostname=hostname, success=False, error=error)
                return
            try:
                controls = ExposureControls.from_dict(
                    {
                        "exposure_time_us": data["exposure_time_us"],
                        "analogue_gain": data["analogue_gain"],
                        "awb_gains": data["colour_gains"],
                    },
                    hostname,
                )
            except (KeyError, ValueError, TypeError) as exc:
                results[hostname] = CalibrationResult(
                    hostname=hostname, success=False, error=f"bad calibration from agent: {exc}"
                )
                return
            results[hostname] = CalibrationResult(
                hostname=hostname,
                success=True,
                controls=controls,
                converged=bool(data.get("converged")),
                spread=data.get("spread"),
                at_limit=list(data.get("at_limit") or []),
                filename=data.get("filename"),
            )

        threads = [threading.Thread(target=worker, args=(h,), daemon=True) for h in self.hosts]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=warmup + 90)
        return {h: results[h] for h in self.hosts if h in results} | {
            h: CalibrationResult(hostname=h, success=False, error="calibration did not finish")
            for h in self.hosts
            if h not in results
        }

    def fetch_calibration_previews(
        self, results: Dict[str, CalibrationResult], output_dir: Path
    ) -> None:
        """Download the calibration previews and set `local_preview`.

        A preview is deleted from its Pi once it has arrived. Failures are printed and
        skipped.

        Args:
            results: Results from `calibrate()`. Updated in place.
            output_dir: Folder for the previews.
        """
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        for res in results.values():
            if not res.success or not res.filename:
                continue
            client = None
            sftp = None
            try:
                client = self._connect(res.hostname)
                sftp = client.open_sftp()
                local = output_dir / f"{res.hostname}_{Path(res.filename).name}"
                remote_size = sftp.stat(res.filename).st_size
                sftp.get(res.filename, str(local))
                local_size = local.stat().st_size
                if local_size == 0 or local_size != remote_size:
                    raise OSError(
                        f"incomplete download ({local_size} of {remote_size} bytes); Pi copy kept"
                    )
                res.local_preview = local
                try:
                    sftp.remove(res.filename)
                except Exception as exc:
                    logger.warning(
                        "[%s] Fetched %s, but could not remove remote file %s: %s",
                        res.hostname, local.name, res.filename, exc,
                    )
            except Exception as exc:
                print(f"  [warn] Could not fetch preview from {res.hostname}: {exc}")
            finally:
                for closer in (sftp, client):
                    if closer is not None:
                        try:
                            closer.close()
                        except Exception:
                            pass

    def log_exposure_settings(self) -> None:
        """Write the exposure settings to the event log.

        Logs a warning if exposure is automatic.
        """
        if not self.exposure.locked:
            logger.warning(
                "pi_cameras: exposure and white balance are AUTOMATIC — frames will vary "
                "with scene and camera start-up. See pi_cameras.exposure in the docs."
            )
            self.log_event("exposure_settings", level="WARNING", mode="auto")
            return
        for host in self.hosts:
            c = self.exposure.controls_for(host)
            self.log_event(
                "exposure_settings",
                host=host,
                mode=self.exposure.mode,
                exposure_time_us=c.exposure_time_us,
                analogue_gain=c.analogue_gain,
                awb_gains=",".join(f"{g:g}" for g in c.awb_gains),
            )

    def connect(self) -> bool:
        """Do nothing. Use `check_connectivity()` to test the Pis.

        Returns:
            Always True.
        """
        return True

    def disconnect(self) -> None:
        """Do nothing; no connection stays open."""
        pass

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # Captures are one-shot SSH commands fired by the scheduler, which
    # FlumeLab halts ahead of these calls; nothing here runs persistently,
    # and a capture already on the Pis cannot be recalled (it finishes and
    # its images are still fetched). So there is nothing to quiesce. The
    # verbs exist so a halt is uniform and a missing verb in the event log
    # means a real gap.

    def pause(self) -> Optional[str]:
        """Do nothing. A capture already sent to the Pis will finish.

        Returns:
            None.
        """
        return None

    def resume(self) -> Optional[str]:
        """Do nothing.

        Returns:
            None.
        """
        return None

    def stop(self) -> Optional[str]:
        """Do nothing. A capture already sent to the Pis will finish.

        Returns:
            None.
        """
        return None

    def estop(self) -> Optional[str]:
        """Do nothing. A capture already sent to the Pis will finish.

        Returns:
            None.
        """
        return None

    def get_status(self) -> Dict[str, Any]:
        """Report the configuration. The Pis are not contacted.

        Returns:
            Dict with `hosts`, `ssh_user`, `ssh_key` and `exposure_mode`.
        """
        return {
            "subsystem": self.subsystem_name,
            "hosts": self.hosts,
            "ssh_user": self.ssh_user,
            "ssh_key": self.ssh_key,
            "exposure_mode": self.exposure.mode,
        }

    def check_connectivity(self) -> Dict[str, bool]:
        """Test the SSH connection to each Pi.

        Returns:
            True or False by hostname.
        """
        results: Dict[str, bool] = {}
        for hostname in self.hosts:
            try:
                client = self._connect(hostname)
                _, stdout, _ = client.exec_command("echo ok")
                ok = stdout.read().decode().strip() == "ok"
                client.close()
                results[hostname] = ok
            except Exception:
                results[hostname] = False
        return results

    def _measure_clock_offset(
        self, hostname: str, samples: int = CLOCK_SAMPLES
    ) -> "tuple[float, float]":
        """Measure how far one Pi's clock is off.

        Takes several readings over one connection and uses the one with the shortest
        round trip.

        Args:
            hostname: The Pi.
            samples: Number of readings.

        Returns:
            Tuple of Pi clock minus lab clock and the round trip, both in seconds.

        Raises:
            Exception: If the Pi cannot be reached or does not answer.
        """
        client = self._connect(hostname)
        try:
            stdin, stdout, _ = client.exec_command(REMOTE_CLOCK_CMD)
            stdout.channel.settimeout(10)
            best: "Optional[tuple[float, float]]" = None
            for i in range(samples + 1):
                t0 = time.time()
                stdin.write("\n")
                stdin.flush()
                line = stdout.readline()
                t1 = time.time()
                if not line:
                    raise OSError("clock probe closed without replying")
                if i == 0:
                    continue
                rtt = t1 - t0
                offset = float(line) - (t0 + rtt / 2)
                if best is None or rtt < best[0]:
                    best = (rtt, offset)
            if best is None:
                raise OSError("no clock samples taken")
            return best[1], best[0]
        finally:
            client.close()

    def check_clock_sync(self) -> Dict[str, float]:
        """Measure how far each Pi's clock is off.

        Returns:
            Pi clock minus lab clock in seconds, by hostname. NaN if it could not be
            measured.
        """
        offsets: Dict[str, float] = {}
        for hostname in self.hosts:
            try:
                offsets[hostname], _ = self._measure_clock_offset(hostname)
            except Exception:
                offsets[hostname] = float("nan")
        return offsets

    def _measure_offsets(self) -> Dict[str, float]:
        """Measure each Pi's clock before a capture.

        Returns:
            Pi clock minus lab clock in seconds, by hostname. NaN if it could not be
            measured.
        """
        offsets: Dict[str, float] = {}
        for hostname in self.hosts:
            try:
                offset, rtt = self._measure_clock_offset(hostname)
                offsets[hostname] = offset
                logger.debug("clock sync  %s: offset=%+.3fs  RTT=%dms",
                             hostname, offset, rtt * 1000)
            except Exception as exc:
                offsets[hostname] = float("nan")
                logger.debug("clock sync  %s: FAILED (%s), assuming offset=0", hostname, exc)
        return offsets

    def trigger_capture(
        self, lead_time: Optional[float] = None, runtime_s: Optional[float] = None
    ) -> List[CaptureResult]:
        """Capture on every Pi at the same moment.

        Blocks until the Pis are done. If a Pi's clock cannot be measured, its clock is
        assumed to be right.

        Warning:
            A Pi that has not answered 30 s after the capture time is left out of the
            result. Compare the hostnames with `hosts` to notice it.

        Args:
            lead_time: Time between now and the capture, in seconds. Defaults to 5 s,
                or 10 s if exposure is locked.
            runtime_s: Experiment time for the file names, in seconds. Defaults to the
                lab clock.

        Returns:
            One result for each Pi that answered.
        """
        if lead_time is None:
            lead_time = LOCKED_LEAD_TIME if self.exposure.locked else DEFAULT_LEAD_TIME
        if runtime_s is None and self._clock is not None:
            runtime_s = self._clock.elapsed()

        if self._simulated:
            # No real SSH/timing work — proves the schedule fires the
            # trigger, not that the cameras would actually agree on timing.
            # Timing fields are NaN, not a fabricated spread, per
            # laguna.simulation's module docstring.
            pc_target = time.time() + lead_time
            return [
                CaptureResult(
                    hostname=host, success=True, filename="<simulated>",
                    target_time=pc_target, capture_time_mid=float("nan"),
                    capture_time_mid_pc=float("nan"), capture_duration_ms=float("nan"),
                    latency_ms=float("nan"), clock_offset_s=float("nan"),
                    runtime_s=runtime_s, target_pc=pc_target,
                )
                for host in self.hosts
            ]

        logger.debug("Measuring clock offsets before trigger...")
        offsets = self._measure_offsets()

        pc_target = time.time() + lead_time
        logger.debug("PC target set: T+%.1fs from now (%.3f)", lead_time, pc_target)

        results: List[Optional[CaptureResult]] = [None] * len(self.hosts)

        def worker(idx: int, hostname: str) -> None:
            offset = offsets.get(hostname, 0.0)
            if math.isnan(offset):
                offset = 0.0
            host_target = pc_target + offset
            self._log(hostname, f"host target_time={host_target:.3f} (offset {offset:+.3f}s)")
            result = self._run_capture_on_host(hostname, host_target, timeout=lead_time + 30)
            result.clock_offset_s = offset
            result.runtime_s = runtime_s
            result.target_pc = pc_target
            if result.capture_time_mid is not None:
                result.capture_time_mid_pc = result.capture_time_mid - offset
            results[idx] = result

        threads = [
            threading.Thread(target=worker, args=(i, h), daemon=True)
            for i, h in enumerate(self.hosts)
        ]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=lead_time + 30)

        return [r for r in results if r is not None]

    @staticmethod
    def frame_path(result: CaptureResult, output_dir: Path, simulated: bool = False) -> Path:
        """Work out where a frame is stored on the lab computer.

        Args:
            result: The capture.
            output_dir: Base folder. Each Pi gets its own subfolder.
            simulated: If True, add `_simulated` to the name.

        Returns:
            The path. Nothing is created.
        """
        host = safe_name(result.hostname)
        suffix = Path(result.filename).suffix if result.filename else ""
        if suffix.lower() not in (".jpg", ".jpeg", ".png", ".dng"):
            suffix = ".jpg"
        tag = "_simulated" if simulated else ""
        name = f"{host}_{frame_stamp(result.runtime_s, result.target_pc)}{tag}{suffix.lower()}"
        return Path(output_dir) / host / name

    def fetch_images(
        self,
        results: List[CaptureResult],
        output_dir: Path,
        *,
        delete_remote: bool = True,
    ) -> Dict[str, Path]:
        """Download the captured images.

        Each file is compared in size with the Pi's copy, which is then deleted. After a
        failed download the Pi's copy is kept, and the failure is printed but not
        written to the event log.

        Args:
            results: Results from `trigger_capture()`.
            output_dir: Base folder. Each Pi gets its own subfolder.
            delete_remote: If False, keep the Pi's copies.

        Returns:
            Local files by hostname. Only good downloads are included.
        """
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        local_paths: Dict[str, Path] = {}

        if self._simulated:
            # No real SFTP, no real file written — a placeholder path,
            # clearly not a real filename, so the archival log_event()
            # call below still fires and still proves the trigger->fetch
            # pipeline ran, without pretending there's an actual image.
            for result in results:
                if not result.success:
                    continue
                local = self.frame_path(result, output_dir, simulated=True)
                local_paths[result.hostname] = local
                self.log_event("capture", host=result.hostname, file=str(local))
            return local_paths

        for result in results:
            if not result.success or not result.filename:
                continue
            local = self.frame_path(result, output_dir)
            # Warnings describe the frame on the Pi, so they are logged before
            # (and independently of) the download: a failed fetch must not
            # also lose the record that the frame was wrongly exposed or late.
            # They name the local path the frame will have (and the Pi path it
            # still has until the download is verified).
            self._log_frame_warnings(result, local)
            client = None
            sftp = None
            try:
                client = self._connect(result.hostname)
                sftp = client.open_sftp()
                local.parent.mkdir(parents=True, exist_ok=True)
                partial = local.with_name(local.name + ".part")
                # get() only checks the bytes it wrote against the bytes it
                # read, so a read that ends early passes. Ask the Pi instead.
                remote_size = sftp.stat(result.filename).st_size
                sftp.get(result.filename, str(partial))
                local_size = partial.stat().st_size
                if local_size == 0 or local_size != remote_size:
                    raise OSError(
                        f"incomplete download of {result.filename} "
                        f"({local_size} of {remote_size} bytes); Pi copy kept"
                    )
                partial.replace(local)
                local_paths[result.hostname] = local
                self.log_event(
                    "capture", host=result.hostname, file=str(local),
                    **self._exposure_fields(result),
                )
                if delete_remote:
                    try:
                        sftp.remove(result.filename)
                    except Exception as exc:
                        logger.warning(
                            "[%s] Fetched %s, but could not remove remote file %s: %s",
                            result.hostname, local.name, result.filename, exc,
                        )
            except Exception as exc:
                print(f"  [warn] Could not fetch image from {result.hostname}: {exc}")
            finally:
                if sftp is not None:
                    try:
                        sftp.close()
                    except Exception:
                        pass
                if client is not None:
                    try:
                        client.close()
                    except Exception:
                        pass

        failed = [r.hostname for r in results if not r.success]
        if failed:
            self.log_event("capture_partial_failure", level="WARNING", failed=failed)

        return local_paths

    def _log_frame_warnings(self, result: CaptureResult, local: Path) -> None:
        """Write a frame's exposure and timing warnings to the event log.

        Args:
            result: The capture.
            local: Path the frame will have on the lab computer.
        """
        # Notes are space-separated key=value pairs, so no spaces in values.
        if result.exposure_warning:
            self.log_event(
                "exposure_mismatch", level="WARNING", host=result.hostname,
                file=str(local), remote=result.filename, detail=result.exposure_warning.replace(" ", "_"),
            )
        if result.timing_warning:
            self.log_event(
                "capture_off_target", level="WARNING", host=result.hostname,
                file=str(local), remote=result.filename, detail=result.timing_warning.replace(" ", "_"),
            )

    @staticmethod
    def _exposure_fields(result: CaptureResult) -> Dict[str, Any]:
        """Pick the exposure values to log with a frame.

        Args:
            result: The capture.

        Returns:
            The values that are known.
        """
        fields: Dict[str, Any] = {}
        if result.exposure_mode is not None:
            fields["exposure_mode"] = result.exposure_mode
        if result.exposure_time_us is not None:
            fields["exposure_time_us"] = result.exposure_time_us
        if result.analogue_gain is not None:
            fields["analogue_gain"] = result.analogue_gain
        if result.colour_gains:
            fields["colour_gains"] = ",".join(f"{g:g}" for g in result.colour_gains)
        return fields

    def report_simultaneity(self, results: List[CaptureResult]) -> dict:
        """Print and return how close together the captures were.

        Args:
            results: Results from `trigger_capture()`.

        Returns:
            Dict with `n_cameras`, `n_successful`, `n_failed`, `spread_ms` (ms),
            `assessment` and `per_camera`. The spread is None with fewer than two good
            captures.
        """
        successful = [r for r in results if r.success and r.capture_time_mid is not None]

        summary: dict = {
            "n_cameras": len(self.hosts),
            "n_successful": len(successful),
            "n_failed": len(results) - len(successful),
            "spread_ms": None,
            "assessment": None,
            "per_camera": {},
        }

        print(f"\n{'='*50}")
        print(f"Capture report — {len(successful)}/{len(results)} cameras succeeded")
        print(f"{'='*50}")

        for r in results:
            if r.success:
                offset_str = (
                    f"  clock_offset={r.clock_offset_s:+.3f}s"
                    if r.clock_offset_s is not None else ""
                )
                print(
                    f"  {r.hostname}: "
                    f"t_mid_pc={r.capture_time_mid_pc:.6f}  "
                    f"latency={r.latency_ms:+.1f}ms  "
                    f"exposure={r.capture_duration_ms:.0f}ms"
                    f"{offset_str}"
                )
                summary["per_camera"][r.hostname] = {
                    "capture_time_mid_pc": r.capture_time_mid_pc,
                    "latency_ms": r.latency_ms,
                    "capture_duration_ms": r.capture_duration_ms,
                    "clock_offset_s": r.clock_offset_s,
                }
            else:
                print(f"  {r.hostname}: FAILED — {r.error}")

        if len(successful) >= 2:
            times = [r.capture_time_mid_pc for r in successful if r.capture_time_mid_pc is not None]
            if len(times) >= 2:
                spread_ms = (max(times) - min(times)) * 1000
                assessment = assess_spread(spread_ms)
                summary["spread_ms"] = spread_ms
                summary["assessment"] = assessment
                print(f"\n  Spread between cameras: {spread_ms:.1f} ms — {assessment}")
            else:
                print("\n  Not enough successful captures with valid times to compute spread.")
        else:
            print("\n  Not enough successful captures to compute spread.")

        print(f"{'='*50}\n")
        return summary


def _resolve_passphrase(cli_value: Optional[str]) -> Optional[str]:
    """Find the passphrase for the SSH key.

    Tries the argument, then `$LAGUNA_SSH_PASSPHRASE`, then
    `~/.config/laguna/ssh_passphrase`, and then asks at the terminal. Prints which
    one it used, but not the passphrase.

    Args:
        cli_value: Passphrase from the command line or config.

    Returns:
        The passphrase, or None.
    """
    import getpass
    import os

    if cli_value:
        print("  Using passphrase from --ssh-passphrase argument.", flush=True)
        return cli_value

    env_val = os.environ.get("LAGUNA_SSH_PASSPHRASE")
    if env_val:
        print("  Using passphrase from LAGUNA_SSH_PASSPHRASE env var.", flush=True)
        return env_val

    secret_file = Path.home() / ".config" / "laguna" / "ssh_passphrase"
    if secret_file.exists():
        passphrase = secret_file.read_text().strip()
        if passphrase:
            print(f"  Using passphrase from {secret_file}", flush=True)
            return passphrase
        else:
            print(f"  Warning: {secret_file} exists but is empty.", flush=True)
    else:
        print(f"  No passphrase file found at {secret_file}.", flush=True)

    try:
        return getpass.getpass("SSH key passphrase: ") or None
    except (EOFError, KeyboardInterrupt):
        print("\n  No passphrase provided.", flush=True)
        return None


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Trigger simultaneous capture on Pi cameras.")
    parser.add_argument("--cameras", nargs="+", default=DEFAULT_CAMERAS)
    parser.add_argument("--ssh-user", default=DEFAULT_SSH_USER)
    parser.add_argument("--ssh-key", default=None, help="Path to SSH private key")
    parser.add_argument("--ssh-passphrase", default=None, help="Passphrase for encrypted SSH key")
    parser.add_argument("--lead-time", type=float, default=DEFAULT_LEAD_TIME)
    parser.add_argument("--fetch-images", action="store_true")
    parser.add_argument("--output-dir", default="./captures")
    parser.add_argument("--check-sync", action="store_true", help="Check NTP clock sync before capture")
    args = parser.parse_args()

    passphrase = _resolve_passphrase(args.ssh_passphrase)

    array = CameraArray(
        hosts=args.cameras,
        ssh_user=args.ssh_user,
        ssh_key=args.ssh_key,
        ssh_passphrase=passphrase,
    )

    if args.check_sync:
        print("Checking clock synchronization...")
        offsets = array.check_clock_sync()
        for host, offset_s in offsets.items():
            print(f"  {host}: offset = {offset_s * 1000:.1f} ms")
        print()

    print(f"Triggering capture on: {args.cameras}")
    print(f"Lead time: {args.lead_time:.1f}s — target = now + {args.lead_time:.1f}s")

    results = array.trigger_capture(lead_time=args.lead_time)
    array.report_simultaneity(results)

    if args.fetch_images:
        output_dir = Path(args.output_dir)
        print(f"Fetching images to {output_dir} ...")
        local = array.fetch_images(results, output_dir)
        for host, path in local.items():
            print(f"  {host} -> {path}")
