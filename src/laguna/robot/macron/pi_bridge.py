"""Link to the gantry controller through a Raspberry Pi, over SSH.

`PiGantryConnection` copies `gantry_agent.py` to the Pi, starts it, and exchanges lines
of JSON with it. The agent alone uses the serial port, and it also runs rangefinder
passes. Its own documentation describes the messages.

This module also holds the `safe_mode` rules. In `safe_mode`, only the reads listed in
`SAFE_COMMANDS` and commands that stop motion are sent. The agent applies the same rules
on its own. The two lists must be kept identical by hand.
"""

from __future__ import annotations

import json
import logging
import os
import queue
import re
import threading
import time
from pathlib import Path
from typing import Optional, Tuple

from .connection import COMM_TIMEOUT_CODE, SnapConnection, SnapMotionError, _parse_response

logger = logging.getLogger(__name__)

AGENT_SCRIPT = Path(__file__).parent / "gantry_agent.py"
REMOTE_AGENT_PATH = "/tmp/laguna_gantry_agent.py"
DEFAULT_SSH_PORT = 22
DEFAULT_TIMEOUT = 5.0
READY_TIMEOUT = 10.0
#: Reply timeout for stop-class commands (see is_stop_command). Shorter than
#: DEFAULT_TIMEOUT so an unresponsive agent costs a halt seconds, not tens of
#: seconds across the ~10 commands an estop sends.
STOP_TIMEOUT = 2.0

# mnemonic -> max allowed argument count (0 = bare read only). Checked
# BEFORE any byte reaches the wire whenever safe_mode is True. See module
# docstring — gantry_agent.py enforces an identical table independently.
SAFE_COMMANDS = {
    "WHT": 0, "UHD": 0, "UTP": 1,
    "INB": 1, "ISI": 1, "ALI": 1,
    "ACP": 0, "ENP": 0, "COP": 0, "DEP": 0,
    "SPD": 0, "ACL": 0, "DCL": 0, "NLT": 0, "PLT": 0,
    "MTR": 0, "MIF": 0,   # ENA deliberately absent — see check_ena_banned
    "CAB": 0, "CAP": 0, "CAT": 0, "PFP": 0, "PFV": 0,
}

_PREFIX_RE = re.compile(r"^[AC]\d+$")

# Commands that can only ever take motion *away*: decelerate (BST), abort
# (ABT), stop (STP), and switch a native output off (SOB <n> 0 — on this
# machine the native outputs are the Y/Z brakes, and off = engaged for
# both; see IOMap in commands.py). These pass the safe_mode allowlist and
# the "scan in progress" guard, and skip the request lock, because the
# moments they matter most are exactly when those would block them: a halt
# during a Pi-agent scan, or set_safe_mode(True) parking the brakes as the
# gate closes. gantry_agent.py keeps an identical copy. MTR 0 is
# deliberately not here — cutting a motor while its brake is released
# drops Z under gravity, so motor-off stays an ordinary, gated command.
STOP_MNEMONICS = frozenset({"BST", "ABT", "STP"})


def is_stop_command(cmd: str) -> bool:
    """Return True if a command can only stop motion or apply a brake.

    Such commands are always sent, even in `safe_mode` and during a pass. Switching a
    motor off is not one of them, because Z could then drop.

    Args:
        cmd: The command.
    """
    try:
        mnemonic, arg_count = parse_command(cmd)
    except ValueError:
        return False
    if mnemonic in STOP_MNEMONICS:
        return arg_count == 0
    if mnemonic == "SOB":
        tokens = cmd.split()
        return arg_count == 2 and tokens[-1] == "0"
    return False

# ENA is refused unconditionally — NOT part of the safe_mode allowlist,
# because safe_mode only applies when it is switched on and this must hold
# always. Sending ENA to a responder-node axis (A5/Z, A6/Theta) crashes
# this controller: the node stops answering entirely (error 70 — a ~575 ms
# inter-node timeout — on every subsequent command, including reads that
# worked moments earlier) and has to be reflashed. Confirmed on hardware
# 2026-08-02 and reproduced from a bare `tio` terminal with no laguna code
# involved, using a bare ENA *read* with no argument. Banned for all axes:
# the controller's own DSM program enables the axes at power-up, so nothing
# here needs the command. See MMCCommands._ENA_BANNED.
_ENA_RE = re.compile(r"(?:^|\s)ENA(?:\s|$)", re.IGNORECASE)


def check_ena_banned(cmd: str) -> None:
    """Refuse the `ENA` command, which crashes the controller. Applies in every mode.

    Args:
        cmd: The command.

    Raises:
        SnapMotionError: If the command contains `ENA`.
    """
    if _ENA_RE.search(cmd):
        raise SnapMotionError(
            0,
            f"Command {cmd!r} refused: ENA crashes this controller's responder "
            "node (confirmed on hardware 2026-08-02, reproducible from a bare "
            "serial terminal). The axes are already enabled at power-up by the "
            "controller's DSM program — nothing needs this command.",
        )



def parse_command(cmd: str) -> Tuple[str, int]:
    """Split a command into its name and number of arguments.

    Args:
        cmd: The command, such as `"A1 SPD 20"`.

    Returns:
        The name in upper case, and the number of arguments.

    Raises:
        ValueError: If the command is empty or consists only of an axis.
    """
    tokens = cmd.split()
    if not tokens:
        raise ValueError("empty command")
    idx = 1 if _PREFIX_RE.match(tokens[0]) else 0
    if idx >= len(tokens):
        raise ValueError(f"command has no mnemonic: {cmd!r}")
    return tokens[idx].upper(), len(tokens) - idx - 1


def check_safe_mode(cmd: str) -> None:
    """Refuse a command that is not allowed in `safe_mode`.

    Args:
        cmd: The command.

    Raises:
        SnapMotionError: If it is neither a listed read nor a stop.
        ValueError: If the command is empty or consists only of an axis.
    """
    if is_stop_command(cmd):
        return
    mnemonic, arg_count = parse_command(cmd)
    max_args = SAFE_COMMANDS.get(mnemonic)
    if max_args is None or arg_count > max_args:
        raise SnapMotionError(
            0,
            f"Command {cmd!r} blocked by safe_mode "
            f"(mnemonic={mnemonic!r}, {arg_count} args) — no-motion restriction active",
        )


class SafeModeConnection(SnapConnection):
    """Adds `safe_mode` to a link that has none, such as `RS232Connection`.

    Attributes:
        safe_mode: Whether only reads and stops are let through.
    """

    def __init__(self, inner: SnapConnection, safe_mode: bool = True):
        """Wrap a link.

        Args:
            inner: The link.
            safe_mode: Whether to let only reads and stops through.
        """
        self._inner = inner
        self.safe_mode = safe_mode

    def connect(self) -> None:
        """Open the wrapped link."""
        self._inner.connect()

    def disconnect(self) -> None:
        """Close the wrapped link."""
        self._inner.disconnect()

    @property
    def is_connected(self) -> bool:
        """True while the wrapped link is open."""
        return self._inner.is_connected

    def send(self, command: str, timeout: Optional[float] = None) -> str:
        """Send a command if it is allowed.

        Args:
            command: The command, without a line ending.
            timeout: Seconds to wait. None uses the link's default.

        Returns:
            The value in the answer.

        Raises:
            SnapMotionError: If the command is refused, or the link fails.
        """
        check_ena_banned(command)     # unconditional — see check_ena_banned
        if self.safe_mode:
            check_safe_mode(command)  # raises before touching the inner connection
        return self._inner.send(command, timeout=timeout)


class PiGantryConnection(SnapConnection):
    """Link to the controller through the agent on the Raspberry Pi.

    If the SSH connection drops, the next command reconnects. Stops never wait for that:
    they fail at once, and the gantry may then keep moving.

    Attributes:
        safe_mode: Whether only reads and stops are sent. Changing it here does not
            change the agent, which learns it on connecting. Use
            `GantryController.set_safe_mode()`.
    """

    def __init__(
        self,
        host: str,
        ssh_user: str,
        ssh_key: Optional[str] = None,
        ssh_passphrase: Optional[str] = None,
        remote_serial_device: str = "",
        remote_baud: int = 9600,
        ssh_port: int = DEFAULT_SSH_PORT,
        timeout: float = DEFAULT_TIMEOUT,
        safe_mode: bool = True,
        reconnect_on_failure: bool = True,
        max_reconnect_attempts: int = 3,
        legacy_modem_lines: bool = False,
    ):
        """Prepare without connecting.

        Args:
            host: Host name of the Pi.
            ssh_user: User name on the Pi.
            ssh_key: Path of the SSH key. None uses the SSH agent or default keys.
            ssh_passphrase: Passphrase of the key.
            remote_serial_device: Serial port on the Pi that the controller is on.
            remote_baud: Speed of that port.
            ssh_port: SSH port of the Pi.
            timeout: Default seconds to wait for an answer.
            safe_mode: Whether to send only reads and stops.
            reconnect_on_failure: Whether to reconnect if the link has dropped.
            max_reconnect_attempts: How many times to try.
            legacy_modem_lines: Raise the serial port's DTR and RTS lines when opening it.
                Only for investigating controller faults.

        Raises:
            ValueError: If the host, user or serial device is empty.
        """
        if not host:
            raise ValueError("host must be a non-empty string")
        if not ssh_user:
            raise ValueError("ssh_user must be a non-empty string")
        if not remote_serial_device:
            raise ValueError(
                "remote_serial_device must be a non-empty string "
                "(e.g. '/dev/serial/by-id/usb-FTDI_USB-RS232_Cable_AV0K9L0C-if00-port0')"
            )
        self.host = host
        self.ssh_user = ssh_user
        self.ssh_key = ssh_key
        self.ssh_passphrase = ssh_passphrase
        self.remote_serial_device = remote_serial_device
        self.remote_baud = remote_baud
        self.ssh_port = ssh_port
        self.timeout = timeout
        self.safe_mode = safe_mode
        self.reconnect_on_failure = reconnect_on_failure
        self.max_reconnect_attempts = max_reconnect_attempts
        # Pass --legacy-modem-lines to the agent, restoring the pre-2026-08-02
        # behaviour of asserting DTR/RTS on open and leaving HUPCL set (so
        # closing the port hangs up the line). Only for A/B testing whether
        # modem-line transitions are what knocks the responder node off the
        # inter-node link — see gantry_agent.SerialBridge.__init__.
        self.legacy_modem_lines = legacy_modem_lines

        self._client = None
        self._channel = None
        self._stdin = None                     # kept alive deliberately — see connect()
        self._lock = threading.Lock()          # serializes send()/start_scan() request/ack cycles
        self._write_lock = threading.Lock()    # guards raw channel.send() calls
        self._next_id = 1
        self._stdout_buf = b""

        self._pending: dict = {}                # request id -> queue.Queue, filled by reader thread
        self._pending_lock = threading.Lock()
        self._scan_result_queue: "queue.Queue[dict]" = queue.Queue()
        self._scan_running = False               # plain bool; atomic under the GIL, same
                                                  # pattern as MqttSubscriber._is_connected
        self._reader_thread: Optional[threading.Thread] = None
        self._reader_stop = threading.Event()
        # True only between a successful connect() and the next disconnect().
        # Gates send()/start_scan()'s auto-reconnect so a link that was never
        # opened deliberately is not silently opened for you — see _ensure_link().
        self._connect_requested = False

    # ------------------------------------------------------------------
    # Connection lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> None:
        """Start the agent on the Pi and wait until it is ready.

        Does nothing if already connected. Logs a warning if something else on the Pi is
        using the serial port, since two programs at once can upset the controller.

        Raises:
            ImportError: If paramiko is not installed.
            SnapMotionError: If the agent does not start.
            Exception: Whatever paramiko raises if SSH fails.
        """
        if self.is_connected:
            logger.info("connect() called while already connected to %s — no-op", self.host)
            return
        if self._channel is not None or self._client is not None:
            self.disconnect()

        try:
            import paramiko  # type: ignore[import]
        except ImportError as exc:
            raise ImportError(
                "paramiko is required for PiGantryConnection: pip install paramiko"
            ) from exc

        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        kwargs: dict = {"username": self.ssh_user, "port": self.ssh_port, "timeout": self.timeout}
        if self.ssh_key:
            # paramiko does not tilde-expand key_filename, so "~/.ssh/id_ed25519"
            # was passed through literally and failed with ENOENT.
            kwargs["key_filename"] = os.path.expanduser(self.ssh_key)
        if self.ssh_passphrase:
            kwargs["passphrase"] = self.ssh_passphrase
        try:
            client.connect(self.host, **kwargs)

            sftp = client.open_sftp()
            try:
                sftp.put(str(AGENT_SCRIPT), REMOTE_AGENT_PATH)
            finally:
                sftp.close()

            self._warn_about_stale_port_holders(client)
        except BaseException:
            client.close()
            raise

        safe_flag = "" if self.safe_mode else " --allow-motion"
        modem_flag = " --legacy-modem-lines" if self.legacy_modem_lines else ""
        remote_cmd = (
            f"python3 {REMOTE_AGENT_PATH} "
            f"--port {self.remote_serial_device} --baud {self.remote_baud}"
            f"{safe_flag}{modem_flag}"
        )
        try:
            stdin, stdout, _stderr = client.exec_command(remote_cmd)
            channel = stdout.channel

            self._client = client
            self._channel = channel
            # Keep the stdin file object alive for the connection's lifetime.
            # paramiko's ChannelStdinFile.close() calls channel.shutdown_write(),
            # and BufferedFile.__del__ calls close() — so letting this be
            # garbage collected sends EOF on the agent's stdin, and the agent
            # (whose main loop is `for raw_line in sys.stdin`) shuts down
            # cleanly and exits mid-session. Because paramiko's objects sit in
            # reference cycles, that collection happened on the *cyclic*
            # collector's schedule rather than at a fixed point, so the agent
            # appeared to die at random times — 10ms into one run, 36s into
            # another — and more readily in allocation-heavy processes (a full
            # FlumeLab with MQTT subscribers) than in small scripts. Confirmed
            # 2026-07-31: an explicit gc.collect() right after connect() flips
            # channel.eof_sent False->True and kills the agent every time.
            self._stdin = stdin
            self._stdout_buf = b""
            self._next_id = 1
            self._pending = {}
            self._scan_running = False
            # Drain anything left in the scan result queue from a prior connection
            while True:
                try:
                    self._scan_result_queue.get_nowait()
                except queue.Empty:
                    break

            self._await_ready()

            self._reader_stop.clear()
            self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self._reader_thread.start()
        except BaseException:
            # Close only what this attempt opened; disconnect() also resets
            # the handles so a retry starts clean.
            self.disconnect()
            client.close()  # disconnect() only knows the client once it was assigned
            raise

        self._connect_requested = True
        logger.info("Connected to gantry agent on %s via SSH", self.host)

    def _warn_about_stale_port_holders(self, client) -> None:
        """Log a warning if something on the Pi is using the serial port. Never raises.

        Args:
            client: The open SSH connection.
        """
        try:
            _, out, _ = client.exec_command(
                f"fuser {self.remote_serial_device} 2>/dev/null; "
                "ps -eo pid,args | grep '[l]aguna_gantry_agent' || true"
            )
            holders = out.read().decode().strip()
            if holders:
                logger.warning(
                    "Something already holds %s on %s before we launch the agent:\n%s\n"
                    "Two writers on one controller interleave bytes mid-command and can "
                    "corrupt it. Stop the holder before reconnecting.",
                    self.remote_serial_device, self.host, holders,
                )
        except Exception as exc:  # never block connecting on a diagnostic
            logger.debug("Could not check for stale serial-port holders: %s", exc)

    def _await_ready(self) -> None:
        """Wait for the agent to report that it is ready.

        Raises:
            SnapMotionError: If it does not within `READY_TIMEOUT` seconds.
        """
        deadline = time.monotonic() + READY_TIMEOUT
        while True:
            line = self._read_line(deadline)
            if line is None:
                raise SnapMotionError(0, "Timed out waiting for gantry_agent.py to report ready")
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                logger.debug("[agent stdout, pre-ready] %s", line)
                continue
            if msg.get("ready"):
                return
            logger.debug("[agent] %s", msg)

    def disconnect(self) -> None:
        """Stop the agent and close the SSH connection. This does not stop motion.

        Anyone waiting for an answer gets an error.
        """
        self._connect_requested = False
        self._reader_stop.set()
        channel = self._channel
        client = self._client
        self._channel = None
        self._client = None
        # Release the deliberately-held stdin handle (see connect()). Now
        # the EOF it sends on close is what we actually want — we're
        # telling the agent to shut down anyway, right after the explicit
        # {"op": "close"} below.
        self._stdin = None
        if channel is not None:
            try:
                channel.send((json.dumps({"op": "close"}) + "\n").encode("ascii"))
            except Exception:
                pass
            try:
                channel.close()
            except Exception:
                pass
        if client is not None:
            try:
                client.close()
            except Exception:
                pass
        reader = self._reader_thread
        self._reader_thread = None
        if reader is not None and reader.is_alive():
            reader.join(timeout=2.0)
        # Wake up anything blocked on a pending-request queue — the
        # connection is gone, so no response will ever arrive for them.
        with self._pending_lock:
            pending = list(self._pending.values())
            self._pending.clear()
        for q in pending:
            q.put({"error": "connection closed", "code": 0})
        self._scan_running = False
        logger.info("Disconnected from gantry agent")

    @property
    def is_connected(self) -> bool:
        """True while the agent is running and the connection is open."""
        return (
            self._channel is not None
            and not self._channel.closed
            and not self._channel.exit_status_ready()
        )

    @property
    def is_scan_running(self) -> bool:
        """True while the agent is recording a rangefinder pass."""
        return self._scan_running

    # ------------------------------------------------------------------
    # Background reader — dispatches every incoming line
    # ------------------------------------------------------------------

    def _reader_loop(self) -> None:
        """Pass the agent's messages to whoever is waiting for them.

        Runs in a thread of its own until the connection closes.
        """
        while not self._reader_stop.is_set():
            line = self._read_line(None)
            if line is None:
                break
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                logger.debug("[agent stdout] %s", line)
                continue

            if "scan_done" in msg or "scan_error" in msg:
                self._scan_running = False
                self._scan_result_queue.put(msg)
                continue
            if "pong" in msg or "scan_stop_ack" in msg or "scan_running" in msg:
                logger.debug("[agent] %s", msg)
                continue

            mid = msg.get("id")
            if mid is not None:
                with self._pending_lock:
                    q = self._pending.pop(mid, None)
                if q is not None:
                    q.put(msg)
                    continue

            logger.debug("[agent] discarding unmatched message: %s", msg)

    def _write_line(self, payload: str) -> None:
        """Send one line to the agent.

        Args:
            payload: The line, without its ending.
        """
        with self._write_lock:
            self._channel.send((payload + "\n").encode("ascii"))

    # ------------------------------------------------------------------
    # Command exchange (interactive)
    # ------------------------------------------------------------------

    def send(self, command: str, timeout: Optional[float] = None) -> str:
        """Send a command and wait for the answer.

        A stop is sent at once, even while another command is waiting. Reconnects first if the
        link has dropped, except for a stop.

        Args:
            command: The command, without a line ending.
            timeout: Seconds to wait. None uses the link's default. A stop never waits
                longer than `STOP_TIMEOUT`.

        Returns:
            The value in the answer, or `"0"` if the controller only confirmed.

        Raises:
            SnapMotionError: If the command is refused, a pass is being recorded, the link
                fails, or the controller reports an error or does not answer.
        """
        check_ena_banned(command)     # unconditional — see check_ena_banned
        if is_stop_command(command):
            return self._send_stop(command)
        if self.safe_mode:
            check_safe_mode(command)  # raises before anything is written

        if self._scan_running:
            raise SnapMotionError(0, "Cannot send interactive command: scan in progress")

        with self._lock:
            self._ensure_link()
            msg = self._exchange(command, self.timeout if timeout is None else timeout)

        if "error" in msg:
            raise SnapMotionError(int(msg.get("code", 0)), str(msg["error"]))
        return _parse_response(msg["raw"])

    def _send_stop(self, command: str) -> str:
        """Send a stop without waiting for other commands or reconnecting.

        Args:
            command: The command.

        Returns:
            The value in the answer.

        Raises:
            SnapMotionError: If not connected, or the stop is not confirmed.
        """
        if not self.is_connected:
            raise SnapMotionError(0, f"Cannot send {command!r}: not connected to the gantry agent")
        msg = self._exchange(command, min(self.timeout, STOP_TIMEOUT))
        if "error" in msg:
            raise SnapMotionError(int(msg.get("code", 0)), str(msg["error"]))
        return _parse_response(msg["raw"])

    def _exchange(self, command: str, timeout: float) -> dict:
        """Send a command to the agent and wait for its message.

        Args:
            command: The command.
            timeout: Seconds to wait.

        Returns:
            The agent's message, with either `raw` or `error`.

        Raises:
            SnapMotionError: If it cannot be sent, or no message arrives in time.
        """
        q: "queue.Queue[dict]" = queue.Queue()
        with self._pending_lock:
            request_id = self._next_id
            self._next_id += 1
            self._pending[request_id] = q
        payload = json.dumps({"id": request_id, "cmd": command, "timeout": timeout})
        try:
            self._write_line(payload)
        except Exception as exc:
            with self._pending_lock:
                self._pending.pop(request_id, None)
            raise SnapMotionError(0, f"Failed to send to agent: {exc}") from exc

        try:
            return q.get(timeout=timeout)
        except queue.Empty:
            with self._pending_lock:
                self._pending.pop(request_id, None)
            raise SnapMotionError(
                COMM_TIMEOUT_CODE, f"Timed out waiting for agent response to {command!r}"
            )

    # ------------------------------------------------------------------
    # Scan control
    # ------------------------------------------------------------------

    def start_scan(
        self, axis: str, end_mm: float, feed_rate_mm_s: float,
        al1342_host: str, pdin_port: int, output: str,
        sensor: str = "od2000",
    ) -> dict:
        """Start a rangefinder pass on the Pi, and return once it has begun.

        Warning:
            This moves the gantry. Nothing here checks fences, halts or whether the gantry
            is in use. Use `TopographicProfiler.scan()`.

        Args:
            axis: The axis as the controller names it, such as `"A1"`.
            end_mm: End position, in mm.
            feed_rate_mm_s: Speed, in mm/s.
            al1342_host: IP address of the IO-Link master.
            pdin_port: Port of the IO-Link master that the sensor is on.
            output: CSV file to write on the Pi.
            sensor: `"od2000"` or `"wtt12l_powerprox"`.

        Returns:
            A dict with `start_pos_mm`, `accel_mm_s2` and `decel_mm_s2`.

        Raises:
            SnapMotionError: If a pass is already running, or the agent refuses, as it does
                in `safe_mode`, or does not answer.
        """
        if self._scan_running:
            raise SnapMotionError(0, "Scan already in progress")

        with self._lock:
            self._ensure_link()

            q: "queue.Queue[dict]" = queue.Queue()
            with self._pending_lock:
                request_id = self._next_id
                self._next_id += 1
                self._pending[request_id] = q
            payload = json.dumps({
                "id": request_id, "op": "scan_start",
                "axis": axis, "end_mm": end_mm, "feed_rate_mm_s": feed_rate_mm_s,
                "al1342_host": al1342_host, "pdin_port": pdin_port, "output": output,
                "sensor": sensor,
            })
            try:
                self._write_line(payload)
            except Exception as exc:
                with self._pending_lock:
                    self._pending.pop(request_id, None)
                raise SnapMotionError(0, f"Failed to send scan_start: {exc}") from exc

            try:
                msg = q.get(timeout=self.timeout)
            except queue.Empty:
                with self._pending_lock:
                    self._pending.pop(request_id, None)
                raise SnapMotionError(COMM_TIMEOUT_CODE, "Timed out waiting for scan_start ack")

        if "error" in msg:
            raise SnapMotionError(0, str(msg["error"]))
        self._scan_running = True
        return msg

    def stop_scan(self) -> None:
        """Ask the agent to end the pass, without waiting. What was recorded is kept."""
        self._write_line(json.dumps({"op": "scan_stop"}))

    def wait_for_scan_result(self, timeout: float) -> dict:
        """Wait for the running pass to end.

        Args:
            timeout: Seconds to wait.

        Returns:
            The agent's message. It has `scan_done` if the pass ended normally, or
            `scan_error` if it failed.

        Raises:
            SnapMotionError: If the pass does not end in time. It may still be running.
        """
        try:
            result = self._scan_result_queue.get(timeout=timeout)
        except queue.Empty:
            raise SnapMotionError(COMM_TIMEOUT_CODE, "Timed out waiting for scan result")
        self._scan_running = False
        return result

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _ensure_link(self) -> None:
        """Reconnect if the link has dropped. The caller holds the request lock.

        Only a link that was opened with `connect()` is opened again.

        Raises:
            SnapMotionError: If `connect()` was never called, or reconnecting fails.
        """
        if self.is_connected:
            return
        if not self._connect_requested:
            raise SnapMotionError(
                0, "Not connected — call connect() first (lab.connect_all() or gantry.connect())"
            )
        if not self.reconnect_on_failure:
            raise SnapMotionError(0, "Not connected")
        self._reconnect()

    def _reconnect(self) -> None:
        """Connect again, waiting longer after each failed attempt.

        Raises:
            SnapMotionError: If every attempt fails.
        """
        for attempt in range(1, self.max_reconnect_attempts + 1):
            try:
                self.disconnect()
                self.connect()
                return
            except Exception as exc:
                logger.warning(
                    "Reconnect attempt %d/%d failed: %s", attempt, self.max_reconnect_attempts, exc
                )
                time.sleep(min(2**attempt, 10))
        raise SnapMotionError(
            0, f"Failed to reconnect to {self.host} after {self.max_reconnect_attempts} attempts"
        )

    def _read_line(self, deadline: Optional[float]) -> Optional[str]:
        """Read one line from the agent. Its error output goes to the log.

        Args:
            deadline: Time to give up, on the `time.monotonic()` clock. None waits forever.

        Returns:
            The line, or None if the time is up or the agent has exited.
        """
        while b"\n" not in self._stdout_buf:
            if deadline is not None and time.monotonic() > deadline:
                return None
            channel = self._channel
            if channel is None:
                return None
            if channel.recv_stderr_ready():
                chunk = channel.recv_stderr(4096)
                for line in chunk.decode("utf-8", errors="replace").splitlines():
                    if line.strip():
                        logger.info("[gantry_agent] %s", line)
            if channel.recv_ready():
                self._stdout_buf += channel.recv(4096)
            elif channel.exit_status_ready():
                return None
            else:
                time.sleep(0.01)
        line, self._stdout_buf = self._stdout_buf.split(b"\n", 1)
        return line.decode("utf-8", errors="replace").strip()
