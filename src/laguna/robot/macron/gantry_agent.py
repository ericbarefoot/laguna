#!/usr/bin/env python3
"""Program on the Raspberry Pi that talks to the gantry controller.

`PiGantryConnection` copies this file to the Pi and starts it over SSH. It is the only
program that uses the serial port. It needs nothing but Python and pyserial, and it
must not import `laguna`. That is why some functions exist both here and elsewhere in
the package. Keep them identical.

It reads one JSON message per line from standard input and answers on standard output.
Standard error carries log messages for people.

Messages it accepts::

    {"id": 1, "cmd": "A1 ACP", "timeout": 5.0}
    {"id": 2, "op": "scan_start", "axis": "A1", "end_mm": 500.0,
     "feed_rate_mm_s": 5.0, "al1342_host": "192.168.1.251", "pdin_port": 2,
     "output": "/tmp/profile.csv", "sensor": "od2000"}
    {"op": "scan_stop"}
    {"op": "scan_status"}
    {"op": "ping"}
    {"op": "close"}

Messages it sends::

    {"ready": true}
    {"id": 1, "raw": "0 12.000 >"}
    {"id": 1, "error": "...", "code": 600}
    {"id": 2, "scan_started": true, "start_pos_mm": 0.0, "accel_mm_s2": 50.0,
     "decel_mm_s2": 50.0}
    {"id": 2, "scan_done": true, "csv_path": "...", "meta_path": "...",
     "actual_start_mm": 0.0, "actual_end_mm": 500.0, "samples": 38000,
     "achieved_rate_hz": 380.0}
    {"id": 2, "scan_error": "..."}
    {"scan_stop_ack": true}
    {"scan_running": false}
    {"pong": true}

`scan_done` and `scan_error` arrive whenever the pass ends, between other answers.

Without `--allow-motion`, only reads and stops reach the controller. `ENA` never does.
Commands are sent one at a time, because overlapping commands have made the controller
hang until it was power-cycled.

Warning:
    Passes convert with a fixed 15 mm per controller unit (`MM_PER_ACP_UNIT`) and
    ignore the configured scale and offset of the axis.
"""

import argparse
import csv
import datetime
import http.client
import json
import queue
import re
import sys
import threading
import time
from pathlib import Path

try:
    import serial
except ImportError:
    print(json.dumps({"error": "pyserial not available on this host — pip install pyserial"}))
    sys.exit(1)


# Real mm per raw controller (ACP) unit on the linear (X/Y/Z) axes —
# confirmed on hardware 2026-07-28, see archive/docs-pre-rework:docs/archive/GANTRY_UNIT_CALIBRATION.md.
# This is the ONE place scan math converts between the two: incoming
# end_mm/feed_rate_mm_s (real mm, from the scan_start request) are divided
# by this to get the raw ACP values the BMT/SPD hardware commands need;
# start_pos_mm/accel_mm_s2/decel_mm_s2/actual_end_mm (read from the
# controller as raw ACP/ACL/DCL) are multiplied by this before being used
# in dead-reckoning math or reported back — so scan_done/scan_started
# results and the CSV's pos_mm column are real mm end-to-end. If the
# Snap2Motion/DSM project's axis scale is fixed at the source, flip this to
# 1.0 — nothing else in this file needs to change. Kept as a plain
# module-level literal (not imported from laguna.config) for the same
# standalone-deployment reason SAFE_COMMANDS is duplicated rather than
# imported — see module docstring.
MM_PER_ACP_UNIT = 15.0

# Kept in sync by hand with pi_bridge.py's SAFE_COMMANDS — see module
# docstring for why this can't just be a shared import.
SAFE_COMMANDS = {
    "WHT": 0, "UHD": 0, "UTP": 1,
    "INB": 1, "ISI": 1, "ALI": 1,
    "ACP": 0, "ENP": 0, "COP": 0, "DEP": 0,
    "SPD": 0, "ACL": 0, "DCL": 0, "NLT": 0, "PLT": 0,
    "MTR": 0, "MIF": 0,   # ENA deliberately absent — see _ENA_RE below
    "CAB": 0, "CAP": 0, "CAT": 0, "PFP": 0, "PFV": 0,
}

_PREFIX_RE = re.compile(r"^[AC]\d+$")

# Refused unconditionally, independent of safe_mode and of the PC-side
# check — same defense-in-depth reasoning as SAFE_COMMANDS being duplicated
# here. Sending ENA to a responder-node axis (A5/Z, A6/Theta) crashes this
# controller: the node stops answering entirely and must be reflashed.
# Confirmed on hardware 2026-08-02, reproduced from a bare tio terminal
# with no laguna code involved, using a bare ENA read with no argument.
_ENA_RE = re.compile(r"(?:^|\s)ENA(?:\s|$)", re.IGNORECASE)
_TOKEN_SPLIT = re.compile(r"[,\s]+")

DEFAULT_LOG_PATH = Path(__file__).parent / "gantry_agent.log"

_stdout_lock = threading.Lock()


def _log(msg: str) -> None:
    """Write a message with the time to standard error.

    Args:
        msg: The message.
    """
    ts = time.strftime("%H:%M:%S", time.localtime()) + f".{int(time.time() % 1 * 1000):03d}"
    print(f"[agent {ts}] {msg}", file=sys.stderr, flush=True)


def _emit(obj: dict) -> None:
    """Send one message to the computer. Safe to call from any thread.

    Args:
        obj: The message.
    """
    with _stdout_lock:
        print(json.dumps(obj), flush=True)


def _audit(log_path: Path, entry: dict) -> None:
    """Append an entry with the time to the log file. A failure is only logged.

    Args:
        log_path: The file.
        entry: The entry.
    """
    entry = dict(entry, ts=time.time())
    try:
        with open(log_path, "a") as f:
            f.write(json.dumps(entry) + "\n")
    except OSError as exc:
        _log(f"WARNING: could not write audit log: {exc}")


def parse_command(cmd: str):
    """Split a command into its name and number of arguments.

    Args:
        cmd: The command, such as `"A1 SPD 20"`.

    Returns:
        parts (tuple): The name in upper case, and the number of arguments.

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


def check_ena_banned(cmd: str) -> None:
    """Refuse the `ENA` command, which crashes the controller. Applies in every mode.

    Args:
        cmd: The command.

    Raises:
        PermissionError: If the command contains `ENA`.
    """
    if _ENA_RE.search(cmd):
        raise PermissionError(
            f"command {cmd!r} refused: ENA crashes this controller's responder "
            "node (confirmed on hardware 2026-08-02, reproducible from a bare "
            "serial terminal). The axes are enabled at power-up by the "
            "controller's own DSM program — nothing needs this command."
        )


# Kept in sync by hand with pi_bridge.py's STOP_MNEMONICS / is_stop_command —
# see that module for why stop-class commands pass the safe_mode gate.
STOP_MNEMONICS = frozenset({"BST", "ABT", "STP"})


def is_stop_command(cmd: str) -> bool:
    """Return True if a command can only stop motion or apply a brake.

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
        return arg_count == 2 and cmd.split()[-1] == "0"
    return False


def check_safe_mode(cmd: str) -> None:
    """Refuse a command that is not allowed in `safe_mode`.

    Args:
        cmd: The command.

    Raises:
        PermissionError: If it is neither a listed read nor a stop.
        ValueError: If the command is empty or consists only of an axis.
    """
    if is_stop_command(cmd):
        return
    mnemonic, arg_count = parse_command(cmd)
    max_args = SAFE_COMMANDS.get(mnemonic)
    if max_args is None or arg_count > max_args:
        raise PermissionError(
            f"command {cmd!r} blocked by agent-side safe_mode "
            f"(mnemonic={mnemonic!r}, {arg_count} args)"
        )


def _parse_blc_response(raw: str) -> str:
    """Extract the value from the controller's answer.

    Args:
        raw: The text received.

    Returns:
        The first value after the status, or `"0"` if there is none.

    Raises:
        ValueError: If the controller reports an error or the answer makes no sense.
    """
    payload = raw.split(">", 1)[0]
    lines = [line for line in re.split(r"[\r\n]+", payload) if line.strip()]
    if not lines:
        raise ValueError(f"Empty response: {raw!r}")
    last = lines[-1]
    tokens = [t for t in _TOKEN_SPLIT.split(last.strip()) if t]
    if not tokens:
        raise ValueError(f"Empty response: {raw!r}")
    if tokens[0] == "0":
        return tokens[1] if len(tokens) > 1 else "0"
    raise ValueError(f"BLC error response: {raw!r}")


# ---------------------------------------------------------------------------
# OD2000 / WTT12L PowerProx / AL1342 helpers — ported verbatim from the
# retired scan_runner.py (OD2000 decode), plus the WTT12L PowerProx
# analog-via-DP4200 decode added once the WTT12L's own native IO-Link
# process data was found not to validate on this AL1342 — see
# archive/docs-pre-rework:docs/WTT12L_POWERPROX_SETUP.md and laguna.rangefinder's
# decode_dp4200_wtt12l_analog_pdin(), which this mirrors (duplicated here,
# not imported, per this file's standalone-deployment constraint above).
# ---------------------------------------------------------------------------


def _decode_pdin(hex_str: str, pdin_port: int) -> dict:
    """Decode a reading of the OD2000.

    Bytes 0 to 3 are the distance in nm, signed and with the highest byte first. Byte 4 is
    a scale that is not applied. Bits 0 and 1 of byte 5 are the switching outputs.

    Args:
        hex_str: The reading, as hexadecimal text.
        pdin_port: Not used.

    Returns:
        A dict with `distance_nm`, `distance_mm`, `scale`, `q1` and `q2`.
    """
    raw = bytes.fromhex(hex_str)
    distance_nm = int.from_bytes(raw[0:4], "big", signed=True)
    return {
        "distance_nm": distance_nm,
        "distance_mm": distance_nm / 1_000_000,
        "scale": raw[4],
        "q1": bool(raw[5] & 0x01),
        "q2": bool(raw[5] & 0x02),
    }


def _decode_dp4200_wtt12l_pdin(hex_str: str, pdin_port: int) -> dict:
    """Decode a reading of the WTT12L's analog output, taken by a DP4200.

    Bytes 0 and 1 are the current in µA. The distance assumes that 4 to 20 mA stands for
    100 to 1400 mm, which is the sensor's factory setting. Calibrate against `current_ma` for
    real measurements.

    Args:
        hex_str: The reading, as hexadecimal text.
        pdin_port: Not used.

    Returns:
        A dict with `current_ma` and `distance_mm`.
    """
    raw = bytes.fromhex(hex_str)
    channel1_raw = int.from_bytes(raw[0:2], "big", signed=False)
    current_ma = channel1_raw / 1000.0
    near_mm, far_mm = 100.0, 1400.0
    distance_mm = near_mm + (current_ma - 4.0) / 16.0 * (far_mm - near_mm)
    return {
        "current_ma": current_ma,
        "distance_mm": distance_mm,
    }


# sensor name -> decode function, used by scan_start dispatch and
# _poll_pdin_loop's decode_fn parameter. "od2000" stays the default
# everywhere for backward compatibility with clients that don't send a
# "sensor" field at all.
SENSOR_DECODERS = {
    "od2000": _decode_pdin,
    "wtt12l_powerprox": _decode_dp4200_wtt12l_pdin,
}


def _extract_pdin_hex_from_getdata(resp: dict) -> str:
    """Return the reading from the IO-Link master's answer.

    Args:
        resp: The answer.
    """
    return resp["data"]["value"]


def _set_laser(al1342_host: str, pdin_port: int, on: bool) -> bool:
    """Switch the OD2000's laser on or off. Failures are only logged.

    Args:
        al1342_host: IP address of the IO-Link master.
        pdin_port: Port that the sensor is on.
        on: True to switch it on. The sensor's own setting is inverted: 0 is on.

    Returns:
        True if the sensor confirmed.
    """
    conn = http.client.HTTPConnection(al1342_host, 80, timeout=5)
    payload = json.dumps({
        "code": "request", "cid": -1,
        "adr": f"/iolinkmaster/port[{pdin_port}]/iolinkdevice/iolwriteacyclic",
        "data": {"index": 97, "subindex": 0, "value": "00" if on else "01"},
    })
    headers = {"Content-Type": "application/json"}
    try:
        conn.request("POST", "/", body=payload, headers=headers)
        resp = conn.getresponse()
        data = json.loads(resp.read())
        ok = data.get("code") == 200
        if not ok:
            _log(f"Laser {'on' if on else 'off'} write returned code {data.get('code')}")
        return ok
    except Exception as exc:
        _log(f"Failed to turn laser {'on' if on else 'off'}: {exc}")
        return False
    finally:
        try:
            conn.close()
        except Exception:
            pass


def _poll_pdin_loop(al1342_host: str, pdin_path: str, out_queue: "queue.Queue[dict]",
                     stop_event: threading.Event, pdin_port: int,
                     decode_fn=_decode_pdin) -> None:
    """Read the sensor as fast as possible until told to stop.

    One HTTP connection is kept open, because opening one per reading is much slower. After
    an error this waits a moment, connects again and goes on.

    Args:
        al1342_host: IP address of the IO-Link master.
        pdin_path: Address of the reading within the master.
        out_queue: Receives each decoded reading, with its `wall_time`.
        stop_event: Set to stop.
        pdin_port: Port that the sensor is on.
        decode_fn: Decodes a reading.
    """
    payload = json.dumps({"code": "request", "cid": -1, "adr": pdin_path})
    headers = {"Content-Type": "application/json"}
    conn = http.client.HTTPConnection(al1342_host, 80, timeout=2)
    error_count = 0
    consecutive_errors = 0
    while not stop_event.is_set():
        try:
            conn.request("POST", "/", body=payload, headers=headers)
            resp = conn.getresponse()
            data = json.loads(resp.read())
            consecutive_errors = 0
            hex_str = _extract_pdin_hex_from_getdata(data)
            if hex_str:
                wall_time = time.time()
                decoded = decode_fn(hex_str, pdin_port)
                decoded["wall_time"] = wall_time
                out_queue.put(decoded)
        except Exception as exc:
            error_count += 1
            consecutive_errors += 1
            _log(f"PDIN poll error (#{error_count}): {exc}")
            try:
                conn.close()
            except Exception:
                pass
            # Back off before reconnecting: an unreachable AL1342 refuses
            # instantly, and retrying with no delay pins a CPU core (and
            # floods the log) for as long as the outage lasts. Capped low,
            # since every interval spent here is samples not collected.
            stop_event.wait(min(0.05 * consecutive_errors, 1.0))
            conn = http.client.HTTPConnection(al1342_host, 80, timeout=2)
    try:
        conn.close()
    except Exception:
        pass
    if error_count:
        _log(f"PDIN poll loop finished with {error_count} transient errors")


# ---------------------------------------------------------------------------
# Serial port ownership
# ---------------------------------------------------------------------------


def _disable_hangup_on_close(ser) -> bool:
    """Keep the serial port's DTR line from dropping when the port is closed.

    A change on that line can reset the device at the other end. Never raises.

    Args:
        ser: The open port.

    Returns:
        True if it worked.
    """
    try:
        import termios
    except ImportError:  # non-POSIX; nothing to do
        _log("HUPCL: termios unavailable on this platform — leaving as-is")
        return False
    try:
        fd = ser.fileno()
        attrs = termios.tcgetattr(fd)
        attrs[2] &= ~termios.HUPCL  # index 2 is c_cflag
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return True
    except Exception as exc:
        _log(f"HUPCL: could not clear hangup-on-close ({exc}) — closing may drop DTR")
        return False


class SerialBridge:
    """The serial port to the controller, used by one command at a time.

    The port is locked against other programs that lock it too, which includes another
    agent but not every terminal program.
    """

    def __init__(self, port: str, baud: int, timeout: float = 5.0,
                 assert_modem_lines: bool = False):
        """Open the port.

        DTR and RTS are kept low by default, in case a change on them disturbs the controller.

        Args:
            port: Serial device.
            baud: Speed.
            timeout: Seconds to wait for a byte.
            assert_modem_lines: Raise DTR and RTS, and let them drop on closing.

        Raises:
            serial.SerialException: If the port cannot be opened or is in use.
        """
        # --- exclusive access -------------------------------------------
        # exclusive=True is load-bearing, not hygiene. Linux does not lock tty
        # devices by default, so without it a second agent opens the same port
        # happily and both write to the controller. Their bytes interleave
        # mid-command, so the PLC's ASCII interpreter sees spliced garbage like
        # "A5 ACC1 INI 1 2 5" — and this interpreter is already known to have
        # at least one input it handles by corrupting the responder's program.
        # Failing loudly on the second open is enormously preferable.
        #
        # Scope, precisely: pyserial implements this as
        # fcntl.flock(LOCK_EX|LOCK_NB), which is *advisory* — it conflicts only
        # with other flock holders. It therefore protects against a second
        # gantry_agent.py, but NOT against a process that opens the device
        # without taking a lock (the retired serial_bridge.py did exactly
        # that, which is why retiring it was the actual fix — see
        # archive/docs-pre-rework:docs/MACRON_GANTRY.md, "Retired: serial_bridge.py").
        #
        # --- modem control lines (DTR/RTS) ------------------------------
        # Configure the port BEFORE opening rather than using
        # serial.Serial(port, ...), whose constructor opens immediately and
        # asserts DTR and RTS on the way (serialposix.Serial.open() calls
        # _update_dtr_state()/_update_rts_state()). Setting .dtr/.rts False
        # first records the desired state, so open() drives them low instead.
        #
        # Why this matters here: error 70 from this controller is a ~575 ms
        # TIMEOUT of the commander waiting on the responder node, not an axis
        # fault (measured 2026-08-02: successes 31-79 ms, error 33 ~32 ms,
        # error 70 574-591 ms across 24 samples — see
        # sandbox/evidence/2026-08-02_error70-is-a-timeout.md). The responder
        # has repeatedly gone unreachable "only when the Python interface
        # connects, never from a bare serial terminal" — an observation no
        # command-level hypothesis has explained. A DTR/RTS transition on
        # open/close is a mechanism that fits it exactly, and is the classic
        # cause of a device resetting when a program opens or closes its port.
        #
        # Honest limitation: the kernel raises the modem lines when a tty is
        # opened, before userspace gets control, so this cannot eliminate the
        # open-time transition entirely — it controls the state we settle
        # into, and (via HUPCL below) the drop on close, which is the half
        # that actually hangs up the line.
        #
        # assert_modem_lines=True restores the old behaviour for A/B testing
        # (agent flag --legacy-modem-lines). Default is the safe path.
        self._ser = serial.Serial()
        self._ser.port = port
        self._ser.baudrate = baud
        self._ser.bytesize = 8
        self._ser.parity = "N"
        self._ser.stopbits = 1
        self._ser.timeout = timeout
        self._ser.exclusive = True
        if not assert_modem_lines:
            self._ser.dtr = False
            self._ser.rts = False
        self._ser.open()
        if not assert_modem_lines:
            _disable_hangup_on_close(self._ser)
        self._ser.reset_input_buffer()
        self._lock = threading.Lock()

    def close(self) -> None:
        """Close the port."""
        if self._ser.is_open:
            self._ser.close()

    def send(self, cmd: str, timeout: float) -> str:
        """Send a command and wait for the whole answer.

        Args:
            cmd: The command, without a line ending.
            timeout: Seconds to wait.

        Returns:
            The answer as received, up to and including `>`.

        Raises:
            TimeoutError: If the answer does not end in time.
        """
        with self._lock:
            self._ser.timeout = timeout
            self._ser.reset_input_buffer()
            self._ser.write((cmd + "\r").encode("ascii"))
            buf = b""
            deadline = time.monotonic() + timeout
            while b">" not in buf:
                if time.monotonic() > deadline:
                    raise TimeoutError(f"no '>' terminator within {timeout:.1f}s")
                chunk = self._ser.read(1)
                if not chunk:
                    raise TimeoutError(f"no '>' terminator within {timeout:.1f}s")
                buf += chunk
            return buf.decode("ascii", errors="replace")


# ---------------------------------------------------------------------------
# Scan lifecycle — one scan at a time, tracked here
# ---------------------------------------------------------------------------


class ScanState:
    """Keeps track of the running pass, of which there can be only one."""

    def __init__(self):
        """Start with no pass running."""
        self._lock = threading.Lock()
        self._thread: "threading.Thread | None" = None
        self._stop_event: "threading.Event | None" = None

    def is_running(self) -> bool:
        """Return True if a pass is running."""
        with self._lock:
            return self._thread is not None and self._thread.is_alive()

    def start(self, target, args, kwargs=None) -> bool:
        """Run a pass in a thread, unless one is running.

        Args:
            target (Callable): Function that carries out the pass. Its last positional
                argument is an event that is set when it should stop.
            args (tuple): Its other positional arguments.
            kwargs (dict): Its keyword arguments.

        Returns:
            True if the pass was started.
        """
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return False
            self._stop_event = threading.Event()
            self._thread = threading.Thread(
                target=target, args=args + (self._stop_event,), kwargs=kwargs or {}, daemon=True
            )
            self._thread.start()
            return True

    def request_stop(self) -> None:
        """Ask the running pass to end, without waiting. Does nothing if there is none."""
        with self._lock:
            if self._stop_event is not None:
                self._stop_event.set()


def _run_scan(bridge: SerialBridge, request_id, axis: str, end_mm: float, feed_rate_mm_s: float,
              al1342_host: str, pdin_port: int, output: str,
              start_pos_mm: float, accel_mm_s2: float, decel_mm_s2: float,
              log_path: Path, stop_event: threading.Event, *, sensor: str = "od2000") -> None:
    """Record one pass: laser on, move, read, laser off, write the files.

    The laser is switched only for the OD2000. If anything fails after the move has begun,
    the axis is stopped and the samples so far are still written. The result is sent as a
    `scan_done` or `scan_error` message.

    Args:
        bridge: The serial port.
        request_id: ID of the request, repeated in the result.
        axis: The axis as the controller names it, such as `"A1"`.
        end_mm: End position, in mm.
        feed_rate_mm_s: Speed, in mm/s.
        al1342_host: IP address of the IO-Link master.
        pdin_port: Port that the sensor is on.
        output: CSV file to write.
        start_pos_mm: Position at the start, in mm.
        accel_mm_s2: The axis's acceleration, in mm/s².
        decel_mm_s2: The axis's deceleration, in mm/s².
        log_path: The log file.
        stop_event: Set to end the pass early.
        sensor: Key of `SENSOR_DECODERS`.
    """
    ax = axis
    laser_was_turned_on = False
    t_move_start = t_move_done = None
    records = []
    pdin_samples: "queue.Queue[dict]" = queue.Queue()
    poll_stop = threading.Event()
    poll_thread = None
    actual_end_mm = None
    error = None

    try:
        # KeyError on an unknown sensor is caught by the except below and
        # reported as a scan_error, same as any other setup failure here.
        decode_fn = SENSOR_DECODERS[sensor]
        control_laser = sensor == "od2000"

        if control_laser:
            _set_laser(al1342_host, pdin_port, on=True)
            laser_was_turned_on = True
        else:
            _log(f"sensor={sensor!r} — skipping laser control (not available via this path)")

        pdin_path = f"/iolinkmaster/port[{pdin_port}]/iolinkdevice/pdin/getdata"
        poll_thread = threading.Thread(
            target=_poll_pdin_loop,
            args=(al1342_host, pdin_path, pdin_samples, poll_stop, pdin_port, decode_fn),
            daemon=True,
        )

        feed_rate_raw = feed_rate_mm_s / MM_PER_ACP_UNIT
        end_raw = end_mm / MM_PER_ACP_UNIT
        bridge.send(f"{ax} SPD {feed_rate_raw}", timeout=5.0)
        poll_thread.start()
        t_move_start = time.time()
        bridge.send(f"{ax} BMT {end_raw}", timeout=5.0)
        _log(f"Scan move started: {ax} -> {end_mm} mm at {feed_rate_mm_s} mm/s "
             f"(raw: {end_raw:.3f} @ {feed_rate_raw:.3f})")

        while True:
            if stop_event.is_set():
                _log("Scan stop requested — sending BST")
                bridge.send(f"{ax} BST", timeout=5.0)
                break
            mif_raw = bridge.send(f"{ax} MIF", timeout=2.0)
            mif_value = _parse_blc_response(mif_raw)
            # Compare as float, not string — the BLC returns "1.000"/"0.000"
            # for MIF, not bare "1"/"0". A string comparison silently never
            # matches, so this loop would spin forever even after the move
            # physically finishes. Confirmed on hardware 2026-07-28 (same
            # bug independently hit and fixed in ad-hoc test scripts earlier
            # the same day, but not backported here until a real scan hung).
            if float(mif_value) == 1.0:
                break
            time.sleep(0.1)

        t_move_done = time.time()
        actual_end_raw = bridge.send(f"{ax} ACP", timeout=5.0)
        actual_end_mm = float(_parse_blc_response(actual_end_raw)) * MM_PER_ACP_UNIT

    except Exception as exc:
        error = str(exc)
        _log(f"SCAN ERROR: {exc}")
        if t_move_start is not None:
            try:
                bridge.send(f"{ax} BST", timeout=5.0)
                _log("Scan aborted mid-move — sent BST")
            except Exception as stop_exc:
                _log(f"SCAN ERROR: could not send BST after failure: {stop_exc}")
            t_move_done = time.time()
    finally:
        poll_stop.set()
        if poll_thread is not None and poll_thread.is_alive():
            poll_thread.join(timeout=2.0)
        if laser_was_turned_on:
            _set_laser(al1342_host, pdin_port, on=False)

    while True:
        try:
            records.append(pdin_samples.get_nowait())
        except queue.Empty:
            break

    if error is not None and (t_move_start is None or not records):
        _audit(log_path, {"id": request_id, "scan_error": error})
        _emit({"scan_error": error, "id": request_id})
        return

    try:
        sidecar_path, achieved_rate = _write_scan_output(
            output, records, ax, end_mm, feed_rate_mm_s, start_pos_mm, actual_end_mm,
            accel_mm_s2, decel_mm_s2, t_move_start, t_move_done, al1342_host, pdin_port,
            sensor, error,
        )
    except Exception as exc:
        _log(f"SCAN ERROR: failed to write CSV: {exc}")
        message = f"failed to write CSV: {exc}" if error is None else f"{error}; and failed to write CSV: {exc}"
        _emit({"scan_error": message, "id": request_id})
        return

    if error is not None:
        _audit(log_path, {"id": request_id, "scan_error": error, "csv_path": output,
                          "samples": len(records), "partial": True})
        _emit({"scan_error": error, "id": request_id, "csv_path": output,
               "meta_path": sidecar_path, "samples": len(records), "partial": True})
        return

    _audit(log_path, {"id": request_id, "scan_done": True, "csv_path": output, "samples": len(records)})
    _emit({
        "scan_done": True,
        "id": request_id,
        "csv_path": output,
        "meta_path": sidecar_path,
        "actual_start_mm": start_pos_mm,
        "actual_end_mm": actual_end_mm,
        "samples": len(records),
        "achieved_rate_hz": achieved_rate,
    })


def _dead_reckoned_pos_mm(t, start_pos_mm, end_mm, feed_rate_mm_s, accel_mm_s2, t_move_start):
    """Calculate where the axis was at a given time.

    Assumes constant acceleration up to the commanded speed, then constant speed. Slowing
    down at the end is not included, so positions there are too far along. Those samples are
    marked `in_ramp`.

    Args:
        t: The time, as a Unix time.
        start_pos_mm: Position at the start, in mm.
        end_mm: Target, in mm. Only gives the direction.
        feed_rate_mm_s: Speed, in mm/s.
        accel_mm_s2: Acceleration, in mm/s². 0 means immediate full speed.
        t_move_start: Unix time at which the move was commanded.

    Returns:
        The position, in mm.
    """
    sign = 1.0 if end_mm >= start_pos_mm else -1.0
    ramp_t = feed_rate_mm_s / accel_mm_s2 if accel_mm_s2 > 0 else 0.0
    if ramp_t > 0 and t < t_move_start + ramp_t:
        tau = max(0.0, t - t_move_start)
        return start_pos_mm + sign * 0.5 * accel_mm_s2 * tau * tau
    ramp_dist = 0.5 * feed_rate_mm_s * ramp_t
    return start_pos_mm + sign * (ramp_dist + feed_rate_mm_s * (t - (t_move_start + ramp_t)))


def _write_scan_output(output, records, ax, end_mm, feed_rate_mm_s, start_pos_mm, actual_end_mm,
                       accel_mm_s2, decel_mm_s2, t_move_start, t_move_done, al1342_host,
                       pdin_port, sensor, error):
    """Write the samples to a CSV file, and the facts about the pass to a JSON file.

    Columns that the sensor does not provide are left empty.

    Args:
        output: The CSV file. The JSON file has the same name, ending in `_meta.json`.
        records: The readings.
        ax: The axis as the controller names it.
        end_mm: Commanded end position, in mm.
        feed_rate_mm_s: Speed, in mm/s.
        start_pos_mm: Position at the start, in mm.
        actual_end_mm: Position read at the end, in mm, or None.
        accel_mm_s2: Acceleration, in mm/s².
        decel_mm_s2: Deceleration, in mm/s².
        t_move_start: Unix time at which the move began.
        t_move_done: Unix time at which the move ended.
        al1342_host: IP address of the IO-Link master.
        pdin_port: Port that the sensor is on.
        sensor: Name of the sensor.
        error: What went wrong, or None. Marks the data as partial.

    Returns:
        The name of the JSON file, and the number of samples per second.
    """
    ramp_t_accel = feed_rate_mm_s / accel_mm_s2 if accel_mm_s2 > 0 else 0.0
    ramp_t_decel = feed_rate_mm_s / decel_mm_s2 if decel_mm_s2 > 0 else 0.0
    t_slew_start = t_move_start + ramp_t_accel
    t_slew_end = t_move_done - ramp_t_decel

    csv_rows = []
    for rec in records:
        t = rec["wall_time"]
        in_ramp = not (t_slew_start <= t <= t_slew_end)
        pos_mm = _dead_reckoned_pos_mm(
            t, start_pos_mm, end_mm, feed_rate_mm_s, accel_mm_s2, t_move_start
        )
        wall_iso = (
            datetime.datetime.fromtimestamp(t, tz=datetime.timezone.utc)
            .isoformat()
            .replace("+00:00", "Z")
        )
        csv_rows.append({
            "wall_time_unix": t,
            "wall_time_iso": wall_iso,
            "pos_mm": pos_mm,
            "distance_nm": rec.get("distance_nm"),
            "distance_mm": rec["distance_mm"],
            "q1": (int(rec["q1"]) if "q1" in rec else None),
            "q2": (int(rec["q2"]) if "q2" in rec else None),
            "in_ramp": int(in_ramp),
            "current_ma": rec.get("current_ma"),
        })
    csv_rows.sort(key=lambda r: r["wall_time_unix"])

    # distance_nm/q1/q2 are OD2000-only, current_ma is wtt12l_powerprox-only
    # (see SENSOR_DECODERS) — whichever the current sensor doesn't produce
    # is written as an empty CSV field rather than a missing column, so a
    # single fixed schema works for both.
    fieldnames = ["wall_time_unix", "wall_time_iso", "pos_mm",
                  "distance_nm", "distance_mm", "q1", "q2", "in_ramp", "current_ma"]
    with open(output, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(csv_rows)

    sidecar_path = output.replace(".csv", "_meta.json")
    duration_s = t_move_done - t_move_start
    achieved_rate = len(records) / duration_s if duration_s > 0 else 0.0
    metadata = {
        "axis": ax,
        "end_mm": end_mm,
        "feed_rate_mm_s": feed_rate_mm_s,
        "actual_start_mm": start_pos_mm,
        "actual_end_mm": actual_end_mm,
        "accel_mm_s2": accel_mm_s2,
        "decel_mm_s2": decel_mm_s2,
        "ramp_t_accel_s": ramp_t_accel,
        "ramp_t_decel_s": ramp_t_decel,
        "t_move_start": t_move_start,
        "t_move_done": t_move_done,
        "duration_s": duration_s,
        "samples": len(records),
        "achieved_rate_hz": achieved_rate,
        "al1342_host": al1342_host,
        "pdin_port": pdin_port,
        "sensor": sensor,
    }
    if error is not None:
        # pos_mm past the failure point is dead-reckoned from a move that
        # was cut short — treat it as unreliable.
        metadata["partial"] = True
        metadata["error"] = error
    try:
        with open(sidecar_path, "w") as f:
            json.dump(metadata, f, indent=2)
    except Exception as exc:
        _log(f"Failed to write metadata sidecar: {exc}")
    return sidecar_path, achieved_rate


def main() -> None:
    """Open the serial port and answer messages until told to close."""
    parser = argparse.ArgumentParser(description="Persistent Snap2Motion serial bridge agent")
    parser.add_argument("--port", required=True, help="Serial device path")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument(
        "--allow-motion", action="store_true",
        help="Disable the agent-side safe-mode gate. Stage 3 only — after the "
             "no-motion restriction has been explicitly lifted. Also required "
             "for scan_start, which moves the gantry.",
    )
    parser.add_argument(
        "--legacy-modem-lines", action="store_true",
        help="Assert DTR/RTS on open and leave HUPCL set, as this agent did "
             "before 2026-08-02. The default (off) drives DTR/RTS low and "
             "clears HUPCL so closing the port does not hang up the line. "
             "Only for A/B testing whether modem-line transitions are what "
             "knocks the responder node off the inter-node link — see "
             "SerialBridge.__init__.",
    )
    parser.add_argument("--log", default=str(DEFAULT_LOG_PATH))
    args = parser.parse_args()

    log_path = Path(args.log)
    safe_mode = not args.allow_motion
    if not safe_mode:
        _log("WARNING: started with --allow-motion — agent-side safe-mode gate is DISABLED")

    if args.legacy_modem_lines:
        _log("WARNING: --legacy-modem-lines — DTR/RTS will be asserted on open "
             "and HUPCL left set, so closing the port hangs up the line")
    _log(f"Opening serial port {args.port} at {args.baud} baud "
         f"(modem lines: {'legacy/asserted' if args.legacy_modem_lines else 'held low, no hangup on close'})...")
    try:
        bridge = SerialBridge(args.port, args.baud,
                              assert_modem_lines=args.legacy_modem_lines)
    except Exception as exc:
        # The overwhelmingly common cause is another process already holding
        # the port — a stale agent orphaned by an interrupted session, or a
        # tio terminal left open. Say so, and say how to find it: the
        # alternative is two writers splicing bytes into the controller
        # (see SerialBridge.__init__).
        _log(f"FAILED to open serial port: {exc}")
        _log(
            "If this is a lock/busy error, another process already owns the "
            "port. Find it with:  fuser <device>  or  ps -eo pid,cmd | grep "
            "'[g]antry_agent'  — and stop it before reconnecting. Never run "
            "two writers against the same controller."
        )
        _emit({"error": f"failed to open serial port: {exc}"})
        sys.exit(1)
    _log("Serial port open.")

    scan_state = ScanState()

    _emit({"ready": True})

    for raw_line in sys.stdin:
        raw_line = raw_line.strip()
        if not raw_line:
            continue
        try:
            msg = json.loads(raw_line)
        except json.JSONDecodeError as exc:
            _log(f"Ignoring unparseable stdin line: {raw_line!r} ({exc})")
            continue

        op = msg.get("op")

        if op == "close":
            _log("Received close request — shutting down.")
            break

        if op == "ping":
            _emit({"pong": True})
            continue

        if op == "scan_status":
            _emit({"scan_running": scan_state.is_running()})
            continue

        if op == "scan_stop":
            scan_state.request_stop()
            _emit({"scan_stop_ack": True})
            continue

        if op == "scan_start":
            request_id = msg.get("id")
            axis = msg.get("axis")
            end_mm = msg.get("end_mm")
            feed_rate_mm_s = msg.get("feed_rate_mm_s")
            al1342_host = msg.get("al1342_host")
            pdin_port = msg.get("pdin_port")
            output = msg.get("output")
            sensor = msg.get("sensor", "od2000")
            if None in (request_id, axis, end_mm, feed_rate_mm_s, al1342_host, pdin_port, output):
                _log(f"Ignoring malformed scan_start: {raw_line!r}")
                _emit({"id": request_id, "error": "scan_start missing required field(s)"})
                continue

            if sensor not in SENSOR_DECODERS:
                _log(f"Rejecting scan_start: unknown sensor {sensor!r}")
                _emit({"id": request_id,
                       "error": f"unknown sensor {sensor!r} — must be one of {sorted(SENSOR_DECODERS)}"})
                continue

            if safe_mode:
                try:
                    check_safe_mode(f"{axis} BMT {end_mm}")
                except (PermissionError, ValueError) as exc:
                    _log(f"BLOCKED (safe_mode): scan_start — {exc}")
                    _audit(log_path, {"id": request_id, "op": "scan_start", "blocked": True, "reason": str(exc)})
                    _emit({"id": request_id, "error": str(exc)})
                    continue

            if scan_state.is_running():
                _emit({"id": request_id, "error": "scan already in progress"})
                continue

            try:
                start_raw = bridge.send(f"{axis} ACP", timeout=5.0)
                start_pos_mm = float(_parse_blc_response(start_raw)) * MM_PER_ACP_UNIT
                acl_raw = bridge.send(f"{axis} ACL", timeout=5.0)
                accel_mm_s2 = float(_parse_blc_response(acl_raw)) * MM_PER_ACP_UNIT
                dcl_raw = bridge.send(f"{axis} DCL", timeout=5.0)
                decel_mm_s2 = float(_parse_blc_response(dcl_raw)) * MM_PER_ACP_UNIT
            except Exception as exc:
                _log(f"scan_start: failed to query axis state: {exc}")
                _emit({"id": request_id, "error": f"failed to query axis state: {exc}"})
                continue

            started = scan_state.start(
                _run_scan,
                (bridge, request_id, axis, end_mm, feed_rate_mm_s, al1342_host, pdin_port, output,
                 start_pos_mm, accel_mm_s2, decel_mm_s2, log_path),
                kwargs={"sensor": sensor},
            )
            if not started:
                _emit({"id": request_id, "error": "scan already in progress"})
                continue

            _audit(log_path, {"id": request_id, "op": "scan_start", "axis": axis, "end_mm": end_mm, "sensor": sensor})
            _emit({
                "id": request_id,
                "scan_started": True,
                "start_pos_mm": start_pos_mm,
                "accel_mm_s2": accel_mm_s2,
                "decel_mm_s2": decel_mm_s2,
            })
            continue

        request_id = msg.get("id")
        cmd = msg.get("cmd")
        timeout = float(msg.get("timeout", 5.0))
        if request_id is None or cmd is None:
            _log(f"Ignoring malformed request: {raw_line!r}")
            continue

        # Unconditional, before the safe_mode gate: safe_mode can be turned
        # off, and this must hold either way. See check_ena_banned.
        try:
            check_ena_banned(cmd)
        except PermissionError as exc:
            _log(f"REFUSED (ENA ban): {cmd!r} — {exc}")
            _audit(log_path, {"id": request_id, "cmd": cmd, "refused": True, "reason": str(exc)})
            _emit({"id": request_id, "error": str(exc), "code": 0})
            continue

        if safe_mode:
            try:
                check_safe_mode(cmd)
            except (PermissionError, ValueError) as exc:
                _log(f"BLOCKED (safe_mode): {cmd!r} — {exc}")
                _audit(log_path, {"id": request_id, "cmd": cmd, "blocked": True, "reason": str(exc)})
                _emit({"id": request_id, "error": str(exc), "code": 0})
                continue

        try:
            raw = bridge.send(cmd, timeout)
        except TimeoutError as exc:
            _log(f"TIMEOUT: {cmd!r} — {exc}")
            _audit(log_path, {"id": request_id, "cmd": cmd, "error": "timeout"})
            _emit({"id": request_id, "error": str(exc), "code": 600})
            continue
        except Exception as exc:
            _log(f"SERIAL ERROR: {cmd!r} — {exc}")
            _audit(log_path, {"id": request_id, "cmd": cmd, "error": str(exc)})
            _emit({"id": request_id, "error": str(exc), "code": 0})
            continue

        _audit(log_path, {"id": request_id, "cmd": cmd, "raw": raw})
        _emit({"id": request_id, "raw": raw})

    scan_state.request_stop()
    bridge.close()
    _log("Serial port closed. Exiting.")


if __name__ == "__main__":
    main()
