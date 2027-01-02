"""Links to the SnapMotion controller, by network or serial port.

A command is ASCII text ended by a carriage return. The controller answers with
`0 <value>` or an error code, followed by `>`. Each link handles one command at a
time and can be shared between threads.

The link normally used is `PiGantryConnection`, in `laguna.robot.macron.pi_bridge`.

Warning:
    The links in this module send whatever they are given. They know nothing of
    `safe_mode`.
"""

from abc import ABC, abstractmethod
import re
import socket
import threading
import logging
import time
from typing import Optional

logger = logging.getLogger(__name__)

DEFAULT_TCP_PORT = 23
DEFAULT_BAUDRATE = 9600
DEFAULT_TIMEOUT = 5.0

_PROMPT = b">"

# Firmware comm-timeout / "no character arrived" escape code (see standard.inc
# and the ASCII interpreter's GetCharacter timeout handling). Used whenever a
# transport gives up waiting for a '>' terminated response.
COMM_TIMEOUT_CODE = 600


class SnapMotionError(Exception):
    """Raised when the controller reports an error, the link fails, or motion is refused.

    Attributes:
        code: The controller's error number. 600 means that it did not answer in time,
            and 0 that the error was raised by this program.
    """

    def __init__(self, code: int, message: str = ""):
        """Describe the error.

        Args:
            code: The controller's error number, or 0.
            message: What happened.
        """
        self.code = code
        detail = f" — {message}" if message else ""
        super().__init__(f"SnapMotion error {code}{detail}")


class SoftLimitExceeded(SnapMotionError):
    """Raised when a step would leave the soft limits."""

    def __init__(self, message: str) -> None:
        """Describe the refusal.

        Args:
            message: What was refused and why.
        """
        super().__init__(0, message)


class SnapConnection(ABC):
    """Interface for a link to the controller."""

    @abstractmethod
    def connect(self) -> None:
        """Open the link."""
        ...

    @abstractmethod
    def disconnect(self) -> None:
        """Close the link. This does not stop motion."""
        ...

    @abstractmethod
    def send(self, command: str, timeout: Optional[float] = None) -> str:
        """Send a command and wait for the answer.

        Args:
            command: The command, without a line ending.
            timeout: Seconds to wait. None uses the link's default.

        Returns:
            The value in the answer, or `"0"` if the controller only confirmed.

        Raises:
            SnapMotionError: If the controller reports an error or does not answer.
        """
        ...

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """True while the link is open."""
        ...


class EthernetConnection(SnapConnection):
    """Link to the controller's own network port.

    Attributes:
        host: Host name or IP address.
        port: TCP port.
        timeout: Default seconds to wait for an answer.
    """

    def __init__(
        self,
        host: str,
        port: int = DEFAULT_TCP_PORT,
        timeout: float = DEFAULT_TIMEOUT,
    ):
        """Prepare without connecting.

        Args:
            host: Host name or IP address.
            port: TCP port.
            timeout: Default seconds to wait for a connection or an answer.

        Raises:
            ValueError: If the host is empty or the port is out of range.
        """
        if not host:
            raise ValueError("host must be a non-empty string")
        if not (1 <= port <= 65535):
            raise ValueError(f"port must be 1–65535, got {port!r}")
        self.host = host
        self.port = port
        self.timeout = timeout
        self._socket: Optional[socket.socket] = None
        self._lock = threading.Lock()

    def connect(self) -> None:
        """Open the connection.

        Raises:
            OSError: If the controller cannot be reached.
        """
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(self.timeout)
        sock.connect((self.host, self.port))
        self._socket = sock
        logger.info("Connected to controller at %s:%d", self.host, self.port)

    def disconnect(self) -> None:
        """Close the connection. This does not stop motion."""
        sock = self._socket
        self._socket = None
        if sock:
            try:
                sock.close()
            except OSError:
                pass
        logger.info("Disconnected from controller")

    @property
    def is_connected(self) -> bool:
        """True if `connect()` succeeded and `disconnect()` was not called.

        It stays True if the network fails, until a command does.
        """
        return self._socket is not None

    def send(self, command: str, timeout: Optional[float] = None) -> str:
        """Send a command and wait for the answer.

        Args:
            command: The command, without a line ending.
            timeout: Seconds to wait. None uses the link's default.

        Returns:
            The value in the answer, or `"0"` if the controller only confirmed.

        Raises:
            SnapMotionError: If not connected, the controller reports an error, it does not
                answer in time (code 600), or the network fails.
        """
        with self._lock:
            if self._socket is None:
                raise SnapMotionError(0, "Not connected")
            wait = self.timeout if timeout is None else timeout
            try:
                self._socket.settimeout(wait)
                self._socket.sendall((command + "\r").encode("ascii"))
                return _parse_response(self._read_until_prompt(wait))
            except socket.timeout:
                raise SnapMotionError(
                    COMM_TIMEOUT_CODE, f"Timeout waiting for response to: {command!r}"
                )
            except OSError as exc:
                raise SnapMotionError(0, f"Socket error: {exc}") from exc
            finally:
                if self._socket is not None:
                    self._socket.settimeout(self.timeout)

    def _read_until_prompt(self, timeout: float) -> str:
        """Read up to the `>` that ends an answer.

        Args:
            timeout: Seconds to wait.

        Returns:
            The text received.

        Raises:
            SnapMotionError: If it does not arrive in time or the connection is closed.
        """
        buf = b""
        deadline = time.monotonic() + timeout
        while _PROMPT not in buf:
            if time.monotonic() > deadline:
                raise SnapMotionError(COMM_TIMEOUT_CODE, "Timed out waiting for '>' prompt")
            try:
                chunk = self._socket.recv(512)
            except socket.timeout:
                raise SnapMotionError(COMM_TIMEOUT_CODE, "Timed out waiting for '>' prompt")
            if not chunk:
                raise SnapMotionError(0, "Controller closed connection")
            buf += chunk
        return buf.decode("ascii", errors="replace")


class RS232Connection(SnapConnection):
    """Link through a serial port, or through a serial port shared over the network.

    Uses 8 data bits, no parity and 1 stop bit. Requires pyserial.

    Attributes:
        port: Serial device or URL.
        baudrate: Speed of the port.
        timeout: Default seconds to wait for an answer.
    """

    def __init__(
        self,
        port: str,
        baudrate: int = DEFAULT_BAUDRATE,
        timeout: float = DEFAULT_TIMEOUT,
    ):
        """Prepare without connecting.

        Args:
            port: Serial device, such as `/dev/ttyUSB0`, or a pyserial URL, such as
                `socket://host:port`.
            baudrate: Speed of the port. Must match the controller's setting.
            timeout: Default seconds to wait for an answer.

        Raises:
            ValueError: If the port is empty.
        """
        if not port:
            raise ValueError(
                "port must be a non-empty string (e.g. '/dev/ttyUSB0' or "
                "'socket://host:port'). Use find_rs232_port() to discover a "
                "local port automatically."
            )
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = None
        self._lock = threading.Lock()

    def connect(self) -> None:
        """Open the port. This does not check that a controller is answering.

        Raises:
            ImportError: If pyserial is not installed.
            serial.SerialException: If the port cannot be opened.
        """
        try:
            import serial  # type: ignore[import]
        except ImportError as exc:
            raise ImportError(
                "pyserial is required for RS232 connections: pip install pyserial"
            ) from exc
        self._serial = serial.serial_for_url(
            self.port,
            baudrate=self.baudrate,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=self.timeout,
        )
        logger.info(
            "Connected to controller via RS232 on %s at %d baud", self.port, self.baudrate
        )

    def disconnect(self) -> None:
        """Close the port. This does not stop motion."""
        ser = self._serial
        self._serial = None
        if ser and ser.is_open:
            try:
                ser.close()
            except Exception:
                pass
        logger.info("RS232 connection closed")

    @property
    def is_connected(self) -> bool:
        """True while the port is open."""
        return self._serial is not None and self._serial.is_open

    def send(self, command: str, timeout: Optional[float] = None) -> str:
        """Send a command and wait for the answer.

        Args:
            command: The command, without a line ending.
            timeout: Seconds to wait. None uses the link's default.

        Returns:
            The value in the answer, or `"0"` if the controller only confirmed.

        Raises:
            SnapMotionError: If not connected, the controller reports an error, it does not
                answer in time (code 600), or the port fails.
        """
        with self._lock:
            if not self.is_connected:
                raise SnapMotionError(0, "Not connected")
            wait = self.timeout if timeout is None else timeout
            try:
                self._serial.timeout = wait
                self._serial.write((command + "\r").encode("ascii"))
                raw = self._read_until_prompt(wait)
            except SnapMotionError:
                raise
            except Exception as exc:
                raise SnapMotionError(0, f"Serial error: {exc}") from exc
            finally:
                if self._serial is not None:
                    self._serial.timeout = self.timeout
            return _parse_response(raw)

    def _read_until_prompt(self, timeout: float) -> str:
        """Read up to the `>` that ends an answer.

        Args:
            timeout: Seconds to wait.

        Returns:
            The text received.

        Raises:
            SnapMotionError: If it does not arrive in time.
        """
        buf = b""
        deadline = time.monotonic() + timeout
        while _PROMPT not in buf:
            if time.monotonic() > deadline:
                raise SnapMotionError(COMM_TIMEOUT_CODE, "Timed out waiting for '>' prompt")
            chunk = self._serial.read(1)
            if not chunk:
                # pyserial's own per-read timeout elapsed with nothing received.
                raise SnapMotionError(COMM_TIMEOUT_CODE, "Timed out waiting for '>' prompt")
            buf += chunk
        return buf.decode("ascii", errors="replace")


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

_TOKEN_SPLIT = re.compile(r"[,\s]+")


def _parse_response(raw: str) -> str:
    """Extract the value from the controller's answer.

    Only the last line counts, since the controller may echo the command first.

    Args:
        raw: The text received.

    Returns:
        The first value after the status, or `"0"` if there is none.

    Raises:
        SnapMotionError: With the controller's code if it reports an error, or with
            code 0 if the answer makes no sense.
    """
    payload = raw.split(">", 1)[0]
    lines = [line for line in re.split(r"[\r\n]+", payload) if line.strip()]
    if not lines:
        raise SnapMotionError(0, f"Empty response: {raw!r}")
    last = lines[-1]
    tokens = [t for t in _TOKEN_SPLIT.split(last.strip()) if t]
    if not tokens:
        raise SnapMotionError(0, f"Empty response: {raw!r}")

    if tokens[0] == "0":
        return tokens[1] if len(tokens) > 1 else "0"

    try:
        code = int(float(tokens[0]))
    except ValueError:
        raise SnapMotionError(0, f"Unparseable response: {raw!r}")
    raise SnapMotionError(code)


# ---------------------------------------------------------------------------
# Port discovery
# ---------------------------------------------------------------------------

# Two read-only global commands that any Snap2Motion controller will answer.
# WHT — watchdog has tripped (returns 0 or 1)
# INB 1 — read digital input bit 1 (returns 0 or 1)
# Neither triggers motion or changes state, so they are safe to send blind.
_PROBE_COMMANDS = ("WHT", "INB 1")


def probe_connection(conn: SnapConnection, timeout: float = 2.0) -> bool:
    """Check that a SnapMotion controller is answering, using harmless reads.

    Args:
        conn: An open link.
        timeout: Not used. The link's own timeout applies.

    Returns:
        True if the answers look like those of a SnapMotion controller.
    """
    for cmd in _PROBE_COMMANDS:
        try:
            raw = conn.send(cmd)
            value = float(raw)
            if value not in (0.0, 1.0):
                return False
        except (SnapMotionError, OSError, ValueError):
            return False
    return True


def find_rs232_port(
    baudrates: tuple[int, ...] = (9600, 115200, 57600, 38400, 19200),
    probe_timeout: float = 1.5,
) -> Optional[str]:
    """Search the computer's serial ports for the controller.

    Warning:
        This sends text to every serial port, which may confuse other devices.

    Args:
        baudrates: Speeds to try on each port.
        probe_timeout: Seconds to wait for an answer at each speed.

    Returns:
        The device name of the first port with a controller, or None. The speed that
        worked is only logged.

    Raises:
        ImportError: If pyserial is not installed.
    """
    try:
        from serial.tools.list_ports import comports  # type: ignore[import]
    except ImportError as exc:
        raise ImportError(
            "pyserial is required for port discovery: pip install pyserial"
        ) from exc

    candidates = list(comports())
    logger.info("Scanning %d serial ports for Snap2Motion controller", len(candidates))

    for port_info in candidates:
        for baud in baudrates:
            conn = RS232Connection(port_info.device, baudrate=baud, timeout=probe_timeout)
            try:
                conn.connect()
                # Small settle delay — some USB-serial adapters need a moment
                time.sleep(0.1)
                if probe_connection(conn, timeout=probe_timeout):
                    conn.disconnect()
                    logger.info(
                        "Found controller on %s at %d baud", port_info.device, baud
                    )
                    return port_info.device
            except (OSError, SnapMotionError):
                pass
            finally:
                try:
                    conn.disconnect()
                except Exception:
                    pass

    logger.warning("Snap2Motion controller not found on any available serial port")
    return None


def assert_controller_present(conn: SnapConnection) -> None:
    """Raise unless a controller is answering.

    Args:
        conn: An open link.

    Raises:
        SnapMotionError: If none is.
    """
    if not probe_connection(conn):
        raise SnapMotionError(
            0,
            "No Snap2Motion controller detected on this connection. "
            "Check port, baudrate, and cable.",
        )
