"""Driver for the XHC WHB04B wireless pendant on Linux.

The USB receiver disappears and returns about every 10 s unless a program keeps
it open, so this driver holds it and reopens it when needed.

The pendant sends nothing while a button is held, and little when idle.
Silence does not show whether it is still there.
"""

from __future__ import annotations

import logging
import os
import select
import threading
import time
from pathlib import Path
from typing import Callable, Sequence

from .events import DisconnectReason, DisplayMode, Event
from .protocol import ReportDecoder, encode_display

logger = logging.getLogger(__name__)

HID_ID = "000010CE:0000EB93"
_MAX_REPORTS_PER_READ = 128  # hidraw itself buffers 64


def find_receiver(sysfs: Path = Path("/sys/class/hidraw")) -> str | None:
    """Find the pendant's USB receiver.

    Args:
        sysfs: Folder that lists the devices.

    Returns:
        Path such as `/dev/hidraw3`, or None.
    """
    for node in sorted(sysfs.glob("hidraw*")):
        try:
            uevent = (node / "device/uevent").read_text()
        except OSError:  # unplugged between listing and reading
            continue
        if HID_ID in uevent.upper():
            return f"/dev/{node.name}"
    return None


def _set_feature(fd: int, report: bytes) -> None:
    import fcntl  # POSIX only; laguna.registry must import everywhere

    # HIDIOCSFEATURE(len): _IOC(_IOC_WRITE | _IOC_READ, 'H', 0x06, len)
    fcntl.ioctl(fd, (3 << 30) | (len(report) << 16) | (ord("H") << 8) | 0x06, report)


class Whb04bPendant:
    """The real pendant. Only reports input; it never moves anything.

    The user needs permission to read the device, which a udev rule can give.
    """

    def __init__(
        self,
        finder: Callable[[], str | None] = find_receiver,
        connect_timeout_s: float = 25.0,
    ) -> None:
        """Configure the driver without opening the device.

        Args:
            finder: Function that returns the receiver's path, or None.
            connect_timeout_s: Longest time that `connect()` waits for the receiver,
                in seconds. Allow for the time that it is away.
        """
        self._finder = finder
        self._connect_timeout_s = connect_timeout_s
        self._decoder = ReportDecoder()
        self._fd: int | None = None
        self._wanted = False
        self._pending: list[Event] = []
        self._lock = threading.RLock()  # read() and write_display() come from two threads

    @property
    def connected(self) -> bool:
        """Whether the pendant has reported and has not been lost since."""
        return self._decoder.connected

    @property
    def receiver_open(self) -> bool:
        """Whether the USB receiver is open. The pendant itself may still be off."""
        return self._fd is not None

    def connect(self) -> None:
        """Wait for the receiver and open it.

        Raises:
            TimeoutError: If it was not found or could not be opened in time.
        """
        self._wanted = True
        deadline = time.monotonic() + self._connect_timeout_s
        while not self._try_open():
            if time.monotonic() >= deadline:
                self._wanted = False
                raise TimeoutError(
                    "WHB04B receiver (10ce:eb93) not found or not readable; "
                    "check it is plugged in and the udev rule is installed"
                )
            time.sleep(0.2)

    def disconnect(self) -> None:
        """Close the receiver and forget the pendant's state."""
        with self._lock:
            self._wanted = False
            self._close()
            self._decoder = ReportDecoder()
            self._pending = []

    def read(self, timeout_s: float = 0.1) -> list[Event]:
        """Return new input, including everything that has piled up.

        If the receiver was lost, this tries to open it again.

        Args:
            timeout_s: Longest wait for the first report, in seconds.

        Returns:
            Events in order. Empty if nothing happened.
        """
        with self._lock:
            return self._read(timeout_s)

    def _read(self, timeout_s: float) -> list[Event]:
        if self._pending:
            events, self._pending = self._pending, []
            return events
        if self._fd is None and not (self._wanted and self._try_open()):
            time.sleep(timeout_s)
            return []
        # Take everything already buffered, not one report: a caller must be able
        # to empty the backlog so that stale wheel clicks are never acted on later.
        events = []
        wait = timeout_s
        try:
            for _ in range(_MAX_REPORTS_PER_READ):
                if not select.select([self._fd], [], [], wait)[0]:
                    break
                report = os.read(self._fd, 64)
                if not report:
                    raise OSError("end of file")
                events += self._decoder.feed(report)
                wait = 0.0
        except OSError as exc:
            logger.warning("Pendant receiver read failed: %s", exc)
            self._close()
            events += self._decoder.lose(DisconnectReason.READ_ERROR, str(exc))
        return events

    def write_display(
        self,
        mode: DisplayMode,
        coordinates: Sequence[float],
        numbered: bool = False,
        feed: int = 0,
    ) -> bool:
        """Update the screen.

        Args:
            mode: Mode label.
            coordinates: Three values, shown to four decimals.
            numbered: If True, name the rows X1, Y1 and Z1 instead of X, Y and Z.
            feed: Whole number for the feed rate screen.

        Returns:
            False if it could not be sent. A failed write also closes the receiver.

        Raises:
            ValueError: If the coordinates cannot be shown.
        """
        reports = encode_display(mode, coordinates, numbered, feed)
        with self._lock:
            return self._write(reports)

    def _write(self, reports: Sequence[bytes]) -> bool:
        if self._fd is None:
            return False
        try:
            for report in reports:
                _set_feature(self._fd, report)
        except OSError as exc:
            logger.warning("Pendant display write failed: %s", exc)
            self._close()
            self._pending += self._decoder.lose(DisconnectReason.WRITE_ERROR, str(exc))
            return False
        return True

    def _try_open(self) -> bool:
        if self._fd is not None:
            return True
        path = self._finder()
        if path is None:
            return False
        try:
            self._fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        except OSError as exc:  # udev may not have set permissions yet
            logger.debug("Could not open %s: %s", path, exc)
            return False
        return True

    def _close(self) -> None:
        if self._fd is None:
            return
        try:
            os.close(self._fd)
        except OSError:
            logger.debug("Closing pendant receiver failed", exc_info=True)
        self._fd = None
