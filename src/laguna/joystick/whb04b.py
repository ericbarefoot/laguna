"""Linux hidraw driver for the XHC WHB04B wireless pendant.

Two hardware behaviours shape this driver (laguna#72):

* The receiver drops off the USB bus, about 10 s present and 10 s absent,
  unless a program holds it open. So it is kept open, and ``read()`` reopens
  it when it comes back.
* The pendant sends nothing while a button is simply held, and idle reports
  only sometimes. Silence therefore means neither alive nor dead.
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
    """Return the /dev/hidrawN path of the pendant receiver, or None."""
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
    """The real pendant, read from ``/dev/hidraw*``. Commands no motion."""

    def __init__(
        self,
        finder: Callable[[], str | None] = find_receiver,
        connect_timeout_s: float = 25.0,
    ) -> None:
        """Set up the driver without touching the device.

        Args:
            finder: Returns the receiver's device path, or None if absent.
            connect_timeout_s: How long ``connect()`` waits for the receiver,
                which may be in the absent part of its cycle.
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
        """True once a report has arrived and no loss has been seen since."""
        return self._decoder.connected

    @property
    def receiver_open(self) -> bool:
        """True while the USB receiver is held open. Says nothing about the pendant."""
        return self._fd is not None

    def connect(self) -> None:
        """Wait for the receiver and hold it open.

        Raises:
            TimeoutError: The receiver did not appear (or could not be opened;
                check the udev rule in docs/JOYSTICK_PENDANT.md).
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
        """Close the receiver and forget pendant state."""
        with self._lock:
            self._wanted = False
            self._close()
            self._decoder = ReportDecoder()
            self._pending = []

    def read(self, timeout_s: float = 0.1) -> list[Event]:
        """Return the events seen within ``timeout_s``.

        Waits for a first report, then returns it together with every other
        report already buffered. After the receiver is lost,
        later calls reopen it when it returns; the pendant counts as connected
        again only once a report arrives.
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
        """Show a mode label and three coordinates on the LCD.

        ``numbered`` names the rows X1, Y1, Z1 instead of X, Y, Z. ``feed`` is
        shown only on the "F:" screen, which the pendant brings up by itself.

        Returns:
            False if nothing could be sent. A failed send also closes the
            receiver, and the next ``read()`` reports the disconnect.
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
