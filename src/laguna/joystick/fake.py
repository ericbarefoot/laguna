"""Scripted pendant for tests and rehearsals.

Uses the real decoder, so the parsing is tested as well.
"""

from __future__ import annotations

import time
from collections import deque
from typing import Sequence

from .events import Button, DisconnectReason, DisplayMode, Event, SpeedKnob
from .protocol import AXIS_CODES, INPUT_REPORT_ID, ReportDecoder, encode_display

_AXIS_TO_CODE = {name: code for code, name in AXIS_CODES.items()}
_AXIS_OFF = 0x06


class FakePendant:
    """Pendant whose knobs and buttons are worked by method calls.

    Attributes:
        displays: Every screen update, as (mode, coordinates, numbered, feed).
        is_open: Whether it is connected to the program.

    Example:
        >>> pendant = FakePendant()
        >>> pendant.connect()
        >>> pendant.turn_axis_knob("X")
        >>> pendant.turn_wheel(1)
    """

    def __init__(self) -> None:
        """Create a closed pendant with the axis knob off and the speed knob at 2%."""
        self._decoder = ReportDecoder()
        self._queue: deque[Event] = deque()  # scripted on one thread, polled on another
        self._axis_code = _AXIS_OFF
        self._speed_code = int(SpeedKnob.P2)
        self._held: list[Button] = []
        #: Every successful display write, as (mode, coordinates, numbered, feed).
        self.displays: list[tuple[DisplayMode, tuple[float, ...], bool, int]] = []
        self.is_open = False

    @property
    def connected(self) -> bool:
        """Whether the pendant has reported and has not been lost since."""
        return self._decoder.connected

    def connect(self) -> None:
        """Open the pendant and send a first report."""
        self.is_open = True
        self._report()

    def disconnect(self) -> None:
        """Close the pendant and forget any waiting input."""
        self.is_open = False
        self._decoder = ReportDecoder()
        self._queue.clear()

    def read(self, timeout_s: float = 0.0) -> list[Event]:
        """Return the scripted events that have not been read yet.

        Args:
            timeout_s: Time to sleep if there are none, in seconds.

        Returns:
            Events in order.
        """
        events = []
        while self._queue:
            events.append(self._queue.popleft())
        if not events:
            time.sleep(timeout_s)
        return events

    def write_display(
        self,
        mode: DisplayMode,
        coordinates: Sequence[float],
        numbered: bool = False,
        feed: int = 0,
    ) -> bool:
        """Record a screen update.

        Args:
            mode: Mode label.
            coordinates: Three values.
            numbered: Whether the rows are named X1, Y1 and Z1.
            feed: Whole number for the feed rate screen.

        Returns:
            False if the pendant is closed.

        Raises:
            ValueError: If the real pendant could not show the coordinates.
        """
        encode_display(mode, coordinates, numbered, feed)  # reject what the real driver rejects
        if not self.is_open:
            return False
        self.displays.append((mode, tuple(coordinates), numbered, feed))
        return True

    def turn_axis_knob(self, axis: str | None) -> None:
        """Turn the axis knob.

        Args:
            axis: `"X"`, `"Y"`, `"Z"`, `"A"`, or None for off.
        """
        self._axis_code = _AXIS_OFF if axis is None else _AXIS_TO_CODE[axis]
        self._report()

    def turn_speed_knob(self, speed: SpeedKnob) -> None:
        """Turn the speed knob.

        Args:
            speed: New position.
        """
        self._speed_code = int(speed)
        self._report()

    def turn_wheel(self, ticks: int) -> None:
        """Turn the handwheel.

        Args:
            ticks: Number of clicks, from -128 to 127.
        """
        self._report(ticks)

    def press(self, button: Button) -> None:
        """Press a button and hold it.

        Only the last two pressed buttons are held, because a report has room for two.

        Args:
            button: The button.
        """
        self._held = (self._held + [button])[-2:]
        self._report()

    def release(self, button: Button) -> None:
        """Let go of a button.

        Args:
            button: The button.
        """
        self._held = [b for b in self._held if b != button]
        self._report()

    def power_off(self) -> None:
        """Switch the pendant off, as the receiver would report it."""
        self._held = []
        self.feed(bytes([INPUT_REPORT_ID, 0x10, 0, 0, 0, 0, 0, 0x10]))

    def fail_read(self) -> None:
        """Lose the receiver."""
        self._queue.extend(self._decoder.lose(DisconnectReason.READ_ERROR, "scripted"))

    def feed(self, report: bytes) -> None:
        """Send a raw input report.

        Args:
            report: The 8 bytes.
        """
        self._queue.extend(self._decoder.feed(report))

    def _report(self, ticks: int = 0) -> None:
        keys = [int(b) for b in self._held] + [0, 0]
        self.feed(
            bytes([INPUT_REPORT_ID, 0x10, keys[0], keys[1], self._speed_code, self._axis_code])
            + ticks.to_bytes(1, signed=True)
            + b"\x00"
        )
