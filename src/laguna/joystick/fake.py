"""Scripted pendant for tests and simulation.

It builds real input reports and runs them through the real decoder, so a
rehearsal exercises the same parsing as the hardware does.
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
    """A pendant driven by method calls instead of hands."""

    def __init__(self) -> None:
        """Start with the axis knob OFF and the speed knob at its first position."""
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
        """True once a report has arrived and no loss has been seen since."""
        return self._decoder.connected

    def connect(self) -> None:
        """Open the fake and report the current knob state."""
        self.is_open = True
        self._report()

    def disconnect(self) -> None:
        """Close the fake and forget pendant state."""
        self.is_open = False
        self._decoder = ReportDecoder()
        self._queue.clear()

    def read(self, timeout_s: float = 0.0) -> list[Event]:
        """Return queued events, or wait ``timeout_s`` and return nothing."""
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
        """Record a display update."""
        encode_display(mode, coordinates, numbered, feed)  # reject what the real driver rejects
        if not self.is_open:
            return False
        self.displays.append((mode, tuple(coordinates), numbered, feed))
        return True

    def turn_axis_knob(self, axis: str | None) -> None:
        """Set the axis knob to "X", "Y", "Z", "A" or None (OFF)."""
        self._axis_code = _AXIS_OFF if axis is None else _AXIS_TO_CODE[axis]
        self._report()

    def turn_speed_knob(self, speed: SpeedKnob) -> None:
        """Set the speed knob."""
        self._speed_code = int(speed)
        self._report()

    def turn_wheel(self, ticks: int) -> None:
        """Send one report carrying ``ticks`` detents (-128 to 127)."""
        self._report(ticks)

    def press(self, button: Button) -> None:
        """Hold a button down (the pendant reports at most two)."""
        self._held = (self._held + [button])[-2:]
        self._report()

    def release(self, button: Button) -> None:
        """Let a held button up."""
        self._held = [b for b in self._held if b != button]
        self._report()

    def power_off(self) -> None:
        """Send the all-zero report of a switch-off or battery removal."""
        self._held = []
        self.feed(bytes([INPUT_REPORT_ID, 0x10, 0, 0, 0, 0, 0, 0x10]))

    def fail_read(self) -> None:
        """Behave as if the receiver was unplugged."""
        self._queue.extend(self._decoder.lose(DisconnectReason.READ_ERROR, "scripted"))

    def feed(self, report: bytes) -> None:
        """Inject a raw input report, for replaying captures."""
        self._queue.extend(self._decoder.feed(report))

    def _report(self, ticks: int = 0) -> None:
        keys = [int(b) for b in self._held] + [0, 0]
        self.feed(
            bytes([INPUT_REPORT_ID, 0x10, keys[0], keys[1], self._speed_code, self._axis_code])
            + ticks.to_bytes(1, signed=True)
            + b"\x00"
        )
