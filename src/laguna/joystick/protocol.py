"""WHB04B wire format: input report decoding and LCD report encoding.

Layout from the LinuxCNC ``xhc-whb04b-6`` component, checked against the
lab's pendant on 2026-12-23 (laguna#72). Pure functions of bytes, no I/O.
"""

from __future__ import annotations

import math
import struct
from typing import Sequence

from .events import (
    AxisChanged,
    Button,
    ButtonPressed,
    ButtonReleased,
    Connected,
    Disconnected,
    DisconnectReason,
    DisplayMode,
    Event,
    SpeedChanged,
    SpeedKnob,
    WheelTurned,
)

INPUT_REPORT_ID = 0x04
INPUT_REPORT_LENGTH = 8
FEATURE_REPORT_ID = 0x06

# "A" is not a gantry axis: it is the knob position used to set move speed.
# B, C (0x15, 0x16), OFF (0x06), the 0x17 seen between detents and any other
# value deliberately map to nothing.
AXIS_CODES = {0x11: "X", 0x12: "Y", 0x13: "Z", 0x14: "A"}
_MAX_COORDINATE = 0xFFFF
_NUMBERED_AXES = 0x80


class ReportDecoder:
    """Turns a stream of input reports into events.

    The checksum byte is ignored: it depends on a seed only the host sets and
    its rule is only partly reverse-engineered.
    """

    def __init__(self) -> None:
        """Start disconnected, with nothing held."""
        self.connected = False
        self._held: frozenset[Button] = frozenset()
        self._axis: str | None = None
        self._speed: SpeedKnob | None = None

    @property
    def held(self) -> frozenset[Button]:
        """Buttons currently down, as last reported."""
        return self._held

    def lose(self, reason: DisconnectReason, detail: str = "") -> list[Event]:
        """Drop all state; return a Disconnected event if we were connected."""
        was_connected = self.connected
        self.connected = False
        self._held = frozenset()
        self._axis = None
        self._speed = None
        return [Disconnected(reason, detail)] if was_connected else []

    def feed(self, report: bytes) -> list[Event]:
        """Decode one input report. Anything that is not one yields nothing."""
        if len(report) != INPUT_REPORT_LENGTH or report[0] != INPUT_REPORT_ID:
            return []
        _, _, key1, key2, speed_code, axis_code, raw_delta, _ = report

        # The all-zero report is what arrives on switch-off and battery removal.
        if not any((key1, key2, speed_code, axis_code, raw_delta)):
            return self.lose(DisconnectReason.PENDANT_LOST)

        events: list[Event] = []
        first = not self.connected
        if first:
            self.connected = True
            events.append(Connected())

        axis = AXIS_CODES.get(axis_code)
        speed = SpeedKnob(speed_code) if speed_code in SpeedKnob._value2member_map_ else None
        if first or axis != self._axis:
            events.append(AxisChanged(axis))
        if first or speed != self._speed:
            events.append(SpeedChanged(speed))
        self._axis, self._speed = axis, speed

        held = frozenset(Button(k) for k in (key1, key2) if k in Button._value2member_map_)
        events += [ButtonReleased(b) for b in sorted(self._held - held)]
        events += [ButtonPressed(b) for b in sorted(held - self._held)]
        self._held = held

        ticks = int.from_bytes(bytes([raw_delta]), signed=True)
        if ticks:
            events.append(WheelTurned(ticks, axis, speed))
        return events


def encode_display(
    mode: DisplayMode, coordinates: Sequence[float], numbered: bool = False, feed: int = 0
) -> list[bytes]:
    """Build the three feature reports that update the LCD.

    Args:
        mode: Mode label to show.
        coordinates: Exactly three values, shown to four decimal places.
        numbered: Name the rows X1, Y1, Z1 instead of X, Y, Z.
        feed: Whole number for the "F:" and "S:" screens. The pendant shows F:
            by itself, over the label, after Macro-1 (its Feed+ button).

    Returns:
        Three 8-byte feature reports, to be sent in order.

    Raises:
        ValueError: Not three values, or one is non-finite or too large to show.
    """
    if len(coordinates) != 3:
        raise ValueError(f"need 3 coordinates, got {len(coordinates)}")
    flags = DisplayMode(mode) | (_NUMBERED_AXES if numbered else 0)
    payload = struct.pack("<HBB", 0xFDFE, 0xFE, flags)
    for value in coordinates:
        if not math.isfinite(value) or abs(value) >= _MAX_COORDINATE:
            raise ValueError(f"coordinate cannot be displayed: {value!r}")
        whole, fraction = divmod(round(abs(value) * 10000), 10000)
        sign = 0x8000 if value < 0 else 0
        payload += struct.pack("<HH", whole, fraction | sign)
    payload += struct.pack("<HHx", feed, feed)  # feed rate, spindle speed, padding
    return [bytes([FEATURE_REPORT_ID]) + payload[i : i + 7] for i in range(0, 21, 7)]
