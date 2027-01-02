"""Data format of the WHB04B pendant.

Decodes input reports and encodes screen updates. Nothing here talks to the
device. The layout follows the `xhc-whb04b-6` component of LinuxCNC.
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
    """Turns input reports into events.

    Reports carry the current state, so this compares each one with the last. It
    ignores the checksum, whose rule is not fully known.

    Attributes:
        connected: Whether the pendant has reported and has not been lost since.
    """

    def __init__(self) -> None:
        """Create a decoder that has seen no report."""
        self.connected = False
        self._held: frozenset[Button] = frozenset()
        self._axis: str | None = None
        self._speed: SpeedKnob | None = None

    @property
    def held(self) -> frozenset[Button]:
        """Buttons that are down."""
        return self._held

    def lose(self, reason: DisconnectReason, detail: str = "") -> list[Event]:
        """Mark the pendant as lost and forget its state.

        Args:
            reason: Why it was lost.
            detail: Error text.

        Returns:
            One `Disconnected` event, or nothing if it was not connected.
        """
        was_connected = self.connected
        self.connected = False
        self._held = frozenset()
        self._axis = None
        self._speed = None
        return [Disconnected(reason, detail)] if was_connected else []

    def feed(self, report: bytes) -> list[Event]:
        """Decode one report.

        Args:
            report: Bytes from the receiver.

        Returns:
            Events in order. Empty if the bytes are not an input report.
        """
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
    """Encode a screen update.

    Args:
        mode: Mode label.
        coordinates: Three values, shown to four decimals.
        numbered: If True, name the rows X1, Y1 and Z1 instead of X, Y and Z.
        feed: Whole number for the feed rate and spindle screens. The pendant
            switches to the feed rate by itself after Macro-1.

    Returns:
        Three reports to send in this order.

    Raises:
        ValueError: If there are not three values, or one cannot be shown.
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
