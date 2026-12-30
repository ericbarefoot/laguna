"""Device-independent input events and the interface a pendant driver provides.

Nothing here (or in any driver) commands motion. A driver reports what the
operator did; deciding whether that may move anything belongs to the caller.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, IntEnum
from typing import Protocol, Sequence


class Button(IntEnum):
    """Pendant buttons, numbered by the key code they send."""

    RESET = 0x01
    STOP = 0x02
    START = 0x03
    FEED_PLUS = 0x04
    MACRO_1 = FEED_PLUS  # one key with two labels
    FEED_MINUS = 0x05
    SPINDLE_PLUS = 0x06
    SPINDLE_MINUS = 0x07
    MACHINE_HOME = 0x08
    SAFE_Z = 0x09
    WORK_HOME = 0x0A
    SPINDLE_ON_OFF = 0x0B
    FN = 0x0C
    PROBE_Z = 0x0D
    CONTINUOUS = 0x0E
    STEP = 0x0F
    MACRO_10 = 0x10


class SpeedKnob(IntEnum):
    """Speed knob positions, numbered by the code they send.

    Names are the continuous-mode percentage labels; the first four positions
    are also labelled 0.001, 0.01, 0.1 and 1.0 for step mode.
    """

    P2 = 0x0D
    P5 = 0x0E
    P10 = 0x0F
    P30 = 0x10
    P60 = 0x1A
    P100 = 0x1B
    LEAD = 0x1C


#: Step-mode increment for each knob position, in METRES (the gantry API takes
#: millimetres). Positions not listed have no step and must not move anything.
STEP_SIZE_M = {
    SpeedKnob.P2: 0.001,
    SpeedKnob.P5: 0.01,
    SpeedKnob.P10: 0.1,
    SpeedKnob.P30: 1.0,
}


class DisplayMode(IntEnum):
    """Mode label shown on the pendant LCD. The host chooses it, not the pendant.

    The LCD takes no text, only fixed labels. There is also MPG (2), left out
    because it does not appear together with X1, Y1, Z1 (seen 2026-12-30).
    """

    CON = 0
    STEP = 1
    PERCENT = 3  #: no word, only the percentage
    RESET = 0x40


class DisconnectReason(Enum):
    """Why the driver stopped trusting the pendant."""

    PENDANT_LOST = "pendant reported power or link loss"
    READ_ERROR = "read from receiver failed"
    WRITE_ERROR = "write to receiver failed"


@dataclass(frozen=True)
class Connected:
    """A report arrived from a pendant that was not connected before."""


@dataclass(frozen=True)
class Disconnected:
    """The pendant can no longer be trusted.

    Buttons held at this moment get no ButtonReleased: nobody saw them released.
    """

    reason: DisconnectReason
    detail: str = ""


@dataclass(frozen=True)
class ButtonPressed:
    """A button went down."""

    button: Button


@dataclass(frozen=True)
class ButtonReleased:
    """A button came up."""

    button: Button


@dataclass(frozen=True)
class AxisChanged:
    """The axis knob moved. ``axis`` is "X", "Y", "Z", "A" or None (anything else)."""

    axis: str | None


@dataclass(frozen=True)
class SpeedChanged:
    """The speed knob moved. ``speed`` is None for an unrecognised position."""

    speed: SpeedKnob | None


@dataclass(frozen=True)
class WheelTurned:
    """The handwheel turned by ``ticks`` detents, with the knobs as they were then."""

    ticks: int
    axis: str | None
    speed: SpeedKnob | None


Event = (
    Connected
    | Disconnected
    | ButtonPressed
    | ButtonReleased
    | AxisChanged
    | SpeedChanged
    | WheelTurned
)


class PendantInput(Protocol):
    """What a pendant driver offers, real or fake."""

    @property
    def connected(self) -> bool:
        """True once a report has arrived and no loss has been seen since."""
        ...

    def connect(self) -> None:
        """Open the device."""
        ...

    def disconnect(self) -> None:
        """Close the device."""
        ...

    def read(self, timeout_s: float) -> list[Event]:
        """Return the events seen within ``timeout_s``; empty means nothing new."""
        ...

    def write_display(
        self,
        mode: DisplayMode,
        coordinates: Sequence[float],
        numbered: bool = False,
        feed: int = 0,
    ) -> bool:
        """Show a mode label and three coordinates. False if it could not be sent.

        ``numbered`` names the rows X1, Y1, Z1 instead of X, Y, Z. ``feed`` is
        shown only on the "F:" screen, which the pendant brings up by itself.
        """
        ...
