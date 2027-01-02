"""Pendant input events, and the interface of a pendant driver.

Drivers only report what the operator did. They never move anything.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, IntEnum
from typing import Protocol, Sequence


class Button(IntEnum):
    """Buttons of the pendant. The values are the codes it sends."""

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
    """Positions of the speed knob. The values are the codes it sends.

    Names give the percentage printed on the knob. In step mode, the first four
    positions choose the step size in `STEP_SIZE_M`.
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
    """Mode labels that the pendant's screen can show.

    The computer chooses the label. The screen cannot show other text.
    """

    CON = 0
    STEP = 1
    PERCENT = 3  #: no word, only the percentage
    RESET = 0x40


class DisconnectReason(Enum):
    """Why the pendant counts as disconnected."""

    PENDANT_LOST = "pendant reported power or link loss"
    READ_ERROR = "read from receiver failed"
    WRITE_ERROR = "write to receiver failed"


@dataclass(frozen=True)
class Connected:
    """The pendant sent its first report since it was last lost."""


@dataclass(frozen=True)
class Disconnected:
    """The pendant was lost.

    Buttons held at that moment get no `ButtonReleased`.

    Attributes:
        reason: Kind of failure.
        detail: Error text, if there is any.
    """

    reason: DisconnectReason
    detail: str = ""


@dataclass(frozen=True)
class ButtonPressed:
    """A button went down.

    Attributes:
        button: The button.
    """

    button: Button


@dataclass(frozen=True)
class ButtonReleased:
    """A button came up.

    Attributes:
        button: The button.
    """

    button: Button


@dataclass(frozen=True)
class AxisChanged:
    """The axis knob was turned.

    Attributes:
        axis: `"X"`, `"Y"`, `"Z"` or `"A"`. None for any other position.
    """

    axis: str | None


@dataclass(frozen=True)
class SpeedChanged:
    """The speed knob was turned.

    Attributes:
        speed: The new position, or None if it is unknown.
    """

    speed: SpeedKnob | None


@dataclass(frozen=True)
class WheelTurned:
    """The handwheel was turned.

    Attributes:
        ticks: Number of clicks. Negative in the other direction.
        axis: Position of the axis knob at that moment.
        speed: Position of the speed knob at that moment.
    """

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
    """Interface of a pendant driver."""

    @property
    def connected(self) -> bool:
        """Whether the pendant has reported and has not been lost since."""
        ...

    def connect(self) -> None:
        """Open the device."""
        ...

    def disconnect(self) -> None:
        """Close the device."""
        ...

    def read(self, timeout_s: float) -> list[Event]:
        """Return new input.

        Args:
            timeout_s: Longest time to wait for input, in seconds.

        Returns:
            Events in order. Empty if nothing happened.
        """
        ...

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
            coordinates: Three values.
            numbered: If True, name the rows X1, Y1 and Z1 instead of X, Y and Z.
            feed: Whole number for the feed rate screen.

        Returns:
            True if it was sent.
        """
        ...
