"""The wireless pendant as a laguna subsystem."""

from __future__ import annotations

import logging
from typing import Any

from ..config import Config
from .events import PendantInput
from .fake import FakePendant
from .step_jog import StepJogController
from .whb04b import Whb04bPendant

logger = logging.getLogger(__name__)


class JoystickSubsystem:
    """Pendant that moves the gantry by hand and can halt the rig.

    Add the gantry to the lab first. The safety buttons work from `connect()`. The
    wheel moves nothing until `arm()` has been called and Macro-1 pressed.

    Warning:
        Pendant steps are not checked against the exclusion zones (fences).

    Example:
        >>> lab.add("gantry")
        >>> lab.add("joystick")
        >>> lab.connect_all()
        >>> lab.joystick.arm()

    Attributes:
        subsystem_name: `"joystick"`.
        pendant: Pendant driver. A `FakePendant` when simulated.
    """

    subsystem_name = "joystick"

    def __init__(self, config: dict[str, Any]) -> None:
        """Configure the pendant without connecting.

        Args:
            config: Settings. `speed_mm_s` and `max_speed_mm_s` (mm/s) are required.
                Optional are `inverted_axes`, `connect_timeout_s` (default 25) and
                `simulated`.

        Raises:
            ValueError: If a speed is missing.
        """
        missing = [key for key in ("speed_mm_s", "max_speed_mm_s") if config.get(key) is None]
        if missing:
            raise ValueError(f"joystick config needs {' and '.join(missing)}")
        self._speed = float(config["speed_mm_s"])
        self._max_speed = float(config["max_speed_mm_s"])
        self._inverted = tuple(config.get("inverted_axes") or ())
        #: The pendant driver; a scriptable ``FakePendant`` when simulated.
        self.pendant: PendantInput = (
            FakePendant()
            if config.get("simulated")
            else Whb04bPendant(connect_timeout_s=float(config.get("connect_timeout_s", 25.0)))
        )
        self._lab: Any = None
        self._jog: StepJogController | None = None

    @classmethod
    def from_config(cls, config: Config) -> JoystickSubsystem:
        """Build the subsystem from the lab config.

        Args:
            config: Lab config with a `joystick` section.

        Returns:
            An unconnected subsystem.

        Raises:
            ValueError: If a speed is missing.
        """
        return cls(config.get(cls.subsystem_name))

    def attach_lab(self, lab: Any) -> None:
        """Tell the pendant which lab it belongs to.

        Args:
            lab: The `FlumeLab`.
        """
        self._lab = lab

    def connect(self) -> bool:
        """Find the receiver and start polling. The safety buttons work from here.

        This does not arm the wheel.

        Returns:
            False if the lab has no gantry or the receiver was not found.

        Raises:
            ValueError: If a speed or an inverted axis is invalid.
        """
        if self._jog is not None:
            return True
        gantry = None if self._lab is None else self._lab.get_subsystem("gantry")
        if gantry is None:
            logger.error("The joystick needs a lab with a gantry: lab.add('gantry') first")
            return False
        jog = StepJogController(
            self.pendant,
            gantry,
            speed_mm_s=self._speed,
            max_speed_mm_s=self._max_speed,
            inverted_axes=self._inverted,
            lab=self._lab,
        )
        try:
            self.pendant.connect()
        except TimeoutError as exc:
            logger.error("Pendant NOT connected, its safety buttons are dead: %s", exc)
            return False
        jog.start()
        self._jog = jog
        return True

    def disconnect(self) -> None:
        """Stop polling and close the receiver. The safety buttons no longer work.

        If a step is in progress, the gantry is paused and stays paused.
        """
        jog, self._jog = self._jog, None
        if jog is not None:
            jog.close()
        self.pendant.disconnect()

    @property
    def armed(self) -> bool:
        """Whether Macro-1 on the pendant is allowed to start manual mode."""
        return self._jog is not None and self._jog.armed

    @property
    def manual(self) -> bool:
        """Whether manual mode is on."""
        return self._jog is not None and self._jog.manual

    def arm(self) -> None:
        """Allow the operator to start manual mode with Macro-1.

        See `StepJogController.arm()`.

        Warning:
            Once manual mode is on, each click of the wheel moves the gantry without a
            fence check.

        Raises:
            RuntimeError: If the joystick is not connected or the rig is not ready.
        """
        if self._jog is None:
            raise RuntimeError("pendant not armed: joystick is not connected")
        self._jog.arm()

    def disarm(self) -> None:
        """End manual mode, forbid it, and put back the soft limits."""
        if self._jog is not None:
            self._jog.disarm()

    def stop(self) -> None:
        """Disarm the pendant at the next poll. Never waits.

        This does not stop a step by itself; the gantry's own `stop()` does. The safety
        buttons keep working.
        """
        if self._jog is not None:
            self._jog.request_disarm("the rig was halted")

    estop = stop

    def pause(self) -> None:
        """End manual mode at the next poll. Never waits.

        Does nothing if the pendant's own Start/Pause made the pause.
        """
        if self._jog is not None:
            self._jog.note_pause()

    def resume(self) -> None:
        """Do nothing. Only Macro-1 starts manual mode."""

    def release(self) -> None:
        """Hand the gantry over to an experiment.

        Raises:
            RuntimeError: If a step, the soft limits or the axis speeds could not be
                dealt with.
        """
        if self._jog is not None:
            self._jog.release()

    def get_status(self) -> dict[str, Any]:
        """Report the state of the pendant.

        Returns:
            Dict with `subsystem`, `is_connected` (polling), `pendant_reporting`,
            `armed` and, once connected, the fields of
            `StepJogController.get_status()`.
        """
        status: dict[str, Any] = {
            "subsystem": self.subsystem_name,
            "is_connected": self._jog is not None,
            "pendant_reporting": self.pendant.connected,
            "armed": False,
        }
        if self._jog is not None:
            status |= self._jog.get_status()
        return status
