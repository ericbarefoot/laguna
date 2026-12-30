"""The pendant as a FlumeLab subsystem: ``lab.add("joystick")`` (laguna#77).

Connecting makes the safety buttons live and nothing more. Moving the gantry
from the pendant always takes a separate ``lab.joystick.arm()`` by a person, and
then Macro-1 on the pendant.
"""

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
    """Owns the pendant and the step-jog controller for the lab it is added to."""

    subsystem_name = "joystick"

    def __init__(self, config: dict[str, Any]) -> None:
        """Read the ``joystick:`` config section. Touches no hardware.

        Args:
            config: ``speed_mm_s`` and ``max_speed_mm_s`` are required: they
                are motion limits, so there is no built-in default. Optional:
                ``inverted_axes``, ``connect_timeout_s``, ``simulated``.

        Raises:
            ValueError: A speed is missing.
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
        """Build from the lab config's ``joystick:`` section."""
        return cls(config.get(cls.subsystem_name))

    def attach_lab(self, lab: Any) -> None:
        """Remember the lab whose gantry is moved and which the buttons halt."""
        self._lab = lab

    def connect(self) -> bool:
        """Open the pendant receiver and make the safety buttons live. Never arms.

        Returns:
            False, with the reason logged, if the lab has no gantry or the
            receiver was not found.

        Raises:
            ValueError: A configured speed or inverted axis is invalid.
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
        """Disarm, stop polling and release the receiver. The buttons then do nothing."""
        jog, self._jog = self._jog, None
        if jog is not None:
            jog.close()
        self.pendant.disconnect()

    @property
    def armed(self) -> bool:
        """True while Macro-1 on the pendant may start manual mode."""
        return self._jog is not None and self._jog.armed

    @property
    def manual(self) -> bool:
        """True while the pendant is in manual mode."""
        return self._jog is not None and self._jog.manual

    def arm(self) -> None:
        """Let the operator move the gantry with Macro-1, **without fence checks**.

        Good until a stop, an e-stop, ``safe_mode`` or ``disarm()``; pauses
        and experiments do not end it.

        Raises:
            RuntimeError: Not connected, or a precondition is not met; see
                ``StepJogController.arm()``.
        """
        if self._jog is None:
            raise RuntimeError("pendant not armed: joystick is not connected")
        self._jog.arm()

    def disarm(self) -> None:
        """End manual mode, forbid it, and restore soft limits."""
        if self._jog is not None:
            self._jog.disarm()

    def stop(self) -> None:
        """Disarm without waiting for anything; the lab halts the gantry itself.

        A halt must not queue behind the pendant's polling, so soft limits are
        restored on the next poll, unless the gantry's own halt does it first.
        """
        if self._jog is not None:
            self._jog.request_disarm("the rig was halted")

    estop = stop

    def pause(self) -> None:
        """End manual mode without waiting, unless the pendant's own Start/Pause did this."""
        if self._jog is not None:
            self._jog.note_pause()

    def resume(self) -> None:
        """Do nothing: only Macro-1 starts manual mode."""

    def release(self) -> None:
        """Give the gantry back before an experiment starts or resumes.

        Raises:
            RuntimeError: See ``StepJogController.release()``.
        """
        if self._jog is not None:
            self._jog.release()

    def get_status(self) -> dict[str, Any]:
        """Return the connection state plus, once connected, the step-jog state."""
        status: dict[str, Any] = {
            "subsystem": self.subsystem_name,
            "is_connected": self._jog is not None,
            "pendant_reporting": self.pendant.connected,
            "armed": False,
        }
        if self._jog is not None:
            status |= self._jog.get_status()
        return status
