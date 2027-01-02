"""Weir control: the abstract interface and the SAFL MQTT implementation.

The weir is the flume's tailgate. Raising or lowering it sets the
downstream water level. All elevations are in mm and velocities in mm/s.
"""

from __future__ import annotations

import time
from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Any, Dict, Optional
import logging

from ..mqtt import MqttSubscriber, RequestTimeout, request
from ..subsystem_logging import SubsystemLogging

if TYPE_CHECKING:
    from ..config import Config

logger = logging.getLogger(__name__)


class WeirController(ABC):
    """Interface for a motorised weir.

    Subclasses drive one kind of hardware. Positions are elevations in mm and
    velocities are in mm/s, whatever the hardware uses internally.

    Attributes:
        subsystem_name: `"weir"`, the attribute name on `FlumeLab`.
    """

    subsystem_name = "weir"

    @abstractmethod
    def connect(self) -> bool:
        """Open the connection to the weir.

        Returns:
            True if the weir is ready to take commands.
        """
        ...

    @abstractmethod
    def disconnect(self) -> None:
        """Close the connection and release what it held."""
        ...

    @abstractmethod
    def set_elevation(self, mm: float) -> None:
        """Declare the weir's current elevation without moving it.

        Use `go_to_elevation()` to move.

        Args:
            mm: Elevation the weir is at now, in mm.
        """
        ...

    @abstractmethod
    def go_to_elevation(self, mm: float) -> bool:
        """Command a move to an elevation.

        Warning:
            This moves the weir.

        Args:
            mm: Target elevation in mm.

        Returns:
            True if the hardware accepted the move. Accepted does not mean finished;
            use `wait_for_move()`.
        """
        ...

    @abstractmethod
    def get_elevation(self) -> float:
        """Read the current elevation.

        Returns:
            Elevation in mm.
        """
        ...

    @abstractmethod
    def set_velocity(self, mm_per_sec: float) -> None:
        """Set the speed used for later moves.

        Args:
            mm_per_sec: Speed in mm/s.
        """
        ...

    @abstractmethod
    def get_velocity(self) -> float:
        """Read the speed used for moves.

        Returns:
            Speed in mm/s.
        """
        ...

    @abstractmethod
    def enable(self) -> None:
        """Energise the motor drive."""
        ...

    @abstractmethod
    def disable(self) -> None:
        """De-energise the motor drive, so the weir can be moved by hand."""
        ...

    @abstractmethod
    def wait_for_move(self, timeout: float = 30.0) -> None:
        """Block until the commanded move finishes.

        Args:
            timeout: Longest wait in seconds.
        """
        ...

    @abstractmethod
    def clear_faults(self) -> bool:
        """Clear latched motor faults.

        Returns:
            True if the faults were cleared.
        """
        ...

    @abstractmethod
    def home(self) -> bool:
        """Run the homing routine.

        Warning:
            This moves the weir to its limit switch.

        Returns:
            True if homing succeeded.
        """
        ...

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # The weir holds its elevation mechanically, so every tier reduces to the
    # same action: halt any in-progress move. All four verbs must return a
    # note about anything a human needs to know, or None, and never raise.

    @abstractmethod
    def pause(self) -> Optional[str]:
        """Halt any move in progress.

        Returns:
            A note for the operator if something needs attention, otherwise None.
        """
        ...

    @abstractmethod
    def resume(self) -> Optional[str]:
        """End a pause without restarting any move.

        Returns:
            A note for the operator if something needs attention, otherwise None.
        """
        ...

    @abstractmethod
    def stop(self) -> Optional[str]:
        """Halt any move in progress.

        Returns:
            A note for the operator if something needs attention, otherwise None.
        """
        ...

    @abstractmethod
    def estop(self) -> Optional[str]:
        """Halt any move in progress.

        Returns:
            A note for the operator if something needs attention, otherwise None.
        """
        ...

    @abstractmethod
    def get_status(self) -> Dict[str, Any]:
        """Report connection state and the latest readings.

        Returns:
            Status dict. The keys depend on the implementation.
        """
        ...


class SaflWeirController(WeirController, SubsystemLogging):
    """Weir driven by a Teknic ClearCore, reached through the confluence node.

    The confluence node owns the serial link to the ClearCore. This class talks
    to the node over MQTT. Status messages stream in on one topic, and commands
    go out as requests that wait for a matching reply, so a return value means
    the node answered and not just that a message was published.

    Elevations and velocities are passed through in mm and mm/s. The ClearCore
    firmware converts them to motor steps.

    Attributes:
        log_level: Level of the operational log for this subsystem.
        event_log_verbosity: Least severe level written to the event log.
        POSITION_TOLERANCE_MM: How close to the target counts as arrived, in mm.
        SPARSE_POLL_INTERVAL_S: Time between position checks, in seconds.
        PREDICTED_SLEEP_FRACTION: Share of the predicted move time to sleep
            before the first position check.
    """

    def __init__(self, config: Dict[str, Any], mqtt_subscriber: MqttSubscriber):
        """Configure the weir without connecting.

        Args:
            config: The `weir` config section. Reads `topic_status`,
                `topic_commands`, `topic_replies`, `command_timeout_s` (s),
                `home_offset_mm` (mm), `log_level`, `event_log_verbosity` and
                `simulated`.
            mqtt_subscriber: MQTT client for the confluence broker. This object
                connects it and disconnects it.
        """
        self._status_topic = config.get("topic_status", "SAFL Confluence Node 1/weir")
        self._commands_topic = config.get(
            "topic_commands", "SAFL Confluence Node 1/weir/commands"
        )
        self._replies_topic = config.get(
            "topic_replies", "SAFL Confluence Node 1/weir/replies"
        )
        self._command_timeout_s = config.get("command_timeout_s", 5.0)
        self._home_offset_mm = config.get("home_offset_mm", 0.0)
        self.log_level = config.get("log_level", "INFO")
        self.event_log_verbosity = config.get("event_log_verbosity", "INFO")
        self._simulated = config.get("simulated", False)
        self._mqtt = mqtt_subscriber
        self._is_connected = False
        self._velocity_mm_per_sec = float("nan")
        self._target_mm: Optional[float] = None
        self._move_start_mm: Optional[float] = None

    @classmethod
    def from_config(cls, config: "Config") -> "SaflWeirController":
        """Build a weir from the lab config, with its own MQTT client.

        Topics that the `weir` section leaves out are derived from
        `mqtt.node_name`.

        Args:
            config: Lab config with `weir` and `mqtt` sections.

        Returns:
            An unconnected controller.
        """
        mqtt_config = config.get("mqtt")
        node_name = mqtt_config.get("node_name", "SAFL Confluence Node 1")
        section = dict(config.get("weir"))
        section.setdefault("topic_status", f"{node_name}/weir")
        section.setdefault("topic_commands", f"{node_name}/weir/commands")
        section.setdefault("topic_replies", f"{node_name}/weir/replies")
        mqtt_subscriber = MqttSubscriber(mqtt_config)
        return cls(section, mqtt_subscriber)

    def connect(self) -> bool:
        """Connect to the broker and subscribe to the status and reply topics.

        Blocks until the broker handshake completes or times out. It does not check
        that the confluence node or the ClearCore is alive.

        Returns:
            True if the broker connection is up, or if simulated.
        """
        if self._simulated:
            self._is_connected = True
            return True
        if not self._mqtt._is_connected:
            ok = self._mqtt.connect()
            if not ok or not self._mqtt.wait_until_connected():
                return False
        self._mqtt.subscribe(self._status_topic)
        self._mqtt.subscribe(self._replies_topic)
        self._is_connected = True
        return True

    def disconnect(self) -> None:
        """Disconnect from the broker. Safe to call when already disconnected.

        A move in progress is not halted.
        """
        if self._simulated:
            self._is_connected = False
            return
        self._mqtt.disconnect()
        self._is_connected = False

    def _require_connected(self) -> None:
        """Check that the weir is connected.

        Raises:
            RuntimeError: If it is not.
        """
        if not self._is_connected:
            raise RuntimeError(f"{self.__class__.__name__} is not connected")

    def _command(
        self, command: str, args: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None
    ) -> Dict[str, Any]:
        """Send one command to the confluence node and wait for its reply.

        Args:
            command: Command name the node understands, such as `"stop"`.
            args: Command arguments.
            timeout: Longest wait for the reply in seconds. Defaults to
                `command_timeout_s`.

        Returns:
            The reply. When simulated, a fixed reply that reports success.

        Raises:
            RequestTimeout: If no reply arrives in time.
        """
        if self._simulated:
            return {"ok": True, "accepted": True}
        return request(
            self._mqtt,
            self._commands_topic,
            self._replies_topic,
            command,
            args,
            timeout=timeout if timeout is not None else self._command_timeout_s,
        )

    def set_elevation(self, mm: float) -> None:
        """Tell the firmware what elevation the weir is at now.

        This commands no motion. Use `go_to_elevation()` to move.

        Args:
            mm: Current elevation in mm.

        Raises:
            RuntimeError: If not connected.
            RequestTimeout: If the confluence node does not reply.
        """
        self._require_connected()
        self._command("set_position", {"mm": mm})

    def go_to_elevation(self, mm: float) -> bool:
        """Command an absolute move and return without waiting for it.

        The attempt is written to the event log whether or not it was accepted,
        unless the node did not reply.

        Warning:
            This moves the weir. A False return after a missing reply does not prove
            that the weir stayed still; the command may have arrived.

        Args:
            mm: Target elevation in mm.

        Returns:
            True if the move was accepted. False if it was refused, or if the
            confluence node did not reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        start_mm = self.get_elevation()
        try:
            reply = self._command("move_absolute", {"mm": mm})
        except RequestTimeout:
            logger.error("go_to_elevation(%.2f): no reply from confluence node", mm)
            return False
        accepted = bool(reply.get("accepted", False))
        if accepted:
            self._target_mm = mm
            self._move_start_mm = start_mm
            if not self._simulated:
                # Discard any status message still buffered from before this
                # move was commanded — belt-and-suspenders against
                # wait_for_move() reading a position left over from an
                # unrelated older command.
                self._mqtt.drain(self._status_topic)
        self.log_event("go_to_elevation", target_mm=f"{mm:.2f}")
        return accepted

    def get_elevation(self) -> float:
        """Return the elevation from the latest status message.

        This does not poll the hardware, so the value is as old as that message.

        Returns:
            Elevation in mm. NaN when simulated, or if no status has arrived.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        if self._simulated:
            return float("nan")
        status = self._mqtt.get_latest(self._status_topic)
        if status is None:
            return float("nan")
        return float(status.get("elevation_mm", float("nan")))

    def set_velocity(self, mm_per_sec: float) -> None:
        """Set the speed for later moves.

        If the node does not reply, this logs a warning and still remembers the
        value, so `wait_for_move()` may then predict the wrong duration.

        Args:
            mm_per_sec: Speed in mm/s.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        try:
            self._command("set_velocity", {"mm_per_sec": mm_per_sec})
        except RequestTimeout:
            logger.warning("set_velocity(%.2f): no reply from confluence node", mm_per_sec)
        self._velocity_mm_per_sec = mm_per_sec

    def get_velocity(self) -> float:
        """Return the speed setpoint from the latest status message.

        Returns:
            Speed in mm/s. Falls back to the last value given to `set_velocity()`
            when no status carries one. NaN when simulated, or if neither is known.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        if self._simulated:
            return float("nan")
        status = self._mqtt.get_latest(self._status_topic)
        if status is None or status.get("velocity_setpoint") is None:
            return self._velocity_mm_per_sec
        return float(status["velocity_setpoint"])

    def enable(self) -> None:
        """Energise the motor drive. Logs a warning if the node does not reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        try:
            self._command("enable")
        except RequestTimeout:
            logger.warning("enable(): no reply from confluence node")

    def disable(self) -> None:
        """De-energise the motor drive. Logs a warning if the node does not reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        try:
            self._command("disable")
        except RequestTimeout:
            logger.warning("disable(): no reply from confluence node")

    #: How close elevation_mm must get to the commanded target for
    #: wait_for_move() to consider the move finished.
    POSITION_TOLERANCE_MM = 0.5

    #: Steady-state polling interval once past the predicted-finish sleep.
    #: Matches confluence's own status-publish interval (0.5s) — polling
    #: faster than the source republishes just re-reads the same message.
    #: Same value/rationale as SPARSE_POLL_INTERVAL_S in
    #: robot.macron.commands (see that module's "Move-completion polling"
    #: note): tight polling has been observed to destabilize motion
    #: controllers on this project's hardware, so sparse-by-default is the
    #: house pattern, not just an optimization here.
    SPARSE_POLL_INTERVAL_S = 0.5

    #: Fraction of the move's predicted duration to sleep through before
    #: the first status check. Below 1.0 so a slightly-optimistic
    #: prediction (accel/decel isn't modeled) still lands the first poll
    #: before completion rather than long after it.
    PREDICTED_SLEEP_FRACTION = 0.85

    def wait_for_move(self, timeout: float = 30.0) -> None:
        """Block until the weir reaches the last commanded elevation.

        Arrival is judged by position, within `POSITION_TOLERANCE_MM`, and not by
        the motor's moving flag, which can still read False just after a move is
        accepted. The method sleeps through most of the predicted move time, then
        checks the latest status every `SPARSE_POLL_INTERVAL_S`.

        A timeout logs a warning and returns normally. Check `get_elevation()` if
        it matters that the weir arrived. Returns at once when simulated.

        Args:
            timeout: Longest wait in seconds.

        Raises:
            RuntimeError: If not connected, or if no move has been accepted yet.
        """
        self._require_connected()
        if self._simulated:
            return
        if self._target_mm is None:
            raise RuntimeError("wait_for_move() called before any go_to_elevation()")

        predicted_s = 0.0
        start_mm = self._move_start_mm
        velocity = self._velocity_mm_per_sec
        if start_mm == start_mm and velocity == velocity and velocity > 0:  # neither is NaN
            predicted_s = abs(self._target_mm - start_mm) / velocity

        deadline = time.monotonic() + timeout
        initial_sleep = max(0.0, min(predicted_s * self.PREDICTED_SLEEP_FRACTION, timeout))
        if initial_sleep > 0:
            time.sleep(initial_sleep)

        while time.monotonic() < deadline:
            status = self._mqtt.get_latest(self._status_topic)
            if status is not None:
                elevation = status.get("elevation_mm")
                if elevation is not None and abs(elevation - self._target_mm) <= self.POSITION_TOLERANCE_MM:
                    return
            time.sleep(self.SPARSE_POLL_INTERVAL_S)
        logger.warning("wait_for_move: timed out after %.1fs", timeout)

    def clear_faults(self) -> bool:
        """Clear latched ClearCore motor faults.

        Returns:
            True if the node reported success. False if it reported failure or did
            not reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        try:
            reply = self._command("clear_faults")
        except RequestTimeout:
            logger.error("clear_faults(): no reply from confluence node")
            return False
        return bool(reply.get("ok", True))

    def home(self) -> bool:
        """Home the weir and wait for the result.

        Sends the configured `home_offset_mm`. Waits at least 30 s for the reply,
        because homing travels to the limit switch first.

        Warning:
            This moves the weir. A False return after a missing reply does not prove
            that the weir stopped.

        Returns:
            True if the node reported success. False if it reported failure or did
            not reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        try:
            reply = self._command(
                "home", {"home_offset_mm": self._home_offset_mm},
                timeout=max(30.0, self._command_timeout_s),
            )
        except RequestTimeout:
            logger.error("home(): no reply from confluence node")
            return False
        return bool(reply.get("ok", False))

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------

    def _halt(self) -> Optional[str]:
        """Send the stop command. Never raises.

        Only the absence of a reply counts as a failure. A reply that reports an
        error is not checked.

        Returns:
            None if the node replied. Otherwise a note that the weir may still be
            moving.
        """
        try:
            self._require_connected()
            self._command("stop")
        except Exception as exc:
            logger.error("Could not halt the weir: %s", exc)
            return f"weir may still be moving: {exc}"
        return None

    def pause(self) -> Optional[str]:
        """Halt any move in progress. Never raises.

        Returns:
            A note if the weir may still be moving, otherwise None.
        """
        return self._halt()

    def resume(self) -> Optional[str]:
        """Do nothing. A halted move is not restarted.

        Returns:
            None.
        """
        return None

    def stop(self) -> Optional[str]:
        """Halt any move in progress. Never raises.

        Returns:
            A note if the weir may still be moving, otherwise None.
        """
        return self._halt()

    def estop(self) -> Optional[str]:
        """Halt any move in progress. Never raises.

        This sends the same command as `stop()` and does not cut motor power.

        Returns:
            A note if the weir may still be moving, otherwise None.
        """
        return self._halt()

    def get_status(self) -> Dict[str, Any]:
        """Report the latest status message without contacting the hardware.

        Returns:
            Dict with `is_connected` and `elevation_mm` (mm, None if unknown, NaN
            when simulated). When connected it also has `motor`, the whole status
            message from the confluence node.
        """
        if not self._is_connected:
            return {"is_connected": False, "elevation_mm": None}
        if self._simulated:
            return {"is_connected": True, "elevation_mm": float("nan"), "motor": {}}
        status = self._mqtt.get_latest(self._status_topic) or {}
        return {
            "is_connected": self._is_connected,
            "elevation_mm": status.get("elevation_mm"),
            "motor": status,
        }
