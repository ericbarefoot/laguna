"""Water-level sensing: the abstract interface and the SAFL MQTT implementation.

Readings are water-surface elevations in mm. They rise as the water rises.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Any, Dict, Optional
import logging

from ..mqtt import MqttSubscriber
from ..subsystem_logging import SubsystemLogging

if TYPE_CHECKING:
    from ..config import Config

logger = logging.getLogger(__name__)


class WaterLevelSensor(ABC):
    """Interface for a water-level sensor.

    The safety verbs do nothing, because a level sensor drives no hardware.

    Attributes:
        subsystem_name: `"gauge"`, the attribute name on `FlumeLab`.
    """

    subsystem_name = "gauge"

    @abstractmethod
    def connect(self) -> bool:
        """Open the connection to the sensor.

        Returns:
            True if the sensor is ready to read.
        """
        ...

    @abstractmethod
    def disconnect(self) -> None:
        """Close the connection and release what it held."""
        ...

    @abstractmethod
    def read_mm(self) -> float:
        """Return the water-surface elevation.

        Returns:
            Elevation in mm.
        """
        ...

    @abstractmethod
    def get_status(self) -> Dict[str, Any]:
        """Report connection state and the latest reading.

        Returns:
            Status dict. The keys depend on the implementation.
        """
        ...

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # A water-level sensor is passive: it drives nothing and starts nothing.
    # Scheduled reads stop when FlumeLab halts the scheduler ahead of these
    # calls, and an in-flight read is a single bounded request with no state
    # worth discarding. The verbs exist so a halt is uniform across the rig
    # and so a missing verb in the event log means a real gap, not this.

    def pause(self) -> Optional[str]:
        """Do nothing; the sensor is passive.

        Returns:
            None.
        """
        return None

    def resume(self) -> Optional[str]:
        """Do nothing; the sensor is passive.

        Returns:
            None.
        """
        return None

    def stop(self) -> Optional[str]:
        """Do nothing; the sensor is passive.

        Returns:
            None.
        """
        return None

    def estop(self) -> Optional[str]:
        """Do nothing; the sensor is passive.

        Returns:
            None.
        """
        return None


class SaflWaterLevelSensor(WaterLevelSensor, SubsystemLogging):
    """Massa ultrasonic gauge, read through the confluence node over MQTT.

    The sensor looks down and measures the distance to the water. Elevation is
    `offset_mm` minus that distance. The confluence node polls the sensor and
    publishes on its own schedule, so a read returns the newest published sample
    and does not trigger a measurement.

    Attributes:
        log_level: Level of the operational log for this subsystem.
        event_log_verbosity: Least severe level written to the event log.
    """

    def __init__(self, config: Dict[str, Any], mqtt_subscriber: MqttSubscriber):
        """Configure the gauge without connecting.

        Args:
            config: The `gauge` config section. Reads `topic`, `sensor_index`
                (which sensor in the message's arrays), `offset_mm` (elevation in mm
                that matches zero distance), `max_null_readings`, `log_level`,
                `event_log_verbosity` and `simulated`.
            mqtt_subscriber: MQTT client for the confluence broker. This object
                connects it and disconnects it.
        """
        self._topic = config.get("topic", "SAFL Confluence Node 1/Massa_Ultrasonic")
        self._sensor_index = int(config.get("sensor_index", 0))
        self._offset_mm = config.get("offset_mm", 0.0)
        self.log_level = config.get("log_level", "INFO")
        self.event_log_verbosity = config.get("event_log_verbosity", "INFO")
        self._simulated = config.get("simulated", False)
        self._mqtt = mqtt_subscriber
        self._is_connected = False
        self._last_read: Optional[Dict[str, Any]] = None
        self._max_null_readings = int(config.get("max_null_readings", 3))
        self._null_count = 0

    @classmethod
    def from_config(cls, config: "Config") -> "SaflWaterLevelSensor":
        """Build a gauge from the lab config, with its own MQTT client.

        If the `gauge` section has no `topic`, it is derived from `mqtt.node_name`.

        Args:
            config: Lab config with `gauge` and `mqtt` sections.

        Returns:
            An unconnected sensor.
        """
        mqtt_config = config.get("mqtt")
        node_name = mqtt_config.get("node_name", "SAFL Confluence Node 1")
        section = dict(config.get("gauge"))
        section.setdefault("topic", f"{node_name}/Massa_Ultrasonic")
        mqtt_subscriber = MqttSubscriber(mqtt_config)
        return cls(section, mqtt_subscriber)

    def connect(self) -> bool:
        """Connect to the broker and subscribe to the sensor topic.

        Blocks until the broker handshake completes or times out. It does not check
        that the sensor is publishing.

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
        self._mqtt.subscribe(self._topic)
        self._is_connected = True
        return True

    def disconnect(self) -> None:
        """Disconnect from the broker. Safe to call when already disconnected."""
        if self._simulated:
            self._is_connected = False
            return
        self._mqtt.disconnect()
        self._is_connected = False

    def _poll(self) -> None:
        """Take in every buffered message and keep the newest valid sample.

        A null distance means no echo. It adds to the count of consecutive nulls and
        leaves the last good sample in place. A valid sample resets the count.
        Malformed messages are logged and skipped.
        """
        for msg in self._mqtt.drain(self._topic):
            try:
                dist_mm = msg["dist_mm"][self._sensor_index]
                temperature_c = msg["massa temperature"][self._sensor_index]
                signal_strength = msg["signal_strength"][self._sensor_index]
            except (KeyError, IndexError, TypeError):
                logger.warning("Malformed Massa_Ultrasonic message on %s: %r", self._topic, msg)
                continue
            if dist_mm is None:
                self._null_count += 1
                logger.warning(
                    "Massa distance is null on %s (sensor_index=%s), %d in a row",
                    self._topic,
                    self._sensor_index,
                    self._null_count,
                )
                continue
            self._null_count = 0
            self._last_read = {
                "dist_mm": dist_mm,
                "temperature_c": temperature_c,
                "signal_strength": signal_strength,
            }

    def read_mm(self) -> float:
        """Return the newest water-surface elevation.

        The value may be old: nothing checks the age of the last sample if the
        confluence node stops publishing.

        Returns:
            Elevation in mm. NaN when simulated.

        Raises:
            RuntimeError: If no reading has arrived yet, or if the last
                `max_null_readings` messages all had no echo.
        """
        if self._simulated:
            return float("nan")
        self._poll()
        if self._null_count >= self._max_null_readings:
            # A held value would put a flat line in the record while the
            # water may be moving; a gap is the honest result.
            raise RuntimeError(
                f"{self.__class__.__name__}: no echo in the last {self._null_count} "
                f"messages on {self._topic!r}"
            )
        if self._last_read is None:
            raise RuntimeError(
                f"{self.__class__.__name__}: no reading received yet on {self._topic!r}"
            )
        elevation_mm = float(self._offset_mm) - float(self._last_read["dist_mm"])
        # Operational log only, not the archival event log — a reading
        # measures the experiment's state without changing it, so it's
        # data, not a "step taken." A caller polling this on a schedule
        # that wants specific readings archived as milestones can do so
        # explicitly via lab.log_note() or runner.py's log_as_event opt-in
        # — see laguna.subsystem_logging's module docstring.
        logger.info("read_mm: elevation_mm=%.2f", elevation_mm)
        return elevation_mm

    def read_mm_smoothed(self) -> float:
        """Return NaN. Smoothing is not implemented.

        Returns:
            Always NaN.
        """
        return float("nan")

    def get_status(self) -> Dict[str, Any]:
        """Report connection state and the newest sample.

        Returns:
            Dict with `is_connected`, `elevation_mm` (mm), `temperature_c` (°C) and
            `signal_strength`. Values are None until a sample arrives.
            `elevation_mm` is also None after `max_null_readings` messages in a row
            without an echo, and NaN when simulated and connected.
        """
        if self._simulated:
            return {
                "is_connected": self._is_connected,
                "elevation_mm": float("nan") if self._is_connected else None,
                "temperature_c": None,
                "signal_strength": None,
            }
        if self._is_connected:
            self._poll()
        elevation_mm = None
        temperature_c = None
        signal_strength = None
        if self._last_read is not None:
            if self._null_count < self._max_null_readings:
                elevation_mm = float(self._offset_mm) - float(self._last_read["dist_mm"])
            temperature_c = self._last_read.get("temperature_c")
            signal_strength = self._last_read.get("signal_strength")
        return {
            "is_connected": self._is_connected,
            "elevation_mm": elevation_mm,
            "temperature_c": temperature_c,
            "signal_strength": signal_strength,
        }
