"""Rangefinder subsystems that poll an AL1342 IO-Link master over HTTP."""

from __future__ import annotations

import logging
import time
from typing import TYPE_CHECKING, Any, Dict, Optional, Tuple

if TYPE_CHECKING:
    from laguna.config import Config

from .al1342 import read_pdin_hex, write_acyclic
from .calibration import LinearCalibration
from .decoders import decode_dp4200_wtt12l_analog_pdin, decode_od2000_pdin

logger = logging.getLogger(__name__)

#: HTTP timeout for the laser write a safety verb issues. Short on purpose:
#: a halt must not sit for the usual 5 s waiting on an unreachable AL1342
#: while other subsystems wait their turn behind it.
SAFETY_WRITE_TIMEOUT_S = 2.0


class RangefinderSubsystem:
    """Base class for a rangefinder behind an AL1342.

    Each `read_mm()` is one HTTP request for the sensor's process data. This
    class does not use the AL1342's MQTT output. Subclasses supply the decoder
    and, where the sensor allows it, the emitter control.

    The safety verbs switch the emitter off. They do not stop a scan; the
    gantry does that.

    Attributes:
        subsystem_name: Config section and `FlumeLab` attribute name.
    """

    subsystem_name = "rangefinder"

    def __init__(self, config: Dict[str, Any]):
        """Configure the sensor without contacting it.

        Args:
            config: Config section. Reads `al1342_host` (needed for real reads),
                `pdin_port` (1 to 8), `offset_mm` (added to every reading, in mm),
                `calibration_file` (a `LinearCalibration` CSV) and `simulated`. A
                `topic` key is ignored with a warning.
        """
        if "topic" in config:
            logger.warning(
                "%s: config key 'topic' is ignored — rangefinders poll the AL1342 over HTTP "
                "and no longer subscribe to MQTT. Remove it from the config.",
                self.subsystem_name,
            )
        self._pdin_port = int(config.get("pdin_port", 1))
        self._offset_mm = float(config.get("offset_mm", 0.0))
        self._al1342_host = config.get("al1342_host")
        self._simulated = config.get("simulated", False)

        calibration_file = config.get("calibration_file")
        self._calibration: Optional[LinearCalibration] = (
            LinearCalibration.from_csv(calibration_file) if calibration_file else None
        )

        self._latest_sample: Optional[Tuple[float, float]] = None  # (wall_time, distance_mm)
        self._sample_count = 0
        self._is_connected = False
        #: Whether *this object* last switched the emitter on. The Pi-side
        #: profiler can also switch it on without telling us, so this only
        #: decides what resume() restores — never whether a halt acts.
        self._laser_on = False
        self._laser_on_before_pause = False

    @classmethod
    def from_config(cls, config: "Config") -> "RangefinderSubsystem":
        """Build the sensor from the lab config.

        Args:
            config: Lab config with a section named after `subsystem_name`.

        Returns:
            An unconnected rangefinder.
        """
        return cls(config.get(cls.subsystem_name))

    # ------------------------------------------------------------------
    # Subsystem lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        """Check the configuration with one reading.

        Returns:
            True if the reading succeeded, or if simulated. False if `al1342_host`
            is missing or the reading failed; the reason is logged.
        """
        if self._simulated:
            self._is_connected = True
            return True
        if not self._al1342_host:
            logger.error(
                "%s: 'al1342_host' is not configured — cannot read the sensor",
                self.subsystem_name,
            )
            return False
        try:
            self.read_mm()
        except Exception as exc:
            logger.error(
                "%s: probe read of AL1342 %s port %d failed: %s",
                self.subsystem_name, self._al1342_host, self._pdin_port, exc,
            )
            return False
        self._is_connected = True
        return True

    def disconnect(self) -> None:
        """Mark the sensor disconnected. The emitter is left as it is."""
        self._is_connected = False

    def get_status(self) -> Dict[str, Any]:
        """Report the last reading without contacting the sensor.

        Returns:
            Dict with `is_connected`, `pdin_port`, `latest_distance_mm` (mm),
            `latest_wall_time` (Unix time) and `sample_count`. The latest values are
            None before the first reading. When simulated, the distance is NaN and
            the time is now.
        """
        if self._simulated:
            return {
                "is_connected": self._is_connected,
                "pdin_port": self._pdin_port,
                "latest_distance_mm": float("nan"),
                "latest_wall_time": time.time(),
                "sample_count": 0,
            }
        wall_time = distance_mm = None
        if self._latest_sample is not None:
            wall_time, distance_mm = self._latest_sample
        return {
            "is_connected": self._is_connected,
            "pdin_port": self._pdin_port,
            "latest_distance_mm": distance_mm,
            "latest_wall_time": wall_time,
            "sample_count": self._sample_count,
        }

    # ------------------------------------------------------------------
    # HTTP access (synchronous — the only way readings are taken)
    # ------------------------------------------------------------------

    def _require_al1342_host(self) -> None:
        if not self._al1342_host:
            raise RuntimeError(
                f"{type(self).__name__} requires 'al1342_host' in config for "
                "on-demand HTTP access (activate/deactivate/read_mm)"
            )

    def activate(self, timeout: float = 5.0) -> None:
        """Do nothing. Subclasses with a controllable emitter switch it on.

        Args:
            timeout: HTTP timeout in seconds.
        """
        pass

    def deactivate(self, timeout: float = 5.0) -> None:
        """Do nothing. Subclasses with a controllable emitter switch it off.

        Args:
            timeout: HTTP timeout in seconds.
        """
        pass

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # A rangefinder is a passive sensor: nothing here moves, and a transect
    # in flight is driven and aborted by the gantry (its pause/stop/estop
    # stops the Pi-side profiler), not by this object. What it does own is
    # the emitter, so every tier reduces to "emitter off". There is no data
    # to discard, so these return a note only when the emitter could not be
    # confirmed off — which a human reading the event log needs to know.

    def _emitter_off(self) -> Optional[str]:
        """Switch the emitter off for a safety verb. Never raises.

        Uses the short `SAFETY_WRITE_TIMEOUT_S`, so an unreachable AL1342 does not
        hold up the rest of a halt.

        Returns:
            None if it worked. Otherwise a note that the emitter state is unknown.
        """
        try:
            self.deactivate(timeout=SAFETY_WRITE_TIMEOUT_S)
        except Exception as exc:
            logger.error("%s: could not switch the emitter off: %s", self.subsystem_name, exc)
            return f"{self.subsystem_name} emitter state unknown — could not switch it off: {exc}"
        self._laser_on = False
        return None

    def pause(self) -> Optional[str]:
        """Switch the emitter off and remember whether this object had it on.

        Returns:
            A note if the emitter could not be switched off, otherwise None.
        """
        self._laser_on_before_pause = self._laser_on
        return self._emitter_off()

    def resume(self) -> Optional[str]:
        """Switch the emitter back on if it was on at the last `pause()`.

        Warning:
            This can turn the laser on.

        Returns:
            A note if the emitter could not be restored, otherwise None.
        """
        if not self._laser_on_before_pause:
            return None
        self._laser_on_before_pause = False
        try:
            self.activate()
        except Exception as exc:
            logger.error("%s: could not restore the emitter: %s", self.subsystem_name, exc)
            return f"{self.subsystem_name} emitter was not restored after pause: {exc}"
        self._laser_on = True
        return None

    def stop(self) -> Optional[str]:
        """Switch the emitter off. A later `resume()` will not restore it.

        Returns:
            A note if the emitter could not be switched off, otherwise None.
        """
        self._laser_on_before_pause = False
        return self._emitter_off()

    def estop(self) -> Optional[str]:
        """Switch the emitter off. A later `resume()` will not restore it.

        Returns:
            A note if the emitter could not be switched off, otherwise None.
        """
        self._laser_on_before_pause = False
        return self._emitter_off()

    def read_mm(self, timeout: float = 5.0) -> float:
        """Take one reading over HTTP.

        With a calibration file, the result is the calibrated height. Without one,
        it is the decoded distance from the sensor. `offset_mm` is added in both
        cases.

        This does not switch the emitter on first.

        Args:
            timeout: HTTP timeout in seconds.

        Returns:
            Reading in mm. NaN when simulated.

        Raises:
            RuntimeError: If `al1342_host` is not configured, or if the AL1342
                reports an error.
            OSError: If the AL1342 cannot be reached.
        """
        if self._simulated:
            return float("nan")
        self._require_al1342_host()
        hex_str = read_pdin_hex(self._al1342_host, self._pdin_port, timeout=timeout)
        decoded = self._decode(hex_str)
        if self._calibration is not None:
            value = self._calibration.apply(self._calibration_raw_value(decoded))
        else:
            value = decoded["distance_mm"]
        distance_mm = value + self._offset_mm
        self._latest_sample = (time.time(), distance_mm)
        self._sample_count += 1
        return distance_mm

    def _calibration_raw_value(self, decoded: Dict[str, Any]) -> float:
        """Pick the decoded value that the calibration takes as input.

        Args:
            decoded: Result of `_decode()`.

        Returns:
            The decoded distance in mm.
        """
        return decoded["distance_mm"]

    # ------------------------------------------------------------------
    # Overridable decode hooks
    # ------------------------------------------------------------------

    def _decode(self, hex_str: str) -> Dict[str, Any]:
        """Decode process data. Subclasses override this for their sensor.

        Args:
            hex_str: Process data as hex.

        Returns:
            Decoded fields, including `distance_mm`. The base class assumes the
            OD2000 layout.
        """
        return decode_od2000_pdin(hex_str)


class OD2000Rangefinder(RangefinderSubsystem):
    """SICK OD2000 laser displacement sensor connected over IO-Link.

    Attributes:
        subsystem_name: `"od2000"`.
    """

    subsystem_name = "od2000"

    def _decode(self, hex_str: str) -> Dict[str, Any]:
        """Decode OD2000 process data.

        Args:
            hex_str: Process data as hex.

        Returns:
            See `decode_od2000_pdin()`.
        """
        return decode_od2000_pdin(hex_str)

    def activate(self, timeout: float = 5.0) -> None:
        """Switch the laser on.

        Writes `00` to IO-Link parameter 97. Writes nothing when simulated.

        Args:
            timeout: HTTP timeout in seconds.

        Raises:
            RuntimeError: If `al1342_host` is not configured, or if the AL1342
                rejects the write.
            OSError: If the AL1342 cannot be reached.
        """
        if not self._simulated:
            self._require_al1342_host()
            write_acyclic(
                self._al1342_host, self._pdin_port, index=97, subindex=0, value="00",
                timeout=timeout,
            )
        self._laser_on = True

    def deactivate(self, timeout: float = 5.0) -> None:
        """Switch the laser off.

        Writes `01` to IO-Link parameter 97. Writes nothing when simulated.

        Args:
            timeout: HTTP timeout in seconds.

        Raises:
            RuntimeError: If `al1342_host` is not configured, or if the AL1342
                rejects the write.
            OSError: If the AL1342 cannot be reached.
        """
        if not self._simulated:
            self._require_al1342_host()
            write_acyclic(
                self._al1342_host, self._pdin_port, index=97, subindex=0, value="01",
                timeout=timeout,
            )
        self._laser_on = False


class WTT12LRangefinder(RangefinderSubsystem):
    """SICK WTT12L distance sensor read as 4-20 mA through a DP4200 converter.

    Its emitter cannot be switched from here, so `activate()`, `deactivate()`
    and the safety verbs leave it on.

    A calibration file for this sensor maps current in mA to height, not
    distance to height.

    Attributes:
        subsystem_name: `"wtt12l"`.
    """

    subsystem_name = "wtt12l"

    def _decode(self, hex_str: str) -> Dict[str, Any]:
        """Decode the DP4200's reading of the sensor current.

        Args:
            hex_str: Process data as hex.

        Returns:
            See `decode_dp4200_wtt12l_analog_pdin()`. The default span is used.
        """
        return decode_dp4200_wtt12l_analog_pdin(hex_str)

    def _calibration_raw_value(self, decoded: Dict[str, Any]) -> float:
        """Use the sensor current as the calibration input.

        Args:
            decoded: Result of `_decode()`.

        Returns:
            Current in mA.
        """
        return decoded["current_ma"]
