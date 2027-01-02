"""Flow control: pump discharge and the `qin` and `qaux` valves.

`FlowController` defines the interface. `SaflFlowController` implements it for a
Fuji Frenic variable-frequency drive (VFD) and two on/off valves, both commanded
over MQTT through the confluence node.

Warning:
    Many valves in the flow circuit are manual, and laguna cannot see them. Before the
    pump runs, make sure that the water has an open path. Nothing here checks for it.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
import threading
from contextlib import contextmanager
from typing import Any, Callable, ContextManager, Dict, Iterator, Optional, TYPE_CHECKING, Tuple
import logging

from ..mqtt import MqttSubscriber, RequestTimeout, request
from ..subsystem_logging import SubsystemLogging
from .calibration import PumpCalibration

if TYPE_CHECKING:
    from ..config import Config

logger = logging.getLogger(__name__)


def _parse_hz(raw: Optional[str]) -> float:
    """Read the number from a frequency string such as `"42.00 Hz"`.

    Args:
        raw: Text from the drive's status message, or None.

    Returns:
        The frequency in Hz, or NaN if there is no number to read.
    """
    if raw is None:
        return float("nan")
    try:
        return float(str(raw).split()[0])
    except (ValueError, IndexError):
        return float("nan")


class FlowController(ABC):
    """Interface for a pump and the `qin` and `qaux` valves.

    Discharge is always in L/min. The safety verbs follow `laguna.safety`: they
    return a note for the operator instead of raising.

    Attributes:
        subsystem_name: `"flow"`, the name `FlumeLab` registers this under.
    """

    subsystem_name = "flow"

    @abstractmethod
    def connect(self) -> bool:
        """Open the link to the hardware, without starting the pump.

        Returns:
            True if connected.
        """
        ...

    @abstractmethod
    def disconnect(self) -> None:
        """Close the link to the hardware. This does not stop the pump."""
        ...

    @abstractmethod
    def set_flowrate(self, lpm: float) -> bool:
        """Set the target discharge, without starting the pump.

        Args:
            lpm: Target discharge, in L/min.

        Returns:
            True if the hardware accepted the setpoint.
        """
        ...

    @abstractmethod
    def get_flowrate(self) -> float:
        """Return the last discharge setpoint in L/min. It is not a measurement."""
        ...

    @abstractmethod
    def start(self) -> bool:
        """Start the pump at the current setpoint.

        Returns:
            True if the hardware accepted the command.
        """
        ...

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # There is deliberately no abstract `stop() -> bool` pump primitive here:
    # `stop()` belongs to the shared safety vocabulary, so how a backend
    # actually stops its drive is its own private business (SaflFlowController
    # uses `_vfd_stop()`). All four verbs must return a note about anything a
    # human needs to know, or None, and must never raise.

    @abstractmethod
    def pause(self) -> Optional[str]:
        """Stop the pump and remember whether and how fast to run it again.

        Returns:
            A note for the operator, or None.
        """
        ...

    @abstractmethod
    def resume(self) -> Optional[str]:
        """Put the pump back as it was before `pause()`.

        Returns:
            None on success, or a note saying why the pump did not restart.
        """
        ...

    @abstractmethod
    def applying_row(self) -> ContextManager[None]:
        """Return a context manager to hold while applying one flow schedule row.

        It keeps `resume()` from running halfway through the row.
        """
        ...

    @abstractmethod
    def hold_for_resume(
        self, lpm: float, qin: bool, qaux: bool, still_valid: Callable[[], bool]
    ) -> None:
        """Remember a schedule row that a pause interrupted, for `resume()` to apply.

        Args:
            lpm: Discharge of the row, in L/min.
            qin: Whether the row opens the `qin` valve.
            qaux: Whether the row opens the `qaux` valve.
            still_valid: Called by `resume()`. If it returns False, the row is
                dropped instead of applied.
        """
        ...

    @abstractmethod
    def stop(self) -> Optional[str]:
        """Stop the pump and close both valves, with no resume.

        Returns:
            A note about anything that did not stop or close, or None.
        """
        ...

    @abstractmethod
    def estop(self) -> Optional[str]:
        """Stop the pump and close both valves, attempting each one regardless.

        Returns:
            A note about anything that did not stop or close, or None.
        """
        ...

    @abstractmethod
    def clear_faults(self) -> bool:
        """Clear faults on the pump drive.

        Returns:
            True if the drive accepted the command.
        """
        ...

    @property
    @abstractmethod
    def qin(self) -> bool:
        """Whether the `qin` valve was last commanded open. Assign to move it."""
        ...

    @qin.setter
    @abstractmethod
    def qin(self, state: bool) -> None: ...

    @property
    @abstractmethod
    def qaux(self) -> bool:
        """Whether the `qaux` valve was last commanded open. Assign to move it."""
        ...

    @qaux.setter
    @abstractmethod
    def qaux(self, state: bool) -> None: ...

    @abstractmethod
    def get_status(self) -> Dict[str, Any]:
        """Return the connection state, setpoint and valve states as a dict."""
        ...


class SaflFlowController(FlowController, SubsystemLogging):
    """Pump and valve control through the confluence node's MQTT interface.

    Each command waits for a reply, up to `command_timeout_s`. A discharge in L/min
    becomes a drive frequency in one of two ways:

    - With a `calibration_file`, by inverting that `PumpCalibration`.
    - Without one, by the polynomial `C2 * lpm**2 + C1 * lpm + C0`.

    Either way the frequency is then limited to 0-60 Hz.

    Warning:
        Calibrate the pump before relying on a discharge. The default polynomial
        gives 63 Hz for 1 L/min, so without a calibration or your own
        coefficients nearly any setpoint runs the pump at its 60 Hz limit.

    `get_flowrate()`, `qin` and `qaux` report what was last commanded from this
    object and acknowledged. They are not read back from the hardware, so after a
    restart they say 0 L/min and closed whatever the rig is really doing.

    Example:
        >>> lab.add("flow")
        >>> lab.connect_all()
        >>> lab.flow.qin = True          # if your flow path needs it
        >>> lab.flow.set_flowrate(120.0)
        >>> lab.flow.start()

    Attributes:
        C0: Constant term of the fallback polynomial, in Hz.
        C1: Linear coefficient of the fallback polynomial.
        C2: Quadratic coefficient of the fallback polynomial.
        log_level: Lowest level this module prints.
        event_log_verbosity: Lowest level written to the event log.
    """

    def __init__(self, config: Dict[str, Any], mqtt_subscriber: MqttSubscriber):
        """Create a controller without connecting to anything.

        Args:
            config: Settings from the `flow` section. All are optional:
                `calibration_file`, `C0`, `C1`, `C2`, `command_timeout_s` (default
                5 s), `log_level`, `event_log_verbosity`, `simulated`, and the topic
                names `vfd_topic_status`, `vfd_topic_commands`, `vfd_topic_replies`,
                `valve_topic_status`, `valve_topic_commands` and
                `valve_topic_replies`. With `simulated` set, nothing is sent and
                every command counts as accepted.
            mqtt_subscriber: MQTT client to use. `disconnect()` closes it.

        Raises:
            FileNotFoundError: If `calibration_file` does not exist.
            ValueError: If `calibration_file` is not a calibration.
        """
        self._vfd_status_topic = config.get(
            "vfd_topic_status", "SAFL Confluence Node 1/Fuji_Frenic_VFD"
        )
        self._vfd_commands_topic = config.get(
            "vfd_topic_commands", "SAFL Confluence Node 1/Fuji_Frenic_VFD/commands"
        )
        self._vfd_replies_topic = config.get(
            "vfd_topic_replies", "SAFL Confluence Node 1/Fuji_Frenic_VFD/replies"
        )
        self._valve_status_topic = config.get(
            "valve_topic_status", "SAFL Confluence Node 1/flow_valve"
        )
        self._valve_commands_topic = config.get(
            "valve_topic_commands", "SAFL Confluence Node 1/flow_valve/commands"
        )
        self._valve_replies_topic = config.get(
            "valve_topic_replies", "SAFL Confluence Node 1/flow_valve/replies"
        )
        self._command_timeout_s = config.get("command_timeout_s", 5.0)
        self.C0 = config.get("C0", 4.902)
        self.C1 = config.get("C1", 58.49)
        self.C2 = config.get("C2", 0.08956)
        calibration_file = config.get("calibration_file")
        self._calibration: Optional[PumpCalibration] = (
            PumpCalibration.from_csv(calibration_file) if calibration_file else None
        )
        self.log_level = config.get("log_level", "INFO")
        self.event_log_verbosity = config.get("event_log_verbosity", "INFO")
        self._simulated = config.get("simulated", False)

        self._mqtt = mqtt_subscriber
        self._is_connected = False
        self._current_flowrate = 0.0
        # Whether the pump is meant to be running: True once start() is called
        # (acknowledged or not), False after stop()/estop(), None if nothing
        # has been commanded yet. pause() deliberately leaves a known value
        # alone, so repeated pauses can't forget it.
        self._run_wanted: Optional[bool] = None
        #: (lpm, qin, qaux, still_valid) from a schedule row a pause interrupted.
        self._held_row: Optional[Tuple[float, bool, bool, Callable[[], bool]]] = None
        #: Never taken by pause(), stop() or estop(): a halt must not queue.
        self._row_lock = threading.Lock()
        self._qin_state = False
        self._qaux_state = False

    @classmethod
    def from_config(cls, config: "Config") -> "SaflFlowController":
        """Build a controller with its own MQTT client from a loaded configuration.

        Args:
            config: Configuration with `flow` and `mqtt` sections. Topics that the
                `flow` section does not name are derived from `mqtt.node_name`.

        Returns:
            The controller, not yet connected.
        """
        mqtt_config = config.get("mqtt")
        node_name = mqtt_config.get("node_name", "SAFL Confluence Node 1")
        section = dict(config.get("flow"))
        section.setdefault("vfd_topic_status", f"{node_name}/Fuji_Frenic_VFD")
        section.setdefault("vfd_topic_commands", f"{node_name}/Fuji_Frenic_VFD/commands")
        section.setdefault("vfd_topic_replies", f"{node_name}/Fuji_Frenic_VFD/replies")
        section.setdefault("valve_topic_status", f"{node_name}/flow_valve")
        section.setdefault("valve_topic_commands", f"{node_name}/flow_valve/commands")
        section.setdefault("valve_topic_replies", f"{node_name}/flow_valve/replies")
        mqtt_subscriber = MqttSubscriber(mqtt_config)
        return cls(section, mqtt_subscriber)

    def connect(self) -> bool:
        """Connect to the MQTT broker and subscribe to the drive and valve topics.

        This does not check that the confluence node is answering, and it changes
        nothing on the rig.

        Returns:
            True if the broker accepted the connection.
        """
        if self._simulated:
            self._is_connected = True
            return True
        if not self._mqtt._is_connected:
            ok = self._mqtt.connect()
            if not ok or not self._mqtt.wait_until_connected():
                return False
        self._mqtt.subscribe(self._vfd_status_topic)
        self._mqtt.subscribe(self._vfd_replies_topic)
        self._mqtt.subscribe(self._valve_status_topic)
        self._mqtt.subscribe(self._valve_replies_topic)
        self._is_connected = True
        return True

    def disconnect(self) -> None:
        """Close the MQTT connection.

        Warning:
            The pump keeps running and the valves stay as they are. Call `stop()`
            first to shut off the flow.
        """
        if self._simulated:
            self._is_connected = False
            return
        self._mqtt.disconnect()
        self._is_connected = False

    def _require_connected(self) -> None:
        """Raise if not connected.

        Raises:
            RuntimeError: If `connect()` has not succeeded.
        """
        if not self._is_connected:
            raise RuntimeError(f"{self.__class__.__name__} is not connected")

    def _command_vfd(self, command: str, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """Send a command to the pump drive and wait for its reply.

        Args:
            command: Command name, such as `"start_motor"`.
            args: Arguments for the command.

        Returns:
            The reply. In simulation this is always `{"ok": True}`.

        Raises:
            RequestTimeout: If no reply arrives in time.
        """
        if self._simulated:
            return {"ok": True}
        return request(
            self._mqtt,
            self._vfd_commands_topic,
            self._vfd_replies_topic,
            command,
            args,
            timeout=self._command_timeout_s,
        )

    def _command_valve(self, command: str, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """Send a command to the valve controller and wait for its reply.

        Args:
            command: Command name, such as `"set_io"`.
            args: Arguments for the command.

        Returns:
            The reply. In simulation this is always `{"ok": True}`.

        Raises:
            RequestTimeout: If no reply arrives in time.
        """
        if self._simulated:
            return {"ok": True}
        return request(
            self._mqtt,
            self._valve_commands_topic,
            self._valve_replies_topic,
            command,
            args,
            timeout=self._command_timeout_s,
        )

    def set_flowrate(self, lpm: float) -> bool:
        """Set the target discharge, without starting the pump.

        If the pump is already running, it changes speed. The frequency is limited to
        0-60 Hz without a warning, so a large target can be accepted and never reached.

        Warning:
            A target of 0 does not stop the pump. With the fallback polynomial it asks
            for `C0` Hz, and with a calibration it can raise `ValueError`. Use `stop()`
            or `pause()`.

        Args:
            lpm: Target discharge, in L/min.

        Returns:
            True if the drive accepted the setpoint, or False if it refused or did not
            reply.

        Raises:
            RuntimeError: If not connected.
            ValueError: If the calibration has no frequency for this discharge.
        """
        self._require_connected()
        if self._calibration is not None:
            freq_hz = self._calibration.hz_for_lpm(lpm)
        else:
            freq_hz = self.C2 * lpm**2 + self.C1 * lpm + self.C0
        freq_hz = max(0.0, min(60.0, freq_hz))
        try:
            reply = self._command_vfd("set_setpoint_hz", {"freq_hz": freq_hz})
        except RequestTimeout:
            logger.error("set_flowrate(%.2f): no reply from confluence node", lpm)
            return False
        ok = bool(reply.get("ok", True))
        if ok:
            self._current_flowrate = lpm
        self.log_event("set_flowrate", flowrate_lpm=f"{lpm:.2f}")
        return ok

    def set_frequency_hz(self, freq_hz: float) -> bool:
        """Set the drive frequency directly, bypassing the discharge conversion.

        This is meant for calibrating the pump. Afterwards `get_flowrate()` returns
        NaN, because the discharge is unknown.

        Args:
            freq_hz: Drive frequency, in Hz. Limited to 0-60.

        Returns:
            True if the drive accepted the setpoint, or False if it refused or did not
            reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        freq_hz = max(0.0, min(60.0, freq_hz))
        try:
            reply = self._command_vfd("set_setpoint_hz", {"freq_hz": freq_hz})
        except RequestTimeout:
            logger.error("set_frequency_hz(%.2f): no reply from confluence node", freq_hz)
            self._current_flowrate = float("nan")
            return False
        ok = bool(reply.get("ok", True))
        self._current_flowrate = float("nan")
        self.log_event("set_frequency_hz", freq_hz=f"{freq_hz:.2f}")
        return ok

    def get_flowrate(self) -> float:
        """Return the last acknowledged discharge setpoint, in L/min.

        It is not a measurement and does not say whether the pump is running. It is 0
        before any setpoint, and NaN after `set_frequency_hz()`.

        Returns:
            The setpoint, in L/min.
        """
        return self._current_flowrate

    def start(self) -> bool:
        """Start the pump at the current setpoint.

        Warning:
            This does not check for an open flow path. Check the manual valves first.

        Even if this fails, the pump counts as wanted, so `pause()` followed by
        `resume()` tries to start it again.

        Returns:
            True if the drive accepted the command, or False if it refused or did not
            reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        # Set before sending, not on the reply: a failed start is still wanted
        # (resume() retries it and reports), and a stop()/estop() that lands
        # while this waits for the reply must be the one that sticks.
        self._run_wanted = True
        try:
            reply = self._command_vfd("start_motor")
        except RequestTimeout:
            logger.error("start(): no reply from confluence node")
            return False
        self.log_event("start")
        return bool(reply.get("ok", True))

    def _vfd_stop(self) -> None:
        """Tell the drive to stop the pump.

        Raises:
            RuntimeError: If not connected, if the drive does not reply, or if it
                refuses. The pump may then still be running.
        """
        self._require_connected()
        try:
            reply = self._command_vfd("stop_motor")
        except RequestTimeout as exc:
            raise RuntimeError("_vfd_stop(): no reply from confluence node") from exc
        if not reply.get("ok", True):
            raise RuntimeError(f"_vfd_stop(): confluence node rejected the command: {reply}")

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------

    def pause(self) -> Optional[str]:
        """Stop the pump and remember the setpoint for `resume()`.

        The valves are left as they are. If nothing was commanded from this object yet,
        the drive's own status decides whether the pump was running. If that status is
        not available either, `resume()` leaves the pump off.

        Returns:
            A note saying what `resume()` will do, or that the pump may still be
            running because the stop was not confirmed.
        """
        self._paused_flowrate = self._current_flowrate
        reported = None
        if self._run_wanted is None:
            # Read before stopping, or the status would show our own stop.
            reported = self._reported_state()
            if reported is not None and reported.lower().startswith("motor on"):
                self._run_wanted = True
        try:
            self._vfd_stop()
        except Exception as exc:
            logger.error("Could not stop the pump for pause: %s", exc)
            return f"pump may still be running: {exc}"
        if self._run_wanted:
            return f"pump stopped, setpoint {self._paused_flowrate} L/min held for resume"
        if self._run_wanted is None and reported is None:
            return "pump stopped; its state was unknown, so resume() will not start it"
        return "pump was not running; resume() will leave it off"

    @contextmanager
    def applying_row(self) -> Iterator[None]:
        """Hold this while applying one flow schedule row.

        `resume()` waits until the row is finished. `pause()`, `stop()` and `estop()` do
        not wait. Entering also forgets any row kept by `hold_for_resume()`, because the
        new row replaces it.

        Yields:
            None.
        """
        with self._row_lock:
            self._held_row = None
            yield

    def hold_for_resume(
        self, lpm: float, qin: bool, qaux: bool, still_valid: Callable[[], bool]
    ) -> None:
        """Remember a schedule row that a pause interrupted, for `resume()` to apply.

        `stop()` and `estop()` forget it.

        Args:
            lpm: Discharge of the row, in L/min. With 0, `resume()` leaves the pump
                off.
            qin: Whether the row opens the `qin` valve.
            qaux: Whether the row opens the `qaux` valve.
            still_valid: Called by `resume()`. If it returns False, the row is
                dropped and the pump stays off.
        """
        self._held_row = (lpm, qin, qaux, still_valid)

    def resume(self) -> Optional[str]:
        """Put the pump back as it was before `pause()`.

        The pump starts only if it was meant to be running. If a schedule row was
        interrupted and still applies, its valves and discharge are set instead of the
        earlier ones. Waits for a schedule row that is being applied.

        Returns:
            None if the pump is running again or was meant to stay off. Otherwise a
            note saying why it did not restart.
        """
        with self._row_lock:
            return self._resume_locked()

    def _resume_locked(self) -> Optional[str]:
        """Do the work of `resume()`. The caller holds the row lock.

        Returns:
            None on success, or a note saying why the pump did not restart.
        """
        target = getattr(self, "_paused_flowrate", None)
        try:
            self._require_connected()
            if self._held_row is not None:
                lpm, qin, qaux, still_valid = self._held_row
                if still_valid():
                    target, self._run_wanted = lpm, lpm > 0
                    self.qin, self.qaux = qin, qaux
                else:
                    self._held_row, self._run_wanted = None, False
            if not self._run_wanted:
                logger.info("resume(): the pump was not running; leaving it off.")
                self.log_event("resume_left_off")
                self._held_row = None
                return None
            if target and target == target and not self.set_flowrate(target):  # target==target: not NaN
                raise RuntimeError(f"set_flowrate({target}) was not acknowledged")
            if not self.start():
                raise RuntimeError("start() was not acknowledged")
        except Exception as exc:
            logger.error("Could not restart the pump on resume: %s", exc)
            return f"pump did not restart: {exc}"
        self._held_row = None
        return None

    def stop(self) -> Optional[str]:
        """Stop the pump, then close both valves. `resume()` will not undo this.

        If the pump does not confirm the stop, the valves are left alone. Closing is
        always commanded, even if the valves are believed to be closed.

        Returns:
            None if everything stopped and closed, or a note about what did not.
        """
        self._run_wanted = False  # not resumable, even if the drive doesn't answer
        self._held_row = None
        try:
            self._vfd_stop()
            self.log_event("stop")
        except Exception as exc:
            logger.error("Could not stop the pump: %s", exc)
            return f"pump may still be running: {exc}"
        problems = []
        for valve in ("qin", "qaux"):
            try:
                # Always send the close: qin/qaux are a cache of the last write,
                # so after a reconnect, a new process or a crashed session they
                # read False even if the valve is physically open. Closing an
                # already-closed valve costs one round trip.
                setattr(self, valve, False)
            except Exception as exc:
                logger.error("Could not close %s on stop: %s", valve, exc)
                problems.append(valve)
        return f"pump stopped but could not close: {', '.join(problems)}" if problems else None

    def estop(self) -> Optional[str]:
        """Stop the pump and close both valves, whatever fails along the way.

        Unlike `stop()`, this closes the valves even if the pump does not confirm.

        Returns:
            None if everything stopped and closed, or a note about what did not.
        """
        self._run_wanted = False
        self._held_row = None
        problems = []
        for label, action in (
            ("stop the pump", lambda: self._vfd_stop()),
            ("close qin", lambda: setattr(self, "qin", False)),
            ("close qaux", lambda: setattr(self, "qaux", False)),
        ):
            try:
                action()
            except Exception as exc:
                logger.error("ESTOP: could not %s: %s", label, exc)
                problems.append(label)
        return f"could not: {', '.join(problems)}" if problems else None

    def clear_faults(self) -> bool:
        """Clear faults on the pump drive.

        Returns:
            True if the drive accepted the command, or False if it refused or did not
            reply.

        Raises:
            RuntimeError: If not connected.
        """
        self._require_connected()
        try:
            reply = self._command_vfd("clear_faults")
        except RequestTimeout:
            logger.error("clear_faults(): no reply from confluence node")
            return False
        return bool(reply.get("ok", True))

    @property
    def qin(self) -> bool:
        """Whether the `qin` valve was last commanded open.

        Assigning True opens the valve and False closes it. The assignment waits for
        the valve controller, and raises `RuntimeError` if it is not connected, does not
        reply, or refuses.
        """
        return self._qin_state

    @qin.setter
    def qin(self, state: bool) -> None:
        """Open or close the `qin` valve (I/O channel 0).

        Raises:
            RuntimeError: If not connected, or if the command is not confirmed.
        """
        self._require_connected()
        try:
            reply = self._command_valve("set_io", {"channel": 0, "state": state})
        except RequestTimeout as exc:
            raise RuntimeError(f"qin={state}: no reply from confluence node") from exc
        if not reply.get("ok", True):
            raise RuntimeError(f"qin={state}: confluence node rejected the command: {reply}")
        self._qin_state = state
        self.log_event("qin", state=state)

    @property
    def qaux(self) -> bool:
        """Whether the `qaux` valve was last commanded open.

        Assigning True opens the valve and False closes it. The assignment waits for
        the valve controller, and raises `RuntimeError` if it is not connected, does not
        reply, or refuses.
        """
        return self._qaux_state

    @qaux.setter
    def qaux(self, state: bool) -> None:
        """Open or close the `qaux` valve (I/O channel 1).

        Raises:
            RuntimeError: If not connected, or if the command is not confirmed.
        """
        self._require_connected()
        try:
            reply = self._command_valve("set_io", {"channel": 1, "state": state})
        except RequestTimeout as exc:
            raise RuntimeError(f"qaux={state}: no reply from confluence node") from exc
        if not reply.get("ok", True):
            raise RuntimeError(f"qaux={state}: confluence node rejected the command: {reply}")
        self._qaux_state = state
        self.log_event("qaux", state=state)

    def _reported_state(self) -> Optional[str]:
        """Read the drive's own state text from its latest status message.

        Returns:
            The text, such as one starting with "motor on", or None if there is none.
        """
        if self._simulated or not self._is_connected:
            return None
        # A non-JSON payload arrives as a str; pause() must still reach the stop.
        status = self._mqtt.get_latest(self._vfd_status_topic)
        state = status.get("state") if isinstance(status, dict) else None
        return state if isinstance(state, str) else None

    def get_status(self) -> Dict[str, Any]:
        """Return the commanded state and the drive's latest status message.

        Returns:
            A dict with `is_connected`, `flowrate_lpm` (the setpoint), `qin_open` and
            `qaux_open` (both as commanded). While connected it also has `vfd_state`
            (the drive's own text), `vfd_setpoint_hz`, and `vfd_estop`. The last is
            always None, because the confluence node does not publish the drive's
            emergency-stop state.
        """
        status: Dict[str, Any] = {
            "is_connected": self._is_connected,
            "flowrate_lpm": self._current_flowrate,
            "qin_open": self._qin_state,
            "qaux_open": self._qaux_state,
        }
        if self._is_connected:
            if self._simulated:
                status["vfd_state"] = None
                status["vfd_estop"] = None
                status["vfd_setpoint_hz"] = float("nan")
            else:
                vfd_status = self._mqtt.get_latest(self._vfd_status_topic) or {}
                # Confluence's Fuji_VFD_funcs.py poll_status() publishes
                # "state" (not "state_message") and "freq setpoint" as a
                # display string like "42.00 Hz" (not a bare "setpoint"
                # float) — confirmed against the actual published dict, not
                # guessed. e_stop is computed internally on the driver
                # (self.e_stop) but never included in that published dict,
                # so there is currently no wire-level way to read it; always
                # None here rather than silently reporting a stale/wrong
                # value.
                status["vfd_state"] = vfd_status.get("state")
                status["vfd_estop"] = None
                status["vfd_setpoint_hz"] = _parse_hz(vfd_status.get("freq setpoint"))
        return status
