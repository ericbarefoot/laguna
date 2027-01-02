"""`GantryController`, the gantry as a `FlumeLab` subsystem."""

from __future__ import annotations

import logging
import math
import time
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

if TYPE_CHECKING:
    from ...config import Config

from .commands import (
    Axis,
    AxisHandle,
    IOMap,
    MMCCommands,
    THETA_AXIS,
    X_AXIS,
    Y_AXIS,
    Z_AXIS,
    poll_until_move_finished,
    predicted_move_s,
    resolve_timeout_s,
)
from .connection import (
    EthernetConnection,
    RS232Connection,
    SnapConnection,
    SnapMotionError,
    SoftLimitExceeded,
)
from .fences import BoxFence, CylinderFence, Fence, FenceRegistry, TrajectoryChecker
from .gcode import GCodeExecutor
from .halt import HaltLatch, HaltLevel, MotionGuard, MotionHalted
from .homing import AxisHomingConfig, HomingConfig, HomingFailed, HomingProcedure
from ..motion_arbiter import DEFAULT_ARBITER, MotionBusyError
from .move_handle import MoveHandle
from .pi_bridge import PiGantryConnection
from .position_store import GantryPositionStore
from .soft_limit_override import SoftLimitOverride

logger = logging.getLogger(__name__)

# Tolerance for deciding whether an axis actually needs to move — used only
# by the debug-patch Theta skip in move_to() (see its comment there). Needed
# because mm/degree values round-trip through raw controller units and back.
_POSITION_EPSILON_MM = 1e-3
#: How far past a soft limit an axis resting on it may read.
_LIMIT_NOISE_MM = 0.05

_NAMED_AXES = {
    "X": X_AXIS,
    "Y": Y_AXIS,
    "Z": Z_AXIS,
    "Theta": THETA_AXIS,
}


#: Coordinated-group numbers the controller firmware accepts (``C<n>``,
#: see archive/docs-pre-rework:docs/MACRON_GANTRY.md).
_GROUP_INDEX_RANGE = (1, 10)


def _validate_group_indices(group_index: int, theta_group_index: int) -> None:
    """Check the numbers of the two coordinated groups.

    Args:
        group_index: Group for X and Y.
        theta_group_index: Group for Z and Theta.

    Raises:
        ValueError: If one is not an integer from 1 to 10, or both are the same.
    """
    low, high = _GROUP_INDEX_RANGE
    for label, value in (("group_index", group_index), ("theta_group_index", theta_group_index)):
        if not isinstance(value, int) or isinstance(value, bool) or not low <= value <= high:
            raise ValueError(
                f"{label}={value!r} is outside the controller's coordinated-group "
                f"range {low}..{high}"
            )
    if group_index == theta_group_index:
        raise ValueError(
            f"group_index and theta_group_index are both {group_index}: X/Y and "
            "Z/Theta must use different coordinated groups. Change "
            "theta_group_index in the gantry config (default 2)."
        )


def _resolve_axis(name: str, index: int) -> Axis:
    """Return the predefined axis with this name and number, or a new one.

    Args:
        name: Axis name.
        index: The controller's number for the axis.
    """
    known = _NAMED_AXES.get(name)
    if known is not None and known.index == index:
        return known
    return Axis(name, index)


def _axis_index_by_name(axes_cfg: List[Dict[str, Any]], name: str) -> Optional[int]:
    """Return the controller's number for an axis in the configuration, or None.

    Args:
        axes_cfg: The `gantry.axes` list.
        name: Axis name.
    """
    for entry in axes_cfg:
        if entry.get("name") == name:
            return entry["index"]
    return None


def _lookup_axis(axes_cfg: List[Dict[str, Any]], name: str) -> Optional[Axis]:
    """Return an axis from the configuration, or else the predefined one, or None.

    Args:
        axes_cfg: The `gantry.axes` list.
        name: Axis name.
    """
    index = _axis_index_by_name(axes_cfg, name)
    if index is not None:
        return _resolve_axis(name, index)
    return _NAMED_AXES.get(name)


class GantryController:
    """The gantry: moving, homing, positions, limits and brakes.

    Each axis is available by its lower-case name, such as `lab.gantry.x`, for reading and
    settings.

    Moves return a `MoveHandle` at once and run in the background. Everything that can
    refuse a move does so before it starts. Only one move runs at a time, and a second one
    is refused. Positions are in mm, except for Theta, which is in the controller's units.

    What keeps motion in check:

    - `safe_mode` is on by default. All motion is refused until `set_safe_mode(False)`.
    - After `pause()`, motion is refused until `resume()`. After `stop()` or `estop()`, it
      is refused until `rearm()`, which also turns `safe_mode` on.
    - `move_to()` checks its whole path against the fences. Homing, jogging, stepping and
      the methods named `*_unfenced` do not.
    - The controller applies its own soft limits to moves, but not to jogs.

    Example:
        >>> lab.add("gantry")
        >>> lab.connect_all()
        >>> lab.gantry.set_safe_mode(False)
        >>> lab.gantry.home().wait()
        >>> lab.gantry.move_to(X=500.0, Y=200.0, speed=50.0).wait()
        >>> lab.gantry.set_safe_mode(True)

    Attributes:
        subsystem_name: `"gantry"`, the name `FlumeLab` registers this under.
        arbiter: The `MotionArbiter` that lets one activity at a time use the gantry.
        cmd: The `MMCCommands` for the controller. It checks nothing.
        theta_cmd: The `MMCCommands` for the group of Z and Theta.
        fence_registry: The `FenceRegistry`. Add fences here.
        checker: The `TrajectoryChecker` that uses it.
        homing: The `HomingProcedure`.
        gcode: The `GCodeExecutor`.
    """

    subsystem_name = "gantry"

    x: AxisHandle
    y: AxisHandle
    z: AxisHandle
    theta: AxisHandle

    def __init__(
        self,
        connection: SnapConnection,
        axes: Tuple[Axis, ...] = (X_AXIS, Y_AXIS, Z_AXIS, THETA_AXIS),
        group_index: int = 1,
        io_map: Optional[IOMap] = None,
        homing_config: Optional[HomingConfig] = None,
        fences: Optional[List[Fence]] = None,
        gcode_axes: Tuple[Axis, Axis] = (X_AXIS, Y_AXIS),
        gcode_z_axis: Axis = Z_AXIS,
        gcode_theta_axis: Axis = THETA_AXIS,
        theta_group_index: int = 2,
        safe_mode: bool = True,
        mm_per_unit: float = 1.0,
        axis_mm_per_unit: Optional[Dict[str, float]] = None,
        coordinate_offset_mm: Optional[Dict[str, float]] = None,
        position_checkpoint_file: Optional[str] = None,
        arbiter: Optional[Any] = None,
        soft_limits: Optional[Dict[str, Tuple[Optional[float], Optional[float]]]] = None,
        soft_limit_backup_file: Optional[str] = None,
    ):
        """Create a gantry without connecting. `from_config()` is the usual way.

        Args:
            connection: Link to the controller.
            axes: The axes, in the order used for position lists.
            group_index: Controller group for X and Y, 1 to 10.
            io_map: Wiring of the brakes and switches. None uses the default `IOMap`.
            homing_config: Homing settings. Without them, axes cannot be homed.
            fences: Fences in force from the start.
            gcode_axes: The two axes that move together.
            gcode_z_axis: The Z axis.
            gcode_theta_axis: The Theta axis.
            theta_group_index: Controller group for Z and Theta. Must differ from
                `group_index`.
            safe_mode: Whether to refuse motion. A `PiGantryConnection` has its own setting,
                which must match.
            mm_per_unit: Real mm per controller unit.
            axis_mm_per_unit: Real mm per controller unit for single axes, by name.
            coordinate_offset_mm: Offset in mm added to each axis's position, by name.
            position_checkpoint_file: File to save the position in. None does not save it.
            arbiter: Reservation to use. None uses the one shared by the whole program.
            soft_limits: Lower and upper soft limit in mm, by axis name. Either can be None.
                They are sent to the controller whenever motion becomes possible.
            soft_limit_backup_file: Absolute path of the file that keeps the real limits
                while they are off. None means that they cannot be switched off.

        Raises:
            ValueError: If the groups are invalid, an axis's name clashes with one of this
                class's attributes, two fences share a name, or the backup path is relative.
        """
        _validate_group_indices(group_index, theta_group_index)
        self._connection = connection
        #: Shared gantry lock — see laguna.robot.motion_arbiter.
        self.arbiter = arbiter or DEFAULT_ARBITER
        self._axes = axes
        self._group_index = group_index
        self._io_map = io_map or IOMap()
        self._safe_mode = safe_mode
        self._is_connected = False
        self._soft_limits = soft_limits or {}
        # Latched by pause()/stop()/estop(); refuses every motion path and
        # cancels in-flight moves until resume()/rearm(). See halt.py.
        self._halt = HaltLatch()
        # Times motion permission was withdrawn other than by a halt — see
        # motion_interruptions.
        self._permission_losses = 0
        # Axes left jogging by jog_unfenced(). A jog runs with no thread and
        # no arbiter hold, so this is the only thing that knows about it —
        # see _require_motion_allowed().
        self._jogging: set = set()
        # Axes whose motor *this process* turned off (estop(), disable()),
        # not yet turned back on. With the motor off the controller still
        # accepts BMT/JOG and its position tracker (ACP) follows the
        # commanded profile, but nothing physically moves — a move "succeeds"
        # and the recorded position goes wrong. Found on hardware: X stayed
        # off after an estop and homing jogged nowhere.
        self._motors_off: set = set()
        # See position_store.py / restore_last_position() — off (None) unless
        # a path is configured. Useful any time a power cycle wipes the
        # PLC's ACP registers and a fresh home() isn't wanted right away.
        self._position_store = (
            GantryPositionStore(position_checkpoint_file)
            if position_checkpoint_file
            else None
        )

        self.cmd = MMCCommands(
            connection,
            group_index=group_index,
            mm_per_unit=mm_per_unit,
            axis_mm_per_unit=axis_mm_per_unit,
            coordinate_offset_mm=coordinate_offset_mm,
            group_axes=gcode_axes,
        )
        self._limit_override = SoftLimitOverride(self.cmd, axes, soft_limit_backup_file)
        # A second coordinated group, entirely on the responder node
        # (Z, Theta) — used only when a G-code move changes both together
        # (see GCodeExecutor._execute_zt_leg/_execute_concurrent_pair).
        # Sharing `connection` is safe: the transport already serialises
        # individual request/response pairs, and MotionArbiter.hold()
        # (held by GantryController.move_to()) serialises whole operations
        # across both this and self.cmd.
        self.theta_cmd = MMCCommands(
            connection,
            group_index=theta_group_index,
            mm_per_unit=mm_per_unit,
            axis_mm_per_unit=axis_mm_per_unit,
            coordinate_offset_mm=coordinate_offset_mm,
            group_axes=(gcode_z_axis, gcode_theta_axis),
        )

        # Per-axis convenience handles — lab.gantry.axis("Y") always works;
        # lab.gantry.y (etc.) is set dynamically below for whatever axes are
        # actually configured. See AxisHandle in commands.py — reads,
        # settings, brakes and stops only; per-axis motion is
        # move_to_unfenced()/jog_unfenced() below.
        self._axis_handles: Dict[str, AxisHandle] = {}
        for axis in self._axes:
            handle = AxisHandle(self.cmd, axis, io_map=self._io_map)
            self._axis_handles[axis.name] = handle
            attr_name = axis.name.lower()
            if hasattr(self, attr_name):
                raise ValueError(
                    f"Axis name {axis.name!r} collides with an existing "
                    f"GantryController attribute ({attr_name!r}) — rename the "
                    f"axis in config to expose it as lab.gantry.{attr_name}"
                )
            setattr(self, attr_name, handle)

        self.fence_registry = FenceRegistry()
        for fence in fences or []:
            self.fence_registry.add(fence)
        self.checker = TrajectoryChecker(self.fence_registry)

        self.homing = HomingProcedure(self.cmd, homing_config or HomingConfig(), io_map=self._io_map)

        self.gcode = GCodeExecutor(
            self.cmd,
            self.checker,
            homing=self.homing,
            axes=gcode_axes,
            z_axis=gcode_z_axis,
            theta_axis=gcode_theta_axis,
            group_index=group_index,
            theta_cmd=self.theta_cmd,
            theta_group_index=theta_group_index,
        )

    @property
    def connection(self) -> SnapConnection:
        """The link to the controller."""
        return self._connection

    def __getattr__(self, name: str) -> Any:
        """Look up an axis by its exact name, such as `gantry.X`.

        Args:
            name: The attribute that was not found in the usual way.

        Returns:
            The axis.

        Raises:
            AttributeError: If there is no such axis.
        """
        if name.startswith("_"):
            raise AttributeError(name)
        try:
            return self._axis_handles[name]
        except KeyError as exc:
            raise AttributeError(f"{type(self).__name__!r} object has no attribute {name!r}") from exc

    def axis(self, name: str) -> AxisHandle:
        """Look up an axis.

        Args:
            name: Axis name, such as `"Y"`. Upper and lower case matter.

        Returns:
            The axis, for reading, settings, its brake and stopping.

        Raises:
            ValueError: If there is no such axis.
        """
        try:
            return self._axis_handles[name]
        except KeyError:
            raise ValueError(
                f"No axis named {name!r} configured on this gantry "
                f"(configured: {list(self._axis_handles)})"
            ) from None

    def _resolve_axis_handle(self, axis: "Axis | AxisHandle | str") -> AxisHandle:
        """Return the handle for an axis given in any form.

        Args:
            axis: Name, `Axis` or `AxisHandle`.

        Raises:
            ValueError: If there is no such axis.
            TypeError: If it is none of these.
        """
        if isinstance(axis, AxisHandle):
            return axis
        if isinstance(axis, Axis):
            return self.axis(axis.name)
        if isinstance(axis, str):
            return self.axis(axis)
        raise TypeError(
            f"axis must be an AxisHandle, Axis, or axis name string, got {type(axis).__name__}"
        )

    def engage_brake(self, axis: "Axis | AxisHandle | str") -> None:
        """Apply the brake on Y or Z.

        Do not move the axis while its brake is on, because the motor would stall.

        Args:
            axis: Name, `Axis` or `AxisHandle`.

        Raises:
            ValueError: If the axis does not exist or has no brake.
        """
        self._resolve_axis_handle(axis).engage_brake()

    def disengage_brake(self, axis: "Axis | AxisHandle | str") -> None:
        """Release the brake on Y or Z.

        `set_safe_mode(False)` already does this, after switching the motors on.

        Warning:
            Switch the motor on first. Z can drop if neither the motor nor the brake is
            holding it.

        Args:
            axis: Name, `Axis` or `AxisHandle`.

        Raises:
            ValueError: If the axis does not exist or has no brake.
        """
        self._resolve_axis_handle(axis).disengage_brake()

    def read_home_switch(self, axis: "Axis | AxisHandle | str") -> bool:
        """Read the electrical level of an axis's home switch.

        Args:
            axis: Name, `Axis` or `AxisHandle`.

        Returns:
            True if the input is high. On this machine a triggered switch reads low.

        Raises:
            ValueError: If the axis does not exist or has no home switch.
        """
        return self._resolve_axis_handle(axis).read_home_switch()

    def read_limit_switch(self, axis: "Axis | AxisHandle | str") -> bool:
        """Read the electrical level of an axis's limit switch.

        Args:
            axis: Name, `Axis` or `AxisHandle`.

        Returns:
            True if the input is high.

        Raises:
            ValueError: If the axis does not exist or its switch is not configured.
            NotImplementedError: For Theta, whose switch cannot be read on this machine.
        """
        return self._resolve_axis_handle(axis).read_limit_switch()

    @classmethod
    def from_config(cls, config: "Config") -> "GantryController":
        """Build a gantry from a loaded configuration.

        Args:
            config: Configuration with a `gantry` section.

        Returns:
            The gantry, not yet connected. `safe_mode` is on unless the section turns it off.

        Raises:
            ValueError: If a setting is invalid.
            KeyError: If a setting that the transport, a fence or homing needs is missing.
        """
        config = config.get("gantry")
        connection = _build_transport(config)

        axes_cfg: List[Dict[str, Any]] = config.get("axes") or []
        axes = (
            tuple(_resolve_axis(a["name"], a["index"]) for a in axes_cfg)
            if axes_cfg
            else (X_AXIS, Y_AXIS, Z_AXIS, THETA_AXIS)
        )

        io_map = _build_io_map(axes_cfg)
        homing_config = _build_homing_config(config.get("homing") or {}, axes_cfg, io_map)
        fences = _build_fences(config.get("fences") or [])
        gcode_axes = _resolve_gcode_axes(axes_cfg)
        gcode_z_axis = _lookup_axis(axes_cfg, "Z") or Z_AXIS
        gcode_theta_axis = _lookup_axis(axes_cfg, "Theta") or THETA_AXIS
        axis_mm_per_unit = {
            a["name"]: a["mm_per_unit"] for a in axes_cfg if "mm_per_unit" in a
        }
        soft_limits = _build_soft_limits(axes_cfg)

        return cls(
            connection=connection,
            axes=axes,
            group_index=config.get("group_index", 1),
            io_map=io_map,
            homing_config=homing_config,
            fences=fences,
            gcode_axes=gcode_axes,
            gcode_z_axis=gcode_z_axis,
            gcode_theta_axis=gcode_theta_axis,
            theta_group_index=config.get("theta_group_index", 2),
            safe_mode=config.get("safe_mode", True),
            # Temporary DSM-project workaround — see archive/docs-pre-rework:docs/archive/GANTRY_UNIT_CALIBRATION.md.
            # Flip gantry.mm_per_acp_unit to 1.0 in config once fixed at the source;
            # nothing else needs to change.
            mm_per_unit=config.get("mm_per_acp_unit", 1.0),
            axis_mm_per_unit=axis_mm_per_unit,
            coordinate_offset_mm=config.get("coordinate_offset"),
            position_checkpoint_file=config.get("position_checkpoint_file"),
            soft_limits=soft_limits,
            soft_limit_backup_file=config.get("soft_limit_backup_file"),
        )

    # ------------------------------------------------------------------
    # FlumeLab subsystem interface (see FlumeLab.add/connect_all/
    # disconnect_all/get_system_status/emergency_stop in laguna.core)
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        """Connect to the controller and read the position. Nothing moves.

        Clears a `stop()` or `pause()` from before, but not an `estop()`. If `safe_mode` is off,
        this also switches the motors on, releases the brakes and sends the soft limits. Does
        nothing if already connected.

        Returns:
            True if connected. Otherwise the log says why not.
        """
        if self._is_connected and self._connection.is_connected:
            logger.info("connect() called while already connected — no-op")
            return True
        # A fresh connection is a new run: a clean stop() from the last one
        # no longer applies. An estop does — that still needs rearm().
        self._halt.clear(up_to=HaltLevel.STOP)
        return self._open_link()

    def _open_link(self) -> bool:
        """Connect without clearing any halt.

        Returns:
            True if connected.
        """
        try:
            self._connection.connect()
            self._is_connected = self._connection.is_connected
            # The controller may have been power-cycled/reflashed while we
            # were away, clearing its coordinated-group state — make the
            # next move re-send INI rather than assume it survived. See
            # GCodeExecutor._init_group.
            self.gcode.reset_group_init()
            if self._is_connected:
                # gcode's _current_pos/_current_theta default to (0,0,0)/0.0
                # at construction and are never otherwise touched until a
                # move updates them — reconnecting while the gantry is
                # parked elsewhere would leave that cache believing it's at
                # a phantom origin, silently no-oping the next move instead
                # of actually moving it. See sync_position_from_hardware's
                # docstring.
                self.gcode.sync_position_from_hardware()
        except Exception as exc:
            logger.error("Failed to connect gantry: %s", exc)
            self._is_connected = False
            return False

        if self._is_connected and not self._safe_mode:
            self._enable_and_release_brakes()
            self._apply_soft_limits()
        return self._is_connected

    def _apply_soft_limits(self) -> None:
        """Send the configured soft limits to the controller. Problems are only logged.

        First restores limits that an earlier session left off.
        """
        self._restore_soft_limits_now()  # an earlier process may have left them wide
        if not self._soft_limits:
            return
        applied: List[Axis] = []
        for axis in self._axes:
            bounds = self._soft_limits.get(axis.name)
            if bounds is None:
                continue
            neg, pos = bounds
            try:
                if neg is not None:
                    self.cmd.set_negative_limit(axis, neg)
                if pos is not None:
                    self.cmd.set_positive_limit(axis, pos)
            except Exception as exc:
                logger.warning("Could not set %s's soft limits: %s", axis.name, exc)
                continue
            applied.append(axis)
            logger.info("%s: soft limits set to (%s, %s) mm", axis.name, neg, pos)
        if not applied:
            return
        try:
            self.cmd.validate_soft_limits(axes=tuple(applied))
        except Exception as exc:
            logger.warning("Soft limits did not validate after being set: %s", exc)

    @property
    def is_connected(self) -> bool:
        """True after a successful `connect()`, until `disconnect()`."""
        return self._is_connected

    @property
    def safe_mode(self) -> bool:
        """True while motion is refused. Change it with `set_safe_mode()`."""
        return self._safe_mode

    @property
    def soft_limits_overridden(self) -> bool:
        """True while the soft limits are off, or not confirmed to be back on."""
        return self._limit_override.active

    def override_soft_limits(self, paused_permit: Optional[int] = None) -> None:
        """Switch the soft limits off, to reach beyond them by hand.

        While they are off, only `step_unfenced()`, `jog_unfenced()` and `move_to_unfenced()`
        work. They come back with `restore_soft_limits()`, and also on `resume()`,
        `disconnect()`, `rearm()` and `set_safe_mode()`. If the program crashes, they come back
        at the next connection that allows motion.

        Warning:
            Nothing but the limit switches then stops an axis from hitting its end.

        Args:
            paused_permit: Value of `motion_interruptions` at which someone took manual
                control of a paused gantry. Allows this despite the pause, unless there was
                another interruption since.

        Raises:
            SnapMotionError: If motion is not allowed, no backup file is configured, or the
                controller does not confirm.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something is moving.
            OSError: If the backup file cannot be written.
        """
        description = "override_soft_limits()"
        self._require_motion_allowed(description, limits_off_ok=True, paused_permit=paused_permit)
        with self.arbiter.hold(description, timeout_s=0):
            self._limit_override.activate()

    def restore_soft_limits(self) -> bool:
        """Switch the soft limits back on. Never raises.

        Returns:
            True if the real limits are in force. False if something is moving, motion is not
            allowed, or the controller does not confirm. The log says which.
        """
        if not self._limit_override.active:
            return True
        try:
            with self.arbiter.hold("restore_soft_limits()", timeout_s=0):
                return self._restore_soft_limits_now()
        except MotionBusyError as exc:
            logger.error("Soft limits are still overridden: %s", exc)
            return False

    def _restore_soft_limits_now(self) -> bool:
        """Restore the soft limits without reserving the gantry.

        Returns:
            True if the real limits are in force.
        """
        if not self._limit_override.active:
            return True
        if not self._is_connected or self._safe_mode:
            logger.error(
                "Soft limits are still overridden: restoring them needs a connection with safe_mode off"
            )
            return False
        return self._limit_override.restore()

    def _enable_and_release_brakes(self) -> None:
        """Switch every motor on, then release the brakes on Y and Z.

        The order matters: Z would drop if its brake opened first. A brake stays on if its
        motor cannot be switched on. Problems are only logged.
        """
        for axis in self._axes:
            handle = self._axis_handles[axis.name]
            try:
                handle.enable()
            except SnapMotionError as exc:
                logger.warning("Could not turn on %s's motor: %s", axis.name, exc)
                continue
            self._motors_off.discard(axis.name)
            if axis not in (Y_AXIS, Z_AXIS):
                logger.info("%s: motor on", axis.name)
                continue
            try:
                handle.disengage_brake()
            except ValueError as exc:
                logger.info("Not releasing %s's brake: %s", axis.name, exc)
            except SnapMotionError as exc:
                logger.warning("Could not disengage %s's brake: %s", axis.name, exc)
            else:
                logger.info("%s: motor on, brake disengaged", axis.name)

    def _engage_brakes(self) -> None:
        """Apply the brakes on Y and Z, and leave the motors on. Link errors are only logged."""
        for axis in self._axes:
            if axis not in (Y_AXIS, Z_AXIS):
                continue
            handle = self._axis_handles[axis.name]
            try:
                handle.engage_brake()
            except ValueError as exc:
                logger.info("Not engaging %s's brake: %s", axis.name, exc)
            except SnapMotionError as exc:
                logger.warning("Could not engage %s's brake: %s", axis.name, exc)
            else:
                logger.info("%s: brake engaged", axis.name)

    def disconnect(self) -> None:
        """Close the link. This does not stop motion or apply brakes. Call `stop()` first.

        Restores the soft limits if they are off and `safe_mode` is off.
        """
        if self._is_connected and not self._safe_mode:
            self._restore_soft_limits_now()
        self._close_link()

    def _close_link(self) -> None:
        """Close the link, and void any manual control."""
        self._permission_losses += 1
        self._connection.disconnect()
        self._is_connected = False

    def get_status(self) -> Dict[str, Any]:
        """Return the gantry's state.

        Returns:
            A dict with `subsystem`, `is_connected`, `safe_mode`, `halted`, `motors_off` and
            `soft_limits_overridden`. While connected it also has `positions`, by axis name.
            A position that cannot be read is replaced by an error message.
        """
        status: Dict[str, Any] = {
            "subsystem": self.subsystem_name,
            "is_connected": self._is_connected,
            "safe_mode": self._safe_mode,
            "halted": self._halt.level.name.lower() if self._halt.level else None,
            "motors_off": sorted(self._motors_off),
            "soft_limits_overridden": self.soft_limits_overridden,
        }
        if not self._is_connected:
            return status
        positions: Dict[str, Any] = {}
        for axis in self._axes:
            try:
                positions[axis.name] = self.cmd.get_actual_position(axis)
            except SnapMotionError as exc:
                positions[axis.name] = f"error: {exc}"
        status["positions"] = positions
        return status

    def get_position(self) -> List[float]:
        """Read the position of every axis.

        Returns:
            One value per configured axis, in order. Linear axes are in mm.

        Raises:
            SnapMotionError: If an axis cannot be read.
        """
        return [self.cmd.get_actual_position(axis) for axis in self._axes]

    def stop(self) -> Optional[str]:
        """Slow to a stop, apply the brakes, and refuse motion until `rearm()`.

        The motors stay on. A new `connect()` after disconnecting also allows motion again. Never
        raises.

        Returns:
            A note if a rangefinder pass was cut short, or None.
        """
        self._halt.trip(HaltLevel.STOP, "stop()")
        note = self._stop_agent_scan("stop()")
        self.soft_stop()
        for axis in self._axes:
            if axis not in (Y_AXIS, Z_AXIS):
                continue
            try:
                self._axis_handles[axis.name].engage_brake()
            except Exception as exc:
                # Broad on purpose: a safety verb must never propagate. A
                # brake that would not park is worth logging, not worth
                # aborting the rest of the shutdown for.
                logger.warning("Could not park %s's brake: %s", axis.name, exc)
        self._persist_position()
        return note

    def _stop_agent_scan(self, verb: str) -> Optional[str]:
        """End a rangefinder pass that is running on the Pi.

        Args:
            verb: The call that wants this, for the log.

        Returns:
            A note for the operator, or None if no pass was running.
        """
        is_running = getattr(self._connection, "is_scan_running", False)
        if not is_running:
            return None
        try:
            self._connection.stop_scan()
        except Exception as exc:
            logger.error("%s: could not cancel the running topographic scan: %s", verb, exc)
            return f"topographic scan may still be running — cancel failed: {exc}"
        return "topographic scan cut short — the partial profile is kept, but the pass must be re-run"

    def _persist_position(self) -> None:
        """Save the position to the checkpoint file, if there is one. Never raises.

        If the gantry is still slowing down, the saved position is a little off.
        """
        if self._position_store is None or not self._is_connected:
            return
        positions: Dict[str, float] = {}
        for axis in self._axes:
            try:
                positions[axis.name] = self.cmd.get_actual_position(axis)
            except SnapMotionError as exc:
                logger.debug("Not persisting %s's position: %s", axis.name, exc)
        if not positions:
            return
        try:
            self._position_store.save(positions)
        except OSError as exc:
            logger.warning("Could not write gantry position checkpoint: %s", exc)

    def restore_last_position(self) -> bool:
        """Tell the controller the position saved before it lost power. Nothing moves.

        Warning:
            This is only right if nothing has moved since the position was saved. Look at
            the gantry first. If in doubt, home it. The log shows how old the position is.

        Returns:
            True if the position was set. False if there is no usable saved position.

        Raises:
            SnapMotionError: If the controller refuses. In `safe_mode` it always does.
        """
        if self._position_store is None:
            logger.warning(
                "restore_last_position() called but no position_checkpoint_file "
                "is configured — nothing to restore."
            )
            return False
        data = self._position_store.load()
        if data is None:
            logger.warning("No gantry position checkpoint found to restore.")
            return False
        axes_by_name = {axis.name: axis for axis in self._axes}
        restorable = {
            name: value for name, value in data["positions"].items() if name in axes_by_name
        }
        if not restorable:
            logger.warning(
                "Position checkpoint has no axes matching this gantry's "
                "configured axes (%s) — nothing restored.",
                [a.name for a in self._axes],
            )
            return False
        age_s = time.time() - data.get("wall_time", time.time())
        logger.info(
            "Restoring gantry position from a %.0fs-old checkpoint: %s",
            age_s, restorable,
        )
        return self.set_position(**restorable)

    # ------------------------------------------------------------------
    # Simple verbs (mirrors laguna.weir.SaflWeirController's shape) —
    # the richer per-axis API (self.cmd, self.gcode, self.homing) stays
    # directly reachable for anything these don't cover.
    # ------------------------------------------------------------------

    def _require_motion_allowed(
        self,
        description: str,
        allow_jogging: bool = False,
        limits_off_ok: bool = False,
        paused_permit: Optional[int] = None,
    ) -> None:
        """Raise unless motion is allowed right now.

        Args:
            description: The action, for error messages.
            allow_jogging: Accept that an axis is jogging.
            limits_off_ok: Accept that the soft limits are off.
            paused_permit: Value of `motion_interruptions` at which someone took manual
                control of a paused gantry, or None.

        Raises:
            SnapMotionError: If not connected, in `safe_mode`, the soft limits are off, or a
                motor was switched off by this program.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If an axis is jogging.
        """
        if not self._is_connected:
            raise SnapMotionError(
                0, f"{description} refused: not connected — call connect() first"
            )
        if self._safe_mode:
            raise SnapMotionError(
                0, f"{description} blocked by safe_mode — no-motion restriction active"
            )
        self._halt.require_clear(description, allow_paused=paused_permit is not None)
        if paused_permit is not None and self.motion_interruptions != paused_permit:
            raise MotionHalted(f"{description} refused: halted since manual control was taken")
        if self._limit_override.active and not limits_off_ok:
            raise SnapMotionError(
                0, f"{description} refused: soft limits are off. Call restore_soft_limits() first"
            )
        if self._motors_off:
            raise SnapMotionError(
                0,
                f"{description} refused: motors off for {sorted(self._motors_off)} (after "
                "estop()/disable()) — the axis would not move but its position would update. "
                "set_safe_mode(False) or enable() turns them back on.",
            )
        if self._jogging and not allow_jogging:
            raise MotionBusyError(
                f"{description} refused: {sorted(self._jogging)} still jogging — stop it with "
                "jog_unfenced(axis, 0) or pause() first"
            )

    def _run_motion(
        self,
        description: str,
        prepare: Callable[[MotionGuard], Callable[[], Any]],
        limits_off_ok: bool = False,
        paused_permit: Optional[int] = None,
    ) -> MoveHandle:
        """Check a move, then run it in the background.

        If the calling thread has already reserved the gantry, the move runs on that thread and
        is over when this returns. If a move fails, every axis is stopped.

        Args:
            description: The move, in words.
            prepare: Does everything that can refuse the move, and returns a function that
                carries it out. It is given the move's guard.
            limits_off_ok: Allow the move while the soft limits are off.
            paused_permit: See `_require_motion_allowed()`.

        Returns:
            A handle for the move.

        Raises:
            SnapMotionError: If motion is not allowed.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
        """
        def _require() -> None:
            self._require_motion_allowed(
                description, limits_off_ok=limits_off_ok, paused_permit=paused_permit
            )

        _require()

        def _prepare() -> Callable[[], Any]:
            # The guard first: a halt before it is caught by _require(), one after it by the guard.
            guard = self._halt.guard(description, allow_paused=paused_permit is not None)
            _require()
            execute = prepare(guard)

            def _execute() -> Any:
                logger.info("%s — started", description)
                try:
                    result = execute()
                except MotionHalted as exc:
                    logger.warning("%s — %s", description, exc)
                    raise
                except Exception:
                    logger.exception("%s — failed", description)
                    # A failed command or poll mid-traverse says nothing about
                    # whether the axes stopped — a jog or a long leg keeps
                    # going on its own. Stop everything before reporting.
                    self._stop_after_failure(description)
                    raise
                finally:
                    self._persist_position()
                logger.info("%s — completed", description)
                return result

            return _execute

        if self.arbiter.held_by_current_thread():
            return MoveHandle.run_inline(description, lambda: _prepare()())
        # timeout_s=0: a second motion call while one is running is refused
        # immediately ("motion in progress"), not queued behind it.
        return MoveHandle.run_in_background(
            description, _prepare, lambda: self.arbiter.hold(description, timeout_s=0)
        )

    def _stop_after_failure(self, description: str) -> None:
        """Stop every axis because a move failed. Never raises.

        Args:
            description: The move, for the log.
        """
        logger.error("%s failed mid-motion — stopping every axis", description)
        try:
            self.soft_stop()
        except Exception as exc:  # soft_stop already guards per axis; belt and braces
            logger.critical(
                "%s: could not stop the gantry after a failure (%s) — STOP IT BY HAND", description, exc,
            )

    def _resolve_targets(
        self,
        verb: str,
        vector: Optional[List[float]],
        X: Optional[float],
        Y: Optional[float],
        Z: Optional[float],
        Theta: Optional[float],
    ) -> Dict[str, float]:
        """Work out which axes are meant, and check the values.

        Args:
            verb: The method that was called, for error messages.
            vector: One value per configured axis, or None to use the others.
            X: Value for X, or None.
            Y: Value for Y, or None.
            Z: Value for Z, or None.
            Theta: Value for Theta, or None.

        Returns:
            The values by axis name.

        Raises:
            ValueError: If none are given, one is not finite, the list has the wrong length,
                or an axis does not exist.
        """
        axes_by_name = {axis.name: axis for axis in self._axes}
        if vector is not None:
            if len(vector) != len(self._axes):
                raise ValueError(
                    f"{verb}(vector=...) expects {len(self._axes)} values "
                    f"(one per configured axis: {[a.name for a in self._axes]}), "
                    f"got {len(vector)}"
                )
            target_by_name: Dict[str, float] = {
                axis.name: value for axis, value in zip(self._axes, vector)
            }
        else:
            target_by_name = {}
            for name, value in (("X", X), ("Y", Y), ("Z", Z), ("Theta", Theta)):
                if value is None:
                    continue
                if name not in axes_by_name:
                    raise ValueError(f"Axis {name!r} is not configured on this gantry")
                target_by_name[name] = value
            if not target_by_name:
                raise ValueError(
                    f"{verb}() requires either vector=... or at least one of X=/Y=/Z=/Theta="
                )
        for name, value in target_by_name.items():
            # A NaN formats as "nan", which the G-code word regex doesn't
            # match — the axis would silently be backfilled with its current
            # position and the move would quietly not happen.
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{verb}(): {name} target must be a finite number, got {value!r}")
        return {name: float(value) for name, value in target_by_name.items()}

    @staticmethod
    def _require_valid_speed(verb: str, speed: Optional[float]) -> None:
        """Raise unless a speed is None or a positive, finite number.

        Args:
            verb: The method that was called, for the error message.
            speed: The speed.

        Raises:
            ValueError: If it is not valid.
        """
        if speed is not None and not (isinstance(speed, (int, float)) and math.isfinite(speed) and speed > 0):
            raise ValueError(f"{verb}(): speed must be a positive finite number, got {speed!r}")

    def move_to(
        self,
        vector: Optional[List[float]] = None,
        *,
        X: Optional[float] = None,
        Y: Optional[float] = None,
        Z: Optional[float] = None,
        Theta: Optional[float] = None,
        speed: Optional[float] = None,
    ) -> MoveHandle:
        """Move to a position, checking the whole path against the fences.

        Give either a list or single axes. Axes that are left out stay where they are. X and Y
        move together in a straight line, Z roughly alongside them, and Theta afterwards.

        Example:
            >>> lab.gantry.move_to(X=500.0, Y=200.0, speed=50.0).wait()
            >>> lab.gantry.move_to([500.0, 200.0, 50.0, 0.0])

        Args:
            vector: Target of every configured axis, in order. X, Y, Z and Theta are then
                ignored.
            X: Target for X, in mm.
            Y: Target for Y, in mm.
            Z: Target for Z, in mm.
            Theta: Target for Theta, in the controller's units.
            speed: Speed, in mm/s. None keeps the speed that is set on the controller.

        Returns:
            A handle for the move, which is now running.

        Raises:
            FenceViolation: If the path enters a fence.
            ValueError: If a value is not finite, an axis does not exist, no target is given,
                or the speed is not positive.
            SnapMotionError: If not connected, in `safe_mode`, the soft limits are off, or a
                motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
        """
        target_by_name = self._resolve_targets("move_to", vector, X, Y, Z, Theta)
        self._require_valid_speed("move_to", speed)
        return self._run_motion(
            f"move_to({target_by_name})",
            lambda guard: self._plan_move_to(target_by_name, speed, guard),
        )

    def _plan_move_to(
        self, target_by_name: Dict[str, float], speed: Optional[float], guard: MotionGuard
    ) -> Callable[[], None]:
        """Read the position, check the path, and prepare the move.

        Args:
            target_by_name: Targets by axis name.
            speed: Speed, in mm/s, or None.
            guard: The move's permission to continue.

        Returns:
            A function that carries out the move.

        Raises:
            FenceViolation: If the path enters a fence.
        """
        target_by_name = dict(target_by_name)
        theta_value = target_by_name.pop("Theta", None)

        trajectory = None
        cartesian_axes = [axis for axis in self._axes if axis.name != "Theta"]
        if any(axis.name in target_by_name for axis in cartesian_axes):
            # Plan from where the gantry actually is, not from what gcode last
            # believed. Anything that moved an axis without going through
            # gcode (a scan pass, move_to_unfenced(), homing) leaves that
            # cache stale, and a stale start position is used for three
            # things at once: deciding which legs run (a move to "where the
            # cache thinks we are" silently no-ops), the fence check's path,
            # and the leg distances.
            self.gcode.sync_position_from_hardware()
            live_by_name = dict(zip(("X", "Y", "Z"), self.gcode.current_position))
            gcode_words: List[str] = []
            for axis in cartesian_axes:
                value = target_by_name.get(axis.name)
                if value is None:
                    # Backfill from the *same* reading the cache was just synced
                    # to, never a second read: two reads of a settling axis can
                    # differ by more than _POSITION_EPSILON_MM, and any such
                    # difference on an axis nobody asked to move is a phantom
                    # near-zero leg (see GCodeExecutor._sync_position_from_hardware
                    # and _apply_scaled_ramp for what those do to ACL/DCL).
                    value = live_by_name[axis.name]
                gcode_words.append(f"{axis.name}{value:.6f}")
            if speed is not None:
                gcode_words.append(f"F{speed * 60:.6f}")  # gcode feed rate is mm/min
            trajectory = self.gcode.plan("G90\nG1 " + " ".join(gcode_words))

        def _execute() -> None:
            """Move the linear axes, then Theta."""
            if trajectory is not None:
                self.gcode.execute(trajectory, guard=guard)
            if theta_value is not None:
                self._move_single_axis(self._axis_by_name("Theta"), theta_value, speed, guard)

        return _execute

    def _axis_by_name(self, name: str) -> Axis:
        """Return the configured axis with this name.

        Args:
            name: Axis name.

        Raises:
            ValueError: If there is none.
        """
        for axis in self._axes:
            if axis.name == name:
                return axis
        raise ValueError(
            f"No axis named {name!r} configured on this gantry "
            f"(configured: {[a.name for a in self._axes]})"
        )

    def _move_single_axis(
        self, axis: Axis, position: float, speed: Optional[float], guard: MotionGuard
    ) -> None:
        """Move one axis and wait for it. Does nothing if it is already there.

        Args:
            axis: The axis.
            position: Target, in mm.
            speed: Speed, in mm/s, or None to keep the present one.
            guard: The move's permission to continue.

        Raises:
            TimeoutError: If the move takes too long. It is then aborted.
            MotionHalted: If the gantry is halted.
        """
        current = self.cmd.get_actual_position(axis)
        # Skip a move to where the axis already is (within rounding of the
        # raw-unit round trip), same as GCodeExecutor._execute_linear does.
        if abs(position - current) <= _POSITION_EPSILON_MM:
            return
        if speed is not None:
            self.cmd.set_speed(axis, speed)
        with guard.issuing():
            self.cmd._begin_move_to(axis, position)
        self._wait_for_axis_move_finished(
            axis,
            predicted_s=predicted_move_s(position - current, speed),
            check_halt=guard.check,
        )

    def move_to_unfenced(
        self, axis: "Axis | AxisHandle | str", position: float, speed: Optional[float] = None
    ) -> MoveHandle:
        """Move one axis to a position without checking the fences.

        For finding out where fences should be, or for getting out of one. Each use is logged as
        a warning. Works even while the soft limits are off.

        Warning:
            Nothing checks what is in the way. Watch the gantry.

        Args:
            axis: Name, `Axis` or `AxisHandle`.
            position: Target, in mm.
            speed: Speed, in mm/s. None keeps the speed that is set on the controller.

        Returns:
            A handle for the move, which is now running.

        Raises:
            ValueError: If the position is not finite, the speed is not positive, or the axis
                does not exist.
            SnapMotionError: If not connected, in `safe_mode`, or a motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
        """
        target = self._resolve_axis_handle(axis)._axis
        if not math.isfinite(position):
            raise ValueError(f"move_to_unfenced(): position must be finite, got {position!r}")
        self._require_valid_speed("move_to_unfenced", speed)
        description = f"move_to_unfenced({target.name}={position})"
        logger.warning("%s — NO FENCE CHECK", description)

        def _prepare(guard: MotionGuard) -> Callable[[], None]:
            def _execute() -> None:
                try:
                    self._move_single_axis(target, position, speed, guard)
                finally:
                    self._sync_position_after_direct_motion(description)
            return _execute

        return self._run_motion(description, _prepare, limits_off_ok=True)

    def step_unfenced(
        self,
        axis: "Axis | AxisHandle | str",
        delta: float,
        speed: Optional[float] = None,
        paused_permit: Optional[int] = None,
    ) -> MoveHandle:
        """Move one axis by a distance, within the soft limits but without checking fences.

        This is what the joystick uses.

        Warning:
            Nothing checks what is in the way. Watch the gantry.

        Args:
            axis: Name, `Axis` or `AxisHandle`.
            delta: Signed distance, in mm.
            speed: Speed, in mm/s. None keeps the speed that is set on the controller.
            paused_permit: Value of `motion_interruptions` at which someone took manual
                control of a paused gantry. Allows the step despite the pause, unless there
                was another interruption since. A stop or estop is never overridden.

        Returns:
            A handle for the move, which is now running.

        Raises:
            SoftLimitExceeded: If the axis is outside its soft limits, or would be.
            ValueError: If the distance is not finite, the speed is not positive, or the axis
                does not exist.
            SnapMotionError: If not connected, in `safe_mode`, or a motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
        """
        axis_obj = self._resolve_axis_handle(axis)._axis
        if not math.isfinite(delta):
            raise ValueError(f"step_unfenced(): delta must be finite, got {delta!r}")
        self._require_valid_speed("step_unfenced", speed)
        description = f"step_unfenced({axis_obj.name}{delta:+g})"

        def _prepare(guard: MotionGuard) -> Callable[[], None]:
            start = self.cmd.get_actual_position(axis_obj)
            target = start + delta
            self._require_within_soft_limits(axis_obj, start, target)
            logger.warning("%s from %.3f to %.3f — NO FENCE CHECK", description, start, target)

            def _execute() -> None:
                try:
                    self._move_single_axis(axis_obj, target, speed, guard)
                finally:
                    self._sync_position_after_direct_motion(description)
            return _execute

        return self._run_motion(
            description, _prepare, limits_off_ok=True, paused_permit=paused_permit
        )

    def _require_within_soft_limits(self, axis: Axis, start: float, target: float) -> None:
        """Raise unless a step begins and ends within the axis's soft limits.

        Theta has none and always passes.

        Args:
            axis: The axis.
            start: Present position, in mm.
            target: Position after the step, in mm.

        Raises:
            SoftLimitExceeded: If either is outside.
        """
        if not self.cmd._is_linear(axis):
            return  # Theta has no limits, and reading them times out
        negative, positive = self.cmd.get_negative_limit(axis), self.cmd.get_positive_limit(axis)
        if not negative - _LIMIT_NOISE_MM <= start <= positive + _LIMIT_NOISE_MM:
            raise SoftLimitExceeded(
                f"{axis.name} step refused: it is at {start:.3f} mm, outside its soft limits "
                f"({negative:.3f} to {positive:.3f} mm). Switch the limits off, step back in, "
                "and switch them on again"
            )
        if not negative <= target <= positive:
            limit = negative if target < negative else positive
            raise SoftLimitExceeded(
                f"{axis.name} step to {target:.3f} mm refused: soft limit is {limit:.3f} mm"
            )

    def jog_unfenced(self, axis: "Axis | AxisHandle | str", speed: float) -> None:
        """Move one axis at a constant speed until told to stop.

        Stop it with `jog_unfenced(axis, 0)`, which waits until the axis is still, or with
        `pause()`, `stop()` or `estop()`. Other moves are refused meanwhile.

        Warning:
            Neither fences nor soft limits apply. If this program or the link dies, the axis
            keeps going until a limit switch. Jog slowly, and watch the gantry.

        Args:
            axis: Name, `Axis` or `AxisHandle`.
            speed: Signed speed, in mm/s. 0 stops the axis, and is always allowed.

        Raises:
            ValueError: If the speed is not finite or the axis does not exist.
            SnapMotionError: If not connected, in `safe_mode`, or a motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
            TimeoutError: If the axis does not come to rest after a stop.
        """
        target = self._resolve_axis_handle(axis)._axis
        if not math.isfinite(speed):
            raise ValueError(f"jog_unfenced(): speed must be finite, got {speed!r}")
        if speed == 0:
            try:
                self.cmd.begin_stop(target)
                self._wait_for_axis_move_finished(target)
            finally:
                self._jogging.discard(target.name)
                self._sync_position_after_direct_motion("jog_unfenced(0)")
            return
        description = f"jog_unfenced({target.name}, {speed} mm/s)"
        self._require_motion_allowed(description, allow_jogging=True, limits_off_ok=True)
        logger.warning("%s — NO FENCE CHECK, NO SOFT LIMITS; stop with jog_unfenced(%r, 0) or pause()",
                       description, target.name)
        with self.arbiter.hold(description, timeout_s=0):
            guard = self._halt.guard(description)
            with guard.issuing():
                self._jogging.add(target.name)
                self.cmd._jog(target, speed)

    def plan_scan_move(self, axis: "Axis | AxisHandle | str", end_mm: float) -> MotionGuard:
        """Check a scan pass without starting it.

        For scans that start the move themselves. Send the command that starts the move inside
        the guard's `issuing()`, and call its `check()` while waiting.

        Args:
            axis: Name, `Axis`, `AxisHandle` or the controller's name, such as `"A1"`.
            end_mm: End position, in mm.

        Returns:
            The pass's permission to continue.

        Raises:
            RuntimeError: If the calling thread has not reserved the gantry with
                `arbiter.hold()`.
            FenceViolation: If the path enters a fence.
            ValueError: If the position is not finite or the axis does not exist.
            SnapMotionError: If not connected, in `safe_mode`, the soft limits are off, or a
                motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If an axis is jogging.
        """
        target = self._resolve_scan_axis(axis)
        if not math.isfinite(end_mm):
            raise ValueError(f"scan end_mm must be finite, got {end_mm!r}")
        description = f"scan pass {target.name} -> {end_mm:.1f}mm"
        if not self.arbiter.held_by_current_thread():
            raise RuntimeError(f"{description}: hold gantry.arbiter for the whole pass first")
        self._require_motion_allowed(description)
        guard = self._halt.guard(description)
        if target.name in ("X", "Y", "Z"):
            self.gcode.sync_position_from_hardware()
            start = self.gcode.current_position
            end = list(start)
            end[("X", "Y", "Z").index(target.name)] = end_mm
            violations = self.checker.check_segment(start, tuple(end))
            if violations:
                raise violations[0]
        return guard

    def begin_scan_move(
        self, axis: "Axis | AxisHandle | str", end_mm: float, feed_rate_mm_s: float
    ) -> MotionGuard:
        """Check a scan pass and start it, without waiting for it to finish.

        For scans that have to do something while the axis is moving. The caller must wait for
        the end, and call the guard's `check()` meanwhile.

        Args:
            axis: Name, `Axis`, `AxisHandle` or the controller's name, such as `"A1"`.
            end_mm: End position, in mm.
            feed_rate_mm_s: Speed, in mm/s. It stays set on the axis.

        Returns:
            The pass's permission to continue.

        Raises:
            RuntimeError: If the calling thread has not reserved the gantry with
                `arbiter.hold()`.
            FenceViolation: If the path enters a fence.
            ValueError: If the position is not finite, the speed is not positive, or the axis
                does not exist.
            SnapMotionError: If not connected, in `safe_mode`, the soft limits are off, or a
                motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If an axis is jogging.
        """
        self._require_valid_speed("begin_scan_move", feed_rate_mm_s)
        guard = self.plan_scan_move(axis, end_mm)
        target = self._resolve_scan_axis(axis)
        self.cmd.set_speed(target, feed_rate_mm_s)
        with guard.issuing():
            self.cmd._begin_move_to(target, end_mm)
        return guard

    def _resolve_scan_axis(self, axis: "Axis | AxisHandle | str") -> Axis:
        """Return the axis given in any form, including the controller's, such as `"A1"`.

        Args:
            axis: Name, `Axis`, `AxisHandle` or the controller's name.

        Raises:
            ValueError: If there is no such axis.
        """
        if isinstance(axis, str) and axis[:1] == "A" and axis[1:].isdigit():
            index = int(axis[1:])
            for configured in self._axes:
                if configured.index == index:
                    return configured
            raise ValueError(f"No configured axis has BLC token {axis!r}")
        return self._resolve_axis_handle(axis)._axis

    def set_position(
        self,
        vector: Optional[List[float]] = None,
        *,
        X: Optional[float] = None,
        Y: Optional[float] = None,
        Z: Optional[float] = None,
        Theta: Optional[float] = None,
    ) -> bool:
        """Tell the controller where the gantry is. Nothing moves.

        For use when the true position is known, such as after measuring it. To move, use
        `move_to()`.

        Warning:
            Fences and soft limits rely on this. A wrong value makes both useless.

        Args:
            vector: Position of every configured axis, in order. X, Y, Z and Theta are then
                ignored.
            X: Position of X, in mm.
            Y: Position of Y, in mm.
            Z: Position of Z, in mm.
            Theta: Position of Theta, in the controller's units.

        Returns:
            True.

        Raises:
            ValueError: If a value is not finite, an axis does not exist, or none is given.
            SnapMotionError: If the controller refuses. In `safe_mode` it always does.
        """
        axes_by_name = {axis.name: axis for axis in self._axes}
        target_by_name = self._resolve_targets("set_position", vector, X, Y, Z, Theta)
        for name, value in target_by_name.items():
            self.cmd.set_actual_position(axes_by_name[name], value)
        self._sync_position_after_direct_motion("set_position()")
        return True

    def soft_stop(self) -> None:
        """Start slowing every axis to a stop. Motion stays allowed afterwards. Never raises.

        Brakes and motors are left alone. To keep the gantry from moving again, use `pause()` or
        `stop()`, which also cancel the remaining steps of a move.
        """
        for axis in self._axes:
            try:
                self.cmd.begin_stop(axis)
                self._jogging.discard(axis.name)  # BST ends a jog
            except Exception as exc:
                logger.error("Error soft-stopping %s: %s", axis.name, exc)
        # Best-effort: BST isn't blocking, so this reads position while
        # still decelerating, not at final rest (same caveat noted in
        # _persist_position()'s docstring), but that's still far closer to
        # reality than the stale pre-move state.
        self._sync_position_after_direct_motion("soft_stop()")

    def resync_position(self, source: str) -> None:
        """Read the position again after something moved the gantry directly. Never raises.

        Also saves it to the checkpoint file, if there is one.

        Args:
            source: What moved it, for the log.
        """
        self._sync_position_after_direct_motion(source)

    def _sync_position_after_direct_motion(self, source: str) -> None:
        """Read the position for the next fence check, and save it. Never raises.

        Args:
            source: What moved the gantry, for the log.
        """
        try:
            self.gcode.sync_position_from_hardware()
        except Exception as exc:
            logger.error("Error resyncing gcode position after %s: %s", source, exc)
        self._persist_position()

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------

    def pause(self) -> Optional[str]:
        """Slow to a stop, and refuse motion until `resume()`.

        A running move is cancelled, and `resume()` does not continue it. Motors and brakes are
        left as they are. Never raises.

        Returns:
            A note if a rangefinder pass was cut short, or None.
        """
        self._halt.trip(HaltLevel.PAUSE, "pause()")
        note = self._stop_agent_scan("pause()")
        self.soft_stop()
        return note

    def resume(self) -> Optional[str]:
        """Allow motion again after `pause()`. Nothing moves.

        Soft limits that are off are restored first. If that fails, the gantry stays paused.

        Returns:
            None if motion is allowed, or a note saying why it is not.
        """
        if self._halt.level is HaltLevel.PAUSE and self._limit_override.active:
            try:
                # Long enough for a move that the pause has just cut short.
                with self.arbiter.hold("resume()", timeout_s=2.0):
                    restored = self._restore_soft_limits_now()
            except MotionBusyError as exc:
                logger.error("Gantry not resumed: %s", exc)
                restored = False
            if not restored:
                return "gantry still paused: soft limits could not be confirmed restored"
        if not self._halt.clear(up_to=HaltLevel.PAUSE):
            level = self._halt.level.name.lower()
            logger.warning("Gantry not resumed: it is %s — call rearm() instead", level)
            return f"gantry still {level}ped — not resumed; rearm() is required"
        return None

    def estop(self) -> Optional[str]:
        """Abort all motion at once, apply the brakes and switch the motors off.

        Axes stop without slowing down first. Motion is refused until `rearm()`. Never raises.

        Returns:
            A note if a rangefinder pass was cut short, or None. Other problems are only
            logged.
        """
        self._halt.trip(HaltLevel.ESTOP, "estop()")
        note = self._stop_agent_scan("estop()")
        try:
            self.cmd.shutdown(axes=self._axes, io_map=self._io_map)
        except Exception as exc:
            logger.error("Error during gantry emergency stop: %s", exc)
        self._jogging.clear()  # ABT ends a jog
        # Recorded even if some MTR 0 failed: assume off until turned on again.
        self._motors_off.update(axis.name for axis in self._axes)
        return note

    def rearm(self) -> bool:
        """Clear any halt, and turn `safe_mode` on. Nothing moves.

        Call `set_safe_mode(False)` afterwards to allow motion. That also switches the motors back
        on and releases the brakes.

        Returns:
            True if the halt is cleared and `safe_mode` is on. False if that failed, or if the
            gantry was halted again meanwhile.
        """
        self._halt.clear(up_to=HaltLevel.ESTOP)
        ok = self._safe_mode or bool(self.set_safe_mode(True))
        return ok and self._halt.level is None

    @property
    def halted(self) -> Optional[str]:
        """`"pause"`, `"stop"` or `"estop"` while halted, otherwise None."""
        return self._halt.level.name.lower() if self._halt.level else None

    @property
    def motion_interruptions(self) -> int:
        """How many times something has interrupted motion. It never goes down.

        Counts every halt, `safe_mode` being turned on, and the link being closed. Two equal
        readings mean that nothing happened in between.
        """
        return self._halt.generation + self._permission_losses

    @property
    def permission_losses(self) -> int:
        """The part of `motion_interruptions` that was not a halt."""
        return self._permission_losses

    def set_safe_mode(self, enabled: bool) -> bool:
        """Forbid or allow motion. Nothing moves.

        Turning it off switches the motors on, releases the brakes on Y and Z, and sends the soft
        limits. Turning it on stops all axes and applies the brakes first. Over the Pi, either one
        reconnects, which takes a moment.

        Warning:
            Turn it off only when you can see the gantry and its path is clear. It stays off
            until you turn it back on.

        Args:
            enabled: True to forbid motion, False to allow it.

        Returns:
            True on success. False if reconnecting failed.

        Raises:
            SnapMotionError: If turning it off while not connected.
        """
        if not enabled and not self._is_connected:
            raise SnapMotionError(
                0,
                "Cannot disable safe_mode while disconnected — call connect() first "
                "(lab.connect_all() or gantry.connect()). Nothing was changed.",
            )
        if enabled:
            self._permission_losses += 1
        if enabled and self._is_connected and not self._safe_mode:
            # Stop and brake *before* the gate closes. Once safe_mode is on,
            # the transport's allowlist (and the relaunched Pi agent's) would
            # refuse anything but reads and stop-class commands — this used
            # to flip the flag first, so the brake commands that followed
            # were refused and Y/Z were left released with motors on.
            try:
                self.soft_stop()
                self._engage_brakes()
            except Exception as exc:
                # Closing the gate matters more than a clean brake park —
                # never leave motion enabled because a brake write failed.
                logger.error("set_safe_mode(True): could not stop/brake before gating: %s", exc)
            self._restore_soft_limits_now()  # limit writes are refused once the gate closes
        elif self._is_connected and not self._safe_mode:
            # Already enabled: the link may be relaunched below, and if that
            # fails the limits would stay wide.
            self._restore_soft_limits_now()
        self._safe_mode = enabled
        if hasattr(self._connection, "safe_mode"):
            self._connection.safe_mode = enabled
        if isinstance(self._connection, PiGantryConnection) and self._is_connected:
            # Not disconnect(): the agent running now still has the old gate, so
            # restoring soft limits through it would fail with a false alarm.
            # _open_link() releases the brakes and applies soft limits itself
            # when enabled=False (it checks self._safe_mode).
            self._close_link()
            return self._open_link()
        if self._is_connected and not enabled:
            self._enable_and_release_brakes()
            self._apply_soft_limits()
        return True

    def _run_homing(self, description: str, body: Callable[[], Any]) -> MoveHandle:
        """Run a homing routine in the background, and read the position afterwards.

        Args:
            description: The routine, in words.
            body: Carries it out.

        Returns:
            A handle for the routine.
        """
        def _prepare(guard: MotionGuard) -> Callable[[], Any]:
            def _execute() -> Any:
                self.homing._guard = guard
                try:
                    return body()
                finally:
                    self.homing._guard = None
                    self._sync_position_after_direct_motion(description)
            return _execute

        return self._run_motion(description, _prepare)

    def home(self) -> MoveHandle:
        """Home every axis in the configured order, by default Z, then X, then Y.

        Each axis drives to its home switch, which becomes its 0, and comes to rest a little way
        off. Theta is not homed.

        Warning:
            Fences do not apply. Z goes first and drives down, and X and Y then move with Z
            near its lower end. Make sure that the whole path is clear, including below the
            instruments, and watch the gantry.

        Returns:
            A handle for the move, which is now running. Its `wait()` raises `HomingFailed` if
            an axis could not be homed.

        Raises:
            SnapMotionError: If not connected, in `safe_mode`, the soft limits are off, or a
                motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
        """
        def _home_all() -> bool:
            result = self.homing.home_all()
            if not result.success:
                raise HomingFailed(
                    f"home() did not complete — homed {sorted(result.axis_results)} before "
                    f"failing: {result.error}"
                )
            return True

        return self._run_homing("home()", _home_all)

    def home_axis(self, axis: "Axis | AxisHandle | str") -> MoveHandle:
        """Home one axis. See `home()`.

        Warning:
            Fences do not apply, and Z homes by driving down. Make sure that the path is
            clear. Before homing X or Y, raise Z if an instrument could hit something.

        Args:
            axis: Name, `Axis` or `AxisHandle`.

        Returns:
            A handle for the move, which is now running. Its `result` is the axis's final
            position, in mm.

        Raises:
            ValueError: If the axis does not exist.
            SnapMotionError: If not connected, in `safe_mode`, the soft limits are off, or a
                motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
        """
        target = self._resolve_axis_handle(axis)._axis
        return self._run_homing(
            f"home_axis({target.name})", lambda: self.homing.home_axis(target)
        )

    def locate_limit_switch(self, axis: "Axis | AxisHandle | str") -> MoveHandle:
        """Drive an axis to its far limit switch, to measure its travel.

        Home the axis first. The zero is not changed.

        Warning:
            Fences do not apply, and the switch's place and polarity are assumed. See
            `HomingProcedure.locate_limit_switch()`. Watch the axis, with a hand on the
            emergency stop.

        Args:
            axis: Name, `Axis` or `AxisHandle`.

        Returns:
            A handle for the move, which is now running. Its `result` is the switch's position,
            in mm.

        Raises:
            ValueError: If the axis does not exist.
            SnapMotionError: If not connected, in `safe_mode`, the soft limits are off, or a
                motor is off.
            MotionHalted: If the gantry is halted.
            MotionBusyError: If something else is moving the gantry.
        """
        target = self._resolve_axis_handle(axis)._axis
        return self._run_homing(
            f"locate_limit_switch({target.name})",
            lambda: self.homing.locate_limit_switch(target),
        )

    def enable(self) -> None:
        """Switch every motor on. Brakes are left as they are.

        `set_safe_mode(False)` does this too, and releases the brakes.

        Raises:
            SnapMotionError: If the controller refuses. In `safe_mode` it always does.
        """
        for axis in self._axes:
            self.cmd.set_motor(axis, True)
            self._motors_off.discard(axis.name)

    def disable(self) -> None:
        """Switch every motor off, so that the gantry can be moved by hand.

        Motion is refused until the motors are on again. The controller does not notice if the
        gantry is moved by hand, so home it afterwards.

        Warning:
            A motor that is off holds nothing. Apply the brake on Z first, or it can drop.

        Raises:
            SnapMotionError: If the controller refuses. In `safe_mode` it always does.
        """
        for axis in self._axes:
            self._motors_off.add(axis.name)
            self.cmd.set_motor(axis, False)

    def wait_for_move(self, timeout: Optional[float] = None, predicted_s: float = 0.0) -> None:
        """Wait for the X/Y group to finish moving.

        For moves that were started through `cmd`. Otherwise, use the `wait()` of the `MoveHandle`.

        Args:
            timeout: Seconds to wait. None derives it from `predicted_s`, and is at least 10 s.
            predicted_s: How long the move should take, in seconds. Give it if you can, because
                the controller is then asked less often.

        Raises:
            TimeoutError: If the group is still moving. It is not stopped.
        """
        if not poll_until_move_finished(
            self.cmd.group_move_is_finished, predicted_s=predicted_s, timeout_s=timeout
        ):
            effective_timeout = resolve_timeout_s(predicted_s, timeout)
            raise TimeoutError(f"Gantry move did not finish within {effective_timeout:.0f}s")

    def _wait_for_axis_move_finished(
        self,
        axis: Axis,
        timeout: Optional[float] = None,
        predicted_s: float = 0.0,
        check_halt: Optional[Callable[[], None]] = None,
    ) -> None:
        """Wait for one axis, and abort it if it takes too long.

        Args:
            axis: The axis.
            timeout: Seconds to wait. None derives it from `predicted_s`.
            predicted_s: How long the move should take, in seconds.
            check_halt: Called while waiting. Raises if the gantry is halted.

        Raises:
            TimeoutError: If it took too long.
        """
        if not poll_until_move_finished(
            lambda: self.cmd.move_is_finished(axis), predicted_s=predicted_s, timeout_s=timeout,
            check_halt=check_halt,
        ):
            self.cmd.abort(axis)
            effective_timeout = resolve_timeout_s(predicted_s, timeout)
            raise TimeoutError(f"{axis.name} move did not finish within {effective_timeout:.0f}s — aborted")


def _build_transport(config: Dict[str, Any]) -> SnapConnection:
    """Create the link that `gantry.transport` names.

    Args:
        config: The `gantry` section. `transport` is `"pi_agent"` (the default),
            `"ethernet"`, `"rs232"`, `"simulated"` or `"socket_bridge"`, which is no longer
            in use.

    Returns:
        The link, not yet connected.

    Raises:
        ValueError: If the transport is unknown.
        KeyError: If a setting that it needs is missing.
    """
    transport = config.get("transport", "pi_agent")

    if transport == "simulated":
        # Offline rehearsal — no serial port, no Pi, no PLC. See
        # laguna.simulation for what this does and does not prove.
        from ...simulation import SimulatedSnapConnection

        return SimulatedSnapConnection()

    if transport == "socket_bridge":
        # Retired path (2026-08-02): a raw TCP<->serial passthrough
        # (serial_bridge.py) hand-started on the Pi. Still buildable if
        # configured explicitly, but no longer the default and nothing
        # should start that bridge again — it exposed an unauthenticated
        # port straight to the controller's ASCII interpreter, and could
        # hold the serial port alongside gantry_agent.py without either
        # noticing. See archive/docs-pre-rework:docs/MACRON_GANTRY.md, "Retired: serial_bridge.py".
        # pyserial's serial_for_url() understands socket:// URLs.
        host = config["host"]
        port = config.get("bridge_port", 9700)
        return RS232Connection(
            port=f"socket://{host}:{port}", baudrate=config.get("remote_baud", 9600)
        )

    if transport == "pi_agent":
        return PiGantryConnection(
            host=config["host"],
            ssh_user=config.get("ssh_user", "oak"),
            ssh_key=config.get("ssh_key"),
            remote_serial_device=config["remote_serial_device"],
            remote_baud=config.get("remote_baud", 9600),
            safe_mode=config.get("safe_mode", True),
        )

    if transport == "ethernet":
        eth = config.get("ethernet", {})
        return EthernetConnection(host=eth["host"], port=eth.get("port", 23))

    if transport == "rs232":
        rs = config.get("rs232", {})
        return RS232Connection(port=rs["port"], baudrate=rs.get("baud", 9600))

    raise ValueError(f"Unknown gantry transport: {transport!r}")


def _build_io_map(axes_cfg: List[Dict[str, Any]]) -> IOMap:
    """Create the wiring table, with the brakes and Theta switch from the configuration.

    Args:
        axes_cfg: The `gantry.axes` list.

    Returns:
        The wiring table. The other switches keep their defaults.
    """
    kwargs: Dict[str, Any] = {}
    for entry in axes_cfg:
        name = entry.get("name", "").lower()
        if name == "y":
            if entry.get("brake_output") is not None:
                kwargs["y_brake_output"] = entry["brake_output"]
        elif name == "z":
            if entry.get("brake_output") is not None:
                kwargs["z_brake_output"] = entry["brake_output"]
        elif name == "theta":
            if entry.get("limit_input") is not None:
                kwargs["theta_limit_input"] = entry["limit_input"]
    return IOMap(**kwargs)


def _build_soft_limits(
    axes_cfg: List[Dict[str, Any]],
) -> Dict[str, Tuple[Optional[float], Optional[float]]]:
    """Collect the soft limits from the configuration.

    Args:
        axes_cfg: The `gantry.axes` list.

    Returns:
        Lower and upper limit in mm, by axis name. Axes without any are left out.
    """
    limits: Dict[str, Tuple[Optional[float], Optional[float]]] = {}
    for entry in axes_cfg:
        neg = entry.get("soft_negative_limit_mm")
        pos = entry.get("soft_positive_limit_mm")
        if neg is not None or pos is not None:
            limits[entry["name"]] = (neg, pos)
    return limits


def _build_homing_config(
    homing_cfg: Dict[str, Any], axes_cfg: List[Dict[str, Any]], io_map: IOMap
) -> HomingConfig:
    """Create the homing settings from the configuration.

    Args:
        homing_cfg: The `gantry.homing` section.
        axes_cfg: The `gantry.axes` list.
        io_map: Wiring of the switches.

    Returns:
        The settings. Each axis homes toward its negative end, onto a switch that reads low
        when triggered, unless the configuration says otherwise.

    Raises:
        KeyError: If the order names an unknown axis.
        ValueError: If `home_switch` is neither `"home"` nor `"limit"`, or has no input.
    """
    config = HomingConfig(
        homing_speed=homing_cfg.get("speed_mm_s", 10.0),
        standoff_distance=homing_cfg.get("standoff_mm", 5.0),
    )
    order_names = homing_cfg.get("order")
    if order_names:
        resolved = []
        for name in order_names:
            axis = _lookup_axis(axes_cfg, name)
            if axis is None:
                raise KeyError(f"homing.order references unknown axis {name!r}")
            resolved.append(axis)
        config.home_order = tuple(resolved)

    axis_configs: Dict[Axis, AxisHomingConfig] = {}
    home_channels = {X_AXIS: io_map.x_home_input, Y_AXIS: io_map.y_home_input, Z_AXIS: io_map.z_home_input}
    limit_channels = {X_AXIS: io_map.x_limit_input, Y_AXIS: io_map.y_limit_input, Z_AXIS: io_map.z_limit_input}
    for entry in axes_cfg:
        axis = _lookup_axis(axes_cfg, entry.get("name", ""))
        if axis is None or axis not in config.home_order or axis not in home_channels:
            continue  # Theta has no home/limit switch homing support on this hardware

        switch = entry.get("home_switch", "home")
        if switch == "home":
            index = home_channels[axis]
        elif switch == "limit":
            index = limit_channels[axis]
        else:
            raise ValueError(
                f"axes[name={entry.get('name')!r}].home_switch must be 'home' or 'limit', got {switch!r}"
            )
        if index is None:
            raise ValueError(
                f"axes[name={entry.get('name')!r}].home_switch={switch!r} but IOMap has no "
                f"{switch}_input channel configured for this axis — set it in the axes config "
                f"(brake/limit fields) or pass a fully-populated io_map"
            )

        axis_configs[axis] = AxisHomingConfig(
            input_index=index,
            # Confirmed on hardware 2026-08-25: home switches read LOW when
            # triggered (normally-closed wiring) — default matches that,
            # override per axis with "home_trip_on_high" if a given switch
            # differs.
            trip_on_high=entry.get("home_trip_on_high", False),
            homing_direction=entry.get("home_direction", -1.0),
            max_travel_mm=entry.get("max_travel_mm"),
        )
    config.axis_configs = axis_configs
    return config


def _resolve_gcode_axes(axes_cfg: List[Dict[str, Any]]) -> Tuple[Axis, Axis]:
    """Return the X and Y axes, from the configuration if it has both.

    Args:
        axes_cfg: The `gantry.axes` list.
    """
    resolved = [axis for axis in (_lookup_axis(axes_cfg, name) for name in ("X", "Y")) if axis]
    if len(resolved) == 2:
        return tuple(resolved)
    return (X_AXIS, Y_AXIS)


def _build_fences(fence_configs: List[Dict[str, Any]]) -> List[Fence]:
    """Create the fences from the configuration.

    Args:
        fence_configs: The `gantry.fences` list. Each has a `type`, `"box"` or
            `"cylinder"`, a `name` and its dimensions in mm.

    Returns:
        The fences.

    Raises:
        ValueError: If a type is unknown.
        KeyError: If a dimension is missing.
    """
    fences: List[Fence] = []
    for f in fence_configs:
        kind = f.get("type")
        if kind == "box":
            x_min, x_max = f["x"]
            y_min, y_max = f["y"]
            z_min, z_max = f["z"]
            fences.append(BoxFence(f["name"], x_min, x_max, y_min, y_max, z_min, z_max))
        elif kind == "cylinder":
            z_min, z_max = f["z"]
            fences.append(
                CylinderFence(f["name"], f["center_x"], f["center_y"], f["radius"], z_min, z_max)
            )
        else:
            raise ValueError(f"Unknown fence type: {kind!r}")
    return fences
