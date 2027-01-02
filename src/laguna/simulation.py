"""Rehearse an experiment without hardware.

`FlumeLab(..., simulate=True)` passes its config through `simulate_config()`,
which points every subsystem at a simulated backend. The scheduler, clock,
event log and safety verbs are the real ones.

Warning:
    A clean rehearsal does not show that a run is safe. Moves finish
    instantly, limits are stored but not enforced, and sensors return NaN.
    A rehearsal cannot reveal a mounting sign error, a feed rate the gantry
    cannot reach, or a target outside the work envelope.
"""

from __future__ import annotations

import logging
import re
from typing import Any, Dict, Optional, Tuple

logger = logging.getLogger(__name__)


class SimulatedSnapConnection:
    """Stand-in for `SnapConnection` that models a gantry in memory.

    It answers the SNAP commands that the gantry driver sends. Every move
    completes at once, and axes keep the positions they are sent to. Unknown
    commands answer `"0"`.

    Attributes:
        sent: Every command received, oldest first.
        axes: Model state by axis token, such as `"A1"`. Each holds the position
            `acp`, the speed `spd` and the motor state `mtr`.
        outputs: Output bits that have been set, by bit number.
    """

    #: "A1 ACP", "C1 BMT 10 0", "SOB 4 1" ...
    _COMMAND = re.compile(r"^(?P<prefix>[AC]\d+|SOB|INB)\s*(?P<verb>[A-Z]{3})?\s*(?P<args>.*)$")

    def __init__(self) -> None:
        """Create a disconnected gantry with no axis state."""
        self._connected = False
        self.sent: list = []
        #: axis token -> {"acp": mm, "spd": mm/s, "mtr": bool}
        self.axes: Dict[str, Dict[str, Any]] = {}
        self.outputs: Dict[str, int] = {}
        #: Which axes a coordinated group command addresses, in order. The
        #: gcode path drives X/Y as group 1 — see GCodeExecutor's Z/XY split.
        self._group_members = ["A1", "A2"]

    # -- SnapConnection interface --------------------------------------

    def connect(self) -> None:
        """Mark the connection open."""
        self._connected = True
        logger.info("Simulated gantry connected (no hardware)")

    def disconnect(self) -> None:
        """Mark the connection closed."""
        self._connected = False

    @property
    def is_connected(self) -> bool:
        """Whether `connect()` has been called without a later `disconnect()`."""
        return self._connected

    def send(self, command: str, timeout: Optional[float] = None) -> str:
        """Record a command and answer it.

        Answers even when not connected.

        Args:
            command: SNAP command text.
            timeout: Ignored. Present to match `SnapConnection.send()`.

        Returns:
            The reply text.
        """
        self.sent.append(command)
        return self._answer(command.strip())

    # -- the model ------------------------------------------------------

    def _axis(self, token: str) -> Dict[str, Any]:
        """Return an axis's state, creating it at position 0 if new.

        Args:
            token: Axis token, such as `"A1"`.

        Returns:
            The mutable state dict.
        """
        return self.axes.setdefault(token, {"acp": 0.0, "spd": 10.0, "mtr": False})

    def _answer(self, command: str) -> str:
        """Apply a command to the model and build its reply.

        Args:
            command: SNAP command text without surrounding whitespace.

        Returns:
            The reply text. `"0"` for commands that the model does not know.
        """
        match = self._COMMAND.match(command)
        if not match:
            return "0"
        prefix = match.group("prefix")
        verb = (match.group("verb") or "").upper()
        args = match.group("args").split()

        if prefix == "SOB":                      # set output bit (brakes)
            if len(args) >= 2:
                self.outputs[args[0]] = int(args[1])
            return "0"
        if prefix == "INB":                      # read input bit
            return "0"

        # A coordinated group command (C1) drives its member axes. Without
        # this a rehearsed move appeared to do nothing — reading A1 ACP after
        # "C1 BMT ..." returned 0 — which would make a survey look like it
        # never moved and hide exactly the mistakes rehearsal is for.
        if prefix.startswith("C") and verb in ("BMT", "MVT", "BMB", "MVB"):
            for i, value in enumerate(args):
                member = self._group_members[i] if i < len(self._group_members) else None
                if member is None:
                    continue
                target = self._axis(member)
                if verb in ("BMT", "MVT"):
                    target["acp"] = float(value)
                else:
                    target["acp"] += float(value)
            return "0"

        axis = self._axis(prefix)
        if verb == "ACP":
            if args:                             # write: redefine position
                axis["acp"] = float(args[0])
            return f"{axis['acp']:.4f}"
        if verb == "SPD":
            if args:
                axis["spd"] = float(args[0])
            return f"{int(axis['spd'] * 1000) / 1000:.3f}"  # the real one cuts here too
        if verb in ("BMT", "MVT"):               # absolute move
            if args:
                axis["acp"] = float(args[0])
            return "0"
        if verb in ("BMB", "MVB"):               # relative move
            if args:
                axis["acp"] += float(args[0])
            return "0"
        if verb == "MIF":                        # move finished?
            return "1"                           # instantly, by construction
        if verb in ("NLT", "PLT"):               # stored, never enforced
            if args:
                axis[verb] = float(args[0])
            return f"{axis.get(verb, -1000.0 if verb == 'NLT' else 1000.0):.4f}"
        if verb == "MTR":
            if args:
                axis["mtr"] = bool(int(args[0]))
            return "1" if axis["mtr"] else "0"
        if verb in ("BST", "ABT", "STP"):
            return "0"
        if verb == "INI":
            return "0"
        # Unknown queries answer 0 rather than raising: a rehearsal should
        # not fall over on a command the model doesn't know about.
        return "0"


def simulated_gocator_lib() -> Any:
    """Create a stand-in for the Gocator SDK library.

    Returns:
        A `SimulatedGoSdkLib`.
    """
    from .scanner.simulation import SimulatedGoSdkLib

    return SimulatedGoSdkLib()


#: Config sections with a simulated backend (see SimulatedSnapConnection,
#: SimulatedGoSdkLib, and the weir/flow/gauge/pi_cameras/dslr_cameras/
#: od2000/wtt12l "simulated" flag each subsystem's own connect()/action
#: methods check directly — weir/flow/gauge are MQTT clients now, so their
#: "simulated" path just skips MQTT entirely rather than swapping in a
#: fake serial driver). This is now every entry in
#: laguna.registry.SUBSYSTEM_REGISTRY — simulate=True rehearses the whole
#: opt-in rig, not a subset of it.
_SIMULATED_SECTIONS = ("gantry", "gocator", "weir", "flow", "gauge",
                        "pi_cameras", "dslr_cameras", "od2000", "wtt12l",
                        "joystick")

#: Sections that would otherwise construct a real hardware controller with
#: no simulated backend to fall back to. Empty today — kept as the
#: fail-closed guard for whatever gets added to the registry next without a
#: simulated path yet, rather than deleting the mechanism. Dropped under
#: simulate=True rather than silently connecting to real hardware during
#: what is supposed to be a rehearsal.
_NO_SIMULATED_BACKEND: Tuple[str, ...] = ()


def simulate_config(config: Dict[str, Any]) -> Dict[str, Any]:
    """Return a copy of a config with every subsystem simulated.

    The gantry gets `transport: simulated`. Each other known section gets
    `simulated: True`. Sections that are not subsystems are left alone.

    `safe_mode` is turned off for the gantry, because otherwise every simulated
    move would be refused. If a soft-limit backup file is configured,
    `.simulated` is added to its name so a rehearsal cannot overwrite the real
    one.

    Warning:
        The returned config has motion enabled. Use it only with the simulated
        transport that it sets.

    Args:
        config: Full lab config as a dict. It is not modified.

    Returns:
        The simulated config.
    """
    out = dict(config)
    if "gantry" in out:
        gantry = dict(out["gantry"])
        gantry["transport"] = "simulated"
        # Motion must be permitted, or every move is refused and the
        # rehearsal only proves the safety gate works.
        gantry["safe_mode"] = False
        if gantry.get("soft_limit_backup_file"):
            # The real controller is restored from this file on its next
            # connect, so a rehearsal must never write to the same one.
            gantry["soft_limit_backup_file"] += ".simulated"
        out["gantry"] = gantry
    if "gocator" in out:
        gocator = dict(out["gocator"])
        gocator["simulated"] = True
        out["gocator"] = gocator
    # gantry and gocator are handled above; each remaining section marks itself
    # simulated through its own flag.
    for section in _SIMULATED_SECTIONS:
        if section in ("gantry", "gocator"):
            continue
        if section in out:
            sub = dict(out[section])
            sub["simulated"] = True
            out[section] = sub

    dropped = [s for s in _NO_SIMULATED_BACKEND if s in out]
    for section in dropped:
        del out[section]
    if dropped:
        logger.warning(
            "SIMULATION MODE: dropped section(s) %s — no simulated backend "
            "exists for them yet, so they are excluded rather than "
            "connecting to real hardware. The rehearsal does not exercise "
            "their schedules.", dropped,
        )
    return out


__all__ = [
    "SimulatedSnapConnection",
    "simulated_gocator_lib",
    "simulate_config",
]
