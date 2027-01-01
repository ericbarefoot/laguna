"""Runs G-code on the gantry, with every path checked against the fences first.

`GCodeExecutor.plan()` parses a program and checks its whole path.
`GCodeExecutor.execute()` then runs exactly what was checked.

Supported codes. Any other G or M code is an error.

=============  ============================================================
Code           Meaning
=============  ============================================================
`G0`, `G1`     Straight move to `X`, `Y`, `Z` (mm) and `A` (Theta) at feed
               rate `F` (mm/min). Both are the same. `F` stays in force.
`G2`, `G3`     Clockwise or counterclockwise arc in X and Y, with the center
               at offsets `I` and `J` from the start, or with radius `R`.
`G4`           Wait for `P` milliseconds or `S` seconds.
`G21`          Millimetres. This is always the case. `G20` is refused.
`G28`          Home all axes. Axis words are not used.
`G90`, `G91`   Absolute (the default) or relative positions.
`M0`, `M1`     Ask for confirmation, if the executor was given a callback.
`M114`         Accepted and does nothing.
=============  ============================================================

Warning:
    Put one G or M code on each line. Only the last G on a line is used, so
    `G91 G1 X10` loses the `G91` and moves to X = 10. A line without a G or M code
    is skipped without an error, and so is an `A` word on an arc.

How moves really run:

- X and Y move together in a straight line. Z and Theta are driven by another
  controller node and only approximately keep pace. When both nodes move, the
  shorter part is slowed to take as long as the longer one. The fence check
  therefore allows for any Z between the two ends, all along the path.
- Arcs are run as short straight lines that stay within 0.05 mm of the arc.
"""

from __future__ import annotations

import logging
import math
import re
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from .commands import (
    Axis, MMCCommands, THETA_AXIS, X_AXIS, Y_AXIS, Z_AXIS,
    poll_until_move_finished, predicted_move_s, resolve_timeout_s,
)
from .commands import _sleep_checking_halt
from .connection import SnapMotionError
from .fences import CheckedTrajectory, FenceViolation, Point3D, TrajectoryChecker
from .halt import MotionGuard
from .homing import HomingProcedure

logger = logging.getLogger(__name__)


class GCodeError(Exception):
    """Raised when G-code cannot be understood or carried out."""


class GCodeExecutionAborted(Exception):
    """Raised when the confirmation callback declines a move."""


class RampRestoreError(RuntimeError):
    """Raised when a temporary speed or acceleration setting could not be undone.

    The gantry then refuses to run more G-code moves until it has been undone, because a
    low deceleration would make a pause or stop take longer. See
    `GCodeExecutor.retry_ramp_restore()`.
    """


# ---------------------------------------------------------------------------
# Parsing
# ---------------------------------------------------------------------------

_COMMENT_PAREN = re.compile(r"\([^)]*\)")
_COMMENT_SEMI = re.compile(r";.*$")
_WORD_RE = re.compile(r"([A-Za-z])\s*([+-]?[0-9]*\.?[0-9]+)")


def _strip_comments(line: str) -> str:
    """Remove comments in parentheses, and after a semicolon, from a line.

    Args:
        line: One line of G-code.

    Returns:
        The rest of the line, without surrounding spaces.
    """
    line = _COMMENT_PAREN.sub(" ", line)
    line = _COMMENT_SEMI.sub("", line)
    return line.strip()


def _parse_words(line: str) -> Dict[str, float]:
    """Split a line into its letters and numbers.

    If a letter occurs more than once, only the last one is kept.

    Args:
        line: One line of G-code, without comments.

    Returns:
        The number for each letter, in upper case.
    """
    return {letter.upper(): float(number) for letter, number in _WORD_RE.findall(line)}


# Tolerance for deciding whether a position actually changed. Needed because
# mm values round-trip through raw controller units and back — exact float
# equality is too fragile against that rounding noise.
_POSITION_EPSILON_MM = 1e-3


def _moved(a: float, b: float) -> bool:
    """Return True if two positions differ by more than rounding error.

    Args:
        a: First position.
        b: Second position.
    """
    return abs(a - b) > _POSITION_EPSILON_MM


@dataclass
class GCodeMove:
    """One step of a parsed program.

    Attributes:
        kind: `"LINEAR"`, `"HOME"`, `"DWELL"` or `"PAUSE"`.
        target: Position to move to, in mm.
        theta: Theta to move to, or None to leave Theta alone.
        feed_mm_s: Speed in mm/s, or None to keep the controller's present speed.
        dwell_s: Seconds to wait.
        source_line: The G-code line that this step came from.
    """

    kind: str  # "LINEAR" | "HOME" | "DWELL" | "PAUSE"
    target: Optional[Point3D] = None
    theta: Optional[float] = None
    feed_mm_s: Optional[float] = None
    dwell_s: Optional[float] = None
    source_line: str = ""


@dataclass
class GCodeProgram:
    """A parsed program.

    Attributes:
        moves: The steps, in order.
    """

    moves: List[GCodeMove] = field(default_factory=list)

    def to_waypoints(self, start: Point3D) -> List[Point3D]:
        """List the corners of the program's path, for the fence check.

        Homing is taken to end at 0, 0, 0. Theta is not part of the path.

        Args:
            start: Position at the start of the program, in mm.

        Returns:
            The corners in mm, beginning with `start`.
        """
        waypoints = [start]
        pos = start
        for move in self.moves:
            if move.kind == "LINEAR" and move.target is not None:
                waypoints.append(move.target)
                pos = move.target
            elif move.kind == "HOME":
                pos = move.target if move.target is not None else pos
                waypoints.append(pos)
        return waypoints


def _radius_to_ij(start: Point3D, end: Point3D, radius: float, clockwise: bool) -> Tuple[float, float]:
    """Find the center of an arc that is given by its radius.

    Args:
        start: Start of the arc, in mm.
        end: End of the arc, in mm.
        radius: Radius, in mm. A negative one selects the arc of more than half a
            circle.
        clockwise: True for `G2`, False for `G3`.

    Returns:
        X and Y offset of the center from the start, in mm.

    Raises:
        GCodeError: If start and end coincide, or the radius is too small to reach.
    """
    x1, y1 = start[0], start[1]
    x2, y2 = end[0], end[1]
    dx, dy = x2 - x1, y2 - y1
    chord = math.hypot(dx, dy)
    if chord == 0:
        raise GCodeError("G2/G3 with R form requires distinct start/end points")
    if abs(radius) < chord / 2:
        raise GCodeError("G2/G3 radius is too small to reach the requested end point")
    h = math.sqrt(max(radius * radius - (chord / 2) ** 2, 0.0))
    mx, my = (x1 + x2) / 2, (y1 + y2) / 2
    ux, uy = -dy / chord, dx / chord  # unit vector perpendicular to the chord
    sign = 1 if (radius > 0) == clockwise else -1
    cx = mx + sign * h * ux
    cy = my + sign * h * uy
    return cx - x1, cy - y1


def _tessellate_arc(
    start: Point3D,
    end: Point3D,
    i: float,
    j: float,
    clockwise: bool,
    max_chord_error: float = 0.05,
) -> List[Point3D]:
    """Approximate an arc with straight lines. Z changes evenly along it.

    If start and end coincide, this makes a full circle.

    Args:
        start: Start of the arc, in mm.
        end: End of the arc, in mm.
        i: X offset of the center from the start, in mm.
        j: Y offset of the center from the start, in mm.
        clockwise: True for `G2`, False for `G3`.
        max_chord_error: Largest distance between a line and the arc, in mm.

    Returns:
        The end point of each line, in mm.

    Raises:
        GCodeError: If the radius is 0.
    """
    cx = start[0] + i
    cy = start[1] + j
    radius = math.hypot(i, j)
    if radius <= 0:
        raise GCodeError("G2/G3 arc has zero radius (I/J both 0)")

    start_angle = math.atan2(start[1] - cy, start[0] - cx)
    end_angle = math.atan2(end[1] - cy, end[0] - cx)

    if clockwise:
        while end_angle >= start_angle:
            end_angle -= 2 * math.pi
    else:
        while end_angle <= start_angle:
            end_angle += 2 * math.pi

    sweep = end_angle - start_angle
    if radius > max_chord_error:
        max_angle_step = 2 * math.acos(1 - max_chord_error / radius)
    else:
        max_angle_step = math.pi / 8
    n_segments = max(1, math.ceil(abs(sweep) / max_angle_step))

    points: List[Point3D] = []
    for step in range(1, n_segments + 1):
        t = step / n_segments
        angle = start_angle + sweep * t
        x = cx + radius * math.cos(angle)
        y = cy + radius * math.sin(angle)
        z = start[2] + (end[2] - start[2]) * t
        points.append((x, y, z))
    return points


class GCodeParser:
    """Turns G-code text into a `GCodeProgram`. It moves nothing.

    The module documentation lists the supported codes.
    """

    def __init__(self) -> None:
        """Create a parser."""
        self._absolute = True
        self._position: Point3D = (0.0, 0.0, 0.0)
        self._theta: float = 0.0
        self._feed_mm_s: Optional[float] = None

    def parse(
        self, text: str, start: Point3D = (0.0, 0.0, 0.0), start_theta: float = 0.0
    ) -> GCodeProgram:
        """Parse a program. Positions start out absolute, and no feed rate is set.

        Args:
            text: The program, one code per line.
            start: Position at the start of the program, in mm.
            start_theta: Theta at the start of the program.

        Returns:
            The parsed program.

        Raises:
            GCodeError: If a line cannot be understood. The message gives the line number.
        """
        self._absolute = True
        self._position = start
        self._theta = start_theta
        self._feed_mm_s = None
        moves: List[GCodeMove] = []

        for lineno, raw_line in enumerate(text.splitlines(), start=1):
            line = _strip_comments(raw_line)
            if not line:
                continue
            words = _parse_words(line)
            try:
                moves.extend(self._handle_line(words, raw_line))
            except GCodeError as exc:
                raise GCodeError(f"line {lineno}: {exc} ({raw_line.strip()!r})") from exc

        return GCodeProgram(moves=moves)

    # -- dispatch --------------------------------------------------------

    def _handle_line(self, words: Dict[str, float], raw_line: str) -> List[GCodeMove]:
        """Call the `_g<number>` or `_m<number>` method for a line.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.

        Returns:
            The steps that the line makes. Empty if it has no G or M code.

        Raises:
            GCodeError: If the code is not supported.
        """
        if "G" in words:
            code = int(words["G"])
            handler = getattr(self, f"_g{code}", None)
            if handler is None:
                raise GCodeError(f"unsupported G-code: G{code}")
            return handler(words, raw_line)
        if "M" in words:
            code = int(words["M"])
            handler = getattr(self, f"_m{code}", None)
            if handler is None:
                raise GCodeError(f"unsupported M-code: M{code}")
            return handler(words, raw_line)
        return []  # blank/comment-only line, or a bare parameter continuation

    # -- shared helpers ----------------------------------------------------

    def _resolve_target(self, words: Dict[str, float]) -> Point3D:
        """Work out the position that a line moves to.

        Args:
            words: The number for each letter on the line.

        Returns:
            The position in mm. An axis that is not mentioned stays where it is.
        """
        x, y, z = self._position
        if self._absolute:
            x = words.get("X", x)
            y = words.get("Y", y)
            z = words.get("Z", z)
        else:
            x = x + words.get("X", 0.0)
            y = y + words.get("Y", 0.0)
            z = z + words.get("Z", 0.0)
        return (x, y, z)

    def _resolve_theta(self, words: Dict[str, float]) -> Optional[float]:
        """Work out the Theta that a line moves to.

        Args:
            words: The number for each letter on the line.

        Returns:
            The Theta, or None if the line has no `A`.
        """
        if "A" not in words:
            return None
        if self._absolute:
            return words["A"]
        return self._theta + words["A"]

    def _resolve_feed(self, words: Dict[str, float]) -> Optional[float]:
        """Work out the speed of a line, and keep it for the following lines.

        Args:
            words: The number for each letter on the line.

        Returns:
            The speed in mm/s, or None if no feed rate has been given so far.

        Raises:
            GCodeError: If the feed rate is not positive.
        """
        if "F" in words:
            if not words["F"] > 0:
                # SPD 0 or a negative SPD would otherwise reach the controller
                # — undefined motion at best, a move that never finishes and
                # times out mid-run at worst.
                raise GCodeError(f"Feed rate must be positive, got F{words['F']:g}")
            self._feed_mm_s = words["F"] / 60.0  # G-code feed rate is mm/min
        return self._feed_mm_s

    # -- G-codes -------------------------------------------------------

    def _g0(self, words, raw_line):
        """Straight move. This is the same as `G1`, not a faster one.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return self._linear_move(words, raw_line)

    def _g1(self, words, raw_line):
        """Straight move.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return self._linear_move(words, raw_line)

    def _linear_move(self, words: Dict[str, float], raw_line: str) -> List[GCodeMove]:
        """Parse a straight move.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.

        Returns:
            One step.
        """
        target = self._resolve_target(words)
        theta = self._resolve_theta(words)
        feed = self._resolve_feed(words)
        self._position = target
        if theta is not None:
            self._theta = theta
        return [
            GCodeMove(kind="LINEAR", target=target, theta=theta, feed_mm_s=feed, source_line=raw_line)
        ]

    def _g2(self, words, raw_line):
        """Clockwise arc.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return self._arc_move(words, raw_line, clockwise=True)

    def _g3(self, words, raw_line):
        """Counterclockwise arc.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return self._arc_move(words, raw_line, clockwise=False)

    def _arc_move(self, words: Dict[str, float], raw_line: str, clockwise: bool) -> List[GCodeMove]:
        """Parse an arc into straight moves.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
            clockwise: True for `G2`, False for `G3`.

        Returns:
            One step for each straight line.

        Raises:
            GCodeError: If neither a center nor a radius is given, or the arc is
                impossible.
        """
        start = self._position
        end = self._resolve_target(words)
        feed = self._resolve_feed(words)
        if "I" in words or "J" in words:
            i = words.get("I", 0.0)
            j = words.get("J", 0.0)
        elif "R" in words:
            i, j = _radius_to_ij(start, end, words["R"], clockwise)
        else:
            raise GCodeError("G2/G3 requires I/J center offsets or an R radius")
        points = _tessellate_arc(start, end, i, j, clockwise)
        self._position = end
        return [
            GCodeMove(kind="LINEAR", target=p, feed_mm_s=feed, source_line=raw_line) for p in points
        ]

    def _g4(self, words, raw_line):
        """Wait.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        if "P" in words:
            seconds = words["P"] / 1000.0  # P is milliseconds (RepRap convention)
        elif "S" in words:
            seconds = words["S"]
        else:
            seconds = 0.0
        return [GCodeMove(kind="DWELL", dwell_s=seconds, source_line=raw_line)]

    def _g20(self, words, raw_line):
        """Refuse inches.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.

        Raises:
            GCodeError: Always.
        """
        raise GCodeError("G20 (inch units) is not supported — this driver assumes mm (G21)")

    def _g21(self, words, raw_line):
        """Accept millimetres, which are always used.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return []  # mm is the only unit supported; nothing to resolve

    def _g28(self, words, raw_line):
        """Home all axes.

        The parser's own position does not change, so the following lines should give all
        axes as absolute positions.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return [GCodeMove(kind="HOME", target=(0.0, 0.0, 0.0), source_line=raw_line)]

    def _g90(self, words, raw_line):
        """Switch to absolute positions.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        self._absolute = True
        return []

    def _g91(self, words, raw_line):
        """Switch to relative positions.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        self._absolute = False
        return []

    # -- M-codes -------------------------------------------------------

    def _m0(self, words, raw_line):
        """Ask for confirmation.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return [GCodeMove(kind="PAUSE", source_line=raw_line)]

    def _m1(self, words, raw_line):
        """Ask for confirmation.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return [GCodeMove(kind="PAUSE", source_line=raw_line)]

    def _m114(self, words, raw_line):
        """Accept a request for the position, and do nothing.

        Args:
            words: The number for each letter on the line.
            raw_line: The line, for error messages.
        """
        return []  # position query — no motion; read state via MMCCommands directly


# ---------------------------------------------------------------------------
# Execution
# ---------------------------------------------------------------------------


def _zt_distance(move: GCodeMove, current_pos: Point3D, current_theta: float) -> float:
    """Return the larger of the Z and Theta changes of a move.

    Z is in mm and Theta is not, so this is only good for estimating how long the move
    takes.

    Args:
        move: The move.
        current_pos: Position before the move, in mm.
        current_theta: Theta before the move.
    """
    dz = abs(move.target[2] - current_pos[2])
    dtheta = abs(move.theta - current_theta) if move.theta is not None else 0.0
    return max(dz, dtheta)


class GCodeExecutor:
    """Plans G-code against the fences, and runs it.

    Call `plan()`, then `execute()` with what it returned. Each plan can be run once.

    The gantry owns one, `lab.gantry.gcode`. Calling its `execute()` yourself does not
    reserve the gantry, and a halt does not cancel the program unless you pass a
    `guard`. For ordinary moves, use `GantryController.move_to()`.
    """

    def __init__(
        self,
        cmd: MMCCommands,
        checker: TrajectoryChecker,
        homing: Optional[HomingProcedure] = None,
        axes: Tuple[Axis, Axis] = (X_AXIS, Y_AXIS),
        z_axis: Axis = Z_AXIS,
        theta_axis: Axis = THETA_AXIS,
        group_index: int = 1,
        theta_cmd: Optional[MMCCommands] = None,
        theta_group_index: int = 2,
        confirm_cb: Optional[Callable[[GCodeMove], bool]] = None,
        dry_run: bool = False,
    ):
        """Prepare without sending anything.

        Args:
            cmd: Command interface for single axes and for the X/Y group.
            checker: The fence check.
            homing: Homing procedure for `G28`. Without one, `G28` fails.
            axes: The two axes that move together, X and Y.
            z_axis: The axis for the `Z` word.
            theta_axis: The axis for the `A` word.
            group_index: Controller group for X and Y.
            theta_cmd: Command interface for the Z/Theta group. Without one, a move that
                changes both fails.
            theta_group_index: Controller group for Z and Theta. Must differ from
                `group_index`.
            confirm_cb: Called before each move, homing or `M0`/`M1`. Returning False
                aborts the program. None confirms everything.
            dry_run: Log what would happen and send nothing.

        Raises:
            ValueError: If `axes` does not have two axes.
        """
        if len(axes) != 2:
            raise ValueError(
                "GCodeExecutor's commander-node group covers exactly 2 axes (X, Y) — "
                "Z/Theta move separately, see module docstring"
            )
        self._cmd = cmd
        self._checker = checker
        self._homing = homing
        self._axes = axes
        self._z_axis = z_axis
        self._theta_axis = theta_axis
        self._group_index = group_index
        self._theta_cmd = theta_cmd
        self._theta_group_index = theta_group_index
        self._confirm_cb = confirm_cb
        self._dry_run = dry_run
        self._current_pos: Point3D = (0.0, 0.0, 0.0)
        self._current_theta: float = 0.0
        self._pending_program: Optional[GCodeProgram] = None
        self._pending_trajectory: Optional[CheckedTrajectory] = None
        # INI is sent once per executor, lazily on the first leg that needs
        # each group — see _init_group/_init_theta_group and reset_group_init.
        self._group_initialized = False
        self._theta_group_initialized = False
        # Set only for the duration of one execute() call — see _issue().
        self._guard: Optional[MotionGuard] = None
        # Ramp/speed restores that failed after a concurrent-pair move, as
        # (description, write) pairs. Non-empty means the controller may hold
        # a scaled-down ACL/DCL/SPD: execute() retries them first and refuses
        # to move while any still fail. See _execute_concurrent_pair.
        self._pending_restores: List[Tuple[str, Callable[[], None]]] = []

    @property
    def dry_run(self) -> bool:
        """True if this executor only logs what it would do."""
        return self._dry_run

    @property
    def current_position(self) -> Point3D:
        """X, Y and Z in mm, as last read from the gantry or assumed.

        It is 0, 0, 0 until `sync_position_from_hardware()` is called.
        """
        return self._current_pos

    def plan(self, text: str) -> CheckedTrajectory:
        """Parse a program and check its whole path against the fences.

        The path starts at `current_position`. If something else may have moved the gantry,
        call `sync_position_from_hardware()` first.

        Args:
            text: The program, one code per line.

        Returns:
            The checked path, to pass to `execute()`. It replaces any earlier plan.

        Raises:
            GCodeError: If a line cannot be understood.
            FenceViolation: If the path enters a fence.
        """
        program = GCodeParser().parse(text, start=self._current_pos, start_theta=self._current_theta)
        trajectory = self._checker.check_and_wrap(
            program.to_waypoints(self._current_pos), independent_z=True
        )
        self._pending_program = program
        self._pending_trajectory = trajectory
        return trajectory

    def execute(self, trajectory: CheckedTrajectory, guard: Optional[MotionGuard] = None) -> None:
        """Run the program that was planned last, and wait for it to finish.

        Args:
            trajectory: What the last `plan()` returned.
            guard: The move's permission to continue. A halt of the gantry then cancels the
                program. Without one, halts are not noticed.

        Raises:
            TypeError: If `trajectory` is not a `CheckedTrajectory`.
            FenceViolation: If `trajectory` has violations.
            RuntimeError: If `trajectory` is not from the last plan, or has been run.
            RampRestoreError: If a temporary speed setting could not be undone, by this
                program or an earlier one.
            GCodeExecutionAborted: If the callback declines a move.
            GCodeError: If a step cannot be carried out.
            SnapMotionError: If a move takes too long, in which case it is aborted, or the
                controller reports an error.
            MotionHalted: If the gantry is halted.
        """
        if not isinstance(trajectory, CheckedTrajectory):
            raise TypeError("execute() requires a CheckedTrajectory produced by plan()")
        if not trajectory.is_safe:
            raise trajectory.violations[0]
        if trajectory is not self._pending_trajectory or self._pending_program is None:
            raise RuntimeError(
                "execute() must be called with the exact CheckedTrajectory object "
                "returned by the most recent plan() call"
            )
        # Checked before the plan is consumed so a refusal leaves it in place
        # to re-run once the restore has succeeded — it is raised before any
        # move starts, so the planned position is still valid.
        self._require_ramps_restored()
        program = self._pending_program
        # Consumed whether or not the run completes: a program cancelled
        # partway must be re-planned from wherever the gantry actually
        # stopped, never resumed from a stale plan.
        self._pending_program = None
        self._pending_trajectory = None

        self._guard = guard
        try:
            for move in program.moves:
                self._check_halt()
                if move.kind == "LINEAR":
                    self._execute_linear(move)
                elif move.kind == "HOME":
                    self._execute_home(move)
                elif move.kind == "DWELL":
                    self._execute_dwell(move)
                elif move.kind == "PAUSE":
                    self._execute_pause(move)
                else:
                    raise GCodeError(f"executor does not know how to run move kind {move.kind!r}")
        finally:
            self._guard = None

    def _check_halt(self) -> None:
        """Raise if the gantry has been halted since the program began.

        Raises:
            MotionHalted: If it has.
        """
        if self._guard is not None:
            self._guard.check()

    def _issue(self, send: Callable[[], None]) -> None:
        """Send one motion command, unless the gantry has been halted.

        Args:
            send: Sends the command.

        Raises:
            MotionHalted: If the gantry has been halted since the program began.
        """
        if self._guard is None:
            send()
            return
        with self._guard.issuing():
            send()

    # -- internal execution steps --------------------------------------

    def _confirm(self, move: GCodeMove) -> bool:
        """Ask the callback whether to go ahead.

        Args:
            move: The next step.

        Returns:
            True to go ahead, which is also the answer without a callback.
        """
        if self._confirm_cb is None:
            return True
        return bool(self._confirm_cb(move))

    def _init_group(self) -> None:
        """Set up the X/Y group on the controller, once per connection."""
        if self._group_initialized:
            return
        indices = [axis.index for axis in self._axes]
        if self._dry_run:
            logger.info("[dry-run] C%d INI %s", self._group_index, " ".join(str(i) for i in indices))
        else:
            logger.debug("C%d INI %s", self._group_index, " ".join(str(i) for i in indices))
            self._cmd.init_group(*indices)
        self._group_initialized = True

    def _init_theta_group(self) -> None:
        """Set up the Z/Theta group on the controller, once per connection.

        Raises:
            GCodeError: If this executor has no command interface for that group.
        """
        if self._theta_cmd is None:
            raise GCodeError(
                "This move changes both Z and Theta (A) together, which "
                "requires the Z/Theta coordinated group — configure "
                "GCodeExecutor with theta_cmd=... (see the class docstring)"
            )
        if self._theta_group_initialized:
            return
        indices = [self._z_axis.index, self._theta_axis.index]
        if self._dry_run:
            logger.info(
                "[dry-run] C%d INI %s", self._theta_group_index, " ".join(str(i) for i in indices)
            )
        else:
            logger.debug(
                "C%d INI %s", self._theta_group_index, " ".join(str(i) for i in indices)
            )
            self._theta_cmd.init_group(*indices)
        self._theta_group_initialized = True

    def reset_group_init(self) -> None:
        """Set up the controller's groups again before they are next used.

        Needed after reconnecting, since the controller may have restarted.
        """
        self._group_initialized = False
        self._theta_group_initialized = False

    def sync_position_from_hardware(self) -> None:
        """Read the position of all four axes into `current_position`.

        Call it whenever something else may have moved the gantry. Otherwise the next plan
        starts from the wrong place, and its fence check is wrong as well.

        Raises:
            SnapMotionError: If an axis cannot be read.
        """
        x_axis, y_axis = self._axes
        self._current_pos = (
            self._cmd.get_actual_position(x_axis),
            self._cmd.get_actual_position(y_axis),
            self._cmd.get_actual_position(self._z_axis),
        )
        self._current_theta = self._cmd.get_actual_position(self._theta_axis)

    def _leg_kinds(self, move: GCodeMove) -> Tuple[bool, str]:
        """Work out which controller nodes a move needs.

        Args:
            move: The move.

        Returns:
            Whether X or Y moves, and which of the others do: `"z"`, `"theta"`,
            `"z_theta"` or `"none"`.
        """
        tx, ty, tz = move.target
        px, py, pz = self._current_pos
        touches_xy = _moved(tx, px) or _moved(ty, py)
        touches_z = _moved(tz, pz)
        touches_theta = move.theta is not None and _moved(move.theta, self._current_theta)
        if touches_z and touches_theta:
            responder = "z_theta"
        elif touches_z:
            responder = "z"
        elif touches_theta:
            responder = "theta"
        else:
            responder = "none"
        return touches_xy, responder

    def _advance_position(self, move: GCodeMove) -> None:
        """Take a move's target as the present position, in a dry run.

        Args:
            move: The move.
        """
        self._current_pos = move.target
        if move.theta is not None:
            self._current_theta = move.theta

    def _sync_position_from_hardware(self, touches_xy: bool, responder: str) -> None:
        """Read the position of the axes that just moved.

        The target is not used instead, because the gantry ends up slightly beside it.

        Args:
            touches_xy: Whether X or Y moved.
            responder: Which others moved, as returned by `_leg_kinds()`.
        """
        if touches_xy:
            x_axis, y_axis = self._axes
            self._current_pos = (
                self._cmd.get_actual_position(x_axis),
                self._cmd.get_actual_position(y_axis),
                self._current_pos[2],
            )
        if responder in ("z", "z_theta"):
            self._current_pos = (
                self._current_pos[0],
                self._current_pos[1],
                self._cmd.get_actual_position(self._z_axis),
            )
        if responder in ("theta", "z_theta"):
            self._current_theta = self._cmd.get_actual_position(self._theta_axis)

    def _execute_linear(self, move: GCodeMove) -> None:
        """Run one straight move, and wait for it to finish.

        Args:
            move: The move.

        Raises:
            GCodeExecutionAborted: If the callback declines it.
        """
        if not self._confirm(move):
            raise GCodeExecutionAborted(f"aborted by confirm_cb: {move.source_line!r}")

        touches_xy, responder = self._leg_kinds(move)

        if self._dry_run:
            logger.info("[dry-run] %s", self._describe_linear(move, touches_xy, responder))
            self._advance_position(move)
            return

        # One line per tessellated segment — deliberately DEBUG, not INFO.
        # An arc can expand into dozens of these (see _tessellate_arc); the
        # broad "move_to() started/completed" pair a caller sees is logged
        # once, at the GantryController layer — see laguna.subsystem_logging's
        # module docstring for the tier split.
        logger.debug("%s", self._describe_linear(move, touches_xy, responder))

        if touches_xy and responder != "none":
            try:
                self._execute_concurrent_pair(move, responder)
            except RampRestoreError:
                # The move itself completed; only the ramp restore failed.
                # The position cache must still follow the gantry, or the
                # next move (once the restore is retried) plans from a
                # stale point.
                self._sync_position_from_hardware(touches_xy, responder)
                raise
        elif touches_xy:
            self._execute_xy_leg(move)
        elif responder == "z":
            self._execute_z_leg(move)
        elif responder == "theta":
            self._execute_theta_leg(move)
        elif responder == "z_theta":
            self._execute_zt_leg(move)
        # responder == "none" and not touches_xy: nothing actually moves.

        self._sync_position_from_hardware(touches_xy, responder)

    def _apply_scaled_ramp(
        self,
        set_accel: Callable[[float], None],
        set_decel: Callable[[float], None],
        accel: float,
        decel: float,
        leg: str,
    ) -> None:
        """Set an acceleration and deceleration, or go on without if they round to 0.

        Args:
            set_accel: Sets the acceleration.
            set_decel: Sets the deceleration.
            accel: Acceleration, in mm/s².
            decel: Deceleration, in mm/s².
            leg: Name of the axes, for the log.

        Raises:
            SnapMotionError: If the controller reports another error than 16 or 17, which
                mean "0 or negative".
        """
        try:
            set_accel(accel)
            set_decel(decel)
        except SnapMotionError as exc:
            if exc.code not in (16, 17):
                raise
            logger.warning(
                "%s leg: scaled ramp (accel=%.6g, decel=%.6g) rejected as 0-or-negative "
                "(SnapMotion error %d) — leaving this leg's ramp unscaled",
                leg, accel, decel, exc.code,
            )

    def _begin_z_leg(
        self, move: GCodeMove, speed: Optional[float] = None, ramp: Optional[Tuple[float, float]] = None
    ) -> None:
        """Start moving Z.

        Args:
            move: The move.
            speed: Speed in mm/s. None uses the move's own.
            ramp: Acceleration and deceleration to set first, in mm/s².
        """
        speed = move.feed_mm_s if speed is None else speed
        if ramp is not None:
            accel, decel = ramp
            self._apply_scaled_ramp(
                lambda v: self._cmd.set_accel(self._z_axis, v),
                lambda v: self._cmd.set_decel(self._z_axis, v),
                accel, decel, "Z",
            )
        if speed is not None:
            self._cmd.set_speed(self._z_axis, speed)
        self._issue(lambda: self._cmd._begin_move_to(self._z_axis, move.target[2]))

    def _poll_z_leg(
        self,
        move: GCodeMove,
        current_pos: Point3D,
        speed: Optional[float] = None,
        already_elapsed_s: float = 0.0,
    ) -> None:
        """Wait for Z.

        Args:
            move: The move.
            current_pos: Position before the move, in mm.
            speed: Speed in mm/s. None uses the move's own, or asks the controller.
            already_elapsed_s: Seconds since the move began.
        """
        distance = abs(move.target[2] - current_pos[2])
        speed = move.feed_mm_s if speed is None else speed
        if speed is None:
            # No F word and no caller-supplied speed: begin_z_leg left the
            # axis's SPD untouched, so read it back live rather than
            # predicting off an unknown speed — predicted_move_s(d, None)
            # is 0.0, which collapses the timeout to MIN_TIMEOUT_S
            # regardless of how long the move actually takes.
            speed = self._read_responder_speed("z")
        predicted_s = max(0.0, predicted_move_s(distance, speed) - already_elapsed_s)
        self._poll_axis_move_finished(self._z_axis, predicted_s=predicted_s)

    def _execute_z_leg(self, move: GCodeMove) -> None:
        """Move only Z, and wait for it.

        Args:
            move: The move.
        """
        current_pos = self._current_pos
        self._begin_z_leg(move)
        self._poll_z_leg(move, current_pos)

    def _begin_theta_leg(
        self, move: GCodeMove, speed: Optional[float] = None, ramp: Optional[Tuple[float, float]] = None
    ) -> None:
        """Start moving Theta.

        Args:
            move: The move.
            speed: Speed. None uses the move's own.
            ramp: Acceleration and deceleration to set first.
        """
        speed = move.feed_mm_s if speed is None else speed
        if ramp is not None:
            accel, decel = ramp
            self._apply_scaled_ramp(
                lambda v: self._cmd.set_accel(self._theta_axis, v),
                lambda v: self._cmd.set_decel(self._theta_axis, v),
                accel, decel, "Theta",
            )
        if speed is not None:
            self._cmd.set_speed(self._theta_axis, speed)
        self._issue(lambda: self._cmd._begin_move_to(self._theta_axis, move.theta))

    def _poll_theta_leg(
        self,
        move: GCodeMove,
        current_theta: float,
        speed: Optional[float] = None,
        already_elapsed_s: float = 0.0,
    ) -> None:
        """Wait for Theta.

        Args:
            move: The move.
            current_theta: Theta before the move.
            speed: Speed. None uses the move's own, or asks the controller.
            already_elapsed_s: Seconds since the move began.
        """
        distance = abs(move.theta - current_theta)
        speed = move.feed_mm_s if speed is None else speed
        if speed is None:
            # See _poll_z_leg's note — same live-read fallback.
            speed = self._read_responder_speed("theta")
        predicted_s = max(0.0, predicted_move_s(distance, speed) - already_elapsed_s)
        self._poll_axis_move_finished(self._theta_axis, predicted_s=predicted_s)

    def _execute_theta_leg(self, move: GCodeMove) -> None:
        """Move only Theta, and wait for it.

        Args:
            move: The move.
        """
        current_theta = self._current_theta
        self._begin_theta_leg(move)
        self._poll_theta_leg(move, current_theta)

    def _begin_zt_leg(
        self, move: GCodeMove, speed: Optional[float] = None, ramp: Optional[Tuple[float, float]] = None
    ) -> None:
        """Start moving Z and Theta together.

        Args:
            move: The move.
            speed: Speed in mm/s. None uses the move's own.
            ramp: Acceleration and deceleration to set first, in mm/s².
        """
        self._init_theta_group()
        speed = move.feed_mm_s if speed is None else speed
        if ramp is not None:
            accel, decel = ramp
            self._apply_scaled_ramp(
                self._theta_cmd.group_set_accel,
                self._theta_cmd.group_set_decel,
                accel, decel, "Z/Theta",
            )
        if speed is not None:
            self._theta_cmd.group_set_speed(speed)
        self._issue(lambda: self._theta_cmd._group_begin_move_to(move.target[2], move.theta))

    def _poll_zt_leg(
        self,
        move: GCodeMove,
        current_pos: Point3D,
        current_theta: float,
        speed: Optional[float] = None,
        already_elapsed_s: float = 0.0,
    ) -> None:
        """Wait for Z and Theta.

        Args:
            move: The move.
            current_pos: Position before the move, in mm.
            current_theta: Theta before the move.
            speed: Speed in mm/s. None uses the move's own, or asks the controller.
            already_elapsed_s: Seconds since the move began.
        """
        distance = _zt_distance(move, current_pos, current_theta)
        speed = move.feed_mm_s if speed is None else speed
        if speed is None:
            # See _poll_z_leg's note — same live-read fallback.
            speed = self._read_responder_speed("z_theta")
        predicted_s = max(0.0, predicted_move_s(distance, speed) - already_elapsed_s)
        self._poll_theta_group_move_finished(predicted_s=predicted_s)

    def _execute_zt_leg(self, move: GCodeMove) -> None:
        """Move Z and Theta together, and wait for them.

        Args:
            move: The move.
        """
        current_pos = self._current_pos
        current_theta = self._current_theta
        self._begin_zt_leg(move)
        self._poll_zt_leg(move, current_pos, current_theta)

    def _begin_xy_leg(
        self, move: GCodeMove, speed: Optional[float] = None, ramp: Optional[Tuple[float, float]] = None
    ) -> None:
        """Start moving X and Y together.

        Args:
            move: The move.
            speed: Speed in mm/s. None uses the move's own.
            ramp: Acceleration and deceleration to set first, in mm/s².
        """
        self._init_group()
        speed = move.feed_mm_s if speed is None else speed
        if ramp is not None:
            accel, decel = ramp
            self._apply_scaled_ramp(
                self._cmd.group_set_accel,
                self._cmd.group_set_decel,
                accel, decel, "X/Y",
            )
        if speed is not None:
            self._cmd.group_set_speed(speed)
        self._issue(lambda: self._cmd._group_begin_move_to(move.target[0], move.target[1]))

    def _poll_xy_leg(
        self,
        move: GCodeMove,
        current_pos: Point3D,
        speed: Optional[float] = None,
        already_elapsed_s: float = 0.0,
    ) -> None:
        """Wait for X and Y.

        Args:
            move: The move.
            current_pos: Position before the move, in mm.
            speed: Speed in mm/s. None uses the move's own, or asks the controller.
            already_elapsed_s: Seconds since the move began.
        """
        distance = math.hypot(move.target[0] - current_pos[0], move.target[1] - current_pos[1])
        speed = move.feed_mm_s if speed is None else speed
        if speed is None:
            # See _poll_z_leg's note — same live-read fallback.
            speed = self._read_xy_speed()
        predicted_s = max(0.0, predicted_move_s(distance, speed) - already_elapsed_s)
        self._poll_group_move_finished(predicted_s=predicted_s)

    def _execute_xy_leg(self, move: GCodeMove) -> None:
        """Move X and Y together, and wait for them.

        Args:
            move: The move.
        """
        current_pos = self._current_pos
        self._begin_xy_leg(move)
        self._poll_xy_leg(move, current_pos)

    def _read_xy_speed(self) -> float:
        """Return the controller's speed setting for X and Y, in mm/s."""
        self._init_group()
        return self._cmd.group_get_speed()

    def _read_responder_speed(self, responder: str) -> float:
        """Return the controller's speed setting for Z, Theta or both.

        Args:
            responder: `"z"`, `"theta"` or `"z_theta"`.
        """
        if responder == "z":
            return self._cmd.get_speed(self._z_axis)
        if responder == "theta":
            return self._cmd.get_speed(self._theta_axis)
        self._init_theta_group()
        return self._theta_cmd.group_get_speed()

    def _read_xy_ramp(self) -> Tuple[float, float]:
        """Return the controller's acceleration and deceleration for X and Y, in mm/s²."""
        self._init_group()
        return self._cmd.group_get_accel(), self._cmd.group_get_decel()

    def _set_xy_ramp(self, accel: float, decel: float) -> None:
        """Set the acceleration and deceleration for X and Y.

        Args:
            accel: Acceleration, in mm/s².
            decel: Deceleration, in mm/s².
        """
        self._cmd.group_set_accel(accel)
        self._cmd.group_set_decel(decel)

    def _set_xy_speed(self, speed: float) -> None:
        """Set the speed for X and Y.

        Args:
            speed: Speed, in mm/s.
        """
        self._cmd.group_set_speed(speed)

    def _read_responder_ramp(self, responder: str) -> Tuple[float, float]:
        """Return the controller's acceleration and deceleration for Z, Theta or both.

        Args:
            responder: `"z"`, `"theta"` or `"z_theta"`.
        """
        if responder == "z":
            return self._cmd.get_accel(self._z_axis), self._cmd.get_decel(self._z_axis)
        if responder == "theta":
            return self._cmd.get_accel(self._theta_axis), self._cmd.get_decel(self._theta_axis)
        self._init_theta_group()
        return self._theta_cmd.group_get_accel(), self._theta_cmd.group_get_decel()

    def _set_responder_ramp(self, responder: str, accel: float, decel: float) -> None:
        """Set the acceleration and deceleration for Z, Theta or both.

        Args:
            responder: `"z"`, `"theta"` or `"z_theta"`.
            accel: Acceleration, in mm/s².
            decel: Deceleration, in mm/s².
        """
        if responder == "z":
            self._cmd.set_accel(self._z_axis, accel)
            self._cmd.set_decel(self._z_axis, decel)
        elif responder == "theta":
            self._cmd.set_accel(self._theta_axis, accel)
            self._cmd.set_decel(self._theta_axis, decel)
        else:  # "z_theta"
            self._theta_cmd.group_set_accel(accel)
            self._theta_cmd.group_set_decel(decel)

    def _set_responder_speed(self, responder: str, speed: float) -> None:
        """Set the speed for Z, Theta or both.

        Args:
            responder: `"z"`, `"theta"` or `"z_theta"`.
            speed: Speed, in mm/s.
        """
        if responder == "z":
            self._cmd.set_speed(self._z_axis, speed)
        elif responder == "theta":
            self._cmd.set_speed(self._theta_axis, speed)
        else:  # "z_theta"
            self._theta_cmd.group_set_speed(speed)

    def _execute_concurrent_pair(self, move: GCodeMove, responder: str) -> None:
        """Move X/Y and Z/Theta at the same time, and wait for both.

        The two are on different controller nodes, which cannot keep step with each other.
        To finish together, the part with the shorter distance gets a proportionally lower
        speed, acceleration and deceleration. These are put back afterwards, even if the move
        fails.

        If the longer part's acceleration does not read back as positive, or the scaled one
        rounds to 0, the move runs without matching the two.

        Args:
            move: The move.
            responder: Which of the others move: `"z"`, `"theta"` or `"z_theta"`.

        Raises:
            RampRestoreError: If the move finished but a setting could not be put back.
        """
        current_pos = self._current_pos
        current_theta = self._current_theta

        dist_xy = math.hypot(move.target[0] - current_pos[0], move.target[1] - current_pos[1])
        if responder == "theta":
            dist_responder = abs(move.theta - current_theta)
        elif responder == "z_theta":
            dist_responder = _zt_distance(move, current_pos, current_theta)
        else:  # "z"
            dist_responder = abs(move.target[2] - current_pos[2])

        xy_speed: Optional[float] = move.feed_mm_s
        responder_speed: Optional[float] = move.feed_mm_s
        xy_ramp: Optional[Tuple[float, float]] = None
        responder_ramp: Optional[Tuple[float, float]] = None
        restore_xy_ramp: Optional[Tuple[float, float]] = None
        restore_responder_ramp: Optional[Tuple[float, float]] = None
        restore_xy_speed: Optional[float] = None
        restore_responder_speed: Optional[float] = None

        if dist_xy > 0 and dist_responder > 0:
            if dist_xy >= dist_responder:
                k = dist_responder / dist_xy
                ref_accel, ref_decel = self._read_xy_ramp()
                if ref_accel > 0 and ref_decel > 0:
                    nominal_feed = (
                        move.feed_mm_s if move.feed_mm_s is not None else self._read_xy_speed()
                    )
                    restore_responder_ramp = self._read_responder_ramp(responder)
                    restore_responder_speed = self._read_responder_speed(responder)
                    responder_speed = k * nominal_feed
                    responder_ramp = (k * ref_accel, k * ref_decel)
                else:
                    logger.warning(
                        "X/Y group ACL/DCL read back as %r/%r (0 or negative) — "
                        "skipping concurrent-pair scaling for this move; legs "
                        "will not be duration-matched",
                        ref_accel, ref_decel,
                    )
            else:
                k = dist_xy / dist_responder
                ref_accel, ref_decel = self._read_responder_ramp(responder)
                if ref_accel > 0 and ref_decel > 0:
                    nominal_feed = (
                        move.feed_mm_s
                        if move.feed_mm_s is not None
                        else self._read_responder_speed(responder)
                    )
                    restore_xy_ramp = self._read_xy_ramp()
                    restore_xy_speed = self._read_xy_speed()
                    xy_speed = k * nominal_feed
                    xy_ramp = (k * ref_accel, k * ref_decel)
                else:
                    logger.warning(
                        "%s ACL/DCL read back as %r/%r (0 or negative) — "
                        "skipping concurrent-pair scaling for this move; legs "
                        "will not be duration-matched",
                        responder, ref_accel, ref_decel,
                    )

        # Everything from here on must restore whichever ramp was scaled,
        # even if a leg never finishes (poll_until_move_finished timeout,
        # aborted mid-flight) or a begin/poll call raises for any other
        # reason — see this method's docstring on why a scaled-down ramp
        # can never be allowed to outlive this one move. abort()/
        # group_abort() (issued by the poll helpers on timeout) are
        # immediate, not ramped, so writing ACL/DCL afterward doesn't fight
        # an in-flight stop.
        body_exc: Optional[BaseException] = None
        try:
            if responder == "z":
                self._begin_z_leg(move, speed=responder_speed, ramp=responder_ramp)
            elif responder == "theta":
                self._begin_theta_leg(move, speed=responder_speed, ramp=responder_ramp)
            else:  # "z_theta"
                self._begin_zt_leg(move, speed=responder_speed, ramp=responder_ramp)
            self._begin_xy_leg(move, speed=xy_speed, ramp=xy_ramp)
            fired_at = time.monotonic()

            # Both BMTs are already on the wire and physically running
            # concurrently by this point — polling them is necessarily
            # sequential (one Python call at a time), but each poll's
            # predicted-duration sleep must count from `fired_at`, not
            # from whenever its own poll call happens to start. Without
            # already_elapsed_s, the second leg polled here would blindly
            # sleep through its own full predicted duration *again*, on
            # top of however long the first leg's poll already took —
            # even though (successfully duration-matched) it likely
            # finished at almost the same real time as the first leg.
            # That's what was making the REPL return ~10-15s after the
            # gantry had visibly already stopped.
            if responder == "z":
                self._poll_z_leg(move, current_pos, speed=responder_speed)
            elif responder == "theta":
                self._poll_theta_leg(move, current_theta, speed=responder_speed)
            else:  # "z_theta"
                self._poll_zt_leg(move, current_pos, current_theta, speed=responder_speed)
            self._poll_xy_leg(
                move, current_pos, speed=xy_speed,
                already_elapsed_s=time.monotonic() - fired_at,
            )
        except BaseException as exc:
            body_exc = exc
            raise
        finally:
            restores: List[Tuple[str, Callable[[], None]]] = []
            if restore_responder_ramp is not None:
                restores.append((
                    f"{responder} ACL/DCL -> {restore_responder_ramp}",
                    lambda: self._set_responder_ramp(responder, *restore_responder_ramp),
                ))
            if restore_responder_speed is not None:
                restores.append((
                    f"{responder} SPD -> {restore_responder_speed}",
                    lambda: self._set_responder_speed(responder, restore_responder_speed),
                ))
            if restore_xy_ramp is not None:
                restores.append((
                    f"X/Y ACL/DCL -> {restore_xy_ramp}",
                    lambda: self._set_xy_ramp(*restore_xy_ramp),
                ))
            if restore_xy_speed is not None:
                restores.append((
                    f"X/Y SPD -> {restore_xy_speed}",
                    lambda: self._set_xy_speed(restore_xy_speed),
                ))
            self._finish_ramp_restore(restores, body_exc)

    def _finish_ramp_restore(
        self,
        restores: List[Tuple[str, Callable[[], None]]],
        body_exc: Optional[BaseException],
    ) -> None:
        """Put settings back, trying each one even if another fails.

        Failed ones are kept, to be tried again before the next program.

        Args:
            restores: What is being put back, in words, and a function that does it.
            body_exc: The error that the move ended with, or None. A failure here is then
                added to it as a note.

        Raises:
            RampRestoreError: If one fails and the move itself succeeded.
        """
        failed: List[Tuple[str, Callable[[], None], Exception]] = []
        for description, write in restores:
            try:
                write()
            except Exception as exc:
                failed.append((description, write, exc))
        if not failed:
            return

        self._pending_restores.extend((d, w) for d, w, _ in failed)
        detail = "; ".join(f"{d}: {e!r}" for d, _, e in failed)
        message = (
            f"could not restore {len(failed)} ramp/speed setting(s) after a "
            f"concurrent-pair move ({detail}). The controller may still hold a "
            "scaled-down ACL/DCL/SPD, which lengthens pause()/stop() coasting; "
            "no further motion will start until a retry succeeds."
        )
        logger.error("%s", message)
        if body_exc is not None:
            body_exc.add_note(message)
            return
        raise RampRestoreError(message) from failed[0][2]

    @property
    def ramp_restore_pending(self) -> bool:
        """True if a temporary speed or acceleration setting has not been undone."""
        return bool(self._pending_restores)

    def retry_ramp_restore(self) -> bool:
        """Try again to undo temporary speed and acceleration settings.

        This changes settings only and moves nothing, so it is safe while halted.

        Returns:
            True if nothing is left to undo.
        """
        still_pending: List[Tuple[str, Callable[[], None]]] = []
        for description, write in self._pending_restores:
            try:
                write()
            except Exception as exc:
                logger.warning("retry of %s failed: %r", description, exc)
                still_pending.append((description, write))
        self._pending_restores = still_pending
        return not still_pending

    def _require_ramps_restored(self) -> None:
        """Undo leftover settings, or refuse to go on.

        Raises:
            RampRestoreError: If one still cannot be undone.
        """
        if self._dry_run or not self._pending_restores:
            return
        if not self.retry_ramp_restore():
            pending = "; ".join(d for d, _ in self._pending_restores)
            raise RampRestoreError(
                f"refusing to start motion: ramp/speed restore still failing ({pending}). "
                "Fix the controller connection, then re-run: execute() retries the "
                "restore first. To retry without moving, call "
                "retry_ramp_restore() on this executor (gantry.gcode)."
            )

    def _describe_linear(self, move: GCodeMove, touches_xy: bool, responder: str) -> str:
        """Describe the commands that a move sends, for the log.

        Values are in mm, and not in the controller units that are really sent.

        Args:
            move: The move.
            touches_xy: Whether X or Y moves.
            responder: Which others move, as returned by `_leg_kinds()`.

        Returns:
            The commands, separated by semicolons.
        """
        parts = []
        if responder == "z":
            if move.feed_mm_s is not None:
                parts.append(f"{self._z_axis.token()} SPD {move.feed_mm_s:.6g}")
            parts.append(f"{self._z_axis.token()} BMT {move.target[2]:.6g}")
        elif responder == "theta":
            if move.feed_mm_s is not None:
                parts.append(f"{self._theta_axis.token()} SPD {move.feed_mm_s:.6g}")
            parts.append(f"{self._theta_axis.token()} BMT {move.theta:.6g}")
        elif responder == "z_theta":
            if move.feed_mm_s is not None:
                parts.append(f"C{self._theta_group_index} SPD {move.feed_mm_s:.6g}")
            parts.append(f"C{self._theta_group_index} BMT {move.target[2]:.6g} {move.theta:.6g}")
        if touches_xy:
            if move.feed_mm_s is not None:
                parts.append(f"C{self._group_index} SPD {move.feed_mm_s:.6g}")
            fmt_pos = " ".join(f"{v:.6g}" for v in move.target[:2])
            parts.append(f"C{self._group_index} BMT {fmt_pos}")
        if touches_xy and responder != "none" and move.feed_mm_s is not None:
            parts.append(
                "(concurrent pair: one leg's speed/ramp will be scaled down "
                "from a live controller read at execute time — not shown here)"
            )
        return "; ".join(parts)

    def _poll_group_move_finished(
        self, timeout_s: Optional[float] = None, predicted_s: float = 0.0
    ) -> None:
        """Wait for X and Y, and abort them if they take too long.

        Args:
            timeout_s: Seconds to wait. None derives it from `predicted_s`.
            predicted_s: How long the move should take, in seconds.

        Raises:
            SnapMotionError: If they took too long.
            MotionHalted: If the gantry is halted.
        """
        if not poll_until_move_finished(
            self._cmd.group_move_is_finished, predicted_s=predicted_s, timeout_s=timeout_s,
            check_halt=self._check_halt,
        ):
            self._cmd.group_abort()
            effective_timeout = resolve_timeout_s(predicted_s, timeout_s)
            raise SnapMotionError(
                0, f"X/Y group move did not finish within {effective_timeout:.0f}s — aborted"
            )

    def _poll_theta_group_move_finished(
        self, timeout_s: Optional[float] = None, predicted_s: float = 0.0
    ) -> None:
        """Wait for Z and Theta, and abort them if they take too long.

        Args:
            timeout_s: Seconds to wait. None derives it from `predicted_s`.
            predicted_s: How long the move should take, in seconds.

        Raises:
            SnapMotionError: If they took too long.
            MotionHalted: If the gantry is halted.
        """
        if not poll_until_move_finished(
            self._theta_cmd.group_move_is_finished, predicted_s=predicted_s, timeout_s=timeout_s,
            check_halt=self._check_halt,
        ):
            self._theta_cmd.group_abort()
            effective_timeout = resolve_timeout_s(predicted_s, timeout_s)
            raise SnapMotionError(
                0, f"Z/Theta group move did not finish within {effective_timeout:.0f}s — aborted"
            )

    def _poll_axis_move_finished(
        self, axis: Axis, timeout_s: Optional[float] = None, predicted_s: float = 0.0
    ) -> None:
        """Wait for one axis, and abort it if it takes too long.

        Args:
            axis: The axis.
            timeout_s: Seconds to wait. None derives it from `predicted_s`.
            predicted_s: How long the move should take, in seconds.

        Raises:
            SnapMotionError: If it took too long.
            MotionHalted: If the gantry is halted.
        """
        if not poll_until_move_finished(
            lambda: self._cmd.move_is_finished(axis), predicted_s=predicted_s, timeout_s=timeout_s,
            check_halt=self._check_halt,
        ):
            self._cmd.abort(axis)
            effective_timeout = resolve_timeout_s(predicted_s, timeout_s)
            raise SnapMotionError(
                0, f"{axis.name} move did not finish within {effective_timeout:.0f}s — aborted"
            )

    def _execute_home(self, move: GCodeMove) -> None:
        """Home all axes.

        Afterwards the position is taken to be 0, 0, 0, although each axis comes to rest a
        little away from its switch.

        Args:
            move: The step.

        Raises:
            GCodeExecutionAborted: If the callback declines it.
            GCodeError: If homing is not configured or fails.
        """
        if not self._confirm(move):
            raise GCodeExecutionAborted(f"aborted by confirm_cb: {move.source_line!r}")
        if self._dry_run:
            logger.info("[dry-run] home_all()")
        else:
            logger.debug("home_all() (G28)")
            if self._homing is None:
                raise GCodeError("G28 requires a HomingProcedure but none was configured")
            result = self._homing.home_all()
            if not result.success:
                raise GCodeError(f"homing failed during G28: {result.error}")
        self._current_pos = move.target if move.target is not None else (0.0, 0.0, 0.0)

    def _execute_dwell(self, move: GCodeMove) -> None:
        """Wait, without asking for confirmation.

        Args:
            move: The step.

        Raises:
            MotionHalted: If the gantry is halted meanwhile.
        """
        if self._dry_run:
            logger.info("[dry-run] dwell %.3fs", move.dwell_s or 0.0)
            return
        logger.debug("dwell %.3fs", move.dwell_s or 0.0)
        _sleep_checking_halt(move.dwell_s or 0.0, self._check_halt if self._guard else None)

    def _execute_pause(self, move: GCodeMove) -> None:
        """Ask for confirmation. Without a callback, this does nothing.

        Args:
            move: The step.

        Raises:
            GCodeExecutionAborted: If the callback declines.
        """
        if not self._confirm(move):
            raise GCodeExecutionAborted(f"paused/aborted by confirm_cb: {move.source_line!r}")
