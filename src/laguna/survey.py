"""Plan multi-pass scans and run them.

`Tile` and `Traverse` only describe passes and touch no hardware. `SurveyRunner`
carries them out, and can resume from a checkpoint.

Plans are in experiment coordinates, in mm. They name where an instrument
should measure; `lab.frames` turns that into gantry positions.
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import logging
import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterator, List, Optional, Sequence, Tuple

import numpy as np

from .robot.macron.commands import ramp_distance_mm, ramp_time_s
from .robot.motion_arbiter import DEFAULT_ARBITER

logger = logging.getLogger(__name__)

#: Checkpoint metadata key holding the survey's geometry fingerprint.
_FINGERPRINT_KEY = "survey_fingerprint"


class SurveyCheckpointMismatch(RuntimeError):
    """The checkpoint belongs to a survey with a different geometry.

    A checkpoint stores only pass numbers. Resuming it with another plan would
    skip passes that never ran.
    """


#: Cartesian axis name -> index into a 3-component [x, y, z] vector. Shared
#: by Tile and SurveyRunner rather than each keeping its own copy.
_AXIS_INDEX = {"X": 0, "Y": 1, "Z": 2}


@dataclass
class Pass:
    """One straight scan by one instrument, in experiment coordinates.

    Attributes:
        index: Position in the survey, from 0. Checkpoints use it.
        start: Point to begin moving from, in mm. Includes any ramp-up distance.
        end: Point where measuring ends, in mm.
        cruise_start: Point where measuring begins, in mm, if that is not `start`.
        instrument: Name of the instrument.
        axis: Experiment axis of travel.
        scan_speed: Speed while measuring, in mm/s.
        travel_speed: Speed for moving to `start`, in mm/s. Defaults to the scan
            speed.
        label: Name for logs.
        edge_align: If True, the step coordinate marks the near edge of the swath.
            If False, it marks the instrument's reference point.
        step_axis: Experiment axis that separates neighbouring passes.
        overrun_end: Point where the gantry stops, in mm, if it is past `end`.
    """

    index: int
    start: Tuple[float, float, float]
    end: Tuple[float, float, float]
    cruise_start: Optional[Tuple[float, float, float]] = None
    instrument: str = "gocator"
    axis: str = "X"
    scan_speed: Optional[float] = None
    travel_speed: Optional[float] = None
    label: str = ""
    edge_align: bool = False
    step_axis: Optional[str] = None
    overrun_end: Optional[Tuple[float, float, float]] = None

    @property
    def commanded_end(self) -> Tuple[float, float, float]:
        """Point where the gantry stops, in mm, including any ramp-down distance."""
        return self.overrun_end if self.overrun_end is not None else self.end

    @property
    def measure_start(self) -> Tuple[float, float, float]:
        """Point where measuring begins, in mm."""
        return self.cruise_start if self.cruise_start is not None else self.start

    @property
    def length_mm(self) -> float:
        """Measured length in mm, without ramps."""
        return math.dist(self.measure_start, self.end)

    def duration_s(self, scan_speed: Optional[float] = None) -> Optional[float]:
        """Estimate the measuring time.

        Args:
            scan_speed: Speed in mm/s to use in place of the pass's own.

        Returns:
            Seconds, without ramps or repositioning. None if no speed is known.
        """
        rate = scan_speed or self.scan_speed
        if not rate:
            return None
        return self.length_mm / rate

    def to_dict(self) -> Dict[str, Any]:
        """Return the pass as plain values.

        Returns:
            Dict of every field, with points as lists.
        """
        return {
            "index": self.index,
            "start": list(self.start),
            "end": list(self.end),
            "cruise_start": list(self.cruise_start) if self.cruise_start is not None else None,
            "instrument": self.instrument,
            "axis": self.axis,
            "scan_speed": self.scan_speed,
            "travel_speed": self.travel_speed,
            "label": self.label,
            "overrun_end": list(self.overrun_end) if self.overrun_end is not None else None,
            "edge_align": self.edge_align,
            "step_axis": self.step_axis,
        }


class Survey:
    """Base class for a plan made of passes.

    Subclasses implement `passes()`. A survey can be iterated and has a length.
    """

    def passes(self) -> List[Pass]:  # pragma: no cover - interface
        """List the passes in the order they should run.

        Returns:
            The passes, numbered from 0.
        """
        raise NotImplementedError

    def fingerprint(self) -> str:
        """Identify what the survey measures.

        Covers each pass's instrument, axis, measured start and end, and edge
        alignment. Leaves out speeds, labels and ramps, because they do not change the
        ground covered.

        Returns:
            16 hex digits that are the same for the same measured geometry.
        """
        def _pt(v: Sequence[float]) -> List[float]:
            return [round(float(c), 6) for c in v]

        rows = [
            {
                "instrument": p.instrument,
                "axis": p.axis,
                "start": _pt(p.measure_start),
                "end": _pt(p.end),
                "edge_align": bool(p.edge_align),
                "step_axis": p.step_axis,
            }
            for p in self.passes()
        ]
        blob = json.dumps(rows, sort_keys=True, separators=(",", ":")).encode()
        return hashlib.sha256(blob).hexdigest()[:16]

    def __iter__(self) -> Iterator[Pass]:
        """Iterate over the passes.

        Returns:
            An iterator of `Pass`.
        """
        return iter(self.passes())

    def __len__(self) -> int:
        """Return the number of passes."""
        return len(self.passes())

    def duration_s(self, scan_speed: Optional[float] = None) -> Optional[float]:
        """Estimate the total measuring time.

        Args:
            scan_speed: Speed in mm/s to use in place of each pass's own.

        Returns:
            Seconds, without ramps or repositioning. None if any pass has no speed.
        """
        totals = [p.duration_s(scan_speed) for p in self.passes()]
        if any(t is None for t in totals):
            return None
        return sum(totals)

    def describe(self) -> str:
        """Describe the plan for a person to check before running it.

        Returns:
            One line for the survey and one for each pass.
        """
        rows = [f"{len(self)} passes"]
        for p in self.passes():
            ramp_note = (
                f" (ramp from {tuple(round(v, 1) for v in p.start)})"
                if p.cruise_start is not None and p.cruise_start != p.start
                else ""
            )
            if p.overrun_end is not None:
                ramp_note += f" (stops at {tuple(round(v, 1) for v in p.overrun_end)})"
            rows.append(
                f"  [{p.index}] {p.label or p.instrument}: "
                f"{tuple(round(v, 1) for v in p.measure_start)} -> "
                f"{tuple(round(v, 1) for v in p.end)} "
                f"along {p.axis} ({p.length_mm:.0f} mm){ramp_note}"
            )
        return "\n".join(rows)


@dataclass
class Tile(Survey):
    """Cover a rectangle with parallel, overlapping passes.

    Each pass travels along `axis`. The passes step along `step_axis` from the
    origin, and the last one ends at the far edge.

    With a scan speed and an acceleration, each pass starts early and stops late,
    so the gantry is at constant speed over the whole measured length. Without
    them there are no ramps, and neighbouring passes may not line up along the
    travel direction.

    Attributes:
        origin: Corner of the region with the lowest X and Y, in mm, and the
            height to scan at.
        length_mm: Region size along `axis`.
        width_mm: Region size along `step_axis`.
        swath_mm: Width that one pass images. For the Gocator this is the width of
            its active area, not its full field of view.
        overlap: Share of the swath that neighbouring passes have in common, from
            0 up to but not including 1.
        axis: Experiment axis of travel.
        step_axis: Experiment axis to step along. Defaults to the other horizontal
            axis.
        serpentine: If True, every second pass runs backwards.
        instrument: Instrument to scan with.
        scan_speed: Speed while measuring, in mm/s.
        travel_speed: Speed between passes, in mm/s.
        speed: Value to use for both speeds where they are not set, in mm/s.
        accel_mm_s2: Gantry acceleration on the travel axis, in mm/s². The runner
            reads it from the gantry if it is not set.
    """

    origin: Sequence[float]
    length_mm: float
    width_mm: float
    swath_mm: float
    overlap: float = 0.1
    axis: str = "X"
    step_axis: Optional[str] = None
    serpentine: bool = True
    instrument: str = "gocator"
    scan_speed: Optional[float] = None
    travel_speed: Optional[float] = None
    speed: Optional[float] = None
    accel_mm_s2: Optional[float] = None

    def __post_init__(self) -> None:
        """Check the geometry and fill in defaults.

        Raises:
            ValueError: If a size, overlap or axis is invalid.
        """
        if len(self.origin) != 3:
            raise ValueError(f"origin must have 3 components [x, y, z], got {self.origin!r}")
        if self.swath_mm <= 0:
            raise ValueError(f"swath_mm must be positive, got {self.swath_mm}")
        if not 0.0 <= self.overlap < 1.0:
            raise ValueError(
                f"overlap must be in [0, 1), got {self.overlap} — 1.0 would "
                "mean each pass re-images the previous one entirely and the "
                "survey would never advance"
            )
        if self.length_mm <= 0 or self.width_mm <= 0:
            raise ValueError("length_mm and width_mm must be positive")
        if self.axis not in _AXIS_INDEX:
            raise ValueError(f"axis must be one of {list(_AXIS_INDEX)}")
        if self.step_axis is None:
            self.step_axis = "Y" if self.axis == "X" else "X"
        if self.step_axis == self.axis:
            raise ValueError("step_axis must differ from axis")
        if self.speed is not None:
            if self.scan_speed is None:
                self.scan_speed = self.speed
            if self.travel_speed is None:
                self.travel_speed = self.speed

    @classmethod
    def from_roi(
        cls,
        roi_x_mm: Sequence[float],
        roi_y_mm: Sequence[float],
        z_mm: float,
        *,
        swath_mm: Optional[float] = None,
        lab: Optional[Any] = None,
        instrument: str = "gocator",
        min_overlap: float = 0.1,
        axis: Optional[str] = None,
        gantry_axis: Optional[str] = None,
        frames: Optional[Any] = None,
        center_single_pass: bool = True,
        **kwargs: Any,
    ) -> "Tile":
        """Plan the fewest passes that cover a region.

        The actual overlap is usually larger than `min_overlap`, so that the passes
        spread evenly.

        Args:
            roi_x_mm: Lowest and highest experiment X, in mm.
            roi_y_mm: Lowest and highest experiment Y, in mm.
            z_mm: Experiment Z to scan at, in mm.
            swath_mm: Width one pass images, in mm. Read from the lab's instrument if
                omitted.
            lab: Connected lab, for the swath width and the frames.
            instrument: Instrument to scan with.
            min_overlap: Smallest share of the swath to overlap.
            axis: Experiment axis of travel, `"X"` or `"Y"`. Defaults to X.
            gantry_axis: Gantry axis of travel. Give this in place of `axis` when the
                machine axis is what matters.
            frames: Registry used to resolve `gantry_axis`. Defaults to the lab's.
            center_single_pass: If one swath covers the region, centre it. If False,
                start it at the region's low edge.
            **kwargs: Other `Tile` fields.

        Returns:
            The tile.

        Raises:
            ValueError: If the region is invalid, or if the swath width or the axis
                cannot be worked out.
        """
        if gantry_axis is not None:
            if axis is not None:
                raise ValueError("give axis (experiment) or gantry_axis, not both")
            resolver = frames if frames is not None else getattr(lab, "frames", None)
            if resolver is None:
                raise ValueError("gantry_axis needs `frames` or a `lab` to resolve it with")
            axis = resolver.experiment_axis_for(gantry_axis)
        elif axis is None:
            axis = "X"
        if axis not in ("X", "Y"):
            raise ValueError(f"axis must be 'X' or 'Y' for a horizontal ROI, got {axis!r}")
        if not 0.0 <= min_overlap < 1.0:
            raise ValueError(f"min_overlap must be in [0, 1), got {min_overlap}")
        if swath_mm is None:
            scanner = getattr(lab, instrument, None) if lab is not None else None
            if scanner is None or not hasattr(scanner, "get_active_area"):
                raise ValueError(
                    "Tile.from_roi() needs swath_mm, or a lab whose "
                    f"{instrument!r} reports get_active_area()"
                )
            swath_mm = float(scanner.get_active_area()["width_mm"])
        if swath_mm <= 0:
            raise ValueError(f"swath_mm must be positive, got {swath_mm}")

        ranges = {"X": tuple(float(v) for v in roi_x_mm), "Y": tuple(float(v) for v in roi_y_mm)}
        for name, (lo, hi) in ranges.items():
            if not hi > lo:
                raise ValueError(f"roi_{name.lower()}_mm must be (min, max) with max > min, got {(lo, hi)}")
        step = "Y" if axis == "X" else "X"
        t_lo, t_hi = ranges[axis]
        s_lo, s_hi = ranges[step]
        extent = s_hi - s_lo

        if extent <= swath_mm:
            width = swath_mm if center_single_pass else extent
            step_origin = (s_lo + s_hi) / 2 - swath_mm / 2 if center_single_pass else s_lo
            overlap = min_overlap
        else:
            count = math.ceil((extent - swath_mm) / (swath_mm * (1.0 - min_overlap)) - 1e-9) + 1
            pitch = (extent - swath_mm) / (count - 1)
            # A hair under the exact value, so floating-point noise can't make
            # passes() count one pass too many; the last swath is clamped onto
            # the far edge regardless.
            overlap = max(0.0, 1.0 - pitch * (1.0 + 1e-9) / swath_mm)
            width, step_origin = extent, s_lo

        origin = [0.0, 0.0, float(z_mm)]
        origin[_AXIS_INDEX[axis]] = t_lo
        origin[_AXIS_INDEX[step]] = step_origin
        return cls(
            origin=origin, length_mm=t_hi - t_lo, width_mm=width, swath_mm=swath_mm,
            overlap=overlap, axis=axis, instrument=instrument, **kwargs,
        )

    @property
    def pitch_mm(self) -> float:
        """Distance between neighbouring passes, in mm."""
        return self.swath_mm * (1.0 - self.overlap)

    def passes(self) -> List[Pass]:
        """List the passes that cover the region.

        Returns:
            The passes, with ramps if speed and acceleration are known.
        """
        travel_i = _AXIS_INDEX[self.axis]
        step_i = _AXIS_INDEX[self.step_axis]

        # A region no wider than one swath needs exactly one pass — anything
        # else is duplicate, identical coverage (both the first and second
        # pass's offset clamp to 0 via the max(0, width - swath) below, so
        # the naive ceil(width / pitch) counted the same pass twice). Beyond
        # that, round up: the first pass covers one swath, and each
        # additional pass advances by one pitch — a region 2.5 swaths wide
        # needs 3 passes, and the last one overlapping more than asked is
        # fine, a gap is not.
        if self.width_mm <= self.swath_mm:
            count = 1
        else:
            count = math.ceil((self.width_mm - self.swath_mm) / self.pitch_mm) + 1

        ramp_mm = ramp_distance_mm(self.scan_speed, self.accel_mm_s2)

        out: List[Pass] = []
        for i in range(count):
            offset = min(i * self.pitch_mm, max(0.0, self.width_mm - self.swath_mm))
            start = list(self.origin)
            end = list(self.origin)
            start[step_i] += offset
            end[step_i] += offset
            forward = (i % 2 == 0) or not self.serpentine
            if forward:
                end[travel_i] += self.length_mm
            else:
                start[travel_i] += self.length_mm
            cruise_start = tuple(float(v) for v in start)
            overrun_end = None
            if ramp_mm > 0:
                # Mirror of the lead-in below: stop one ramp past the swath
                # end, so the axis is still at scan_speed when the measured
                # stretch ends and decelerates outside it.
                stop = list(end)
                stop[travel_i] += (1.0 if forward else -1.0) * ramp_mm
                overrun_end = tuple(float(v) for v in stop)
                # Extend the commanded start opposite the travel direction,
                # so the axis is already at scan_speed — not still
                # ramping — when it reaches the true swath boundary
                # (cruise_start). Direction alternates with serpentine
                # travel direction, same as the `forward` branch above.
                direction = 1.0 if forward else -1.0
                start[travel_i] -= direction * ramp_mm
            out.append(
                Pass(
                    index=i,
                    start=tuple(float(v) for v in start),
                    end=tuple(float(v) for v in end),
                    cruise_start=cruise_start if ramp_mm > 0 else None,
                    overrun_end=overrun_end,
                    instrument=self.instrument,
                    axis=self.axis,
                    scan_speed=self.scan_speed,
                    travel_speed=self.travel_speed,
                    label=f"tile {i + 1}/{count}",
                    edge_align=True,
                    step_axis=self.step_axis,
                )
            )
        return out

    def coverage_mm(self) -> float:
        """Return the total width imaged along the step axis.

        Returns:
            Width in mm. Larger than `width_mm` if the swath is wider than the region.
        """
        passes = self.passes()
        step_i = _AXIS_INDEX[self.step_axis]
        first = passes[0].start[step_i]
        last = passes[-1].start[step_i]
        return (last - first) + self.swath_mm

    def stitch(
        self,
        passes: Sequence[Pass],
        results: Sequence[Any],
        frames: Any,
    ) -> Any:
        """Merge the scans of a tile into one point cloud.

        Each scan is placed in experiment coordinates and the points are joined.
        Overlapping areas keep the points from both passes. Nothing is blended or
        realigned.

        Args:
            passes: Passes that ran, as `SurveyRunner.run()` returns them.
            results: Raw scan of each pass, in the same order, such as
                `runner.results`. Do not pass scans that are already placed.
            frames: Registry with the mounts and the experiment frame.

        Returns:
            A `SurfaceScan` with one row that holds every valid point.

        Raises:
            ValueError: If the lists are empty or differ in length.
        """
        from .frames import orient_scan
        from .scanner.pointcloud import SensorMounting, SurfaceScan

        if len(passes) != len(results):
            raise ValueError(
                f"stitch() needs one result per pass — got {len(passes)} "
                f"passes and {len(results)} results"
            )
        if not passes:
            raise ValueError("stitch() needs at least one pass/result to merge")

        oriented = [
            orient_scan(scan, instrument=p.instrument, frames=frames)
            for p, scan in zip(passes, results)
        ]
        points = np.concatenate([o.to_points(drop_invalid=True) for o in oriented], axis=0)

        metadata = {
            "stitched": True,
            "stitch_method": "naive-concatenate",
            "stitch_pass_count": len(passes),
            "stitch_pass_labels": [p.label or p.instrument for p in passes],
            "stitch_pass_point_counts": [o.valid_count for o in oriented],
            "stitch_instruments": sorted({p.instrument for p in passes}),
        }
        return SurfaceScan(
            x_mm=points[:, 0].reshape(1, -1),
            y_mm=points[:, 1].reshape(1, -1),
            z_mm=points[:, 2].reshape(1, -1),
            metadata=metadata,
            is_uniform=False,
            mounting=SensorMounting(),
        )


@dataclass
class Traverse(Survey):
    """Scan one line, with one or more instruments, one or more times.

    Every pass has the same endpoints and direction. Each instrument's own
    measuring point follows the line.

    Attributes:
        start: Start of the line, in mm.
        end: End of the line, in mm.
        instruments: Instruments to use, in order. One name is also accepted.
        repeats: How many times to go through the instruments.
        axis: Experiment axis of travel.
        scan_speed: Speed while measuring, in mm/s.
        travel_speed: Speed between passes, in mm/s.
        speed: Value to use for both speeds where they are not set, in mm/s.
    """

    start: Sequence[float]
    end: Sequence[float]
    instruments: Sequence[str] = ("gocator",)
    repeats: int = 1
    axis: str = "X"
    scan_speed: Optional[float] = None
    travel_speed: Optional[float] = None
    speed: Optional[float] = None

    def __post_init__(self) -> None:
        """Check the values and fill in defaults.

        Raises:
            ValueError: If a point does not have three values, if `repeats` is below
                1, or if there is no instrument.
        """
        if isinstance(self.instruments, str):
            # A bare "wtt12l" is one instrument, not six — Sequence[str]
            # would otherwise iterate it character by character.
            self.instruments = (self.instruments,)
        if len(self.start) != 3:
            raise ValueError(f"start must have 3 components [x, y, z], got {self.start!r}")
        if len(self.end) != 3:
            raise ValueError(f"end must have 3 components [x, y, z], got {self.end!r}")
        if self.repeats < 1:
            raise ValueError(f"repeats must be >= 1, got {self.repeats}")
        if not self.instruments:
            raise ValueError("at least one instrument is required")
        if self.speed is not None:
            if self.scan_speed is None:
                self.scan_speed = self.speed
            if self.travel_speed is None:
                self.travel_speed = self.speed

    def passes(self) -> List[Pass]:
        """List the passes, all instruments for each repeat in turn.

        Returns:
            The passes.
        """
        out: List[Pass] = []
        for r in range(self.repeats):
            for instrument in self.instruments:
                out.append(
                    Pass(
                        index=len(out),
                        start=tuple(float(v) for v in self.start),
                        end=tuple(float(v) for v in self.end),
                        instrument=instrument,
                        axis=self.axis,
                        scan_speed=self.scan_speed,
                        travel_speed=self.travel_speed,
                        label=(
                            f"{instrument} repeat {r + 1}/{self.repeats}"
                            if self.repeats > 1
                            else instrument
                        ),
                    )
                )
        return out


class SurveyRunner:
    """Carry out a survey on a lab.

    Passes that the checkpoint lists as complete are skipped. A pass that fails
    stops the survey, and can be run again by resuming.

    Attributes:
        lab: The lab that runs the passes.
        survey: The plan.
        checkpoint: `CheckpointStore` that tracks progress, or None.
        max_scan_speed_mm_s: Limit for speeds chosen automatically, in mm/s.
        resolved_speeds: Scan speeds chosen automatically, in mm/s by instrument.
        completed: Indexes of the passes finished by this runner.
        results: Raw results, if `run(keep_results=True)`.
        placed: Results in experiment coordinates, if `run(place_results=True)`.
            None for a pass that could not be placed.
    """

    def __init__(
        self,
        lab: Any,
        survey: Survey,
        checkpoint: Optional[Any] = None,
        restart: bool = False,
        max_scan_speed_mm_s: Optional[float] = None,
    ) -> None:
        """Prepare to run a survey. Nothing moves.

        Args:
            lab: Lab with the gantry and the instruments added.
            survey: The plan.
            checkpoint: Store to record progress in and resume from.
            restart: If True, set the old checkpoint aside and start over.
            max_scan_speed_mm_s: Highest speed, in mm/s, that may be chosen for a pass
                without one of its own. It does not limit speeds that are set.

        Raises:
            SurveyCheckpointMismatch: If the checkpoint has progress from a different
                geometry, and `restart` is False.
        """
        self.lab = lab
        self.survey = survey
        self.checkpoint = checkpoint
        self.max_scan_speed_mm_s = max_scan_speed_mm_s
        #: instrument -> scan speed this runner resolved for passes that had none.
        self.resolved_speeds: Dict[str, float] = {}
        if checkpoint is not None:
            self._bind_checkpoint(restart)
        self.completed: List[int] = []
        #: Acquired SurfaceScan/ProfileResult objects, one per pass that
        #: actually ran — only populated when run(keep_results=True). Empty
        #: otherwise, since holding every scan in memory for a long survey
        #: (a full-resolution Gocator surface is hundreds of MB) is real
        #: cost most callers don't want by default.
        self.results: List[Any] = []
        #: Each pass's result placed in experiment coordinates — populated only
        #: when run(place_results=True), same order as the returned passes.
        #: ``None`` for a pass whose placement failed (the raw result is
        #: still in ``results`` if kept, and on disk). Never replaces raw data.
        self.placed: List[Any] = []

    def _bind_checkpoint(self, restart: bool) -> None:
        """Make sure that the checkpoint belongs to this survey.

        Args:
            restart: If True, set existing progress aside.

        Raises:
            SurveyCheckpointMismatch: If it holds progress from another geometry, or
                does not say which geometry it is for.
        """
        wanted = self.survey.fingerprint()
        stored = self.checkpoint.meta.get(_FINGERPRINT_KEY)
        has_progress = self.checkpoint.last_completed() is not None

        if restart:
            if has_progress or stored is not None:
                self.checkpoint.clear()
            self.checkpoint.set_meta(_FINGERPRINT_KEY, wanted)
            return
        if stored == wanted:
            return
        if stored is None and not has_progress:
            self.checkpoint.set_meta(_FINGERPRINT_KEY, wanted)
            return
        done = sorted(
            i for i in range(len(self.survey)) if self.checkpoint.is_complete(i)
        )
        if stored is None:
            why = "it records no survey geometry (written before fingerprints existed)"
        else:
            why = f"it was made for a different geometry (fingerprint {stored}, now {wanted})"
        raise SurveyCheckpointMismatch(
            f"Refusing to resume: checkpoint has passes {done} complete, but {why}. "
            "Resuming would skip passes this survey never ran. Nothing was deleted. "
            "Pass restart=True to move the old checkpoint aside and start over, or, "
            "if you know the geometry is unchanged, adopt it with "
            f"checkpoint.set_meta({_FINGERPRINT_KEY!r}, survey.fingerprint())."
        )

    def pending(self) -> List[Pass]:
        """List the passes that are not complete yet.

        Returns:
            The passes, in order.
        """
        if self.checkpoint is None:
            return list(self.survey.passes())
        return [p for p in self.survey.passes() if not self.checkpoint.is_complete(p.index)]

    def run(
        self, dry_run: bool = False, keep_results: bool = False, place_results: bool = False
    ) -> List[Pass]:
        """Run every pending pass and block until they finish.

        Warning:
            This moves the gantry unless `dry_run` is True.

        Args:
            dry_run: If True, log each pass and its gantry positions without moving or
                scanning. Progress is not recorded.
            keep_results: If True, keep each raw result in `results`. Scans can be
                hundreds of MB each.
            place_results: If True, also put each result in experiment coordinates and
                keep it in `placed`. A failure here is logged and does not stop the
                survey.

        Returns:
            The passes that ran, or that would run.

        Raises:
            ValueError: If an instrument cannot scan along a pass's axis, or if a
                pass has no speed and none can be chosen. Most of these checks happen
                before anything moves.
            Exception: Whatever a failing pass raised, after it has been logged.
        """
        self._resolve_scan_speeds(dry_run)
        self._fill_tile_accel()
        for p in self.survey.passes():
            scan_axis = self._gantry_axis_for(p.axis)      # fail before any motion, not mid-survey
            carried = self.lab.frames.frame_for(p.instrument).carried_by
            if scan_axis not in carried:
                raise ValueError(
                    f"pass {p.index}: {p.instrument} is carried by gantry axes {list(carried)}, "
                    f"so it cannot scan along {scan_axis}"
                )
        done: List[Pass] = []
        for p in self.pending():
            p = self._with_resolved_speed(p)
            reference_point = self._resolve_reference_point(p)
            gantry_start = self.lab.frames.gantry_target_for(
                p.instrument, list(p.start), reference_point=reference_point
            )
            gantry_end = self.lab.frames.gantry_target_for(
                p.instrument, list(p.end), reference_point=reference_point
            )
            ramp_note = ""
            if p.cruise_start is not None and p.cruise_start != p.start:
                ramp_note = f" (ramp start {tuple(round(v, 1) for v in p.start)})"
            if p.overrun_end is not None:
                ramp_note += f" (stops at {tuple(round(v, 1) for v in p.overrun_end)})"
            logger.info(
                "Survey pass %d/%d — %s | experiment %s -> %s | gantry %s -> %s%s",
                p.index + 1, len(self.survey), p.label or p.instrument,
                tuple(round(v, 1) for v in p.measure_start), tuple(round(v, 1) for v in p.end),
                tuple(round(float(v), 1) for v in gantry_start),
                tuple(round(float(v), 1) for v in gantry_end),
                ramp_note,
            )
            if dry_run:
                done.append(p)
                continue
            result = self._run_pass(p, reference_point)
            if keep_results:
                self.results.append(result)
            if place_results:
                self.placed.append(self._place_result(p, result))
            done.append(p)
            self.completed.append(p.index)
            if self.checkpoint is not None:
                self.checkpoint.mark_complete(
                    p.index, runtime_s=self.lab.clock.elapsed(),
                    wall_time=self.lab.clock.wall_time(), name=p.label,
                )
        return done

    def _gantry_axis_for(self, experiment_axis: str) -> str:
        """Find the gantry axis that runs along an experiment axis.

        Args:
            experiment_axis: Experiment axis name.

        Returns:
            The gantry axis name. The same name if the lab has no frames.
        """
        frames = getattr(self.lab, "frames", None)
        if not hasattr(frames, "gantry_axis_for"):
            return experiment_axis
        return frames.gantry_axis_for(experiment_axis)

    def _place_result(self, p: Pass, result: Any) -> Any:
        """Put a result in experiment coordinates. Never raises.

        Args:
            p: The pass that produced it.
            result: The raw scan or profile. It is not changed.

        Returns:
            The placed copy, or None if that failed. Failures go to the event log.
        """
        try:
            scanner = getattr(self.lab, p.instrument, None)
            if scanner is not None and hasattr(scanner, "acquire"):
                from .frames import orient_scan

                return orient_scan(result, instrument=p.instrument, frames=self.lab.frames)
            from .robot.macron.profiler import orient_profile

            try:
                config = self.lab.config.get(p.instrument)
            except Exception:
                config = None
            return orient_profile(
                result, instrument=p.instrument, frames=self.lab.frames, config=config,
                axis=p.axis,
            )
        except Exception as exc:
            logger.error("Could not place pass %d (%s) in the experiment frame: %s",
                         p.index, p.instrument, exc)
            self.lab.event_log.log(
                self.lab.clock.elapsed(), p.instrument, "survey_place",
                result=f"error: {exc}", notes=p.label or "",
            )
            return None

    def _resolve_scan_speeds(self, dry_run: bool) -> None:
        """Choose a speed for each scanner whose passes have none.

        Only covers instruments with `solve_scan_rates()`. Also sets the speed on a
        `Tile`, so that its ramps are planned for it.

        Args:
            dry_run: If True, a scanner that is not ready only causes a warning.

        Raises:
            ValueError: If there is no configured speed and no limit to choose within.
            RuntimeError: If the scanner is not ready and this is not a dry run.
        """
        instruments = {p.instrument for p in self.survey.passes() if p.scan_speed is None}
        for instrument in sorted(instruments):
            scanner = getattr(self.lab, instrument, None)
            if scanner is None or not hasattr(scanner, "solve_scan_rates"):
                continue
            try:
                speed, source = self._choose_scan_speed(instrument, scanner)
            except RuntimeError as exc:
                if not dry_run:
                    raise
                logger.warning("dry run: no scan speed for %s yet (%s)", instrument, exc)
                continue
            self.resolved_speeds[instrument] = speed
            logger.info("Scan speed for %s passes: %.3f mm/s (%s)", instrument, speed, source)
        if (
            isinstance(self.survey, Tile)
            and self.survey.scan_speed is None
            and self.survey.instrument in self.resolved_speeds
        ):
            self.survey.scan_speed = self.resolved_speeds[self.survey.instrument]

    def _choose_scan_speed(self, instrument: str, scanner: Any) -> Tuple[float, str]:
        """Choose a scan speed for one scanner.

        The scanner's configured feed rate wins. Otherwise this uses the rate that the
        scanner suggests, up to `max_scan_speed_mm_s`.

        Args:
            instrument: Instrument name, for messages.
            scanner: The scanner.

        Returns:
            Tuple of speed in mm/s and a description of where it came from.

        Raises:
            ValueError: If nothing is configured and no limit is set.
        """
        configured = getattr(scanner, "configured_feed_rate_mm_s", None)
        if configured:
            return float(configured), "scanner's configured scan.feed_rate_mm_s"
        if self.max_scan_speed_mm_s is None:
            raise ValueError(
                f"{instrument} passes have no scan_speed and the scanner has no configured "
                "scan.feed_rate_mm_s. Set scan_speed on the survey, or give "
                "SurveyRunner(max_scan_speed_mm_s=...) to let the scanner's "
                "solve_scan_rates() choose a rate up to that limit — the fastest "
                "rate the sensor can sample isn't necessarily one to drive the gantry at."
            )
        solved = float(scanner.solve_scan_rates()["feed_rate_mm_s"])
        if solved <= self.max_scan_speed_mm_s:
            return solved, "solve_scan_rates()"
        logger.warning(
            "%s: solve_scan_rates() suggests %.3f mm/s; capped at max_scan_speed_mm_s=%.3f",
            instrument, solved, self.max_scan_speed_mm_s,
        )
        capped = float(self.max_scan_speed_mm_s)
        scanner.solve_scan_rates(feed_rate_mm_s=capped)   # logs the frame rate/Y spacing at the cap
        return capped, f"solve_scan_rates(), capped at {capped:g}"

    def _with_resolved_speed(self, p: Pass) -> Pass:
        """Give a pass the automatically chosen speed if it has none.

        Args:
            p: The pass.

        Returns:
            The pass, or a copy with the speed set.
        """
        if p.scan_speed is not None:
            return p
        speed = self.resolved_speeds.get(p.instrument)
        return p if speed is None else dataclasses.replace(p, scan_speed=speed)

    def _fill_tile_accel(self) -> None:
        """Read the travel axis's acceleration for a tile that does not set it.

        If that fails, the tile runs without ramps and a warning is logged.
        """
        if not isinstance(self.survey, Tile) or self.survey.accel_mm_s2 is not None:
            return
        gantry = getattr(self.lab, "gantry", None)
        if gantry is None:
            return
        try:
            self.survey.accel_mm_s2 = gantry.axis(self._gantry_axis_for(self.survey.axis)).get_accel()
        except Exception as e:
            logger.warning(
                "Could not read %s accel for tile-scan ramp lead-in — "
                "passes will run without one, and the travel-direction "
                "seam between swaths (issue #58) may reappear: %s",
                self.survey.axis, e,
            )

    def _run_pass(self, p: Pass, reference_point: Optional[List[float]] = None) -> Any:
        """Run one pass while holding the gantry.

        The gantry is reserved for the move to the start and for the scan, so
        scheduled work cannot move it in between. The outcome goes to the event log.

        Warning:
            This moves the gantry.

        Args:
            p: The pass.
            reference_point: Instrument point to put on the targets, in mm.

        Returns:
            The raw scan or profile.

        Raises:
            Exception: Whatever went wrong, after it has been logged.
        """
        # place() puts the INSTRUMENT's measuring point on the target, which
        # is what makes one plan valid for several instruments. Reposition
        # at travel_speed if the pass sets one, falling back to scan speed —
        # repositioning at scan speed is slower than necessary but always
        # safe.
        travel_speed = p.travel_speed if p.travel_speed is not None else p.scan_speed
        scanner = getattr(self.lab, p.instrument, None)
        gantry = getattr(self.lab, "gantry", None)
        arbiter = getattr(gantry, "arbiter", DEFAULT_ARBITER)

        # Held across the reposition *and* the scan, so nothing scheduled can
        # move the gantry in between. Holding it also makes place() run
        # inline (blocking) rather than returning a still-moving handle.
        # Inside the try: a pass that fails while repositioning (a fence, a
        # halt) is logged against the pass like any other failure.
        try:
            with arbiter.hold(f"survey pass {p.index} ({p.instrument})"):
                return self._run_pass_held(p, reference_point, travel_speed, scanner, gantry)
        except Exception as exc:
            self.lab.event_log.log(
                self.lab.clock.elapsed(), p.instrument, "survey_pass",
                result=f"error: {exc}", notes=p.label or "",
            )
            raise

    def _run_pass_held(
        self,
        p: Pass,
        reference_point: Optional[List[float]],
        travel_speed: Optional[float],
        scanner: Any,
        gantry: Any,
    ) -> Any:
        """Move to the start of a pass and scan it. The gantry must be reserved.

        Warning:
            This moves the gantry.

        Args:
            p: The pass.
            reference_point: Instrument point to put on the targets, in mm.
            travel_speed: Speed for the move to the start, in mm/s.
            scanner: The instrument, or None if the lab does not have it.
            gantry: The gantry controller.

        Returns:
            The raw scan, or a profile for a rangefinder.

        Raises:
            ValueError: If the instrument cannot travel along the pass's axis, or if a
                rangefinder pass has no speed.
        """
        self.lab.place(
            p.instrument, list(p.start), speed=travel_speed, reference_point=reference_point
        ).wait()

        if scanner is not None and hasattr(scanner, "acquire"):
            # The same reference point as the start: an edge-aligned
            # pass is positioned by its swath edge, and its end must be
            # too, or a rotated mount shifts the end along the travel axis.
            end_gantry = self.lab.frames.gantry_target_for(
                p.instrument, list(p.end), reference_point=reference_point
            )
            gantry_axis = self._gantry_axis_for(p.axis)
            axis_index = _AXIS_INDEX[gantry_axis]
            overrides: Dict[str, Any] = {}
            end_mm = float(end_gantry[axis_index])
            if end_mm != end_mm:
                raise ValueError(
                    f"pass {p.index}: {p.instrument} is not carried by gantry axis "
                    f"{gantry_axis}, so it cannot scan along it (see carried_by)"
                )
            if p.overrun_end is not None:
                # Lead-out: send the axis one ramp past the swath end so it is
                # still at speed there, but end the capture at the swath end.
                stop_gantry = self.lab.frames.gantry_target_for(
                    p.instrument, list(p.overrun_end), reference_point=reference_point
                )
                overrides["capture_end_mm"] = end_mm
                end_mm = float(stop_gantry[axis_index])
            if p.scan_speed:
                overrides["feed_rate_mm_s"] = p.scan_speed
            if p.cruise_start is not None:
                # A ramp lead-in was planned: tell the scanner where the
                # true swath boundary is (for gantry_start_mm/dead
                # reckoning) rather than letting it anchor to wherever
                # p.start's live pre-motion read happens to be, and give
                # it the matching kinematic settle time — same accel and
                # scan_speed the lead-in distance was computed from — so
                # the trigger fires once the axis has actually covered
                # that lead-in, not after an unrelated guess. Same
                # reference point as start/end, or a rotated mount would
                # shift the anchor along the travel axis.
                cruise_gantry = self.lab.frames.gantry_target_for(
                    p.instrument, list(p.cruise_start), reference_point=reference_point
                )
                overrides["cruise_start_mm"] = float(cruise_gantry[axis_index])
                overrides["settle_s"] = ramp_time_s(p.scan_speed, self.survey.accel_mm_s2)
            scan = scanner.acquire(
                gantry=gantry,
                axis=gantry_axis,
                end_mm=end_mm,
                **overrides,
            )
            result_note = f"points={scan.valid_count}" if scan is not None else "no data"
        else:
            # No acquire() — a rangefinder transect goes through the
            # profiler path instead, which has no per-instrument
            # fallback rate the way GocatorScanner.acquire() does, so a
            # survey/pass without one would otherwise fail deep inside
            # FlumeLab.acquire_scan() with a message that doesn't name
            # the pass.
            if p.scan_speed is None:
                raise ValueError(
                    f"pass {p.index} ({p.instrument}) has no scan_speed — "
                    "set it on the Survey or override this Pass; unlike "
                    "GocatorScanner.acquire(), the rangefinder profiler path "
                    "has no configured-spec fallback to fall back to."
                )
            result = self.lab.acquire_scan(
                p.instrument,
                start=None,
                end=self._acquire_scan_end(p, reference_point),
                feed_rate_mm_s=p.scan_speed,
                axis=self._gantry_axis_for(p.axis),
            )
            result_note = f"file={result.path}"
        self.lab.event_log.log(
            self.lab.clock.elapsed(), p.instrument, "survey_pass",
            result=result_note, notes=p.label or "",
        )
        return scan if scanner is not None and hasattr(scanner, "acquire") else result

    def _resolve_reference_point(self, p: Pass) -> Optional[List[float]]:
        """Find the instrument point to put on a pass's targets.

        Args:
            p: The pass.

        Returns:
            The swath's near edge for an edge-aligned pass, in mm. None to use the
            instrument's own reference point.
        """
        if not (p.edge_align and p.step_axis is not None):
            return None
        scanner = getattr(self.lab, p.instrument, None)
        if scanner is None or not hasattr(scanner, "get_active_area"):
            return None
        return self._edge_reference_point(p, scanner)

    def _edge_reference_point(self, p: Pass, scanner: Any) -> List[float]:
        """Find the near edge of the scanner's active area.

        Which end of the sensor is the near one depends on how the sensor is mounted
        and how the experiment frame is turned.

        Args:
            p: Pass with `step_axis` set.
            scanner: Scanner that reports its active area and mounting.

        Returns:
            Offset from the sensor origin along gantry axes, in mm.
        """
        area = scanner.get_active_area()
        mounting = scanner.mounting
        step_i = _AXIS_INDEX[p.step_axis]
        # Column 0 of the mounting matrix is where sensor +X (across the
        # laser) points in *gantry* axes, but step_axis is an *experiment*
        # axis. With a rotated experiment frame (e.g. rotation_deg: 180)
        # the two disagree in sign, so carry the direction through the
        # experiment-from-gantry rotation before asking which way
        # increasing sensor X moves along step_axis: toward or away from
        # the pass's near (offset) edge. Skipping this picked the far edge
        # and offset a whole tile by one swath.
        across_in_gantry = mounting.matrix[:3, 0]
        frames = getattr(self.lab, "frames", None)
        experiment_from_gantry = getattr(frames, "experiment_from_gantry", None)
        rotation = (
            experiment_from_gantry.matrix[:3, :3]
            if experiment_from_gantry is not None
            else np.eye(3)
        )
        sign_along_step = (rotation @ across_in_gantry)[step_i]
        if sign_along_step >= 0:
            edge_x = area["x_mm"]
        else:
            edge_x = area["x_mm"] + area["width_mm"]
        delta_gantry = mounting.apply_to_points(np.array([[edge_x, 0.0, 0.0]]))[0]
        return [float(v) for v in delta_gantry]

    def _acquire_scan_end(
        self, p: Pass, reference_point: Optional[List[float]] = None
    ) -> List[float]:
        """Build the full end position for a rangefinder scan.

        Args:
            p: The pass.
            reference_point: Instrument point to put on the target, in mm.

        Returns:
            One value for each gantry axis. Axes that do not carry the instrument,
            and Theta, keep their current position.
        """
        xyz = self.lab.frames.gantry_target_for(
            p.instrument, list(p.end), reference_point=reference_point
        )
        # NaN marks an axis the instrument is not carried by: like Theta, it
        # stays where it is.
        by_name = {n: float(v) for n, v in zip("XYZ", xyz) if v == v}
        gantry = self.lab.gantry
        return [
            by_name[axis.name] if axis.name in by_name
            else gantry.cmd.get_actual_position(axis)
            for axis in gantry._axes
        ]


__all__ = ["Pass", "Survey", "SurveyCheckpointMismatch", "Tile", "Traverse", "SurveyRunner"]
