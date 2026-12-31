"""Experiment setup and blocking-run utilities."""

import itertools
import logging
import os
import signal
import threading
from pathlib import Path
from typing import Callable, Optional

from laguna import FlumeLab
from laguna.camera.network import DEFAULT_PI_OUTPUT_DIR
from laguna.safety import SafetyState
from laguna.schedule import ExperimentSchedule

logger = logging.getLogger(__name__)


# ------------------------------------------------------------------ #
# Internal helpers                                                     #
# ------------------------------------------------------------------ #


def _validate_trigger_config(section_name: str, cfg: dict) -> None:
    """Validate that scheduling options are not mutually exclusive.

    Args:
        section_name: Config section name for error messages.
        cfg: Config dictionary to validate.

    Raises:
        ValueError: If conflicting scheduling options are present.
    """
    use = cfg.get("use_schedule", False)
    has_interval = "interval_s" in cfg
    has_at = "trigger_at" in cfg
    if use and has_interval:
        raise ValueError(f"[{section_name}]: 'use_schedule' and 'interval_s' are mutually exclusive")
    if use and has_at:
        raise ValueError(f"[{section_name}]: 'use_schedule' and 'trigger_at' are mutually exclusive")
    if has_interval and has_at:
        raise ValueError(f"[{section_name}]: 'interval_s' and 'trigger_at' are mutually exclusive")


def schedule_action(
    lab: FlumeLab,
    cfg: dict,
    subsystem: str,
    name: str,
    action: Optional[Callable] = None,
    action_factory: Optional[Callable] = None,
    exp_schedule: Optional[ExperimentSchedule] = None,
    schedule_col: Optional[str] = None,
    exclusive_with: Optional[str] = None,
) -> None:
    """Register any action on the experiment scheduler via interval_s, trigger_at, or use_schedule.

    This is the same building block every built-in subsystem's scheduled
    action (gauge polling, weir/flow setpoints, camera captures, gocator
    scans) goes through in setup_run() below — promoted to a public
    function so a user-defined action spanning multiple subsystems (e.g.
    a tiled Gocator survey, or a repeated WTT12L transect) gets the exact
    same scheduling-mode choice and config validation as a built-in one,
    instead of hand-rolling interval/trigger_at/use_schedule dispatch. See
    docs/subsystems/experiment.md#user-defined-scheduled-actions for a
    worked example.

    `cfg` doesn't have to come from a subsystem's own config section — a
    user-defined action can use any dict-shaped section under its own
    name (e.g. a `tiled_scan:` block) as long as it has at most one of
    `use_schedule`/`interval_s`/`trigger_at`.

    Every action registered here is guarded against overlapping itself:
    Scheduler._fire() spawns a fresh daemon thread on every due firing
    with no awareness of whether the previous firing is still running
    (see laguna.timing.scheduler) — if an action's real duration can
    exceed its own interval/schedule spacing, a naive registration lets
    two copies run concurrently. Per this project's own priority ordering
    (missed/corrupted data is worse than pausing — see safety.py's module
    docstring), the guard here escalates to a lab-wide pause rather than
    silently skipping or letting them race: a schedule dense enough to
    make an action still be running when it's due again is an experiment
    *design* problem (the interval/schedule doesn't match how long the
    action actually takes), not something to paper over at runtime.

    By default that's the *only* exclusion — two differently-named actions
    (e.g. a weir setpoint and a camera capture) can always run
    concurrently, since each gets its own private lock. Pass the same
    `exclusive_with` tag to two (or more) schedule_action() calls to make
    them mutually exclusive with each other too — e.g. a Gocator scan and
    a camera capture that must not fire while the gantry is mid-scan:

        schedule_action(lab, scan_cfg, "gocator", "tiled_scan",
                         action=tiled_scan, exclusive_with="gantry_busy")
        schedule_action(lab, cam_cfg, "pi_cameras", "capture",
                         action=capture, exclusive_with="gantry_busy")

    Both still can't overlap *themselves* either way — `exclusive_with`
    only widens the group, it never narrows self-exclusion.

    Args:
        lab: FlumeLab instance to register actions with.
        cfg: Config dict with scheduling options (mutually exclusive) —
            just needs `interval_s`, `trigger_at`, or `use_schedule`.
        subsystem: Name shown in the event log / scheduler for this action
            — an existing subsystem name, or any label for a user-defined
            multi-subsystem action.
        name: Action name for the scheduler.
        action: Optional fixed action callable (zero-arg). Ignored if
            action_factory is set.
        action_factory: Optional factory(t_s) -> Callable for
            schedule-dependent actions (use_schedule mode only — lets the
            action see which schedule row triggered it).
        exp_schedule: ExperimentSchedule for use_schedule mode.
        schedule_col: Optional schedule column to filter by (for fixed
            actions) — only rows where this column is truthy fire.
        exclusive_with: Optional tag naming a shared exclusion group.
            Any other schedule_action() calls using this same tag on this
            `lab` become mutually exclusive with this one, in addition to
            each still being self-exclusive. Omit for the default of
            "only exclusive with itself."

    Raises:
        ValueError: If more than one of use_schedule/interval_s/trigger_at
            is set in `cfg`.
    """
    _validate_trigger_config(subsystem, cfg)
    use_sched = cfg.get("use_schedule", False)

    # Self-exclusion needs a lock shared only across this call's own
    # firings (all rows of a use_schedule run, or every repeat()/
    # trigger_at() firing) — a plain local Lock is enough, no lab-level
    # state needed. exclusive_with widens that to a lock shared across
    # separate schedule_action() calls that opt into the same tag, so it
    # has to live on the lab, not as a local here — see FlumeLab.__init__'s
    # _exclusion_locks.
    if exclusive_with is not None:
        busy = lab._exclusion_locks.setdefault(exclusive_with, threading.Lock())
    else:
        busy = threading.Lock()

    def _guarded(inner_action: Callable) -> Callable:
        def _run():
            if not busy.acquire(blocking=False):
                group = f" (exclusive_with={exclusive_with!r})" if exclusive_with else ""
                lab.escalate(
                    f"[{subsystem}/{name}] fired again before its previous run "
                    f"(or an exclusive_with peer's{group}) finished — the "
                    "schedule's interval/spacing doesn't match how long these "
                    "actions actually take. Fix the experiment design (widen "
                    "the interval, or shorten the action) rather than "
                    "re-running this."
                )
                return
            try:
                inner_action()
            finally:
                busy.release()
        return _run

    if use_sched:
        if exp_schedule is None:
            logger.warning("[%s] use_schedule=true but no schedule provided — skipping", subsystem)
            return
        df = exp_schedule._df
        if schedule_col and schedule_col in df.columns:
            flags = df[schedule_col]
            blanks = flags.isna().to_numpy().nonzero()[0]
            if blanks.size:
                # astype(bool) reads a blank (NaN) cell as True — a spurious
                # scan/capture at every blank row.
                raise ValueError(
                    f"Schedule column {schedule_col!r} has blank cells at rows "
                    f"{blanks.tolist()} — fill them with True/False"
                )
            times = df.loc[flags.astype(bool), "time_s"].tolist()
        else:
            times = df["time_s"].tolist()
        make = action_factory or (lambda t: action)
        for t in times:
            lab.scheduler.at(float(t), _guarded(make(float(t))), subsystem=subsystem, name=name)

    elif "interval_s" in cfg:
        lab.scheduler.repeat(
            every=cfg["interval_s"], action=_guarded(action), subsystem=subsystem, name=name
        )

    elif "trigger_at" in cfg:
        for t in cfg["trigger_at"]:
            lab.scheduler.at(float(t), _guarded(action), subsystem=subsystem, name=name)


def _make_survey_action(lab: FlumeLab, name: str, spec: dict) -> Callable:
    """Build the zero-arg closure the scheduler fires for one ``surveys:`` entry.

    Each firing plans afresh (``swath_mm: auto`` reads the live active area) and
    runs against a **new** checkpoint file, so a periodic survey measures the
    whole plan every time instead of finding every pass already "complete"
    from the last firing. The checkpoint is kept, never deleted: if a firing is
    interrupted, it records exactly which passes finished, for a manual resume
    with ``SurveyRunner(lab, survey, checkpoint=CheckpointStore(path, resume=True))``.
    A firing interrupted by a pause is deliberately not resumed automatically.

    Like ``_scan_gocator``, the closure never raises: a failed survey must not
    take down a run that is also driving hydraulics and cameras, but a missed
    one is a hole in the record, so any failure other than a deliberate halt
    escalates to a lab-wide pause.

    Args:
        lab: The lab to run against.
        name: The survey's key in ``surveys:``.
        spec: Its config dict.

    Returns:
        A zero-argument callable suitable for ``schedule_action(action=...)``.
    """
    from laguna.robot.macron import MotionHalted
    from laguna.survey import SurveyRunner
    from laguna.survey_config import build_survey, survey_instruments
    from laguna.timing import CheckpointStore

    firings = itertools.count(1)

    def _run() -> None:
        n = next(firings)
        runtime_s = lab.clock.elapsed()
        checkpoint_path: Optional[Path] = None
        runner: Optional[SurveyRunner] = None
        try:
            survey, options = build_survey(name, spec, lab)
            checkpoint_path = (
                Path(lab.run.path_for("surveys", "./surveys")) / f"{name}_{n:04d}.checkpoint.json"
            )
            for instrument in survey_instruments(survey):
                subsystem = lab._subsystems.get(instrument)
                if subsystem is not None and hasattr(subsystem, "_run_stamp"):
                    # One stamp for the whole firing, taken at its start — the
                    # same convention as a single scheduled scan (_scan_gocator).
                    subsystem._run_stamp = lab.run.stamp(runtime_s)
            runner = SurveyRunner(
                lab, survey,
                checkpoint=CheckpointStore(str(checkpoint_path)),
                max_scan_speed_mm_s=options.get("max_scan_speed_mm_s"),
            )
            done = runner.run()
        except MotionHalted as exc:
            # A person or safety trigger already halted the rig; escalating
            # would pause it a second time and bury the real cause.
            lab.event_log.log(runtime_s, "survey", name, result=f"interrupted: {exc}")
            return
        except Exception as exc:
            finished = len(runner.completed) if runner is not None else 0
            lab.event_log.log(runtime_s, "survey", name, result=f"error: {exc}",
                              notes=f"{finished} passes finished")
            where = f" Completed passes are recorded in {checkpoint_path}." if checkpoint_path else ""
            lab.escalate(f"survey {name!r} failed after {finished} pass(es): {exc}.{where}")
            return
        lab.run.record_output("surveys", checkpoint_path, runtime_s, survey=name, passes=len(done))
        lab.event_log.log(runtime_s, "survey", name, result=f"passes={len(done)}",
                          notes=f"checkpoint={checkpoint_path}")

    return _run


def _register_surveys(lab: FlumeLab, surveys_cfg: dict) -> None:
    """Validate every ``surveys:`` entry and put each on the scheduler.

    Everything that can be wrong with a plan is wrong *here*, at setup, before
    anything connects or moves: bad geometry, an unknown key, an instrument the
    lab doesn't have, a missing gantry, or no schedule.

    Args:
        lab: A lab with its subsystems already added.
        surveys_cfg: The ``surveys:`` mapping, name -> spec.

    Raises:
        ValueError: On any invalid entry (see ``survey_config.build_survey``).
    """
    from laguna.survey_config import build_survey, survey_instruments

    if not isinstance(surveys_cfg, dict):
        raise ValueError("'surveys:' must be a mapping of survey name -> spec")
    for name, spec in surveys_cfg.items():
        _validate_trigger_config(f"surveys.{name}", spec)
        survey, _options = build_survey(name, spec)
        if "interval_s" not in spec and "trigger_at" not in spec:
            raise ValueError(f"[surveys.{name}] needs 'interval_s' or 'trigger_at' to be scheduled")
        missing = [i for i in survey_instruments(survey) if i not in lab._subsystems]
        if missing:
            raise ValueError(
                f"[surveys.{name}] uses instrument(s) {missing} that aren't configured in this lab"
            )
        gantry = lab._subsystems.get("gantry")
        if gantry is None:
            raise ValueError(f"[surveys.{name}] moves the gantry, but there is no 'gantry:' section")
        if getattr(gantry, "_safe_mode", False):
            logger.warning(
                "[surveys.%s] gantry safe_mode is ON: every pass will be refused until motion "
                "is enabled", name,
            )
        logger.info("Survey %r scheduled:\n%s", name, survey.describe())
        schedule_action(lab, spec, "survey", name, action=_make_survey_action(lab, name, spec))


# ------------------------------------------------------------------ #
# Public API                                                           #
# ------------------------------------------------------------------ #

def setup_run(
    lab_config: str,
    schedule: Optional[str] = None,
    verbose_cameras: bool = False,
    simulate: bool = False,
    speed_factor: Optional[float] = None,
) -> FlumeLab:
    """Set up and configure a FlumeLab from a YAML config file.

    Instantiates all subsystems whose sections are present in the YAML and
    registers scheduled actions from interval_s, trigger_at, or use_schedule
    keys.

    Args:
        lab_config: Path to experiment_config.yaml.
        schedule: Optional path to schedule CSV (required if any section uses
            use_schedule: true).
        verbose_cameras: If True, show full paramiko/SSH progress during captures.
        simulate: If True, rehearse with no hardware attached (see laguna.simulation).
        speed_factor: Experiment seconds per real second. Only valid with
            simulate=True.

    Returns:
        Configured FlumeLab ready for experiment setup or start.
    """
    lab = FlumeLab(lab_config, simulate=simulate, speed_factor=speed_factor)

    if not verbose_cameras:
        logging.getLogger("paramiko").setLevel(logging.WARNING)
        logging.getLogger("paramiko.transport").setLevel(logging.WARNING)
        logging.getLogger("laguna.camera.network").setLevel(logging.INFO)

    # Load schedule
    exp_schedule: Optional[ExperimentSchedule] = None
    if schedule is not None:
        exp_schedule = ExperimentSchedule.from_csv(schedule)
        logger.info("Loaded schedule from %s (%d time points)", schedule,
                    len(exp_schedule._df))

    # lab.config.explicit_sections is already simulate-filtered by
    # FlumeLab.__init__ (dropped down to gantry/gocator under simulate=True)
    # — this is the same set add_all() below uses to decide what to build,
    # so validation here sees exactly what will actually get constructed.
    active = lab.config.explicit_sections

    # Validate scheduling config for all present sections. Catches
    # mutually-exclusive combinations (e.g. interval_s AND trigger_at both
    # set) early with a clear error — including for gantry/od2000/wtt12l,
    # none of which have a scheduled action registered below (gantry only
    # ever moves as part of a scan; the rangefinders are read via their own
    # continuous MQTT stream, not polled on a schedule), so a config
    # mistake there would otherwise go unnoticed rather than just unused.
    for section in ("gauge", "weir", "flow", "pi_cameras", "dslr_cameras",
                    "gantry", "gocator", "od2000", "wtt12l"):
        if section in active:
            _validate_trigger_config(section, lab.config.get(section))

    # Warn if use_schedule sections lack a schedule CSV
    for section in ("weir", "flow"):
        if section in active and lab.config.get(section).get("use_schedule") and exp_schedule is None:
            logger.warning(
                "[%s] use_schedule=true but no schedule CSV provided — "
                "will be connected in read-only mode", section,
            )

    # ------------------------------------------------------------------ #
    # Instantiate subsystems (only those explicitly present in the YAML)  #
    # ------------------------------------------------------------------ #

    lab.add_all()

    if "gocator" in lab._subsystems and lab.run.root is not None:
        # Route scans under the run directory so a run's whole output tree is
        # one self-contained artifact — unless the user set gocator.output_dir
        # on purpose, which wins (see laguna.run_context.RunContext.path_for).
        lab.gocator._output_dir = lab.run.path_for(
            "gocator",
            str(lab.gocator._output_dir),
            configured_dir=lab.config.get("gocator").get("output_dir"),
        )

    if "dslr_cameras" in lab._subsystems and lab.run.root is not None:
        # <run>/dslr_cameras/<camera>/. An explicit per-camera output_dir still wins.
        lab.dslr_cameras.set_output_root(lab.run.path_for("dslr_cameras", "."))

    if "pi_cameras" in lab._subsystems:
        # Same resolution as the scanner: a configured output_dir wins, a run
        # directory gets pi_cameras/, and no run directory keeps the default.
        # The array itself is the source of truth for a configured path (it
        # has already expanded "~"), so it is not re-read from the YAML here.
        pi_configured = bool(lab.config.get("pi_cameras").get("output_dir"))
        pi_output_dir = lab.run.path_for(
            "pi_cameras",
            DEFAULT_PI_OUTPUT_DIR,
            configured_dir=str(lab.pi_cameras.output_dir) if pi_configured else None,
        )
        pi_output_dir.mkdir(parents=True, exist_ok=True)
        lab.pi_cameras.output_dir = pi_output_dir
        lab.pi_cameras.log_exposure_settings()

    # ------------------------------------------------------------------ #
    # Connect                                                              #
    # ------------------------------------------------------------------ #

    logger.info("Connecting subsystems...")
    for sub_name, subsystem in lab._subsystems.items():
        ok = subsystem.connect()
        if ok:
            logger.info("  %-14s connected", sub_name)
        else:
            logger.warning("  %-14s FAILED — continuing without it", sub_name)

    if "gauge" in lab._subsystems and lab.gauge._is_connected:
        try:
            lab.gauge.read_mm()
        except Exception:
            pass

    # ------------------------------------------------------------------ #
    # Define action closures                                               #
    # ------------------------------------------------------------------ #

    def _log_gauge():
        # A sensor reading, not a state change — goes to the operational
        # log only (SaflWaterLevelSensor.read_mm()'s own logger.info() call)
        # unless this section opts into archiving it, e.g. an hourly
        # summary reading that IS a milestone worth the published record.
        try:
            lab.gauge.connect()
            elev_mm = lab.gauge.read_mm()
            if lab.config.get("gauge").get("log_as_event", False):
                lab.event_log.log(lab.clock.elapsed(), "gauge", "read_mm",
                                  notes=f"elevation_mm={elev_mm:.2f}")
        except Exception as e:
            logger.error("Gauge read failed: %s", e)
            raise

    def _log_weir_status():
        # A periodic status snapshot, not a state-changing action — this
        # stays a runner-level scheduling decision rather than something
        # SaflWeirController logs on its own (get_status() is also called
        # from print_summary()/get_system_status(), which must not spam the
        # event log every time someone checks status). Archived only if
        # this section opts in via log_as_event — see _log_gauge above.
        try:
            lab.weir.connect()
            status = lab.weir.get_status()
            motor = status.get("motor", {})
            elev = status.get("elevation_mm")
            logger.info("Weir: elevation=%.2f mm  enabled=%s  fault=%s  steps=%s",
                        elev if elev is not None else float("nan"),
                        motor.get("Enabled"), motor.get("MotorInFault"), motor.get("StepsActive"))
            if weir_cfg.get("log_as_event", False):
                lab.event_log.log(lab.clock.elapsed(), "weir", "get_status",
                                  f"elevation_mm={elev} enabled={motor.get('Enabled')} "
                                  f"fault={motor.get('MotorInFault')}")
        except Exception as e:
            logger.error("Weir status query failed: %s", e)
            raise

    def _make_update_weir(t_s: float) -> Callable:
        def _update_weir():
            # weir.go_to_elevation() logs its own target_mm now — see
            # SaflWeirController.go_to_elevation().
            try:
                lab.weir.connect()
                target_mm = exp_schedule.weir_elevation(t_s)
                logger.info("Weir -> %.2f mm  (t=%.0f s)", target_mm, t_s)
                lab.weir.go_to_elevation(target_mm)
            except Exception as e:
                logger.error("Weir update failed: %s", e)
                raise
        return _update_weir

    def _log_flow_status():
        # Periodic status snapshot — same reasoning as _log_weir_status.
        try:
            status = lab.flow.get_status()
            logger.info("Flow: %.2f lpm  qin=%s qaux=%s",
                        status.get("flowrate_lpm", 0),
                        status.get("qin_open"), status.get("qaux_open"))
            if flow_cfg.get("log_as_event", False):
                lab.event_log.log(lab.clock.elapsed(), "flow", "get_status",
                                  f"flowrate_lpm={status.get('flowrate_lpm', 0):.2f}")
        except Exception as e:
            logger.error("Flow status query failed: %s", e)
            raise

    def _settle_flow_row(lpm: float, qin: bool, qaux: bool, run_halts: int) -> None:
        """Deal with a flow row that a halt interrupted."""
        def _not_stopped() -> bool:
            return lab.run_halt_count == run_halts

        if not _not_stopped() or lab.safety_state.severity > SafetyState.PAUSED.severity:
            # A plain stop leaves the valves alone if the pump may still be
            # running. Otherwise estop(), whatever the state now reads: a
            # rearm() may already have taken it back to PAUSED.
            stopped = lab.safety_state is SafetyState.STOPPED
            problem = lab.flow.stop() if stopped else lab.flow.estop()
            lab.event_log.log(
                lab.clock.elapsed(), "flow", "row_abandoned",
                notes=problem or "stop/estop during a flow row: pump off, valves closed",
            )
            return
        # Held before the pause is re-sent, which blocks on its reply.
        lab.flow.hold_for_resume(lpm, qin, qaux, _not_stopped)
        lab.reapply_halt("flow")

    def _make_update_flow(t_s: float) -> Callable:
        def _update_flow():
            # set_flowrate()/start()/stop()/qin/qaux each log their own key
            # action now — see SaflFlowController.
            try:
                df = exp_schedule._df
                lpm = float(exp_schedule.pump_flow(t_s)) if "pump_flow_lpm" in df.columns else 0.0
                qin = bool(exp_schedule.qin_open(t_s)) if "qin_open" in df.columns else False
                qaux = bool(exp_schedule.qaux_open(t_s)) if "qaux_open" in df.columns else False

                def _stop_pump():
                    # No set_flowrate(0): a calibration with a positive
                    # intercept raises on it, leaving the pump running.
                    problem = lab.flow.stop()
                    if problem and problem.startswith("pump may still be running"):
                        # Leave the valves: closing them on a running pump
                        # would dead-head it.
                        raise RuntimeError(problem)

                if lpm > 0:
                    steps = [lambda: lab.flow.set_flowrate(lpm), lab.flow.start]
                else:
                    steps = [_stop_pump]
                steps += [lambda: setattr(lab.flow, "qin", qin),
                          lambda: setattr(lab.flow, "qaux", qaux)]

                halts, run_halts = lab.halt_count, lab.run_halt_count

                def _halted() -> bool:
                    return lab.halt_pending or lab.halt_count != halts

                with lab.flow.applying_row():
                    try:
                        for step in steps:
                            if _halted():
                                break
                            step()
                    finally:
                        # A halt can land while a command awaits its reply, and
                        # that command can then take effect after it.
                        if _halted():
                            _settle_flow_row(lpm, qin, qaux, run_halts)
                logger.info("Flow: %.2f lpm  qin=%s qaux=%s  (t=%.0f s)", lpm, qin, qaux, t_s)
            except Exception as e:
                logger.error("Flow update failed: %s", e)
                raise
        return _update_flow

    def _capture_pi():
        # fetch_images() logs its own per-host capture/partial-failure
        # events now — see CameraArray.fetch_images().
        try:
            from laguna.camera.network import assess_spread
            logger.info("Pi cameras: triggering capture...")
            # Runtime of this trigger (the schedule row's time) goes in the
            # frame names, the same convention as the DSLR frames.
            results = lab.pi_cameras.trigger_capture(runtime_s=lab.clock.elapsed())
            n_ok = sum(1 for r in results if r.success)
            times_mid = [r.capture_time_mid_pc for r in results
                         if r.success and r.capture_time_mid_pc is not None]
            if len(times_mid) >= 2:
                spread_ms = (max(times_mid) - min(times_mid)) * 1000
                logger.info("Pi cameras: %d/%d  spread=%.1f ms — %s",
                            n_ok, len(results), spread_ms, assess_spread(spread_ms))
            else:
                logger.info("Pi cameras: %d/%d succeeded", n_ok, len(results))
            for r in results:
                if not r.success:
                    logger.warning("  %s FAILED: %s", r.hostname, r.error)
                elif r.exposure_warning:
                    logger.warning("  %s exposure mismatch: %s", r.hostname, r.exposure_warning)
                if r.success and r.timing_warning:
                    logger.warning("  %s off target: %s", r.hostname, r.timing_warning)
            fetched = lab.pi_cameras.fetch_images(results, lab.pi_cameras.output_dir)
            for host, path in fetched.items():
                logger.info("  %s -> %s", host, Path(path).name)
        except Exception as e:
            logger.error("Pi camera capture failed: %s", e)
            raise

    def _capture_dslr():
        # capture_all() logs its own per-camera capture/capture_failed
        # events. A missed frame can't be retaken later and still mean the
        # same thing, so any failure pauses the lab for a human to look —
        # see laguna.camera.dslr's module docstring.
        runtime_s = lab.clock.elapsed()
        logger.info("DSLR cameras: triggering capture...")
        try:
            records = lab.dslr_cameras.capture_all(runtime_s)
        except Exception as exc:
            lab.escalate(f"DSLR capture failed unexpectedly: {exc}")
            return
        failed = []
        for cam_name, record in records.items():
            for path in record.files:
                lab.run.record_output("dslr_cameras", path, runtime_s, camera=cam_name)
            if record.ok:
                logger.info("  %s -> %s", cam_name, ", ".join(p.name for p in record.files))
            else:
                failed.append(f"{cam_name}: {record.error}")
        if failed:
            lab.escalate("DSLR capture missed data — " + "; ".join(failed))

    # ------------------------------------------------------------------ #
    # Register scheduled actions                                           #
    # ------------------------------------------------------------------ #

    if "gauge" in lab._subsystems:
        schedule_action(lab, lab.config.get("gauge"), "gauge", "read_mm", action=_log_gauge)

    if "weir" in lab._subsystems:
        weir_cfg = lab.config.get("weir")
        schedule_has_weir = (exp_schedule is not None
                             and "weir_elevation_mm" in exp_schedule._df.columns)
        if weir_cfg.get("use_schedule"):
            if not schedule_has_weir:
                logger.warning("weir.use_schedule=true but CSV has no weir_elevation_mm — read-only")
                schedule_action(lab, weir_cfg, "weir", "get_status", action=_log_weir_status)
            else:
                schedule_action(lab, weir_cfg, "weir", "update_elevation",
                                 action_factory=_make_update_weir, exp_schedule=exp_schedule)
        else:
            schedule_action(lab, weir_cfg, "weir", "get_status", action=_log_weir_status)

    if "flow" in lab._subsystems:
        flow_cfg = lab.config.get("flow")
        schedule_has_flow = (exp_schedule is not None and any(
            c in exp_schedule._df.columns for c in ("pump_flow_lpm", "qin_open", "qaux_open")
        ))
        if flow_cfg.get("use_schedule"):
            if not schedule_has_flow:
                logger.warning("flow.use_schedule=true but CSV has no flow columns — read-only")
                schedule_action(lab, flow_cfg, "flow", "get_status", action=_log_flow_status)
            else:
                schedule_action(lab, flow_cfg, "flow", "update_flow",
                                 action_factory=_make_update_flow, exp_schedule=exp_schedule)
        else:
            schedule_action(lab, flow_cfg, "flow", "get_status", action=_log_flow_status)

    if "pi_cameras" in lab._subsystems:
        schedule_action(lab, lab.config.get("pi_cameras"), "pi_cameras", "capture",
                         action=_capture_pi, exp_schedule=exp_schedule, schedule_col="pi_cameras")

    if "dslr_cameras" in lab._subsystems:
        schedule_action(lab, lab.config.get("dslr_cameras"), "dslr_cameras", "capture",
                         action=_capture_dslr, exp_schedule=exp_schedule, schedule_col="dslr_cameras")

    def _scan_gocator():
        """One coordinated Gocator pass, logged to the event log.

        Never raises: a failed scan must not take down a running experiment
        that is also driving hydraulics and cameras. The scheduler would log
        the exception anyway, but then the event log would carry no record of
        what was attempted.
        """
        from laguna.robot.motion_arbiter import MotionBusyError
        from laguna.scanner import ScanNotPossibleError

        # One runtime_s for this whole scan, taken at the start — a pass
        # takes real time, so "start" and "completion" would otherwise be
        # two different numbers describing the same scan depending which
        # artifact you read (scan.metadata's stamp vs. run.json's outputs
        # vs. the event log). This has to be the start time specifically
        # because save_scan() reads gocator._run_stamp mid-acquire() to
        # build the filename and embed it in the surface's own metadata —
        # it cannot be computed after the fact.
        runtime_s = lab.clock.elapsed()
        lab.gocator._run_stamp = lab.run.stamp(runtime_s)
        try:
            scan = lab.gocator.acquire(gantry=lab._subsystems.get("gantry"))
        except (ScanNotPossibleError, MotionBusyError) as exc:
            # Not a skippable hiccup. Either the scanner cannot collect at
            # all, or something moved the gantry outside the scripted plan —
            # both mean the run is no longer doing what it was told, and
            # continuing just accumulates data under unrecorded conditions.
            lab.event_log.log(runtime_s, "gocator", "scan", result=f"error: {exc}")
            lab.escalate(f"gocator scan could not run: {exc}")
            return
        except Exception as exc:
            lab.event_log.log(runtime_s, "gocator", "scan", result=f"error: {exc}")
            lab.escalate(f"gocator scan failed unexpectedly: {exc}")
            return
        if scan is None:
            return
        path = getattr(lab.gocator, "_last_saved_path", None)
        if path:
            lab.run.record_output("gocator", path, runtime_s, points=scan.valid_count)
        lab.event_log.log(
            runtime_s, "gocator", "scan",
            result=f"points={scan.valid_count}",
            notes=f"file={path}" if path else "",
        )

    if "gocator" in lab._subsystems:
        schedule_action(lab, lab.config.get("gocator"), "gocator", "scan",
                         action=_scan_gocator, exp_schedule=exp_schedule,
                         schedule_col="gocator")

    if "surveys" in active:
        _register_surveys(lab, lab.config.get("surveys"))

    return lab


def run_blocking(lab: FlumeLab, duration: float) -> None:
    """Run the experiment with signal-based pause/resume control.

    Runs lab.start(duration) and responds to Ctrl+C and Unix signals for
    pausing/resuming. Writes .experiment.pid for signal-based control from
    another terminal. Intended for non-interactive CLI use.

    Args:
        lab: Configured FlumeLab ready to start.
        duration: Experiment duration in seconds.
    """
    pid = os.getpid()
    pid_file = Path(".experiment.pid")
    pid_file.write_text(str(pid))

    print(f"\nExperiment running — PID {pid}")
    print(f"  Ctrl+C once              — pause (hardware stays connected)")
    print(f"  Ctrl+C twice             — stop and disconnect")
    print(f"  kill -USR1 {pid}  — pause from another terminal")
    print(f"  kill -USR2 {pid}  — resume from another terminal")
    print(f"  tail -f experiment_events.csv — live status\n")

    _sigint_count = 0
    _resume_event = threading.Event()

    def _on_sigint(sig, frame):
        nonlocal _sigint_count
        _sigint_count += 1
        if _sigint_count == 1:
            # Cleared *before* pausing: a stray SIGUSR2 from earlier would
            # otherwise resume this pause the instant it began.
            _resume_event.clear()
            lab.pause(reason="SIGINT")
            print(f"\nPaused (Ctrl+C again to exit | kill -USR2 {pid} to resume)")
        else:
            raise SystemExit(0)

    def _on_pause(sig, frame):
        _resume_event.clear()
        lab.pause(reason="SIGUSR1")
        print(f"\nPaused (kill -USR2 {pid} to resume)")

    def _on_resume(sig, frame):
        _resume_event.set()

    def _on_term(sig, frame):
        raise SystemExit(0)

    signal.signal(signal.SIGINT,  _on_sigint)
    signal.signal(signal.SIGUSR1, _on_pause)
    signal.signal(signal.SIGUSR2, _on_resume)
    signal.signal(signal.SIGTERM, _on_term)

    try:
        thread = lab.start(duration)
        while True:
            thread.join(timeout=0.5)
            if thread.is_alive():
                continue
            # Decide from the rig's own state, not from whether *this*
            # function paused it: a pause escalated from inside the run (a
            # failed scan, a PAUSE sentinel) used to fall through to break,
            # turning a recoverable pause into a full disconnect.
            if lab.safety_state is not SafetyState.PAUSED:
                break
            _resume_event.wait()        # Ctrl+C (second) raises SystemExit here
            _resume_event.clear()
            _sigint_count = 0
            print("Resuming...")
            try:
                resumed = lab.resume()  # uses stored _duration - elapsed
            except RuntimeError as exc:
                print(f"Cannot resume: {exc}")
                break
            if resumed is not None:
                thread = resumed
            elif lab.safety_state is SafetyState.PAUSED:
                print(f"Resume refused — see the log. kill -USR2 {pid} to try again.")
            else:
                break               # resumed with no schedule time left
    finally:
        pid_file.unlink(missing_ok=True)
        lab.disconnect_all()
