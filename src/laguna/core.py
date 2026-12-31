"""Core orchestrator module for FlumeLab.

FlumeLab uses an opt-in model: subsystems are attached with lab.add(subsystem),
lab.add("name") (looks up laguna.registry and builds it from config), or
lab.add_all() (every subsystem whose section is present in the loaded config).
This avoids hardcoding hardware assumptions in the core.
"""
from contextlib import contextmanager
from pathlib import Path
from typing import TYPE_CHECKING, Any, Collection, Dict, Iterator, List, Optional
import json
import logging
import math
import threading
import time

from .config import Config
from .frames import FrameRegistry
from .run_context import RunContext
from .safety import (
    DEFAULT_SENTINELS,
    CallableTrigger,
    SafetyMonitor,
    SafetyState,
    SafetyTier,
    SentinelFileTrigger,
)
from .timing import CheckpointStore, EventLog, ExperimentClock, Scheduler

if TYPE_CHECKING:
    from .rangefinder import OD2000Rangefinder, WTT12LRangefinder
    from .robot.macron.controller import GantryController
    from .robot.macron.move_handle import MoveHandle
    from .robot.macron.profiler import ProfileResult

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
)
logger = logging.getLogger(__name__)

#: Third-party libraries pinned to WARNING even under debug=True — "debug my
#: code", not "debug every dependency's own chatter" (matches the existing
#: paramiko silencing precedent in laguna.experiment.runner.setup_run()).
_THIRD_PARTY_LOGGERS = ("paramiko", "paramiko.transport")

#: Tags a FileHandler as this class's own operational-log handler, so a
#: later FlumeLab construction in the same process (a REPL session, a test
#: suite) can find and remove the previous one instead of piling up
#: duplicate handlers that each keep writing to an old run's log file.
_OPERATIONAL_LOG_HANDLER_ATTR = "_laguna_operational_log"


class FlumeLab:
    """Main orchestrator for the flume lab robotic system.

    Creates a timing backbone immediately; hardware subsystems are registered
    explicitly via ``lab.add(subsystem)``.

    Attributes:
        clock: Experiment clock (wall time + runtime).
        scheduler: Action scheduler tied to the experiment clock.
        event_log: Append-only CSV event log.
        gantry: Registered gantry controller when present.
        od2000: Registered OD2000 rangefinder when present.
        wtt12l: Registered WTT12L rangefinder when present.
    """

    gantry: "GantryController"
    od2000: "OD2000Rangefinder"
    wtt12l: "WTT12LRangefinder"

    def __init__(
        self,
        config_file: Optional[str] = None,
        simulate: bool = False,
        speed_factor: Optional[float] = None,
        debug: bool = False,
    ) -> None:
        """Initialize FlumeLab.

        Args:
            config_file: Path to YAML configuration file.
            simulate: If True, rehearse with no hardware attached (see
                laguna.simulation for details on what is and is not simulated).
            speed_factor: Experiment seconds per real second. Only applies when
                simulate=True; accelerating live hardware is not supported.
            debug: If True, set all laguna loggers to DEBUG level, overriding
                individual subsystem log_level config.

        Raises:
            ValueError: If speed_factor is provided without simulate=True.
        """
        logger.info("Initializing FlumeLab system...")

        self.config = Config(config_file=config_file)

        #: Rehearsal mode. The scheduler, clock, event log, manifest, frames,
        #: survey planner and safety verbs are all real — only the wire is
        #: simulated. See laguna.simulation for what this can and cannot
        #: catch.
        self.simulate = simulate
        #: Experiment seconds per real second. Only honoured with
        #: simulate=True: accelerating a run that is driving real hardware
        #: would just make the schedule outrun the machine.
        self.speed_factor = float(speed_factor or 1.0)
        if speed_factor and not simulate:
            raise ValueError(
                "speed_factor only applies to simulate=True. Real hardware "
                "cannot be sped up — a gantry takes as long as it takes — so "
                "accelerating a live run would just make the schedule outrun "
                "the machine."
            )
        if simulate:
            from .simulation import simulate_config

            self.config.config_dict = simulate_config(self.config.config_dict)
            # simulate_config() drops sections with no simulated backend
            # (everything but gantry/gocator) from config_dict outright —
            # explicit_sections must lose them too, or add_all() would try
            # to build a real weir/flow/gauge/camera controller against
            # real hardware during what is supposed to be a hardware-free
            # rehearsal (see laguna.simulation's module docstring).
            self.config.explicit_sections &= set(self.config.config_dict.keys())
            logger.warning(
                "SIMULATION MODE — no hardware will be contacted. Structural "
                "mistakes (schedules, survey extents, missing config) surface; "
                "physical ones (mounting signs, unreachable targets) do not."
            )
            if self.speed_factor != 1.0:
                logger.warning(
                    "Clock running at %.0fx — a %.0f-second experiment finishes "
                    "in %.1f real seconds.",
                    self.speed_factor, 3600.0, 3600.0 / self.speed_factor,
                )

        # Instrument mounts + the experiment's reference frame. Always
        # present; an absent 'frames:' section yields identity transforms and
        # zero offsets, so a rig without one behaves exactly as before.
        # See laguna.frames.
        self.frames = FrameRegistry.from_config(self.config.get_value("frames"))

        # Safety lifecycle — see laguna.safety. The monitor is created here
        # but stays idle until watch_for_estop() adds triggers and starts it.
        self._safety_state = SafetyState.RUNNING
        # Guards escalating _safety_state: pause/end_run/estop can now run
        # concurrently (each safety-monitor trip gets its own thread), and a
        # pause finishing after an estop must not set the state back to
        # PAUSED.
        self._state_lock = threading.Lock()
        self.safety_monitor = SafetyMonitor(on_trip=self._on_safety_trigger)

        # Ties this run's outputs together and records the piecewise
        # runtime<->wall mapping. run_dir defaults to ./runs; set it to null to
        # leave every subsystem writing to its own default directory — see
        # laguna.run_context.
        self.run = RunContext(
            root=self.config.get_value("timing.run_dir"),
            speed_factor=self.speed_factor,
        )

        #: Global troubleshooting switch. True sets every laguna.* logger
        #: (including each subsystem's own — overriding its individual
        #: log_level config, see laguna.subsystem_logging) to DEBUG, which
        #: is where tessellated motion segments and other low-level detail
        #: surface; third-party libraries stay pinned to WARNING regardless.
        #: False leaves each subsystem's own log_level in charge, as today.
        self.debug = debug
        self._configure_operational_log()

        # Timing subsystem — always present
        self.clock = ExperimentClock(speed_factor=self.speed_factor)
        # Observe every pause/resume, whoever caused it. Scheduler.stop()
        # pauses the clock directly, so recording only in FlumeLab.pause()
        # silently missed those intervals and left the saved timeline wrong.
        self.clock.on_pause = self.run.paused
        self.clock.on_resume = self.run.resumed
        event_log_path = Path(self.config.get_value("timing.event_log", "./experiment_events.csv"))
        if self.simulate:
            # A rehearsal must never be able to land in the same file as a
            # real experiment's archival record — this file ships as
            # metadata alongside published data, so a simulated row mixed
            # in undetected would be a real data-integrity problem.
            # Suffixed unconditionally, even if timing.event_log was set
            # explicitly, since the same config file is often reused
            # for both a real run and a rehearsal of it.
            event_log_path = event_log_path.with_name(
                f"{event_log_path.stem}_simulated{event_log_path.suffix}"
            )
        self.event_log = EventLog(str(event_log_path))
        if self.simulate:
            # Belt-and-suspenders alongside the filename split above: even
            # if this file's contents end up copied/merged elsewhere, the
            # row itself still says what it is.
            self.event_log.log(
                0.0, "flume_lab", "simulate_mode",
                notes=f"rehearsal — no hardware contacted; speed_factor={self.speed_factor}",
            )
        self.scheduler = Scheduler(clock=self.clock, event_log=self.event_log)
        self.scheduler.gate = self._scheduler_gate

        # Locks shared across schedule_action() registrations that opt into
        # the same exclusive_with tag, so two differently-named scheduled
        # actions (e.g. a gocator scan and a camera capture) can be made
        # mutually exclusive without introducing their own coordination —
        # see laguna.experiment.runner.schedule_action(). Keyed by tag,
        # created lazily; a plain dict is fine here despite the scheduler's
        # own actions running in separate threads, since CPython dict
        # get/setdefault is already atomic under the GIL for this access
        # pattern (no read-modify-write race: setdefault either finds an
        # existing Lock or atomically inserts the new one).
        self._exclusion_locks: Dict[str, threading.Lock] = {}

        # Registry for opt-in hardware subsystems
        self._subsystems: Dict[str, Any] = {}

        self._duration: Optional[float] = None   # set by start(), used by resume()
        self._taking_gantry = 0  # see _gantry_from_pendant()

        # Set by every safety verb (pause/end_run/estop) via _escalate_state().
        # A spin-up wait (see _spin_up) sleeps on it, so a verb called during
        # the lag ends the wait at once instead of after the full lag.
        self._spinup_abort = threading.Event()
        # Bumped by every safety verb alongside the event. start()'s spin-up
        # thread compares it with the value it began under: a pause + resume()
        # during its pre-roll clears the event, so the event alone would let
        # that thread wait out a second lag and release the clock beside resume().
        self._spinup_gen = 0
        #: Counts stops and estops only, so a rearm() can't hide one.
        self._run_halt_count = 0
        # The thread whose spin-up is current (start()'s, or the latest
        # resume()). Only it may re-send a verb after being abandoned: a late
        # pause() from an older one would stop the pump a newer resume() had
        # just restarted, and the run would collect data with no flow.
        self._spinup_owner: Optional[threading.Thread] = None
        # Held while re-sending and while taking ownership. Safety verbs never
        # take it, so an estop cannot queue behind it.
        self._spinup_resend_lock = threading.Lock()
        #: The CheckpointStore for the current experiment() block — mark
        #: completed events with ``lab.checkpoint.mark_complete(...)``.
        self.checkpoint: Optional[CheckpointStore] = None
        self._start_wall: Optional[float] = None  # wall time of lab.start()
        self.is_running = False
        logger.info("FlumeLab timing backbone ready — add subsystems via lab.add()")

    def _configure_operational_log(self) -> None:
        """Configure the operational log tier for this run.

        Wires up connections and broad motion at INFO, low-level detail at
        DEBUG. Persisted under the run directory (run.root/run.run_id/laguna.log)
        when configured, terminal-only otherwise. Distinct from the terse,
        archival event_log CSV (see laguna.subsystem_logging for details).
        """
        from .subsystem_logging import set_global_debug

        # Always set explicitly (never leave the prior value) — a REPL or
        # test suite constructing FlumeLab(debug=True) then FlumeLab()
        # again in the same process must not leave DEBUG stuck from the
        # first instance. NOTSET defers back to root's basicConfig(INFO).
        # Third-party loggers are only ever pinned quieter here, never
        # reset — debug=False must not clobber a level some other code
        # (e.g. runner.py's verbose_cameras handling) already configured.
        root_logger = logging.getLogger("laguna")
        root_logger.setLevel(logging.DEBUG if self.debug else logging.NOTSET)
        if self.debug:
            for noisy in _THIRD_PARTY_LOGGERS:
                logging.getLogger(noisy).setLevel(logging.WARNING)
        set_global_debug(self.debug)

        for handler in list(root_logger.handlers):
            if getattr(handler, _OPERATIONAL_LOG_HANDLER_ATTR, False):
                root_logger.removeHandler(handler)
                handler.close()

        if self.run.root is not None:
            log_path = self.run.root / self.run.run_id / "laguna.log"
            log_path.parent.mkdir(parents=True, exist_ok=True)
            handler = logging.FileHandler(log_path)
            handler.setFormatter(logging.Formatter(
                "%(asctime)s - %(name)s - %(levelname)s - %(message)s"
            ))
            setattr(handler, _OPERATIONAL_LOG_HANDLER_ATTR, True)
            root_logger.addHandler(handler)
            logger.info("Operational log: %s", log_path)

    # ------------------------------------------------------------------
    # Opt-in subsystem registration
    # ------------------------------------------------------------------

    def __getattr__(self, name: str) -> Any:
        """Return a registered subsystem by name when accessed as an attribute."""
        if name.startswith("_"):
            raise AttributeError(name)
        subsystem = self._subsystems.get(name)
        if subsystem is None:
            raise AttributeError(f"{type(self).__name__!r} object has no attribute {name!r}")
        return subsystem

    def add(self, subsystem: Any) -> "FlumeLab":
        """Register a hardware subsystem by its ``subsystem_name`` attribute.

        The subsystem is stored both in ``self._subsystems`` (keyed by name)
        and as a direct attribute (``self.<subsystem_name>``), making
        ``lab.cameras``, ``lab.gantry``, etc. work naturally. Subsystems
        exposing ``attach_event_log()`` (see laguna.subsystem_logging) are
        wired to this lab's event_log/clock automatically, so they can log
        their own key actions without the caller doing it by hand. Those
        exposing ``attach_lab()`` (the joystick, which halts the whole rig)
        are handed this lab.

        Args:
            subsystem: Either a built object with a ``subsystem_name`` class
                       or instance attribute (e.g. CameraManager,
                       GantryController), or a registry name (e.g.
                       ``"gantry"``, see laguna.registry.SUBSYSTEM_REGISTRY)
                       to build via that class's ``from_config(self.config)``.

        Idempotent: re-adding the same instance, or a registry name that is
        already registered, is a no-op. Registering a *different* instance
        under a taken name raises rather than replacing — the replacement
        would be a fresh, unconnected handle to hardware the old one may
        still hold (e.g. the gantry's exclusive serial port), orphaning the
        live one and making a second ``connect()`` possible.

        Returns:
            self — so calls can be chained: ``lab.add(cam).add("gantry")``

        Raises:
            ValueError: If the subsystem has no ``subsystem_name``, is an
                unknown registry name, or a different subsystem is already
                registered under the same name.
        """
        if isinstance(subsystem, str):
            from .registry import SUBSYSTEM_REGISTRY

            if subsystem in self._subsystems:
                logger.info("Subsystem '%s' already registered — add() is a no-op", subsystem)
                return self

            subsystem_cls = SUBSYSTEM_REGISTRY.get(subsystem)
            if subsystem_cls is None:
                raise ValueError(
                    f"{subsystem!r} is not in laguna.registry.SUBSYSTEM_REGISTRY; "
                    "pass a built subsystem instance instead, or add it to the registry."
                )
            subsystem = subsystem_cls.from_config(self.config)

        name = getattr(subsystem, "subsystem_name", None)
        if not name:
            raise ValueError(
                f"{type(subsystem).__name__} has no 'subsystem_name' attribute; "
                "cannot register as a FlumeLab subsystem."
            )
        existing = self._subsystems.get(name)
        if existing is subsystem:
            logger.info("Subsystem '%s' already registered — add() is a no-op", name)
            return self
        if existing is not None:
            raise ValueError(
                f"A different subsystem is already registered as {name!r}; "
                "replacing it would orphan the live handle. Disconnect it and "
                "build a new FlumeLab instead."
            )
        # Validated here, at setup, so a typo'd lag fails before a run
        # rather than partway through a resume.
        self._resume_lag_s(name, subsystem)
        self._subsystems[name] = subsystem
        setattr(self, name, subsystem)
        if hasattr(subsystem, "attach_event_log"):
            subsystem.attach_event_log(self.event_log, self.clock)
        if hasattr(subsystem, "attach_lab"):
            subsystem.attach_lab(self)
        logger.info("Registered subsystem '%s' (%s)", name, type(subsystem).__name__)
        return self

    def get_subsystem(self, name: str) -> Any:
        """Return the subsystem registered as ``name``, or None."""
        return self._subsystems.get(name)

    def add_all(self) -> "FlumeLab":
        """Add every subsystem whose config section was explicitly present in the YAML.

        Opt-in follows ``self.config.explicit_sections`` (set by
        ``Config.load_from_file()``), not ``config_dict`` — ``_get_defaults()``
        populates every section unconditionally, so config_dict alone can't
        tell "explicitly configured" from "just the default." Section names
        with no registry entry (e.g. ``timing``, ``frames``) are skipped.

        Returns:
            self — so calls can be chained: ``lab.add_all().connect_all()``
        """
        from .registry import SUBSYSTEM_REGISTRY

        for name in sorted(self.config.explicit_sections):
            if name in SUBSYSTEM_REGISTRY:
                self.add(name)
        return self

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def connect_all(self) -> bool:
        """Establish connections to all registered subsystems.

        Calls ``connect()`` or ``start()`` on each subsystem if the method
        exists, and collects failures.

        Returns:
            True if all connections successful, False if any failed.
        """
        logger.info("Connecting to all subsystems...")
        ok = True

        for name, subsystem in self._subsystems.items():
            # Prefer connect(); fall back to start() for camera-style APIs.
            connector = getattr(subsystem, "connect", None) or getattr(subsystem, "start", None)
            if connector is None:
                continue
            if not connector():
                logger.warning("Failed to connect subsystem '%s'", name)
                ok = False

        if ok:
            logger.info("All subsystems connected successfully")
        return ok

    def disconnect_all(self) -> None:
        """Disconnect all registered subsystems.

        Also closes out the run manifest if one was opened by start() and
        not already closed — this is the guaranteed conclusion point for
        the start()/resume() REPL flow and for run_blocking() (which calls
        this in a finally block), unlike experiment(), which closes its own
        run in the context manager's exit.
        """
        logger.info("Disconnecting all subsystems...")
        # The pendant first: it stops a step in progress and restores soft
        # limits, which needs the gantry's link still open.
        for _, subsystem in sorted(self._subsystems.items(), key=lambda item: item[0] != "joystick"):
            disconnector = getattr(subsystem, "disconnect", None) or getattr(subsystem, "stop", None)
            if disconnector:
                disconnector()
        self.is_running = False
        if self.run.started_wall is not None and self.run.ended_wall is None:
            self.run.ended()
        logger.info("All subsystems disconnected")

    # ------------------------------------------------------------------
    # Experiment context manager
    # ------------------------------------------------------------------

    @contextmanager
    def experiment(
        self,
        resume: bool = False,
        checkpoint_file: Optional[str] = None,
    ) -> Iterator[ExperimentClock]:
        """Context manager that starts and stops the clock and logs experiment boundaries.

        Yields the ExperimentClock so the caller can call clock.wait_until(),
        clock.elapsed(), etc. directly inside the with-block. A CheckpointStore
        is created automatically.

        Refuses unless the rig is RUNNING, for the same reason as
        :meth:`start`: the clock would run while every scheduled action was
        refused. A refusal starts nothing and leaves an existing checkpoint
        file where it is, unless the halt lands while the checkpoint is being
        opened: with ``resume=False`` the old file is then already renamed to
        ``.bak`` (never deleted). Like start(), it also refuses once a run
        has begun on this FlumeLab, even a finished one.

        Args:
            resume: If True, reload a previous checkpoint file rather than
                starting fresh.
            checkpoint_file: Override the path from config
                (timing.checkpoint_file).

        Yields:
            ExperimentClock: The experiment's clock for this run. The
            checkpoint store is ``lab.checkpoint`` — it used to be created
            and then dropped, so nothing could ever record into it.

        Raises:
            RuntimeError: If the rig is PAUSED, STOPPED or ESTOPPED, a run has
                already begun on this FlumeLab, or the gantry could not be
                taken back from the pendant (see :meth:`resume`).
        """
        # Everything that can refuse comes before the CheckpointStore, which
        # moves an existing checkpoint aside.
        refusal = self._start_refusal("lab.experiment()")
        if refusal is not None:
            raise RuntimeError(refusal)
        cp_path = checkpoint_file or self.config.get_value(
            "timing.checkpoint_file", "./experiment_checkpoint.json"
        )
        with self._gantry_from_pendant():
            self._confirm_soft_limits()
            self.checkpoint = CheckpointStore(cp_path, resume=resume)
            # Checked again with the clock started under the same lock hold, for
            # a halt that landed meanwhile; see start().
            with self._state_lock:
                refusal = self._start_refusal("lab.experiment()")
                if refusal is not None:
                    raise RuntimeError(refusal)
                self.clock.start()
        self.run.started()
        self.event_log.log(
            0.0, "flume_lab", "experiment_start", notes=f"run_id={self.run.run_id}"
        )
        try:
            yield self.clock
        finally:
            self.clock.stop()
            self.run.ended()
            self.event_log.log(
                self.clock.elapsed(), "flume_lab", "experiment_stop",
                notes=f"run_id={self.run.run_id}",
            )
            self.event_log.close()

    # ------------------------------------------------------------------
    # Status / safety
    # ------------------------------------------------------------------

    def get_system_status(self) -> Dict[str, Any]:
        """Return a snapshot of all subsystem states.

        Each registered subsystem is queried via ``get_status()`` if available;
        otherwise a minimal ``{'registered': True}`` placeholder is used.
        The timing backbone is always included.
        """
        wall, runtime = self.clock.now()
        status: Dict[str, Any] = {
            "timing": {
                "clock_running": self.clock.is_running and not self.clock.is_paused,
                "clock_paused": self.clock.is_paused,
                "runtime_s": runtime,
                "wall_time": wall,
            },
        }
        for name, subsystem in self._subsystems.items():
            getter = getattr(subsystem, "get_status", None)
            status[name] = getter() if getter else {"registered": True}
        return status

    def start(self, duration: float) -> threading.Thread:
        """Start the experiment clock and scheduler in a background thread.

        If any subsystem has a ``resume_lag_s`` (see :meth:`resume`), the
        clock starts frozen at T=0. The scheduler thread first fires those
        subsystems' T=0 actions (the pump's setpoint), waits out the longest
        lag, and only then releases the clock, so runtime 0 is when the
        slowest subsystem is up. A pause/stop/estop during the wait ends it
        with the clock still frozen at 0; :meth:`resume` carries on from there.

        Refuses unless the rig is RUNNING. On a halted rig every scheduled
        action is refused, so a run started there would let experiment time
        pass and collect nothing. It never resumes the rig itself: that stays
        a human's explicit call. Nothing is started or written by a refusal,
        so start() can be called again once the rig is resumed.

        A FlumeLab holds one run (one run_id, one clock, one schedule), so
        this also refuses once a run has begun on it, even a finished one.
        For the next run, disconnect_all() and create a new FlumeLab.

        Args:
            duration: How long to run the scheduler, in experiment-time seconds.
                Stored so that resume() with no arguments continues for the
                remaining time.

        Returns:
            The scheduler thread (daemon). Call lab.stop() to pause early.
            When the duration expires the scheduler first waits for actions still
            in flight (a scan, a capture) to finish, then the run ends itself via
            end_run() so the pump stops and the flow valves close without further
            action. A pause/stop/estop during that wait cancels the auto-end.

        Raises:
            RuntimeError: If the rig is PAUSED, STOPPED or ESTOPPED, a run has
                already begun on this FlumeLab, or the gantry could not be
                taken back from the pendant (see :meth:`resume`).
        """
        # Before the gantry is taken: a refusal must not end manual mode.
        refusal = self._start_refusal("lab.start()")
        if refusal is not None:
            raise RuntimeError(refusal)
        lagged = self._lagged_subsystems()
        # Checked again and started under one lock hold: a halt landing first is
        # refused here, and one landing later finds a running clock to freeze
        # and changes _spinup_gen, which tells the scheduler thread to stand
        # down. File writes and the gantry stay outside, so an estop never
        # queues behind them.
        with self._gantry_from_pendant():
            self._confirm_soft_limits()
            with self._state_lock:
                refusal = self._start_refusal("lab.start()")
                if refusal is not None:
                    raise RuntimeError(refusal)
                self._spinup_abort.clear()
                gen = self._spinup_gen
                self._duration = duration
                self._start_wall = time.time()
                self.clock.start()
        self.run.started()
        if lagged:
            self.clock.pause()
        self.event_log.log(
            0.0, "flume_lab", "experiment_start", notes=f"run_id={self.run.run_id}"
        )
        thread = threading.Thread(
            target=self._run_scheduled,
            args=(duration, lagged, gen),
            kwargs={"on_complete": self._on_run_complete},
            daemon=True,
            name="scheduler-main",
        )
        self._spinup_owner = thread
        thread.start()
        logger.info("Experiment started for %.0f seconds.", duration)
        logger.info("  lab.stop()          — pause")
        logger.info("  lab.resume(N)       — resume for N more seconds")
        logger.info("  lab.disconnect_all() — clean shutdown when finished")
        return thread

    @property
    def taking_gantry(self) -> bool:
        """True while start() or resume() is under way: the pendant must keep off."""
        return self._taking_gantry > 0

    @contextmanager
    def _gantry_from_pendant(self) -> Iterator[None]:
        """End the pendant's manual mode, and keep it ended for the block.

        A pendant step still running when the schedule starts would make its
        first gantry action fail as "busy", losing that scan.

        Raises:
            RuntimeError: The step did not stop, or soft limits could not be
                confirmed restored.
        """
        self._taking_gantry += 1
        try:
            joystick = self._subsystems.get("joystick")
            if joystick is not None:
                joystick.release()
            yield
        finally:
            self._taking_gantry -= 1

    def _confirm_soft_limits(self) -> None:
        """Put back soft limits switched off by anyone; scheduled moves are refused without.

        Raises:
            RuntimeError: They could not be confirmed.
        """
        gantry = self._subsystems.get("gantry")
        if getattr(gantry, "soft_limits_overridden", False) is True and not gantry.restore_soft_limits():
            raise RuntimeError("soft limits are off and could not be confirmed restored")

    def _start_refusal(self, entry_point: str) -> Optional[str]:
        """Why a run must not begin, with what to call instead; None if it may.

        Args:
            entry_point: The call being refused, named in the recovery advice.
        """
        state = self._safety_state
        # experiment() stops the clock on exit, so the clock alone would let a
        # second run in to overwrite this run's start time in run.json.
        begun = self.clock.is_running or self.run.started_wall is not None
        over = state is SafetyState.STOPPED or self.run.ended_wall is not None
        new_run = "For a new run, call lab.disconnect_all() and create a new FlumeLab."
        if state is SafetyState.RUNNING:
            if begun:
                return f"Cannot start: a run has already begun on this FlumeLab. {new_run}"
            return None
        if begun and over:
            return f"Cannot start: the rig is {state.name} and its run is over. {new_run}"
        if state is SafetyState.PAUSED:
            recovery = "lab.resume()"
        else:
            recovery = "lab.rearm() and then lab.resume()"
        if begun:
            return (
                f"Cannot start: the rig is {state.name} partway through a run. "
                f"Call {recovery} to continue it. {new_run}"
            )
        return (
            f"Cannot start: the rig is {state.name}, so no scheduled action would "
            f"run and no data would be collected. Call {recovery}, then {entry_point} again."
        )

    def _resume_lag_s(self, name: str, subsystem: Any) -> float:
        """Spin-up time, in seconds, `subsystem` needs before runtime may count.

        Read from the subsystem's own ``resume_lag_s`` attribute if it has
        one, else from ``resume_lag_s`` in its config section; 0 if neither.

        Raises:
            ValueError: If the value is not a finite number >= 0.
        """
        lag = getattr(subsystem, "resume_lag_s", None)
        if lag is None:
            try:
                lag = self.config.get(name).get("resume_lag_s")
            except (KeyError, AttributeError):
                lag = None
        if lag is None:
            return 0.0
        try:
            value = float(lag)
        except (TypeError, ValueError):
            value = math.nan
        if not math.isfinite(value) or value < 0:
            raise ValueError(
                f"{name}.resume_lag_s must be a finite number of seconds >= 0, got {lag!r}"
            )
        return value

    def _lagged_subsystems(self) -> Dict[str, float]:
        """Subsystems with a nonzero ``resume_lag_s``, mapped to that lag."""
        lags = {n: self._resume_lag_s(n, s) for n, s in self._subsystems.items()}
        return {n: lag for n, lag in lags.items() if lag > 0}

    def _spin_up(self, lagged: Dict[str, float]) -> bool:
        """Wait out the longest lag in `lagged`; False if a safety verb cut it short.

        The wait is wall time, not runtime, by design: the clock is frozen
        for it, and a pump takes as long to spin up in a fast rehearsal as in
        a real run. Because the clock is paused, none of it counts as
        experiment time.
        """
        lag = max(lagged.values())
        names = ", ".join(f"{n}={lagged[n]:g}s" for n in sorted(lagged))
        logger.info("Waiting %.1fs for spin-up (%s) before the clock runs...", lag, names)
        self.event_log.log(
            self.clock.elapsed(), "flume_lab", "spinup_wait", notes=f"{lag:g}s ({names})"
        )
        if self._spinup_abort.wait(lag):
            self._abandon_spin_up(lagged)
            return False
        return True

    def _abandon_spin_up(self, lagged: Dict[str, float]) -> None:
        """Record an interrupted spin-up and re-quiesce what it had started.

        A pause/stop/estop landing while the lagged subsystems' resume() was
        still running is only seen afterwards, so that verb may have reached
        a subsystem before its resume() did. Re-sending the verb matching
        the current state makes sure the pump is not left running under a
        rig that reports itself halted.
        """
        with self._spinup_resend_lock:
            if self._spinup_owner not in (None, threading.current_thread()):
                logger.info("A newer resume() owns the spin-up; not re-sending any verb.")
                return
            state = self._safety_state
            verb = {SafetyState.ESTOPPED: "estop", SafetyState.STOPPED: "stop"}.get(state, "pause")
            logger.warning(
                "Spin-up interrupted (rig is %s); re-sending %s() to %s. The clock stays "
                "frozen at %.1fs.", state.name, verb, ", ".join(sorted(lagged)), self.clock.elapsed(),
            )
            self.event_log.log(
                self.clock.elapsed(), "flume_lab", "spinup_aborted",
                notes=f"rig {state.name} during spin-up of {', '.join(sorted(lagged))}; clock not started",
            )
            self._for_each_subsystem(verb, only=lagged)

    def _spin_up_halted(self) -> Optional[str]:
        """Reason a spin-up must stop, or None; also the gate for resume()'s pre-roll."""
        if self._spinup_abort.is_set():
            return "a pause/stop/estop arrived during spin-up"
        if self._safety_state.severity > SafetyState.PAUSED.severity:
            return f"rig is {self._safety_state.name}"
        return None

    def _release_clock(self, lagged: Dict[str, float]) -> bool:
        """Restart the clock after a spin-up unless a safety verb has landed.

        The clock is restarted outside ``_state_lock`` (its resume hook
        writes a file, and an estop must never queue behind that), so the
        verdict is re-checked afterwards and the clock re-frozen if a verb
        landed in between.

        Returns:
            True if the clock is running; False if the spin-up was abandoned.
        """
        halted = self._spin_up_halted()
        if halted is None and self.clock.is_running and self.clock.is_paused:
            self.clock.resume()
            halted = self._spin_up_halted()
            if halted is not None:
                self.clock.pause()
        if halted is not None:
            self._abandon_spin_up(lagged)
            return False
        return True

    def _resume_lagged(self, lagged: Dict[str, float]) -> bool:
        """Bring the lagged subsystems up for resume(), then wait out the lag.

        A lagged subsystem that never got its T=0 action (an aborted
        start()) is given that action instead of resume(): it was never
        running, so there is no setpoint for resume() to restore, and it
        would otherwise start at whatever the drive last held.

        Returns:
            True if the lag elapsed with every subsystem up; False if it was
            abandoned or a subsystem failed, leaving the rig PAUSED with the
            clock frozen.
        """
        now = self.clock.elapsed()
        due = self.scheduler.pending(lagged, up_to=now)
        notes: Dict[str, str] = {}
        failed = self._for_each_subsystem("resume", only=set(lagged) - due, notes=notes)
        # Every resume() returns None on success and a note on a problem, so
        # any note from a lagged subsystem counts: starting the clock with no
        # flow is unrepeatable lost data, a retry costs a few seconds.
        problems = [f"{n}.resume() raised" for n in failed]
        problems += [f"{n}: {note}" for n, note in notes.items()]
        if due and not problems:
            problems += self.scheduler.preroll(due, up_to=now, gate=self._spin_up_halted)
        if problems:
            if self._spin_up_halted() is not None:
                self._abandon_spin_up(lagged)
                return False
            detail = "; ".join(problems)
            logger.error(
                "Spin-up failed (%s); staying PAUSED with the clock frozen. Fix it and "
                "call resume() again.", detail,
            )
            self.event_log.log(
                self.clock.elapsed(), "flume_lab", "spinup_failed", result="error", notes=detail
            )
            self._for_each_subsystem("pause", only=lagged)
            return False
        return self._spin_up(lagged)

    def _run_scheduled(
        self,
        duration: float,
        lagged: Dict[str, float],
        gen: int = 0,
        on_complete: Optional[Any] = None,
    ) -> None:
        """Body of start()'s scheduler thread: spin-up first if any, then the schedule.

        `gen` is ``_spinup_gen`` as start() saw it. If a safety verb has landed
        since, whoever called it owns the way forward (resume() runs its own
        spin-up and schedule), so this thread returns rather than race it.
        """
        try:
            if self._spinup_gen != gen:
                return
            if lagged:
                problems = self.scheduler.preroll(lagged)
                if self._spinup_gen != gen:
                    return
                if problems:
                    self.escalate("pre-roll failed before T=0: " + "; ".join(problems))
                    return
                if not self._spin_up(lagged):
                    return
                if self._spinup_gen != gen:
                    return
                if not self._release_clock(lagged):
                    return
            self.scheduler.run(
                duration, on_complete=on_complete,
                cancelled=lambda: self._spinup_gen != gen,
            )
        except Exception as exc:
            # Otherwise the thread dies silently with the pump possibly on
            # and the rig still reporting RUNNING.
            logger.exception("Scheduler thread failed")
            self.escalate(f"scheduler thread failed: {exc}")

    def _on_run_complete(self) -> None:
        """Scheduler callback when the duration expires naturally.

        Ends the run so the pump stops and the gantry and weir are quiesced,
        rather than leaving them running after the schedule has finished.
        The summary prints regardless of whether end_run() succeeds.
        """
        try:
            try:
                self.end_run(reason="duration elapsed")
            except BaseException:
                # Nobody is watching the scheduler thread: if the orderly stop
                # failed, make the rig safe the hard way rather than leave the
                # pump running with the schedule over.
                logger.exception("end_run() failed at end of run; escalating to estop")
                self.estop(reason="end_run failed at end of run")
        finally:
            self.print_summary()

    def print_summary(self) -> None:
        """Print a summary of the current run to stdout.

        Called automatically when the scheduled duration expires. Can also be
        called manually at any point during or after a run. The header says
        where the run stands (in progress, paused, ended, e-stopped), and
        the event counts and captures cover only this run: the event log
        appends across runs, so rows from before start() are left out.
        """
        import csv as _csv
        from datetime import datetime

        runtime = self.clock.elapsed()
        start_str = (
            datetime.fromtimestamp(self._start_wall).strftime("%Y-%m-%d %H:%M:%S")
            if self._start_wall else "unknown"
        )

        # Parse the event log for counts and capture paths, for this run only
        since = self._start_wall if self._start_wall else float("inf")
        event_counts: Dict[tuple, int] = {}
        capture_paths: list = []
        try:
            with open(self.event_log._path, newline="") as f:
                for row in _csv.DictReader(f):
                    try:
                        if float(row.get("wall_time_unix", "")) < since:
                            continue
                    except ValueError:
                        continue
                    sub = row.get("subsystem", "")
                    evt = row.get("event_type", "")
                    if sub in ("flume_lab", "scheduler"):
                        continue
                    event_counts[(sub, evt)] = event_counts.get((sub, evt), 0) + 1
                    if sub in ("pi_cameras", "dslr_cameras") and evt == "capture":
                        # log_event() puts file= in notes, not result.
                        detail = f'{row.get("notes", "")} {row.get("result", "")}'
                        for part in detail.split():
                            if part.startswith("file="):
                                capture_paths.append((sub, part[len("file="):]))
        except Exception:
            pass

        title = {
            SafetyState.RUNNING: "Run In Progress",
            SafetyState.PAUSED: "Run Paused",
            SafetyState.STOPPED: "Run Ended",
            SafetyState.ESTOPPED: "Run E-Stopped",
        }.get(self._safety_state, f"Run {self._safety_state.name.title()}")
        if self._start_wall is None:
            title = "No Run Started"
        of_total = f" of {self._duration:.0f} s" if self._duration else ""
        sep = "=" * 52
        lines = [
            "",
            sep,
            f"  {title}",
            sep,
            f"  Started   {start_str}",
            f"  Runtime   {runtime:.1f} s{of_total}  ({runtime / 60:.1f} min)",
            f"  Log       {self.event_log._path}",
            "",
            "  Subsystems",
        ]

        for name, subsystem in self._subsystems.items():
            getter = getattr(subsystem, "get_status", None)
            connected = "?"
            detail = ""
            if getter:
                st = getter()
                connected = "connected" if st.get("is_connected", True) else "not connected"
                if name == "pi_cameras" and "hosts" in st:
                    detail = f"  ({', '.join(st['hosts'])})"
            lines.append(f"    {name:<14} {connected}{detail}")

        if event_counts:
            lines.append("")
            lines.append("  Events")
            for (sub, evt), count in sorted(event_counts.items()):
                lines.append(f"    {sub:<16} {evt:<26} {count:>4}×")

        if capture_paths:
            from pathlib import Path as _Path
            by_sub: Dict[str, list] = {}
            for sub, p in capture_paths:
                by_sub.setdefault(sub, []).append(p)
            lines.append("")
            lines.append("  Captures")
            for sub, paths in sorted(by_sub.items()):
                dirs = {str(_Path(p).parent) for p in paths if "/" in p or "\\" in p}
                lines.append(f"    {sub:<16} {len(paths)} images")
                for d in sorted(dirs):
                    lines.append(f"      {d}/")

        lines += [sep, ""]
        print("\n".join(lines), flush=True)

    def stop(self) -> None:
        """Pause the experiment. Delegates to :meth:`pause`.

        This has always been a pause despite the name — it logs
        experiment_pause, halts the scheduler, and leaves hardware connected.
        It used to quiesce only the weir; it now quiesces every subsystem
        that implements pause(), and pauses the clock. Kept as an alias
        because existing scripts and run_blocking() call it.
        """
        self.pause(reason="lab.stop()")

    def resume(self, remaining_s: Optional[float] = None) -> Optional[threading.Thread]:
        """Undo pause() — restart the clock, restore setpoints, resume the schedule.

        The one way back from a pause. Refuses from an estop (that needs
        rearm()) or after end_run() (start a new run instead), and while any
        safety trigger is still asserted — resuming into the condition that
        tripped it is how a second incident happens. It used to restart the
        scheduler unconditionally, which also restarted the clock, straight
        out of an estop.

        If a scheduled run (start()) was in progress, its scheduler restarts
        for the remaining time, or for `remaining_s` if given.

        A subsystem with a nonzero ``resume_lag_s`` (a top-level key in its
        config section, or an attribute on the object) is resumed *first*,
        while the clock stays frozen and the rig stays PAUSED; resume() then
        blocks for the longest such lag so e.g. a pump is at flow before any
        experiment time passes. Everything else resumes with the clock,
        as before. A pause/stop/estop during the wait abandons the resume
        with the clock still frozen. The lag is wall seconds, unaffected by
        the clock's speed factor.

        If the pendant is in manual mode during an experiment, this ends it
        first: a step in progress is stopped and soft limits are restored.
        With no experiment, manual mode stays on: this is also how the
        pendant's Start/Pause gives the wheel back.

        A pause/stop/estop landing at any point while this runs wins: the rig
        stays halted, and whatever had already resumed is halted again.

        Args:
            remaining_s: How long to run the schedule, experiment-seconds.
                Defaults to whatever was left of start()'s duration.

        Returns:
            The restarted scheduler thread, or None if there was no
            schedule to restart or the resume was refused.

        Raises:
            RuntimeError: If the rig is ESTOPPED or STOPPED, or the gantry
                could not be taken back from the pendant, or its soft limits
                could not be restored; the rig then stays paused.
        """
        gen = self._spinup_gen  # any halt from here on voids this resume
        # First, so the state checks below still see a verb that lands during
        # the wait. Without it a resume() right after pause() found the old
        # loop still "running", started none, and reported RUNNING.
        if not self.scheduler.wait_stopped():
            logger.error(
                "Refusing to resume: the previous schedule loop has not exited. "
                "Call resume() again."
            )
            return None
        if self._safety_state is SafetyState.ESTOPPED:
            raise RuntimeError(
                "Cannot resume from an estop — call rearm() instead, once the "
                "condition that tripped it has been cleared."
            )
        if self._safety_state is SafetyState.STOPPED:
            raise RuntimeError(
                "Cannot resume after end_run() — the run is over. Start a new run."
            )
        still = self.safety_monitor.tripped_by()
        if still is not None:
            logger.error(
                "Refusing to resume: safety trigger %r is still asserted. "
                "Clear it first (%s).", still, self.safety_monitor.hint_for(still),
            )
            return None

        if self.clock.is_running or remaining_s is not None:
            with self._gantry_from_pendant():
                return self._resume_from_pause(remaining_s, gen)
        return self._resume_from_pause(remaining_s, gen)

    def _resume_gantry(self) -> bool:
        """Resume the gantry, before the clock: halted, it would fail every scheduled scan.

        Returns:
            False if it did not resume; the lab is then paused again.
        """
        notes: Dict[str, str] = {}
        failed = self._for_each_subsystem("resume", only={"gantry"}, notes=notes)
        if not failed and not notes:
            return True
        detail = notes.get("gantry", "gantry.resume() raised")
        logger.error("Staying PAUSED: the gantry did not resume (%s)", detail)
        self.event_log.log(
            self.clock.elapsed(), "flume_lab", "resume_failed", result="error", notes=detail
        )
        self.pause(reason="the gantry did not resume")
        return False

    def _abandon_resume(self) -> None:
        """Halt everything again after a halt landed while resume() was running.

        That halt may have reached a subsystem before its resume() did, and
        found the clock still frozen before resume() restarted it.
        """
        with self._spinup_resend_lock:
            if self._spinup_owner is not threading.current_thread():
                logger.info("A newer resume() has taken over; not re-sending any verb.")
                return
            state = self._safety_state
            verb = {SafetyState.ESTOPPED: "estop", SafetyState.STOPPED: "stop"}.get(state, "pause")
            logger.warning("resume() void: the rig was halted meanwhile (%s). Halting it again.", state.name)
            if self.clock.is_running and not self.clock.is_paused:
                self.clock.pause()
            self.event_log.log(
                self.clock.elapsed(), "flume_lab", "resume_aborted", notes=f"rig {state.name} during resume()"
            )
            # A gantry that is paused was paused after it resumed. Pausing it
            # twice would look like a second pause, which the pendant's
            # Start/Pause must not undo.
            gantry = self._subsystems.get("gantry")
            paused = verb == "pause" and getattr(gantry, "halted", None) is not None
            self._for_each_subsystem(verb, order=self._ESTOP_ORDER, skip={"gantry"} if paused else ())

    def _resume_from_pause(self, remaining_s: Optional[float], gen: int) -> Optional[threading.Thread]:
        """Body of resume(), once nothing forbids it. `gen` is ``_spinup_gen`` as resume() began."""
        self._confirm_soft_limits()
        logger.info("Resuming from pause...")
        lagged = self._lagged_subsystems()
        with self._spinup_resend_lock, self._state_lock:
            # Re-checked with the abort flag cleared under one lock hold: a
            # halt landing between the checks above and here would otherwise
            # have its signal wiped and the pump restarted.
            if self._spinup_gen != gen:
                logger.error("Refusing to resume: the rig was halted again (%s).", self._safety_state.name)
                return None
            self._spinup_abort.clear()
            self._spinup_owner = threading.current_thread()
        if lagged:
            # The lagged subsystems are running from here on while the rig reports
            # PAUSED. Ctrl-C (KeyboardInterrupt) or any other BaseException must not
            # leave it that way, so quiesce them again before it propagates.
            # The monitor is rearmed first: it latches a fired tier until rearm(),
            # so after a monitor-driven pause a repeat trip during the lag would be ignored.
            try:
                self.safety_monitor.rearm()
                if not self._resume_lagged(lagged):
                    return None
                # Last, so that it stays halted during the spin-up. Not if a
                # halt has landed since, which resuming would undo.
                if "gantry" not in lagged and self._spin_up_halted() is None and not self._resume_gantry():
                    return None
                if not self._release_clock(lagged):
                    # A pause may have landed just before the gantry resumed. Not
                    # if a newer resume() has taken over: the gantry is then its.
                    with self._spinup_resend_lock:
                        if self._spinup_owner is threading.current_thread():
                            self._for_each_subsystem("pause", only={"gantry"})
                    return None
            except BaseException:
                logger.critical("resume() interrupted during spin-up; re-pausing %s.", ", ".join(sorted(lagged)))
                self._for_each_subsystem("pause", only={"gantry", *lagged})
                self.event_log.log(
                    self.clock.elapsed(), "flume_lab", "spinup_aborted",
                    notes="resume() interrupted (exception); lagged subsystems re-paused",
                )
                if self.clock.is_running and not self.clock.is_paused:
                    self.clock.pause()
                raise
        elif not self._resume_gantry():
            return None
        if self._spinup_gen != gen:
            self._abandon_resume()
            return None
        if self.clock.is_running and self.clock.is_paused:
            self.clock.resume()
        self._for_each_subsystem("resume", skip={"gantry", *lagged})
        self.safety_monitor.rearm()
        with self._state_lock:
            halted = self._spinup_gen != gen
            if not halted:
                self._safety_state = SafetyState.RUNNING
        if halted:
            self._abandon_resume()
            return None
        self.event_log.log(self.clock.elapsed(), "flume_lab", "experiment_resume")

        if self.scheduler.is_running or (self._duration is None and remaining_s is None):
            return None
        if remaining_s is None:
            remaining_s = max(0.0, self._duration - self.clock.elapsed())
            logger.info(
                "Resuming schedule for %.1f remaining seconds (%.1fs elapsed of %.1fs total)",
                remaining_s, self.clock.elapsed(), self._duration,
            )
        else:
            logger.info("Resuming schedule for %.1f more seconds...", remaining_s)
        if remaining_s <= 0:
            return None
        return self.scheduler.run_async(
            remaining_s, on_complete=self._on_run_complete, cancelled=lambda: self._spinup_gen != gen
        )

    def _scheduler_gate(self) -> Optional[str]:
        """Scheduler.gate: refuse any firing unless the rig is RUNNING."""
        if self._safety_state is not SafetyState.RUNNING:
            return f"rig is {self._safety_state.name}"
        return None

    # ------------------------------------------------------------------
    # Simple verbs — thin delegates to the richer per-subsystem API, for
    # the most common actions (see laguna.robot.macron.controller.GantryController
    # and laguna.robot.macron.profiler.TopographicProfiler for everything
    # these don't cover).
    # ------------------------------------------------------------------

    def move_to(self, vector: Optional[list] = None, **axes: Optional[float]) -> "MoveHandle":
        """Move the gantry to an absolute position. Non-blocking.

        Thin delegate to ``self.gantry.move_to()``; see GantryController for
        the full vector (``move_to([x, y, z, theta])``) vs. per-axis keyword
        (``move_to(X=100)``) forms. Returns as soon as the move is checked
        and started, so ``lab.pause()`` can be called right away; call
        ``.wait()`` on the result to block until it finishes.

        Args:
            vector: Optional [x, y, z, theta] position vector.
            **axes: Keyword arguments for per-axis positioning (e.g., X=100).

        Returns:
            A MoveHandle for the move in progress.

        Raises:
            RuntimeError: If no 'gantry' subsystem is registered.
        """
        gantry = self._subsystems.get("gantry")
        if gantry is None:
            raise RuntimeError("move_to() requires a 'gantry' subsystem — lab.add(GantryController(...))")
        return gantry.move_to(vector, **axes)

    def place(
        self,
        instrument: str,
        experiment_point: list,
        speed: Optional[float] = None,
        reference_point: Optional[list] = None,
    ) -> "MoveHandle":
        """Move so `instrument` measures at a point in the experiment frame. Non-blocking.

        Counterpart to move_to(): specifies the measurement target rather than
        the robot position. Because each instrument is mounted somewhere
        different, the same experiment point yields a different gantry command
        per instrument, allowing the same scan to be re-run with a different
        sensor. Offsets and the experiment frame come from ``lab.frames``.

        Only the gantry axes that carry the instrument move (see
        ``InstrumentFrame.carried_by``); an instrument on a fixed-height mount
        has its Z, say, left alone, and that component of ``experiment_point``
        is ignored.

        Args:
            instrument: Instrument key, e.g. ``"od2000"``.
            experiment_point: [x, y, z] in experiment coordinates.
            speed: Optional feed rate in mm/s.
            reference_point: Override the instrument's configured
                reference point, in its own frame — see
                ``FrameRegistry.gantry_target_for()``.

        Returns:
            A MoveHandle for the move in progress — see move_to().

        Raises:
            RuntimeError: If no 'gantry' subsystem is registered.
        """
        target = self.frames.gantry_target_for(
            instrument, experiment_point, reference_point=reference_point
        )
        logger.info(
            "place(%s, %s) -> gantry %s",
            instrument, list(experiment_point), [round(v, 3) for v in target],
        )
        # Theta is outside the Cartesian frame model — leave it untouched by
        # using the keyword form rather than a full vector. Axes the instrument
        # is not carried by come back NaN; they are left out of the move
        # entirely, never passed on, so they stay where they are.
        axes = {n: float(v) for n, v in zip("XYZ", target) if v == v}  # v == v: not NaN
        if not axes:
            raise ValueError(f"place({instrument!r}): the instrument is carried by no gantry axis")
        return self.move_to(speed=speed, **axes)

    def acquire_scan(
        self,
        instrument: str,
        start: Optional[list] = None,
        end: Optional[list] = None,
        output: Optional[str] = None,
        feed_rate_mm_s: Optional[float] = None,
        axis: Optional[str] = None,
    ) -> "ProfileResult":
        """Move to `start` (if given) and scan to `end`, saving a topographic profile.

        `start`/`end` are full position vectors, one value per configured
        gantry axis (same order as move_to()'s vector form). A single scan
        pass only moves one axis (see TopographicProfiler.scan()) — pass
        `axis` to name it explicitly, which also skips inferring it from
        `start`/`end`. Inference is fragile against real hardware: even a
        nominally-unmoved axis can read back a few raw units off its prior
        target (coarse mm_per_acp_unit quantization, in particular), which
        inference sees as "differs" and raises on. Prefer `axis` whenever
        the caller already knows it — as SurveyRunner does, from Pass.axis.

        Args:
            instrument: "od2000" or "wtt12l" (alias for "wtt12l_powerprox")
                — selects which rangefinder feeds the scan, and whose
                config section (al1342_host, pdin_port) is used.
            start: Optional full position vector to move to before
                scanning. If omitted, the scan starts from wherever the
                gantry already is.
            end: Full position vector marking where the scan axis should
                stop. Required.
            output: Optional CSV path for the result (renamed from the
                profiler's default auto-timestamped path). If omitted, the
                default output_dir/timestamped path is used.
            feed_rate_mm_s: Scan speed in mm/s. Required — deliberately no
                default, since this drives a real hardware move.
            axis: Configured axis name to scan, e.g. "X". If omitted, it's
                inferred as the single component where `start` and `end`
                differ — see the fragility note above.

        Returns:
            ProfileResult: Path, metadata, and DataFrame; see
                ``laguna.robot.macron.profiler.ProfileResult``.

        Raises:
            RuntimeError: If no 'gantry' subsystem is registered.
            ValueError: If `end` or `feed_rate_mm_s` is missing, `start`/
                `end` don't match the configured axis count, `axis` isn't
                configured, or (without `axis`) they don't differ on
                exactly one axis.
            KeyError: If no config section exists for `instrument`.
        """
        from laguna.robot.macron.profiler import TopographicProfiler
        from laguna.robot.motion_arbiter import DEFAULT_ARBITER

        gantry = self._subsystems.get("gantry")
        if gantry is None:
            raise RuntimeError("acquire_scan() requires a 'gantry' subsystem — lab.add(GantryController(...))")
        if end is None:
            raise ValueError("acquire_scan() requires end=[...]")
        if feed_rate_mm_s is None:
            raise ValueError("acquire_scan() requires feed_rate_mm_s — no default for a hardware move")

        # Held across the pre-position move() and the scan pass itself, not
        # just move_to() individually — a scheduled Gocator scan (which holds
        # the same arbiter via scan_with_gantry()) must not be able to
        # command the gantry in between the two.
        arbiter = getattr(gantry, "arbiter", DEFAULT_ARBITER)
        with arbiter.hold(f"acquire_scan {instrument} -> {end}"):
            if start is not None:
                self.move_to(start)

            axis_names = [a.name for a in gantry._axes]
            if start is None:
                start = [gantry.cmd.get_actual_position(a) for a in gantry._axes]
            if len(start) != len(axis_names) or len(end) != len(axis_names):
                raise ValueError(
                    f"start/end must have {len(axis_names)} values (one per configured axis: {axis_names})"
                )

            if axis is not None:
                if axis not in axis_names:
                    raise ValueError(f"axis {axis!r} is not configured (have {axis_names})")
                scan_axis = next(a for a in gantry._axes if a.name == axis)
                end_mm = end[axis_names.index(axis)]
            else:
                differing = [name for name, s, e in zip(axis_names, start, end) if abs(e - s) > 1e-9]
                if len(differing) != 1:
                    raise ValueError(
                        "acquire_scan() infers the scan axis as the single component where "
                        f"start and end differ; got {len(differing)} differing axes: {differing} "
                        "— pass axis=... explicitly to skip inference"
                    )
                scan_axis = next(a for a in gantry._axes if a.name == differing[0])
                end_mm = end[axis_names.index(differing[0])]

            sensor = "wtt12l_powerprox" if instrument in ("wtt12l", "wtt12l_powerprox") else instrument
            rf_config = self.config.get(instrument)
            gantry_config = self.config.get("gantry")

            gantry_host = gantry_config.get("host")
            if not isinstance(gantry_host, str):
                raise ValueError("gantry.host must be configured as a string")

            gantry_ssh_user = gantry_config.get("ssh_user", "oak")
            if not isinstance(gantry_ssh_user, str):
                raise ValueError("gantry.ssh_user must be configured as a string")

            gantry_ssh_key = gantry_config.get("ssh_key")
            if gantry_ssh_key is not None and not isinstance(gantry_ssh_key, str):
                raise ValueError("gantry.ssh_key must be configured as a string when provided")

            al1342_host = rf_config.get("al1342_host")
            if not isinstance(al1342_host, str):
                raise ValueError("instrument.al1342_host must be configured as a string")

            # profiler.scan() is the actual gantry-touching operation and
            # must stay inside the arbiter hold — see the comment above.
            profiler = TopographicProfiler(
                gantry=gantry,
                pi_host=gantry_host,
                pi_user=gantry_ssh_user,
                pi_key=gantry_ssh_key,
                pdin_port=rf_config.get("pdin_port", 1),
                al1342_host=al1342_host,
                output_dir=str(Path(output).parent) if output else rf_config.get("output_dir", "/tmp"),
                sensor=sensor,
            )
            result = profiler.scan(axis=scan_axis.token(), end_mm=end_mm, feed_rate_mm_s=feed_rate_mm_s)
            # Full commanded gantry position at scan start, not just the
            # travel axis — orient_profile() needs the two static axes to
            # place each sample in 3D, same as SurfaceScan.metadata's
            # gantry_axis/gantry_start_mm does for frames.orient_scan().
            # "start" is already the full per-axis vector this call
            # positioned to.
            result.metadata["gantry_axis"] = scan_axis.name
            result.metadata["gantry_start"] = [
                float(start[axis_names.index(n)]) for n in ("X", "Y", "Z") if n in axis_names
            ]
            # Persist alongside the CSV, not just in memory — orient_profile()
            # needs these to place a scan reloaded from disk in a later
            # session, and the remote agent's own sidecar (already on disk
            # at this point, retrieved above) has no notion of the two
            # static axes at all, only the travel axis's BLC token.
            meta_path = Path(str(result.path).replace(".csv", "_meta.json"))
            try:
                on_disk = json.loads(meta_path.read_text()) if meta_path.exists() else {}
                on_disk["gantry_axis"] = result.metadata["gantry_axis"]
                on_disk["gantry_start"] = result.metadata["gantry_start"]
                meta_path.write_text(json.dumps(on_disk, indent=2))
            except Exception as exc:
                logger.warning(
                    "Could not persist gantry_axis/gantry_start to %s: %s — "
                    "orient_profile() on this scan will need them passed "
                    "explicitly if reloaded in a later session", meta_path, exc,
                )

        if output:
            output_path = Path(output)
            output_path.parent.mkdir(parents=True, exist_ok=True)
            old_meta = Path(str(result.path).replace(".csv", "_meta.json"))
            result.path.replace(output_path)
            if old_meta.exists():
                old_meta.replace(Path(str(output_path).replace(".csv", "_meta.json")))
            result.path = output_path

        return result

    # ------------------------------------------------------------------
    # Safety verbs — see laguna.safety for the three tiers and why they
    # exist. Every loop here is guarded per subsystem: one failing must
    # never stop the rest from being brought to a safe state.
    # ------------------------------------------------------------------

    #: Order for estop: motion first (the thing that can hit someone), then
    #: hydraulics, then everything else. Subsystems not listed follow.
    _ESTOP_ORDER = ("gantry", "weir", "flow")

    @property
    def safety_state(self) -> SafetyState:
        """Where the rig is in the pause/stop/estop lifecycle."""
        return self._safety_state

    def _for_each_subsystem(
        self,
        verb: str,
        order: tuple = (),
        only: Optional[Collection[str]] = None,
        skip: Collection[str] = (),
        notes: Optional[Dict[str, str]] = None,
    ) -> List[str]:
        """Call `verb` on every subsystem that has it, guarded individually.

        Notes returned by a subsystem go to the **event log**, not just the
        Python logger — above all when data was discarded. Silently missing
        scan data can invalidate an experiment as thoroughly as bad data can,
        so it has to land in the one record an analyst reads afterwards.

        Returns the names that raised. Guarding each call individually is the
        fix for the defect where emergency_stop() called stop() unguarded in
        a loop: GocatorScanner.stop() raised when disconnected, aborting the
        loop, so every subsystem registered after it was never stopped.

        `only` restricts the verb to those names; `skip` excludes some. If
        `notes` is given, each returned note is also stored in it by name, for
        a caller that must treat a note as a failure (see _resume_lagged).
        """
        names = list(order) + [n for n in self._subsystems if n not in order]
        names = [n for n in names if (only is None or n in only) and n not in skip]
        failed: List[str] = []
        for name in names:
            subsystem = self._subsystems.get(name)
            if subsystem is None:
                continue
            action = getattr(subsystem, verb, None)
            if action is None:
                # Say so: silently skipping made a halt on a rig with an
                # un-quiesced subsystem look identical to a clean one (GH #42).
                logger.warning("%s has no %s() — it was NOT quiesced", name, verb)
                self.event_log.log(
                    self.clock.elapsed(), name, verb,
                    result="skipped", notes=f"{name} does not implement {verb}()",
                )
                continue
            try:
                note = action()
            except Exception as exc:
                failed.append(name)
                logger.error("%s.%s() failed: %s", name, verb, exc)
                self.event_log.log(
                    self.clock.elapsed(), name, verb, result=f"error: {exc}"
                )
                continue
            if note:
                if notes is not None:
                    notes[name] = str(note)
                logger.warning("%s.%s(): %s", name, verb, note)
                self.event_log.log(
                    self.clock.elapsed(), name, verb, result="ok", notes=str(note)
                )
        return failed

    def _escalate_state(self, state: SafetyState) -> None:
        """Move to `state` unless the rig is already in a more severe one."""
        with self._state_lock:
            if state.severity >= self._safety_state.severity:
                self._safety_state = state
            # Under the lock with the state: rearm() uses it to notice a halt.
            self._spinup_gen += 1
            if state.severity >= SafetyState.STOPPED.severity:
                self._run_halt_count += 1
        # After the update, so a spin-up woken by this reads the new state. Set
        # on every escalation, even a long-after PAUSED -> STOPPED: start() and
        # resume() clear it, so a stale flag can't outlive the run it belongs to.
        self._spinup_abort.set()

    @property
    def halt_pending(self) -> bool:
        """True from a pause/stop/estop until start() or resume() begins again.

        A scheduled action that sends several commands checks this between
        them. It is False during resume()'s spin-up, when the rig still reads
        PAUSED but the T=0 actions are meant to run.
        """
        return self._spinup_abort.is_set()

    @property
    def halt_count(self) -> int:
        """Number of pauses, stops and estops so far. A change means one landed."""
        return self._spinup_gen

    @property
    def run_halt_count(self) -> int:
        """Number of stops and estops so far, which rearm() does not reset."""
        return self._run_halt_count

    def reapply_halt(self, name: str) -> None:
        """Send the current halt verb to subsystem `name` again.

        For an action that was mid-command when the rig halted: that command
        can take effect after the halt's own verb did. No-op on a RUNNING rig.

        Args:
            name: Registered subsystem name.
        """
        verb = {
            SafetyState.PAUSED: "pause",
            SafetyState.STOPPED: "stop",
            SafetyState.ESTOPPED: "estop",
        }.get(self._safety_state)
        if verb is None:
            return
        self.event_log.log(
            self.clock.elapsed(), "flume_lab", "halt_reapplied",
            notes=f"{verb}() to {name}: an action was in progress when the rig halted",
        )
        self._for_each_subsystem(verb, only={name})

    def _refused_by_estop(self) -> bool:
        """True if ESTOPPED, which a lesser halt must not downgrade.

        The attempt still counts as a halt: a rearm() in progress is void.
        """
        with self._state_lock:
            if self._safety_state is not SafetyState.ESTOPPED:
                return False
            self._spinup_gen += 1
            return True

    def _on_safety_trigger(self, tier: SafetyTier, name: str) -> None:
        """Dispatch a monitor trip to the matching verb."""
        {
            SafetyTier.PAUSE: lambda: self.pause(reason=f"trigger:{name}"),
            SafetyTier.STOP: lambda: self.end_run(reason=f"trigger:{name}"),
            SafetyTier.ESTOP: lambda: self.estop(reason=f"trigger:{name}"),
        }[tier]()

    def log_note(self, text: str, refers_to: Optional[int] = None) -> int:
        """Add a free-text note to the event log.

        Allows recording context that automated subsystem actions cannot
        express themselves: why a run was paused, what a sensor glitch
        looked like, or a decision made mid-experiment. Can be called at
        any time.

        Args:
            text: The note content.
            refers_to: Optional event_id (from this method or a subsystem's
                log_event()) this note explains.

        Returns:
            This note's own event_id for reference by later notes.
        """
        return self.event_log.log(
            self.clock.elapsed(), "operator", "note", notes=text, refers_to=refers_to
        )

    def pause(self, reason: str = "manual") -> None:
        """Pause the experiment — quiesces all subsystems without disconnecting.

        Halts the scheduler, pauses every subsystem, and pauses the experiment
        clock. Discarded data is logged via the event log. Refuses to downgrade
        an active ESTOPPED state; call rearm() first.

        Args:
            reason: Annotation for the event log.
        """
        if self._refused_by_estop():
            logger.error(
                "Refusing to pause: the rig is ESTOPPED. Call rearm() first."
            )
            return
        logger.info("Pausing experiment (%s)...", reason)
        self.event_log.log(
            self.clock.elapsed(), "flume_lab", "experiment_pause", notes=reason
        )
        self._escalate_state(SafetyState.PAUSED)
        self.scheduler.stop()
        self._for_each_subsystem("pause")
        if self.clock.is_running and not self.clock.is_paused:
            self.clock.pause()

    def end_run(self, reason: str = "manual") -> None:
        """Stop cleanly — quiesce everything into a disconnectable state.

        Intermediate tier: harder than pause (not resumable), gentler than
        estop (controlled deceleration). Refuses to downgrade an active
        ESTOPPED state; call rearm() first.

        Args:
            reason: Annotation for the event log.
        """
        if self._refused_by_estop():
            logger.error(
                "Refusing to end the run: the rig is ESTOPPED. Call rearm() first."
            )
            return
        logger.info("Stopping run (%s)...", reason)
        self.event_log.log(
            self.clock.elapsed(), "flume_lab", "experiment_stop_requested", notes=reason
        )
        self._escalate_state(SafetyState.STOPPED)
        self.scheduler.stop()
        self._for_each_subsystem("stop", order=self._ESTOP_ORDER)
        if self.clock.is_running and not self.clock.is_paused:
            self.clock.pause()

    def estop(self, reason: str = "manual") -> None:
        """Emergency stop — bring everything to a halt as fast as possible.

        Gantry abort with brakes engaged, pump off, both valves closed, and
        any partial scan discarded. Each subsystem is guarded individually so
        one failure cannot prevent others from being made safe. Leaves the rig
        in SafetyState.ESTOPPED; call rearm() to recover.

        Args:
            reason: Annotation for the event log.
        """
        logger.critical("EMERGENCY STOP (%s)", reason)
        self._escalate_state(SafetyState.ESTOPPED)
        self.event_log.log(
            self.clock.elapsed(), "flume_lab", "emergency_stop", notes=reason
        )
        try:
            self.scheduler.stop()
        except Exception as exc:
            logger.error("Could not stop the scheduler during estop: %s", exc)

        failed = self._for_each_subsystem("estop", order=self._ESTOP_ORDER)
        if self.clock.is_running and not self.clock.is_paused:
            self.clock.pause()
        # Deferred out of GantryController.estop() so its position reads
        # don't delay the pump and valves — see that method.
        gantry = self._subsystems.get("gantry")
        if gantry is not None and hasattr(gantry, "resync_position"):
            try:
                gantry.resync_position("estop()")
            except Exception as exc:
                logger.error("Could not resync gantry position after estop: %s", exc)
        if failed:
            logger.error(
                "ESTOP completed, but these subsystems reported errors: %s. "
                "Verify the hardware physically before re-arming.",
                ", ".join(failed),
            )

    def rearm(self) -> bool:
        """Clear an ESTOPPED (or STOPPED) rig to PAUSED if safe — with the gantry in safe_mode.

        Does nothing on a rig that isn't halted (RUNNING or PAUSED), so calling
        it again is harmless. A gantry stopped or estopped on its own (e.g.
        ``lab.gantry.estop()``) is still cleared there, without changing the
        rig's state.

        Refuses while any trigger is still asserted (e.g., a sentinel file on
        disk or the VFD's hardware e-stop still latched), ensuring the rig
        cannot be brought back up into a live emergency.

        Lands in PAUSED, not RUNNING. An estop freezes the clock and stops the
        scheduler, and nothing here restarts either, so reporting RUNNING left
        a rig that looked healthy while collecting nothing. Call
        :meth:`resume` to continue: it restores the subsystems (running any
        ``resume_lag_s`` spin-up with the clock frozen), restarts the clock,
        and restarts the schedule. Until then scheduled actions stay refused.

        Never re-enables gantry motion. It used to call
        gantry.set_safe_mode(False), so a run started in safe_mode came out
        of an estop able to move. Now the gantry is left in safe_mode;
        enabling motion again is a separate, explicit
        ``lab.gantry.set_safe_mode(False)`` — a human's "go", made after
        checking the rig, not a side effect of clearing the fault.

        Returns:
            True if re-arm succeeded, False if a trigger is still asserted,
            the gantry could not be cleared, or anything halted the rig
            again meanwhile; the rig then stays halted.
        """
        halts_before = self._spinup_gen
        tripped = self.safety_monitor.tripped_by()
        if tripped is not None:
            logger.error(
                "Refusing to re-arm: safety trigger %r is still asserted. "
                "Clear it first (%s).", tripped, self.safety_monitor.hint_for(tripped),
            )
            return False

        gantry = self._subsystems.get("gantry")
        rig_halted = self._safety_state.severity > SafetyState.PAUSED.severity
        if not rig_halted:
            if getattr(gantry, "halted", None) not in ("stop", "estop"):
                logger.info(
                    "Nothing to re-arm: the rig is %s.", self._safety_state.name
                )
                return True
            logger.warning("Re-arming the gantry; the rig stays %s.", self._safety_state.name)
            try:
                ok = bool(gantry.rearm())
            except Exception as exc:
                logger.error("Could not re-arm the gantry: %s", exc)
                ok = False
            self.event_log.log(
                self.clock.elapsed(), "gantry", "rearm", result="ok" if ok else "failed"
            )
            return ok

        logger.warning("Re-arming after emergency stop...")
        ok = True
        if gantry is not None and hasattr(gantry, "rearm"):
            try:
                ok = bool(gantry.rearm())
            except Exception as exc:
                logger.error("Could not re-arm the gantry: %s", exc)
                ok = False

        self.safety_monitor.rearm()
        with self._state_lock:
            halted_again = self._spinup_gen != halts_before
            if not halted_again:
                self._safety_state = SafetyState.PAUSED if ok else SafetyState.ESTOPPED
        if halted_again:
            result, notes = "halted again", f"rig stays {self._safety_state.name}"
        elif ok:
            result, notes = "ok", "rig PAUSED, clock frozen; call resume() to continue"
        else:
            result, notes = "failed", ""
        self.event_log.log(
            self.clock.elapsed(), "flume_lab", "rearm", result=result, notes=notes
        )
        if halted_again:
            logger.error("Re-arm void: the rig was halted again meanwhile. It stays %s.",
                         self._safety_state.name)
            # The lab may have refused that halt as redundant, after the
            # gantry's own latch had already been cleared above.
            if gantry is not None and getattr(gantry, "halted", "unknown") is None:
                gantry.stop()
            return False
        if ok:
            logger.warning("Re-armed. The rig is PAUSED with the clock frozen: call resume() to continue.")
        else:
            logger.error(
                "Re-arm incomplete — the rig is still ESTOPPED. Try a full "
                "disconnect_all()/connect_all(); if the gantry lost its "
                "position reference, see restore_last_position()."
            )
        return ok

    def escalate(self, problem: str, tier: SafetyTier = SafetyTier.PAUSE) -> None:
        """Bring the experiment down because something went wrong elsewhere.

        Call when the scripted plan is no longer being followed (e.g., a failed
        scan, an unreachable instrument, or the gantry unexpectedly busy).
        Defaults to a pause, which is recoverable once the cause is fixed.

        Args:
            problem: Description for the event log.
            tier: SafetyTier level (PAUSE, STOP, or ESTOP).
        """
        logger.error("Escalating to %s: %s", tier.name, problem)
        self._on_safety_trigger(tier, problem)

    def watch_for_safety(
        self,
        sentinels: Optional[dict] = None,
        extra_triggers: Optional[list] = None,
    ) -> "FlumeLab":
        """Start watching for externally-demanded pause/stop/estop on a background thread.

        Monitors sentinel files (default: ./PAUSE, ./STOP, ./ESTOP) and any
        additional triggers for all three tiers. Polling on a background thread
        ensures external signals can interrupt blocking hardware calls.

        Args:
            sentinels: Dict mapping tier names to paths; defaults to
                PAUSE/STOP/ESTOP. Pass {} to skip file monitoring.
            extra_triggers: Additional trigger objects (see laguna.safety).

        Returns:
            self, for method chaining.
        """
        paths = DEFAULT_SENTINELS if sentinels is None else sentinels
        for tier_name, path in (paths or {}).items():
            self.safety_monitor.add(
                SentinelFileTrigger(path, tier=SafetyTier(tier_name))
            )
        for trigger in extra_triggers or []:
            self.safety_monitor.add(trigger)
        # The flow controller's VFD reports a real hardware e-stop circuit;
        # follow it rather than pretending software is the only authority.
        flow = self._subsystems.get("flow")
        if flow is not None:
            self.safety_monitor.add(
                CallableTrigger(
                    lambda: bool(flow.get_status().get("vfd_estop", False)),
                    tier=SafetyTier.ESTOP,
                    name="vfd_hardware_estop",
                )
            )
        self.safety_monitor.start()
        return self

    def emergency_stop(self) -> None:
        """Deprecated alias for estop(), kept for backwards compatibility."""
        self.estop(reason="emergency_stop() alias")

    def open_ocean_control_gui(self, gui_script_path: Optional[str] = None) -> None:
        """Launch the OceanControl GUI as a subprocess.

        Args:
            gui_script_path: Optional path to the GUI script. Defaults to config
                or a hardcoded path.
        """
        import subprocess
        import sys

        configured_path = self.config.get_value("ocean_control.gui_path")
        if gui_script_path is None:
            gui_script_path = configured_path if isinstance(configured_path, str) else None

        path = gui_script_path or (
            "/home/eric/Desktop/safl-ocean-control/OceanControl/Python Controls/"
            "SAFL_OceanControl.py"
        )
        path = Path(path)
        if not path.exists():
            logger.warning(f"OceanControl GUI not found at {path} — skipping launch")
            return
        logger.info(f"Launching OceanControl GUI: {path}")
        subprocess.Popen([sys.executable, str(path)], cwd=str(path.parent))
