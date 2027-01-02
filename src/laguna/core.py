"""`FlumeLab`, the object that ties the whole rig together.

It owns the experiment clock, scheduler, event log, run directory and safety
state, and it holds the hardware subsystems you choose to add.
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
    """The rig: its subsystems, a shared clock and schedule, and the safety verbs.

    Creating one contacts no hardware. Add the subsystems you need, connect, then
    either run a schedule in the background with `start()` or write your own loop
    inside `experiment()`. An added subsystem is available as an attribute, such as
    `lab.gantry` or `lab.flow`.

    One `FlumeLab` records one run. Make a new one for the next run.

    Example:
        >>> lab = FlumeLab("config/my_experiment.yaml")
        >>> lab.add("flow").add("weir")
        >>> lab.connect_all()
        >>> lab.scheduler.at(0.0, lab.flow.start, subsystem="flow")
        >>> lab.start(duration=3600)
        >>> lab.pause()
        >>> lab.resume()
        >>> lab.disconnect_all()

    Attributes:
        config: The loaded `Config`.
        clock: The `ExperimentClock`, which gives runtime in seconds.
        scheduler: The `Scheduler` that fires timed actions.
        event_log: The `EventLog` that records what happened.
        run: The `RunContext`, with the run's ID, directory and manifest.
        frames: The `FrameRegistry`, with instrument mounts and coordinate frames.
        safety_monitor: The `SafetyMonitor`. Idle until `watch_for_safety()`.
        checkpoint: The `CheckpointStore` opened by `experiment()`, else None.
        simulate: Whether this is a rehearsal without hardware.
        speed_factor: Experiment seconds per real second.
        debug: Whether debug logging is on.
        is_running: Set to False by `disconnect_all()`. Nothing sets it to True.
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
        """Load the configuration and set up everything except hardware.

        This creates the run directory with its log file, unless `timing.run_dir` is
        null, and opens the event log for appending.

        Args:
            config_file: YAML file to load over the built-in defaults. None uses only
                the defaults.
            simulate: Rehearse without hardware. Subsystems that have no simulated
                version are dropped from the configuration, and events go to a
                separate file ending in `_simulated`. See `laguna.simulation`.
            speed_factor: Experiment seconds per real second. Only allowed with
                `simulate`.
            debug: Print debug messages from every `laguna` module, overriding each
                subsystem's own `log_level`.

        Raises:
            FileNotFoundError: If `config_file` does not exist.
            ValueError: If `speed_factor` is given without `simulate`.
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
        """Set the `laguna` log level and write the log to the run directory.

        Replaces the log file handler left by an earlier `FlumeLab` in this process.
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
        """Look up a registered subsystem by name.

        Args:
            name: The attribute that was not found in the usual way.

        Returns:
            The subsystem registered under that name.

        Raises:
            AttributeError: If there is none.
        """
        if name.startswith("_"):
            raise AttributeError(name)
        subsystem = self._subsystems.get(name)
        if subsystem is None:
            raise AttributeError(f"{type(self).__name__!r} object has no attribute {name!r}")
        return subsystem

    def add(self, subsystem: Any) -> "FlumeLab":
        """Register a subsystem, by name or as an object, without connecting it.

        The subsystem becomes the attribute named by its `subsystem_name`, and starts
        logging to this lab's event log.

        Args:
            subsystem: A name from `laguna.registry.SUBSYSTEM_REGISTRY`, such as
                `"gantry"`, which is then built from the configuration. Or an object
                that has a `subsystem_name`.

        Returns:
            This lab, so that calls can be chained. Adding the same object or name
            again changes nothing.

        Raises:
            ValueError: If the name is unknown, the object has no `subsystem_name`, a
                different object already has that name, or its `resume_lag_s` is not a
                finite number of at least 0.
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
        """Look up a subsystem without raising if it is missing.

        Args:
            name: The subsystem's name, such as `"gantry"`.

        Returns:
            The subsystem, or None.
        """
        return self._subsystems.get(name)

    def add_all(self) -> "FlumeLab":
        """Add every known subsystem that has its own section in the configuration file.

        Built-in defaults do not count: only sections that are written in the file.

        Returns:
            This lab, so that calls can be chained.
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
        """Connect every registered subsystem, in the order they were added.

        A subsystem without `connect()` has its `start()` called instead. One that fails
        does not keep the others from being tried, unless it raises.

        Returns:
            True if every subsystem connected.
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
        """Disconnect every subsystem and mark the run as ended.

        The joystick goes first, because giving back the gantry needs the gantry's
        connection. A subsystem without `disconnect()` has its `stop()` called instead.

        Warning:
            Disconnecting is not stopping. A pump that is running keeps running. Call
            `end_run()` first.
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
        """Run the clock for the length of a `with` block.

        Use this when your own code decides what happens when. It starts the clock and
        the run record, and opens the checkpoint. It does not run the scheduler. On exit
        it stops the clock and closes the event log. It does not stop or disconnect any
        hardware, even if the block raised.

        Starting ends any manual control from the joystick.

        Example:
            >>> with lab.experiment() as clock:
            ...     for i, t in enumerate([0, 600, 1200]):
            ...         clock.wait_until(t)
            ...         lab.pi_cameras.capture()
            ...         lab.checkpoint.mark_complete(i, clock.elapsed(), clock.wall_time())

        Args:
            resume: Keep the events in an existing checkpoint file. Otherwise an
                existing file is renamed to `.bak` and a new one begins.
            checkpoint_file: Checkpoint file to use instead of
                `timing.checkpoint_file`.

        Yields:
            The running clock.

        Raises:
            RuntimeError: If the rig is halted, a run has already begun on this lab, or
                the joystick or the gantry's soft limits could not be restored.
            CheckpointCorruptError: If `resume` is set and the file cannot be read.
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
        """Collect the clock's state and each subsystem's `get_status()`.

        Returns:
            A dict with a `timing` entry and one entry per subsystem name.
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
        """Start the clock and run the schedule in a background thread.

        The Python prompt stays free, so you can still call `pause()`, `end_run()` or
        `estop()`. When the duration is over, the run ends with `end_run()` and a
        summary is printed.

        If any subsystem has a `resume_lag_s`, the actions scheduled for time 0 on those
        subsystems run first. The clock then waits at 0 for the longest lag, so that the
        flow is established when the experiment begins.

        Starting ends any manual control from the joystick.

        Args:
            duration: Length of the run, in experiment seconds.

        Returns:
            The scheduler thread.

        Raises:
            RuntimeError: If the rig is halted, a run has already begun on this lab, or
                the joystick or the gantry's soft limits could not be restored.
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
        """True while a start or resume is taking the gantry back from the joystick."""
        return self._taking_gantry > 0

    @contextmanager
    def _gantry_from_pendant(self) -> Iterator[None]:
        """End joystick control of the gantry, and refuse it for the length of the block.

        Yields:
            None.

        Raises:
            RuntimeError: If the joystick could not give the gantry back.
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
        """Restore the gantry's soft limits if something has switched them off.

        Raises:
            RuntimeError: If they are off and cannot be confirmed restored.
        """
        gantry = self._subsystems.get("gantry")
        if getattr(gantry, "soft_limits_overridden", False) is True and not gantry.restore_soft_limits():
            raise RuntimeError("soft limits are off and could not be confirmed restored")

    def _start_refusal(self, entry_point: str) -> Optional[str]:
        """Decide whether a run may start.

        Args:
            entry_point: Name of the call being made, to quote in the message.

        Returns:
            None if a run may start. Otherwise why not, and what to call instead.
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
        """Look up how long a subsystem needs to settle after it starts.

        Args:
            name: The subsystem's name.
            subsystem: The subsystem. Its own `resume_lag_s` attribute is used ahead of
                the one in its configuration section.

        Returns:
            The lag in real seconds, or 0 if none is set.

        Raises:
            ValueError: If the lag is not a finite number of at least 0.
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
        """Return the lag in seconds of each subsystem that has a nonzero one, by name."""
        lags = {n: self._resume_lag_s(n, s) for n, s in self._subsystems.items()}
        return {n: lag for n, lag in lags.items() if lag > 0}

    def _spin_up(self, lagged: Dict[str, float]) -> bool:
        """Wait for the longest lag while the clock is frozen.

        The wait is in real seconds even in an accelerated rehearsal.

        Args:
            lagged: Lag in seconds by subsystem name. Must not be empty.

        Returns:
            True if the wait finished. False if a halt cut it short, in which case the
            halt has been sent to those subsystems again.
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
        """Repeat the current halt to subsystems that were being started up.

        A halt can arrive while a command to start the pump is still in flight, so it is
        sent again once that command is over. Does nothing if a newer `resume()` has
        taken over.

        Args:
            lagged: Lag in seconds by subsystem name.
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
        """Return why the spin-up must stop, or None if it may continue."""
        if self._spinup_abort.is_set():
            return "a pause/stop/estop arrived during spin-up"
        if self._safety_state.severity > SafetyState.PAUSED.severity:
            return f"rig is {self._safety_state.name}"
        return None

    def _release_clock(self, lagged: Dict[str, float]) -> bool:
        """Let the clock run after a spin-up, unless the rig has been halted.

        Args:
            lagged: Lag in seconds by subsystem name.

        Returns:
            True if the clock is running. False if a halt arrived, in which case the
            clock is frozen and the halt has been sent to those subsystems again.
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
        """Start the subsystems that need time to settle, then wait for them.

        One whose time 0 action never ran gets that action instead of `resume()`, since
        it has no earlier state to go back to. If any of them reports a problem, all are
        paused again and the clock stays frozen.

        Args:
            lagged: Lag in seconds by subsystem name.

        Returns:
            True if all of them started and the wait finished without a halt.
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
        """Run the schedule. This is the body of the thread made by `start()`.

        An error pauses the rig, because nobody is watching this thread.

        Args:
            duration: Length of the run, in experiment seconds.
            lagged: Lag in seconds by subsystem name. May be empty.
            gen: Value of the halt counter when the run started. If the counter has
                changed, a halt arrived and this thread gives up.
            on_complete: Called when the schedule reaches its end.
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
        """End the run when its duration is over, then print the summary.

        If the orderly stop fails, this falls back to `estop()`.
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
        """Print the run's state, times, subsystems, event counts and captures.

        The counts come from the rows that this run added to the event log.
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
        """Pause the experiment. This is the same as `pause()`.

        Warning:
            Despite its name this does not end the run. Use `end_run()` for that, or
            `estop()` in an emergency.
        """
        self.pause(reason="lab.stop()")

    def resume(self, remaining_s: Optional[float] = None) -> Optional[threading.Thread]:
        """Continue after `pause()`, or after `estop()` followed by `rearm()`.

        The gantry and the other subsystems resume, the clock runs on from where it
        froze, and the schedule continues for the rest of its duration. During a run,
        this also ends manual control from the joystick.

        If a subsystem has a `resume_lag_s`, it is started first. This call then blocks
        for the longest lag with the clock still frozen, so the schedule does not
        continue before the flow has recovered.

        If anything fails or the rig is halted again meanwhile, the rig stays halted and
        the log says why. Check `safety_state` if it matters.

        Args:
            remaining_s: How much longer to run, in experiment seconds. None uses what
                is left of the duration given to `start()`.

        Returns:
            The new scheduler thread. None if there is no schedule to continue, or if
            the resume was refused or abandoned.

        Raises:
            RuntimeError: If the rig is emergency stopped or its run has ended, or the
                joystick or the gantry's soft limits could not be restored.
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
        """Resume the gantry, and pause the whole rig again if that fails.

        Returns:
            True if the gantry resumed, or if there is none.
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
        """Halt everything again because a halt arrived during a resume.

        Does nothing if a newer `resume()` has taken over.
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
        """Do the work of `resume()`, after its checks have passed.

        Args:
            remaining_s: How much longer to run, in experiment seconds, or None.
            gen: Value of the halt counter when `resume()` was called. If it has
                changed, a halt arrived and the resume is abandoned.

        Returns:
            The new scheduler thread, or None.

        Raises:
            RuntimeError: If the gantry's soft limits could not be restored.
        """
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
        """Return why scheduled actions may not fire now, or None if they may."""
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
        """Move the gantry. This is a shortcut for `lab.gantry.move_to()`.

        The gantry refuses to move in `safe_mode`, which is its default.

        Args:
            vector: Target position, one value per configured axis.
            **axes: Targets by axis name, such as `X=100.0`, and other options of
                `GantryController.move_to()`.

        Returns:
            A handle for waiting on or cancelling the move.

        Raises:
            RuntimeError: If no gantry has been added.
            SnapMotionError: If the gantry is not connected, halted or in `safe_mode`.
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
        """Move the gantry so that an instrument points at a place in the experiment.

        The instrument's mounting offset comes from the `frames` section of the
        configuration. Theta and any axis that does not carry the instrument stay where
        they are.

        The gantry refuses to move in `safe_mode`, which is its default.

        Args:
            instrument: Name of the instrument in the `frames` section.
            experiment_point: Target `[x, y, z]` in the experiment frame, in mm.
            speed: Speed for the move, as in `GantryController.move_to()`.
            reference_point: Point on the instrument to put at the target, if not its
                usual one. See `FrameRegistry.gantry_target_for()`.

        Returns:
            A handle for waiting on or cancelling the move.

        Raises:
            RuntimeError: If no gantry has been added.
            ValueError: If no gantry axis carries the instrument.
            SnapMotionError: If the gantry is not connected, halted or in `safe_mode`.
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
        """Record a rangefinder profile while the gantry moves along one axis.

        The gantry is reserved for the whole call, so nothing else can move it between
        getting to `start` and finishing the pass. The axis and starting position are
        saved with the data, in a `_meta.json` file next to the CSV.

        Warning:
            This moves the gantry. It refuses in `safe_mode`, the gantry's default.

        Args:
            instrument: Rangefinder to record: `"od2000"`, or `"wtt12l"` (also
                `"wtt12l_powerprox"`). This is also the name of the configuration
                section with its `al1342_host` and `pdin_port`.
            start: Position to move to first, in mm, one value per configured axis.
                None starts from the current position.
            end: End position, in mm, one value per configured axis. Required. Only the
                scan axis is used.
            output: CSV file to write. None keeps the name chosen by the profiler.
            feed_rate_mm_s: Speed of the pass, in mm/s. Required.
            axis: Name of the axis to scan along. None uses the one axis where `start`
                and `end` differ. Name it when starting from the current position,
                because small readback errors make other axes look different too.

        Returns:
            The recorded profile.

        Raises:
            RuntimeError: If no gantry has been added.
            KeyError: If the configuration has no section for `instrument`.
            ValueError: If a required argument is missing, a position has the wrong
                length, the axis is unknown or ambiguous, or a host setting is missing.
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
        """The rig's current `SafetyState`."""
        return self._safety_state

    def _for_each_subsystem(
        self,
        verb: str,
        order: tuple = (),
        only: Optional[Collection[str]] = None,
        skip: Collection[str] = (),
        notes: Optional[Dict[str, str]] = None,
    ) -> List[str]:
        """Call one safety verb on each subsystem, and keep going if one fails.

        Failures, returned notes and missing verbs are all written to the event log.

        Args:
            verb: `"pause"`, `"resume"`, `"stop"` or `"estop"`.
            order: Subsystem names to do first. The rest follow in the order added.
            only: If given, call only these.
            skip: Do not call these.
            notes: If given, filled with the returned notes by subsystem name.

        Returns:
            Names of the subsystems whose verb raised.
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
        """Raise the safety state, and interrupt any start or resume in progress.

        The state never goes down here. The halt is counted either way.

        Args:
            state: The state to go to if it is at least as severe as the current one.
        """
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
        """True if the rig was halted since the last `start()` or `resume()` began."""
        return self._spinup_abort.is_set()

    @property
    def halt_count(self) -> int:
        """How many times the rig has been told to halt, in any tier.

        Compare two readings to see whether a halt came in between.
        """
        return self._spinup_gen

    @property
    def run_halt_count(self) -> int:
        """How many times the rig has been stopped or emergency stopped. Pauses don't count."""
        return self._run_halt_count

    def reapply_halt(self, name: str) -> None:
        """Send the halt now in force to one subsystem again.

        For an action that was still running when the rig was halted, and could have
        restarted something afterwards. Does nothing if the rig is running.

        Args:
            name: The subsystem's name.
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
        """Report whether an emergency stop is in force, so that a milder halt is refused.

        The refused halt is still counted, so that a `rearm()` in progress notices it.

        Returns:
            True if the rig is emergency stopped.
        """
        with self._state_lock:
            if self._safety_state is not SafetyState.ESTOPPED:
                return False
            self._spinup_gen += 1
            return True

    def _on_safety_trigger(self, tier: SafetyTier, name: str) -> None:
        """Carry out the halt that a safety trigger demands.

        Args:
            tier: Which halt to carry out.
            name: What demanded it, for the event log.
        """
        {
            SafetyTier.PAUSE: lambda: self.pause(reason=f"trigger:{name}"),
            SafetyTier.STOP: lambda: self.end_run(reason=f"trigger:{name}"),
            SafetyTier.ESTOP: lambda: self.estop(reason=f"trigger:{name}"),
        }[tier]()

    def log_note(self, text: str, refers_to: Optional[int] = None) -> int:
        """Write an operator's note to the event log.

        Args:
            text: The note.
            refers_to: ID of an earlier event that the note is about.

        Returns:
            The ID of the new event.
        """
        return self.event_log.log(
            self.clock.elapsed(), "operator", "note", notes=text, refers_to=refers_to
        )

    def pause(self, reason: str = "manual") -> None:
        """Halt the experiment in a state that `resume()` can continue from.

        The schedule stops firing, every subsystem is paused, and the clock freezes.
        What a pause means for each subsystem is described by its own `pause()`. For
        example, the pump stops but the valves stay as they are.

        Refused, with an error in the log, while the rig is emergency stopped.

        Args:
            reason: Why, for the event log.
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
        """End the run in an orderly way. It cannot be resumed.

        The schedule stops, every subsystem is stopped (gantry, weir and flow first),
        and the clock freezes. Subsystems stay connected. Call `disconnect_all()` when
        you are done.

        Refused, with an error in the log, while the rig is emergency stopped.

        Args:
            reason: Why, for the event log.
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
        """Make the whole rig safe immediately, whatever happens to the data.

        Every subsystem is emergency stopped, with the gantry first, then the weir and
        the flow. One that fails does not hold up the rest. Look at the hardware if the
        log reports an error.

        To recover, clear the cause, then call `rearm()`, switch the gantry's `safe_mode`
        off if you need motion, and call `resume()`.

        Warning:
            This is a software stop and needs a working link to each device. Use the
            physical emergency stop if people or equipment are in danger.

        Args:
            reason: Why, for the event log.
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
        """Clear a stop or an emergency stop, without restarting anything.

        Afterwards the rig is `PAUSED` with the clock frozen. Call `resume()` when you
        are ready for it to continue. The gantry comes back in `safe_mode`, so motion
        needs a separate `lab.gantry.set_safe_mode(False)`.

        If the rig itself is not stopped but the gantry is, only the gantry is re-armed
        and the rig keeps its state.

        Returns:
            True if the rig is ready. False if a safety trigger is still tripped, the
            gantry could not be re-armed, or another halt came in meanwhile. The log
            says which.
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
        """Halt the rig because of a problem that the software found.

        Args:
            problem: What went wrong, for the event log.
            tier: How strong a halt to carry out.
        """
        logger.error("Escalating to %s: %s", tier.name, problem)
        self._on_safety_trigger(tier, problem)

    def watch_for_safety(
        self,
        sentinels: Optional[dict] = None,
        extra_triggers: Optional[list] = None,
    ) -> "FlumeLab":
        """Start watching for outside demands to halt the rig.

        By default, creating a file named `PAUSE`, `STOP` or `ESTOP` in the working
        directory calls `pause()`, `end_run()` or `estop()`. The rig cannot resume or be
        re-armed until the file is removed.

        If a flow controller has been added, its `vfd_estop` status is watched as well.

        Warning:
            `SaflFlowController` always reports `vfd_estop` as None, so the pump
            drive's own emergency stop is not detected.

        Args:
            sentinels: File path for each tier name (`"pause"`, `"stop"`, `"estop"`),
                replacing the defaults. An empty dict watches no files.
            extra_triggers: More triggers to watch, such as `CallableTrigger` objects.

        Returns:
            This lab, so that calls can be chained.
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
        """Make the whole rig safe immediately. This is the same as `estop()`."""
        self.estop(reason="emergency_stop() alias")

    def open_ocean_control_gui(self, gui_script_path: Optional[str] = None) -> None:
        """Open the OceanControl desktop program in a separate process.

        Logs a warning and does nothing if the program is not found.

        Args:
            gui_script_path: The program's Python script. None uses
                `ocean_control.gui_path` from the configuration, or else a built-in path
                on the lab computer.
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
