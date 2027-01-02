# Changelog

All notable changes to this project are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/).

Add entries under `[Unreleased]` as you work; `scripts/bump_version.py` moves
them into a dated release section when you cut a version.

## [Unreleased]
### Added
- **`examples/tutorial_full_experiment.ipynb`**, a tutorial that bench-tests each subsystem on its own and then runs
  them together on one schedule. It runs without hardware by default (`simulate=True`). It replaces the copy at
  `config/tutorial_full_experiment.ipynb`.
- **Wireless pendant (`lab.add("joystick")`).** An XHC WHB04B pendant steps the gantry in X/Y/Z after an explicit
  `lab.joystick.arm()` and Macro-1 (manual mode), between experiments or while one is paused. Its buttons pause, stop, e-stop and re-arm the whole rig. Moves are not fence-checked.
  See `docs/JOYSTICK_PENDANT.md`, `docs/JOYSTICK_RIG_CHECKLIST.md` and `examples/example_17_pendant_positioning.py`.
- **`scripts/view_dem.py`** views post-processed DEMs: hillshaded plots, a difference map between two DEMs on the same
  grid (`--diff`), and PNG export (`--save`).
- **`resume_lag_s`: per-subsystem spin-up before the experiment clock runs.** Set it in any subsystem's config
  section (e.g. `flow: {resume_lag_s: 10}`) or as an attribute on the object. `lab.resume()` now resumes lagged
  subsystems first with the clock frozen and the rig `PAUSED`, blocks for the longest lag, then restarts the
  clock and resumes the rest. `lab.start()` does the same at T=0: the clock starts frozen, the lagged
  subsystems' T=0 scheduled actions fire first (`Scheduler.preroll()`), then runtime starts after the lag. A
  pause/stop/estop during the lag abandons it with the clock frozen and re-sends the verb to the lagged
  subsystems. A lagged subsystem whose `resume()` raises or returns a note fails the resume (rig stays `PAUSED`,
  clock frozen, `spinup_failed` logged). After an aborted start, `resume()` runs the pending T=0 actions before the
  clock instead of calling `resume()`. With no lag configured, behaviour is unchanged. See `docs/subsystems/flow.md`.
- **Fixed exposure and white balance for the Pi cameras.** Until now the Pi agent left libcamera's auto-exposure and
  auto-white-balance on, restarted for every frame, so brightness and colour drifted through a run. New
  `pi_cameras.exposure:` config (`mode: auto | manual | calibrated`; default `auto`, so existing configs are
  unchanged).
  - **Calibrate, then apply.** `laguna-picam calibrate` lets AE/AWB converge on every Pi under the real lighting, shows
    the values and preview frames, and — only after confirmation, and only if every camera succeeded and converged —
    saves a calibration file that `mode: calibrated` applies to every capture. An existing file is never replaced
    without `--overwrite`, and then the old one is kept as `<name>.<utc>.bak`; an unconverged camera blocks the save
    without `--allow-unconverged`. The preview is removed from the Pi after a verified download.
  - **`AT AE LIMIT`.** `calibrate` warns when exposure **and** gain are both pinned at AE's own caps, read from the
    camera's libcamera tuning file (an imx477 stops at a 66666 µs shutter and gain 16, inside its 85 ms frame and
    22.26 gain maximum, so limits taken from the sensor never fired). Exposure at its cap alone is normal. Falls back to
    the hardware limits if the tuning file cannot be read.
  - **Never falls back to auto.** A missing or incomplete calibration stops the run from starting, and an agent without
    `picamera2` fails the capture instead of taking an auto-exposed frame.
  - **Records what happened.** Each capture's reported exposure time, gain and colour gains are in the event log, with
    `exposure_mismatch` if a frame differs from what was commanded; `exposure_settings` is logged at run start.
  - **Aims the shutter.** Locked captures use four frame buffers (picamera2's default of one delivers frames every
    2nd-3rd frame period, up to ~250 ms late) and ask picamera2 for the first frame that starts exposing after target
    minus half a frame (`capture_request(flush=...)`). Frame times come from the sensor timestamp
    (`timing_source: sensor`), taken, as picamera2 does, to be one exposure after the exposure began; this convention is
    not yet checked against an external clock. A frame whose exposure starts more than half a frame duration plus 50 ms
    from its target, early or late, logs `capture_off_target`. Locked modes default to a 10 s lead time.
  - `laguna-picam snap/stream` take `--locked` (or `--shutter-us/--gain/--awbgains`) to preview with the same settings.
  See `docs/subsystems/camera.md`.

### Changed
- **The docs restart from scratch.** The previous pages are on the `archive/docs-pre-rework` branch, and `docs/` now
  holds a new site: getting started, tutorials, guides, operating manual, cheatsheets and a generated API reference.
  `make docs-build` now also fails on a page that is missing from the site navigation.
- **The docs site is built with Zensical instead of Material for MkDocs**, whose support ends on 5 May 2027. The site
  takes Zensical's default look. Re-run `make docs-install`, then use the same `make docs-serve` and `make docs-build`.
  The build goes through `scripts/build_docs.py`, which adds nav and docstring checks that Zensical does not have yet.
- **`rearm()` now lands in `PAUSED`, not `RUNNING`.** An estop freezes the clock and stops the scheduler, and
  `rearm()` restarts neither, so it used to report `RUNNING` while the rig collected nothing (most visibly after an
  estop during a `resume_lag_s` spin-up). Call `lab.resume()` afterwards: it runs any spin-up lag with the clock
  frozen, restarts the clock and restarts the schedule. Scheduled actions stay refused until then, and `rearm()`
  still leaves the gantry in `safe_mode`. Scripts that relied on `RUNNING` after `rearm()` need a `resume()` call.
  On a rig that isn't halted, `rearm()` now does nothing (it still clears a gantry-only stop or estop).
- **Breaking: the run directory is on by default (`timing.run_dir: ./runs`).** Starting a run used to scatter files
  through the working directory (`./captures/...`, `./data/scans/`, no manifest, no `laguna.log`). Each run now gets
  `./runs/<run_id>/` holding `run.json`, `laguna.log`, `gocator/`, `dslr_cameras/<camera>/` and `pi_cameras/<host>/`.
  A subsystem's own `output_dir` still wins; set `timing.run_dir: null` to restore the old behaviour. Every
  `FlumeLab()` now creates its run folder, including in scripts and notebooks. The event log and checkpoint stay at
  their cwd-relative paths on purpose, so a resume can still find the checkpoint under a new `run_id`. `/runs/` is
  gitignored. Existing configs that set `run_dir` are unaffected.
- **The test suite runs each test in its own empty working directory and fails the session if it writes
  `experiment_events*.csv`, `experiment_checkpoint.json`, `runs/`, `captures/` or `logs/` in the repo root (#105).**
- **Breaking: Pi frames get one subdirectory per Pi, and the DSLR file-name convention.** A frame is now
  `<output_dir>/<host>/<host>_t<runtime>_<UTC wall time>.jpg`, e.g.
  `pi_cameras/antares.laguna/antares.laguna_t0000012.5_20261129T062852.465Z.jpg`. It was a flat
  `<host>_capture_<UTC>.jpg`. The runtime is the trigger's (the schedule row's time) and the UTC stamp is the
  scheduled capture instant on the PC clock, so every Pi in one trigger carries the same stamp.
  `CameraArray.trigger_capture()` takes `runtime_s=` (default: the attached clock) and sets `runtime_s` and
  `target_pc` on each result; `CameraArray.frame_path()` gives the destination. `exposure_mismatch` and
  `capture_off_target` rows now log `file=` as the local path and `remote=` as the Pi path. Anything that globbed
  `pi_cameras/*.jpg` must look one level down (`pi_cameras/*/*.jpg`).
- **Breaking: DSLR file names use UTC (with a trailing `Z`), not local time.** `Nakdong_t0000012.5_20261129T062852.465.cr2`
  is now `Nakdong_t0000012.5_20261129T062852.465Z.cr2`. Local time was ambiguous across a DST change and
  disagreed with the Pi logs. Both cameras use `laguna.camera.naming.frame_stamp`.
- **The Pi camera agent's command line changed** to `camera_agent.py capture <target_time> [output_dir] [--controls JSON]`
  (or `calibrate`); the bare positional form is gone. `CameraArray` is the only caller and is updated.
- **Pi frames for a run go under that run's `pi_cameras/` directory.** A configured `pi_cameras.output_dir` still wins, and a run with no run directory still writes `./captures/pi`. DSLR frames stay in `dslr_cameras/<camera>/` and Gocator scans stay in `gocator/`.
- **Local files are no longer tracked.** `/data/` (everything under the top-level `data/`), `/sandbox/` and
  `/config/` (except `config/example_config.yaml`) are ignored, and `config/config_scan.yaml`,
  `config/example_gauge_mqtt.yaml`, `config/example_pump_calibration.csv` and `sandbox/camera_coordinator.py` are
  untracked. The files stay on disk; a fresh clone won't have them. Start a
  rig config by copying `config/example_config.yaml`. The ignore rules are anchored to the repository root, so
  `src/laguna/data/` is unaffected.
- **Alignment and calibration runs are written to `calibration/results/`, not `data/scans/`.** The alignment
  notebook's run folder (`seam_test_<time>`: block position, passes, corners, solution, trigger-delay summary) now
  comes from `AlignmentStore.new_run()`, and `AlignmentStore.latest()` searches there by default. Runs already in
  `data/scans/` are left where they are: pass `LOAD_FROM` the old folder to reuse one.

### Fixed
- **A pause or stop landing during a scheduled flow update now sticks.** The update kept sending, so it could start the
  pump or open a valve on a halted rig. It now stops at the next command and the halt is sent again. After a pause,
  `resume()` applies the interrupted row, valves before pump.
- **A scheduled 0 L/min row now always stops the pump.** It called `set_flowrate(0)` first, which raises for a pump
  calibration with a positive intercept, so `stop()` was never reached and the pump ran on. A stop that fails is now an
  error, and the row's valve changes are not applied.
- **`lab.resume()` no longer starts a pump that was off.** `SaflFlowController.resume()` sent `start_motor` after any
  pause, so pausing an idle rig and resuming it started the pump, possibly against closed valves. It now restarts only
  a pump that should be running: calling `start()` marks it so, `stop()` and `estop()` clear it. So after an estop,
  `rearm()` and `resume()` leave the pump off (logged as `resume_left_off`). After a restart of the program, the VFD's
  published state decides, and with no state the pump is left off and the pause note says so.
- **`lab.start()` and `lab.experiment()` refuse a rig that is not `RUNNING`.** After `pause()`, `end_run()`,
  `estop()`, or `estop()` then `rearm()`, they used to log "Experiment started" and run the clock while every
  scheduled action was refused, so experiment time passed and nothing was collected. They now raise `RuntimeError`
  before starting or writing anything (`experiment()` also leaves an existing checkpoint file in place), and the
  message names the state and what to call (`lab.resume()`, or `lab.rearm()` and then `lab.resume()`). Both also
  refuse once a run has begun on that `FlumeLab`, even a finished one: a second run used to overwrite the first one's
  duration, or its start time in `run.json`. Create a new `FlumeLab` for the next run. A halt landing while `start()`
  is under way no longer uses up the actions due at T=0.
- **`resume()` straight after `pause()` restarts the schedule.** The stopped scheduler loop takes up to one poll to
  exit; `resume()` saw it as still running, started no new one and reported `RUNNING` while nothing was collected. It
  now waits for the old loop first.
- **Camera output directories have one source of truth (#95).** `DslrCameraSubsystem.output_dirs` is now a read-only
  view taken live from the camera objects instead of a second copy that `set_output_root()` had to keep in step, and
  the `./captures/...` defaults are defined once (`DEFAULT_PI_OUTPUT_DIR`, `DEFAULT_OUTPUT_DIR_TEMPLATE`) instead of in
  three places each. `CameraArray` now honours `pi_cameras.output_dir` itself (it previously only took effect inside
  `setup_run()`), so `CameraArray.from_config()` in a script writes where the config says.
- **A simulated DSLR capture reports a path under its routed output directory** (was `<simulated>/...`), ending in
  `_simulated.jpg`, so a rehearsal exercises the routing. No file is created.
- **The tutorial notebook and docs no longer send you to `./captures/pi` (#96).** The camera docs explain the
  three-way resolution (configured `output_dir`, then `<run>/pi_cameras/`, then the default); the tutorial's hardware
  YAML drops its explicit camera `output_dir`s, which overrode the run directory, and the notebook reads the Pi
  directory from `pi_cameras.output_dir` instead of hardcoding it. The example config's comment matches.
- **Scheduled Pi and DSLR captures are tested end to end (#97).** `tests/test_capture_routing.py` fires the real
  scheduled actions from `setup_run()` and checks where the frames and the records of them land (run directory,
  configured `output_dir`, and no run directory), for both the simulated reports and the real write paths.
- **Pi clock offsets were biased by tens of milliseconds.** `CameraArray` read each Pi's clock with a fresh
  `python3 -c` per sample, i.e. after interpreter start-up, while assuming the reading sat mid-round-trip, so every
  target time was shifted differently per Pi (offsets of 52-68 ms against a chrony-confirmed < 1 ms). It now measures
  over one persistent connection and uses the shortest round trip. This affects `check_clock_sync()` and the offsets
  applied before every `trigger_capture()`, in every exposure mode.
- **Pi captures are removed from the Pi once fetched.** `CameraArray.fetch_images()` deletes the remote file once the
  copy on the PC matches its size, so `/tmp` on the Pi does not fill up in a long run. Pass `delete_remote=False` to
  keep it. A failed, empty or short download is not logged as a capture, and the Pi copy is kept.
- **`PumpCalibration.hz_for_lpm()` could command the wrong frequency.** When the fitted curve reached the target
  twice, the lowest root was used. Only the root where discharge rises with frequency is now used, and a
  `ValueError` is raised if there is none.
- **A null `dist_mm` from the water level gauge no longer raises a `TypeError`.** The last valid reading is held
  through brief dropouts. After `max_null_readings` nulls in a row (default 3), or before the first valid reading,
  `read_mm()` raises `RuntimeError` and `get_status()` reports no elevation.
- `examples/example_14_scheduled_tiled_scan_hook.py` reused one checkpoint across firings, so every firing after
  the first was a silent no-op; it now makes one per firing.
- **Reverse WTT12L scans were mislabelled.** The Pi agent computed every sample's `pos_mm` as if the axis moved in
  the positive direction, so any scan toward lower positions had its positions mirrored about its start point. An
  out-and-back average (the alignment notebook's block position) then landed near the reverse scan's start instead
  of the block, wrong by about half a scan length per axis (about 166 mm and 106 mm in the saved runs), and so was
  the Gocator translation solved from it. The agent now takes the direction from start versus end and includes the
  acceleration ramp distance. `laguna.robot.macron.profiler.recompute_positions()` rebuilds `pos_mm` for saved scans
  from their raw timestamps and sidecar (the file is left untouched).
- **`orient_scan` mirrored passes whenever `scan_y` was negative.** It multiplied the gantry's start-to-end direction
  by the mounting's sign on the travel axis, putting a forward pass behind its start and a reverse pass beyond it.
  The direction along travel now comes from start versus end alone.
- **`SurveyRunner` offset a tile by one swath in a rotated experiment frame.** The sensor edge placed on a pass's
  near edge was chosen from the gantry-axis mounting matrix although the tile steps along an experiment axis; it now
  goes through the frame's rotation. A rotated frame also scanned along the wrong gantry axis at 90/270 degrees: the
  runner now maps each experiment axis to the gantry axis that moves along it (`FrameRegistry.gantry_axis_for` /
  `experiment_axis_for`) and refuses a rotation that is not a multiple of 90 degrees before anything moves.
- `SurfaceScan.save_npz` wrote numpy scalars as `np.float64(...)` in its metadata, which `from_npz` could not read
  back, so such scans could not be reloaded. `save_npz` now writes plain values and `from_npz` reads the old files.

### Added
- **`laguna.postprocess`: saved scans to ground-surface DEMs.** Reads `.laz`, `.npz` or both. `orient` places each scan
  first: as saved, by one fixed `frame` transform, or from its own `.npz` metadata and the rig's `frames` section
  (`orient_scan`). Each scan then goes through an ROI rectangle and z
  window, include/exclude shapes (polygon, rectangle, circle), `lasnoise`, `lasground_new` and `las2dem`, and lands
  on a grid fixed by the ROI, so DEMs can be differenced cell by cell. Exclusion zones are removed before denoising
  and ground filtering, and their DEM cells are set to nodata rather than interpolated. Settings live in their own
  YAML file (`examples/example_postprocess.yaml`). `laguna-postprocess run|status` and `postprocess.run()` skip scans
  whose outputs match the input and settings, and report a failed scan without stopping the batch.
  `examples/example_16_postprocess_roi_editor.ipynb` draws the shapes on a plotted scan (`ShapeEditor`) and previews
  the DEM. Needs the new `postprocess` extra and LAStools. Linux/macOS only. `gantry_target_for()` and `retarget()` give NaN on gantry axes an instrument is not
  carried by (`carried_by`); `place()` skips them and surveys backfill them. A scan fails (rather than writing an
  empty or truncated DEM) when a stage leaves no points, the DEM is empty, or LAStools prints a licence warning.
- **Surveys can be scheduled from config.** A `surveys:` section (`laguna.survey_config`) takes `kind: tile` or
  `traverse` entries, the `Tile`/`Traverse` constructor arguments plus `interval_s`/`trigger_at` and
  `max_scan_speed_mm_s`; `swath_mm: auto` reads the live active area at each firing. Unknown keys are an error and
  `setup_run()` validates everything before anything connects or moves. Each firing plans afresh against a new, kept
  checkpoint under `<run dir>/surveys/`; a firing interrupted by a pause is not resumed automatically. Motion still
  goes through `safe_mode`, fences and the motion arbiter.
- **Survey checkpoints carry a geometry fingerprint.** `Survey.fingerprint()` hashes what each pass measures
  (instrument, travel axis, measuring start and end, swath alignment; not speeds, labels or the ramp start).
  `SurveyRunner` stamps it into the checkpoint's new `meta` and, at construction, refuses a checkpoint with completed
  passes for different geometry, or recorded without a fingerprint, with `SurveyCheckpointMismatch`. Nothing is
  deleted: `restart=True` moves the old file aside via `CheckpointStore.clear()`. Older checkpoints still load.
- **A survey pass with no `scan_speed` takes one from the scanner:** its configured `scan.feed_rate_mm_s`
  (`GocatorScanner.configured_feed_rate_mm_s`), else `solve_scan_rates()` capped at
  `SurveyRunner(max_scan_speed_mm_s=...)`, which is required for the automatic choice. An explicit speed is never
  overridden, and instruments without a solver (rangefinders) still fail loudly.
- **`SurveyRunner.run(place_results=True)`** fills `runner.placed` with each pass's result in experiment
  coordinates (`orient_scan` / `orient_profile`). The raw result is kept; a placement failure is logged to the
  event log (`survey_place`) and never aborts the survey.
- **`surveys:` entries can take a region of interest.** A `kind: tile` entry with `roi: {x_mm, y_mm, z_mm}` is planned
  by `Tile.from_roi()` (passes and overlap worked out from the swath and `min_overlap`), optionally along a
  `gantry_axis`. `origin`, `length_mm`, `width_mm`, `overlap` and `step_axis` come from the region and are refused alongside it.
- **`laguna-picam` CLI and `scripts/picam-remote.sh`** — snapshot or live-view
  a Pi camera from a remote client, relayed client → laguna → pi over SSH
  pipes (no ports opened). See `docs/subsystems/camera.md`. The Pi camera is
  exclusive, so don't leave a view open when a scheduled capture is due.
- **DSLR control is now part of laguna** (`laguna.camera.canon`, issue
  #60). It is vendored from Minsik's (@yukms)
  [dualcam-timelapse](https://github.com/yukms/dualcam-timelapse), which no
  longer needs to be cloned separately. Install it with the new `dslr`
  extra (`pip install -e ".[dslr]"`). Supports any number of cameras.
  - Each camera is bound by its EOS body serial on every connect and
    `resume()`, so cameras can't swap names when their USB ports change.
  - Pre-flight refuses to connect unless the camera is on M, the lens is on
    MF, and auto power-off is disabled. Every setting written is read back.
  - Every download is verified against the card copy. Card files are
    deleted (oldest first, verified files only) once free space drops below
    `card_reserve_shots`. A failed download is retried once.
  - `capture_target: ram` supports bodies with no SD card. The verified
    download is then the only copy. It applies to every camera, because
    libgphoto2 holds one capture target for the whole computer; a
    per-camera value is an error.
  - A failed capture escalates to a lab-wide pause.
  - `scripts/setup_dslr_udev.py` lists cameras by serial and installs
    `/dev/dslr_<name>` symlinks.
  - Pre-flight sets each camera's clock from the PC (`syncdatetime`), so
    EXIF times are correct. On the lab T7s they come out in UTC.
- **Tile scan lead-out.** A `Tile` with `accel_mm_s2` now sends each pass one ramp past its swath end
  (`Pass.overrun_end`), mirroring the lead-in, so the swath is covered entirely at constant speed and the slowdown
  happens outside it; `scan_with_gantry(capture_end_mm=...)` ends the capture at the swath end. The stop is
  fence-checked like any other end point, and it extends commanded travel by `v^2 / 2a` per pass.
- **`gocator.trigger_delay_s`** (default `0.0`, so nothing changes until calibrated), added to the wait before a
  gantry pass's trigger to cover the command-to-motion latency. `laguna.scanner.trigger_delay` fits it from
  forward/reverse block offsets, including `summarize_trigger_delay()` for repeats at one speed, and
  `laguna.viz.plot_trigger_delay()` plots them. Calibrate at the speed you will scan at.
- `Tile.from_roi()`: plan a tile from experiment-frame ROI bounds, with the swath read from the live active area;
  passes and overlap are solved (fewest passes keeping `min_overlap`, spread evenly), a region no wider than one
  swath is a single centred pass, and `gantry_axis=` fixes the gantry axis scanned on whatever the frame's rotation.
- `frames.experiment.origin`, an alternative to `translation` that names the gantry point which is the experiment
  origin, so changing `rotation_deg` does not move it.
- `laguna.viz.plot_survey_plan()`: top-down plan with origins, soft limits, sensor paths, swaths and, given a lab,
  the carriage path and the footprint the live mounting and active area will image.
- `laguna.scanner.block_finder.find_block()`: a local-bed block detector for uneven beds.
  `laguna.alignment_store.AlignmentStore` saves and reloads the intermediate results of an alignment run, so a rerun
  can skip a scan. `GocatorScanner.get_alignment()` reads the sensor's alignment transform.
- `calibration/gocator_alignment_and_seam.ipynb` (alignment, tile planning, seam analysis, trigger-delay
  calibration), moved here from `examples/` because it is a procedure that gets re-run.
- **`simulate=True` now rehearses every subsystem in
  `laguna.registry.SUBSYSTEM_REGISTRY`** — weir, flow, gauge, both camera
  subsystems, and both AL1342 rangefinders (`od2000`/`wtt12l`), not just
  gantry/gocator. Each builds a simulated driver
  (`SimulatedTeknicMotor`, `SimulatedVFD`, `SimulatedMassaSensor` in
  `laguna.simulation`; `pi_cameras`/`dslr_cameras`/`od2000`/`wtt12l` check a
  `simulated` flag directly, skipping the real MQTT broker/AL1342 HTTP
  path) — commands succeed and log exactly as they would against real
  hardware, so a rehearsal actually proves a schedule's weir moves, flow
  changes, camera triggers, and rangefinder activate/read calls all fire in
  the right order. Readings come back `NaN` (or `None` for non-numeric
  status fields) rather than a fabricated physically-plausible value — a
  rehearsal checks that the script and plan are well-formed and execute as
  scheduled, not physical feasibility (fence checking still is, and still
  runs for real). `_NO_SIMULATED_BACKEND` is empty today; kept as the
  fail-closed guard for whatever gets added to the registry next without a
  simulated path yet. A simulated Gocator scan is a small fixed-size
  synthetic surface (~80,000 cells, well under a megabyte) regardless of
  what the real scan config asks for, so a rehearsal with frequent scans
  does not accumulate large files.
- A rehearsal's event log can no longer land in the same file as a real
  run's: `simulate=True` suffixes the event-log filename with `_simulated`
  (even if `timing.event_log` was set explicitly, since the same config is
  often reused for both), and writes an explicit `flume_lab`/`simulate_mode`
  row at construction as a second, row-level safeguard.
- `lab.add("name")` / `lab.add_all()` — build and register subsystems
  straight from config via `laguna.registry.SUBSYSTEM_REGISTRY`, instead of
  constructing and `lab.add()`-ing each one by hand.
- `Config.explicit_sections` / `Config.config_file` — track which config
  sections were literally present in the loaded YAML (as opposed to
  `_get_defaults()`'s unconditional defaults) and where the file lives.
- **Two-tier logging.** `lab.event_log` (CSV) stays the terse archival
  record that ships alongside published data — state-changing actions and
  milestones only. Everything else (connections firing, broad motion
  commands, low-level detail) goes to a new operational log tier: standard
  Python logging, INFO by default, persisted to
  `<run_dir>/<run_id>/laguna.log` when a run directory is configured.
  `laguna.subsystem_logging.SubsystemLogging` — opt-in mixin giving a
  subsystem `self.log_event(...)` for the archival tier, auto-wired to the
  run's event log/clock by `lab.add()`. Adopted by weir, flow, pi_cameras,
  and dslr_cameras for their state-changing actions (`go_to_elevation`,
  `set_flowrate`/`start`/`stop`/`qin`/`qaux`, camera captures) — passive
  reads (gauge's `read_mm`, status polls) deliberately stay out of the
  archival log by default; see `log_as_event` below.
- `GantryController.move_to()`/`home()` now log to the operational log —
  one "started"/"completed" line per call regardless of how many G-code
  segments a move tessellates into (an arc can expand into dozens; those
  now log at DEBUG via `gcode.py`, no longer gated behind `dry_run`, which
  meant real runs logged nothing at that granularity at all before this).
- `EventLog` gained `event_id` (monotonic, continues correctly across a
  resumed run) and `refers_to` columns — **breaking CSV schema change**.
  `log()` now returns the new row's `event_id`.
- `FlumeLab.log_note(text, refers_to=None)` — add a free-text entry to the
  archival event log yourself, optionally pointing at a specific prior
  `event_id` (e.g. explaining why a run was paused, or annotating a
  failure after the fact).
- `FlumeLab(debug=True)` — sets every `laguna.*` logger to DEBUG at once
  (third-party libraries like paramiko stay pinned to WARNING), instead of
  editing `log_level` under each subsystem's config section individually.
- `log_as_event: true` — opt-in config key for `laguna.experiment.runner`'s
  scheduled status-polling closures (`_log_gauge`, `_log_weir_status`),
  for the rare case an infrequent poll (e.g. hourly) IS a milestone worth
  archiving. Defaults to `false`.

### Changed
- **Breaking: new `dslr_cameras` config schema.** Each camera now needs
  `serial` and `exposure: {iso, aperture, shutter}`. Optional keys are
  `imageformat`, `device`, `capture_target` and `card_reserve_shots`. `dualcam_path`,
  `config_path` and `port` are gone, and laguna no longer writes detected
  ports back into the experiment YAML.
- **Breaking:** `DslrCameraSubsystem.capture_all()` now returns
  `{name: CaptureRecord}` instead of `{name: Path | None}`.
  `DslrCameraSubsystem` now implements `pause`/`resume`/`stop`/`estop`.
- **Breaking:** Minimum supported Python bumped from 3.9 to **3.14**
  (`requires-python`, `ruff`/`black`/`mypy` target versions all updated to
  match). The repo's `.venv` is currently on 3.13.13 and will need
  recreating against a 3.14 interpreter; the `flumelab` conda env is
  already on 3.14.6.
- **Breaking:** `GantryController.from_config()` and
  `GocatorScanner.from_config()` now take the lab's whole `Config` object
  instead of just their own section dict, matching every other
  subsystem's new `from_config(config: Config)` contract — lets a
  subsystem pull sibling sections (e.g. rangefinders reading the shared
  `mqtt:` section to build their own `MqttSubscriber`) or `config_file`
  (DSLR cameras, resolving paths relative to the experiment YAML)
  uniformly. Update any direct `from_config(some_dict)` call site to pass
  the `Config` instead.
- `laguna.experiment.runner.setup_run()` now builds subsystems via
  `lab.add_all()` instead of re-parsing the YAML and instantiating each
  subsystem by hand — the same config-driven opt-in, with no behavior
  change to what gets built or how it's scheduled.
- `DslrCameraSubsystem.from_dict(config, main_yaml_path)` renamed to
  `from_config(config: Config)`.

### Fixed
- `mqtt` is no longer a standalone `SUBSYSTEM_REGISTRY` entry — it was
  reachable via `add_all()`/`simulate=True` even though nothing reads a
  standalone `lab.mqtt` (each rangefinder already builds its own private
  `MqttSubscriber`), and `laguna.simulation`'s drop-list didn't cover it,
  so a config with a top-level `mqtt:` section (e.g. one written just to
  override `broker_host`) could open a real broker connection during what
  was supposed to be a hardware-free rehearsal.
- `CameraArray.from_config()` defaulted `hosts` to the class's own
  `DEFAULT_CAMERAS` (real named lab cameras) instead of `[]` when a
  `pi_cameras:` section had no explicit `hosts:` key — silently targeted
  real hardware instead of no-op.
- `DslrCameraSubsystem.from_config()` now raises a clear `ValueError`
  instead of an opaque `TypeError` when `config.config_file` is `None`.

## [0.1.0] - 2026-08-03

Formalizes semantic versioning for a codebase that had already grown to cover:

- `FlumeLab` core: opt-in subsystem registration, shared clock, scheduler,
  and event log.
- Gantry motion control (Macron driver) with safety verbs, fence checking,
  and Pi-bridge transport.
- Weir, flow, and gauge subsystems for SAFL hydraulic hardware.
- DSLR and Pi camera capture subsystems.
- MQTT-based rangefinder ingestion (OD2000, WTT12L) and calibration.
- Gocator 3D scanner integration and survey planning.
- Experiment scheduling from CSV/Excel, checkpointing, and a runner CLI.
- Full-experiment simulation/rehearsal mode with no hardware attached.
