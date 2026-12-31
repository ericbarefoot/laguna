# Camera

Three distinct camera paths, unified behind one `CameraManager` façade:
locally-attached cameras (OpenCV), a synchronized array of networked
Raspberry Pi cameras (SSH-triggered), and DSLRs via a wrapped external
package. Lives at `src/laguna/camera/`.

## The three paths

| Class | `subsystem_name` | What it talks to | Where |
|---|---|---|---|
| `LocalCamera` | — (used via `CameraManager`) | OpenCV, `cv2.VideoCapture` | `camera/local.py` |
| `CameraArray` | `pi_cameras` | Raspberry Pis over SSH/paramiko | `camera/network.py` |
| `DslrCameraSubsystem` | `dslr_cameras` | Any number of Canon EOS DSLRs via `gphoto2`, bound by body serial | `camera/dslr.py`, `camera/canon.py` |

`CameraArray` and `DslrCameraSubsystem` each register with `FlumeLab`
directly via their own `subsystem_name` (`pi_cameras` / `dslr_cameras`).
`CameraManager` is a separate, higher-level façade for when you want one
object managing several local + networked cameras together (its own config
takes a `cameras:` list, not the `pi_cameras:`/`dslr_cameras:` top-level
keys `setup_run()` uses — see below).

## Networked Pi array — synchronized capture

`CameraArray.trigger_capture()` SSHes into every configured Pi concurrently
(one thread per host) and fires the shutter with a **lead time** — each Pi
is told to capture `lead_time` seconds in the future, not immediately — so
that clock/network jitter on the SSH round-trip doesn't desynchronize the
shots. Default lead time: `DEFAULT_LEAD_TIME` in `network.py`.

After capture, `CaptureResult.capture_time_mid_pc` timestamps let you
measure how tight the sync actually was. `assess_spread()` labels the
result:

| Spread | Label |
|---|---|
| < 20 ms | `EXCELLENT` |
| < 50 ms | `GOOD` |
| < 200 ms | `MARGINAL` |
| ≥ 200 ms | `POOR` — likely an NTP sync problem between Pis |

```python
from laguna.camera.network import CameraArray

array = CameraArray(hosts=["antares.laguna", "sirius.laguna"], ssh_user="pi")
array.connect()
results = array.trigger_capture(lead_time=5.0)
fetched = array.fetch_images(results, output_dir="./captures")  # SFTP pull
```

`fetch_images()` deletes each frame from the Pi once the PC copy is the same
size as the Pi file, so the Pi's `/tmp` does not fill up. Pass
`delete_remote=False` to keep the Pi copies. A failed, empty or short download
leaves the Pi file in place (and may leave a `.part` file on the PC).

`check_clock_sync()` and `check_connectivity()` are worth running once
before a real experiment — they exist specifically because SSH+NTP drift is
the main failure mode here, not the capture itself.

## DSLR — Canon EOS over gphoto2

`laguna.camera.canon` drives the cameras directly. It started as a vendored
copy of Minsik's (@yukms)
[`dualcam-timelapse`](https://github.com/yukms/dualcam-timelapse) (issue
#60), so there is no longer a separate repo to clone. Install the optional
extra with `pip install -e ".[dslr]"`. It only runs on Linux, and
[Camera USB setup](../CAMERA_USB_SETUP.md) explains how to keep GVFS from
grabbing the cameras.

How it behaves:

- **Cameras are bound by body serial, never by port.** A gphoto2 port
  (`usb:001,005`) changes every time the camera re-enumerates, and the T7
  reports an empty USB serial, so the serial read from the camera itself is
  the only reliable identity. `connect()` and `resume()` open each attached
  camera, check its serial, and bind it under its configured name. Port
  order never matters, so two cameras can't silently swap output folders.
- **Pre-flight refuses rather than warns.** A camera won't connect unless
  its mode dial is on **M**, its lens is on **MF**, and auto power-off is
  disabled; an asleep T7 drops off USB. Exposure, image format and
  capture target (the memory card) are written to the camera and read
  back. Each camera's clock is set from the PC so EXIF times can be
  trusted.
- **Connect is all-or-nothing.** If one configured camera is missing,
  none of them connect.
- **Every capture is verified, and card copies are a rolling backup.**
  Each file (both halves of a RAW+JPEG pair) downloads to a `.part` file,
  is checked against the card copy's size and file signature, and only
  then gets renamed. Copies on the card are deleted oldest-first, and only
  once free space drops below `card_reserve_shots` and the download has
  been verified. A download that fails is retried once (the shutter has
  already fired, so this costs no timing).
- **Cardless bodies:** `capture_target: ram` sends shots to the
  camera's RAM instead, and each shot is released from RAM after download.
  There is no second copy, so a failed download is a lost frame, which
  still pauses the lab. **`capture_target` applies to every camera.**
  libgphoto2 keeps one capture target for the whole computer (in
  `~/.config/gphoto/settings`), not one per camera, so setting it per
  camera would let one camera overwrite another's. On hardware, that sent
  a cardless body to "card", and each of its captures hung for 90 s.
  Either every camera has a card, or all of them use `ram`.
- **A failed capture pauses the lab.** `capture_all()` never retries,
  because a missed frame can't be retaken later. The runner escalates any
  failure with `lab.escalate()`, and the `capture_failed` event names any
  card files you can still recover. `resume()` re-binds by serial, so you
  can power-cycle or recable a camera while the lab is paused.
- **Filenames are unique:** `<camera>_t<runtime>_<wall time to the ms>.jpg`.
  When run directories are enabled, cameras with no `output_dir` of their
  own write to `<run dir>/dslr_cameras/<camera>/`. A camera with an
  explicit `output_dir` keeps it.

```python
lab.add("dslr_cameras")                  # from the config's dslr_cameras: section
lab.connect_all()                        # binds by serial, runs pre-flight
records = lab.dslr_cameras.capture_all() # {name: CaptureRecord(files, card_files, error)}
```

To find each camera's serial, and optionally give it a `/dev/dslr_<name>`
symlink for its hub port, run:

```bash
python scripts/setup_dslr_udev.py --config config/my_run.yaml
```

## Fixed exposure and white balance

By default the Pi agent uses libcamera's **automatic** exposure (AE) and white
balance (AWB). Because the camera is opened fresh for each capture, both
algorithms restart from scratch every frame and have only a few frames to
settle, so brightness and colour vary through a run (and between Pis). For
anything quantitative, fix them.

```yaml
pi_cameras:
  hosts: [antares.laguna, sirius.laguna]
  exposure:
    mode: calibrated                              # auto (default) | manual | calibrated
    calibration_file: ./pi_camera_calibration.json
```

| Mode | Behaviour |
|---|---|
| `auto` | AE/AWB on. Historical behaviour and the default. A warning is logged at run start. |
| `manual` | Fixed `exposure_time_us`, `analogue_gain`, `awb_gains: [red, blue]` from the config; `per_host:` overrides individual values for one Pi. |
| `calibrated` | Per-host values from `calibration_file`, produced by the procedure below. |

### Calibrating at the start of an experiment

Do this under the lighting the run will use — lamps on and warmed up, water
at the working level.

```bash
laguna-picam --config config/my_config.yaml calibrate
```

Each Pi runs AE/AWB for `warmup_s` seconds (default 5), samples several frames
and reports the median exposure time, gain and colour gains. A host whose
frames (sampled over a few seconds after the warm-up) still disagree by more
than 5 % is marked `NOT CONVERGED` — wait for the scene to settle and run it
again. A calibration with an unconverged camera is **not saved**, even with
`--yes`, unless you pass `--allow-unconverged`; the interactive prompt names
the unconverged cameras. A preview JPEG per camera is downloaded
next to the calibration file (`<name>_previews/`); look at them, then confirm
at the prompt. The values are written only if **every** camera calibrated and
you confirm, so a calibration never covers some of the cameras. A camera that
prints `AT AE LIMIT` converged, but only because it ran out of range: **both**
exposure and gain are at AE's own caps. Those caps come from the camera's
libcamera tuning file (`rpi.agc`, `normal` mode), not from the sensor: on an imx477
AE stops at a 66666 µs shutter and gain 16, well inside the sensor's 85 ms frame and
gain maximum of 22.26, so a warning keyed to the sensor limits would never fire.
Exposure at its cap alone is normal (AE still raises gain), so only both pinned is
flagged. Each cap is the smaller of AE's cap and the hardware limit; if the tuning
file cannot be read the hardware limits are used, and if a cap cannot be found at
all nothing is flagged. The scene is too dark, and every locked frame will be
under-exposed or noisy. Add light and re-calibrate. The previews are removed from the Pi's `/tmp` once downloaded.

The calibrated brightness is not guaranteed to equal what `auto` produced
before: calibration uses `picamera2`'s AE, while the legacy `auto` path uses
`picamzero`. Compare the preview with a typical `auto` frame, and hand-edit the
gain or exposure in the calibration file if you want it brighter. An existing
file is not replaced unless you pass `--overwrite`, and then the old one is
kept beside it as `<name>.<utc>.bak`.

The file is plain JSON (`format`, `hosts: {host: {exposure_time_us,
analogue_gain, awb_gains}}`); edit a value by hand if you want a different
exposure from the one auto picked. Keep it with the run's data.

Then start the run with `mode: calibrated`. Every capture applies those
values with AE/AWB **off**.

### Guarantees

- A locked mode never degrades to auto. A missing, unreadable or incomplete
  calibration file raises when the config is read, before the run starts. If
  the Pi has no `picamera2`, the capture fails (and is reported as a missed
  capture) rather than producing an auto-exposed frame.
- The Pi opens the camera up to 6 s before the target time and discards frames
  until the camera reports the requested values, so the shutter fires at the
  target. Settling never runs past the target: if the values have not landed
  by then, the frame is taken anyway and flagged `exposure_mismatch`. Because
  camera start-up needs room, locked modes default to a **10 s lead time**
  (5 s in `auto`); an explicit `lead_time` still wins. A locked frame whose
  exposure starts too far from its target is kept but logs `capture_off_target`
  (see below).
- **Timing is the sensor's, not the call's.** In a locked capture the times come
  from the frame's `SensorTimestamp`, converted to wall time. Following
  picamera2's convention, that timestamp is one exposure *after* the exposure
  began, so `capture_time_start` is the timestamp minus the exposure time,
  `capture_time_mid` is the timestamp minus half the exposure time, and
  `latency_ms` is start minus target. These are first-row times; the sensor has a
  rolling shutter. **Not yet verified against an external clock:** the libcamera
  API documentation says the timestamp is when the first row is exposed, which
  would put the start one exposure later than this agent reports. picamera2's own
  `flush` uses the same convention as the agent, so the two are consistent, but the
  absolute time needs a check (film a millisecond timer or a timed LED and compare
  with `capture_time_mid`). If the timestamp is missing or maps outside the capture window,
  the agent falls back to the time of the capture call and reports
  `timing_source: call` — that fallback can be off by a frame period plus save
  time.
- **The shutter is aimed with `flush`.** The cameras free-run, and a plain
  `capture_request()` returns whichever frame completes next, which may have
  started exposing a frame or more before the call. The agent instead asks
  picamera2 for the first frame that starts exposing after *target − half a
  frame duration* (`capture_request(flush=...)`), starting its wait at that
  instant. The frame start therefore lands within about half a frame of the
  target, and the cross-camera spread is bounded by one frame duration (an imx477
  at full resolution has an 85.3 ms frame, so about ±43 ms and 85 ms). Anything
  tighter needs hardware frame sync. A picamera2 without `flush` still captures
  but logs a warning and reports `frame_flushed: false`.
- **Four frame buffers.** picamera2's still configuration defaults to one buffer,
  with which frames arrive only every 2nd or 3rd frame period, so the frame
  `flush` returns can begin exposing 100-250 ms after the flush instant (measured
  on antares and sirius: median 100 ms, 7 of 20 within a frame). The locked
  capture asks for four, which brought every trial within one frame (median
  45 ms, max 77 ms). Buffers come from the camera's CMA memory; if they cannot
  be allocated the capture fails with a clear error and is **not** retried with
  fewer, which would quietly bring the late frames back.
- **Off-target frames are flagged.** A locked frame whose exposure started more
  than half a frame duration plus 50 ms from the target — early *or* late (92.7 ms
  at an 85.3 ms frame) — is kept and logs `capture_off_target` (the 50 ms slack
  covers clock-offset measurement error).
- **Clock offsets are measured over a persistent connection.** Each Pi runs one
  Python loop that answers a line per request, and the offset comes from the
  sample with the shortest round trip. The earlier one-shot method read the
  Pi's clock only after interpreter start-up, which biased every offset by tens
  of milliseconds, differently per Pi (chrony showed both within 1 ms of the PC
  while the coordinator reported 52-68 ms).
- `FrameDurationLimits` is set to cover the requested exposure, since libcamera
  clamps exposure to the frame duration. A sensor that still cannot reach it
  (e.g. a long exposure on a camera that tops out lower) shows up as
  `exposure_mismatch`.
- `per_host:` entries naming a host that is not in `hosts:` are an error, not
  ignored.
- The agent returns what the camera *reported* for each frame. The event log's
  `capture` row carries `exposure_mode`, `exposure_time_us`, `analogue_gain` and
  `colour_gains`; a frame that differs from what was commanded (beyond sensor
  quantisation, 5 %) also logs an `exposure_mismatch` warning. Those warnings
  are logged before the image is downloaded, so a failed download does not lose them. They record the Pi-side path, which is
  deleted once the download is verified, so match a warning to its local frame by host
  and file name (local files are `<host>_<name>`). `exposure_settings`
  at run start records the mode and values in force.
- In `auto` mode with the legacy path, per-frame values are not available.

### Previewing with the same settings

```bash
laguna-picam --config config/my_config.yaml snap 1 --locked -o shot.jpg
```

`--locked` applies the config's `exposure` for that camera to `snap`/`stream`
(or give `--shutter-us`, `--gain` and `--awbgains R,B` together).

Not covered by simulation: `simulate=True` exercises the config, the
calibration file and the event log, but it cannot tell whether the chosen
values suit the real lighting — only a calibration on the real rig can.

## Remote view and snapshot (`laguna-picam`)

For a human looking at a Pi camera from another machine, with commands going
client → laguna → pi and image bytes coming back pi → laguna → client over the
SSH pipes (no ports opened, nothing to configure on the Pi beyond `rpicam-*`
or `libcamera-*`, which Pi OS ships).

On laguna, `pip install -e .` provides `laguna-picam`:

```bash
laguna-picam --config config/my_config.yaml list
laguna-picam --config config/my_config.yaml snap 1 -o shot.jpg   # 1 = first pi_cameras.hosts entry
laguna-picam --config config/my_config.yaml stream 1 | ffplay -f mjpeg -i -
```

On the client, `scripts/picam-remote.sh` does the first hop and saves/plays
locally (needs `ffplay` or `mpv` for `view`):

```bash
export LAGUNA_SSH_HOST=laguna
export LAGUNA_PICAM=~/miniforge3/envs/flumelab/bin/laguna-picam   # non-interactive ssh has no conda
export LAGUNA_CONFIG=~/mysoftware/laguna/config/my_config.yaml
alias picam='/path/to/laguna/scripts/picam-remote.sh'

picam list
picam snap 1                 # saves ./<host>_<utc>.jpg on the client
picam view 1 --framerate 10  # live MJPEG window
```

Requirements and limits:

- laguna → Pi login must be non-interactive (`BatchMode`): use a key without a
  passphrase, or load it into an agent on laguna.
- The Pi camera is **exclusive**. A stream left open when a scheduled capture
  fires makes that capture fail, and a missed frame cannot be re-taken. Close
  the view before a scheduled run, or between its capture times.
- This is for looking, not data collection: nothing is logged to the event log
  and no timing metadata is recorded.

## Config, via `setup_run()`

`src/laguna/experiment/runner.py`'s `setup_run()` looks for two independent
top-level YAML sections — a config can have either, both, or neither:

```yaml
pi_cameras:
  hosts: [antares.laguna, sirius.laguna]
  ssh_user: ucrs
  ssh_key: ~/.ssh/id_rsa
  # output_dir: /mnt/frames   # optional — see "Where frames are written"
  interval_s: 60          # or trigger_at: [30, 90] or use_schedule: true

dslr_cameras:
  trigger_at: [0, 30, 60]
  capture_target: card    # or ram, for a body with no SD card
  card_reserve_shots: 500
  cameras:
    Hangang:
      serial: "852078018710"
      imageformat: RAW + L
      exposure: {iso: "800", aperture: "5.6", shutter: "1/125"}
      # output_dir: ./captures/Hangang   # optional — see "Where frames are written"
```

### Where frames are written

Each subsystem resolves its output directory the same way, first match wins:

1. **A configured `output_dir`** (`pi_cameras.output_dir`, or a DSLR camera's own
   `output_dir`) — a deliberate choice such as a separate drive, so it beats
   everything, run directory included.
2. **The run directory**: `<timing.run_dir>/<run_id>/pi_cameras/` for the Pi array,
   `.../dslr_cameras/<camera>/` for each DSLR. `timing.run_dir` defaults to
   `./runs`, so this is what you get unless you set an `output_dir` or turn the run
   directory off with `run_dir: null`. This
   keeps a run's frames, scans and event log in one folder.
3. **The default**, only when `timing.run_dir` is null: `./captures/pi` (`DEFAULT_PI_OUTPUT_DIR` in
   `laguna.camera.network`) and `./captures/<camera>`
   (`DEFAULT_OUTPUT_DIR_TEMPLATE` in `laguna.camera.dslr`), relative to the working
   directory. Each default is defined once and used by both the real and the
   simulated subsystem.

`setup_run()` applies this once at start-up. From a script you can read the answer
instead of guessing: `lab.pi_cameras.output_dir` for the Pi array and
`lab.dslr_cameras.output_dirs[name]` (read-only, taken live from the camera
objects) for a DSLR. Capture code reads these at capture time, so moving one takes
effect on the next capture.

Inside the run directory, with two DSLRs (`dslr1`, `dslr2`) and three Pis:

```
<timing.run_dir>/<run_id>/
├── run.json
├── laguna.log
├── gocator/                      # scans, when a Gocator is configured
├── dslr_cameras/
│   ├── dslr1/   dslr1_t0000012.5_20261129T062852.465Z.cr2 …
│   └── dslr2/   dslr2_t0000012.5_20261129T062852.465Z.cr2 …
└── pi_cameras/
    ├── antares.laguna/   antares.laguna_t0000012.5_20261129T062852.465Z.jpg …
    ├── sirius.laguna/    sirius.laguna_t0000012.5_20261129T062852.465Z.jpg …
    └── capella.laguna/   capella.laguna_t0000012.5_20261129T062852.465Z.jpg …
```

Each camera has its own subdirectory (a DSLR is named by its config key, a Pi by
its hostname as written in `pi_cameras.hosts`). The event log is separate: it is
`timing.event_log`, by default `./experiment_events.csv` in the working directory.
Gocator scans are routed the same way, to `<run>/gocator/`, unless
`gocator.output_dir` is set.

DSLR frames are recorded in the run manifest (`run.json`) as they are written; Pi
frames are not, so list the Pi directory itself (`pi_cameras/*/`).

### Frame file names

DSLR and Pi frames share one convention
(`laguna.camera.naming.frame_stamp`):

```
<camera>_t<runtime>_<UTC wall time>.<ext>
Nakdong_t0000012.5_20261129T062852.465Z.cr2
antares.laguna_t0000012.5_20261129T062852.465Z.jpg
```

- `t<runtime>` is experiment runtime in seconds at the trigger — the schedule row's
  time, so it matches the schedule and the event log, and sorts correctly.
- The wall time is **UTC** to the millisecond, with a trailing `Z`, whatever the
  machine's timezone. (DSLR names used local time before.) For a Pi it is the
  *scheduled* capture instant on the PC clock, so every Pi in one trigger carries the
  same stamp, and a DSLR and a Pi fired by the same trigger can be paired by runtime.
- A Pi's own file name (`capture_<UTC>.jpg` under `/tmp/laguna_captures` on the Pi) is
  transient: it is deleted once the download is verified, and it is not the local
  name. Event-log warnings (`exposure_mismatch`, `capture_off_target`) give both: `file=`
  is the local path the frame has or will have, `remote=` is the Pi path.

In a `simulate=True` rehearsal no image files are written, but the paths each
capture reports (event log, manifest) are the routed ones, so a wrongly routed
directory shows up before a real run. Simulated names end in `_simulated.jpg`.

With `use_schedule: true`, the schedule CSV's `pi_cameras` / `dslr_cameras`
columns (if present) gate which scheduled time points actually fire a
capture — see [Schedule](schedule.md). If the CSV has no such column,
capture fires at every `time_s` row.

## Log format and file naming

Camera agents run on distributed Raspberry Pi nodes that may be in different
timezones. All timestamps are anchored to UTC so that logs and filenames from
multiple hosts can be compared directly.

**Log lines** (written by `agent.py` to stderr, streamed back to the coordinator):

```
[agent 14:23:45.123Z/10:23:45] Sleeping 4.997s until target_time...
```

The format is `HH:MM:SS.mmmZ` (UTC) followed by `/HH:MM:SS` (local time on that
Pi). `utc_local_ts()` in `camera/agent.py` produces both strings. The helper
lives in the agent script because that file is copied to the Pi and run with
plain `python3`, and the Pi does not have the `laguna` package installed.

**Image filenames on the Pi** use ISO 8601 UTC derived from the scheduled
`target_time`, not the wall-clock time of the actual shutter:

```
capture_20240115T142345123Z.jpg   # YYYYMMDDTHHMMSSfffZ
```

This name only exists on the Pi, until the download is verified. The file on the PC
is named `<host>_t<runtime>_<UTC>.jpg` in a per-Pi directory — see
[Frame file names](#frame-file-names).

## Further reading

- [API reference](../reference/camera.md) — generated from docstrings.
- [Camera USB setup](../CAMERA_USB_SETUP.md) — udev rules, GVFS-vs-gphoto2 USB conflicts.
- [Experiment runner](experiment.md) — how `pi_cameras:`/`dslr_cameras:` config drives scheduling.
- `src/laguna/camera/` — `local.py`, `network.py`, `dslr.py`.
