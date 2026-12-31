# Flow

Pump flow-rate control plus the two inflow solenoid valves. Lives at
`src/laguna/flow/`. Both the Fuji VFD pump drive and the Teknic ClearCore
that switches the qin/qaux solenoids are wired to the confluence node on
red.lab, which exposes each over its own MQTT interface — this subsystem
is an MQTT client, not a direct-serial driver; see
`src/laguna/flow/controller.py`.

## Why it exists

`flow` is one of the opt-in subsystems `FlumeLab` coordinates, following
the same shape as `weir`/`gauge`: `subsystem_name = "flow"`,
`connect()`/`disconnect()`/`get_status()`, registered via `lab.add(flow)`
→ `lab.flow`.

`FlowController` (`src/laguna/flow/controller.py`) is an ABC; the only
concrete implementation is `SaflFlowController`. Build it via
`SaflFlowController.from_config()`, which derives its MQTT topics from
the shared `mqtt.node_name` — `connect()` fails (returns `False`) rather
than raising if the confluence node can't be reached.

## Quick start

```python
from laguna.config import Config
from laguna.flow import SaflFlowController

config = Config(config_file="config/example_config.yaml")
flow = SaflFlowController.from_config(config)

flow.connect()
flow.qin = True             # open the main inflow solenoid
flow.qaux = False            # keep the auxiliary line closed
flow.set_flowrate(20.0)      # L/min
flow.start()                 # start the pump at that setpoint
print(flow.get_status())
# {'is_connected': True, 'flowrate_lpm': 20.0, 'qin_open': True, 'qaux_open': False,
#  'vfd_state': ..., 'vfd_estop': ..., 'vfd_setpoint_hz': ...}
flow.stop()
flow.disconnect()
```

## Two physically separate things under one subsystem

`SaflFlowController` talks to two independent confluence interfaces over
one shared `MqttSubscriber` (a single MQTT client avoids the
duplicate-client-ID reconnect fight documented in
`laguna.mqtt.subscriber.MqttSubscriber`):

- **The Fuji VFD** — confluence's `Fuji_Frenic_VFD` interface
  (`vfd_topic_status`/`vfd_topic_commands`/`vfd_topic_replies`) — sets
  pump speed by frequency and starts/stops it via request/reply commands
  (`set_setpoint_hz`, `start_motor`, `stop_motor`, `clear_faults`).
- **The shared ClearCore's `flow_valve` axis** — confluence's
  `Teknic_ClearCore` interface (`valve_topic_status`/
  `valve_topic_commands`/`valve_topic_replies`) — drives the `qin`/`qaux`
  solenoid digital outputs (`set_io` on channels 0/1), *not* any motion.
  It is the same physical ClearCore the weir gate axis lives on (one
  controller, two axes), published/commanded as its own confluence
  interface/topic set so the two subsystems don't step on each other.

## Flow-rate calibration: `calibration_file` vs. `C0`/`C1`/`C2`

`set_flowrate(lpm)` converts a requested flow rate (L/min) into the VFD
drive frequency (Hz) that actually produces it — the pump has no native
notion of L/min, only a frequency setpoint. That conversion needs a
per-pump/plumbing calibration; there are two ways to provide one.

**`calibration_file` (preferred)** — a CSV written by
`laguna.flow.calibration.PumpCalibration.to_csv()`, fitting a quadratic
curve `discharge_lpm = f(freq_hz)` against real measured points (command
a known frequency, measure the actual discharge — bucket and stopwatch, a
flow meter, whatever's available), then inverting that fit numerically to
answer "what Hz gives me this many L/min." See
[the API reference](../reference/flow.md#calibration) for
`PumpCalibrationPoint`/`PumpCalibration.fit()`/`hz_for_lpm()`. The CSV a
fit writes looks like this (made-up but plausible data — replace it with
real measurements from your own pump before trusting it):

```csv
# laguna pump calibration
device,example flume pump - main inlet
coeffs,"[0.0009999999999999968, 0.1000000000000002, -3.263375893225244e-15]"
hz_max,60.0
r_squared,1.0
created_at,2026-08-26T14:18:16

freq_hz,discharge_lpm
10.0,1.1
20.0,2.4
30.0,3.9
40.0,5.6
50.0,7.5
60.0,9.6
```

```python
from laguna.flow.calibration import PumpCalibration, PumpCalibrationPoint

points = [
    PumpCalibrationPoint(freq_hz=10.0, discharge_lpm=1.1),
    PumpCalibrationPoint(freq_hz=20.0, discharge_lpm=2.4),
    PumpCalibrationPoint(freq_hz=30.0, discharge_lpm=3.9),
    # ... at least 3 points; more, spread across the range you'll
    # actually use, gives a more trustworthy fit.
]
cal = PumpCalibration.fit("my pump - main inlet", points, hz_max=60.0)
print(f"r_squared: {cal.r_squared:.4f}")   # check the fit quality
cal.to_csv("config/my_pump_calibration.csv")
```

```yaml
flow:
  calibration_file: config/my_pump_calibration.csv
```

**`C0`/`C1`/`C2` (legacy)** — only used when `calibration_file` is unset.
Three floats plugged directly into `Hz = C2*Q^2 + C1*Q + C0` inside
`set_flowrate()` itself, with no separate fit-and-save step. **The
defaults shipped in `Config._get_defaults()`/`config/example_config.yaml`
(`C0=4.902, C1=58.49, C2=0.08956`) were found to be wrong on first live
hardware test** — they compute a 1 L/min request to 63.48 Hz, clamped to
the VFD's 60 Hz max, i.e. essentially full speed for what was meant to be
a low test rate. Don't rely on these numbers for any real pump without
re-deriving them (or, better, switching to a `calibration_file`) — a
single triple of coefficients also can't represent a curve that isn't a
clean quadratic the way a real fit-from-data calibration can.

## Config

```yaml
# weir/gauge/flow are MQTT clients of the confluence node on red.lab, not
# direct USB serial — their topics default to `{mqtt.node_name}/...`,
# so the one thing you actually need to set is mqtt.node_name matching
# red.lab's confluence_config.json "Node Name".
# mqtt:
#   node_name: "UCRS Confluence Node 1"

flow:
  calibration_file: config/my_pump_calibration.csv  # preferred — see "Flow-rate calibration" above
  C0: 4.902                  # legacy fallback, only used without calibration_file — see above
  C1: 58.49
  C2: 0.08956
  # command_timeout_s: 5.0    # seconds to wait for a confluence reply before failing
  # resume_lag_s: 10          # pump spin-up time — see "Spin-up lag" below
  # A topic_* key overrides the mqtt.node_name-derived default for a single
  # subsystem if ever needed, e.g.:
  # vfd_topic_status: "SAFL Confluence Node 1/Fuji_Frenic_VFD"
  # vfd_topic_commands: "SAFL Confluence Node 1/Fuji_Frenic_VFD/commands"
  # vfd_topic_replies: "SAFL Confluence Node 1/Fuji_Frenic_VFD/replies"
  # valve_topic_status: "SAFL Confluence Node 1/flow_valve"
  # valve_topic_commands: "SAFL Confluence Node 1/flow_valve/commands"
  # valve_topic_replies: "SAFL Confluence Node 1/flow_valve/replies"
  # Scheduling (choose one):
  # interval_s: 20            # poll status every 20 s (read-only)
  # use_schedule: true        # follow schedule CSV (pump_flow_lpm, qin_open, qaux_open columns)
```

The `flow:` section is commented out by default in
`config/example_config.yaml` — omit it entirely to disable the subsystem
if you don't have a pump/VFD attached. Build with
`SaflFlowController.from_config(config)`, not the constructor directly, so
the topic defaults get derived from `mqtt.node_name`.

## What `resume()` restarts

`resume()` starts the pump only if `start()` has been called and neither
`stop()` nor `estop()` since. A start that failed or got no reply still counts,
so `resume()` retries it and reports if it fails again. Otherwise nothing is
sent and `resume_left_off` is written to the event log.

So after `estop()` or `end_run()`, then `rearm()` and `resume()`, the pump
stays off and the valves stay closed until the next scheduled flow row or your
own `start()`.

If the controller has commanded nothing yet (a new process), `pause()` goes by
the VFD's published state. With no state to go by, the pump is left off and the
pause note says so.

If a pause lands while a scheduled flow row is still being sent, the pause is
sent again after it (`halt_reapplied` in the event log), and `resume()` applies
that row: valves first, then the pump. `resume()` waits for a row still being
sent. The next scheduled row replaces a held one, and after a stop or estop the
row is dropped (`row_abandoned`), even if `rearm()` follows at once.

## Spin-up lag: `resume_lag_s`

A pump takes time to reach full flow, but gauges and cameras are ready the
instant they are resumed. Set `resume_lag_s` (wall seconds, default 0) on
`flow:` — or on any other subsystem's config section, or as a
`resume_lag_s` attribute on the object — and the experiment clock waits for it:

- **`lab.resume()`** resumes every lagged subsystem first, with the clock
  still frozen and the rig still `PAUSED`, then blocks for the longest lag.
  Only then does the clock restart and everything else resume. The lag is not
  counted as experiment time. With no lag set, the order is unchanged.
- **`lab.start()`** starts the clock frozen at T=0. Before releasing it, the
  scheduler fires the lagged subsystems' own T=0 actions (for `flow`, the
  `use_schedule` setpoint row at `time_s == 0`), waits the lag, then starts
  runtime. A lag on a subsystem that has no T=0 action simply delays T=0. If
  one of those actions fails, the lab pauses with the clock still at 0.
- A pause, stop or estop during the lag ends the wait immediately and leaves
  the clock frozen. The lagged subsystems are sent the matching verb again, in
  case it landed before their `resume()` had finished. `lab.resume()` then
  tries again from the start of the lag.

The wait is logged as `spinup_wait` (and `spinup_aborted` if cut short).

Other behaviour worth knowing:

- **Ctrl-C during the lag** (or any exception out of `resume()`) re-pauses the
  lagged subsystems before it propagates, so the pump is never left running
  under a rig that reports `PAUSED`. The clock stays frozen.
- **Safety monitor.** `resume()` rearms the monitor *before* the lag, so a
  trigger that trips again while the pump spins up pauses the rig at once. The
  monitor latches a tier after it fires, which is why this matters after a
  monitor-driven pause.
- **Pre-roll blocks.** The T=0 action is fired on the calling thread (so the
  command is known to have gone out). A slow or hung action holds `start()`'s
  scheduler thread, or `resume()`, for up to the VFD command timeout (5 s by
  default). A pause and `resume()` during `start()`'s pre-roll waits for that
  action instead of firing it a second time, and `start()`'s own spin-up
  steps aside for the `resume()`.
- **Meant for pumps.** `resume_lag_s` on a motion subsystem would run its
  scheduled T=0 actions from `lab.resume()`. That is still a human-called
  verb, but put the lag on `flow`, not the gantry.

If a lagged subsystem's `resume()` raises or returns a note (for example
"pump did not restart"), the resume fails: the lab skips the wait, re-pauses
the lagged subsystems, stays `PAUSED` with the clock frozen, and logs
`spinup_failed`. Fix the cause and call `lab.resume()` again. If the start was
aborted before a lagged subsystem's T=0 action ran, `lab.resume()` runs that
action (still with the clock frozen) instead of calling the subsystem's
`resume()`, which would have no setpoint to restore. A T=0 action that fails
is retried on the next `resume()`, not dropped.

## Scheduling it via `setup_run()`

Same three-way choice as every other subsystem, via `schedule_action()`
in `src/laguna/experiment/runner.py`:

- **`interval_s: N`** — read-only `flow.get_status()` poll, logged to the
  event log.
- **`use_schedule: true`** — requires a schedule CSV with at least one of
  `pump_flow_lpm`, `qin_open`, `qaux_open` (see [schedule](schedule.md)).
  At every `time_s` row: the flow rate is set (linear interpolation), the
  pump is started if the interpolated rate is `> 0` else stopped, and both
  valve booleans are applied (step interpolation — they're not
  meaningfully interpolatable between rows). Missing columns default to
  `0.0`/`False` rather than erroring.

## Further reading

- [API reference](../reference/flow.md) — generated from docstrings.
- [Experiment runner](experiment.md) — how `flow:` config drives scheduling.
- [Schedule](schedule.md) — the CSV format and interpolation modes.
- `src/laguna/flow/controller.py` — the driver itself.
