# Configuration

One YAML file describes the rig. To build it step by step, see
[Configure the rig](../guides/configure-the-rig.md).

## How the file is read

- **Only the sections that you write are used.** `lab.add_all()` and `setup_run()` build
  the subsystems that appear in the file. To leave out an instrument, delete its section.
- **Your values are merged with the defaults**, key by key. A list, such as `gantry.axes`
  or `gantry.fences`, replaces the default list completely.
- **An empty section must be written `weir: {}`.** A bare `weir:` raises a `TypeError`.
- Relative paths are taken from the directory where you start Python, not from the
  location of the config file.
- Most unknown keys are ignored without a warning, so a typo silently leaves the default.
  Only surveys reject keys that they do not know.

## Sections

| Section | Instrument | You normally set |
|---|---|---|
| `timing` | Logs and run folders | `event_log`, `run_dir` |
| `mqtt` | The node behind flow, weir and gauge | `broker_host`, `node_name` |
| `gantry` | Gantry | `host`, `ssh_user`, `ssh_key`, `axes`, `fences` |
| `frames` | Coordinates | `experiment`, `instruments` |
| `flow` | Pump and valves | `calibration_file`, a trigger |
| `weir` | Tailgate | `home_offset_mm`, a trigger |
| `gauge` | Water level | `sensor_index`, `offset_mm`, a trigger |
| `gocator` | Laser scanner | `ip`, `scan`, `mounting`, a trigger |
| `surveys` | Scan patterns | One block for each survey |
| `pi_cameras` | Raspberry Pi cameras | `hosts`, `ssh_user`, `ssh_key`, a trigger |
| `dslr_cameras` | Canon cameras | `cameras` with a `serial` each, a trigger |
| `od2000`, `wtt12l` | Rangefinders | `al1342_host`, `pdin_port` |
| `joystick` | Pendant | `speed_mm_s`, `max_speed_mm_s` |

`config/example_config.yaml` has an example of every section. Copy it rather than edit it.

!!! warning "The example's numbers belong to one rig"
    Soft limits, travel lengths, `mm_per_unit` and instrument offsets must be measured on
    yours. Two of the example's own numbers disagree with each other. See
    [Limits and fences](gantry.md#limits-and-fences).

## Settings with a default that can hurt

| Setting | Default | Consequence |
|---|---|---|
| `flow.calibration_file` | None | About 1 L/min or more runs the pump at 60 Hz |
| `gocator.scan.formats` | None | Scheduled scans are not saved |
| `gantry.fences` | Empty | No move is checked against obstacles |
| Soft limits in `gantry.axes` | None | The controller gets no travel limits from laguna |
| `gocator.mounting` | Sensor axes as they are | Scans are not turned into gantry coordinates, and survey passes can be shifted |
| `pi_cameras.exposure` | Automatic | Brightness drifts from frame to frame |
| `gantry.safe_mode` | `true` | Scans and surveys are refused until you turn it off |

## Triggers

Each scheduled section takes one of these. Two together raise an error.

| Key | Meaning |
|---|---|
| `interval_s: 30` | Every 30 s. The first is at 30 s, not at 0 |
| `trigger_at: [0, 600, 1200]` | At these times, in experiment seconds |
| `use_schedule: true` | At the rows of the schedule CSV |

See [Schedules](schedules.md) for what each instrument does when it is triggered.

## Coordinates

`frames` lets you name a place in the experiment instead of a gantry position.

```yaml
frames:
  experiment:
    translation: [500, 300, 0]
  instruments:
    gocator: {translation: [0, 0, -325]}
    od2000: {translation: [52, -18, 0]}
```

- `experiment.translation` is added to a gantry position to give an experiment position.
- Each instrument's translation is where it measures, relative to the gantry's commanded
  point.

`lab.place("od2000", [x, y, z])` then puts that sensor over an experiment point. Surveys
use experiment coordinates. Fences, soft limits, `move_to()` and `gocator.scan.end_mm` use
gantry coordinates.

## Waiting for the flow to settle

`resume_lag_s` in a subsystem's section makes `start()` and `resume()` wait that many
seconds with the experiment clock frozen. Actions at time 0 for that subsystem run before
the wait.
