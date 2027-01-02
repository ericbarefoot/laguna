# Laguna

Laguna runs hydraulic flume experiments from Python. You describe your rig in a YAML file and your experiment in a schedule, and one `FlumeLab` object coordinates the gantry, weir, pump, water-level gauge, cameras, rangefinders and laser scanner on a shared clock, with one event log.

You can learn it with no hardware attached, and rehearse an experiment before the water is on. A rehearsal runs your real script and schedule against pretend devices, so it finds mistakes in your plan. It does not predict what the flume will do. See [when a rehearsal is worth it](docs/getting-started/index.md#when-a-rehearsal-is-worth-it).

> [!WARNING]
> Laguna moves real motors and runs a real pump. `FlumeLab(..., simulate=True)` contacts no hardware for anything you add by name. Without it, commands go to the rig. Only the gantry has a software motion lock (`safe_mode`, on by default). **The weir, pump and valves have none: they act as soon as you command them.**

## Install

Laguna needs Python 3.14 or newer.

```bash
git clone https://github.com/ericbarefoot/laguna.git
cd laguna
python3.14 -m venv .venv
source .venv/bin/activate
pip install -e ".[viz]"
```

[Installation](docs/getting-started/installation.md) covers the optional extras.

## Try it: a rehearsal in five seconds

Save this as `first_rehearsal.py` and run it with `python first_rehearsal.py`. Nothing real can move.

```python title="first_rehearsal.py"
from pathlib import Path

from laguna.experiment import setup_run

Path("rehearsal.yaml").write_text("""
weir:
  use_schedule: true      # follow the schedule below
gauge:
  interval_s: 10          # read the water level every 10 s
""")

Path("schedule.csv").write_text("""time_s,weir_elevation_mm
0,150
30,140
60,130
""")

lab = setup_run("rehearsal.yaml", schedule="schedule.csv", simulate=True, speed_factor=20)
lab.start(duration=90).join()   # 90 experiment-seconds, 4.5 real ones
lab.disconnect_all()
```

It prints a run summary and writes two things to the current folder: `experiment_events_simulated.csv`, the record of what happened and when, and a folder under `runs/` for this run.

## Learn it

| If you want to | Read |
|---|---|
| Install Laguna and understand what you just ran | [Getting started](docs/getting-started/index.md) |
| Learn one skill at a time, all in rehearsal | [Tutorials](docs/tutorials/index.md) |
| See every instrument working in one experiment | [Full-experiment notebook](examples/tutorial_full_experiment.ipynb) |
| Take a rehearsed experiment to the flume | [From rehearsal to the rig](docs/tutorials/06-from-rehearsal-to-rig.md) |

## What you can attach

Each subsystem is opt-in. A section in your config file adds it, and leaving the section out means Laguna never touches that device.

| Config section | Device |
|---|---|
| `gantry` | Four-axis gantry (X, Y, Z, Theta) |
| `weir` | Motorised tailgate weir |
| `flow` | Pump drive, plus the inlet (`qin`) and auxiliary (`qaux`) valves |
| `gauge` | Ultrasonic water-level gauge |
| `gocator` | Gocator laser line scanner |
| `od2000`, `wtt12l` | Laser rangefinders |
| `dslr_cameras` | Canon DSLRs over USB |
| `pi_cameras` | Raspberry Pi cameras over the network |
| `joystick` | Wireless pendant for positioning the gantry by hand |

## Before you run anything in `examples/`

Read a script's switches before you run it, whatever its opening text says.

- **Examples 11, 12 and 13 act on the rig as soon as you run them.** They move the weir, cycle the valves and run the pump. Their opening text says nothing happens by default, but their switch is set to `True`.
- **The example 15 notebook enables gantry motion** if you run all its cells. Its switch is also set to `True`.
- Examples 02, 03 and 04 are out of date and stop with an error.

[issue #152](https://github.com/ericbarefoot/laguna/issues/152) tracks making every example safe by default.

## Develop

```bash
pip install -e ".[dev,scanner,viz]"
pytest
```

Tests use mocked connections and need no hardware. [`CLAUDE.md`](CLAUDE.md) sets out the project's priorities: safety first, then the data, then graceful recovery.

## Licence

MIT. See [LICENSE](LICENSE).
