# Quick start

In about ten minutes you will rehearse an experiment that lowers a weir while logging the water level, pause it halfway, and read the record it leaves. Everything here is a rehearsal, so nothing real can move.

You need Laguna [installed](installation.md).

## 1. Make a working folder

Laguna writes its output to the folder you run it from, so start in an empty one outside the clone.

```bash
mkdir ~/flume-practice
cd ~/flume-practice
```

## 2. Describe the rig

Save this as `rehearsal.yaml`:

```yaml title="rehearsal.yaml"
weir:
  use_schedule: true      # follow the schedule file
gauge:
  interval_s: 10          # read the water level every 10 s
```

Each section switches one subsystem on. This lab has a weir and a gauge, and nothing else.

## 3. Describe the experiment

Save this as `schedule.csv`:

```csv title="schedule.csv"
time_s,weir_elevation_mm
0,150
30,140
60,130
```

At each `time_s`, the weir is sent to the elevation in that row.

## 4. Rehearse it

Start `python` in the same folder and enter:

```python
from laguna.experiment import setup_run

lab = setup_run("rehearsal.yaml", schedule="schedule.csv", simulate=True, speed_factor=5)
```

`setup_run()` reads both files, connects the subsystems and registers the timed actions. It does not start the experiment. `speed_factor=5` makes five experiment-seconds pass every real second, and it is only accepted in a rehearsal.

Now start it. `start()` returns straight away, so you can keep typing while the run goes on:

```python
run = lab.start(duration=90)
```

## 5. Pause and resume

Within the next 18 real seconds, enter:

```python
lab.pause(reason="checking the water")
print(lab.safety_state, round(lab.clock.elapsed()))
```

The state is `SafetyState.PAUSED`. Every subsystem has been quieted, and the experiment clock has stopped too, so a pause does not use up experiment time. Carry on with:

```python
run = lab.resume()
run.join()      # wait for the end
```

!!! note "`lab.stop()` also pauses"
    On the lab itself, `stop()` is another name for `pause()`. To end a run early, use `lab.end_run()`. For an emergency, use `lab.estop()`.

When the 90 seconds are up, Laguna ends the run itself and prints a summary like this:

```text
====================================================
  Run Ended
====================================================
  Started   2027-01-01 00:22:17
  Runtime   90.1 s of 90 s  (1.5 min)
  Log       experiment_events_simulated.csv

  Subsystems
    gauge          connected
    weir           connected

  Events
    weir             go_to_elevation               3×
====================================================
```

Finish by disconnecting:

```python
lab.disconnect_all()
```

## 6. Read what it recorded

```python
import pandas as pd

events = pd.read_csv("experiment_events_simulated.csv")
print(events[["runtime_s", "subsystem", "event_type", "notes"]].to_string(index=False))
```

You will see three `go_to_elevation` rows at about 0, 30 and 60 seconds, and your pause with its reason. Times are experiment time.

The gauge readings are not there. The event log records what was *done* to the experiment, and readings are left out unless you ask for them by adding `log_as_event: true` to the `gauge` section. In a rehearsal each reading is `nan`, because there is no water to measure and Laguna does not invent a number.

Each lab also gets its own folder in `runs/`:

- `laguna.log` is the detailed running commentary.
- `run.json` records when the run started, paused and ended, and lists any files it produced.

!!! warning "A rehearsal checks your script, not your flume"
    It catches a schedule that fires in the wrong order, or a path through a keep-out zone. It does not warn about most misspelt config keys, which are [ignored](../manual/configuration.md#how-the-file-is-read). It cannot tell you that a target is out of reach, a sensor is mounted backwards or a valve is stuck.

## Where next

- [Follow a schedule](../tutorials/01-follow-a-schedule.md) adds the pump and valves.
- [All tutorials](../tutorials/index.md)
