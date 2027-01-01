# 5. Schedule your own action

Laguna schedules the common jobs from the config file. When you need something of your own, write a function and put it on the same clock. Here you will measure the bed at three stations along the flume, every 60 seconds.

**This is a rehearsal.** The gantry is pretend and every reading is `nan`.

## Describe the rig

Save as `stations.yaml`. The `bed_stations` section is your own invention. Laguna ignores it, and you will read it yourself:

```yaml title="stations.yaml"
gantry:
  safe_mode: true
od2000:
  pdin_port: 2
  al1342_host: 192.0.2.1      # a placeholder address, never used in rehearsal
frames:
  instruments:
    od2000:
      translation: [52, -18, 0]
bed_stations:
  interval_s: 60
```

## Write the action

```python
import csv
import logging

from laguna.experiment import schedule_action, setup_run
from laguna.robot.macron import MotionHalted

STATIONS = [[100, 100, 0], [150, 100, 0], [200, 100, 0]]


def make_action(lab):
    def measure_stations():
        started = lab.clock.elapsed()
        path = lab.run.path_for("bed_stations", ".") / f"bed_{started:06.0f}s.csv"
        try:
            with open(path, "w", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(["runtime_s", "x_mm", "y_mm", "reading_mm"])
                for station in STATIONS:
                    lab.place("od2000", station, speed=100).wait()
                    writer.writerow([lab.clock.elapsed(), *station[:2], lab.od2000.read_mm()])
        except MotionHalted:
            raise                     # someone halted the rig on purpose
        except Exception as error:
            lab.escalate(f"bed stations failed: {error}")
            return
        lab.run.record_output("bed_stations", path, started)
        lab.event_log.log(started, "bed_stations", "measured", notes=f"file={path}")

    return measure_stations
```

Three habits are worth copying:

- **Wait for the gantry** with `.wait()`, or you will read while it is still moving.
- **Report failures with `lab.escalate()`.** It pauses the whole lab so that someone looks. An ordinary exception is only logged, and the run carries on with a hole in the data.
- **Record the file** with `record_output()`, so `run.json` lists it with its experiment time.

On a real rig you would also switch the laser on with `lab.od2000.activate()`, and off again in a `finally` block.

## Put it on the clock

```python
lab = setup_run("stations.yaml", simulate=True, speed_factor=10)
logging.getLogger().setLevel(logging.ERROR)
schedule_action(
    lab,
    lab.config.get("bed_stations"),
    subsystem="bed_stations",
    name="measure",
    action=make_action(lab),
)
lab.start(duration=130).join()
lab.disconnect_all()
```

`schedule_action()` reads `interval_s` from your section. `trigger_at` works too. The stations are measured at 60 and 120 seconds, in `runs/<run id>/bed_stations/`:

```python
for output in lab.run.outputs:
    print(round(output["runtime_s"]), output["path"])
```

## Overrun on purpose

What if the work takes longer than the interval? Ask for it every second:

```python
lab = setup_run("stations.yaml", simulate=True)
schedule_action(lab, {"interval_s": 1}, "bed_stations", "measure", action=make_action(lab))
lab.start(duration=30).join()
print(lab.safety_state, "at", round(lab.clock.elapsed()), "s")
```

The lab paused itself. Laguna will not run two copies of an action at once or quietly skip one, because either would spoil the data. The event log says which action overran. The fix is a longer interval or a shorter action.

```python
lab.end_run()
lab.disconnect_all()
```

!!! note "High speed factors cause false overruns"
    `speed_factor` speeds up the clock but not the pretend gantry, so a move that takes 2 real seconds uses 20 experiment-seconds at `speed_factor=10`. If a rehearsal pauses for an overrun, try a lower factor before you change the schedule.

## Keep two actions apart

By default only an action's own copies are kept apart. A camera could still fire while the gantry is in the picture. Give both actions the same `exclusive_with` name, and a clash pauses the lab:

```python
lab = setup_run("stations.yaml", simulate=True)
schedule_action(lab, {"interval_s": 60}, "bed_stations", "measure",
                action=make_action(lab), exclusive_with="gantry")
schedule_action(lab, {"trigger_at": [30, 90]}, "photos", "take",
                action=lambda: print("click"), exclusive_with="gantry")
lab.disconnect_all()
```

This is a safety net. Plan the times so that they never meet.

Next: [From rehearsal to the rig](06-from-rehearsal-to-rig.md).
