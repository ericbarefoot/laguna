# 1. Follow a schedule

You will drive the weir, the pump and both valves from one table, then check that what happened matches what you planned.

**This is a rehearsal.** No pump runs and no gate moves.

## Give the pump a calibration

You ask for flow in litres per minute, but the pump drive understands frequency. A calibration file connects the two. It comes from running the pump at a few frequencies and measuring the flow at each.

Make a pretend one:

```python
from laguna.flow.calibration import PumpCalibration, PumpCalibrationPoint

points = [
    PumpCalibrationPoint(freq_hz=10, discharge_lpm=1.1),
    PumpCalibrationPoint(freq_hz=30, discharge_lpm=3.9),
    PumpCalibrationPoint(freq_hz=60, discharge_lpm=9.6),
]
pump = PumpCalibration.fit("practice pump, invented numbers", points)
pump.to_csv("pump_calibration.csv")
print(round(pump.hz_for_lpm(5.0), 1), "Hz gives 5 L/min")
```

!!! warning "Without your own calibration, the flow is not what you asked for"
    With no `calibration_file`, Laguna falls back on built-in numbers that ask for the drive's 60 Hz maximum at any flow of about 1 L/min or more. A request for 1 L/min and a request for 20 L/min both run the pump flat out. See [issue #145](https://github.com/ericbarefoot/laguna/issues/145).

## Describe the rig

Save as `hydraulics.yaml`:

```yaml title="hydraulics.yaml"
weir:
  use_schedule: true
flow:
  use_schedule: true
  calibration_file: pump_calibration.csv
gauge:
  interval_s: 15
  log_as_event: true      # keep each reading in the event log
```

`use_schedule` acts at every row of the schedule. `interval_s` repeats at a fixed spacing, first firing after one interval. The third choice, `trigger_at: [30, 90]`, fires at the times you list. A section can use only one of the three.

## Write the schedule

Save as `schedule.csv`:

```csv title="schedule.csv"
time_s,weir_elevation_mm,pump_flow_lpm,qin_open,qaux_open
0,150,3.0,1,0
60,140,5.0,1,0
120,130,5.0,1,0
180,130,0.0,0,0
```

| Column | Meaning |
|---|---|
| `time_s` | Experiment time. It must increase from row to row |
| `weir_elevation_mm` | Where to send the weir |
| `pump_flow_lpm` | Pump flow. Zero stops the pump |
| `qin_open`, `qaux_open` | Inlet and auxiliary valves: 1 open, 0 closed |

Two things to know:

- **Commands go out only at the rows.** Nothing is sent in between, so a gradual ramp needs closely spaced rows.
- **If a valve column is missing, that valve is commanded closed** at every row. Include a column for each valve you care about.

!!! danger "Checking the water's path is your job"
    Laguna switches the pump, `qin` and `qaux` separately, and does not check one against another. It cannot see the manual valves in the circuit at all. Before the pump runs on a real rig, walk the circuit and make sure it will not run against closed valves.

## Look before you run

```python
from laguna.schedule import ExperimentSchedule

plan = ExperimentSchedule.from_csv("schedule.csv")
for t in (0, 60, 120, 180):
    print(t, round(plan.weir_elevation(t), 1), plan.pump_flow(t), bool(plan.qin_open(t)))
```

Loading a schedule also checks it. A blank cell or a time out of order raises an error that names the row, counting from 0 after the header.

## Rehearse

```python
from laguna.experiment import setup_run

lab = setup_run("hydraulics.yaml", schedule="schedule.csv", simulate=True, speed_factor=20)
lab.start(duration=200).join()
```

After ten real seconds you get the run summary. When the time is up Laguna ends the run for you, which stops the pump and then closes both valves.

## Compare the record with the plan

```python
import pandas as pd

events = pd.read_csv("experiment_events_simulated.csv")
commands = events[events.event_type.isin(["go_to_elevation", "set_flowrate", "stop"])]
print(commands[["runtime_s", "subsystem", "event_type", "notes"]].to_string(index=False))
```

The commands land within a fraction of a second of your rows. The flow `stop` at about 180 s is your zero-flow row, and the one at about 200 s is the end of the run.

```python
lab.disconnect_all()
```

!!! note "One lab, one run"
    A lab holds a single run. To run again, call `setup_run()` again. The event log is added to, never overwritten.

## Try a mistake

Ask for more than the pump can give, and check how it is reported:

```python
from laguna import FlumeLab

lab = FlumeLab("hydraulics.yaml", simulate=True)
lab.add("flow")
lab.connect_all()
try:
    lab.flow.set_flowrate(50)
except ValueError as error:
    print("Refused:", error)
lab.disconnect_all()
```

In a scheduled run the same mistake is logged as an `error:` result, and the run carries on with the pump as it was. So search a rehearsal's event log for errors before you trust it:

```python
events = pd.read_csv("experiment_events_simulated.csv")
print(events[events.result.str.contains("error|skipped")])
```

An empty table means every command went out.

Next: [Pause, stop and recover](02-pause-stop-and-recover.md).
