# Schedule a run

You will run a 20-minute experiment that changes the flow and the weir, reads the gauge and
scans the bed. It uses `rig.yaml` from [Configure the rig](configure-the-rig.md).

## 1. Write the schedule

```csv title="schedule.csv"
time_s,weir_elevation_mm,pump_flow_lpm,qin_open,qaux_open
0,100,0,0,0
60,100,12,1,0
600,90,12,1,0
900,90,0,0,0
```

- Include all three flow columns, with valves as `1` or `0`.
- Set `qin_open` and `qaux_open` to suit your own circuit. The values above are only an
  example, and laguna does not check them against the pump.
- End with a row that turns the water off, and give the run a longer duration than the last
  row.
- Values change at each row, with no ramp. For a gradual change, add rows.

## 2. Add the scans

Under `gocator` in `rig.yaml`, add when to scan. Here the scans run after the water is off:

```yaml
gocator:
  trigger_at: [1000]
```

Leave enough time. A scan of 600 mm at 20 mm/s takes 30 s, plus the return. If one is
still running when the next is due, the run pauses.

## 3. Rehearse

Follow [Rehearse an experiment](rehearse-an-experiment.md) until the log shows what you
want.

## 4. Run it

```python title="run.py"
import sys

from laguna.experiment import run_blocking, setup_run

ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

lab = setup_run("rig.yaml", schedule="schedule.csv")
lab.watch_for_safety()  # lets a PAUSE, STOP or ESTOP file halt the run

for name in ("gauge", "weir", "flow", "gantry", "gocator"):
    if not lab.get_subsystem(name).get_status()["is_connected"]:
        lab.disconnect_all()
        sys.exit(f"{name} did not connect")

if ALLOW_MOTION:
    lab.gantry.set_safe_mode(False)

run_blocking(lab, 1200)
```

With `ALLOW_MOTION` left `False`, the first scan is refused and pauses the run.

## 5. Watch it

In another terminal:

```bash
tail -f experiment_events.csv
```

Look for `error` in the `result` column. A failed weir move or flow change does not stop
the run, so compare the real water with the schedule at each row.

To hold the run, press Ctrl-C **once** or run `touch PAUSE`. See
[Pause and recover](pause-and-recover.md).

## 6. Afterwards

When the time is up, the run ends itself: the pump stops and the valves close.
`run_blocking()` then disconnects. Look at the pump and valves, then copy `runs/<run_id>/`,
the event log, `rig.yaml` and `schedule.csv` somewhere safe.
