# Rehearse an experiment

You will run your real config and schedule with no hardware, at high speed, and read what
would have happened.

## 1. Make a copy of the config

```bash
cp rig.yaml rehearsal.yaml
```

If the copy has `gantry.position_checkpoint_file`, delete that line.

!!! danger "A rehearsal overwrites the saved gantry position"
    The simulated gantry writes its own position to that file.
    `restore_last_position()` would later load it into the real controller.

## 2. Run it

```python
from laguna.experiment import run_blocking, setup_run

lab = setup_run(
    "rehearsal.yaml", schedule="schedule.csv", simulate=True, speed_factor=60
)
run_blocking(lab, 1200)
```

Use the same duration, in experiment seconds, as the real run. At `speed_factor=60`, 20
minutes take 20 seconds. In a notebook, use `lab.start(1200).join()` in place of
`run_blocking()`.

High speeds can make scans look late, because their own timing is not sped up. If a
rehearsal pauses with an action still running, try again with a lower `speed_factor`.

## 3. Read the result

The summary at the end counts each kind of event. Compare the counts with what you expect.
For the details, read the log:

```python
import csv

with open("experiment_events_simulated.csv") as f:
    for row in csv.DictReader(f):
        print(row["runtime_s"], row["subsystem"], row["event_type"], row["result"])
```

Check that:

- [ ] Every schedule row appears, including the last one.
- [ ] No `result` contains `error`.
- [ ] The run did not pause.
- [ ] If you scan, `runs/<run_id>/gocator/` contains files. If it is empty, set
      `gocator.scan.formats`.

Sensor readings are `nan` in a rehearsal. That is normal.

## 4. Rehearse the bad moments too

Run it again in a notebook at normal speed, and practise:

```python
lab = setup_run("rehearsal.yaml", schedule="schedule.csv", simulate=True)
lab.start(1200)

lab.pause("practice")
lab.resume()

lab.estop("practice")
lab.rearm()
lab.resume()

lab.end_run()
lab.disconnect_all()
```

## What a rehearsal cannot tell you

- Whether safe mode is off. A rehearsal always runs with it off.
- Whether a target is reachable, or a soft limit would stop the move.
- Whether the scanner is mounted the way the config says.
- How long moves take. Most finish at once.
- Whether the pump, valves or weir would really respond.

It does check fences, as long as they are in the config.
