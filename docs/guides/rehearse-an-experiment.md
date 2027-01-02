# Rehearse an experiment

A rehearsal is a dry run of your script. You give laguna the same config and schedule with
`simulate=True`, and it runs the experiment without contacting any hardware. Simulation is
the means, and rehearsal is what you use it for.

## When it is worth doing

| You want to | Use a rehearsal? |
|---|---|
| Find mistakes in a new config, schedule or script, at your desk | **Yes.** This is what it is best at |
| See the order and timing of a six-hour run in a few minutes | **Yes** |
| Check that scans will be saved, and where | **Yes** |
| Practise pause, e-stop and recovery before you need them | **Yes** |
| Test analysis code on the files that a run produces | **Yes**, but the scans hold made-up surfaces |
| Learn whether a move is safe, or a target can be reached | **No.** Only fences are checked |
| Learn whether the pump, weir, cameras or scanner work | **No.** [Bench-test them](bench-test.md) |
| Predict water levels, flow or bed change | **No.** There is no physics in it |

If you repeat a run that already worked, with the same files, you can skip it. After any
change to the config, schedule or script, it costs a few minutes and can save a run.

## 1. Make a copy of the config

```bash
cp rig.yaml rehearsal.yaml
```

If the copy has `gantry.position_checkpoint_file`, delete that line.

!!! danger "A rehearsal overwrites the saved gantry position"
    The simulated gantry writes its own position to that file.
    `restore_last_position()` would later load it into the real controller
    ([#151](https://github.com/ericbarefoot/laguna/issues/151)).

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
