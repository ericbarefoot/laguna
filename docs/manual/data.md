# Data and logs

## What a run writes

| Path | Contents |
|---|---|
| `experiment_events.csv` | Every event, for all runs, added to the end |
| `runs/<run_id>/run.json` | Start time, pauses and a list of saved files |
| `runs/<run_id>/laguna.log` | The detailed program log |
| `runs/<run_id>/gocator/` | Scans, if `gocator.scan.formats` is set |
| `runs/<run_id>/surveys/` | Survey checkpoints, not scans |
| `runs/<run_id>/pi_cameras/` | Pi images |
| `runs/<run_id>/<camera name>/` | DSLR images |

An `output_dir` in an instrument's own section overrides its folder. Setting
`timing.run_dir` to `null` turns run folders off.

A rehearsal writes its events to `experiment_events_simulated.csv`, but makes normal
folders in `runs/`.

!!! note "Two gaps in `run.json`"
    Pi images are not listed
    ([#104](https://github.com/ericbarefoot/laguna/issues/104)). The end time is filled in
    only when you call `lab.disconnect_all()`.

## The event log

| Column | Meaning |
|---|---|
| `event_id` | Number of the row, used by `refers_to` |
| `wall_time_iso`, `wall_time_unix` | Clock time |
| `runtime_s` | Experiment time, without pauses |
| `subsystem`, `event_type` | What happened |
| `result` | The value, or the error |
| `notes` | Detail, including why a run paused |
| `refers_to` | The row that a note is about |

Add a remark during or after an event:

```python
lab.log_note("Bubbles under the gauge", refers_to=42)
```

## Experiment time and clock time

Pauses shift experiment time away from clock time. `run.json` records them, so you can
convert later, in any Python process:

```python
from laguna.run_context import RunContext

run = RunContext.load("runs/<run_id>")
run.runtime_at(1767226000.0)   # clock time (Unix seconds) to experiment seconds
run.wall_at(600)               # experiment seconds to clock time
for item in run.outputs:
    print(item["runtime_s"], item["path"])
```

## Keep the data safe

- laguna writes to the local disk only. Copy `runs/` and the event log somewhere else
  after each run.
- Copy the config and the schedule CSV into the run folder yourself. laguna does not.
- Opening an existing survey checkpoint with `CheckpointStore(path)` and no `resume=True`
  renames it to `.bak`.
