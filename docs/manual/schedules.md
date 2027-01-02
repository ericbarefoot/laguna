# Schedules

`setup_run()` connects the instruments and plans their actions from the config and an
optional CSV. For a worked example, see [Schedule a run](../guides/schedule-a-run.md).

## The schedule CSV

```csv
time_s,weir_elevation_mm,pump_flow_lpm,qin_open,qaux_open,gocator
0,100,0,0,0,0
60,100,12,1,0,0
600,90,12,1,0,1
1200,90,0,0,0,1
```

- `time_s` is required, in experiment seconds, and must increase from row to row.
- Columns are used only by sections that have `use_schedule: true`.
- Write switches as `1` or `0`. A blank cell raises an error.
- A weir schedule needs at least two rows.
- If `use_schedule` is set for `pi_cameras`, `dslr_cameras` or `gocator`, and the CSV has
  no column of that name, **every row** triggers it.

Values are applied at the row times only. There is no ramp between rows.

## When actions fire

- `interval_s: 30` fires at 30, 60, 90 and so on, never at 0.
- An action at exactly the run's duration does fire, and the run waits for it to finish.
- **Rows and times after the duration never fire.** Check the last row against the
  duration that you pass.
- Time spent paused does not count.

| Section | `interval_s` or `trigger_at` | `use_schedule` |
|---|---|---|
| `gauge` | Reads the level | Not available |
| `weir` | Reads the status only | Moves the weir |
| `flow` | Reads the status only | Sets the pump and valves |
| `pi_cameras`, `dslr_cameras` | Take pictures | Take pictures |
| `gocator` | Scans | Scans |
| `surveys` | Run the survey | Not available |
| `od2000`, `wtt12l` | **Nothing** | **Nothing** |

## Your own actions

Add functions to the schedule before you start the run:

```python
def check_level():
    level = lab.gauge.read_mm()
    lab.event_log.log(lab.clock.elapsed(), "gauge", "check", result=f"{level:.1f}")

lab.scheduler.repeat(every=60, action=check_level, subsystem="gauge", name="check")
lab.scheduler.at(600, lambda: lab.log_note("Dye now"), name="dye")
```

If your function raises an error, it is logged and the run goes on. To stop for a problem,
call `lab.escalate("what went wrong")`, which pauses the run.

## Which failures pause the run

| Pauses the run | Only logged, and the run goes on |
|---|---|
| A DSLR capture that fails | A Pi camera capture that fails |
| A Gocator scan that fails or is refused | A gauge reading that fails |
| A survey that fails | A weir move or flow change that fails |
| An action that comes due while its last run is still going | An error in your own action |

A missed action that is only logged is not tried again. Look through the event log for
errors during long runs, not afterwards:

```bash
grep -i error experiment_events.csv
```
