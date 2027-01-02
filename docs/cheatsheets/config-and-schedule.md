# Config and schedule cheatsheet

## Triggers: one for each section

| Key | Fires |
|---|---|
| `interval_s: 30` | At 30, 60, 90 s. Not at 0 |
| `trigger_at: [0, 600]` | At those times |
| `use_schedule: true` | At the CSV rows |

`weir` and `flow` act only with `use_schedule`. Otherwise they just report. `gauge` and
`surveys` cannot use the CSV. `od2000` and `wtt12l` are never scheduled.

## Small working config

```yaml
mqtt: {node_name: "UCRS Confluence Node 1"}
gauge: {offset_mm: 0, interval_s: 5}
weir: {use_schedule: true}
flow:
  calibration_file: pump_calibration.csv
  use_schedule: true
```

Write an empty section as `weir: {}`. Delete a section to leave out the instrument.

## CSV

```csv
time_s,weir_elevation_mm,pump_flow_lpm,qin_open,qaux_open
0,100,0,0,0
60,100,12,1,0
1200,90,0,0,0
```

- Include all three flow columns. Write valves as `1` or `0`: the text `no` **opens** one.
- Times must increase. Rows after the duration never fire.
- There is no ramp between rows.

## Run

```python
from laguna.experiment import run_blocking, setup_run

lab = setup_run("rig.yaml", schedule="schedule.csv", simulate=True, speed_factor=60)
run_blocking(lab, 1200)
```

Remove `simulate` and `speed_factor` for the real run.

## Coordinates

| Gantry | Experiment |
|---|---|
| `move_to()`, `gocator.scan.end_mm`, fences, soft limits | `lab.place()`, surveys |
