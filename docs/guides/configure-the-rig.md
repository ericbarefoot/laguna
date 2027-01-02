# Configure the rig

You will write one YAML file that lists your instruments, and check that laguna can read
it and reach them.

## 1. Start small

List only the instruments that you have connected. A section that is missing from the file
is an instrument that laguna leaves alone.

```yaml title="rig.yaml"
timing:
  event_log: ./experiment_events.csv
  run_dir: ./runs

mqtt:
  node_name: "UCRS Confluence Node 1"

gauge:
  offset_mm: 0
  interval_s: 5

weir:
  use_schedule: true

flow:
  use_schedule: true
  # calibration_file: pump_calibration.csv   # add this before you run real water

gantry:
  host: red.lab
  ssh_user: oak
  ssh_key: ~/.ssh/id_ed25519
  safe_mode: true
  fences:
    - {type: box, name: pump_stand, x: [1600, 1800], y: [0, 300], z: [0, 520]}

gocator:
  ip: 192.168.1.10
  frame_rate_hz: 140
  mounting: {scan_x: +Y, scan_y: -X, scan_z: +Z}   # check this on your rig
  scan:
    axis: X
    end_mm: 600
    feed_rate_mm_s: 20
    return_to_start: true
    formats: [npz]
```

The `mqtt.node_name` must match the "Node Name" set on the computer that runs the pump,
weir and gauge. If it does not, they connect but never answer.

`config/example_config.yaml` in the repository shows every other section and option.

## 2. Measure what belongs to your rig

Do not copy these from the example.

| Value | How to get it |
|---|---|
| `flow.calibration_file` | [Calibrate the pump](bench-test.md#calibrate-the-pump) |
| `gauge.offset_mm` | Water level that you measure by hand, plus the distance that the sensor reports |
| Soft limits in `gantry.axes` | Drive slowly towards each end and note the last safe position |
| `gantry.fences` | Edges of each obstacle in gantry coordinates, plus the size of what hangs below the carriage. Keep them away from the home position |
| `frames.instruments` | The offset from the gantry's commanded point to where each instrument measures |
| `gocator.mounting` | Which gantry axis the laser line lies along. Then [check for mirroring](scan-the-bed.md#check-the-first-scan) |

Soft limits go in the axis list. That list replaces the default one completely, so write
all four axes:

```yaml
gantry:
  axes:
    - {name: X, index: 1, home_switch: home, home_trip_on_high: false, max_travel_mm: 8000,
       soft_negative_limit_mm: 0, soft_positive_limit_mm: 1500}
    - {name: Y, index: 2, brake_output: 4, home_switch: home, home_trip_on_high: false,
       max_travel_mm: 1200, soft_negative_limit_mm: 0, soft_positive_limit_mm: 900}
    - {name: Z, index: 5, brake_output: 5, mm_per_unit: 13.5, home_switch: home,
       home_trip_on_high: false, max_travel_mm: 400,
       soft_negative_limit_mm: 0, soft_positive_limit_mm: 300}
    - {name: Theta, index: 6}
```

!!! danger "Keep `brake_output` and `mm_per_unit`"
    Without `brake_output`, laguna does not know that an axis has a brake. Without the Z
    `mm_per_unit`, every Z distance is wrong by about 11%.

The limits above are only examples.

## 3. Check the file without hardware

```python
from laguna import FlumeLab

lab = FlumeLab("rig.yaml", simulate=True).add_all()
print(lab.connect_all())
print(lab.get_system_status())
lab.disconnect_all()
```

This catches YAML mistakes and missing values. It does not catch a misspelled key, which
is ignored, or a wrong address.

## 4. Check it against the rig

This reads from the instruments and moves nothing, because safe mode is on:

```python
lab = FlumeLab("rig.yaml").add_all()
if not lab.connect_all():
    print("Something did not connect. See the messages above.")
print(lab.gantry.get_position())
print(lab.gauge.read_mm())
print(lab.weir.get_elevation())
lab.disconnect_all()
```

Next: [rehearse an experiment](rehearse-an-experiment.md), then
[bench-test the instruments](bench-test.md).
