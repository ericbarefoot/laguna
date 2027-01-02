# Flow, weir and gauge

The pump, the two valves (`qin` and `qaux`), the weir and the gauge are all reached over
MQTT through one node, so a network fault can affect them together.

!!! danger "Set a pump calibration first"
    Without `flow.calibration_file`, laguna uses built-in numbers from another pump. With
    them ([#145](https://github.com/ericbarefoot/laguna/issues/145)), 0.5 L/min asks for 34 Hz, and **anything above about 0.94 L/min runs the pump at
    its 60 Hz maximum**. See [Calibrate the pump](../guides/bench-test.md#calibrate-the-pump).

!!! danger "Checking the water's path is your job"
    laguna switches the pump, `qin` and `qaux` separately, and does not check one against
    another. It cannot see the manual valves in the circuit at all. Before the pump runs,
    walk the circuit and make sure that it will not run against closed valves.

## Set the flow by hand

```python
ALLOW_ACTUATION = False  # change to True after walking the water circuit

if ALLOW_ACTUATION:
    lab.flow.qin = True  # if your circuit uses this valve
    # set_flowrate() takes L/min and does not start the pump
    if not (lab.flow.set_flowrate(12.0) and lab.flow.start()):
        print("The drive did not answer. Check the pump")
```

- `set_flowrate()` and `start()` return `False` if the drive did not answer. They do not
  raise an error, so check the result.
- With a calibration, a flow that the pump cannot reach raises `ValueError`.
- `lab.flow.stop()` stops the pump, then closes `qin` and `qaux`.
- `lab.flow.get_flowrate()` is the flow that was asked for. laguna has no flow meter.

## What the pump and valves do

| Event | Pump | Valves |
|---|---|---|
| `lab.pause()` | Stops | Stay as they are |
| `lab.resume()` | Restarts only if it was running | Stay as they are |
| `lab.end_run()`, `lab.flow.stop()` | Stops | Close after the pump |
| `lab.estop()` | Stops | Close, even if the pump stop fails |
| Resume after an e-stop | **Stays off** until the next flow row | **Stay closed** until the next flow row |
| `lab.disconnect_all()` | **Nothing is sent** | **Nothing is sent** |

### Scheduled flow rows

With `flow.use_schedule: true`, each row sets the pump, `qin` and `qaux` together.

- A row with flow above zero sets the speed, starts the pump, then sets `qin` and
  `qaux`. The pump therefore runs for a moment before those valves move.
- A row with zero flow stops the pump, closes `qin` and `qaux`, then sets them to the
  values in that row.

!!! warning "Always include all three columns"
    - With no `pump_flow_lpm` column, every row stops the pump.
    - With no valve columns, every row closes `qin` and `qaux`, even while the pump runs.
    - Write valves as `1` or `0`. The text `no` **opens** a valve.

## Open pump bugs

All of these are open. The first four were confirmed for this manual by running or
reading the code.

| Issue | What you can see | What to do |
|---|---|---|
| [#122](https://github.com/ericbarefoot/laguna/issues/122) | You pause again during a slow resume. `pause()` returns, then the pump starts for a moment and valves open. | After a second pause, wait and look at the pump. |
| [#123](https://github.com/ericbarefoot/laguna/issues/123) | During a resume wait, the state says `PAUSED` but the clock is running. | Do not use the state alone to time something during a resume. |
| [#124](https://github.com/ericbarefoot/laguna/issues/124) | The pause note says that the pump will stay off, then resume starts it. | Expect the pump to start on every resume. |
| [#125](https://github.com/ericbarefoot/laguna/issues/125) | A scheduled row fails to set the speed. The pump starts anyway at the old speed, and the log says that the row was applied. | Compare the real flow with the schedule at each step. |
| [#126](https://github.com/ericbarefoot/laguna/issues/126) | Two commands sent at the same time can lose each other's replies, so a command that worked looks as if it failed. | Do not command the pump, valves or weir from two places at once. |

[#128](https://github.com/ericbarefoot/laguna/issues/128) lists the pump checks that still
need the real drive. They are included in [Rig checks](rig-checks.md).

Whether a pause closes the valves cannot be configured
([#90](https://github.com/ericbarefoot/laguna/issues/90)).

## Weir

```python
ALLOW_MOTION = False  # change to True when the weir is clear

if ALLOW_MOTION and lab.weir.go_to_elevation(85.0):
    lab.weir.wait_for_move(timeout=60)
print(lab.weir.get_elevation())
```

- `go_to_elevation()` returns `False` if the weir did not accept the move. The schedule
  ignores that result, so a missed weir move does not stop the run.
- `wait_for_move()` only logs a warning when it times out. Read the elevation afterwards.
- A pause stops the weir where it is, and a resume does not finish the move.
- The schedule commands the weir only at its rows. It does not ramp between them, so add
  more rows for a gradual change.
- **Rig check:** homing can report a timeout early
  ([#13](https://github.com/ericbarefoot/laguna/issues/13)).

## Gauge

`lab.gauge.read_mm()` returns `gauge.offset_mm` minus the measured distance, so a higher
water level gives a larger number.

!!! warning "A dead gauge looks like a steady one"
    If the sensor stops publishing, laguna repeats the last reading for ever
    ([#102](https://github.com/ericbarefoot/laguna/issues/102)). Treat a perfectly flat
    record as a fault until you have checked.

After three empty readings in a row, `read_mm()` raises an error. Gauge errors are logged
and do not pause the run.
