# Operations

A working session has five steps: rehearse, prepare the rig, connect, run, shut down.

## 1. Rehearse

After any change to the config, schedule or script, run it with `simulate=True` at your
desk. It finds rows that never fire and scans that are not saved, in a few minutes and with
nothing connected. It does not find most misspelt config keys, which are
[ignored](configuration.md#how-the-file-is-read). See [Rehearse an experiment](../guides/rehearse-an-experiment.md). Use a copy of the config
without `gantry.position_checkpoint_file`, because a rehearsal overwrites that file.

A rehearsal tests your files and your code, not the rig. It does not prove that a target is reachable, that the scanner is mounted the way the config says,
that soft limits work, or that safe mode is off.

## 2. Prepare the rig

- [ ] You can reach the physical e-stop, and you know what it cuts.
- [ ] The gantry's whole path is clear, including what hangs below the carriage.
- [ ] You have walked the water circuit, manual valves included. The pump will not run
      against closed valves. laguna cannot check this.
- [ ] No `PAUSE`, `STOP` or `ESTOP` file is left in the working directory.
- [ ] There is room on the disk for the scans and images.
- [ ] No other laguna process is using the rig.

## 3. Connect and check

```python
from laguna.experiment import setup_run

lab = setup_run("rig.yaml", schedule="schedule.csv")
status = lab.get_system_status()
```

!!! warning "`setup_run()` carries on without a subsystem that fails to connect"
    It logs the failure and returns the lab anyway, with that instrument disconnected.
    Check before you start, or the run finishes without its data.

```python
for name in ("gantry", "flow", "weir", "gauge"):
    ok = lab.get_subsystem(name).get_status()["is_connected"]
    print(name, "ok" if ok else "NOT CONNECTED")
```

Pi cameras need their own check, because their `connect()` always reports success:

```python
lab.pi_cameras.check_connectivity()
lab.pi_cameras.check_clock_sync()
```

Then make sure that the numbers are believable:

- `lab.gantry.get_position()` matches where the gantry is. If it does not, clear the
  whole path and home it. Z goes **down** first. See
  [Position the gantry](../guides/position-the-gantry.md).
- `lab.gauge.read_mm()` changes when the water level changes. The gauge repeats its last
  reading if the sensor stops publishing
  ([#102](https://github.com/ericbarefoot/laguna/issues/102)).

If the run includes scans or surveys, turn safe mode off now, at the rig:

```python
ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

if ALLOW_MOTION:
    lab.gantry.set_safe_mode(False)
```

## 4. Run

| From | Call | Behaviour |
|---|---|---|
| A script | `run_blocking(lab, duration)` | Waits until the run ends. Ctrl-C pauses. |
| A notebook | `lab.start(duration)` | Returns at once, so you can go on typing. |

Use `run_blocking()` in scripts. A script that only calls `lab.start()` exits straight
away and takes the run with it. Use `lab.start()` in notebooks, because `run_blocking()`
ends and disconnects after an e-stop, and you then cannot recover in place.

`duration` is in seconds of experiment time. Time spent paused does not count. One
`FlumeLab` runs one experiment, so build a new one for the next run.

### While it runs

```python
lab.safety_state          # RUNNING, PAUSED, STOPPED or ESTOPPED
lab.clock.elapsed()       # experiment seconds
lab.print_summary()       # event counts so far
lab.log_note("Dye added at the inlet")
```

Watch the event log from another terminal with `tail -f experiment_events.csv`.

Many failures are logged but do not stop the run. A failed weir move, flow change, gauge
read or Pi camera capture lets the experiment carry on. See
[which failures pause a run](schedules.md#which-failures-pause-the-run).

### Signals during `run_blocking()`

| Action | Effect |
|---|---|
| Ctrl-C once, or `kill -USR1 <pid>` | Pause |
| `kill -USR2 <pid>` | Resume |
| Ctrl-C again | Disconnect and exit. Valves stay as they were |
| `kill <pid>` | Disconnect and exit **without stopping the pump** |

The process id is printed at the start and saved in `.experiment.pid`.

## 5. Shut down

A run that reaches its duration ends itself. Otherwise, in this order:

```python
lab.end_run()
lab.disconnect_all()
```

`end_run()` stops the hardware. `disconnect_all()` closes the connections and completes
`run.json`. Before you leave, look at the pump, the valves and the gantry.
