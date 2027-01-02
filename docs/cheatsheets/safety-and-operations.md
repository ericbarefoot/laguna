# Safety and operations cheatsheet

**Emergency: press the physical e-stop, then call `lab.estop()`.**

## Stop

| I want to | Call | Pump | Valves | Gantry |
|---|---|---|---|---|
| Hold, then carry on | `lab.pause()` or `lab.stop()` | Off | **Unchanged** | Stopped, motors on |
| Finish the run | `lab.end_run()` | Off | Closed | Stopped, braked |
| Stop everything now | `lab.estop()` | Off | Closed | Aborted, braked, motors off |

- `lab.stop()` **only pauses**. `lab.end_run()` ends the run.
- `lab.gantry.stop()` and `lab.flow.stop()` are real stops, but the run keeps going.
- `lab.disconnect_all()`, `kill <pid>` and closing Python **do not stop the pump**.

## Start again

| After | Do |
|---|---|
| A pause | `lab.resume()`, then resend interrupted gantry and weir moves |
| An e-stop | Clear the cause, `lab.rearm()`, `lab.gantry.set_safe_mode(False)`, `lab.resume()` |
| `lab.gantry.stop()` | `lab.rearm()`, `lab.gantry.set_safe_mode(False)` |
| `lab.end_run()` | Build a new `FlumeLab` |

After an e-stop, the pump stays off and the valves stay closed until the next flow row.

## Motion

- `set_safe_mode(False)` powers the motors and **releases the Y and Z brakes**.
- After `rearm()` and `set_safe_mode(False)`, the gantry can move **while the lab is paused**.
- **No fence check:** homing, `*_unfenced` calls, the pendant, Theta.
- There are no fences until you configure them. Only the commanded point is checked, not
  the instruments.
- +Z is up. Raise Z first, as its own move. **Homing drives Z down
  first**: clear the whole path.

## Session

1. Rehearse with `simulate=True`.
2. Clear the gantry's path. Locate the e-stop. Delete old `PAUSE`, `STOP`, `ESTOP` files.
3. `lab = setup_run("rig.yaml", schedule="schedule.csv")`. Check that **every** subsystem
   connected.
4. For scans: `lab.gantry.set_safe_mode(False)`.
5. Script: `run_blocking(lab, seconds)`. Notebook: `lab.start(seconds)`.
6. `lab.end_run()`, then `lab.disconnect_all()`. Look at the pump and valves.

Ctrl-C once pauses. Ctrl-C twice disconnects.

## Check before every run

- `flow.calibration_file` is set. Without it, about 1 L/min already means full pump speed.
- `gocator.scan.formats` is set. Without it, scheduled scans are **not saved**.
- You have walked the water circuit, manual valves included. laguna cannot tell if the pump
  will run against closed valves.
- The schedule has `pump_flow_lpm`, `qin_open` **and** `qaux_open`, with valves as 1 or 0.
