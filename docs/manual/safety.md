# Safety

!!! danger "`lab.stop()` only pauses"
    `lab.stop()` does the same thing as `lab.pause()`. The run can be resumed, the
    valves stay as they are, and the gantry motors stay energised.
    To finish a run, call `lab.end_run()`. In an emergency, use the physical e-stop
    first, then call `lab.estop()`.

## Before you rely on software

Every stop command on this page is sent by a running Python process over a network. None
of them works if the process has exited, the network is down or the controller has hung.

- Find the physical e-stop and know what it cuts before you command motion. laguna's
  code says nothing about where it is or what it does.
- Do not count on laguna to notice that a physical e-stop was pressed. The pump drive's
  e-stop state is never read: `lab.flow.get_status()["vfd_estop"]` is always `None`.
- Keep people out of the gantry's reach whenever safe mode is off.

## How to halt the lab

| | `lab.pause()` or `lab.stop()` | `lab.end_run()` | `lab.estop()` |
|---|---|---|---|
| Use it to | Hold the run and carry on later | Finish the run | Stop everything now |
| State afterwards | `PAUSED` | `STOPPED` | `ESTOPPED` |
| Clock and schedule | Frozen | Ended | Ended |
| Gantry | Decelerates to a stop | Decelerates to a stop | Aborts on every axis |
| Gantry motors | On | On | Off |
| Y and Z brakes | Not engaged | Engaged | Engaged |
| Pump | Stopped | Stopped | Stopped |
| Valves | **Left as they are** | Closed after the pump stops | Closed, even if the pump stop fails |
| Weir | Stopped where it is | Stopped where it is | Stopped where it is |
| Rangefinder laser | Off | Off | Off |
| Next step | `lab.resume()` | A new `FlumeLab` | `lab.rearm()`, then [recover](recovery.md#after-an-e-stop) |

`lab.emergency_stop()` is another name for `lab.estop()`.

If the pump does not acknowledge the stop during `end_run()`, laguna leaves the valves
alone, so that it does not close them on a pump that may still be running. Check the pump
yourself.

!!! warning "An ended run can be brought back"
    `lab.resume()` and `lab.start()` refuse to run after `lab.end_run()`. However,
    `lab.rearm()` accepts an ended run and puts it in `PAUSED`, and `lab.resume()` then
    continues it. Do not call `rearm()` on a run that you meant to finish.

### `stop()` on one subsystem is a real stop

The same word means something different one level down. `lab.gantry.stop()` and
`lab.flow.stop()` are the hard versions:

- `lab.gantry.stop()` halts the gantry, engages the brakes and refuses further motion.
  `lab.gantry.resume()` does not clear it. Call `lab.rearm()`, then
  `lab.gantry.set_safe_mode(False)`.
- `lab.flow.stop()` stops the pump, then closes `qin` and `qaux`.

Neither changes the lab's state. The run is still `RUNNING`, and later scheduled rows can
start the pump again. To halt an experiment, use the `lab` commands.

## Leaving is not stopping

!!! danger "Disconnecting leaves the pump running"
    `lab.disconnect_all()` sends no stop commands ([#147](https://github.com/ericbarefoot/laguna/issues/147)). In simulation it sent nothing to the
    pump, and the lab was still `RUNNING` afterwards. Always call `lab.end_run()` first.

| What happens | What the hardware is told |
|---|---|
| `lab.disconnect_all()` | Nothing |
| The end of a `with lab.experiment():` block | Nothing |
| `kill <pid>` during `run_blocking()` | Nothing. It disconnects without stopping the pump |
| First Ctrl-C during `run_blocking()` | A pause: pump off, valves as they were |
| Second Ctrl-C during `run_blocking()` | Nothing more. It disconnects with the valves as they were |
| The run reaches its duration | `end_run()` |

**Rig check:** what the pump, the weir and a moving gantry do when the process dies has
not been tested. Assume that they carry on.

## Safe mode

Safe mode is the gantry's motion lock. It is on by default (`gantry.safe_mode: true`).
It covers the gantry only: the pump, valves and weir work whether it is on or off.

With safe mode on:

- Position and status reads work.
- Stop commands and brake engagement work.
- Moves, homing, motor power, brake release and position changes are refused.

`lab.gantry.set_safe_mode(False)` does more than lift the lock. It energises the motors,
**releases the Y and Z brakes** and writes your configured soft limits to the controller.
Call it only when you are at the rig and ready for motion. It needs a connected gantry.

`lab.gantry.set_safe_mode(True)` stops the gantry and engages the brakes before it locks.

Write scripts so that motion needs a deliberate edit:

```python
ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

if ALLOW_MOTION:
    lab.gantry.set_safe_mode(False)
```

!!! note "Rehearsals do not test safe mode"
    With `simulate=True`, safe mode is always off. A rehearsal passes even if the real
    run would be refused because nobody turned it off.

## Which moves are checked against fences

Fences are exclusion zones that you define in the config. **The default is no fences at
all**, so nothing is checked until you add some.

| Move | Fence check |
|---|---|
| `lab.move_to()`, `lab.gantry.move_to()`, `lab.place()` | Yes |
| G-code plans | Yes |
| Gocator scans and surveys | Yes |
| `lab.acquire_scan()` and other rangefinder passes | **Only along X or Y, with no `coordinate_offset`** |
| `home()`, `home_axis()`, `locate_limit_switch()` | **No** |
| `move_to_unfenced()`, `step_unfenced()`, `jog_unfenced()` | **No** |
| The wireless pendant | **No** |
| Theta (rotation) | **No** |

!!! danger "Rangefinder passes can leave the checked path"
    Along Z, or on an axis with a `coordinate_offset`, `lab.acquire_scan()` checks the
    position that you asked for, but the gantry goes to a different one
    ([#140](https://github.com/ericbarefoot/laguna/issues/140)). Do not use it there. See
    [Rangefinders](scanning.md#rangefinders).

Four limits apply even to checked moves:

- **Only the commanded point is checked.** A scanner or camera that hangs off the
  carriage can hit something while the point stays clear. Make fences larger by the size
  of the instruments.
- **Fences use gantry coordinates**, not experiment coordinates.
- **Homing drives Z down first, towards the bed.** Clear the whole path before you home.
  See [Homing](gantry.md#homing).
- **Soft limits are not checked by `move_to()`.** In simulation, laguna sent a move to
  X = 3000 with a soft limit of 2130. The controller is expected to refuse it.
  **Rig check:** this has not been confirmed.

Jogging and homing ignore the soft limits as well
([#64](https://github.com/ericbarefoot/laguna/issues/64)).

## Motion while the lab is paused

A pause cancels the gantry move in progress. `resume()` does not finish it.

`lab.rearm()` leaves the lab `PAUSED`. Once you then call
`lab.gantry.set_safe_mode(False)`, **the gantry can move although the lab is paused**.
Treat safe mode, not the lab state, as your sign that motion is possible.

## Stop files

`lab.watch_for_safety()` lets anyone with a shell on the machine halt the run. It is off
until you call it. `setup_run()` does not call it for you.

| File in the working directory | Effect |
|---|---|
| `PAUSE` | `lab.pause()` |
| `STOP` | `lab.end_run()`, so unlike `lab.stop()` this one ends the run |
| `ESTOP` | `lab.estop()` |

The files are looked for about ten times a second in the directory where Python was
started. laguna never deletes them, and `resume()` and `rearm()` are refused while one is
there, so remove the file first.

## Example scripts that act straight away

!!! danger "Examples 11, 12 and 13 are switched on"
    See [#152](https://github.com/ericbarefoot/laguna/issues/152). Their opening text says that nothing happens by default, but the switch in each file
    is set to `True`. On the rig, running them as they are acts at once.

| File in `examples/` | What it does | Switch to set to `False` first |
|---|---|---|
| `example_11_weir_wait_for_move_race_check.py` | Moves the weir | `ALLOW_MOTION` |
| `example_12_flow_valve_live_check.py` | Opens and closes `qin` and `qaux` | `ALLOW_ACTUATION` |
| `example_13_flow_pump_live_check.py` | Runs the pump | `ALLOW_ACTUATION` |

The notebook `example_15_motion_safety_hardware_check.ipynb` also has `ALLOW_MOTION = True`,
so running all its cells enables gantry motion.

Read any script's switch before you run it. Do not go by its description.

## Open problems that affect stopping

| Issue | What can happen |
|---|---|
| [#122](https://github.com/ericbarefoot/laguna/issues/122) | A second pause during a slow resume can return, then the pump starts briefly and valves open. |
| [#123](https://github.com/ericbarefoot/laguna/issues/123) | While a resume is waiting, the state can read `PAUSED` with the clock running. |
| [#145](https://github.com/ericbarefoot/laguna/issues/145) | The pump can be started at full speed by mistake. |
| [#129](https://github.com/ericbarefoot/laguna/issues/129) | Two short windows in which a halt and a flow change can overlap. |

!!! danger "Checking the water's path is your job"
    laguna switches the pump, `qin` and `qaux` separately and does not check one against
    another. It cannot see the manual valves. Before the pump runs, walk the circuit and
    make sure that the pump will not run against closed valves.

After any pause, look at the pump and the valves before you reach into the flume.
See [Flow, weir and gauge](flow-and-level.md#open-pump-bugs).
