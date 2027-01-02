# Gantry

The gantry moves X, Y, Z and Theta (rotation). All positions are in millimetres and all
speeds in mm/s. Read [Safety](safety.md) before you use this page on the rig. For a
step-by-step version, see [Position the gantry](../guides/position-the-gantry.md).

## Moves

```python
move = lab.gantry.move_to(X=500, Y=200, speed=20)
move.wait()
```

- **A move runs in the background.** `move_to()` returns a handle at once. Call
  `.wait()` before you do anything that depends on the position.
- A second move while one is running raises `MotionBusyError`.
- If a pause, stop or e-stop interrupts the move, `.wait()` raises `MotionHalted`.
- A move that would cross a fence raises `FenceViolation` before anything moves.
- With safe mode on, a move raises `SnapMotionError` with "blocked by safe_mode".
- Axes that you leave out stay where they are. If you pass a list instead, it needs one
  value for every configured axis.

| Call | Coordinates | Fence check |
|---|---|---|
| `lab.gantry.move_to(X=, Y=, Z=, Theta=, speed=)` | Gantry | Yes |
| `lab.move_to(...)` | Gantry. The same call, from the lab | Yes |
| `lab.place("gocator", [x, y, z], speed=)` | Experiment: puts that instrument at the point | Yes |
| `lab.gantry.move_to_unfenced("X", 500, speed=)` | Gantry, one axis | **No** |
| `lab.gantry.step_unfenced("X", 5, speed=)` | Relative to the current position | **No**, but soft limits are checked |
| `lab.gantry.jog_unfenced("X", speed)` | Runs until you stop it | **No**, and soft limits are ignored |

**+Z is up.** A larger Z moves the instruments away from the bed.

!!! warning "Raise Z first, as a separate move"
    A move that changes Z and X or Y together is checked over the full range of Z that it
    sweeps, so it can be refused even if its path looks clear. Raising Z first also keeps
    the instruments off the bed.

If the gantry's current position is inside a fence, every checked move is refused. Get out
with a short `step_unfenced()` in a direction that you have looked at.

## Homing

```python
ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

if ALLOW_MOTION:
    lab.gantry.home().wait()
```

Homing finds the switches and sets zero. It runs Z, then X, then Y at 10 mm/s and ends
5 mm away from each switch. Theta has no homing. Change the order and speed under
`gantry.homing`.

!!! danger "Homing drives Z down"
    Z homes first, and it moves **down** until it reaches its switch. Then X and Y move to
    theirs. Nothing checks the path. Before you call `home()`, make sure that the whole
    path is clear: nothing below the gantry or its instruments, and nothing in the way
    along X and Y. Keep a hand on the physical e-stop until it has finished.

- The direction comes from `home_direction` on each axis in `gantry.axes`: `-1` is the
  default, and `1` reverses it. It must lead to the end that has the home switch.
- **Homing has no fence check** and ignores soft limits. Clear the whole path to every
  switch.
- At 10 mm/s, a long axis takes minutes. The X search gives up after about 20 minutes.
- A failure raises `HomingFailed` from `.wait()`. Axes that were finished stay homed.
- `lab.gantry.home_axis("Z").wait()` homes one axis.

## Position after a restart

The controller keeps the position. laguna reads it and can save it to a file.

- Set `gantry.position_checkpoint_file` to record positions as the gantry moves.
- `lab.gantry.restore_last_position()` writes the recorded position back to the
  controller. It never runs by itself. It is wrong if the gantry was moved meanwhile.
- `lab.gantry.set_position(X=0)` declares the current place to be X = 0. It moves
  nothing, but every later move and fence depends on it.

!!! danger "A rehearsal overwrites the saved position"
    A simulated gantry writes to the same `position_checkpoint_file`. After a rehearsal
    with your real config, the file holds the simulated position, and
    `restore_last_position()` would load that into the real controller. This was
    confirmed in simulation ([#151](https://github.com/ericbarefoot/laguna/issues/151)). Rehearse with a copy of the config in which
    `position_checkpoint_file` is removed or points to another file.

**Rig check:** restoring after a power cycle is unproven
([#27](https://github.com/ericbarefoot/laguna/issues/27)). If you are not sure, clear the path and home.

## Limits and fences

| | Soft limits | Fences |
|---|---|---|
| Set in | `gantry.axes`, per axis | `gantry.fences` |
| Default | None | None |
| Describe | How far an axis may travel | Boxes or cylinders to stay out of |
| Enforced by | The controller, as far as the code shows | laguna, before the move |
| Written when | Safe mode is turned off | The config is loaded |

```yaml
gantry:
  fences:
    - {type: box, name: pump_stand, x: [1600, 1800], y: [0, 300], z: [0, 520]}
    - {type: cylinder, name: standpipe, center_x: 1200, center_y: 400, radius: 60, z: [0, 300]}
```

Fence positions are in gantry coordinates. Give a fence the whole Z range, or set
its top above the obstacle by at least the length of what hangs below the carriage.

**Keep fences away from the home position**, which is near X = 0, Y = 0, Z = 0. A box
that covers it, such as a "bed" from Z = 0, makes every checked move after homing fail.

**Rig check:** the example config's limits are not consistent with its travel lengths. Z
has a soft limit of 520 mm but a `max_travel_mm` of 400, and X has a limit of 2130 mm but a
travel of 8000. Measure your rig before you copy them
([#63](https://github.com/ericbarefoot/laguna/issues/63)).

## Wireless pendant

The pendant (WHB04B) moves the gantry in steps and has buttons that halt the whole lab.

!!! danger "Pendant moves are not checked against fences"
    Watch the gantry, not the screen. The buttons work only while the laguna process is
    running and connected.

To use it, turn safe mode off, call `lab.joystick.arm()`, then press **Macro-1** for
manual mode. It is refused while an experiment is running, so pause first.

| Control | Effect |
|---|---|
| Axis knob | Chooses X, Y or Z. On A, the wheel changes the speed instead |
| Step knob | Chooses the step: 1, 10, 100 or **1000 mm** for each click. Look before you turn |
| Wheel | Moves one step for each click |
| Start/Pause | Pauses the lab. It resumes only a pause that the pendant made |
| Stop | `lab.end_run()` |
| Fn + Stop | `lab.estop()` |
| Reset | `lab.rearm()` |
| Macro-1 | Manual mode on or off |
| Fn + Macro-10 | Soft limits on or off. Needs `gantry.soft_limit_backup_file` |

A stop or an e-stop disarms the pendant. After Reset, call
`lab.gantry.set_safe_mode(False)` and `lab.joystick.arm()` again.

Its config needs both `speed_mm_s` and `max_speed_mm_s`.
