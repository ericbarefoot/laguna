# Gantry cheatsheet

Millimetres and mm/s. Safe mode must be off for anything that moves.

## Enable and lock

| Call | Effect |
|---|---|
| `lab.gantry.set_safe_mode(False)` | Motors on, **Y and Z brakes released**, soft limits written |
| `lab.gantry.set_safe_mode(True)` | Stops, engages the brakes, blocks motion |
| `lab.gantry.safe_mode` | `True` means locked |

## Move

| Call | Fence check |
|---|---|
| `lab.gantry.move_to(X=500, speed=20).wait()` | Yes |
| `lab.place("gocator", [x, y, z], speed=20).wait()` | Yes. Experiment coordinates |
| `lab.gantry.step_unfenced("X", 5, speed=10).wait()` | **No**. Relative |
| `lab.gantry.move_to_unfenced("X", 500, speed=10).wait()` | **No** |
| `lab.gantry.home().wait()` | **No**. Z, X, Y at 10 mm/s |
| `lab.gantry.home_axis("Z").wait()` | **No** |

Check which way +Z goes with a small step. Move Z clear first, as its own move. Always
call `.wait()`.

## Read

`lab.gantry.get_position()`, `lab.gantry.get_status()`

## Errors

| Error | Meaning |
|---|---|
| `SnapMotionError` "blocked by safe_mode" | Safe mode is on |
| `FenceViolation` | The path crosses a fence, or you are already inside one |
| `MotionBusyError` | Another move is running |
| `MotionHalted` | A pause, stop or e-stop ended the move. Send it again |
| `HomingFailed` | A switch was not found |
| `SoftLimitExceeded` | An unfenced step would pass a soft limit |

## Pendant

`lab.gantry.set_safe_mode(False)`, `lab.joystick.arm()`, then **Macro-1**.

| Button | Effect |
|---|---|
| Start/Pause | Pause, or resume a pause that the pendant made |
| Stop | End the run |
| Fn + Stop | E-stop |
| Reset | `lab.rearm()`. Then turn safe mode off and arm again |

One click is 1, 10, 100 or **1000 mm**. There is **no fence check**.
