# Position the gantry

You will connect with motion locked, check the position, unlock the gantry, home it and
move an instrument over a point.

!!! danger "Before you start"
    Locate the physical e-stop. Clear the gantry's whole path. Homing drives to the
    switches with **no fence check**.

## 1. Connect with motion locked

```python
from laguna import FlumeLab

lab = FlumeLab("rig.yaml").add("gantry")
if not lab.connect_all():
    raise SystemExit("The gantry did not connect")
print("Safe mode:", lab.gantry.safe_mode)
print("Position:", lab.gantry.get_position())
```

Compare the position with the real gantry. Fences and limits are meaningless if it is
wrong.

## 2. Unlock it

This powers the motors and releases the Y and Z brakes.

```python
ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

if ALLOW_MOTION:
    lab.gantry.set_safe_mode(False)
```

While `ALLOW_MOTION` is `False`, the moves below raise "blocked by safe_mode".

## 3. Home it, if you need to

Home after a power cycle, or whenever the position is in doubt.

```python
lab.gantry.home().wait()
print(lab.gantry.get_position())
```

!!! danger "Watch Z when it homes"
    +Z is up, and the code homes each axis in its negative direction. That suggests that Z
    moves **down** first. Make sure that there is room below the instruments, and be ready
    at the physical e-stop. See [Homing](../manual/gantry.md#homing).

It homes Z, then X, then Y at 10 mm/s, so a long axis takes several minutes. To stop it
early in a notebook, interrupt the cell, then call `lab.pause()`.

## 4. Move in small steps first

**+Z is up.** Check that the config agrees with the rig: move up 5 mm and watch.

```python
z = lab.gantry.get_position()[2]
lab.gantry.move_to(Z=z + 5, speed=5).wait()
```

Now raise Z until it clears everything, before you move X and Y. The numbers are
examples:

```python
CLEAR_Z = 100   # high enough to clear everything on your rig

lab.gantry.move_to(Z=CLEAR_Z, speed=10).wait()
lab.gantry.move_to(X=300, Y=200, speed=20).wait()
```

!!! warning "Interrupting `.wait()` does not stop the gantry"
    Moves run in the background. If you interrupt a cell, the gantry keeps going. Call
    `lab.pause()` for a smooth stop or `lab.estop()` for an abort.

## 5. Put an instrument over a point

With `frames` in your config, use experiment coordinates and let laguna work out where the
gantry must go:

```python
lab.place("gocator", [800, 500, 100], speed=20).wait()
```

`lab.place()` moves all three axes together. Raise Z first if there is anything to avoid.

## 6. Lock it again

```python
lab.gantry.set_safe_mode(True)
lab.disconnect_all()
```

Locking stops the gantry and engages the brakes.

## If a move is refused

| Message | What to do |
|---|---|
| `blocked by safe_mode` | Turn safe mode off |
| `Trajectory enters exclusion zone` | Split the move to go round. If you are already inside a fence, take a short `step_unfenced()` out while you watch |
| `motors off` | `lab.gantry.set_safe_mode(False)` turns them on |
| `MotionBusyError` | Wait for the other move |
| `MotionHalted` | The move was cut short. Check why, resume, then send it again |

To move it by hand with the wireless pendant, see
[Wireless pendant](../manual/gantry.md#wireless-pendant). `examples/example_17_pendant_positioning.py`
is a ready-made script whose motion switch is off.
