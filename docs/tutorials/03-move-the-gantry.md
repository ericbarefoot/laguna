# 3. Move the gantry

You will move the gantry, stop it mid-move, and see Laguna refuse a path through an obstacle.

**This is a rehearsal**, with a pretend gantry. It starts at zero on every axis, takes roughly as long as a real one to travel, and never touches a motor.

## Describe the gantry

Save as `gantry.yaml`:

```yaml title="gantry.yaml"
gantry:
  safe_mode: true
  fences:
    - type: box
      name: equipment_post
      x: [400, 420]
      y: [400, 420]
      z: [0, 50]
frames:
  instruments:
    od2000:
      translation: [52, -18, 0]
```

**+Z is up.** A larger Z raises the gantry and a smaller Z lowers it towards the bed.

A **fence** is a keep-out zone, in millimetres. This one surrounds a post that stands from Z 0 up to Z 50. The `frames` section says where an instrument sits on the carriage, which you will use at the end.

```python
import logging
import time

from laguna import FlumeLab

lab = FlumeLab("gantry.yaml", simulate=True)
logging.getLogger().setLevel(logging.CRITICAL)     # keep the screen quiet
lab.add("gantry")
lab.connect_all()
print("position:", lab.gantry.get_position())
print("locked:", lab.gantry.safe_mode)
```

The position is `[X, Y, Z, Theta]`. The config says `safe_mode: true`, yet the gantry is unlocked, because a rehearsal always unlocks its pretend gantry.

## See the lock work

Put it on and try to move:

```python
lab.gantry.set_safe_mode(True)
try:
    lab.move_to(X=100)
except Exception as error:
    print("Refused:", error)
```

On a real rig this is how the gantry starts. Unlocking is always its own step:

```python
lab.gantry.set_safe_mode(False)
```

!!! danger "On a real gantry, unlocking is the moment to look up"
    `set_safe_mode(False)` turns the motors on, releases the Y and Z brakes, and lets the next command move it. Clear the area and have someone at the emergency stop first.

## Move

```python
lab.move_to(X=100, Y=50, speed=50).wait()
print([round(p, 1) for p in lab.gantry.get_position()])
```

- You name the axes to move, and the rest stay where they are. A full list, `lab.move_to([100, 50, 0, 0], speed=50)`, sets all four.
- Positions are absolute, not distances from here. `speed` is in millimetres per second.
- `move_to()` returns as soon as the move starts. `.wait()` holds your script until it has finished.

## Stop mid-move

Because `move_to()` returns at once, you can halt a move in progress:

```python
move = lab.move_to(X=300, speed=20)
time.sleep(1)
lab.pause(reason="hand near the rail")
try:
    move.wait()
except Exception as error:
    print("Stopped:", error)
```

`resume()` allows motion again, but it does not finish the interrupted move. You decide where to go next. On a real gantry, read the position first. A pretend gantry jumps straight to its target, so the position it reports here means nothing.

```python
lab.resume()
lab.move_to(X=100, speed=50).wait()
```

## Meet the fence

The path is checked before anything is sent:

```python
try:
    lab.move_to([410, 410, 10, 0], speed=50)
except Exception as error:
    print("Refused:", error)
print([round(p, 1) for p in lab.gantry.get_position()])
```

The gantry did not move. The check covers the whole path, so a move that passes through the post and ends somewhere clear is refused too.

You can also ask without moving, and this needs no connection:

```python
problems = lab.gantry.checker.check_ribbon((0, 0, 10), (600, 600, 10))
print(len(problems), "problem found")
```

The same path above the post is allowed, because +Z is up:

```python
problems = lab.gantry.checker.check_ribbon((0, 0, 60), (600, 600, 60))
print(len(problems), "problems found")
```

!!! warning "Fences check the position you command, not the whole machine"
    They know nothing about the size of the carriage or the instruments hanging from it. Draw them larger than the obstacle to allow for both.

## Aim an instrument

`move_to()` places the gantry. Usually you care where the *instrument* measures, and `place()` handles the offset:

```python
lab.place("od2000", [200, 100, 0], speed=50).wait()
print([round(p, 1) for p in lab.gantry.get_position()])
```

To measure at X 200, Y 100, the gantry went to X 148, Y 118. It subtracted the 52 and −18 you gave under `frames`.

```python
lab.disconnect_all()
```

## What a rehearsal cannot tell you

The pretend gantry has no ends, so it will happily go to X = 50,000. It does not know which way your axes point, or where your real post is.

Next: [Scan a surface](04-scan-a-surface.md).
