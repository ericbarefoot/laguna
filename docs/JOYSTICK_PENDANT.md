# WHB04B wireless pendant

`laguna.joystick` reads an XHC WHB04B pendant and writes its LCD. The drivers
command no motion; `StepJogController` (below) does. The whole feature is
tracked in issue #71.

## Setup (Linux)

Create `/etc/udev/rules.d/70-whb04b.rules`. The number matters: `uaccess` only
works from a file that sorts before `73-seat-late.rules`.

```
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="10ce", ATTRS{idProduct}=="eb93", MODE="0660", GROUP="plugdev", TAG+="uaccess"
```

Then reload and replug the receiver:

```bash
sudo udevadm control --reload
```

## Units

Step sizes and the positions shown on the LCD are in **metres**. The gantry API
takes millimetres, so a caller converts.

| Speed knob label | Step |
|---|---|
| 0.001 | 1 mm |
| 0.01 | 10 mm |
| 0.1 | 100 mm |
| 1.0 | 1 m |

The 60 % and 100 % positions have no step.

## Behaviour to know about

- Unless a program holds it open, the receiver drops off USB and returns about
  every 10 s, so connecting can take that long.
- A held button sends one press and one release, nothing in between. Silence
  means neither alive nor dead.
- Switching off or removing a battery produces a `Disconnected` event. Walking
  out of range is untested.
- Poll `read()` continuously. The kernel buffers 64 reports and, once full,
  appears to drop new ones (from its source, not tested), so after a polling gap
  a power-off report can be missing and `connected` can stay true.
- The mode label and coordinates on the LCD are whatever the host last sent.
- The pendant has no e-stop or dead-man switch.

## Step jog

`StepJogController(pendant, gantry, speed_mm_s=..., max_speed_mm_s=...)` moves one step per wheel
click, after `enable()` and a press of **Step**. Moves are **not fence-checked**;
the controller's soft limits, `safe_mode` and halts still apply. Clicks made
during a move are dropped, never queued.

**Move speed:** turn the axis knob to **A** and use the wheel. Each poll moves
one rung (0.5, 1, 2, 5, 10, 20, 50, 100 ... mm/s) up to `max_speed_mm_s`;
nothing moves while the knob is on A. The LCD shows the speed in the first row
and the maximum in the second, in m/s. `enable()` returns to `speed_mm_s`.

Not yet in place (#75): arming preconditions, pendant Stop and Reset, and the
soft-limit override. Until then the pendant cannot stop a step in progress, so
do not use it on the real gantry.
