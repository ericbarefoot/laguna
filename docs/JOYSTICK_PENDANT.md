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
- With the axis knob at OFF the LCD does not update, though buttons still send.
  Step and Fn + Macro-10 are therefore ignored there; halts are not.
- The mode label and coordinates on the LCD are whatever the host last sent.
- The pendant has no e-stop or dead-man switch.

## Using it

One program at a time can hold the gantry connection, so the pendant runs in
the same Python session as the lab, not as a separate service.

```python
from laguna.joystick import StepJogController, Whb04bPendant

pendant = Whb04bPendant()
pendant.connect()
jog = StepJogController(pendant, lab.gantry, speed_mm_s=..., max_speed_mm_s=..., lab=lab)
jog.start()                        # safety buttons live, nothing can move yet

lab.gantry.set_safe_mode(False)    # your explicit "go"
jog.arm()
# at the gantry: press Step, pick an axis and step size, turn the wheel
jog.disarm()                       # then start the experiment as usual
```

`jog.start()` polls on its own thread, so the REPL stays free. Call
`jog.close()` before disconnecting. If a step is still moving, `close()` cancels
it by pausing the gantry and leaves it paused.

## Buttons

| Button | Action |
|---|---|
| Start/Pause | Pause; press again to resume |
| Stop | Stop. During an experiment this **ends the run** |
| Fn + Stop | E-stop |
| Reset | Re-arm after Stop or e-stop; the gantry stays in `safe_mode` |
| Step / Continuous | Wheel moves the gantry / wheel does nothing |
| Fn + Macro-10 | Soft limits off / on (armed, step mode only) |

- **The pendant does not replace the hardware e-stop.** It is a radio, and
  presses can be lost.
- Start/Pause, Stop, Fn + Stop and Reset work whenever `jog` is polling, armed
  or not. With `lab=` they act on the whole rig: pump, valves, schedule, clock.
- Resuming an experiment restarts its schedule, and with it scheduled motion.
  Look before pressing.
- Start/Pause is a toggle. If you are not sure whether the rig is already
  paused, press Stop.
- Resume and Reset are ignored for 1 s after a halt button, and when the press
  may be old.
- Reset leaves a stopped rig **paused**, clock frozen; Start/Pause (or
  `lab.resume()`) then continues it. Motion also needs
  `lab.gantry.set_safe_mode(False)` at the keyboard.

## Arming

`arm()` refuses, listing every reason, unless the gantry is connected, out of
`safe_mode` and not halted, no experiment is running or paused, the pendant has
reported, and soft limits are confirmed. After arming, the wheel does nothing
until **Step** is pressed.

Any halt, pendant loss, failed move, `safe_mode` or experiment start disarms.
A step that would pass a soft limit is refused without disarming.

The LCD label tells you whether the wheel is live: `STP` (or `MPG`, limits off)
means a click moves the gantry, `CON` means it does not. Disarming returns it to
`CON`. The percentage beside it is printed by the pendant itself and cannot be
changed: 2, 5, 10 and 30 % are the 1 mm, 10 mm, 100 mm and 1 m steps.

Only `arm()` arms again. Repositioning during a paused experiment is not
supported yet (#113).

## Step jog

One wheel click moves one step. Moves are **not fence-checked**; the
controller's soft limits, `safe_mode` and halts still apply. Clicks made during
a move are dropped, never queued.

**Move speed:** turn the axis knob to **A** and use the wheel. Each poll moves
one rung (0.5, 1, 2, 5, 10, 20, 50, 100 ... mm/s) up to `max_speed_mm_s`;
nothing moves while the knob is on A. The LCD shows the speed in the first row
and the maximum in the second, in m/s. `arm()` returns to `speed_mm_s`.

## Position on the LCD

The three rows follow the controller's position counter: every 0.5 s for the
axis being stepped, and each axis in turn (every 1.5 s) otherwise. After a pause
or stop they follow the axis until it has come to rest. While a script, scan or
experiment is moving the gantry they are not updated until that move ends, to
keep queries off the wire. The counter is what the controller believes, not an
encoder reading, so a stalled motor would not show.

A paused step is cancelled, not suspended: resuming allows motion again but does
not finish it.

## Soft limits off

Fn + Macro-10 sets NLT/PLT of X, Y and Z to +/-100 m, and the LCD label changes
from `STP` to `MPG`. **Nothing in software then stops an axis before its
mechanical end.** It needs `gantry.soft_limit_backup_file` in the config.

While limits are off only the pendant and the `*_unfenced` moves run; `move_to`,
scans and homing are refused.

The real limits return on a second press, on leaving step mode, on any disarm
(so on any halt while armed), on disconnect, and before `safe_mode` closes. A
step in progress, or another operation holding the gantry, finishes first. If
they were switched off from a script, they return before `resume()` or `rearm()`
allows motion again. After a crash they are restored the next time motion is enabled,
from the backup file. Limits that already read as wide are never saved as the real
ones: the override then refuses. If a restore cannot be confirmed the file stays and
`arm()` refuses.

Not yet checked on the real controller: that it accepts +/-100 m, what it does
when limits return while an axis is outside them, and the key codes sent for
Fn + Stop.
