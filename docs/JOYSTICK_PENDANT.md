# WHB04B wireless pendant

`laguna.joystick` reads an XHC WHB04B pendant and writes its LCD. The drivers
command no motion; `StepJogController` (below) does. The whole feature is
tracked in issue #71.

**Three things to know before using it:**

- Its moves are **not fence-checked**.
- Fn + Macro-10 also removes the soft limits. Nothing in software then stops an
  axis before its mechanical end.
- It is **not an e-stop**. It is a radio, and presses can be lost.

[`example_17`](https://github.com/ericbarefoot/laguna/blob/develop/examples/example_17_pendant_positioning.py)
is a ready-made session, with motion off by default. Work through the
[on-rig checklist](JOYSTICK_RIG_CHECKLIST.md) before relying on the pendant.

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
- The mode label and coordinates on the LCD are whatever the host last sent. It
  accepts no text, only a few fixed labels and three numbers. After `RESET` has
  been shown, the `*` beside the selected axis stays partly erased for a while.
- The pendant has no e-stop or dead-man switch.

## Using it

One program at a time can hold the gantry connection, so the pendant runs in
the same Python session as the lab, not as a separate service. Add it to the lab
config; both speeds are required:

```yaml
joystick:
  speed_mm_s: 10
  max_speed_mm_s: 100
```

```python
lab = FlumeLab("lab.yaml").add("gantry").add("joystick")   # or add_all()
lab.connect_all()                  # safety buttons live, nothing can move yet

lab.gantry.set_safe_mode(False)    # your explicit "go"
lab.joystick.arm()
# at the gantry: pick an axis and step size, press Macro-1, turn the wheel
lab.start(duration=...)            # ends manual mode by itself
```

With the `joystick:` section present, `connect_all()` waits up to 25 s for the
receiver and returns False without it. Polling runs on its own thread, so the
REPL stays free. The buttons work from `connect_all()` until `disconnect_all()`,
including during an experiment. Disconnecting during a step cancels it by pausing
the gantry.

Start such a session with the environment's own `python`, not `conda run`, and end
it with Ctrl-D. Ctrl-C under `conda run` ends conda and leaves Python running,
still connected to the gantry and with motion still enabled.

Under `simulate=True` the pendant is a `FakePendant`, scripted through
`lab.joystick.pendant`. That cannot check axis directions, radio latency or how
the real controller treats its soft limits.

## Buttons

| Button | Action |
|---|---|
| Start/Pause | Pause; press again to resume. In manual mode: wheel off / on |
| Macro-1 | Manual mode on / off |
| Stop | Stop. During an experiment this **ends the run** |
| Fn + Stop | E-stop |
| Reset | Re-arm after Stop or e-stop; the gantry stays in `safe_mode` |
| Step / Continuous | In manual mode: wheel moves the gantry / wheel does nothing |
| Fn + Macro-10 | Soft limits off / on (manual mode, wheel live) |

- A step keeps moving after the press while the axis slows down: at least 48 mm
  on X at 100 mm/s. Macro-1, Continuous and the knobs do not stop a step.
- Start/Pause, Stop, Fn + Stop and Reset work whenever the joystick is connected,
  armed or not. They act on the whole rig: pump, valves, schedule, clock.
- Resuming an experiment restarts its schedule, and with it scheduled motion.
  Look before pressing.
- Start/Pause is a toggle. If you are not sure whether the rig is already
  paused, press Stop.
- Start/Pause does not resume a pause the pendant did not make: a script or a
  safety check may have paused because something failed. Find out why, then go
  into manual mode and out again (Macro-1 twice) and press Start/Pause, or call
  `lab.resume()` at the keyboard.
- Resume and Reset are ignored for 1 s after a halt button, and when the press
  may be old.
- Reset leaves a stopped rig **paused**, clock frozen; Start/Pause (or
  `lab.resume()`) then continues it. Motion also needs
  `lab.gantry.set_safe_mode(False)` at the keyboard.

## Arming and manual mode

Two things must be true before the wheel moves anything:

1. **Armed**, at the keyboard: `lab.joystick.arm()`. It refuses, listing every
   reason, unless the gantry is connected, out of `safe_mode` and not stopped,
   the pendant has reported, and soft limits are confirmed. It lasts through
   pauses and experiments, until a stop, an e-stop, `safe_mode`, a disconnect or
   `disarm()`.
2. **Manual mode**, at the pendant: **Macro-1**, without Fn. It needs the axis
   knob off OFF, and either no experiment or a paused one. The wheel is live at
   once. Macro-1 again ends it.

A lost pendant, a failed move, a halt from elsewhere or another operation moving
the gantry ends manual mode; press Macro-1 to start it again. After a lost
pendant that needs no new `arm()`, so whoever switches it back on can move the
gantry; use `disarm()` if that is not wanted.

Macro-1 is refused while something else is moving the gantry. **Between two moves
of a script it is not**: the software cannot tell that more are coming. Do not use the
wheel while a script is moving the gantry.

A step that would pass a soft limit is only refused.

**Moving the gantry during an experiment**

1. Start/Pause: the experiment pauses.
2. Macro-1: manual mode. Step the gantry where you need it.
3. Macro-1: manual mode ends.
4. Start/Pause: the experiment resumes.

The experiment stays paused throughout, with its clock frozen, and only the
pendant can move the gantry. In manual mode Start/Pause only switches the wheel
off and on; it never resumes the experiment, nor any pause that was already there
when manual mode began. `lab.resume()` at the keyboard
does, after ending manual mode, stopping any step and restoring soft limits.

**The gantry is not driven back to where it was.** The next scheduled move starts
from wherever you left it, so check that its path is clear. A survey pass cut
short by the pause is not repeated. The event log records the position on
entering and leaving manual mode.

**After Stop or e-stop:** press Reset, then at the keyboard
`lab.gantry.set_safe_mode(False)` and `lab.joystick.arm()`, then Macro-1.

The top of the LCD tells you what the wheel does:

| LCD | Meaning |
|---|---|
| `2%`, no word | Not in manual mode: the wheel does nothing |
| `STP:2%` | Manual mode: a click moves the gantry |
| `CON:2%` | Manual mode, wheel switched off by Start/Pause or Continuous |
| `RESET` | Stopped or e-stopped: press Reset, then use the keyboard |
| `F:0` | The wheel does nothing |
| `F:5` | A click moves the gantry, at 5 mm/s |
| `X1 Y1 Z1` instead of `X Y Z` | Soft limits are **off**, whatever the label says |

Macro-1 is also the pendant's Feed+ button, so pressing it brings up `F:` and a
number in place of the label. It can stay there; resending the label does not
remove it. The number is therefore the jog speed, or 0 while the wheel is off
(0.5 mm/s shows as 1). Macro-3 and Macro-4 bring up `S:` in the same way.

The percentage is printed by the pendant itself and cannot be changed: 2, 5, 10
and 30 % are the 1 mm, 10 mm, 100 mm and 1 m steps.

## Step jog

One wheel click moves one step. Moves are **not fence-checked**; the
controller's soft limits, `safe_mode` and halts still apply. Clicks made during
a move are dropped, never queued.

**Move speed:** turn the axis knob to **A** and use the wheel. Each poll moves
one rung (0.5, 1, 2, 5, 10, 20, 50, 100 ... mm/s) up to `max_speed_mm_s`;
nothing moves while the knob is on A. The LCD shows the speed in the first row
and the maximum in the second, in m/s. The speed you choose is kept through
pauses, manual mode and re-arming; a new connection starts at `speed_mm_s`.

The controller keeps the last speed each axis was given, and a scripted move
without `speed=` uses it. So when manual mode ends, each axis gets back the speed
it had before, unless a script has set another since. Until then a scripted move
without `speed=` runs at the pendant's speed. An experiment does not
start or resume if that fails.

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

Fn + Macro-10 sets NLT/PLT of X, Y and Z to +/-100 m, and the LCD names the
axes `X1 Y1 Z1`. **Nothing in software then stops an axis before its
mechanical end.** It needs `gantry.soft_limit_backup_file`, an absolute path, in the config.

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

The real controller accepts +/-100 m and restores the limits correctly. If they
return while an axis is outside them, nothing moves (tested 2026-12-30), and the
pendant then refuses **every** step of that axis, even back in. Switch the limits
off again, step in, and switch them back on. See the [on-rig checklist](JOYSTICK_RIG_CHECKLIST.md).
