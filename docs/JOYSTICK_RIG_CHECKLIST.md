# Pendant on-rig checklist

What to check on the real gantry before relying on the pendant, and again after a
change to the pendant code, the gantry's mechanics or the controller. Simulation
cannot check any of it. Read [the pendant guide](JOYSTICK_PENDANT.md) first.

Start with
[`example_17`](https://github.com/ericbarefoot/laguna/blob/develop/examples/example_17_pendant_positioning.py).
Two people are best: one at the gantry with the hardware e-stop in reach, one at
the keyboard.

## Before enabling motion

- [ ] The position printed matches where the gantry really is. If not, stop:
      after a power cycle the soft limits mean nothing until it is re-referenced.
- [ ] People are clear, and there is free travel both ways on every axis. The
      pendant does not check fences.
- [ ] Speed 5 mm/s, step 0.001 (1 mm).

## Checks

Do them in this order. "Last done" is the date it last passed on the rig, and the
commit it was tested with. **Repeat** marks a check whose code has changed since:
`d1b6e4a` and `cd83f6a` changed Start/Pause, arming, move speed and how an
experiment resumes; `754945d` which steps the soft limits refuse and how limits are
restored after a crash; `85ae0c6` Start/Pause during an experiment;
`9a45ba9` how every resume handles a halt pressed meanwhile.

| # | Check | Expect | Last done |
|---|---|---|---|
| 1 | One click each way on X, Y, Z | Right axis, right direction, 1 mm | 2026-12-30, `ff12e12`, Y and Z with 10 mm steps |
| 2 | One click at 0.01, 0.1 and 1.0 on X | 10 mm, 100 mm, 1 m | 2026-12-30, `ff12e12` |
| 3 | Start/Pause during a 100 mm step, at 5, 20, 50 and 100 mm/s | Stops; note the distance. Pressed again, the wheel is back and the rest of the step is not made | 2026-12-30, `18282a7`. **Repeat** |
| 4 | Stop during a step | Stops. Reset, then the keyboard, then Macro-1 are needed to move again | 2026-12-30, `18282a7` |
| 5 | Fn + Stop during a step | The same, with a harder stop | 2026-12-30, `18282a7` |
| 6 | A step past a soft limit | Refused; the opposite direction still works | 2026-12-30, `ff12e12` |
| 7 | Pendant switched off in manual mode | Manual mode ends. Back on, the wheel is dead until Macro-1 | 2026-12-30, `9697cc4` |
| 8 | Pendant switched off **during** a slow 10 mm step | The step finishes, then nothing more | 2026-12-30, `9697cc4` |
| 9 | Receiver unplugged in manual mode, then plugged back in | As 7 | 2026-12-30, `9697cc4` |
| 10 | `lab.start(600)`, Start/Pause, Macro-1, move, Macro-1, Start/Pause | The experiment resumes with its clock where it stopped | 2026-12-30, `ee65865`, with the pump running. **Repeat** |
| 11 | `lab.pause(reason="test")` during an experiment, then Start/Pause | Refused until Macro-1 has been pressed twice | 2026-12-30, `ff12e12`. **Repeat** |
| 12 | Note `lab.gantry.cmd.get_speed(lab.gantry.x)`, step X at another speed, leave manual mode, read it again | The first value is back | 2026-12-30, `9697cc4` |
| 16 | At 2 mm/s, lose the network to the gantry during a 100 mm step, hardware e-stop in reach: **nothing else can stop it** | The step finishes at its target. Nothing moves when the network returns | 2026-12-30, `ee65865`: ended within 0.01 mm of the target. The program noticed only once the step was due to end |

## Soft limits off

Last, at 5 mm/s and small steps, with free travel past the limit you will cross.
Needs `gantry.soft_limit_backup_file` in the config.

| # | Check | Expect | Last done |
|---|---|---|---|
| 13 | Fn + Macro-10 on, step past a limit, step back inside, Fn + Macro-10 off | LCD shows `X1 Y1 Z1`, then `X Y Z`. The log says `Soft limits restored and confirmed` | 2026-12-30, `18282a7` |
| 14 | As 13, but switch limits back on while still outside, then try to step either way | Nothing moves when they return. Every step is refused, in or out, until the limits are off again | 2026-12-30, `18282a7` |
| 15 | Limits off, nothing moving, `kill -9` the program. Start it again and enable motion | The log says the limits were restored; a step past one is refused | 2026-12-30, `ff12e12`: limits restored and read back. The step past one was not tried after the restart |

For 15: `kill -9` skips the normal shutdown, so the brakes stay released with the
motors holding the axes, and the limits stay off until the program next enables
motion. Do not leave the rig in that state.

## Stopping distances measured

X axis, 2026-12-30, worked out from the event log and the position counter. The
position is only read every 0.5 s, so these are bounds, not exact values.

| Button | Speed | Travel after the press |
|---|---|---|
| Stop | 50 mm/s | 13 mm or less |
| Fn + Stop | 50 mm/s | 7 mm or less |
| Start/Pause | 100 mm/s | at least 48 mm |

Start/Pause also stopped steps at 5, 20 and 50 mm/s, but the distance was not
worked out. Y and Z have not been measured.

## Radio noise

2026-12-30, four working positions, WiFi on. At
each position: 10 clicks each way and 10 presses of Stop.

| Pump | Clicks received | Stop presses received | Received while untouched | Link lost |
|---|---|---|---|---|
| Off | 77 of 80 | 40 of 40 | 0 | 0 |
| On, from before its start | 80 of 80 | 40 of 40 | 0 | 0 |

The 3 missing clicks were the first ones at the first position, with the pump off.
A miscount and a loss look the same here; the walk test in laguna#72 also came up 2
short at its first position. 40 of 40 still allows a loss of up to about 7 %, so
check that the gantry has stopped after pressing Stop.
