# WHB04B wireless pendant

`laguna.joystick` reads an XHC WHB04B pendant and writes its LCD. It commands
no motion. Step jog control built on it is tracked in issue #71.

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
