# 6. From rehearsal to the rig

This tutorial takes a rehearsed experiment to real hardware, one step at a time. Each step adds a little more risk than the last. Stop at any step that surprises you.

!!! danger "From step 3, this page talks to real hardware"
    Steps 3 and 4 only connect and read. **Steps 5 to 7 move the gantry and weir and run the pump.** Before step 5, clear the area, and put a second person at the physical emergency stop.

!!! note "What has been tested"
    Steps 1 and 2 were run as written. Steps 3 to 7 were written from the code and its tests, and have **not** been run on a flume. Blocks that need the rig begin with `# needs the rig`.

## 1. Write the real config

In your clone, copy the example. Files in `config/` are ignored by Git, so yours stays local:

```bash
cp config/example_config.yaml config/my_rig.yaml
```

Only the gantry and Gocator are switched on in the example. Uncomment the other sections you have. Then go through every value, because they describe someone else's rig:

- Host names, IP addresses, serial device paths, ports and SSH keys
- `mqtt.node_name`, which the weir, pump and gauge use to find their messages
- Each gantry axis: its index, scale (`mm_per_unit`) and soft limits
- `fences`, which starts empty. Measure your obstacles and add a margin
- `frames`, where each instrument sits on the carriage
- `flow.calibration_file`, measured on your pump
- `gantry.safe_mode` is `true`

## 2. Rehearse that exact config

Rehearse the config you will really use, but **from a different folder**:

```bash
mkdir -p ~/flume-rehearsal
cp config/my_rig.yaml ~/flume-rehearsal/
cd ~/flume-rehearsal
```

Copy your schedule and pump calibration there too, if you have them.

!!! danger "A rehearsal can overwrite the real gantry's saved position"
    The example config saves the gantry's last position to `./gantry_position.json`, and a rehearsal writes its pretend position to the same file. If you rehearse in the folder you run the rig from, `restore_last_position()` will later load a made-up position. Keep the two folders apart. See [issue #151](https://github.com/ericbarefoot/laguna/issues/151).

Start `python` in the rehearsal folder:

```python
from laguna.experiment import setup_run

lab = setup_run("my_rig.yaml", simulate=True, speed_factor=5)
lab.start(duration=60).join()
lab.disconnect_all()
```

Add `schedule="..."` if you use one, and set `duration` to the full length. Then search `experiment_events_simulated.csv` for `error` and `skipped`, and fix everything you find.

Go back to your clone for the steps below.

## 3. Connect one device at a time

Leave out `simulate` and you are talking to the rig. Use a bare `FlumeLab`, which runs no schedule:

```python
# needs the rig
from laguna import FlumeLab

lab = FlumeLab("config/my_rig.yaml")
for name in ("gauge", "weir", "flow", "gantry"):    # the ones you have
    lab.add(name)
    print(name, "connected:", lab.get_subsystem(name).connect())
```

A `False` here means a wrong address or a device that is off. Fix it before going on. Connecting does not move anything while `gantry.safe_mode` is `true`.

## 4. Read, and compare with your eyes

```python
# needs the rig
for name, status in lab.get_system_status().items():
    print(name, status)
```

Check the gauge against a ruler, the weir against its scale, and the gantry against a tape measure. If the gantry has been powered off, its position is meaningless until you reference it in step 5.

## 5. Move the gantry a little

!!! danger "The gantry moves from here"
    Everyone clear, and a hand on the emergency stop.

First, turn on the halt files from [tutorial 2](02-pause-stop-and-recover.md), and keep a second terminal open in the same folder. `touch ESTOP` there halts everything:

```python
# needs the rig
lab.watch_for_safety()
```

Next, unlock the gantry. This turns its motors on and releases its Y and Z brakes:

```python
# needs the rig: THE GANTRY CAN MOVE FROM HERE
print("unlocked:", lab.gantry.set_safe_mode(False))
```

It should print `True`. If not, the connection was lost, so go back to step 3.

Now tell the gantry where it is. All three ways need it unlocked. Choose one:

| Call | Does it move? | Use it when |
|---|---|---|
| `lab.gantry.home().wait()` | **Yes, and Z goes down first. Read the warning below** | You need a fresh reference |
| `lab.gantry.set_position([x, y, z, theta])` | No | You have measured where it is |
| `lab.gantry.restore_last_position()` | No | Power was lost, nothing has moved since, and no rehearsal ran in this folder |

!!! danger "Homing drives Z down"
    `home()` moves Z first, downwards, until it reaches its switch. Then it moves X and Y to theirs. Homing does not check your fences.

    Before you call it, make sure the whole path is clear: nothing below the gantry or its instruments, and nothing in the way along X and Y. Keep a hand on the emergency stop until it has finished.

Then make one short, slow move, towards open space:

```python
# needs the rig: THE GANTRY MOVES
x = lab.gantry.get_position()[0]
lab.move_to(X=x + 10, speed=5).wait()
print(lab.gantry.get_position())
```

Measure it. It should have gone 10 mm, in the direction you expected. If either is wrong, lock the gantry with `lab.gantry.set_safe_mode(True)` and correct the config.

Check Z the same way. +Z is up, so this raises it:

```python
# needs the rig: THE GANTRY MOVES UP
z = lab.gantry.get_position()[2]
lab.move_to(Z=z + 5, speed=5).wait()
print(lab.gantry.get_position())
```

Look above it first. Only lower Z once you have seen it rise.

## 6. Try the water

!!! danger "The weir, pump and valves have no safe mode"
    Each block below has a switch that is `False`. Once you change it to `True`, its lines act at once. Laguna cannot see the manual valves, and does not check that the water has somewhere to go. Walk the circuit first, and make sure there is water for the pump and that it will not run against closed valves.

```python
# needs the rig: THE WEIR MOVES
ALLOW_MOTION = False    # change to True when the weir is clear

here = lab.weir.get_elevation()
print("weir at", here)
assert here == here, "no reading yet: try again"     # nan is never equal to itself
if ALLOW_MOTION:
    lab.weir.enable()
    if lab.weir.go_to_elevation(here + 5):
        lab.weir.wait_for_move()
    else:
        print("The weir did not accept the move")
    print("weir at", lab.weir.get_elevation())
```

The check stops you moving from an unknown height. If it fails, no reading has arrived yet, so wait a few seconds and run the block again.

!!! warning "`set_elevation()` does not move the weir"
    It tells the controller that the weir is *already* at that height. To move it, use `go_to_elevation()`.

```python
# needs the rig: THE PUMP STARTS
import time

ALLOW_ACTUATION = False     # change to True after walking the water circuit

if ALLOW_ACTUATION:
    try:
        lab.flow.qin = True     # if your circuit uses this valve
        # 2 L/min: use a low flow within your calibration
        if lab.flow.set_flowrate(2.0) and lab.flow.start():
            time.sleep(10)
        else:
            print("The drive did not answer. Check the pump")
    finally:
        lab.end_run(reason="bench test finished")   # stops the pump, then closes qin and qaux
        lab.disconnect_all()
```

The `finally` part runs even if you interrupt the wait, so the pump is still told to stop.

Measure the flow while it runs. `get_flowrate()` tells you what you asked for, not what is flowing.

## 7. Run the experiment

Keep the real run in a script that connects, checks every device, and then asks before anything acts. Save it as `run_experiment.py` in both folders:

```python title="run_experiment.py"
import argparse

from laguna.experiment import run_blocking, setup_run

parser = argparse.ArgumentParser()
parser.add_argument("config")
parser.add_argument("--schedule")
parser.add_argument("--duration", type=float, required=True)
parser.add_argument("--live", action="store_true", help="use the real rig")
args = parser.parse_args()


def not_connected(lab, live):
    """List the devices that did not connect."""
    status = lab.get_system_status()
    missing = [name for name, s in status.items() if not s.get("is_connected", True)]
    if live and lab.get_subsystem("pi_cameras") is not None:
        # Pi cameras always report that they connected, so ask each one.
        reachable = lab.pi_cameras.check_connectivity()
        missing += [host for host, ok in reachable.items() if not ok]
    return missing


lab = setup_run(args.config, schedule=args.schedule, simulate=not args.live)

missing = not_connected(lab, args.live)
if missing:
    lab.disconnect_all()
    raise SystemExit(f"Not started. Not connected: {', '.join(missing)}")

if args.live:
    print("LIVE RUN: the gantry, weir, pump and valves can all act.")
    if input("Area clear, gantry referenced, emergency stop staffed? Type GO: ") != "GO":
        lab.disconnect_all()
        raise SystemExit("Not started.")

lab.watch_for_safety()
if args.live and lab.get_subsystem("gantry") is not None:
    if not lab.gantry.set_safe_mode(False):     # the gantry can move from here
        lab.disconnect_all()
        raise SystemExit("Not started. The gantry connection was lost.")
run_blocking(lab, duration=args.duration)
```

It rehearses unless you add `--live`:

```bash
# in the rehearsal folder
python run_experiment.py my_rig.yaml --duration 60

# needs the rig: in the folder you run the rig from
python run_experiment.py config/my_rig.yaml --duration 60 --live
```

`setup_run()` carries on without a device that fails to connect, so the script checks for itself and stops before it asks you anything. Fix the device, or take its section out of the config if you mean to run without it.

Nothing is unlocked and the schedule does not start until you type `GO`. Keep `gantry.safe_mode: true` in the config: with `false`, connecting alone turns the gantry's motors on and releases its brakes, before the question.

While it runs:

- **Ctrl+C once** pauses, which also stops the pump. **Ctrl+C again** disconnects and exits. Valves that were open stay open, so check them.
- **`touch PAUSE`** in the same folder also pauses. Delete the file, then resume with the `kill -USR2` command printed at the start.
- **`touch ESTOP`** in the same folder is the software emergency stop.
- **Do not use a plain `kill`.** It disconnects without stopping the pump. See [issue #147](https://github.com/ericbarefoot/laguna/issues/147).

The real record is `experiment_events.csv`, without the `_simulated` ending. Copy it somewhere safe, along with the `runs/<run id>/` folder.

## Where next

The [full-experiment notebook](https://github.com/ericbarefoot/laguna/blob/develop/examples/tutorial_full_experiment.ipynb) combines every instrument, with the same kind of live switch.
