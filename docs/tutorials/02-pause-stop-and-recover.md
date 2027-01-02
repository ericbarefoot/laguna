# 2. Pause, stop and recover

You will halt a running experiment in each of the ways Laguna offers, and bring it back. Practise this until it is dull, so that it is familiar when it matters.

**This is a rehearsal.** On a real rig the physical emergency stop comes first. Software is not a substitute for it.

## The four verbs

| Call | Use it when | Afterwards |
|---|---|---|
| `lab.pause()` | You want to look at something | `lab.resume()` carries on |
| `lab.end_run()` | You are finished early | The run is over. Start a new lab |
| `lab.estop()` | Something is wrong | `lab.rearm()`, then `lab.resume()` |
| `lab.stop()` | Avoid it: it is another name for `pause()` | As for `pause()` |

All of them stop the gantry, the weir and the pump. `end_run()` and `estop()` also close `qin` and `qaux`, and `estop()` puts the gantry's brakes on and turns its motors off.

## Set up

Save as `practice.yaml`:

```yaml title="practice.yaml"
gantry:
  safe_mode: true
weir: {}
flow: {}
```

```python
import logging
import time
from pathlib import Path

from laguna import FlumeLab

lab = FlumeLab("practice.yaml", simulate=True)
logging.getLogger().setLevel(logging.ERROR)     # keep the screen quiet
lab.add_all()
lab.connect_all()
run = lab.start(duration=600)
lab.flow.qin = True
lab.flow.set_flowrate(0.5)
lab.flow.start()
```

`add_all()` adds every subsystem in the config. You started the pump by hand, as if a schedule had.

## Pause and resume

```python
lab.pause(reason="bubble under the gauge")
frozen = lab.clock.elapsed()
time.sleep(2)
print(lab.safety_state, lab.clock.elapsed() == frozen)
```

The clock did not move. Now explain the pause, for whoever reads the log later:

```python
lab.log_note("Cleared a bubble from under the gauge")
lab.resume()
print(lab.safety_state)
```

`resume()` restarts the pump at its old setting, because it was running when you paused. A pump that was off stays off.

!!! warning "Resuming can restart the pump"
    On a real rig, check that it is safe for the pump to start before you call `resume()`.

## Halt from outside Python

A busy script may not take your typing. Laguna can watch for files named `PAUSE`, `STOP` and `ESTOP` in the folder you started it from. **This is off until you turn it on:**

```python
lab.watch_for_safety()
```

Now, from another terminal in the same folder, you would run `touch PAUSE`. Here, do the same from Python:

```python
Path("PAUSE").touch()
time.sleep(0.5)
print(lab.safety_state)
```

Try to resume while the file is still there:

```python
lab.resume()
print("still", lab.safety_state)
```

Laguna refuses, because the reason for the pause has not been cleared. Remove the file, then resume:

```python
Path("PAUSE").unlink()
time.sleep(0.5)
lab.resume()
print("now", lab.safety_state)
```

Any program that can create a file can use this, such as a script that checks the cameras.

## Emergency stop

```python
lab.estop(reason="practice")
print(lab.safety_state, lab.flow.get_status()["qin_open"])
```

The pump is off and the inlet valve is closed. `resume()` alone will not bring the rig back:

```python
try:
    lab.resume()
except RuntimeError as error:
    print("Refused:", error)
```

Recovery takes three deliberate steps. First, `rearm()` clears the stop. It leaves the rig paused:

```python
print(lab.rearm(), lab.safety_state)
```

Second, `resume()` restarts the clock and the schedule. The pump stays off and the valves stay closed until you or the schedule command them:

```python
lab.resume()
print(lab.safety_state, "gantry locked:", lab.gantry.safe_mode)
```

Third, if the gantry has to move, unlock it. On a real rig, walk over and look at it first:

```python
lab.gantry.set_safe_mode(False)
```

## End the run

```python
lab.end_run(reason="practice finished")
print(lab.safety_state)
lab.disconnect_all()
```

!!! danger "Disconnecting does not stop the pump"
    `disconnect_all()` only closes the connections. If the pump is running, it keeps running. Always call `lab.end_run()` first when you leave a run early. A scheduled run that reaches its full duration does this for you, but leaving a `with lab.experiment():` block does not. See [issue #147](https://github.com/ericbarefoot/laguna/issues/147).

## Read the story back

```python
import pandas as pd

events = pd.read_csv("experiment_events_simulated.csv")
story = events[events.subsystem.isin(["flume_lab", "operator"])]
print(story[["runtime_s", "event_type", "notes"]].to_string(index=False))
```

Every halt is there with its reason, alongside your note.

Next: [Move the gantry](03-move-the-gantry.md).
