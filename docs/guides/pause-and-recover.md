# Pause and recover

You will hold a run, continue it, and deal with an e-stop. Practise this in a
[rehearsal](rehearse-an-experiment.md) first. The full rules are in
[Recovery](../manual/recovery.md).

## Hold a run

| You have | Do |
|---|---|
| A notebook | `lab.pause("reason")` |
| The terminal that runs `run_blocking()` | Ctrl-C, **once** |
| Another terminal, same directory | `touch PAUSE`, if the script called `lab.watch_for_safety()` |
| Another terminal | `kill -USR1 <pid>` |

The pump stops and the clock freezes. **The valves stay as they were**, so water can still
drain or flow through an open valve. Close them by hand if that matters:

```python
lab.flow.qin = False
lab.flow.qaux = False
```

If you do, open them again before you resume, because `resume()` does not.

!!! danger "Do not use plain `kill`, and do not press Ctrl-C twice"
    Both exit the program. Plain `kill` leaves the pump running.

## Continue

1. Delete the `PAUSE` file, if you made one.
2. Resume with `lab.resume()` or `kill -USR2 <pid>`. Expect the pump to start.
3. Send again any gantry or weir move that the pause cut short. The log shows the last
   weir target.

    ```python
    ALLOW_MOTION = False  # change to True when the weir is clear

    if ALLOW_MOTION:
        lab.weir.go_to_elevation(90)
    ```

4. Note it in the log:

    ```python
    lab.log_note("Paused to clear debris from the inlet")
    ```

5. If a survey was cut short, [finish it](../manual/recovery.md#re-acquire-an-interrupted-survey).

## Recover from an e-stop

In a notebook, where the same Python process is still running:

```python
lab.rearm()                          # the lab is now PAUSED and the gantry is locked
print(lab.safety_state)
print(lab.gantry.get_position())     # does this match the real gantry?
```

```python
ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

if ALLOW_MOTION:
    lab.gantry.set_safe_mode(False)  # the gantry can move from here, even while paused
```

```python
lab.resume()
```

The pump is off and the valves are closed until the next flow row. If you cannot wait for
it, restore the flow that the schedule calls for now:

```python
ALLOW_ACTUATION = False  # change to True when the flume is ready for water

if ALLOW_ACTUATION:
    lab.flow.qin = True
    if not (lab.flow.set_flowrate(12.0) and lab.flow.start()):
        print("The drive did not answer. Check the pump")
```

If `rearm()` returns `False`, something is still asking for a halt. Look for an `ESTOP`,
`STOP` or `PAUSE` file.

A script that used `run_blocking()` has already exited after an e-stop. Start a new run
with the rest of the schedule.

## End a run early

```python
lab.end_run("bed eroded to the base")
lab.disconnect_all()
```

`lab.stop()` is not enough. It only pauses.
