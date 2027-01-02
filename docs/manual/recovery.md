# Recovery

Start with `lab.safety_state`, then read the last rows of the event log. They record what
caused the halt.

| State | How you got there | Way back |
|---|---|---|
| `PAUSED` | `pause()`, `stop()`, Ctrl-C, or a failure that pauses the run | `lab.resume()` |
| `ESTOPPED` | `estop()` or the pendant | `rearm()`, safe mode off, `resume()` |
| `STOPPED` | `end_run()` or the run finished | Start a new run |
| `RUNNING`, but the gantry refuses to move | `lab.gantry.stop()` or safe mode is on | [Clear the gantry](#after-stopping-only-the-gantry) |

## After a pause

Fix the cause, then:

```python
lab.resume()
```

- The clock and schedule continue from where they froze.
- The pump restarts only if it was running before the pause.
- **The gantry move that was interrupted is not finished.** Command it again.
- **The weir move that was interrupted is not finished.** Send it again with
  `lab.weir.go_to_elevation(mm)`, or the weir stays wherever it stopped until the next
  schedule row.
- A scan that was interrupted is discarded. A survey that was interrupted is not run
  again. See [Re-acquire a survey](#re-acquire-an-interrupted-survey).

If a subsystem has `resume_lag_s` in its config, `resume()` waits that long with the clock
frozen, so that the flow can settle.

!!! warning "The pause note about the pump can be wrong"
    The log can say that the pump was not running and will stay off, and `resume()` then
    starts it ([#124](https://github.com/ericbarefoot/laguna/issues/124)). Expect the
    pump to start whenever you resume.

## After an e-stop

1. Make the rig safe, and remove the cause. Release the physical e-stop if it was used,
   and delete any `ESTOP` file.
2. Rearm. The lab goes to `PAUSED` and the gantry goes into safe mode.

    ```python
    lab.rearm()   # False means that something is still asserting a halt
    ```

3. Check the gantry's position. If you doubt it, clear the whole path and home
   again before anything else moves. Z goes **down** first.

    ```python
    lab.gantry.get_position()
    ```

4. Re-enable motion, if the rest of the run needs it. This energises the motors and
   releases the Y and Z brakes. From here **the gantry can move although the lab is
   still paused**.

    ```python
    ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

    if ALLOW_MOTION:
        lab.gantry.set_safe_mode(False)
    ```

5. Resume.

    ```python
    lab.resume()
    ```

Step 4 is separate on purpose: neither `rearm()` nor `resume()` turns motion back on. Do
it before `resume()`, or scheduled scans that come due are refused.

**The pump stays off and the valves stay closed** after you resume from an e-stop, until
the next flow row in the schedule. To restore the flow sooner, set it yourself. See
[Flow, weir and gauge](flow-and-level.md#set-the-flow-by-hand).

!!! note "This works only in the same Python process"
    `run_blocking()` exits and disconnects after an e-stop, so a script cannot be
    recovered this way. Use `lab.start()` in a notebook if you need this.

## After stopping only the gantry

`lab.gantry.stop()` leaves the lab `RUNNING`, but the gantry refuses to move. If you call
`lab.resume()`, the lab pauses and reports that the gantry did not resume. Clear it with:

```python
lab.rearm()

ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

if ALLOW_MOTION:
    lab.gantry.set_safe_mode(False)
```

## Re-acquire an interrupted survey

Each scheduled survey keeps a checkpoint that lists its finished passes. Use it to run
only the missing ones. You can do this while the lab is `PAUSED`.

```python
from laguna import CheckpointStore
from laguna.survey import SurveyRunner
from laguna.survey_config import build_survey

path = "runs/<run_id>/surveys/bed_0001.checkpoint.json"   # survey name and firing number

survey, options = build_survey("bed", lab.config.get("surveys")["bed"], lab)
runner = SurveyRunner(
    lab, survey, checkpoint=CheckpointStore(path, resume=True), **options
)
print([p.label for p in runner.pending()])

ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

if ALLOW_MOTION:
    runner.run()
```

- The checkpoint of an interrupted survey is not listed in `run.json`. Look in the
  `surveys/` folder. The number counts how many times the survey has fired.
- **Keep `resume=True`.** Without it, the old checkpoint is renamed to `.bak` and every
  pass runs again.
- If the survey's geometry has changed, it raises `SurveyCheckpointMismatch` and deletes
  nothing.
- After an e-stop or an ended run, first call `lab.rearm()` and turn safe mode off.

Scans are saved only if `gocator.scan.formats` is set. See
[Scanning](scanning.md#scans-are-not-saved-unless-you-ask).

## After the process died

laguna cannot resume a whole run in a new process
([#106](https://github.com/ericbarefoot/laguna/issues/106)).

1. Go to the rig. Assume that the pump, weir and gantry kept doing whatever they were
   doing.
2. Stop the pump and close the valves at the hardware, or connect again and call
   `lab.flow.stop()`.
3. Keep the old `runs/<run_id>/` folder. Everything saved before the crash is there, and
   the event log is still valid.
4. Start a new run with a schedule cut down to the time that is left.

If the controller also lost power, its position is unreliable. Clear the whole
path, then home the gantry. Z goes **down** first. If you
set `gantry.position_checkpoint_file`, `lab.gantry.restore_last_position()` can write the
last known position back. It is wrong if the gantry moved while it was off, or if someone
[rehearsed with the same config](gantry.md#position-after-a-restart) since. **Rig
check:** it has not been proven through a power cycle
([#27](https://github.com/ericbarefoot/laguna/issues/27)).
