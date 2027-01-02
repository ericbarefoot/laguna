# Tutorials

Each tutorial teaches one skill and takes 10 to 20 minutes. Do the [quick start](../getting-started/quickstart.md) first, then take these in order or pick the one you need.

| Tutorial | You will learn to |
|---|---|
| [1. Follow a schedule](01-follow-a-schedule.md) | Drive the weir, pump and valves from a table |
| [2. Pause, stop and recover](02-pause-stop-and-recover.md) | Halt a run in four ways and bring it back |
| [3. Move the gantry](03-move-the-gantry.md) | Make checked moves and keep out of obstacles |
| [4. Scan a surface](04-scan-a-surface.md) | Plan, run, resume and plot a laser survey |
| [5. Schedule your own action](05-schedule-your-own-action.md) | Put your own measurement on the clock |
| [6. From rehearsal to the rig](06-from-rehearsal-to-rig.md) | Take a rehearsed experiment to real hardware |

**Tutorials 1 to 5 run entirely in rehearsal.** Every lab in them is created with `simulate=True`, so you can do them anywhere. [When a rehearsal is worth it](../getting-started/index.md#when-a-rehearsal-is-worth-it) explains what that can and cannot tell you. Tutorial 6 is the only one that reaches the rig, and it says so before each step that can move something or change the water.

For each tutorial, work in an empty folder, save the files it shows under the names it gives, and enter the Python blocks in order in one `python` session.

## Afterwards

The [full-experiment notebook](https://github.com/ericbarefoot/laguna/blob/develop/examples/tutorial_full_experiment.ipynb) puts every instrument into one coordinated experiment. It also starts in rehearsal. Open it from a clone with Jupyter.

!!! danger "Read an example's switches before you run it"
    Examples 11, 12 and 13 act on real hardware as soon as they run: they move the weir, cycle the valves and run the pump. Their opening text says otherwise. The example 15 notebook enables gantry motion if you run all its cells. Examples 02, 03 and 04 are out of date and stop with an error. See [issue #152](https://github.com/ericbarefoot/laguna/issues/152).
