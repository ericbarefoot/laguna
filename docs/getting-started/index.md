# Getting started

These two pages take you from a fresh clone to a rehearsed experiment. You need a computer with Python 3.14. You do not need the flume.

1. [Installation](installation.md): install Laguna and check that it works.
2. [Quick start](quickstart.md): rehearse a short experiment, stop it, and read what it recorded.

Then work through the [tutorials](../tutorials/index.md).

## Two switches to know first

**`simulate=True` decides whether Laguna talks to hardware.** You pass it when you create the lab. With it, commands succeed and are logged, and nothing is sent to a device. Without it, commands go to the rig.

**`safe_mode` decides whether the gantry may move.** It is on by default, and you turn it off with a separate, deliberate call. It covers the gantry only.

!!! danger "The weir, pump and valves have no safe mode"
    When `simulate` is off, `lab.weir.go_to_elevation(...)`, `lab.weir.home()`, `lab.flow.start()` and setting `lab.flow.qin` act immediately. The only thing between you and the hardware is the line of code.

In rehearsal, `safe_mode` is switched off for you, because the only gantry that can move is a pretend one.

## When a rehearsal is worth it

"Rehearsal" and "simulation" mean the same thing in these pages: running your script with `simulate=True`. It does not model water, sediment or your flume. It runs your real script, schedule and clock, with pretend devices on the other end.

| You want to | Rehearse? |
|---|---|
| Learn Laguna, or write a script away from the lab | **Yes.** It needs no hardware |
| Check a new or edited config or schedule before the water is on | **Yes.** It finds flows your calibration cannot reach, and actions that overrun or clash. It does **not** find most misspelt config keys: [they are ignored](../manual/configuration.md#how-the-file-is-read) |
| Practise pausing, stopping and recovering | **Yes.** The controls behave as they do on the rig |
| Repeat an experiment whose files have not changed | **No.** It would tell you nothing new |
| Learn whether a move is reachable, a sensor is aimed correctly, or a valve works | **No.** Only a careful test on the rig can, as in [tutorial 6](../tutorials/06-from-rehearsal-to-rig.md) |
| Predict water levels, flow or bed shape | **No.** Sensor readings are `nan`, and scans are made up |
