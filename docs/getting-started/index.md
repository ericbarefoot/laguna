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
