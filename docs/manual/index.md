# Manual

This manual explains what laguna does to the apparatus and what it leaves to you. It is
written for people who run flume experiments from scripts and notebooks.

!!! danger "Read before commanding motion"
    Read [Safety](safety.md) first, and keep the
    [safety cheatsheet](../cheatsheets/safety-and-operations.md) at the rig.

| Page | What it answers |
|---|---|
| [Safety](safety.md) | What each stop command does, what it leaves on, and which moves are not checked. |
| [Operations](operations.md) | How to start, watch and shut down a session. |
| [Recovery](recovery.md) | How to get going again after a pause, a stop, an e-stop or a crash. |
| [Gantry](gantry.md) | Moves, homing, limits, fences and the pendant. |
| [Flow, weir and gauge](flow-and-level.md) | Pump, valves, tailwater and water level, with the open pump bugs. |
| [Scanning](scanning.md) | Gocator scans, surveys and rangefinders. |
| [Cameras](cameras.md) | Pi cameras and Canon DSLRs. |
| [Configuration](configuration.md) | The YAML file, section by section. |
| [Schedules](schedules.md) | When scheduled actions fire, and which failures stop a run. |
| [Data and logs](data.md) | Which files a run writes and how to read them back. |
| [Rig checks](rig-checks.md) | What nobody has confirmed on the real hardware for this manual. |

## How far to trust this manual

These pages were written from the code, its tests and the open issues. Stop, recovery,
schedule and survey behaviour was also run in laguna's simulation, which uses the real
safety code and a fake wire. Nothing here was checked on the rig.

Where the hardware has the last word, the text has a **Rig check** note, and
[Rig checks](rig-checks.md) collects them in one list.
