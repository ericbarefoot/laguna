# API reference

These pages are generated from the docstrings in `src/laguna/`. To correct one, edit the
docstring.

| Page | Covers |
|---|---|
| [Lab and config](core.md) | The `FlumeLab` orchestrator, config loading, subsystem registry and logging. |
| [Safety](safety.md) | What pause, resume, stop and estop mean on every subsystem. |
| [Experiment runner](experiment.md) | Set up and run an experiment from a config file. |
| [Simulation](simulation.md) | Rehearse an experiment with no hardware attached. |
| [Timing](timing.md) | Clock, scheduler, checkpoints and event log. |
| [Schedule](schedule.md) | Load and interpolate experiment schedules. |
| [Gantry](gantry.md) | Gantry control, motion safety and the Raspberry Pi bridge. |
| [Wireless pendant](joystick.md) | Step jog and safety buttons on the handheld pendant. |
| [Surveys](survey.md) | Plan multi-pass coverage of an area or a line. |
| [Laser scanner](scanner.md) | Gocator scans, settings, mounting and point clouds. |
| [Rangefinders](rangefinder.md) | OD2000 and WTT12L distance sensors. |
| [Cameras](camera.md) | DSLR, Raspberry Pi and local cameras. |
| [Weir](weir.md) | Tailgate elevation. |
| [Gauge](gauge.md) | Water level. |
| [Flow](flow.md) | Pump and valves. |
| [MQTT](mqtt.md) | Messaging shared by the weir, gauge and flow subsystems. |
| [Frames and alignment](frames.md) | Put every instrument's data in one coordinate system. |
| [Post-processing](postprocess.md) | Turn saved scans into elevation models. |
| [Plotting](viz.md) | Quick-look plots of scans, profiles and planned moves. |
| [Data and storage](data.md) | Data export and remote storage. |
