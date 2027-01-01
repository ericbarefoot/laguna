# Add a subsystem

!!! note "Placeholder"
    The full guide has not been written yet. This page lists the contract that every
    subsystem follows.

A subsystem is a class that:

- sets `subsystem_name`, which becomes its attribute on the lab (`lab.<subsystem_name>`)
- takes its own config section as a dict in `__init__`
- has a `from_config(cls, config)` classmethod that takes the whole `Config`
- implements `connect()`, `disconnect()`, `get_status()` and `stop()`

To make `lab.add("<name>")` and `lab.add_all()` build it, add the class to
`SUBSYSTEM_REGISTRY` in `src/laguna/registry.py`.

To make it work with `simulate=True`, give it a simulated path and add its section to
`_SIMULATED_SECTIONS` in `src/laguna/simulation.py`. Until it has one, list the section in
`_NO_SIMULATED_BACKEND`, so a rehearsal drops it and never connects to real hardware.

`src/laguna/safety.py` defines what `pause()`, `resume()`, `stop()` and `estop()` must do.
