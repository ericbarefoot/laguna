# spike/ — TEMPORARY, DELETE BEFORE MERGE

Throwaway rig-check scripts, tracked only so they can be pulled onto the lab
machine from a cloud session. They are not part of the package, are not
tested, and must not land on `develop`.

Before merging the branch that contains this folder: `git rm -r spike/`.

- `rearm_after_lagged_estop_rig_check.py` — runs the real pump: estop during a
  resume lag, `rearm()`, `resume()`. Rehearsal (no pump) by default; `--rig`
  runs the pump. See its docstring.
