"""Frame file naming shared by every camera subsystem.

One convention, so a DSLR frame and a Pi frame from the same trigger can be
paired by name::

    <camera>_t<runtime>_<UTC wall time>.<ext>
    Nakdong_t0000012.5_20261129T062813.368Z.cr2
    antares.laguna_t0000012.5_20261129T062813.368Z.jpg

* ``t<runtime>`` is experiment runtime in seconds (zero-padded, one decimal).
  It ties the file to the event log and the schedule, and survives pauses that
  make wall time and runtime drift apart.
* The wall time is **UTC**, to the millisecond, with a trailing ``Z``. It keeps
  names unique across runs and readable without the log, and it means files
  from machines in different timezones sort and compare directly. Local time
  was used for DSLR names before, which was ambiguous across a DST change and
  disagreed with the Pi agent's logs.
"""

import re
import time
from datetime import datetime, timezone
from typing import Optional

_UNSAFE = re.compile(r"[^A-Za-z0-9._-]")


def frame_stamp(runtime_s: Optional[float], wall_time: Optional[float] = None) -> str:
    """Filename stamp: experiment runtime plus UTC wall time to the millisecond.

    Args:
        runtime_s: Experiment runtime of this trigger, or None if there is no
            experiment clock (then only the wall time is used).
        wall_time: Unix time to stamp (default: now). Pass the *scheduled*
            capture instant so every camera in one trigger agrees to the
            millisecond, regardless of when each one actually fired.

    Returns:
        ``t<runtime>_<YYYYMMDDTHHMMSS.mmm>Z``, or just the wall part when
        ``runtime_s`` is None.
    """
    when = datetime.fromtimestamp(time.time() if wall_time is None else wall_time, tz=timezone.utc)
    wall = when.strftime("%Y%m%dT%H%M%S.%f")[:-3] + "Z"
    if runtime_s is None:
        return wall
    return f"t{runtime_s:09.1f}_{wall}"


def safe_name(name: str) -> str:
    """Make a camera name or hostname safe as a directory and file-name part.

    Dots and dashes are kept, so ``antares.laguna`` and ``192.168.1.5`` pass
    through unchanged. Anything else, path separators included, becomes ``_``.
    """
    cleaned = _UNSAFE.sub("_", name).strip(".")
    return cleaned or "camera"
