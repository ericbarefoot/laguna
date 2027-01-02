"""File names shared by all cameras.

Names follow `<camera>_t<runtime>_<UTC time>.<ext>`, for example
`antares.laguna_t0000012.5_20261129T062813.368Z.jpg`. The runtime ties a frame
to the event log and to the other cameras' frames from the same trigger.
"""

import re
import time
from datetime import datetime, timezone
from typing import Optional

_UNSAFE = re.compile(r"[^A-Za-z0-9._-]")


def frame_stamp(runtime_s: Optional[float], wall_time: Optional[float] = None) -> str:
    """Build the time part of a file name.

    Args:
        runtime_s: Experiment time in seconds, or None to leave it out.
        wall_time: Unix time. Pass the planned capture time so that all cameras of
            one trigger get the same stamp. Defaults to now.

    Returns:
        Text such as `t0000012.5_20261129T062813.368Z`.
    """
    when = datetime.fromtimestamp(time.time() if wall_time is None else wall_time, tz=timezone.utc)
    wall = when.strftime("%Y%m%dT%H%M%S.%f")[:-3] + "Z"
    if runtime_s is None:
        return wall
    return f"t{runtime_s:09.1f}_{wall}"


def safe_name(name: str) -> str:
    """Make a camera name safe to use in a path.

    Args:
        name: Camera name or hostname.

    Returns:
        The name with unsafe characters replaced by `_`. `camera` if nothing is
        left.
    """
    cleaned = _UNSAFE.sub("_", name).strip(".")
    return cleaned or "camera"
