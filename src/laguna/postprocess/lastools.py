"""Run the LAStools programs."""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path
from typing import TextIO


class LastoolsError(RuntimeError):
    """A LAStools program is missing, failed, or gave output that cannot be trusted."""


def lastools_bin() -> Path:
    """Find the folder of the LAStools programs.

    Returns:
        `$LASTOOLS_BIN` if set, else the folder of `las2las64` on the path, else
        `~/lastools/bin`. The folder may not exist.
    """
    if env := os.environ.get("LASTOOLS_BIN"):
        return Path(env)
    if found := shutil.which("las2las64"):
        return Path(found).parent
    return Path.home() / "lastools" / "bin"


def run_tool(tool: str, *args: object, log: TextIO | None = None) -> None:
    """Run one LAStools program.

    Without a licence, a program may drop points and still report success. Its
    licence warning is therefore treated as a failure.

    Args:
        tool: Program name without `64`, such as `las2las`.
        *args: Its arguments.
        log: Open file that gets the command and its output.

    Raises:
        LastoolsError: If the program is missing, fails, or warns about its
            licence.
    """
    exe = lastools_bin() / f"{tool}64"
    if not exe.exists():
        raise LastoolsError(f"{exe} not found; set LASTOOLS_BIN")
    cmd = [str(exe), *map(str, args)]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    output = proc.stdout + proc.stderr
    if log is not None:
        log.write(f"$ {' '.join(cmd)}\n{output}\n")
    if proc.returncode != 0 or "license failure" in output or "ERROR:" in output:
        raise LastoolsError(f"{tool} failed:\n{output.strip()}")
    # Unlicensed tools can keep only part of a big cloud, warn, and exit 0.
    # A DEM built from a truncated cloud looks fine, so treat it as a failure.
    for line in output.splitlines():
        if "WARNING" in line and "licen" in line.lower():
            raise LastoolsError(f"{tool} reported a license warning (output may be truncated):\n{line.strip()}")
