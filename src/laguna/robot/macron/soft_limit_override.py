"""Temporarily widens the controller's soft travel limits (NLT/PLT), and puts them back.

The danger is not the widening but forgetting it: the limits live in the
controller, so a crash with the override on leaves the gantry unprotected for
whoever connects next. The real values are therefore written to a file before
anything is changed, and that file is deleted only once every limit has been
restored *and read back*. If the file exists, limits are not to be trusted.

Values are saved in raw controller units, not mm, so a changed
``coordinate_offset`` or scale in config cannot shift them on restore.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
from pathlib import Path
from typing import Dict, Optional, Tuple

from .commands import Axis, MMCCommands
from .connection import SnapMotionError

logger = logging.getLogger(__name__)

#: Stands in for "infinite": 100 m, far past any axis, yet small enough not to
#: look like an uninitialised register (see GARBAGE_LIMIT_THRESHOLD).
WIDE_LIMIT_MM = 1e5


class SoftLimitOverride:
    """Saves, widens and restores the soft limits of the linear axes.

    Theta is left alone: it has no position limits and reading them times out.
    """

    def __init__(
        self, cmd: MMCCommands, axes: Tuple[Axis, ...], backup_file: Optional[str]
    ) -> None:
        """Set up without touching the controller.

        Args:
            cmd: Command wrapper for the controller.
            axes: Configured axes; the rotary one is skipped.
            backup_file: Where the real limits are kept while widened. None
                disables the override.

        Raises:
            ValueError: ``backup_file`` is a relative path. After a crash, a
                session started from another folder would not find it, and the
                limits would stay off with nothing to say so.
        """
        path = Path(backup_file).expanduser() if backup_file else None
        if path is not None and not path.is_absolute():
            raise ValueError(f"gantry.soft_limit_backup_file must be an absolute path, got {backup_file!r}")
        self._cmd = cmd
        self._axes = {axis.name: axis for axis in axes if cmd._is_linear(axis)}
        self._path = path.resolve() if path is not None else None
        self._lock = threading.RLock()

    @property
    def active(self) -> bool:
        """True while limits are widened, or were left so by an earlier process."""
        return self._path is not None and self._path.exists()

    def activate(self) -> None:
        """Save every limit, then widen them all. A no-op if already active.

        Raises:
            SnapMotionError: No backup file is configured, or the controller
                refused a command. Whatever had been widened is put back.
                Also if a limit is already wide: saving that as the real
                value would lose the real one for good.
            OSError: The backup could not be written; nothing was changed.
        """
        if self._path is None:
            raise SnapMotionError(
                0, "soft limits not overridden: gantry.soft_limit_backup_file is not configured"
            )
        with self._lock:
            if self.active:
                return
            saved = {}
            for name, axis in self._axes.items():
                limits = self._cmd.get_negative_limit(axis), self._cmd.get_positive_limit(axis)
                # Half, because a changed coordinate_offset shifts what reads back.
                if max(abs(limit) for limit in limits) >= WIDE_LIMIT_MM / 2:
                    raise SnapMotionError(
                        0,
                        f"soft limits not overridden: {name}'s are already wide ({limits[0]:g} to "
                        f"{limits[1]:g} mm), left so by a process with another backup file. "
                        "Set the real NLT/PLT first",
                    )
                saved[name] = tuple(self._cmd._pos_to_raw(axis, limit) for limit in limits)
            self._save(saved)
            logger.warning("SOFT LIMITS OFF for %s (were, raw units: %s)", list(saved), saved)
            try:
                for axis in self._axes.values():
                    self._write(
                        axis,
                        self._cmd._pos_to_raw(axis, -WIDE_LIMIT_MM),
                        self._cmd._pos_to_raw(axis, WIDE_LIMIT_MM),
                    )
            except Exception:
                self.restore()
                raise

    def restore(self) -> bool:
        """Put the saved limits back and confirm them. Never raises.

        Returns:
            True if the limits are the real ones. False leaves the backup file
            in place, so the next attempt can finish the job.
        """
        with self._lock:
            if not self.active:
                return True
            try:
                saved = self._load()
            except Exception as exc:
                logger.critical(
                    "SOFT LIMITS ARE NOT TRUSTED: backup %s is unreadable (%s). Set NLT/PLT by "
                    "hand, then delete the file.", self._path, exc,
                )
                return False
            failed = []
            for name, (negative, positive) in saved.items():
                try:
                    self._write(self._axes[name], negative, positive)
                except Exception as exc:
                    failed.append(f"{name}: {exc!r}")
            if failed:
                logger.critical(
                    "SOFT LIMITS NOT RESTORED (%s). Real values are kept in %s.",
                    "; ".join(failed), self._path,
                )
                return False
            try:
                self._path.unlink()
            except OSError as exc:
                logger.critical("Soft limits restored, but %s cannot be deleted: %s", self._path, exc)
                return False
            logger.warning("Soft limits restored and confirmed (raw units): %s", saved)
            return True

    def _write(self, axis: Axis, negative_raw: float, positive_raw: float) -> None:
        """Set both limits of one axis and read them back."""
        cmd = self._cmd
        for value, setter, getter, label in (
            (negative_raw, cmd.set_negative_limit, cmd.get_negative_limit, "NLT"),
            (positive_raw, cmd.set_positive_limit, cmd.get_positive_limit, "PLT"),
        ):
            setter(axis, cmd._pos_to_mm(axis, value))
            actual = cmd._pos_to_raw(axis, getter(axis))
            # Commands carry six significant figures.
            if not math.isclose(actual, value, rel_tol=1e-5, abs_tol=1e-3):
                raise SnapMotionError(0, f"{label} reads back {actual:g}, expected {value:g}")

    def _save(self, saved: Dict[str, Tuple[float, float]]) -> None:
        assert self._path is not None
        self._path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self._path.with_name(self._path.name + ".tmp")
        with open(tmp, "w") as handle:
            json.dump({"raw_limits": saved}, handle, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, self._path)

    def _load(self) -> Dict[str, Tuple[float, float]]:
        assert self._path is not None
        limits = json.loads(self._path.read_text())["raw_limits"]
        return {name: (float(neg), float(pos)) for name, (neg, pos) in limits.items()}


__all__ = ["SoftLimitOverride", "WIDE_LIMIT_MM"]
