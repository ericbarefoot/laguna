"""Let subsystems record their own actions in the experiment's event log.

There are two independent levels. `log_level` sets what the subsystem prints
to the operational log. `event_log_verbosity` sets what it writes to the
permanent event log.

Log actions that change the experiment, not routine readings.
"""

import logging
from typing import Any, Optional

_LEVEL_VALUES = {"DEBUG": 10, "INFO": 20, "WARNING": 30, "ERROR": 40, "CRITICAL": 50}

#: Set by FlumeLab(debug=True) — see set_global_debug(). When true,
#: attach_event_log() leaves each subsystem's terminal logger alone rather
#: than applying its own configured log_level, so it inherits DEBUG from
#: the "laguna" root logger FlumeLab sets instead of being pinned quieter.
_GLOBAL_DEBUG = False


def set_global_debug(enabled: bool) -> None:
    """Turn lab-wide debug logging on or off.

    While it is on, `attach_event_log()` does not apply each subsystem's own
    `log_level`. Set it before subsystems are attached. It does not undo levels
    that have been applied.

    Args:
        enabled: True to ignore the per-subsystem levels.
    """
    global _GLOBAL_DEBUG
    _GLOBAL_DEBUG = enabled


class SubsystemLogging:
    """Mixin that gives a subsystem `log_event()`.

    `FlumeLab.add()` calls `attach_event_log()` on any subsystem that has it. The
    subclass must define `subsystem_name`, and sets the two levels from its
    config section.

    Attributes:
        log_level: Level of the operational log, such as `"INFO"`.
        event_log_verbosity: Least severe level written to the event log.
    """

    log_level: str = "INFO"
    event_log_verbosity: str = "INFO"

    _event_log: Optional[Any] = None
    _clock: Optional[Any] = None

    def attach_event_log(self, event_log: Any, clock: Any) -> None:
        """Connect this subsystem to the run's event log and clock.

        Also applies `log_level` to the logger of the module that defines the class,
        unless global debug is on. Every class in that module shares the logger.

        Args:
            event_log: The run's `EventLog`.
            clock: The run's `ExperimentClock`.
        """
        self._event_log = event_log
        self._clock = clock
        if not _GLOBAL_DEBUG:
            logging.getLogger(type(self).__module__).setLevel(
                _LEVEL_VALUES.get(self.log_level, logging.INFO)
            )

    def log_event(self, action: str, level: str = "INFO", result: str = "ok", **fields: Any) -> None:
        """Write one action to the event log.

        Does nothing if no event log is attached, or if `level` is below
        `event_log_verbosity`.

        Args:
            action: Event type to record, such as `"go_to_elevation"`.
            level: Severity of the event.
            result: Outcome to record.
            **fields: Details, written to the notes column as `key=value` pairs.
        """
        if self._event_log is None or self._clock is None:
            return
        if _LEVEL_VALUES.get(level, 20) < _LEVEL_VALUES.get(self.event_log_verbosity, 20):
            return
        notes = " ".join(f"{k}={v}" for k, v in fields.items())
        self._event_log.log(self._clock.elapsed(), self.subsystem_name, action, result, notes)
