"""Control software for robotic systems in hydraulic flume experiments.

`FlumeLab` is the entry point. It coordinates the hardware subsystems and
gives them one clock, one scheduler and one event log.

Example:
    >>> from laguna import FlumeLab
    >>> lab = FlumeLab("config/my_experiment.yaml", simulate=True)
    >>> lab.add_all()
    >>> lab.connect_all()
    >>> lab.disconnect_all()
"""

from importlib.metadata import version as _version

__version__ = _version("laguna")
__author__ = "Lab Team"

from .core import FlumeLab
from .timing import CheckpointStore, EventLog, ExperimentClock, Scheduler

__all__ = [
    "FlumeLab",
    "ExperimentClock",
    "Scheduler",
    "CheckpointStore",
    "EventLog",
]
