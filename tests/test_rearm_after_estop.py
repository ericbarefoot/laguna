"""What ``lab.rearm()`` leaves behind after an estop, with and without a spin-up lag.

These are *characterisation* tests: they pin today's behaviour so a change to
it is deliberate. Today ``rearm()`` returns the rig to RUNNING but leaves the
clock frozen and the scheduler stopped, so nothing collects data until
``lab.resume()``. The tests marked ``# OPEN`` assert that state; if
``rearm()`` is changed to land in PAUSED (or to restart the schedule), update
those assertions and the docstring of ``FlumeLab.rearm()`` together.
"""

import threading
import time

import pytest

from laguna import FlumeLab
from laguna.safety import SafetyState


class Pump:
    """Stand-in for a lagged subsystem; records the verbs it receives."""

    subsystem_name = "flow"

    def __init__(self, lag):
        self.resume_lag_s = lag
        self.verbs = []

    def pause(self):
        self.verbs.append("pause")

    def resume(self):
        self.verbs.append("resume")

    def stop(self):
        self.verbs.append("stop")

    def estop(self):
        self.verbs.append("estop")

    def connect(self):
        return True

    def disconnect(self):
        pass

    def get_status(self):
        return {"is_connected": True}


def _lab(lag):
    lab = FlumeLab()
    pump = Pump(lag)
    lab.add(pump)
    return lab, pump


def _wait(pred, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def _assert_rearmed_but_idle(lab):
    """The state this module pins (OPEN: arguably should read PAUSED)."""
    assert lab.safety_state is SafetyState.RUNNING
    assert lab.clock.is_paused, "clock must stay frozen until resume()"
    assert not lab.scheduler.is_running, "nothing is collecting data"


def _assert_resume_recovers(lab, pump):
    pump.resume_lag_s = 0.05
    thread = lab.resume()
    assert thread is not None and lab.scheduler.is_running
    assert not lab.clock.is_paused and lab.safety_state is SafetyState.RUNNING
    lab.pause()
    thread.join(timeout=2)


def test_estop_then_rearm_without_any_lag():
    lab, pump = _lab(lag=0)
    thread = lab.start(60)
    lab.estop(reason="test")
    thread.join(timeout=2)
    assert lab.safety_state is SafetyState.ESTOPPED

    assert lab.rearm() is True

    _assert_rearmed_but_idle(lab)  # OPEN: not specific to the lag
    _assert_resume_recovers(lab, pump)


def test_estop_during_a_resume_lag_then_rearm():
    lab, pump = _lab(lag=5)
    lab.start(60)
    lab.pause(reason="setup")
    out = {}
    t = threading.Thread(target=lambda: out.setdefault("r", lab.resume()), daemon=True)
    t.start()
    assert _wait(lambda: pump.verbs.count("resume") == 1), "lagged resume never started"
    frozen_at = lab.clock.elapsed()

    lab.estop(reason="test")
    t.join(timeout=2)

    assert not t.is_alive() and out["r"] is None
    assert pump.verbs[-1] == "estop", "the pump must be left estopped"
    assert lab.clock.elapsed() == pytest.approx(frozen_at, abs=0.05)

    assert lab.rearm() is True

    _assert_rearmed_but_idle(lab)  # OPEN
    _assert_resume_recovers(lab, pump)


def test_estop_during_the_start_lag_then_rearm():
    lab, pump = _lab(lag=5)
    in_wait = threading.Event()
    lab.scheduler.at(0.0, in_wait.set, subsystem="flow", name="set")
    thread = lab.start(60)
    assert in_wait.wait(2), "the pre-roll never ran"

    lab.estop(reason="test")
    thread.join(timeout=2)

    assert not thread.is_alive()
    assert pump.verbs[-1] == "estop"
    assert lab.clock.elapsed() < 0.05, "runtime must still be at 0"

    assert lab.rearm() is True

    _assert_rearmed_but_idle(lab)  # OPEN
    _assert_resume_recovers(lab, pump)


def test_rearm_is_refused_while_a_trigger_is_asserted():
    lab, pump = _lab(lag=0)
    lab.start(60)
    lab.estop(reason="test")
    lab.safety_monitor.tripped_by = lambda tier=None: "ESTOP"

    assert lab.rearm() is False

    assert lab.safety_state is SafetyState.ESTOPPED
    assert lab.clock.is_paused


def test_rearm_does_not_resume_the_lagged_subsystem():
    """The pump must not restart as a side effect of clearing the fault."""
    lab, pump = _lab(lag=5)
    thread = lab.start(60)
    lab.estop(reason="test")
    # The aborted spin-up re-sends estop from its own thread; let it settle.
    thread.join(timeout=2)
    assert not thread.is_alive()
    before = list(pump.verbs)

    lab.rearm()

    assert pump.verbs == before
    assert "resume" not in pump.verbs
