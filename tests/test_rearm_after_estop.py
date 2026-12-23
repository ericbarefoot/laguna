"""What ``lab.rearm()`` leaves behind after an estop, with and without a spin-up lag.

``rearm()`` clears the estop and lands in PAUSED: the clock stays frozen and
the scheduler stopped, so the rig does not claim to be RUNNING while it
collects nothing. ``lab.resume()`` is the one way forward, and runs any
``resume_lag_s`` spin-up first.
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
    """Cleared, but honestly idle: PAUSED, clock frozen, nothing scheduled."""
    assert lab.safety_state is SafetyState.PAUSED
    assert "PAUSED" in lab._scheduler_gate(), "scheduled actions must stay refused until resume()"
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

    _assert_rearmed_but_idle(lab)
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

    _assert_rearmed_but_idle(lab)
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

    _assert_rearmed_but_idle(lab)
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


def test_resume_after_rearm_runs_the_spin_up_lag_before_the_clock():
    lab, pump = _lab(lag=0.3)
    thread = lab.start(60)
    lab.estop(reason="test")
    thread.join(timeout=2)
    assert lab.rearm() is True
    frozen_at = lab.clock.elapsed()

    t0 = time.monotonic()
    resumed = lab.resume()

    assert time.monotonic() - t0 >= 0.3, "resume() skipped the lag"
    assert lab.clock.elapsed() - frozen_at < 0.2, "the lag was counted as experiment time"
    assert resumed is not None
    lab.pause()
    resumed.join(timeout=2)


def test_rearm_on_a_running_rig_changes_nothing():
    """Re-running a rearm() cell must not stop data collection."""
    lab, pump = _lab(lag=0)
    fired = []
    lab.scheduler.repeat(every=0.05, action=lambda: fired.append(1), subsystem="flow", name="tick")
    thread = lab.start(60)
    assert _wait(lambda: fired), "the schedule never fired"

    assert lab.rearm() is True

    assert lab.safety_state is SafetyState.RUNNING
    assert not lab.clock.is_paused and lab.scheduler.is_running
    before = len(fired)
    assert _wait(lambda: len(fired) > before), "scheduled actions stopped after rearm()"
    assert pump.verbs == []
    lab.pause()
    thread.join(timeout=2)


def test_rearm_on_a_paused_rig_changes_nothing():
    lab, pump = _lab(lag=0)
    thread = lab.start(60)
    lab.pause(reason="test")
    thread.join(timeout=2)
    before = list(pump.verbs)

    assert lab.rearm() is True

    _assert_rearmed_but_idle(lab)
    assert pump.verbs == before


def test_a_second_rearm_after_resume_changes_nothing():
    lab, pump = _lab(lag=0)
    first = lab.start(60)
    lab.estop(reason="test")
    first.join(timeout=2)
    assert lab.rearm() is True
    assert lab.rearm() is True
    thread = lab.resume()

    assert lab.rearm() is True

    assert lab.safety_state is SafetyState.RUNNING
    assert lab.scheduler.is_running and not lab.clock.is_paused
    lab.pause()
    thread.join(timeout=2)


@pytest.mark.parametrize("latch", ["stop", "estop"])
def test_rearm_clears_a_gantry_only_latch_without_pausing_the_rig(latch):
    """``lab.gantry.estop()`` halts the gantry while the lab still reads RUNNING."""

    class Gantry:
        subsystem_name = "gantry"
        halted = latch

        def rearm(self):
            self.halted = None
            return True

    lab, _ = _lab(lag=0)
    gantry = Gantry()
    lab.add(gantry)

    assert lab.rearm() is True

    assert gantry.halted is None
    assert lab.safety_state is SafetyState.RUNNING
