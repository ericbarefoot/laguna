"""``resume()`` straight after a halt must restart the schedule.

The stopped scheduler loop takes up to one poll to exit. ``resume()`` used to
see it as still running, start no new one, and report RUNNING while nothing
was collected.
"""

import time

from laguna import FlumeLab
from laguna.safety import SafetyState


def _wait(pred, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def _running_lab():
    """A started lab with a slow scheduler poll, so the exit window is wide."""
    lab = FlumeLab()
    lab.scheduler._POLL = 0.3
    fired = []
    lab.scheduler.repeat(every=0.05, action=lambda: fired.append(1), subsystem="test", name="tick")
    thread = lab.start(60)
    assert _wait(lambda: fired), "the schedule never fired"
    return lab, fired, thread


def _assert_collecting(lab, fired, old_thread):
    old_thread.join(timeout=2)
    assert lab.safety_state is SafetyState.RUNNING
    assert lab.scheduler.is_running and not lab.clock.is_paused
    before = len(fired)
    assert _wait(lambda: len(fired) > before), "scheduled actions never restarted"
    lab.pause()


def test_resume_immediately_after_pause_restarts_the_schedule():
    lab, fired, old = _running_lab()

    lab.pause(reason="test")
    assert lab.resume() is not None

    _assert_collecting(lab, fired, old)


def test_resume_immediately_after_estop_and_rearm_restarts_the_schedule():
    lab, fired, old = _running_lab()

    lab.estop(reason="test")
    assert lab.rearm() is True
    assert lab.resume() is not None

    _assert_collecting(lab, fired, old)


def test_resume_stays_paused_if_the_old_loop_will_not_exit(monkeypatch):
    lab, _, old = _running_lab()
    lab.pause(reason="test")
    monkeypatch.setattr(lab.scheduler, "wait_stopped", lambda: False)

    assert lab.resume() is None

    assert lab.safety_state is SafetyState.PAUSED and lab.clock.is_paused
    old.join(timeout=2)
