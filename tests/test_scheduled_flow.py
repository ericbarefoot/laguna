"""The scheduled flow action built by ``setup_run()``, fired against a rehearsal lab.

These cover what a ``use_schedule`` flow row sends to the pump and valves,
including when a pause or stop lands while the row is still being applied.
"""

import threading

import pytest
import yaml

from laguna.experiment.runner import setup_run

SCHEDULE = "time_s,pump_flow_lpm,qin_open,qaux_open\n0,3.0,1,0\n10,0.0,0,0\n20,5.0,1,1\n"

# Fitted curve with a positive intercept: no frequency in range gives 0 L/min.
CALIBRATION = (
    "# laguna pump calibration\ndevice,test\ncoeffs,\"[0.001, 0.1, 0.5]\"\n"
    "hz_max,60.0\nr_squared,1.0\n\nfreq_hz,discharge_lpm\n10.0,1.6\n60.0,10.1\n"
)


@pytest.fixture
def rig(tmp_path):
    """A rehearsal lab with a scheduled flow section, recording every command."""
    (tmp_path / "cal.csv").write_text(CALIBRATION)
    (tmp_path / "schedule.csv").write_text(SCHEDULE)
    (tmp_path / "cfg.yaml").write_text(yaml.safe_dump({
        "timing": {"event_log": str(tmp_path / "events.csv"), "run_dir": None},
        "flow": {"use_schedule": True, "calibration_file": str(tmp_path / "cal.csv")},
    }))
    lab = setup_run(str(tmp_path / "cfg.yaml"), schedule=str(tmp_path / "schedule.csv"), simulate=True)
    sent = []
    hooks = {}

    def record(command, args=None):
        sent.append((command, args))
        hook = hooks.pop(command, None)
        if hook:
            hook()
        return {"ok": True}

    lab.flow._command_vfd = record
    lab.flow._command_valve = record
    lab.clock.start()
    entries = {e["runtime_s"]: e for e in lab.scheduler._oneshot}

    def fire(t):
        entries[t]["_fired"] = True   # as the scheduler does when it dispatches
        entries[t]["action"]()

    class Rig:
        pass

    r = Rig()
    r.lab, r.sent, r.hooks, r.row = lab, sent, hooks, fire
    r.names = lambda: [c for c, _ in sent]
    yield r
    lab.disconnect_all()


class TestZeroFlowRow:
    def test_stops_the_pump_even_if_the_calibration_cannot_express_zero(self, rig):
        rig.row(0.0)
        rig.sent.clear()
        rig.row(10.0)
        assert "stop_motor" in rig.names()
        assert "set_setpoint_hz" not in rig.names() and "start_motor" not in rig.names()

    def test_a_failed_stop_is_reported_and_leaves_the_valves_alone(self, rig):
        def refuse(command, args=None):
            rig.sent.append((command, args))
            return {"ok": False}

        rig.row(0.0)
        rig.sent.clear()
        rig.lab.flow._command_vfd = refuse
        with pytest.raises(RuntimeError):
            rig.row(10.0)
        assert "set_io" not in rig.names()


def _valves(sent):
    """The (command, args) pairs sent to the valve axis."""
    return [(c, a) for c, a in sent if c == "set_io"]


class TestHaltWhileARowIsBeingApplied:
    def test_uninterrupted_row_sends_setpoint_start_then_valves(self, rig):
        rig.row(0.0)
        assert rig.names() == ["set_setpoint_hz", "start_motor", "set_io", "set_io"]

    @pytest.mark.parametrize("during", ["set_setpoint_hz", "start_motor", "set_io"])
    def test_pause_leaves_the_pump_stopped(self, rig, during):
        rig.hooks[during] = rig.lab.pause
        rig.row(0.0)
        pump = [c for c in rig.names() if c in ("start_motor", "stop_motor")]
        assert pump[-1] == "stop_motor"

    @pytest.mark.parametrize("during", ["set_setpoint_hz", "start_motor", "set_io"])
    def test_resume_applies_the_interrupted_row_valves_first(self, rig, during):
        rig.hooks[during] = rig.lab.pause
        rig.row(0.0)
        rig.sent.clear()
        rig.lab.resume()
        assert rig.names() == ["set_io", "set_io", "set_setpoint_hz", "start_motor"]
        assert rig.lab.flow.get_flowrate() == 3.0 and rig.lab.flow.qin is True

    def test_pause_during_an_off_row_stays_off_after_resume(self, rig):
        rig.row(0.0)
        rig.hooks["stop_motor"] = rig.lab.pause
        rig.row(10.0)
        rig.sent.clear()
        rig.lab.resume()
        assert "start_motor" not in rig.names()
        assert rig.lab.flow.qin is False

    def test_a_held_row_is_not_replayed_by_a_later_pause(self, rig):
        rig.hooks["set_setpoint_hz"] = rig.lab.pause
        rig.row(0.0)
        rig.lab.resume()
        rig.row(20.0)
        rig.lab.pause()
        rig.lab.resume()
        assert rig.lab.flow.get_flowrate() == 5.0 and rig.lab.flow.qaux is True

    @pytest.mark.parametrize("during", ["set_setpoint_hz", "start_motor", "set_io"])
    @pytest.mark.parametrize("verb", ["estop", "end_run"])
    def test_estop_or_end_run_leaves_pump_off_and_valves_closed(self, rig, during, verb):
        rig.hooks[during] = getattr(rig.lab, verb)
        rig.row(0.0)
        pump = [c for c in rig.names() if c in ("start_motor", "stop_motor")]
        assert pump[-1] == "stop_motor"
        assert rig.lab.flow.qin is False and rig.lab.flow.qaux is False
        rig.sent.clear()
        rig.lab.rearm()
        rig.lab.resume()
        assert "start_motor" not in rig.names() and not _valves(rig.sent)


class _Resume:
    """Call lab.resume() from another thread while a command is still awaiting its reply."""

    def __init__(self, lab, pause_first=True):
        self.lab, self.pause_first = lab, pause_first
        self.thread = threading.Thread(target=lab.resume, daemon=True)

    def __call__(self):
        if self.pause_first:
            self.lab.pause()
        self.thread.start()
        self.thread.join(timeout=0.3)   # returns early only if resume() did not wait

    def join(self):
        self.thread.join(timeout=5)
        assert not self.thread.is_alive()


def _assert_first_row_applied(rig):
    pump = [c for c in rig.names() if c in ("start_motor", "stop_motor")]
    assert pump[-1] == "start_motor"
    assert rig.lab.flow.get_flowrate() == 3.0 and rig.lab.flow.qin is True


@pytest.mark.parametrize("lag", [None, 0.05])
class TestResumeWhileARowIsStillBeingSent:
    @pytest.mark.parametrize("during", ["set_setpoint_hz", "start_motor", "set_io"])
    def test_resume_during_an_in_flight_command(self, rig, lag, during):
        if lag:
            rig.lab.flow.resume_lag_s = lag
        resume = _Resume(rig.lab)
        rig.hooks[during] = resume
        rig.row(0.0)
        resume.join()
        _assert_first_row_applied(rig)

    def test_resume_during_the_re_sent_pause(self, rig, lag):
        if lag:
            rig.lab.flow.resume_lag_s = lag
        resume = _Resume(rig.lab, pause_first=False)

        def pause_then_resume_during_the_next_stop():
            rig.lab.pause()
            rig.hooks["stop_motor"] = resume

        rig.hooks["set_setpoint_hz"] = pause_then_resume_during_the_next_stop
        rig.row(0.0)
        resume.join()
        _assert_first_row_applied(rig)


def test_resume_during_the_t0_preroll_still_gets_the_first_row(rig):
    rig.lab.clock.stop()
    rig.lab.flow.resume_lag_s = 0.05
    resume = _Resume(rig.lab)
    rig.hooks["set_setpoint_hz"] = resume
    rig.lab.start(5.0).join(timeout=5)
    resume.join()
    _assert_first_row_applied(rig)
    rig.lab.end_run()


def test_a_row_left_held_by_a_failed_resume_is_dropped_by_the_next_row(rig):
    rig.hooks["set_setpoint_hz"] = rig.lab.pause
    rig.row(0.0)
    accept = rig.lab.flow._command_vfd
    rig.lab.flow._command_vfd = lambda command, args=None: {"ok": command != "start_motor"}
    rig.lab.resume()            # the start fails, so the row stays held
    rig.lab.flow._command_vfd = accept
    rig.row(20.0)
    rig.lab.pause()
    rig.lab.resume()
    assert rig.lab.flow.get_flowrate() == 5.0 and rig.lab.flow.qaux is True


@pytest.mark.parametrize("during", ["set_setpoint_hz", "start_motor", "set_io"])
def test_estop_and_rearm_while_a_row_is_in_flight_leaves_everything_off(rig, during):
    def estop_and_rearm():
        rig.lab.estop()
        rig.lab.rearm()

    rig.hooks[during] = estop_and_rearm
    rig.row(0.0)
    assert rig.lab.flow.qin is False and rig.lab.flow.qaux is False
    pump = [c for c in rig.names() if c in ("start_motor", "stop_motor")]
    assert pump[-1] == "stop_motor"
    rig.sent.clear()
    rig.lab.resume()
    assert "start_motor" not in rig.names() and not _valves(rig.sent)


def test_off_row_still_sets_valves_when_only_a_valve_close_failed(rig):
    rig.row(20.0)
    failed = []

    def fail_the_first_close(command, args=None):
        rig.sent.append((command, args))
        if not failed:
            failed.append(1)
            return {"ok": False}
        return {"ok": True}

    rig.lab.flow._command_valve = fail_the_first_close
    rig.sent.clear()
    rig.row(10.0)
    assert len(_valves(rig.sent)) == 4   # stop()'s two closes, then the row's two


def test_end_run_during_a_row_never_closes_valves_on_a_pump_that_may_be_running(rig):
    def end_run_with_the_pump_not_answering():
        def refuse_stop(command, args=None):
            rig.sent.append((command, args))
            return {"ok": command != "stop_motor"}

        rig.lab.flow._command_vfd = refuse_stop
        rig.lab.end_run()

    rig.hooks["start_motor"] = end_run_with_the_pump_not_answering
    rig.row(0.0)
    assert "stop_motor" in rig.names()
    assert not _valves(rig.sent)
