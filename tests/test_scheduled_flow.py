"""The scheduled flow action built by ``setup_run()``, fired against a rehearsal lab.

These cover what a ``use_schedule`` flow row sends to the pump and valves,
including when a pause or stop lands while the row is still being applied.
"""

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
    rows = {e["runtime_s"]: e["action"] for e in lab.scheduler._oneshot}

    class Rig:
        pass

    r = Rig()
    r.lab, r.sent, r.hooks, r.row = lab, sent, hooks, lambda t: rows[t]()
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
