"""The pendant as a FlumeLab subsystem (laguna#77), on simulated hardware."""

import threading
import time
from pathlib import Path

import pytest
import yaml

from laguna.core import FlumeLab
from laguna.joystick import Button, FakePendant, step_jog
from laguna.joystick.subsystem import JoystickSubsystem
from laguna.robot.macron.halt import MotionHalted

SPEEDS = {"speed_mm_s": 10, "max_speed_mm_s": 100}


def until(condition):
    deadline = time.monotonic() + 5.0
    while not condition():
        assert time.monotonic() < deadline
        time.sleep(0.005)


def tap(lab, button):
    lab.joystick.pendant.press(button)
    lab.joystick.pendant.release(button)


def moves(lab):
    return [c for c in lab.gantry.connection.sent if "BMT" in c]


def live(lab):
    return lab.joystick.get_status()["wheel_live"]


def take_over(lab):
    tap(lab, Button.MACRO_1)
    until(lambda: live(lab))


def click(lab):
    """Turn the wheel once and wait for the step to end."""
    before = len(moves(lab))
    lab.joystick.pendant.turn_wheel(1)
    until(lambda: len(moves(lab)) == before + 1 and not lab.joystick.get_status()["moving"])
    until(lambda: not lab.gantry.arbiter.is_held)


def settled(lab):
    jog = lab.joystick._jog
    return not (jog._halting or jog._recovering)


@pytest.fixture
def lab(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(step_jog, "_HALT_SETTLE_S", 0.0)
    path = tmp_path / "lab.yaml"
    path.write_text(yaml.safe_dump({
        "gantry": {
            "axes": [{"name": n, "index": i} for n, i in (("X", 1), ("Y", 2), ("Z", 5))],
            "soft_limit_backup_file": str(tmp_path / "limits.json"),
        },
        "joystick": SPEEDS,
    }))
    lab = FlumeLab(str(path), simulate=True).add_all()
    assert lab.connect_all()
    yield lab
    lab.disconnect_all()


@pytest.fixture
def armed(lab):
    until(lambda: lab.joystick.get_status()["pendant_reporting"])
    lab.joystick.arm()
    lab.joystick.pendant.turn_axis_knob("X")
    take_over(lab)
    return lab


@pytest.mark.parametrize("key", SPEEDS)
def test_speeds_have_no_default(key):
    with pytest.raises(ValueError, match=key):
        JoystickSubsystem({**SPEEDS, key: None})


def test_connecting_does_not_arm(lab):
    lab.joystick.pendant.turn_axis_knob("X")
    tap(lab, Button.MACRO_1)
    tap(lab, Button.STEP)
    lab.joystick.pendant.turn_wheel(1)
    time.sleep(0.2)
    assert not lab.joystick.armed
    assert moves(lab) == []


def test_an_armed_click_moves_the_labs_gantry(armed):
    armed.joystick.pendant.turn_wheel(1)
    until(lambda: moves(armed))
    assert len(moves(armed)) == 1


@pytest.mark.parametrize("verb", ["pause", "stop", "estop"])
def test_every_halt_verb_ends_manual_mode_at_once_even_while_a_poll_holds_the_lock(armed, verb):
    held, done = threading.Event(), threading.Event()

    def hold():
        with armed.joystick._jog._lock:
            held.set()
            done.wait(5.0)

    holder = threading.Thread(target=hold)
    holder.start()
    assert held.wait(5.0)
    began = time.monotonic()
    getattr(armed.joystick, verb)()
    assert time.monotonic() - began < 1.0
    assert not armed.joystick.manual
    assert armed.joystick.armed == (verb == "pause")
    armed.joystick.pendant.turn_wheel(1)
    done.set()
    holder.join()
    time.sleep(0.2)
    assert moves(armed) == []
    armed.joystick.resume()
    assert not armed.joystick.manual


def test_stop_restores_soft_limits(armed):
    pendant = armed.joystick.pendant
    pendant.press(Button.FN)
    tap(armed, Button.MACRO_10)
    pendant.release(Button.FN)
    until(lambda: armed.gantry.soft_limits_overridden)
    armed.joystick.stop()
    until(lambda: not armed.gantry.soft_limits_overridden)
    assert armed.joystick.get_status()["disarm_reason"] == "the rig was halted"


# -- manual mode around an experiment --------------------------------------


@pytest.fixture
def paused(armed):
    """An experiment started from manual mode, then paused from the pendant."""
    armed.start(duration=60.0)
    assert not armed.joystick.manual and armed.joystick.armed
    until(lambda: armed.scheduler.is_running)
    tap(armed, Button.START)
    until(lambda: armed.clock.is_paused and not armed.scheduler.is_running and settled(armed))
    return armed


def test_macro_1_is_refused_while_the_experiment_runs(armed):
    armed.start(duration=60.0)
    tap(armed, Button.MACRO_1)
    until(lambda: "pause it first" in (armed.joystick.get_status()["last_error"] or ""))
    armed.joystick.pendant.turn_wheel(1)
    time.sleep(0.2)
    assert moves(armed) == []


def test_pause_take_over_give_back_resume(paused):
    lab, runtime = paused, paused.clock.elapsed()
    take_over(lab)
    click(lab)
    assert lab.safety_state.value == "paused" and lab.gantry.halted == "pause"
    assert lab.clock.elapsed() == runtime
    with pytest.raises(MotionHalted):  # only the pendant may move it
        lab.gantry.move_to(X=5.0)
    tap(lab, Button.MACRO_1)
    until(lambda: not lab.joystick.manual)
    tap(lab, Button.START)
    until(lambda: lab.safety_state.value == "running" and lab.scheduler.is_running)
    until(lambda: not lab.clock.is_paused)
    assert lab.gantry.halted is None
    log = next(Path().rglob("*simulated*.csv")).read_text()
    assert ",manual_on," in log and ",manual_off," in log


def test_start_in_manual_mode_never_resumes_the_experiment(paused):
    take_over(paused)
    tap(paused, Button.START)
    until(lambda: not live(paused) and settled(paused))
    until(lambda: not paused.joystick._jog._suspend_request)
    assert paused.joystick.manual
    tap(paused, Button.START)
    until(lambda: live(paused))
    assert paused.safety_state.value == "paused" and paused.clock.is_paused
    click(paused)


def test_resuming_from_the_keyboard_takes_the_gantry_back(paused):
    take_over(paused)
    pendant = paused.joystick.pendant
    pendant.press(Button.FN)
    tap(paused, Button.MACRO_10)
    pendant.release(Button.FN)
    until(lambda: paused.gantry.soft_limits_overridden)
    paused.resume()
    assert not paused.joystick.manual
    assert not paused.gantry.soft_limits_overridden
    assert paused.safety_state.value == "running"


def test_resume_is_refused_while_the_limits_stay_off(paused, monkeypatch):
    take_over(paused)
    monkeypatch.setattr(paused.gantry, "restore_soft_limits", lambda: False)
    with pytest.raises(RuntimeError, match="soft limits"):
        paused.resume()
    assert paused.safety_state.value == "paused" and paused.clock.is_paused
    assert not paused.taking_gantry


def test_a_script_pausing_again_ends_the_takeover(paused):
    take_over(paused)
    paused.pause(reason="scan failed")
    assert not paused.joystick.manual


def test_start_resumes_a_scripts_pause_only_after_a_takeover(armed):
    lab = armed
    lab.start(duration=60.0)
    lab.pause(reason="scan failed")
    until(lambda: not lab.scheduler.is_running)
    tap(lab, Button.START)
    until(lambda: "did not make this pause" in (lab.joystick.get_status()["last_error"] or ""))
    assert lab.safety_state.value == "paused"
    take_over(lab)
    click(lab)
    tap(lab, Button.MACRO_1)
    until(lambda: not lab.joystick.manual)
    tap(lab, Button.START)
    until(lambda: lab.safety_state.value == "running" and not lab.clock.is_paused)


@pytest.mark.parametrize("estop", [False, True])
def test_take_over_after_a_stop_needs_reset_and_the_keyboard(paused, estop):
    lab = paused
    take_over(lab)
    if estop:
        lab.joystick.pendant.press(Button.FN)
    tap(lab, Button.STOP)
    lab.joystick.pendant.release(Button.FN)
    until(lambda: lab.safety_state.value == ("estopped" if estop else "stopped") and settled(lab))
    assert not lab.joystick.armed
    with pytest.raises(RuntimeError, match="reset it first"):
        lab.joystick.arm()
    tap(lab, Button.RESET)
    until(lambda: lab.safety_state.value == "paused" and settled(lab))
    with pytest.raises(RuntimeError, match="safe_mode"):
        lab.joystick.arm()
    lab.gantry.set_safe_mode(False)
    lab.joystick.arm()
    take_over(lab)
    click(lab)


def test_start_pause_button_pauses_and_resumes_the_lab(lab):
    lab.start(duration=60.0)
    tap(lab, Button.START)
    until(lambda: lab.safety_state.value == "paused" and lab.clock.is_paused)
    until(lambda: not lab.joystick._jog._halting)
    tap(lab, Button.START)
    until(lambda: lab.safety_state.value == "running" and not lab.clock.is_paused)


def test_halting_the_lab_from_a_script_disarms(armed):
    armed.end_run()
    assert not armed.joystick.armed


def test_connect_without_a_gantry_fails(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    lab = FlumeLab(simulate=True).add(JoystickSubsystem({**SPEEDS, "simulated": True}))
    assert not lab.connect_all()
    with pytest.raises(RuntimeError, match="not connected"):
        lab.joystick.arm()


def test_missing_receiver_fails_connect_and_can_be_retried(lab, monkeypatch):
    lab.joystick.disconnect()

    def absent(self):
        raise TimeoutError("not found")

    with monkeypatch.context() as patch:
        patch.setattr(FakePendant, "connect", absent)
        assert lab.joystick.connect() is False
        assert not lab.joystick.get_status()["is_connected"]
    assert lab.joystick.connect() is True


def test_disconnect_disarms_and_kills_the_buttons(armed):
    jog = armed.joystick._jog
    armed.joystick.disconnect()
    assert not jog.armed
    assert jog._thread is None
    assert not armed.joystick.armed
    armed.joystick.disconnect()  # harmless twice


def test_disconnecting_the_lab_closes_the_pendant_before_the_gantry(armed, monkeypatch):
    order = []
    for name in ("gantry", "joystick"):
        subsystem = armed.get_subsystem(name)
        real = subsystem.disconnect
        monkeypatch.setattr(subsystem, "disconnect", lambda n=name, r=real: (order.append(n), r()))
    armed.disconnect_all()
    assert order == ["joystick", "gantry"]


def test_after_reset_the_lab_is_paused_and_start_continues_it(lab):
    lab.start(duration=60.0)
    tap(lab, Button.STOP)
    until(lambda: lab.safety_state.value == "stopped" and not lab.joystick._jog._halting)
    tap(lab, Button.RESET)
    until(lambda: lab.safety_state.value == "paused" and not lab.joystick._jog._recovering)
    assert lab.gantry.safe_mode
    tap(lab, Button.START)
    until(lambda: lab.safety_state.value == "running" and not lab.clock.is_paused)


# -- findings of the review of #116 ------------------------------------------


def test_start_twice_in_manual_mode_does_not_lift_a_scripts_pause(lab):
    until(lambda: lab.joystick.get_status()["pendant_reporting"])
    lab.joystick.arm()
    lab.joystick.pendant.turn_axis_knob("X")
    lab.pause(reason="sensor dropout")
    take_over(lab)
    tap(lab, Button.START)
    until(lambda: not live(lab) and settled(lab))
    tap(lab, Button.START)
    until(lambda: live(lab))
    assert lab.safety_state.name == "PAUSED"
    tap(lab, Button.MACRO_1)
    until(lambda: not lab.joystick.get_status()["manual"])
    tap(lab, Button.START)
    until(lambda: lab.safety_state.name == "RUNNING")


def test_a_script_pausing_during_the_pendants_own_pause_ends_manual_mode(armed, monkeypatch):
    pause, inside, go_on = armed.gantry.pause, threading.Event(), threading.Event()

    def slow_pause(*args, **kwargs):
        if threading.current_thread().name == "pendant-pause":
            inside.set()
            go_on.wait(5.0)
        return pause(*args, **kwargs)

    monkeypatch.setattr(armed.gantry, "pause", slow_pause)
    tap(armed, Button.START)
    assert inside.wait(5.0)
    armed.gantry.pause()  # by a script
    go_on.set()
    until(lambda: settled(armed) and not armed.joystick.get_status()["manual"])
    tap(armed, Button.START)
    until(lambda: "did not make this pause" in (armed.joystick.get_status()["last_error"] or ""))
    assert armed.gantry.halted


def test_lab_stays_paused_when_the_gantry_does_not_resume(lab, monkeypatch):
    lab.start(600)
    lab.pause()
    with monkeypatch.context() as broken:
        broken.setattr(lab.gantry, "resume", lambda: "still paused: limits not confirmed")
        lab.resume()
    assert lab.safety_state.name == "PAUSED"
    assert lab.clock.is_paused
    lab.resume()
    assert lab.safety_state.name == "RUNNING"
    assert not lab.clock.is_paused


@pytest.mark.parametrize("experiment", [True, False])
def test_limits_switched_off_without_the_pendant_keep_the_lab_paused(lab, monkeypatch, experiment):
    lab.joystick.disconnect()
    del lab._subsystems["joystick"]
    if experiment:
        lab.start(600)
    lab.gantry.override_soft_limits()
    lab.pause()
    with monkeypatch.context() as broken:
        broken.setattr(lab.gantry, "restore_soft_limits", lambda: False)
        broken.setattr(lab.gantry, "_restore_soft_limits_now", lambda: False)
        with pytest.raises(RuntimeError, match="soft limits"):
            lab.resume()
    assert lab.safety_state.name == "PAUSED"
    assert lab.clock.is_paused == experiment
    lab.resume()
    assert lab.safety_state.name == "RUNNING"
    assert not lab.gantry.soft_limits_overridden
