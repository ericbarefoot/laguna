"""Pendant arming, safety buttons and soft-limit override (laguna#75)."""

import threading
import time
from types import SimpleNamespace

import pytest
from test_joystick_step_jog import Rig

from laguna.core import FlumeLab
from laguna.joystick import Button, DisplayMode, FakePendant, StepJogController, step_jog
from laguna.joystick.rig_controls import RigControls
from laguna.robot.macron.connection import SnapMotionError
from laguna.robot.macron.controller import GantryController
from laguna.robot.macron.halt import HaltLevel, MotionHalted
from laguna.simulation import simulate_config

REAL = {"NLT": -5.0, "PLT": 5000.0}
WIDE = 1e5


@pytest.fixture(autouse=True)
def no_settle(monkeypatch):
    monkeypatch.setattr(step_jog, "_HALT_SETTLE_S", 0.0)


@pytest.fixture
def backup(tmp_path):
    return tmp_path / "limits.json"


@pytest.fixture
def rig(backup):
    return Rig(gantry_kwargs={"soft_limit_backup_file": str(backup)}).start()


def press(rig, *buttons):
    """Press together, poll, release, and let the button's thread finish."""
    for button in buttons:
        rig.pendant.press(button)
    rig.jog.update(0.0)
    for button in buttons:
        rig.pendant.release(button)
    finish_buttons(rig.jog)
    rig.jog.update(0.0)


def finish_buttons(jog):
    for thread in [*jog._halts, *([jog._recovery] if jog._recovery else [])]:
        thread.join(5.0)
        assert not thread.is_alive()


def limits_off(rig):
    press(rig, Button.FN, Button.MACRO_10)
    assert rig.gantry.soft_limits_overridden
    assert set(rig.limits.values()) == {-WIDE, WIDE}


def assert_limits_real(rig, backup):
    assert {k: v for k, v in rig.limits.items()} == {
        f"{axis} {verb}": REAL[verb] for axis in ("A1", "A2", "A5") for verb in REAL
    }
    assert not rig.gantry.soft_limits_overridden
    assert not backup.exists()


# -- arming ----------------------------------------------------------------


def _idle_lab(**changes):
    parts = {"clock": False, "scheduler": False, "state": "running", **changes}
    return SimpleNamespace(
        clock=SimpleNamespace(is_running=parts["clock"], is_paused=False, elapsed=lambda: 0.0),
        taking_gantry=False,
        scheduler=SimpleNamespace(is_running=parts["scheduler"]),
        safety_state=SimpleNamespace(value=parts["state"]),
        event_log=SimpleNamespace(log=lambda *a, **k: 1),
    )


@pytest.mark.parametrize(
    ("spoil", "reason"),
    [
        (lambda r: setattr(r.gantry, "_safe_mode", True), "safe_mode"),
        (lambda r: setattr(r.gantry, "_is_connected", False), "not connected"),
        (lambda r: r.gantry.estop(), "halted (estop)"),
        (lambda r: r.pendant.power_off(), "no report"),
        (lambda r: setattr(r.jog, "_rig", RigControls(r.gantry, _idle_lab(state="stopped"))), "halted"),
    ],
)
def test_arm_refuses(spoil, reason):
    rig = Rig()
    spoil(rig)
    with pytest.raises(RuntimeError, match=reason.replace("(", r"\(").replace(")", r"\)")):
        rig.jog.arm()
    assert not rig.jog.armed


def test_arming_moves_nothing_until_macro_1_is_pressed_afterwards():
    rig = Rig()
    rig.pendant.turn_axis_knob("X")
    rig.press_manual()  # before arming: does not count
    rig.jog.arm()
    rig.press_step()
    rig.click()
    assert rig.moves() == []
    assert rig.pendant.displays[-1][0] is DisplayMode.PERCENT
    rig.press_manual()
    assert rig.pendant.displays[-1][0] is DisplayMode.STEP
    rig.click()
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 101"


def test_step_and_limits_off_are_ignored_at_off_where_the_lcd_is_frozen(rig, backup):
    rig.pendant.turn_axis_knob(None)
    press(rig, Button.FN, Button.MACRO_10)
    assert_limits_real(rig, backup)
    press(rig, Button.CONTINUOUS)
    press(rig, Button.STEP)
    rig.pendant.turn_axis_knob("X")
    rig.click()
    assert rig.moves() == []
    assert rig.pendant.displays[-1][0] is DisplayMode.CON


def test_manual_mode_does_not_start_at_off_with_fn_or_from_an_old_press():
    rig = Rig()
    rig.jog.arm()
    rig.pendant.turn_axis_knob(None)
    rig.press_manual()
    assert not rig.jog.manual
    rig.pendant.turn_axis_knob("X")
    press(rig, Button.FN, Button.MACRO_1)
    assert not rig.jog.manual
    rig.jog._last_poll -= 100
    rig.press_manual()
    assert not rig.jog.manual
    rig.press_manual()
    assert rig.jog.manual


def test_arm_lists_every_problem_at_once():
    rig = Rig(safe_mode=True)
    rig.pendant.power_off()
    with pytest.raises(RuntimeError, match="safe_mode.*no report"):
        rig.jog.arm()


def test_stop_pressed_just_before_arm_wins():
    rig = Rig()
    rig.pendant.press(Button.STOP)
    with pytest.raises(RuntimeError):
        rig.jog.arm()
    finish_buttons(rig.jog)
    assert rig.gantry.halted == "stop"


def test_polling_never_arms():
    rig = Rig()
    rig.jog.start(poll_s=0.01)
    time.sleep(0.05)
    assert not rig.jog.armed
    rig.jog.close()


def test_a_running_experiment_ends_manual_mode_and_keeps_it_off(rig):
    rig.jog._rig = RigControls(rig.gantry, _idle_lab())
    rig.jog.update(0.0)
    assert rig.jog.manual
    rig.jog._rig = RigControls(rig.gantry, _idle_lab(clock=True))
    rig.click()
    assert rig.jog.armed and not rig.jog.manual
    rig.press_manual()
    rig.click()
    assert not rig.jog.manual
    assert rig.moves() == []


# -- safety buttons, gantry alone ------------------------------------------


@pytest.mark.parametrize(
    ("buttons", "halted"),
    [
        ([Button.START], "pause"),
        ([Button.STOP], "stop"),
        ([Button.FN, Button.STOP], "estop"),
        ([Button.STOP, Button.FN], "estop"),
    ],
)
@pytest.mark.parametrize("armed", [True, False])
def test_halt_buttons_work_armed_or_not_and_kill_the_wheel(buttons, halted, armed):
    rig = Rig().start()
    if not armed:
        rig.jog.disarm()
    press(rig, *buttons)
    assert rig.gantry.halted == halted
    assert rig.jog.armed == (armed and halted == "pause")
    dead = DisplayMode.CON if armed else DisplayMode.PERCENT
    assert rig.pendant.displays[-1][0] is (dead if halted == "pause" else DisplayMode.RESET)
    rig.click()
    assert rig.moves() == []


def test_fn_and_stop_in_one_report_is_an_estop(rig):
    rig.pendant._held = [Button.FN]
    rig.pendant.press(Button.STOP)
    rig.jog.update(0.0)
    finish_buttons(rig.jog)
    assert rig.gantry.halted == "estop"


def test_released_fn_does_not_turn_stop_into_estop(rig):
    press(rig, Button.FN)
    press(rig, Button.STOP)
    assert rig.gantry.halted == "stop"


@pytest.mark.parametrize("button", [Button.STOP, Button.START])
def test_halt_stops_the_step_in_progress(rig, button):
    rig.click_slow()
    assert rig.jog.get_status()["moving"]
    rig.conn.sent.clear()
    press(rig, button)
    assert "A1 BST" in rig.conn.sent
    rig.settle()
    rig.click()
    assert [c for c in rig.moves() if "SPD" not in c] == []


def test_click_sent_before_stop_in_the_same_batch_does_not_move(rig):
    rig.pendant.turn_wheel(1)
    rig.pendant.press(Button.STOP)
    rig.jog.update(0.0)
    assert rig.moves() == []


def test_halt_is_honoured_however_old_and_even_if_the_pendant_then_vanished(rig):
    rig.jog._last_poll -= 100
    rig.pendant.press(Button.STOP)
    rig.pendant.power_off()
    rig.jog.update(0.0)
    finish_buttons(rig.jog)
    assert rig.gantry.halted == "stop"


def test_start_pause_switches_the_wheel_off_and_back_on(rig):
    for _ in range(2):
        press(rig, Button.START)
        assert rig.gantry.halted == "pause"
        rig.press_step()  # not a way round it
        rig.click()
        assert rig.moves() == []
        press(rig, Button.START)
        assert rig.gantry.halted is None
        assert rig.pendant.displays[-1][0] is DisplayMode.STEP
    rig.click()
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 101"


def test_start_resumes_a_pause_from_elsewhere_only_after_manual_mode(rig):
    rig.gantry.pause()
    rig.jog.update(0.0)
    press(rig, Button.START)
    assert rig.gantry.halted == "pause"
    assert "did not make this pause" in rig.jog.get_status()["last_error"]
    rig.press_manual()
    assert rig.jog.manual
    rig.press_manual()
    press(rig, Button.START)
    assert rig.gantry.halted is None
    rig.click()
    assert rig.moves() == []
    assert rig.jog.armed and not rig.jog.manual


def test_start_during_the_pendants_own_slow_pause_does_not_blame_a_script(rig, monkeypatch):
    rig.press_manual()  # off
    real, paused, unblock = rig.gantry.pause, threading.Event(), threading.Event()

    def slow():
        real()
        paused.set()
        unblock.wait(5.0)

    monkeypatch.setattr(rig.gantry, "pause", slow)
    rig.tap(Button.START)
    assert paused.wait(5.0)
    rig.tap(Button.START)
    assert "only just been pressed" in rig.jog.get_status()["last_error"]
    unblock.set()
    finish_buttons(rig.jog)
    press(rig, Button.START)
    assert rig.gantry.halted is None


def test_a_script_pausing_on_top_of_the_pendants_pause_blocks_start(rig):
    press(rig, Button.START)
    rig.press_manual()
    rig.gantry.pause()
    press(rig, Button.START)
    assert rig.gantry.halted == "pause"


def test_a_script_pausing_at_the_same_moment_blocks_start(rig, monkeypatch):
    rig.press_manual()  # off
    real = rig.gantry.pause

    def both():
        real()
        real()

    monkeypatch.setattr(rig.gantry, "pause", both)
    press(rig, Button.START)
    press(rig, Button.START)
    assert rig.gantry.halted == "pause"


def test_leaving_manual_mode_does_not_accept_a_pause_that_came_after_it(rig, monkeypatch):
    real = rig.jog._leave

    def leave(reason):
        rig.gantry.pause()
        real(reason)

    monkeypatch.setattr(rig.jog, "_leave", leave)
    rig.press_manual()
    monkeypatch.undo()
    monkeypatch.setattr(step_jog, "_HALT_SETTLE_S", 0.0)
    press(rig, Button.START)
    assert rig.gantry.halted == "pause"


def test_macro_1_leaves_manual_mode_even_during_a_step(rig):
    rig.click_slow()
    rig.press_manual()
    assert not rig.jog.manual
    rig.settle()
    rig.click()
    assert len([c for c in rig.moves() if "BMT" in c]) == 1


def test_start_pause_survives_a_poll_before_its_pause_goes_out(rig, monkeypatch):
    """The acting thread may run between the press and the pause it causes."""
    real = rig.jog._halt

    def halt(tier):
        rig.jog._check_permission()
        real(tier)

    monkeypatch.setattr(rig.jog, "_halt", halt)
    press(rig, Button.START)
    assert rig.jog.manual
    press(rig, Button.START)
    rig.click()
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 101"


# -- the permit to step while paused ---------------------------------------


def test_permit_passes_a_pause_only_for_the_step_it_is_given_to(rig):
    rig.gantry.pause()
    permit = rig.gantry.motion_interruptions
    rig.gantry.step_unfenced("X", 1.0, paused_permit=permit).wait()
    assert rig.moves()[-1] == "A1 BMT 101"
    assert rig.gantry.halted == "pause"
    for refused in (
        lambda: rig.gantry.step_unfenced("X", 1.0),
        lambda: rig.gantry.move_to(X=120.0),
        lambda: rig.gantry.move_to_unfenced("X", 120.0),
    ):
        with pytest.raises(MotionHalted):
            refused()


@pytest.mark.parametrize("halt", ["pause", "stop", "estop"])
def test_any_later_halt_voids_the_permit(rig, halt):
    rig.gantry.pause()
    permit = rig.gantry.motion_interruptions
    getattr(rig.gantry, halt)()
    with pytest.raises((MotionHalted, SnapMotionError)):
        rig.gantry.step_unfenced("X", 1.0, paused_permit=permit)
    assert rig.moves() == []


@pytest.mark.parametrize("halt", ["stop", "estop"])
def test_no_permit_passes_a_stop(rig, halt):
    getattr(rig.gantry, halt)()
    rig.gantry._safe_mode = False
    rig.gantry._is_connected = True
    with pytest.raises(MotionHalted):
        rig.gantry.step_unfenced("X", 1.0, paused_permit=rig.gantry.motion_interruptions)
    assert rig.moves() == []


def test_a_second_pause_just_before_the_command_goes_out_cancels_the_step(rig, monkeypatch):
    rig.gantry.pause()
    permit = rig.gantry.motion_interruptions
    real = rig.gantry.cmd.get_actual_position

    def pause_during_the_read(axis):
        rig.gantry._halt.trip(HaltLevel.PAUSE, "second pause")
        return real(axis)

    monkeypatch.setattr(rig.gantry.cmd, "get_actual_position", pause_during_the_read)
    with pytest.raises(MotionHalted):
        rig.gantry.step_unfenced("X", 1.0, paused_permit=permit).wait()
    assert not [c for c in rig.moves() if "BMT" in c]



@pytest.mark.parametrize("halt", ["stop", "estop"])
def test_start_does_not_undo_a_stop_and_reset_leaves_safe_mode_on(rig, halt):
    getattr(rig.gantry, halt)()
    press(rig, Button.START)
    assert rig.gantry.halted == halt
    press(rig, Button.RESET)
    assert rig.gantry.halted is None
    assert rig.gantry.safe_mode
    assert not rig.jog.armed


def test_reset_does_nothing_unless_stopped(rig):
    press(rig, Button.RESET)
    assert not rig.gantry.safe_mode
    press(rig, Button.START)
    press(rig, Button.RESET)
    assert rig.gantry.halted == "pause"


@pytest.mark.parametrize("why", ["stale", "vanished"])
def test_old_resume_is_ignored(rig, why):
    press(rig, Button.START)
    if why == "stale":
        rig.jog._last_poll -= 100
    rig.pendant.press(Button.START)
    if why == "vanished":
        rig.pendant.power_off()
    rig.jog.update(0.0)
    finish_buttons(rig.jog)
    assert rig.gantry.halted == "pause"


def test_double_press_of_start_pause_stays_paused(rig, monkeypatch):
    monkeypatch.setattr(step_jog, "_HALT_SETTLE_S", 1.0)
    press(rig, Button.START)
    press(rig, Button.START)
    assert rig.gantry.halted == "pause"


def test_estop_is_not_held_up_by_a_slow_pause(rig, monkeypatch):
    unblock = threading.Event()
    monkeypatch.setattr(rig.gantry, "pause", lambda: unblock.wait(5.0))
    rig.pendant.press(Button.START)
    rig.jog.update(0.0)
    rig.pendant.press(Button.FN)
    rig.pendant.press(Button.STOP)
    rig.jog.update(0.0)
    rig.jog._halts[-1].join(2.0)
    assert rig.gantry.halted == "estop"
    unblock.set()


def test_start_during_a_slow_resume_pauses_again(rig, monkeypatch):
    press(rig, Button.START)
    unblock = threading.Event()
    monkeypatch.setattr(rig.gantry, "resume", lambda: unblock.wait(5.0))
    rig.pendant.press(Button.START)
    rig.jog.update(0.0)
    rig.pendant.release(Button.START)
    paused = []
    monkeypatch.setattr(rig.gantry, "pause", lambda: paused.append(True))
    rig.pendant.press(Button.START)
    rig.jog.update(0.0)
    unblock.set()
    finish_buttons(rig.jog)
    assert paused == [True]


# -- soft-limit override ---------------------------------------------------


def test_override_toggles_and_shows_on_the_display(rig, backup):
    limits_off(rig)
    assert rig.pendant.displays[-1][::2] == (DisplayMode.STEP, True)
    assert backup.exists()
    rig.click()
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 101"
    press(rig, Button.FN, Button.MACRO_10)
    assert_limits_real(rig, backup)
    assert rig.pendant.displays[-1][::2] == (DisplayMode.STEP, False)
    assert rig.jog.armed


@pytest.mark.parametrize("buttons", [[Button.MACRO_10], [Button.FN]])
def test_one_button_alone_does_not_override(rig, backup, buttons):
    press(rig, *buttons)
    assert_limits_real(rig, backup)


def test_override_needs_manual_and_step_mode(rig, backup):
    press(rig, Button.CONTINUOUS)
    press(rig, Button.FN, Button.MACRO_10)
    assert_limits_real(rig, backup)
    press(rig, Button.STEP)
    press(rig, Button.MACRO_1)
    press(rig, Button.FN, Button.MACRO_10)
    assert_limits_real(rig, backup)


def test_override_refused_without_a_backup_file():
    rig = Rig().start()
    press(rig, Button.FN, Button.MACRO_10)
    assert set(rig.limits.values()) == set(REAL.values())
    assert "soft_limit_backup_file" in rig.jog.get_status()["last_error"]


@pytest.mark.parametrize(
    "end",
    [
        lambda r: r.jog.disarm(),
        lambda r: r.jog.close(),
        lambda r: press(r, Button.CONTINUOUS),
        lambda r: press(r, Button.START),
        lambda r: press(r, Button.STOP),
        lambda r: press(r, Button.FN, Button.STOP),
        lambda r: (r.gantry.pause(), r.jog.update(0.0)),
        lambda r: (r.pendant.power_off(), r.jog.update(0.0)),
        lambda r: (r.pendant.fail_read(), r.jog.update(0.0)),
        lambda r: r.gantry.set_safe_mode(True),
        lambda r: r.gantry.disconnect(),
        lambda r: (r.gantry.estop(), r.gantry.rearm()),
    ],
    ids=["disarm", "close", "con", "pause", "stop", "estop", "gantry-halt", "pendant-lost",
         "read-error", "safe-mode", "disconnect", "estop-rearm"],
)
def test_every_way_out_restores_the_limits(rig, backup, end):
    limits_off(rig)
    end(rig)
    assert_limits_real(rig, backup)


def test_limits_wait_for_the_step_in_progress(rig, backup):
    limits_off(rig)
    rig.click_slow()
    rig.jog.disarm()
    assert rig.gantry.soft_limits_overridden
    rig.settle()
    assert_limits_real(rig, backup)


def test_failed_restore_disarms_and_blocks_arming_until_it_works(rig, backup):
    limits_off(rig)
    rig.limit_error = SnapMotionError(70, "node timeout")
    press(rig, Button.FN, Button.MACRO_10)
    assert not rig.jog.armed
    assert backup.exists()
    rig.pendant.turn_axis_knob(None)
    with pytest.raises(RuntimeError, match="soft limits"):
        rig.jog.arm()
    rig.limit_error = None
    rig.jog.arm()
    assert_limits_real(rig, backup)


def test_resume_refused_while_limits_are_not_restored(rig):
    limits_off(rig)
    rig.limit_error = SnapMotionError(70, "node timeout")
    press(rig, Button.START)
    press(rig, Button.START)
    assert rig.gantry.halted == "pause"


def test_failed_override_puts_back_what_it_changed(rig, backup, monkeypatch):
    real = rig.gantry.cmd.set_positive_limit

    def fail_on_z(axis, value):
        if axis.name == "Z" and value == WIDE:
            raise SnapMotionError(1, "refused")
        return real(axis, value)

    monkeypatch.setattr(rig.gantry.cmd, "set_positive_limit", fail_on_z)
    press(rig, Button.FN, Button.MACRO_10)
    assert_limits_real(rig, backup)


def test_limit_that_does_not_read_back_is_not_confirmed(rig, backup, monkeypatch):
    limits_off(rig)
    monkeypatch.setattr(rig.gantry.cmd, "get_positive_limit", lambda axis: 123.0)
    assert rig.gantry.restore_soft_limits() is False
    assert backup.exists()


def test_limits_left_wide_by_a_crash_are_restored_on_the_next_connect(rig, backup):
    limits_off(rig)
    # A new process, with a different offset in its config, on the same controller.
    fresh = GantryController(
        connection=rig.conn, coordinate_offset_mm={"X": 50.0}, soft_limit_backup_file=str(backup)
    )
    fresh.connect()
    assert fresh.soft_limits_overridden  # safe_mode still on: cannot be written yet
    fresh.set_safe_mode(False)
    assert_limits_real(rig, backup)


def test_unreadable_backup_blocks_arming(backup):
    backup.write_text("{")
    rig = Rig(gantry_kwargs={"soft_limit_backup_file": str(backup)})
    with pytest.raises(RuntimeError, match="soft limits"):
        rig.jog.arm()


def test_override_refused_in_safe_mode_and_while_halted(rig, backup):
    rig.gantry.pause()
    with pytest.raises(MotionHalted):
        rig.gantry.override_soft_limits()
    rig.gantry._safe_mode = True
    with pytest.raises(SnapMotionError):
        rig.gantry.override_soft_limits()
    assert_limits_real(rig, backup)


def test_rehearsal_never_uses_the_real_backup_file():
    out = simulate_config({"gantry": {"soft_limit_backup_file": "/x/limits.json"}})
    assert out["gantry"]["soft_limit_backup_file"] == "/x/limits.json.simulated"


# -- background thread -----------------------------------------------------


def _until(condition):
    deadline = time.monotonic() + 3.0
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert condition()


def test_arm_and_buttons_work_from_the_repl_while_polling_in_the_background():
    rig = Rig()
    rig.jog.start(poll_s=0.01)
    try:
        rig.jog.arm()
        rig.pendant.turn_axis_knob("X")
        rig.pendant.press(Button.MACRO_1)
        _until(lambda: rig.jog.get_status()["mode"] == "STEP")
        rig.pendant.turn_wheel(1)
        _until(lambda: "A1 BMT 101" in rig.conn.sent)
        rig.pendant.press(Button.STOP)
        _until(lambda: rig.gantry.halted == "stop")
    finally:
        rig.jog.close()
    assert not rig.jog.armed


def test_stop_still_works_after_an_internal_error(monkeypatch):
    rig = Rig()
    real_draw, failures = rig.jog._draw, [RuntimeError("bug")]

    def draw():
        if failures:
            raise failures.pop()
        real_draw()

    monkeypatch.setattr(rig.jog, "_draw", draw)
    rig.jog.start(poll_s=0.01)
    _until(lambda: not failures)
    rig.pendant.press(Button.STOP)
    _until(lambda: rig.gantry.halted == "stop")
    rig.jog.close()


def test_estop_is_not_held_up_by_a_gantry_that_answers_slowly(backup):
    rig = Rig(gantry_kwargs={"soft_limit_backup_file": str(backup)})
    entered, unblock = threading.Event(), threading.Event()
    real = rig.gantry.override_soft_limits

    def hang(**kwargs):
        entered.set()
        unblock.wait(5.0)
        real(**kwargs)

    rig.gantry.override_soft_limits = hang
    rig.jog.start(poll_s=0.01)
    try:
        rig.jog.arm()
        rig.pendant.turn_axis_knob("X")
        rig.pendant.press(Button.MACRO_1)
        rig.pendant.release(Button.MACRO_1)
        _until(lambda: rig.jog.get_status()["mode"] == "STEP")
        rig.pendant.press(Button.FN)
        rig.pendant.press(Button.MACRO_10)
        assert entered.wait(3.0)
        rig.pendant.release(Button.MACRO_10)
        rig.pendant.press(Button.STOP)
        _until(lambda: rig.gantry.halted == "estop")
        assert not unblock.is_set() and not rig.jog.armed
        unblock.set()
        _until(lambda: not rig.gantry.soft_limits_overridden)
    finally:
        unblock.set()
        rig.jog.close()
    assert_limits_real(rig, backup)


def test_clicks_queued_while_the_gantry_was_slow_are_not_acted_on(rig):
    rig.pendant.turn_wheel(1)
    rig.jog._read_input(0.0)
    read_at, stale, batch = rig.jog._inbox.pop()
    rig.jog._inbox.append((read_at - 1.0, stale, batch))
    rig.jog.update(0.0)
    assert rig.moves() == []


@pytest.mark.parametrize("background", [True, False])
def test_closing_during_a_step_stops_it_and_restores_the_limits(rig, backup, background):
    limits_off(rig)
    rig.click_slow()
    if background:
        rig.jog.start(poll_s=0.01)
    real = rig.gantry.pause

    def pause():
        real()
        rig.release_move.set()  # the axis comes to rest

    rig.gantry.pause = pause
    rig.jog.close()
    assert "A1 BST" in rig.conn.sent
    assert rig.gantry.halted == "pause"
    assert_limits_real(rig, backup)
    with pytest.raises(RuntimeError, match="closed"):
        rig.jog.arm()


# -- review findings on the override and on recovery -----------------------


def test_wide_limits_are_never_saved_as_the_real_ones(rig, backup, tmp_path):
    limits_off(rig)
    other = GantryController(
        connection=rig.conn, coordinate_offset_mm={"X": 500.0}, soft_limit_backup_file=str(tmp_path / "b.json")
    )
    other._is_connected, other._safe_mode = True, False
    with pytest.raises(SnapMotionError, match="already wide"):
        other.override_soft_limits()
    assert not (tmp_path / "b.json").exists()
    assert rig.gantry.restore_soft_limits()
    assert_limits_real(rig, backup)


def test_restore_waits_while_another_operation_holds_the_gantry(rig, backup):
    limits_off(rig)
    held, done = threading.Event(), threading.Event()

    def hold():
        with rig.gantry.arbiter.hold("scan", timeout_s=0):
            held.set()
            done.wait(5.0)

    other = threading.Thread(target=hold)
    other.start()
    assert held.wait(5.0)
    rig.conn.sent.clear()
    rig.jog.disarm()
    assert rig.gantry.restore_soft_limits() is False
    assert rig.conn.sent == []
    done.set()
    other.join()
    rig.jog.update(0.0)
    assert_limits_real(rig, backup)


def test_only_unfenced_moves_run_with_limits_off(rig, backup):
    limits_off(rig)
    rig.conn.sent.clear()
    with pytest.raises(SnapMotionError, match="soft limits are off"):
        rig.gantry.move_to(X=120.0)
    assert rig.moves() == []
    rig.gantry.move_to_unfenced("X", 120.0).wait()
    assert rig.moves() == ["A1 BMT 120"]


def test_limits_come_back_before_motion_is_allowed_after_a_halt(backup):
    rig = Rig(gantry_kwargs={"soft_limit_backup_file": str(backup)})  # no pendant involved
    rig.gantry.override_soft_limits()
    rig.gantry.pause()
    rig.limit_error = SnapMotionError(70, "node timeout")
    assert "still paused" in rig.gantry.resume()
    assert rig.gantry.halted == "pause"
    rig.limit_error = None
    assert rig.gantry.resume() is None
    assert rig.gantry.halted is None
    assert_limits_real(rig, backup)


def test_halt_during_gantry_rearm_survives_the_relaunched_link(rig, monkeypatch):
    rig.gantry.estop()
    real = rig.gantry._open_link

    def relaunch():
        rig.gantry.stop()
        return real()

    monkeypatch.setattr("laguna.robot.macron.controller.PiGantryConnection", type(rig.conn))
    monkeypatch.setattr(rig.gantry, "_open_link", relaunch)
    assert rig.gantry.rearm() is False
    assert rig.gantry.halted == "stop"


def test_enabling_motion_does_not_try_to_restore_limits_through_the_old_gate(rig, backup, monkeypatch):
    """That agent still refuses limit writes: restoring there only raised a false alarm."""
    limits_off(rig)
    rig.gantry._safe_mode = True  # as after a crash and a new connection
    monkeypatch.setattr("laguna.robot.macron.controller.PiGantryConnection", type(rig.conn))
    connected, restore = [], rig.gantry._limit_override.restore
    open_link = rig.gantry._open_link
    monkeypatch.setattr(rig.gantry, "_open_link", lambda: (connected.append(1), open_link())[1])

    def restoring():
        assert connected, "restored through the old connection"
        return restore()

    monkeypatch.setattr(rig.gantry._limit_override, "restore", restoring)
    rig.gantry.set_safe_mode(False)
    assert_limits_real(rig, backup)


def test_enabling_motion_again_restores_limits_before_a_relaunch_that_may_fail(rig, backup, monkeypatch):
    limits_off(rig)
    monkeypatch.setattr("laguna.robot.macron.controller.PiGantryConnection", type(rig.conn))
    monkeypatch.setattr(rig.gantry, "_open_link", lambda: False)
    assert rig.gantry.set_safe_mode(False) is False
    assert_limits_real(rig, backup)


# -- through a real FlumeLab (simulated hardware) --------------------------


@pytest.fixture
def lab_rig(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    lab = FlumeLab(simulate=True)
    lab.add("gantry")
    assert lab.connect_all()
    pendant = FakePendant()
    pendant.connect()
    jog = StepJogController(pendant, lab.gantry, 5.0, 30.0, lab=lab)
    jog.update(0.0)
    yield SimpleNamespace(lab=lab, gantry=lab.gantry, pendant=pendant, jog=jog)
    lab.estop()
    lab.disconnect_all()


def test_start_pause_pauses_an_experiment_whose_rig_says_it_is_paused(lab_rig):
    """Its clock is running, so a press means pause, whoever made the older pause (rig, 2026-12-30)."""
    lab = lab_rig.lab
    lab.pause(reason="a script")
    lab.clock.start()
    press(lab_rig, Button.START)
    assert lab.clock.is_paused


@pytest.mark.parametrize("begin", ["start", "experiment"])
def test_a_refused_run_leaves_manual_mode_alone(lab_rig, begin):
    lab = lab_rig.lab
    lab.pause(reason="a script")
    lab_rig.gantry.set_safe_mode(False)
    lab_rig.pendant.turn_axis_knob("X")
    lab_rig.jog.arm()
    press(lab_rig, Button.MACRO_1)
    assert lab_rig.jog.manual
    with pytest.raises(RuntimeError, match="PAUSED"):
        if begin == "start":
            lab.start(duration=60.0)
        else:
            with lab.experiment():
                pass
    assert lab_rig.jog.manual
    assert not lab.clock.is_running


def test_start_pause_pauses_and_resumes_a_running_experiment(lab_rig):
    lab = lab_rig.lab
    lab.start(duration=60.0)
    lab_rig.jog.arm()  # changes nothing for the experiment
    press(lab_rig, Button.START)
    assert lab.safety_state.value == "paused" and lab.clock.is_paused
    press(lab_rig, Button.START)
    assert lab.safety_state.value == "running" and not lab.clock.is_paused
    assert lab.scheduler.is_running


@pytest.mark.parametrize(
    ("buttons", "state"), [([Button.STOP], "stopped"), ([Button.FN, Button.STOP], "estopped")]
)
def test_stop_and_estop_reach_the_whole_lab(lab_rig, buttons, state):
    lab_rig.lab.start(duration=60.0)
    press(lab_rig, *buttons)
    assert lab_rig.lab.safety_state.value == state
    press(lab_rig, Button.START)
    assert lab_rig.lab.safety_state.value == state
    press(lab_rig, Button.RESET)
    assert lab_rig.lab.safety_state.value not in ("stopped", "estopped")
    assert lab_rig.gantry.safe_mode


def test_gantry_is_still_halted_if_the_labs_verb_fails(lab_rig, monkeypatch):
    def broken(**kwargs):
        raise OSError("disk full")

    monkeypatch.setattr(lab_rig.lab, "estop", broken)
    press(lab_rig, Button.FN, Button.STOP)
    monkeypatch.undo()
    assert lab_rig.gantry.halted == "estop"


def test_pendant_actions_reach_the_event_log(lab_rig, tmp_path):
    lab_rig.jog.arm()
    press(lab_rig, Button.STOP)
    log = next(tmp_path.glob("*simulated*.csv")).read_text()
    assert ",joystick,arm," in log and ",joystick,button_stop," in log


@pytest.mark.parametrize("halt", ["pause", "end_run", "estop"])
@pytest.mark.parametrize("first", ["end_run", "estop"])
def test_a_halt_during_rearm_wins(lab_rig, monkeypatch, first, halt):
    lab, gantry = lab_rig.lab, lab_rig.gantry
    getattr(lab, first)()
    real = gantry.rearm

    def rearm():
        ok = real()
        getattr(lab, halt)()
        return ok

    monkeypatch.setattr(gantry, "rearm", rearm)
    assert lab.rearm() is False
    assert lab.safety_state.value in ("stopped", "estopped")
    assert gantry.halted is not None
    monkeypatch.undo()
    assert lab.rearm() is True
    assert lab.safety_state.value == "paused"


def test_start_pause_during_a_resume_pauses_and_the_next_press_resumes(lab_rig, monkeypatch):
    lab = lab_rig.lab
    lab.start(duration=60.0)
    press(lab_rig, Button.START)
    real = lab_rig.gantry.resume

    def pressed_again():
        note = real()
        lab_rig.jog._rig.halt("pause")
        return note

    with monkeypatch.context() as patch:
        patch.setattr(lab_rig.gantry, "resume", pressed_again)
        press(lab_rig, Button.START)
    assert lab.safety_state.value == "paused" and lab.clock.is_paused
    assert lab_rig.gantry.halted == "pause"
    press(lab_rig, Button.START)
    assert lab.safety_state.value == "running" and lab.scheduler.is_running


class _LimitsOff:
    """Stands in for an override that a script switched on."""

    def __init__(self, restorable=True):
        self.active, self.restorable = True, restorable

    def restore(self):
        self.active = not self.restorable
        return self.restorable


def test_an_experiment_block_puts_soft_limits_back(lab_rig, monkeypatch):
    lab_rig.gantry.set_safe_mode(False)
    override = _LimitsOff()
    monkeypatch.setattr(lab_rig.gantry, "_limit_override", override)
    with lab_rig.lab.experiment():
        assert not override.active


def test_an_experiment_block_refused_over_the_gantry_keeps_the_checkpoint(lab_rig, monkeypatch, tmp_path):
    checkpoint = tmp_path / "cp.json"
    checkpoint.write_text('{"events": []}')
    lab_rig.gantry.set_safe_mode(False)
    monkeypatch.setattr(lab_rig.gantry, "_limit_override", _LimitsOff(restorable=False))
    with pytest.raises(RuntimeError, match="soft limits"), lab_rig.lab.experiment(checkpoint_file=str(checkpoint)):
        pass
    assert not lab_rig.lab.clock.is_running
    assert [p.name for p in tmp_path.glob("cp.json*")] == ["cp.json"]


def test_a_relative_limit_backup_is_refused():
    with pytest.raises(ValueError, match="absolute"):
        Rig(gantry_kwargs={"soft_limit_backup_file": "limits.json"})


def test_the_gantry_does_not_resume_while_a_step_runs_with_limits_off(rig, backup, monkeypatch):
    limits_off_by_script = rig.gantry.override_soft_limits
    rig.gantry.set_safe_mode(False)
    limits_off_by_script()
    rig.gantry.pause()
    held, done = threading.Event(), threading.Event()

    def step():
        with rig.gantry.arbiter.hold("a pendant step"):
            held.set()
            done.wait(10)

    thread = threading.Thread(target=step)
    thread.start()
    assert held.wait(2)
    try:
        assert "still paused" in rig.gantry.resume()
        assert set(rig.limits.values()) == {-WIDE, WIDE}, "limits were written during the step"
        assert rig.gantry.halted == "pause"
    finally:
        done.set()
        thread.join(2)
    assert rig.gantry.resume() is None
    assert_limits_real(rig, backup)
