"""Step jog against a fake pendant and a FakeSnapConnection gantry (laguna#74).

Arming, safety buttons and the soft-limit override are in test_joystick_safety.py.
"""

import threading
import time

import pytest
from macron_fixtures import FakeSnapConnection

from laguna.joystick import (
    Button,
    DisplayMode,
    FakePendant,
    SpeedKnob,
    StepJogController,
    step_jog,
)
from laguna.robot.macron.connection import SnapMotionError
from laguna.robot.macron.controller import GantryController
from laguna.robot.macron.commands import X_AXIS
from laguna.robot.macron.halt import HaltLevel
from laguna.robot.motion_arbiter import MotionArbiter

MOVE_VERBS = ("BMT", "MVT", "BMB", "MVB", "JOG", "SPD")


class Rig:
    """A step-jog controller on a fake gantry; start() arms it and enters manual mode: X, 1 mm."""

    def __init__(self, safe_mode=False, bmt_error=None, gantry_kwargs=None, **jog_kwargs):
        self.limits = {f"{a} {v}": x for a in ("A1", "A2", "A5") for v, x in (("NLT", -5.0), ("PLT", 5000.0))}
        self.limit_error = None
        self.position = {"A1": 100.0, "A2": 200.0, "A5": 10.0, "A6": 0.0}
        self.speeds = {"A1": 40.0, "A2": 40.0, "A5": 40.0}
        self.release_move = threading.Event()
        self.release_move.set()
        self.conn = _Snap(self, bmt_error)
        self.gantry = GantryController(connection=self.conn, arbiter=MotionArbiter(), **(gantry_kwargs or {}))
        self.conn.connect()
        self.gantry._is_connected = True
        self.gantry._safe_mode = safe_mode
        self.pendant = FakePendant()
        self.pendant.connect()
        self.jog = StepJogController(self.pendant, self.gantry, speed_mm_s=5.0, max_speed_mm_s=30.0, **jog_kwargs)

    def start(self):
        self.jog.arm()
        self.pendant.turn_axis_knob("X")
        self.press_manual()
        return self

    def tap(self, button):
        self.pendant.press(button)
        self.pendant.release(button)
        self.jog.update(0.0)

    def press_step(self):
        self.tap(Button.STEP)

    def press_manual(self):
        self.tap(Button.MACRO_1)

    def click(self, ticks=1):
        self.pendant.turn_wheel(ticks)
        self.jog.update(0.0)

    def click_slow(self):
        """Click, and return once the move is on the wire and unfinished."""
        self.release_move.clear()
        before = len(self.conn.sent)
        self.click()
        deadline = time.monotonic() + 2.0
        while not any("MIF" in c for c in self.conn.sent[before:]):
            assert time.monotonic() < deadline
            time.sleep(0.001)

    def settle(self):
        """Let the move in progress end and have the controller notice."""
        self.release_move.set()
        if self.jog._move is not None:
            self.jog._move._done.wait(2.0)
        self.jog.update(0.0)

    def moves(self):
        """Moves and speed changes sent; a verb without a value only reads it."""
        return [c for c in self.conn.sent if any(v in c for v in MOVE_VERBS) and len(c.split()) == 3]


class _Snap(FakeSnapConnection):
    """Answers any command from the rig's positions; records all of them."""

    def __init__(self, rig, bmt_error):
        super().__init__()
        self.rig = rig
        self.bmt_error = bmt_error

    def send(self, command, timeout=None):
        self.sent.append(command)
        prefix, verb, *args = command.split() + [""]
        if verb == "ACP":
            return f"{self.rig.position[prefix]:.6g}"
        if verb == "BMT":
            if self.bmt_error:
                raise self.bmt_error
            target = float(args[0])
            if prefix != "A6" and not self.rig.limits[f"{prefix} NLT"] <= target <= self.rig.limits[f"{prefix} PLT"]:
                raise SnapMotionError(45)  # as the real one, whichever way the move heads
            self.rig.position[prefix] = target
        if verb == "SPD":
            if args[0]:
                self.rig.speeds[prefix] = float(args[0])
            return f"{int(self.rig.speeds[prefix] * 1000) / 1000:.3f}"  # as the real one: cut, not rounded
        if verb in ("NLT", "PLT"):
            if args[0]:
                if self.rig.limit_error:
                    raise self.rig.limit_error
                self.rig.limits[f"{prefix} {verb}"] = float(args[0])
            return f"{self.rig.limits[f'{prefix} {verb}']:.6g}"
        if verb == "MIF":
            return "1" if self.rig.release_move.wait(2.0) else "0"
        return "0"


@pytest.fixture
def rig():
    return Rig().start()


@pytest.mark.parametrize(
    ("speed", "step_mm"),
    [(SpeedKnob.P2, 1), (SpeedKnob.P5, 10), (SpeedKnob.P10, 100), (SpeedKnob.P30, 1000)],
)
def test_one_click_sends_one_absolute_move_of_the_selected_step(rig, speed, step_mm):
    rig.pendant.turn_speed_knob(speed)
    rig.click()
    rig.settle()
    assert rig.moves() == ["A1 SPD 5", f"A1 BMT {100 + step_mm}"]


@pytest.mark.parametrize(
    ("axis", "token", "unit"), [("X", "A1", 15.0), ("Y", "A2", 15.0), ("Z", "A5", 13.5)]
)
def test_step_is_millimetres_on_a_scaled_gantry(axis, token, unit):
    """BMT takes raw controller units, so a 1 mm step must be divided by the scale."""
    offset = 7.0
    rig = Rig(
        gantry_kwargs={
            "mm_per_unit": 15.0,
            "axis_mm_per_unit": {"Z": 13.5},
            "coordinate_offset_mm": {axis: offset},
        }
    ).start()
    raw_before = rig.position[token]
    rig.pendant.turn_axis_knob(axis)
    rig.click()
    rig.settle()
    sent = rig.moves()
    assert float(sent[-1].split()[-1]) == pytest.approx(raw_before + 1 / unit, abs=1e-3)  # BMT carries 6 figures
    assert float(sent[-2].split()[-1]) == pytest.approx(5 / unit, rel=1e-4)
    shown = rig.pendant.displays[-1][1]["XYZ".index(axis)]
    assert shown == pytest.approx((raw_before * unit + offset + 1) / 1000, abs=2e-5)


def test_backward_click_and_inverted_axis():
    rig = Rig(inverted_axes=["X"]).start()
    rig.click(-1)
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 101"


@pytest.mark.parametrize(("axis", "token", "start"), [("Y", "A2", 200), ("Z", "A5", 10)])
def test_axis_knob_selects_the_axis(rig, axis, token, start):
    rig.pendant.turn_axis_knob(axis)
    rig.click()
    rig.settle()
    assert rig.moves()[-1] == f"{token} BMT {start + 1}"


def test_multi_count_report_moves_one_step(rig):
    rig.click(24)
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 101"


def test_several_reports_in_one_poll_move_one_step(rig):
    for _ in range(5):
        rig.pendant.turn_wheel(1)
    rig.jog.update(0.0)
    rig.settle()
    assert [c for c in rig.moves() if "BMT" in c] == ["A1 BMT 101"]


def test_clicks_during_a_move_are_dropped_not_queued(rig):
    rig.click_slow()
    for _ in range(3):
        rig.click()
    rig.pendant.turn_wheel(1)  # still unread when the move ends
    rig.settle()
    rig.jog.update(0.0)
    assert [c for c in rig.moves() if "BMT" in c] == ["A1 BMT 101"]
    rig.click()
    rig.settle()
    assert [c for c in rig.moves() if "BMT" in c][-1] == "A1 BMT 102"


def test_clicks_buffered_while_nobody_polled_are_dropped(rig):
    rig.jog._last_poll -= 10
    rig.click()
    assert rig.moves() == []


def test_clicks_before_arm_are_dropped():
    rig = Rig()
    rig.pendant.turn_wheel(1)
    rig.start()
    assert rig.moves() == []


def test_nothing_moves_before_arm():
    rig = Rig()
    rig.pendant.turn_axis_knob("X")
    rig.press_step()
    rig.click()
    assert rig.moves() == []


def test_con_mode_does_not_move(rig):
    rig.pendant.press(Button.CONTINUOUS)
    rig.click()
    assert rig.moves() == []
    assert rig.pendant.displays[-1][0] is DisplayMode.CON


def test_arming_again_ends_manual_mode(rig):
    rig.pendant.turn_axis_knob(None)
    rig.jog.arm()
    rig.pendant.turn_axis_knob("X")
    rig.click()
    assert rig.moves() == []


@pytest.mark.parametrize(
    "setup",
    [
        lambda p: p.turn_axis_knob(None),
        lambda p: p.turn_speed_knob(SpeedKnob.P60),
        lambda p: p.turn_speed_knob(SpeedKnob.P100),
    ],
)
def test_no_axis_or_no_step_size_does_not_move(rig, setup):
    setup(rig.pendant)
    rig.click()
    assert rig.moves() == []


def test_halt_disarms_and_rearm_does_not_arm(rig):
    rig.gantry._halt.trip(HaltLevel.ESTOP, "test estop")
    rig.click()
    assert rig.moves() == []
    assert not rig.jog.armed
    rig.gantry._halt.clear(HaltLevel.ESTOP)
    rig.click()
    assert rig.moves() == []


@pytest.mark.parametrize(
    "interrupt",
    [
        lambda g: (g.pause(), g.resume()),
        lambda g: (g.stop(), g.rearm(), g.set_safe_mode(False)),
        lambda g: (g.set_safe_mode(True), g.set_safe_mode(False)),
        lambda g: (g.disconnect(), setattr(g, "_is_connected", True)),
    ],
    ids=["pause-resume", "stop-rearm", "safe-mode", "disconnect"],
)
def test_interruption_that_came_and_went_between_polls_ends_manual_mode(rig, interrupt):
    interrupt(rig.gantry)
    rig.conn.sent.clear()
    rig.click()
    assert rig.moves() == []
    assert not rig.jog.manual


def test_failed_re_arm_leaves_nothing_armed(rig):
    rig.pendant.power_off()
    with pytest.raises(RuntimeError):
        rig.jog.arm()
    rig.pendant.turn_axis_knob("X")  # pendant back on
    rig.jog.update(0.0)
    rig.click()
    assert not rig.jog.armed
    assert rig.moves() == []


def test_step_is_measured_from_where_the_axis_is_once_the_gantry_is_held(rig, monkeypatch):
    """Another move finishing just before the hold must not turn a step into a traverse."""
    real_hold = rig.gantry.arbiter.hold

    def hold(*args, **kwargs):
        rig.position["A1"] = 500.0
        return real_hold(*args, **kwargs)

    monkeypatch.setattr(rig.gantry.arbiter, "hold", hold)
    rig.click()
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 501"


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_step_unfenced_rejects_non_finite_distance(rig, bad):
    with pytest.raises(ValueError):
        rig.gantry.step_unfenced("X", bad)


def test_refused_move_is_reported_and_ends_manual_mode():
    rig = Rig(bmt_error=SnapMotionError(1, "past soft limit")).start()
    rig.click()
    rig.settle()
    assert not rig.jog.manual
    assert "soft limit" in rig.jog.get_status()["last_error"]
    rig.jog.update(0.0)  # the loop carries on


def test_another_operation_on_the_gantry_ends_manual_mode_but_not_arming(rig):
    held = threading.Event()
    done = threading.Event()

    def hold():
        with rig.gantry.arbiter.hold("other", timeout_s=0):
            held.set()
            done.wait(2.0)

    other = threading.Thread(target=hold)
    other.start()
    held.wait(2.0)
    rig.conn.sent.clear()
    rig.click()
    assert rig.conn.sent == []  # not even a position read on a busy wire
    rig.press_manual()
    assert not rig.jog.manual
    assert "gantry is busy (other)" in rig.jog.get_status()["last_error"]
    done.set()
    other.join()
    assert rig.moves() == []
    assert rig.jog.armed
    rig.press_manual()
    assert rig.jog.manual


def test_axis_speeds_are_put_back_when_manual_mode_ends(rig):
    """A scripted move without a speed uses whatever the axis was last given."""
    for axis in "XZ":
        rig.pendant.turn_axis_knob(axis)
        rig.click()
        rig.settle()
    assert rig.speeds == {"A1": 5.0, "A2": 40.0, "A5": 5.0}
    rig.press_manual()
    assert rig.speeds == {"A1": 40.0, "A2": 40.0, "A5": 40.0}


@pytest.mark.parametrize("speed", [0.5, 2.0, 20.0, 50.0, 100.0])
def test_axis_speed_is_put_back_although_it_reads_back_cut_short(speed):
    """2 mm/s is 0.13333 raw and reads back as 0.133, 1.995 mm/s (seen on the rig, 2026-12-30)."""
    rig = Rig(gantry_kwargs={"mm_per_unit": 15.0}).start()
    rig.speeds["A1"] = 3.0
    rig.jog._speed = speed
    rig.click()
    rig.settle()
    assert rig.speeds["A1"] == pytest.approx(speed / 15, rel=1e-4)
    rig.press_manual()
    assert rig.speeds["A1"] == 3.0


def test_axis_speeds_are_put_back_only_after_the_step(rig):
    rig.click_slow()
    rig.press_manual()
    assert rig.speeds["A1"] == 5.0
    rig.settle()
    assert rig.speeds["A1"] == 40.0


def test_a_speed_set_by_a_script_since_is_left_alone(rig):
    rig.click()
    rig.settle()
    rig.speeds["A1"] = 12.0
    rig.press_manual()
    assert rig.speeds["A1"] == 12.0


def test_the_experiment_does_not_start_with_the_pendants_speed(rig, monkeypatch):
    rig.click()
    rig.settle()
    monkeypatch.setattr(rig.gantry.cmd, "set_speed", _refuse_speed)
    with pytest.raises(RuntimeError, match="axis speeds"):
        rig.jog.release()
    monkeypatch.undo()
    rig.jog.release()
    assert rig.speeds["A1"] == 40.0


def _refuse_speed(axis, value):
    raise SnapMotionError(5, "no answer")


def test_safe_mode_closed_and_reopened_between_polls_disarms(rig):
    rig.gantry._permission_losses += 1  # what set_safe_mode(True) does
    assert not rig.gantry.safe_mode
    assert not rig.jog.armed
    rig.click()
    assert rig.moves() == []
    rig.press_manual()
    assert not rig.jog.manual


def test_pendant_loss_ends_manual_mode_and_voids_buffered_clicks(rig):
    rig.pendant.turn_wheel(1)
    rig.pendant.power_off()
    rig.jog.update(0.0)
    assert rig.moves() == []
    assert not rig.jog.manual
    rig.pendant.turn_wheel(1)  # pendant back on
    rig.jog.update(0.0)
    assert rig.moves() == []


def test_display_shows_mode_and_position_in_metres(rig):
    rig.click()
    rig.settle()
    assert rig.pendant.displays[-1] == (DisplayMode.STEP, (0.101, 0.2, 0.01), False, 5)


@pytest.mark.parametrize("speed", [0, -1, float("inf"), float("nan")])
def test_speed_must_be_positive_and_finite(speed):
    with pytest.raises(ValueError):
        StepJogController(FakePendant(), None, speed_mm_s=speed, max_speed_mm_s=30.0)


def test_knob_on_a_sets_speed_and_never_moves(rig):
    rig.pendant.turn_axis_knob("A")
    seen = []
    for ticks in [1, 24, 1, 1, -1]:
        rig.click(ticks)
        seen.append(rig.jog.get_status()["speed_mm_s"])
    assert seen == [10.0, 20.0, 30.0, 30.0, 20.0]
    assert rig.moves() == []
    assert rig.pendant.displays[-1] == (DisplayMode.STEP, (0.02, 0.03, 0.0), False, 20)


def test_chosen_speed_is_used_for_the_next_step(rig):
    rig.pendant.turn_axis_knob("A")
    rig.click()
    rig.pendant.turn_axis_knob("X")
    rig.click()
    rig.settle()
    assert rig.moves() == ["A1 SPD 10", "A1 BMT 101"]


def test_speed_bottoms_out_at_the_lowest_rung(rig):
    rig.pendant.turn_axis_knob("A")
    for _ in range(9):
        rig.click(-1)
    assert rig.jog.get_status()["speed_mm_s"] == 0.5


@pytest.mark.parametrize("again", ["pause", "macro-1", "arm"])
def test_chosen_speed_is_kept(rig, monkeypatch, again):
    monkeypatch.setattr(step_jog, "_HALT_SETTLE_S", 0.0)
    rig.pendant.turn_axis_knob("A")
    rig.click()
    rig.pendant.turn_axis_knob("X")
    if again == "pause":
        for _ in range(2):
            rig.tap(Button.START)
            for thread in [*rig.jog._halts, *filter(None, [rig.jog._recovery])]:
                thread.join(5.0)
            rig.jog.update(0.0)
    else:
        rig.press_manual()
        if again == "arm":
            rig.jog.disarm()
            rig.jog.arm()
        rig.press_manual()
    assert rig.jog.manual
    rig.click()
    rig.settle()
    assert rig.moves() == ["A1 SPD 10", "A1 BMT 101"]


def test_speed_cannot_change_while_disarmed(rig):
    rig.jog.disarm()
    rig.pendant.turn_axis_knob("A")
    rig.click()
    assert rig.jog.get_status()["speed_mm_s"] == 5.0


def test_starting_speed_may_not_exceed_the_maximum():
    with pytest.raises(ValueError):
        StepJogController(FakePendant(), None, speed_mm_s=40.0, max_speed_mm_s=30.0)


# -- position on the display -----------------------------------------------


@pytest.fixture
def query_now(monkeypatch):
    monkeypatch.setattr(step_jog, "_POSITION_POLL_S", 0.0)


def shown(rig):
    return rig.pendant.displays[-1][1]


def test_display_follows_the_axis_during_a_step(rig, query_now):
    rig.click_slow()
    rig.position["A1"] = 100.4  # part way
    rig.jog.update(0.0)
    assert shown(rig)[0] == pytest.approx(0.1004)
    rig.settle()


def test_display_shows_where_a_cancelled_step_came_to_rest(rig, query_now):
    rig.click_slow()
    rig.position["A1"] = 100.4
    rig.gantry.pause()
    rig.settle()
    assert shown(rig)[0] == pytest.approx(0.1004)
    rig.position["A1"] = 100.6  # slowed to a stop after the pause returned
    rig.jog.update(0.0)
    assert shown(rig)[0] == pytest.approx(0.1006)


def test_display_follows_moves_made_without_the_pendant(query_now):
    rig = Rig()
    rig.jog.update(0.0)
    assert shown(rig) == pytest.approx((0.1, 0.2, 0.01))  # real, not zeros, before arming
    rig.position["A2"] = 300.0
    for _ in range(3):
        rig.jog.update(0.0)
    assert shown(rig)[1] == pytest.approx(0.3)


def test_position_is_queried_sparsely(rig):
    rig.click_slow()
    rig.conn.sent.clear()
    for _ in range(20):
        rig.jog.update(0.0)
    assert not [c for c in rig.conn.sent if "ACP" in c]
    rig.settle()


def test_no_position_query_while_another_operation_holds_the_gantry(rig, query_now):
    held, done = threading.Event(), threading.Event()

    def hold():
        with rig.gantry.arbiter.hold("scan", timeout_s=0):
            held.set()
            done.wait(2.0)

    other = threading.Thread(target=hold)
    other.start()
    held.wait(2.0)
    rig.conn.sent.clear()
    rig.jog.update(0.0)
    done.set()
    other.join()
    assert rig.conn.sent == []


def test_failed_position_read_does_not_disarm(rig, query_now, monkeypatch):
    def fail(axis):
        raise SnapMotionError(70, "timeout")

    monkeypatch.setattr(rig.gantry.cmd, "get_actual_position", fail)
    rig.jog.update(0.0)
    assert rig.jog.manual


@pytest.mark.parametrize(("ticks", "limit"), [(1, "PLT"), (-1, "NLT")])
def test_step_past_a_soft_limit_is_refused_but_stays_in_manual_mode(rig, ticks, limit):
    rig.limits[f"A1 {limit}"] = 100.0 + 0.5 * ticks
    rig.click(ticks)
    assert rig.moves() == []
    assert rig.jog.manual
    assert "soft limit" in rig.jog.get_status()["last_error"]
    assert rig.pendant.displays[-1][0] is DisplayMode.STEP
    rig.click(-ticks)  # the other way is still open
    rig.settle()
    assert rig.moves()[-1] == f"A1 BMT {100 - ticks}"


@pytest.mark.parametrize("ticks", [1, -1])
@pytest.mark.parametrize("speed", [SpeedKnob.P2, SpeedKnob.P5])  # 1 mm ends outside, 10 mm inside
def test_outside_the_limits_nothing_moves_until_they_are_off(rig, ticks, speed):
    rig.limits["A1 PLT"] = 95.0
    rig.pendant.turn_speed_knob(speed)
    rig.click(ticks)
    assert rig.moves() == []
    assert rig.jog.manual
    assert "Switch the limits off" in rig.jog.get_status()["last_error"]
    rig.limits["A1 PLT"] = 1e5  # off
    rig.click(-1)
    rig.settle()
    assert "BMT" in rig.moves()[-1]


def test_an_axis_resting_on_its_limit_may_step_back_in(rig):
    rig.limits["A1 PLT"] = 99.985  # the position reads back a little past it
    rig.click(-1)
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 99"


def test_screen_is_sent_again_because_the_pendant_draws_over_it(rig, monkeypatch):
    monkeypatch.setattr(step_jog, "_REDRAW_S", 0.0)
    before = len(rig.pendant.displays)
    rig.jog.update(0.0)
    rig.jog.update(0.0)
    assert len(rig.pendant.displays) >= before + 2
    assert rig.pendant.displays[-1][0] is DisplayMode.STEP
    rig.pendant.power_off()
    rig.jog.update(0.0)
    after = len(rig.pendant.displays)
    rig.jog.update(0.0)
    assert len(rig.pendant.displays) == after  # nobody there to see it


def test_feed_number_is_the_speed_only_while_the_wheel_is_live(rig):
    """Macro-1 makes the pendant show F: and this number over the label."""

    def feed():
        rig.jog.update(0.0)
        return rig.pendant.displays[-1][3]

    assert feed() == 5
    rig.jog._speed = 0.5
    assert feed() == 1  # 0 would read as off
    rig.pendant.press(Button.CONTINUOUS)
    assert feed() == 0
    rig.press_step()
    assert feed() == 1
    rig.press_manual()
    assert feed() == 0


def test_label_is_a_bare_percentage_outside_manual_mode(rig):
    rig.gantry.pause()
    rig.jog.update(0.0)
    assert rig.pendant.displays[-1][0] is DisplayMode.PERCENT
    rig.gantry.resume()
    rig.press_step()  # not in manual mode: must not claim STP
    assert rig.pendant.displays[-1][0] is DisplayMode.PERCENT


@pytest.mark.parametrize("halt", ["stop", "estop"])
def test_label_says_reset_after_a_stop_from_anywhere_until_it_is_reset(rig, halt):
    getattr(rig.gantry, halt)()  # not from the pendant
    rig.jog.update(0.0)
    assert rig.pendant.displays[-1][0] is DisplayMode.RESET
    rig.gantry.rearm()
    rig.jog.update(0.0)
    assert rig.pendant.displays[-1][0] is DisplayMode.PERCENT


def test_axes_the_gantry_does_not_have_are_skipped(query_now):
    rig = Rig(gantry_kwargs={"axes": [X_AXIS]}).start()
    for _ in range(4):
        rig.jog.update(0.0)
    assert shown(rig) == pytest.approx((0.1, 0.0, 0.0))
    rig.pendant.turn_axis_knob("Y")
    rig.click()
    assert rig.moves() == []
    rig.pendant.turn_axis_knob("X")
    rig.click()
    rig.settle()
    assert rig.moves()[-1] == "A1 BMT 101"
