"""Step jog against a fake pendant and a FakeSnapConnection gantry (laguna#74)."""

import threading

import pytest
from macron_fixtures import FakeSnapConnection

from laguna.joystick import (
    Button,
    DisplayMode,
    FakePendant,
    SpeedKnob,
    StepJogController,
)
from laguna.robot.macron.connection import SnapMotionError
from laguna.robot.macron.controller import GantryController
from laguna.robot.macron.halt import HaltLevel

MOVE_VERBS = ("BMT", "MVT", "BMB", "MVB", "JOG", "SPD")


class Rig:
    """An enabled controller in step mode, X selected, 1 mm steps."""

    def __init__(self, safe_mode=False, bmt_error=None, gantry_kwargs=None, **jog_kwargs):
        self.position = {"A1": 100.0, "A2": 200.0, "A5": 10.0, "A6": 0.0}
        self.release_move = threading.Event()
        self.release_move.set()
        self.conn = _Snap(self, bmt_error)
        self.gantry = GantryController(connection=self.conn, **(gantry_kwargs or {}))
        self.gantry._is_connected = True
        self.gantry._safe_mode = safe_mode
        self.pendant = FakePendant()
        self.pendant.connect()
        self.pendant.turn_axis_knob("X")
        self.jog = StepJogController(self.pendant, self.gantry, speed_mm_s=5.0, max_speed_mm_s=30.0, **jog_kwargs)

    def start(self):
        self.jog.enable()
        self.jog.update(0.0)
        self.press_step()
        return self

    def press_step(self):
        self.pendant.press(Button.STEP)
        self.pendant.release(Button.STEP)
        self.jog.update(0.0)

    def click(self, ticks=1):
        self.pendant.turn_wheel(ticks)
        self.jog.update(0.0)

    def settle(self):
        """Let the move in progress end and have the controller notice."""
        self.release_move.set()
        if self.jog._move is not None:
            self.jog._move._done.wait(2.0)
        self.jog.update(0.0)

    def moves(self):
        return [c for c in self.conn.sent if any(v in c for v in MOVE_VERBS)]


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
            self.rig.position[prefix] = float(args[0])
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
    rig.release_move.clear()
    rig.click()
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


def test_clicks_before_enable_are_dropped():
    rig = Rig()
    rig.pendant.turn_wheel(1)
    rig.start()
    assert rig.moves() == []


def test_nothing_moves_before_enable():
    rig = Rig()
    rig.press_step()
    rig.click()
    assert rig.moves() == []


def test_con_mode_does_not_move(rig):
    rig.pendant.press(Button.CONTINUOUS)
    rig.click()
    assert rig.moves() == []
    assert rig.pendant.displays[-1][0] is DisplayMode.CON


def test_enable_requires_step_to_be_pressed_again(rig):
    rig.jog.enable()
    rig.jog.update(0.0)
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


def test_safe_mode_sends_no_motion_and_disables():
    rig = Rig(safe_mode=True).start()
    rig.click()
    assert rig.moves() == []
    assert not rig.jog.enabled
    assert "safe_mode" in rig.jog.get_status()["last_error"]


def test_halt_disables_and_rearm_does_not_re_enable(rig):
    rig.gantry._halt.trip(HaltLevel.ESTOP, "test estop")
    rig.click()
    assert rig.moves() == []
    assert not rig.jog.enabled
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
def test_interruption_that_came_and_went_between_polls_disables(rig, interrupt):
    interrupt(rig.gantry)
    rig.conn.sent.clear()
    rig.click()
    assert rig.moves() == []
    assert not rig.jog.enabled


def test_failed_re_enable_leaves_nothing_enabled(rig):
    rig.pendant.power_off()
    with pytest.raises(RuntimeError):
        rig.jog.enable()
    rig.pendant.turn_axis_knob("X")  # pendant back on
    rig.jog.update(0.0)
    rig.click()
    assert not rig.jog.enabled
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


def test_refused_move_is_reported_and_disables():
    rig = Rig(bmt_error=SnapMotionError(1, "past soft limit")).start()
    rig.click()
    rig.settle()
    assert not rig.jog.enabled
    assert "soft limit" in rig.jog.get_status()["last_error"]
    rig.jog.update(0.0)  # the loop carries on


def test_busy_gantry_is_reported_and_stays_enabled(rig):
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
    done.set()
    other.join()
    assert rig.moves() == []
    assert rig.jog.enabled


def test_pendant_loss_disables_and_voids_buffered_clicks(rig):
    rig.pendant.turn_wheel(1)
    rig.pendant.power_off()
    rig.jog.update(0.0)
    assert rig.moves() == []
    assert not rig.jog.enabled
    rig.pendant.turn_wheel(1)  # pendant back on
    rig.jog.update(0.0)
    assert rig.moves() == []


def test_display_shows_mode_and_position_in_metres(rig):
    rig.click()
    rig.settle()
    assert rig.pendant.displays[-1] == (DisplayMode.STEP, (0.101, 0.2, 0.01))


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
    assert rig.pendant.displays[-1] == (DisplayMode.STEP, (0.02, 0.03, 0.0))


def test_chosen_speed_is_used_for_the_next_step(rig):
    rig.pendant.turn_axis_knob("A")
    rig.click()
    rig.pendant.turn_axis_knob("X")
    rig.click()
    rig.settle()
    assert rig.moves() == ["A1 SPD 10", "A1 BMT 101"]


def test_speed_bottoms_out_and_enable_restores_the_starting_speed(rig):
    rig.pendant.turn_axis_knob("A")
    for _ in range(9):
        rig.click(-1)
    assert rig.jog.get_status()["speed_mm_s"] == 0.5
    rig.jog.enable()
    assert rig.jog.get_status()["speed_mm_s"] == 5.0


def test_speed_cannot_change_while_disabled(rig):
    rig.jog.disable()
    rig.pendant.turn_axis_knob("A")
    rig.click()
    assert rig.jog.get_status()["speed_mm_s"] == 5.0


def test_starting_speed_may_not_exceed_the_maximum():
    with pytest.raises(ValueError):
        StepJogController(FakePendant(), None, speed_mm_s=40.0, max_speed_mm_s=30.0)
