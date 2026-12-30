"""The pendant example never enables motion by itself (laguna#79)."""

import importlib.util
from pathlib import Path
from unittest.mock import MagicMock, call

import pytest
import yaml

PATH = Path(__file__).parents[1] / "examples" / "example_17_pendant_positioning.py"


@pytest.fixture
def example(monkeypatch):
    spec = importlib.util.spec_from_file_location("example_17", PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module.code, "interact", MagicMock())
    return module


@pytest.fixture
def lab():
    lab = MagicMock()
    lab.gantry.safe_mode = True

    def set_safe_mode(enabled):
        lab.gantry.safe_mode = enabled

    lab.gantry.set_safe_mode.side_effect = set_safe_mode
    return lab


def test_motion_is_off_by_default(example):
    assert example.ALLOW_MOTION is False


def test_without_allow_motion_nothing_is_enabled(example, lab):
    example.run(lab, example.ALLOW_MOTION)
    lab.gantry.set_safe_mode.assert_not_called()
    lab.joystick.arm.assert_not_called()
    example.code.interact.assert_called_once()
    lab.disconnect_all.assert_called_once()


@pytest.mark.parametrize("answer", ["", "no", "y", "maybe"])
def test_anything_but_yes_leaves_motion_blocked(example, lab, monkeypatch, answer):
    monkeypatch.setattr("builtins.input", lambda prompt: answer)
    example.run(lab, True)
    lab.gantry.set_safe_mode.assert_not_called()
    lab.joystick.arm.assert_not_called()


def test_yes_arms_and_leaving_blocks_motion_before_disconnecting(example, lab, monkeypatch):
    monkeypatch.setattr("builtins.input", lambda prompt: "yes")
    example.run(lab, True)
    assert [c for c in lab.mock_calls if c in (
        call.gantry.set_safe_mode(False), call.joystick.arm(), call.joystick.disconnect(),
        call.gantry.set_safe_mode(True), call.disconnect_all(),
    )] == [
        call.gantry.set_safe_mode(False), call.joystick.arm(), call.joystick.disconnect(),
        call.gantry.set_safe_mode(True), call.disconnect_all(),
    ]


@pytest.mark.parametrize("where", ["prompt", "arm"])
def test_an_error_still_shuts_down(example, lab, monkeypatch, where):
    monkeypatch.setattr("builtins.input", lambda prompt: "yes")
    (example.code.interact if where == "prompt" else lab.joystick.arm).side_effect = RuntimeError("no")
    with pytest.raises(RuntimeError):
        example.run(lab, True)
    assert lab.gantry.safe_mode is True
    lab.disconnect_all.assert_called_once()


def test_a_failed_connect_goes_no_further(example, lab):
    lab.connect_all.return_value = False
    example.run(lab, True)
    lab.gantry.set_safe_mode.assert_not_called()
    example.code.interact.assert_not_called()
    lab.disconnect_all.assert_called_once()


def test_the_gantry_starts_blocked_whatever_the_config_says(example, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    config = tmp_path / "lab.yaml"
    config.write_text(yaml.safe_dump({
        "gantry": {"transport": "pi_agent", "host": "nowhere.invalid", "ssh_user": "x",
                   "remote_serial_device": "/dev/x", "safe_mode": False},
        "joystick": {"speed_mm_s": 5, "max_speed_mm_s": 100},
    }))
    lab = example.build_lab(str(config))  # builds, never connects
    assert lab.gantry.safe_mode is True
    assert lab.gantry.connection.safe_mode is True
