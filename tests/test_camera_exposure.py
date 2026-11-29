"""Fixed exposure / white balance for the Pi camera array.

Covers the coordinator side (settings, calibration file, CameraArray wiring,
the ``laguna-picam`` CLI) and the Pi agent against a fake picamera2. No Pi is
contacted.
"""

import importlib.util
import json
import math
import sys
import time
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

from laguna.camera import picam
from laguna.camera.exposure import (
    ExposureControls,
    ExposureSettings,
    compare_controls,
    load_calibration,
    save_calibration,
)
from laguna.camera.network import CalibrationResult, CameraArray, CaptureResult

AGENT_PATH = Path(__file__).resolve().parents[1] / "src" / "laguna" / "camera" / "agent.py"

C1 = ExposureControls(8000, 2.0, (1.9, 1.6))
C2 = ExposureControls(9000, 1.5, (2.0, 1.5))


def _load_agent():
    spec = importlib.util.spec_from_file_location("laguna_camera_agent_under_test", AGENT_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _FakeEventLog:
    def __init__(self):
        self.rows = []

    def log(self, runtime_s, subsystem, action, result="ok", notes=""):
        self.rows.append((subsystem, action, result, notes))


class _FakeClock:
    def elapsed(self):
        return 1.0


# --------------------------------------------------------------------------- #
# ExposureControls / compare_controls
# --------------------------------------------------------------------------- #


class TestExposureControls:
    @pytest.mark.parametrize(
        "kwargs",
        [
            dict(exposure_time_us=0, analogue_gain=1.0, awb_gains=(1, 1)),
            dict(exposure_time_us=20_000_000, analogue_gain=1.0, awb_gains=(1, 1)),
            dict(exposure_time_us=8000, analogue_gain=0.5, awb_gains=(1, 1)),
            dict(exposure_time_us=8000, analogue_gain=1.0, awb_gains=(0, 1)),
            dict(exposure_time_us=8000, analogue_gain=1.0, awb_gains=(1,)),
            dict(exposure_time_us=float("nan"), analogue_gain=1.0, awb_gains=(1, 1)),
            dict(exposure_time_us=8000, analogue_gain=True, awb_gains=(1, 1)),
        ],
    )
    def test_rejects_out_of_range(self, kwargs):
        with pytest.raises(ValueError):
            ExposureControls(**kwargs)

    def test_from_dict_roundtrip(self):
        assert ExposureControls.from_dict(C1.to_dict()) == C1

    def test_from_dict_names_missing_keys(self):
        with pytest.raises(ValueError, match="analogue_gain"):
            ExposureControls.from_dict({"exposure_time_us": 8000, "awb_gains": [1, 1]})

    def test_from_dict_rejects_three_gains(self):
        with pytest.raises(ValueError, match="awb_gains"):
            ExposureControls.from_dict(
                {"exposure_time_us": 8000, "analogue_gain": 1, "awb_gains": [1, 1, 1]}
            )


class TestCompareControls:
    def test_match_within_tolerance(self):
        assert compare_controls(C1, 8100, 2.02, [1.9, 1.62]) is None

    def test_reports_each_difference(self):
        msg = compare_controls(C1, 16000, 2.0, [1.9, 1.6])
        assert "exposure_time_us" in msg and "analogue_gain" not in msg

    def test_missing_metadata_is_a_difference(self):
        assert "not reported" in compare_controls(C1, None, 2.0, [1.9, 1.6])
        assert "colour_gain" in compare_controls(C1, 8000, 2.0, None)


# --------------------------------------------------------------------------- #
# ExposureSettings
# --------------------------------------------------------------------------- #


class TestExposureSettings:
    def test_default_is_auto_and_unlocked(self):
        s = ExposureSettings.from_config(None)
        assert s.mode == "auto" and not s.locked
        assert s.controls_for("any.local") is None

    def test_unknown_mode_rejected(self):
        with pytest.raises(ValueError, match="mode"):
            ExposureSettings.from_config({"mode": "semi"})

    def test_manual_global_with_per_host_override(self):
        s = ExposureSettings.from_config(
            {
                "mode": "manual",
                "exposure_time_us": 8000,
                "analogue_gain": 2.0,
                "awb_gains": [1.9, 1.6],
                "per_host": {"pi2.local": {"exposure_time_us": 12000}},
            }
        )
        assert s.controls_for("pi1.local") == C1
        assert s.controls_for("pi2.local") == ExposureControls(12000, 2.0, (1.9, 1.6))

    def test_manual_needs_values(self):
        with pytest.raises(ValueError, match="manual"):
            ExposureSettings.from_config({"mode": "manual"})

    def test_calibrated_requires_file_setting(self):
        with pytest.raises(ValueError, match="calibration_file"):
            ExposureSettings.from_config({"mode": "calibrated"})

    def test_calibrated_missing_file_raises_with_hint(self, tmp_path):
        with pytest.raises(ValueError, match="calibrate"):
            ExposureSettings.from_config(
                {"mode": "calibrated", "calibration_file": str(tmp_path / "nope.json")}
            )

    def test_calibrated_loads_file(self, tmp_path):
        f = save_calibration(tmp_path / "cal.json", {"pi1.local": C1})
        s = ExposureSettings.from_config({"mode": "calibrated", "calibration_file": str(f)})
        assert s.controls_for("pi1.local") == C1

    def test_locked_mode_never_falls_back_to_auto_for_a_host(self, tmp_path):
        f = save_calibration(tmp_path / "cal.json", {"pi1.local": C1})
        s = ExposureSettings.from_config({"mode": "calibrated", "calibration_file": str(f)})
        with pytest.raises(KeyError):
            s.controls_for("pi2.local")
        with pytest.raises(ValueError, match="pi2.local"):
            s.validate_hosts(["pi1.local", "pi2.local"])


# --------------------------------------------------------------------------- #
# Calibration file
# --------------------------------------------------------------------------- #


class TestCalibrationFile:
    def test_roundtrip(self, tmp_path):
        f = save_calibration(tmp_path / "cal.json", {"a": C1, "b": C2}, notes={"warmup_s": 5})
        assert load_calibration(f) == {"a": C1, "b": C2}
        assert json.loads(f.read_text())["notes"] == {"warmup_s": 5}

    def test_refuses_to_overwrite_existing(self, tmp_path):
        f = save_calibration(tmp_path / "cal.json", {"a": C1})
        before = f.read_text()
        with pytest.raises(FileExistsError):
            save_calibration(f, {"a": C2})
        assert f.read_text() == before

    def test_overwrite_replaces_and_keeps_the_old_file_as_a_backup(self, tmp_path):
        f = save_calibration(tmp_path / "cal.json", {"a": C1})
        save_calibration(f, {"a": C2}, overwrite=True)
        assert load_calibration(f) == {"a": C2}
        names = sorted(p.name for p in tmp_path.iterdir())
        assert names[0] == "cal.json" and len(names) == 2 and names[1].endswith(".bak")
        assert load_calibration(tmp_path / names[1]) == {"a": C1}  # no temp files left over

    def test_two_overwrites_in_one_second_keep_both_backups(self, tmp_path):
        f = save_calibration(tmp_path / "cal.json", {"a": C1})
        save_calibration(f, {"a": C2}, overwrite=True)
        save_calibration(f, {"a": C1}, overwrite=True)
        assert len(list(tmp_path.glob("cal.json.*.bak"))) == 2

    def test_exclusive_create_does_not_clobber_a_file_that_appears_late(self, tmp_path, monkeypatch):
        """A writer that passed the exists() check must still lose the race."""
        target = tmp_path / "cal.json"
        real_exists = Path.exists

        def racing_exists(self):
            if self == target:
                target.write_text("someone else's calibration")
                monkeypatch.setattr(Path, "exists", real_exists)
                return False  # the stale answer the racing writer saw
            return real_exists(self)

        monkeypatch.setattr(Path, "exists", racing_exists)
        with pytest.raises(FileExistsError):
            save_calibration(target, {"a": C1})
        assert target.read_text() == "someone else's calibration"
        assert [p.name for p in tmp_path.iterdir()] == ["cal.json"]

    def test_empty_calibration_refused(self, tmp_path):
        with pytest.raises(ValueError):
            save_calibration(tmp_path / "cal.json", {})

    @pytest.mark.parametrize(
        "text", ["not json", "[]", '{"format": 99, "hosts": {}}', '{"format": 1, "hosts": {}}']
    )
    def test_bad_files_rejected(self, tmp_path, text):
        f = tmp_path / "cal.json"
        f.write_text(text)
        with pytest.raises(ValueError):
            load_calibration(f)

    def test_invalid_entry_names_the_host(self, tmp_path):
        f = tmp_path / "cal.json"
        f.write_text(json.dumps({"format": 1, "hosts": {"pi9": {"exposure_time_us": 1}}}))
        with pytest.raises(ValueError, match="pi9"):
            load_calibration(f)


# --------------------------------------------------------------------------- #
# CameraArray wiring
# --------------------------------------------------------------------------- #


def _array(mode_cfg=None, hosts=("pi1.local",)):
    return CameraArray(
        hosts=list(hosts), exposure=ExposureSettings.from_config(mode_cfg) if mode_cfg else None
    )


MANUAL_VALUES = {"exposure_time_us": 8000, "analogue_gain": 2.0, "awb_gains": [1.9, 1.6]}
MANUAL = {"mode": "manual", **MANUAL_VALUES}


def _agent_ok(**extra):
    base = {
        "filename": "/tmp/x.jpg",
        "target_time": 1.0,
        "capture_time_mid": 1.0,
        "capture_duration_ms": 10.0,
        "latency_ms": 0.0,
        "exposure_mode": "locked",
        "exposure_time_us": 8000,
        "analogue_gain": 2.0,
        "colour_gains": [1.9, 1.6],
    }
    base.update(extra)
    return base


class TestCameraArrayExposure:
    def test_default_sends_no_controls(self, monkeypatch):
        arr = _array()
        seen = {}
        monkeypatch.setattr(
            arr, "_exec_agent",
            lambda h, a, t: (seen.setdefault("args", a), ({"filename": "f", "exposure_mode": "auto"}, None))[1],
        )  # fmt: skip
        r = arr._run_capture_on_host("pi1.local", 1.0)
        assert r.success and "--controls" not in seen["args"] and r.exposure_warning is None

    def test_locked_sends_controls_and_accepts_matching_frame(self, monkeypatch):
        arr = _array(MANUAL)
        seen = {}

        def fake(h, a, t):
            seen["args"] = a
            return _agent_ok(), None

        monkeypatch.setattr(arr, "_exec_agent", fake)
        r = arr._run_capture_on_host("pi1.local", 1.0)
        assert "--controls" in seen["args"] and "8000" in seen["args"]
        assert r.success and r.exposure_warning is None
        assert (r.exposure_time_us, r.analogue_gain, r.colour_gains) == (8000, 2.0, [1.9, 1.6])

    def test_locked_flags_a_frame_that_differs(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(arr, "_exec_agent", lambda *a: (_agent_ok(exposure_time_us=30000), None))
        r = arr._run_capture_on_host("pi1.local", 1.0)
        assert r.success and "exposure_time_us" in r.exposure_warning

    def test_locked_flags_an_agent_that_captured_in_auto(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(arr, "_exec_agent", lambda *a: (_agent_ok(exposure_mode="auto"), None))
        assert "auto" in arr._run_capture_on_host("pi1.local", 1.0).exposure_warning

    def test_locked_host_without_controls_is_refused_not_captured(self, monkeypatch):
        arr = _array(
            {"mode": "manual", "per_host": {"pi1.local": MANUAL_VALUES}}, hosts=("pi1.local",)
        )
        monkeypatch.setattr(
            arr, "_exec_agent", lambda *a: pytest.fail("must not reach the Pi without controls")
        )
        r = arr._run_capture_on_host("stranger.local", 1.0)
        assert not r.success and "stranger.local" in r.error

    def test_construction_fails_if_a_host_lacks_calibration(self, tmp_path):
        f = save_calibration(tmp_path / "cal.json", {"pi1.local": C1})
        s = ExposureSettings.from_config({"mode": "calibrated", "calibration_file": str(f)})
        with pytest.raises(ValueError, match="pi2.local"):
            CameraArray(hosts=["pi1.local", "pi2.local"], exposure=s)

    def test_from_config_reads_exposure_section(self, tmp_path):
        from laguna.config import Config

        cfg_file = tmp_path / "c.yaml"
        cfg_file.write_text(
            "pi_cameras:\n  hosts: [a.local]\n  exposure:\n    mode: manual\n"
            "    exposure_time_us: 8000\n    analogue_gain: 2.0\n    awb_gains: [1.9, 1.6]\n"
        )
        arr = CameraArray.from_config(Config(str(cfg_file)))
        assert arr.exposure.mode == "manual"
        assert arr.get_status()["exposure_mode"] == "manual"

    def test_per_host_typo_is_an_error_not_silently_global(self):
        with pytest.raises(ValueError, match="pi2.locl"):
            CameraArray(
                hosts=["pi1.local", "pi2.local"],
                exposure=ExposureSettings.from_config(
                    {**MANUAL, "per_host": {"pi2.locl": {"exposure_time_us": 12000}}}
                ),
            )

    def test_locked_mode_defaults_to_a_longer_lead_time(self, monkeypatch):
        leads = {}
        for name, cfg in (("auto", None), ("locked", MANUAL)):
            arr = _array(cfg)
            monkeypatch.setattr(arr, "_measure_offsets", lambda: {})
            seen = []
            monkeypatch.setattr(
                arr, "_run_capture_on_host",
                lambda host, target, timeout=60.0, seen=seen: (
                    seen.append(target - time.time()) or CaptureResult(hostname=host, success=True)
                ),
            )
            arr.trigger_capture()
            leads[name] = seen[0]
        assert leads["locked"] > 8 and leads["auto"] < 6

    def test_explicit_lead_time_still_wins_in_locked_mode(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(arr, "_measure_offsets", lambda: {})
        seen = []
        monkeypatch.setattr(
            arr, "_run_capture_on_host",
            lambda host, target, timeout=60.0: (
                seen.append(target - time.time()) or CaptureResult(hostname=host, success=True)
            ),
        )
        arr.trigger_capture(lead_time=2.0)
        assert seen[0] < 3

    def test_late_locked_capture_is_flagged_but_kept(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(arr, "_exec_agent", lambda *a: (_agent_ok(latency_ms=900.0), None))
        r = arr._run_capture_on_host("pi1.local", 1.0)
        assert r.success and "900" in r.timing_warning and "late" in r.timing_warning

    def test_early_locked_capture_is_flagged_too(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(arr, "_exec_agent", lambda *a: (_agent_ok(latency_ms=-120.0), None))
        r = arr._run_capture_on_host("pi1.local", 1.0)
        assert r.success and "early" in r.timing_warning

    def test_timing_window_is_half_a_frame_plus_slack(self, monkeypatch):
        """A 66.7 ms frame allows about +/-83 ms; the retest's -89 ms is outside it."""
        arr = _array(MANUAL)
        for latency, flagged in ((-60.0, False), (80.0, False), (-89.0, True), (90.0, True)):
            monkeypatch.setattr(
                arr, "_exec_agent",
                lambda *a, latency=latency: (
                    _agent_ok(latency_ms=latency, frame_duration_us=66667.0), None),
            )  # fmt: skip
            r = arr._run_capture_on_host("pi1.local", 1.0)
            assert (r.timing_warning is not None) is flagged, latency

    def test_longer_frames_get_a_proportionally_wider_window(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(
            arr, "_exec_agent",
            lambda *a: (_agent_ok(latency_ms=900.0, frame_duration_us=2_100_000.0), None),
        )  # fmt: skip
        assert arr._run_capture_on_host("pi1.local", 1.0).timing_warning is None

    def test_on_time_locked_capture_has_no_timing_warning(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(arr, "_exec_agent", lambda *a: (_agent_ok(latency_ms=5.0), None))
        assert arr._run_capture_on_host("pi1.local", 1.0).timing_warning is None

    def test_auto_mode_latency_is_not_flagged(self, monkeypatch):
        """Auto mode's latency includes camera start-up and has always been large."""
        arr = _array()
        monkeypatch.setattr(
            arr, "_exec_agent",
            lambda *a: ({"filename": "f", "exposure_mode": "auto", "latency_ms": 900.0}, None),
        )  # fmt: skip
        assert arr._run_capture_on_host("pi1.local", 1.0).timing_warning is None

    def test_fetch_images_logs_exposure_and_mismatch(self, monkeypatch, tmp_path):
        arr = _array(MANUAL)
        log = _FakeEventLog()
        arr.attach_event_log(log, _FakeClock())

        class _Sftp:
            def stat(self, remote):
                return SimpleNamespace(st_size=1)  # matches the one byte get() writes

            def get(self, remote, local):
                Path(local).write_bytes(b"x")

            def remove(self, remote):
                pass

            def close(self):
                pass

        class _Client:
            def open_sftp(self):
                return _Sftp()

            def close(self):
                pass

        monkeypatch.setattr(arr, "_connect", lambda h: _Client())
        res = CaptureResult(
            hostname="pi1.local", success=True, filename="/tmp/c.jpg", exposure_mode="locked",
            exposure_time_us=30000, analogue_gain=2.0, colour_gains=[1.9, 1.6],
            exposure_warning="exposure_time_us 30000 != 8000",
        )  # fmt: skip
        arr.fetch_images([res], tmp_path)
        actions = [row[1] for row in log.rows]
        assert actions == ["exposure_mismatch", "capture"]
        assert "exposure_time_us=30000" in log.rows[1][3]
        assert "colour_gains=1.9,1.6" in log.rows[1][3]
        # host=, file=, remote=, detail= — no stray spaces inside a value
        assert log.rows[0][3].count(" ") == 3
        assert f"file={tmp_path / 'pi1.local'}" in log.rows[0][3]  # the local path, not the Pi's
        assert "remote=/tmp/c.jpg" in log.rows[0][3]

    def test_mismatch_and_late_warnings_survive_a_failed_fetch(self, monkeypatch, tmp_path):
        arr = _array(MANUAL)
        log = _FakeEventLog()
        arr.attach_event_log(log, _FakeClock())

        def broken(host):
            raise OSError("sftp down")

        monkeypatch.setattr(arr, "_connect", broken)
        res = CaptureResult(
            hostname="pi1.local", success=True, filename="/tmp/c.jpg", exposure_mode="locked",
            exposure_warning="exposure_time_us 30000 != 8000", timing_warning="captured 900 ms late",
        )  # fmt: skip
        assert arr.fetch_images([res], tmp_path) == {}
        assert [row[1] for row in log.rows] == ["exposure_mismatch", "capture_off_target"]
        # the warning names where the frame will be locally, and where it still is on the Pi
        assert f"file={tmp_path / 'pi1.local'}" in log.rows[0][3]
        assert "remote=/tmp/c.jpg" in log.rows[0][3]

    def test_capture_rows_always_carry_the_exposure_mode(self, monkeypatch, tmp_path):
        arr = _array(MANUAL)
        log = _FakeEventLog()
        arr.attach_event_log(log, _FakeClock())

        class _Sftp:
            def stat(self, remote):
                return SimpleNamespace(st_size=1)  # matches the one byte get() writes

            def get(self, remote, local):
                Path(local).write_bytes(b"x")

            def remove(self, remote):
                pass

            def close(self):
                pass

        class _Client:
            def open_sftp(self):
                return _Sftp()

            def close(self):
                pass

        monkeypatch.setattr(arr, "_connect", lambda h: _Client())
        # locked, but the camera reported no values — must be visible, not blank
        res = CaptureResult(hostname="pi1.local", success=True, filename="/tmp/c.jpg",
                            exposure_mode="locked")  # fmt: skip
        arr.fetch_images([res], tmp_path)
        assert "exposure_mode=locked" in log.rows[0][3]

    def test_log_exposure_settings_locked_and_auto(self):
        log = _FakeEventLog()
        locked = _array(MANUAL)
        locked.attach_event_log(log, _FakeClock())
        locked.log_exposure_settings()
        assert log.rows[0][1] == "exposure_settings"
        assert "mode=manual" in log.rows[0][3] and "exposure_time_us=8000" in log.rows[0][3]

        log2 = _FakeEventLog()
        auto = _array()
        auto.attach_event_log(log2, _FakeClock())
        auto.log_exposure_settings()
        assert "mode=auto" in log2.rows[0][3]

    def test_timing_source_is_carried_to_the_result(self, monkeypatch):
        arr = _array(MANUAL)
        monkeypatch.setattr(
            arr, "_exec_agent", lambda *a: (_agent_ok(timing_source="sensor"), None)
        )
        assert arr._run_capture_on_host("pi1.local", 1.0).timing_source == "sensor"

    def _preview_array(self, monkeypatch, remote_size, local_bytes=b"jpg"):
        arr = _array()
        removed = []

        class _Sftp:
            def stat(self, remote):
                return SimpleNamespace(st_size=remote_size)

            def get(self, remote, local):
                Path(local).write_bytes(local_bytes)

            def remove(self, remote):
                removed.append(remote)

            def close(self):
                pass

        class _Client:
            def open_sftp(self):
                return _Sftp()

            def close(self):
                pass

        monkeypatch.setattr(arr, "_connect", lambda h: _Client())
        return arr, removed

    def test_calibration_preview_is_removed_from_the_pi_after_a_verified_fetch(
        self, monkeypatch, tmp_path
    ):
        arr, removed = self._preview_array(monkeypatch, remote_size=3)
        res = {"pi1.local": CalibrationResult(hostname="pi1.local", success=True, controls=C1,
                                              filename="/tmp/laguna_captures/calibration_x.jpg")}  # fmt: skip
        arr.fetch_calibration_previews(res, tmp_path)
        assert res["pi1.local"].local_preview.read_bytes() == b"jpg"
        assert removed == ["/tmp/laguna_captures/calibration_x.jpg"]

    def test_short_preview_download_keeps_the_pi_copy(self, monkeypatch, tmp_path):
        arr, removed = self._preview_array(monkeypatch, remote_size=999)
        res = {"pi1.local": CalibrationResult(hostname="pi1.local", success=True, controls=C1,
                                              filename="/tmp/laguna_captures/calibration_x.jpg")}  # fmt: skip
        arr.fetch_calibration_previews(res, tmp_path)
        assert res["pi1.local"].local_preview is None and removed == []

    def test_calibrate_passes_at_limit_through(self, monkeypatch):
        arr = _array()
        monkeypatch.setattr(
            arr, "_exec_agent",
            lambda *a, **k: ({"exposure_time_us": 8000, "analogue_gain": 2.0,
                              "colour_gains": [1.9, 1.6], "converged": True,
                              "at_limit": ["gain 16 is at the sensor maximum (16)"]}, None),
        )  # fmt: skip
        assert arr.calibrate()["pi1.local"].at_limit == ["gain 16 is at the sensor maximum (16)"]

    def test_calibrate_collects_per_host_results(self, monkeypatch):
        arr = _array(hosts=("a.local", "b.local"))

        def fake(host, args, timeout):
            assert args.startswith("calibrate ") and "--warmup-s 5.000" in args
            if host == "b.local":
                return None, "SSH connect: refused"
            return {"exposure_time_us": 8000, "analogue_gain": 2.0, "colour_gains": [1.9, 1.6],
                    "converged": True, "spread": 0.01, "filename": "/tmp/p.jpg"}, None  # fmt: skip

        monkeypatch.setattr(arr, "_exec_agent", fake)
        res = arr.calibrate()
        assert res["a.local"].success and res["a.local"].controls == C1 and res["a.local"].converged
        assert not res["b.local"].success and "refused" in res["b.local"].error

    def test_calibrate_rejects_nonsense_from_agent(self, monkeypatch):
        arr = _array()
        monkeypatch.setattr(
            arr, "_exec_agent",
            lambda *a, **k: ({"exposure_time_us": 0, "analogue_gain": 2.0, "colour_gains": [1, 1]}, None),
        )  # fmt: skip
        assert not arr.calibrate()["pi1.local"].success

    def test_simulated_calibrate_does_not_pretend(self):
        arr = CameraArray(hosts=["pi1.local"], simulated=True)
        res = arr.calibrate()["pi1.local"]
        assert not res.success and "simulated" in res.error

    def test_simulated_capture_log_unchanged_in_locked_mode(self, tmp_path):
        arr = CameraArray(
            hosts=["pi1.local"], simulated=True, exposure=ExposureSettings.from_config(MANUAL)
        )
        log = _FakeEventLog()
        arr.attach_event_log(log, _FakeClock())
        paths = arr.fetch_images(arr.trigger_capture(), tmp_path)
        assert log.rows == [("pi_cameras", "capture", "ok", f"host=pi1.local file={paths['pi1.local']}")]
        assert math.isnan(arr.trigger_capture()[0].latency_ms)


# --------------------------------------------------------------------------- #
# Clock offset measurement
# --------------------------------------------------------------------------- #


class _ClockProbe:
    """A fake Pi running the persistent clock loop.

    ``delays`` holds, per request, how long the Pi takes to answer; the Pi's
    clock is read when it answers, like the real loop. The first request pays
    interpreter start-up.
    """

    def __init__(self, skew_s, delays):
        self.skew_s = skew_s
        self.delays = list(delays)
        self.closed = False
        self.channel = SimpleNamespace(settimeout=lambda t: None)

    # paramiko-style (stdin, stdout, stderr) triple
    def exec_command(self, cmd):
        assert "sys.stdin" in cmd  # the persistent loop, not a per-sample python start
        return self, self, None

    def write(self, text):
        pass

    def flush(self):
        pass

    def readline(self):
        time.sleep(self.delays.pop(0))
        return f"{time.time() + self.skew_s!r}\n"

    def close(self):
        self.closed = True


class TestClockOffset:
    def test_offset_uses_the_fastest_round_trip_and_ignores_startup(self, monkeypatch):
        arr = _array()
        # start-up (0.3 s) then slow, slow, fast, ... samples
        probe = _ClockProbe(skew_s=0.5, delays=[0.3, 0.08, 0.08] + [0.0] * 6)
        monkeypatch.setattr(arr, "_connect", lambda h: probe)
        offset, rtt = arr._measure_clock_offset("pi1.local")
        assert offset == pytest.approx(0.5, abs=0.01)
        assert rtt < 0.02 and probe.closed

    def test_the_old_one_shot_method_would_have_been_biased(self):
        """Documents the bug: a clock read after a slow start looks offset by ~start-up/2."""
        startup = 0.12
        t_before = time.time()
        time.sleep(startup)
        remote_time = time.time()  # true skew is zero
        rtt = time.time() - t_before
        assert remote_time - (t_before + rtt / 2) > 0.05

    def test_check_clock_sync_and_measure_offsets_share_the_probe(self, monkeypatch):
        arr = _array(hosts=("a.local", "b.local"))
        skews = {"a.local": 0.25, "b.local": -0.1}
        monkeypatch.setattr(
            arr, "_connect", lambda h: _ClockProbe(skews[h], [0.0] * 9)
        )
        for fn in (arr.check_clock_sync, arr._measure_offsets):
            got = fn()
            assert got["a.local"] == pytest.approx(0.25, abs=0.01)
            assert got["b.local"] == pytest.approx(-0.1, abs=0.01)

    def test_failure_is_nan_not_an_exception(self, monkeypatch):
        arr = _array()
        monkeypatch.setattr(arr, "_connect", lambda h: (_ for _ in ()).throw(OSError("down")))
        assert math.isnan(arr.check_clock_sync()["pi1.local"])
        assert math.isnan(arr._measure_offsets()["pi1.local"])

    def test_probe_that_closes_without_replying_is_a_failure(self, monkeypatch):
        arr = _array()
        probe = _ClockProbe(0.0, [0.0] * 9)
        probe.readline = lambda: ""
        monkeypatch.setattr(arr, "_connect", lambda h: probe)
        assert math.isnan(arr._measure_offsets()["pi1.local"])
        assert probe.closed


# --------------------------------------------------------------------------- #
# Pi agent, against a fake picamera2
# --------------------------------------------------------------------------- #


class _FakePicamera2:
    instances = []

    def __init__(self):
        self.calls = []
        self.controls = {}
        self.closed = False
        self.flush_args = []
        self.metadata = {"ExposureTime": 8000, "AnalogueGain": 2.0, "ColourGains": (1.9, 1.6)}
        _FakePicamera2.instances.append(self)

    def create_still_configuration(self):
        return {"still": True}

    def configure(self, cfg):
        self.calls.append("configure")

    def set_controls(self, controls):
        self.controls.update(controls)
        self.calls.append("set_controls")

    def start(self):
        self.calls.append("start")

    def stop(self):
        self.calls.append("stop")

    def close(self):
        self.closed = True

    def capture_metadata(self):
        self.calls.append("capture_metadata")
        return dict(self.metadata)

    def capture_request(self, flush=None):
        self.flush_args.append(flush)
        outer = self

        class _Req:
            def save(self, stream, filename):
                Path(filename).write_bytes(b"jpg")
                outer.calls.append("save")

            def get_metadata(self):
                return dict(outer.metadata)

            def release(self):
                outer.calls.append("release")

        return _Req()


@pytest.fixture
def agent(monkeypatch):
    _FakePicamera2.instances = []
    fake = types.ModuleType("picamera2")
    fake.Picamera2 = _FakePicamera2
    monkeypatch.setitem(sys.modules, "picamera2", fake)
    mod = _load_agent()
    monkeypatch.setattr(mod.time, "sleep", lambda s: None)
    monkeypatch.setattr(mod, "CALIBRATION_WINDOW_S", 0.0)
    return mod


CONTROLS = {"exposure_time_us": 8000, "analogue_gain": 2.0, "awb_gains": [1.9, 1.6]}


class TestAgentLocked:
    def test_disables_ae_awb_and_applies_values_before_capture(self, agent, tmp_path):
        out = agent.capture_at_time(agent.time.time() + 30, str(tmp_path), CONTROLS)
        cam = _FakePicamera2.instances[0]
        assert cam.controls["AeEnable"] is False and cam.controls["AwbEnable"] is False
        assert cam.controls["ExposureTime"] == 8000 and cam.controls["AnalogueGain"] == 2.0
        assert cam.controls["ColourGains"] == (1.9, 1.6)
        # settle frames are discarded between starting and capturing
        assert cam.calls.index("start") < cam.calls.index("capture_metadata") < cam.calls.index("save")
        assert cam.calls.count("capture_metadata") == agent.MIN_SETTLE_FRAMES
        assert cam.closed and (tmp_path / Path(out["filename"]).name).exists()
        assert out["exposure_mode"] == "locked"
        assert (out["exposure_time_us"], out["analogue_gain"]) == (8000, 2.0)
        assert out["colour_gains"] == [1.9, 1.6]

    def test_frame_duration_limit_covers_the_requested_exposure(self, agent, tmp_path):
        long_exposure = dict(CONTROLS, exposure_time_us=2_000_000)
        # the fake camera never reports 2 s, so settling ends at the (near) target
        agent.capture_at_time(agent.time.time() + 0.05, str(tmp_path), long_exposure)
        lo, hi = _FakePicamera2.instances[0].controls["FrameDurationLimits"]
        assert lo < hi and hi >= 2_000_000

    def test_settling_waits_until_the_camera_reports_the_values(self, agent, tmp_path, monkeypatch):
        reported = iter([30000, 30000, 30000, 30000, 8000] + [8000] * 20)

        def md(self):
            self.calls.append("capture_metadata")
            return {"ExposureTime": next(reported), "AnalogueGain": 2.0, "ColourGains": (1.9, 1.6)}

        monkeypatch.setattr(_FakePicamera2, "capture_metadata", md)
        out = agent.capture_at_time(agent.time.time() + 30, str(tmp_path), CONTROLS)
        # discards frames until the values land — not a fixed count
        assert _FakePicamera2.instances[0].calls.count("capture_metadata") == 5
        assert out["exposure_time_us"] == 8000

    def test_settling_never_runs_past_the_target_time(self, agent, tmp_path, monkeypatch):
        """If the values never land, capture at the target anyway — reported honestly."""
        orig = _FakePicamera2.__init__

        def init(self):
            orig(self)
            self.metadata["ExposureTime"] = 30000  # camera never reaches what was asked

        monkeypatch.setattr(_FakePicamera2, "__init__", init)
        target = agent.time.time() + 0.05
        out = agent.capture_at_time(target, str(tmp_path), CONTROLS)
        assert "error" not in out and out["exposure_time_us"] == 30000  # not hidden
        assert out["latency_ms"] < 500  # did not keep settling long past the target

    def test_reports_what_the_camera_actually_used(self, agent, tmp_path, monkeypatch):
        orig = _FakePicamera2.__init__

        def init(self):
            orig(self)
            self.metadata["ExposureTime"] = 30000

        monkeypatch.setattr(_FakePicamera2, "__init__", init)
        assert agent.capture_at_time(agent.time.time(), str(tmp_path), CONTROLS)["exposure_time_us"] == 30000

    def test_refuses_rather_than_capturing_in_auto_without_picamera2(self, agent, tmp_path, monkeypatch):
        monkeypatch.setitem(sys.modules, "picamera2", None)  # import raises ImportError
        picamzero = types.ModuleType("picamzero")
        picamzero.Camera = lambda: pytest.fail("must not fall back to the auto-exposure camera")
        monkeypatch.setitem(sys.modules, "picamzero", picamzero)
        out = agent.capture_at_time(agent.time.time(), str(tmp_path), CONTROLS)
        assert "error" in out and "picamera2" in out["error"]

    def test_bad_controls_error_before_touching_the_camera(self, agent, tmp_path):
        out = agent.capture_at_time(agent.time.time(), str(tmp_path), {"exposure_time_us": 8000})
        assert "error" in out and not _FakePicamera2.instances

    def test_camera_closed_even_if_capture_fails(self, agent, tmp_path, monkeypatch):
        def boom(self, flush=None):
            raise RuntimeError("camera busy")

        monkeypatch.setattr(_FakePicamera2, "capture_request", boom)
        with pytest.raises(RuntimeError):
            agent.capture_at_time(agent.time.time(), str(tmp_path), CONTROLS)
        assert _FakePicamera2.instances[0].closed

    def test_target_in_the_past_errors(self, agent, tmp_path):
        out = agent.capture_at_time(agent.time.time() - 60, str(tmp_path), CONTROLS)
        assert "past" in out["error"] and not _FakePicamera2.instances

    def test_no_controls_uses_the_auto_picamzero_path(self, agent, tmp_path, monkeypatch):
        taken = []

        class _Cam:
            def take_photo(self, filename):
                taken.append(filename)

        picamzero = types.ModuleType("picamzero")
        picamzero.Camera = _Cam
        monkeypatch.setitem(sys.modules, "picamzero", picamzero)
        out = agent.capture_at_time(agent.time.time(), str(tmp_path))
        assert out["exposure_mode"] == "auto" and taken and not _FakePicamera2.instances


needs_boottime = pytest.mark.skipif(
    not hasattr(time, "CLOCK_BOOTTIME"), reason="SensorTimestamp needs CLOCK_BOOTTIME (Linux)"
)


def _stamp_frames(monkeypatch, offset_s):
    """Make the fake camera's saved frame carry a SensorTimestamp ``offset_s`` from now."""
    orig = _FakePicamera2.capture_request

    def request(self, flush=None):
        req = orig(self, flush=flush)
        real = req.get_metadata

        def md():
            m = real()
            m["SensorTimestamp"] = time.clock_gettime_ns(time.CLOCK_BOOTTIME) + int(offset_s * 1e9)
            return m

        req.get_metadata = md
        return req

    monkeypatch.setattr(_FakePicamera2, "capture_request", request)


@needs_boottime
class TestAgentSensorTiming:
    def test_times_come_from_the_sensor_not_the_capture_call(self, agent, tmp_path, monkeypatch):
        _stamp_frames(monkeypatch, offset_s=-0.4)  # exposure began 400 ms before save returned
        t0 = agent.time.time()
        out = agent.capture_at_time(t0 + 30, str(tmp_path), CONTROLS)
        assert out["timing_source"] == "sensor"
        # start is ~0.4 s before "now"; mid is half the 8 ms exposure after that
        assert out["capture_time_start"] == pytest.approx(agent.time.time() - 0.4, abs=0.1)
        assert out["capture_time_mid"] - out["capture_time_start"] == pytest.approx(0.004, abs=1e-4)
        assert out["latency_ms"] == pytest.approx((out["capture_time_start"] - (t0 + 30)) * 1000)

    def test_implausible_sensor_time_falls_back_to_the_call(self, agent, tmp_path, monkeypatch):
        _stamp_frames(monkeypatch, offset_s=-3600)  # wrong clock assumption: an hour off
        out = agent.capture_at_time(agent.time.time() + 30, str(tmp_path), CONTROLS)
        assert out["timing_source"] == "call"
        assert out["capture_time_mid"] == pytest.approx(
            (out["capture_time_start"] + out["capture_time_end"]) / 2
        )

    def test_missing_sensor_timestamp_falls_back_to_the_call(self, agent, tmp_path):
        out = agent.capture_at_time(agent.time.time() + 30, str(tmp_path), CONTROLS)
        assert out["timing_source"] == "call"  # the fake reports no SensorTimestamp


class TestAgentFlush:
    def test_requests_only_frames_starting_after_half_a_frame_before_target(
        self, agent, tmp_path, monkeypatch
    ):
        orig = _FakePicamera2.__init__

        def init(self):
            orig(self)
            self.metadata["FrameDuration"] = 66667

        monkeypatch.setattr(_FakePicamera2, "__init__", init)
        target = agent.time.time() + 30
        agent.capture_at_time(target, str(tmp_path), CONTROLS)
        (flush_ns,) = _FakePicamera2.instances[0].flush_args
        # converted back to wall time: target minus half of the 66.7 ms frame
        wall = agent.time.time() + (flush_ns - agent.time.monotonic_ns()) / 1e9
        assert wall == pytest.approx(target - 0.0333, abs=0.05)

    def test_waits_until_the_flush_instant_not_the_target(self, agent, tmp_path, monkeypatch):
        """If it waited until the target, the qualifying frame might already be done."""
        slept_to = []
        monkeypatch.setattr(agent, "_wait_until", lambda t: slept_to.append(t))
        target = agent.time.time() + 30
        agent.capture_at_time(target, str(tmp_path), CONTROLS)
        assert slept_to == [pytest.approx(target - 0.004)]  # 8 ms exposure -> half is 4 ms

    def test_old_picamera2_without_flush_still_captures_and_says_so(
        self, agent, tmp_path, monkeypatch
    ):
        orig = _FakePicamera2.capture_request

        def no_flush(self):
            return orig(self)

        monkeypatch.setattr(_FakePicamera2, "capture_request", no_flush)
        out = agent.capture_at_time(agent.time.time() + 30, str(tmp_path), CONTROLS)
        assert "error" not in out and out["frame_flushed"] is False

    def test_reports_that_the_frame_was_flushed(self, agent, tmp_path):
        out = agent.capture_at_time(agent.time.time() + 30, str(tmp_path), CONTROLS)
        assert out["frame_flushed"] is True and out["frame_duration_us"] is None


class TestAgentCalibrate:
    def _dark_scene(self, monkeypatch, exposure=66654, gain=16.0, frame_duration=66667):
        orig = _FakePicamera2.__init__

        def init(self):
            orig(self)
            self.metadata.update(
                ExposureTime=exposure, AnalogueGain=gain, FrameDuration=frame_duration
            )
            self.camera_controls = {"AnalogueGain": (1.0, 16.0, 1.0)}

        monkeypatch.setattr(_FakePicamera2, "__init__", init)

    def test_flags_ae_running_out_of_range(self, agent, tmp_path, monkeypatch):
        self._dark_scene(monkeypatch)
        out = agent.calibrate(str(tmp_path), warmup_s=0.0)
        assert out["converged"] is True  # converged, yet no range left
        assert len(out["at_limit"]) == 2
        assert any("frame-duration" in m for m in out["at_limit"])
        assert any("sensor maximum" in m for m in out["at_limit"])

    def test_no_limit_flag_with_headroom(self, agent, tmp_path, monkeypatch):
        self._dark_scene(monkeypatch, exposure=8000, gain=2.0)
        assert agent.calibrate(str(tmp_path), warmup_s=0.0)["at_limit"] == []

    def test_unknown_gain_maximum_does_not_break_calibration(self, agent, tmp_path, monkeypatch):
        monkeypatch.setattr(agent, "_control_max", lambda cam, name: None)
        assert agent.calibrate(str(tmp_path), warmup_s=0.0)["at_limit"] == []

    def test_samples_a_minimum_number_of_frames_over_the_window(self, agent, tmp_path):
        out = agent.calibrate(str(tmp_path), warmup_s=0.0)
        assert out["samples"] >= agent.CALIBRATION_MIN_SAMPLES

    def test_reports_median_values_and_convergence(self, agent, tmp_path):
        out = agent.calibrate(str(tmp_path), warmup_s=0.0)
        cam = _FakePicamera2.instances[0]
        assert cam.controls == {"AeEnable": True, "AwbEnable": True}
        assert out["exposure_time_us"] == 8000 and out["analogue_gain"] == 2.0
        assert out["colour_gains"] == [1.9, 1.6]
        assert out["converged"] is True and Path(out["filename"]).exists()
        assert cam.closed

    def test_unsettled_scene_is_not_converged(self, agent, tmp_path, monkeypatch):
        values = iter([4000, 8000, 12000, 16000] * 50)

        def md(self):
            return {"ExposureTime": next(values), "AnalogueGain": 2.0, "ColourGains": (1.9, 1.6)}

        monkeypatch.setattr(_FakePicamera2, "capture_metadata", md)
        out = agent.calibrate(str(tmp_path), warmup_s=0.0)
        assert out["converged"] is False and out["spread"] > agent.CONVERGED_SPREAD

    def test_missing_picamera2_is_an_error(self, agent, tmp_path, monkeypatch):
        monkeypatch.setitem(sys.modules, "picamera2", None)
        assert "error" in agent.calibrate(str(tmp_path))

    def test_cli_parses_both_subcommands(self, agent):
        p = agent._parser()
        a = p.parse_args(["capture", "12.5", "/d", "--controls", "{}"])
        assert (a.action, a.target_time, a.output_dir, a.controls) == ("capture", 12.5, "/d", "{}")
        assert p.parse_args(["calibrate", "--warmup-s", "9"]).warmup_s == 9.0


# --------------------------------------------------------------------------- #
# laguna-picam
# --------------------------------------------------------------------------- #


class TestPicamExposureFlags:
    def test_exposure_args_fix_shutter_gain_and_awb(self):
        assert picam.exposure_args(C1) == [
            "--shutter", "8000", "--gain", "2", "--awbgains", "1.9,1.6",
        ]  # fmt: skip
        assert picam.exposure_args(None) == []

    def test_still_and_stream_args_include_controls_before_output(self):
        s = picam.still_args(None, None, 90, C1)
        assert s[-2:] == ["-o", "-"] and "--shutter" in s
        v = picam.stream_args(640, 480, 10, 50, C1)
        assert v[-2:] == ["-o", "-"] and "--awbgains" in v
        assert "--shutter" not in picam.still_args(None, None, 90)

    def _cfg(self, tmp_path, extra=""):
        cfg = tmp_path / "c.yaml"
        cfg.write_text(
            "pi_cameras:\n  hosts: [a.local]\n  exposure:\n    mode: manual\n"
            "    exposure_time_us: 8000\n    analogue_gain: 2.0\n    awb_gains: [1.9, 1.6]\n" + extra
        )
        return cfg

    def test_snap_locked_uses_config_controls(self, monkeypatch, tmp_path):
        seen = {}

        def fake_run(cmd, **k):
            seen["cmd"] = cmd
            import subprocess

            return subprocess.CompletedProcess(cmd, 0, b"\xff\xd8x", b"")

        monkeypatch.setattr(picam.subprocess, "run", fake_run)
        rc = picam.main(["--config", str(self._cfg(tmp_path)), "snap", "1", "--locked",
                         "-o", str(tmp_path / "o.jpg")])  # fmt: skip
        assert rc == 0 and "--shutter 8000" in seen["cmd"][-1] and "--awbgains 1.9,1.6" in seen["cmd"][-1]

    def test_locked_in_auto_config_is_an_error(self, tmp_path):
        cfg = tmp_path / "c.yaml"
        cfg.write_text("pi_cameras:\n  hosts: [a.local]\n")
        with pytest.raises(SystemExit):
            picam.main(["--config", str(cfg), "snap", "1", "--locked"])

    def test_explicit_flags_must_come_together_and_not_with_locked(self, tmp_path):
        cfg = self._cfg(tmp_path)
        with pytest.raises(SystemExit):
            picam.main(["--config", str(cfg), "snap", "1", "--gain", "2"])
        with pytest.raises(SystemExit):
            picam.main(["--config", str(cfg), "snap", "1", "--locked", "--gain", "2",
                        "--shutter-us", "8000", "--awbgains", "1,1"])  # fmt: skip


class TestPicamCalibrate:
    def _setup(self, monkeypatch, tmp_path, results, existing=False):
        cal = tmp_path / "cal.json"
        if existing:
            cal.write_text("{}")
        cfg = tmp_path / "c.yaml"
        cfg.write_text(
            f"pi_cameras:\n  hosts: [a.local, b.local]\n  exposure:\n    mode: calibrated\n"
            f"    calibration_file: {cal}\n"
        )
        monkeypatch.setattr(CameraArray, "calibrate", lambda self, warmup_s=None: results)
        monkeypatch.setattr(CameraArray, "fetch_calibration_previews", lambda *a, **k: None)
        return cfg, cal

    @staticmethod
    def _good(host, controls=C1, converged=True):
        return CalibrationResult(hostname=host, success=True, controls=controls,
                                 converged=converged, spread=0.01, filename="/tmp/p.jpg")  # fmt: skip

    def test_reading_config_does_not_need_the_calibration_file_to_exist(self, tmp_path):
        cfg, cal = self._setup_cfg_only(tmp_path)
        assert not cal.exists()
        assert picam.load_pi_settings(str(cfg))["exposure"]["mode"] == "calibrated"

    def _setup_cfg_only(self, tmp_path):
        cal = tmp_path / "cal.json"
        cfg = tmp_path / "c.yaml"
        cfg.write_text(
            f"pi_cameras:\n  hosts: [a.local]\n  exposure:\n    mode: calibrated\n"
            f"    calibration_file: {cal}\n"
        )
        return cfg, cal

    def test_saves_after_confirmation(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"), "b.local": self._good("b.local", C2)}
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        assert picam.main(["--config", str(cfg), "calibrate", "--yes"]) == 0
        assert load_calibration(cal) == {"a.local": C1, "b.local": C2}
        # and the saved file is exactly what calibrated mode then loads
        assert CameraArray(
            hosts=["a.local", "b.local"],
            exposure=ExposureSettings.from_config({"mode": "calibrated", "calibration_file": str(cal)}),
        ).exposure.locked

    def test_nothing_saved_if_any_camera_failed(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"),
               "b.local": CalibrationResult(hostname="b.local", success=False, error="down")}  # fmt: skip
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        assert picam.main(["--config", str(cfg), "calibrate", "--yes"]) == 1
        assert not cal.exists()

    def test_declined_confirmation_saves_nothing(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"), "b.local": self._good("b.local")}
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        monkeypatch.setattr(picam.sys.stdin, "isatty", lambda: True)
        monkeypatch.setattr("builtins.input", lambda prompt="": "n")
        assert picam.main(["--config", str(cfg), "calibrate"]) == 1
        assert not cal.exists()

    def test_non_interactive_without_yes_saves_nothing(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"), "b.local": self._good("b.local")}
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        monkeypatch.setattr(picam.sys.stdin, "isatty", lambda: False)
        assert picam.main(["--config", str(cfg), "calibrate"]) == 1
        assert not cal.exists()

    def test_yes_does_not_save_an_unconverged_camera(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"),
               "b.local": self._good("b.local", converged=False)}  # fmt: skip
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        assert picam.main(["--config", str(cfg), "calibrate", "--yes"]) == 1
        assert not cal.exists()

    def test_allow_unconverged_saves_it(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"),
               "b.local": self._good("b.local", converged=False)}  # fmt: skip
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        assert picam.main(["--config", str(cfg), "calibrate", "--yes", "--allow-unconverged"]) == 0
        assert json.loads(cal.read_text())["notes"]["converged"] == {"a.local": True, "b.local": False}

    def test_interactive_prompt_warns_about_unconverged_hosts(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"),
               "b.local": self._good("b.local", converged=False)}  # fmt: skip
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        monkeypatch.setattr(picam.sys.stdin, "isatty", lambda: True)
        prompts = []
        monkeypatch.setattr("builtins.input", lambda prompt="": prompts.append(prompt) or "n")
        assert picam.main(["--config", str(cfg), "calibrate"]) == 1
        assert "b.local NOT CONVERGED" in prompts[0] and not cal.exists()

    def test_at_limit_is_printed_prompted_and_recorded(self, monkeypatch, tmp_path, capsys):
        dark = CalibrationResult(hostname="b.local", success=True, controls=C1, converged=True,
                                 spread=0.0, filename="/tmp/p.jpg",
                                 at_limit=["gain 16.00 is at the sensor maximum (16)"])  # fmt: skip
        res = {"a.local": self._good("a.local"), "b.local": dark}
        cfg, cal = self._setup(monkeypatch, tmp_path, res)
        monkeypatch.setattr(picam.sys.stdin, "isatty", lambda: True)
        prompts = []
        monkeypatch.setattr("builtins.input", lambda prompt="": prompts.append(prompt) or "y")
        assert picam.main(["--config", str(cfg), "calibrate"]) == 0
        assert "AT AE LIMIT" in capsys.readouterr().out
        assert "b.local AT AE LIMIT" in prompts[0]
        assert json.loads(cal.read_text())["notes"]["at_limit"] == {
            "b.local": ["gain 16.00 is at the sensor maximum (16)"]
        }

    def test_existing_file_untouched_and_cameras_not_even_contacted(self, monkeypatch, tmp_path):
        cfg, cal = self._setup(monkeypatch, tmp_path, {}, existing=True)
        monkeypatch.setattr(
            CameraArray, "calibrate", lambda *a, **k: pytest.fail("must not contact cameras")
        )
        assert picam.main(["--config", str(cfg), "calibrate", "--yes"]) == 2
        assert cal.read_text() == "{}"

    def test_overwrite_flag_replaces(self, monkeypatch, tmp_path):
        res = {"a.local": self._good("a.local"), "b.local": self._good("b.local")}
        cfg, cal = self._setup(monkeypatch, tmp_path, res, existing=True)
        assert picam.main(["--config", str(cfg), "calibrate", "--yes", "--overwrite"]) == 0
        assert set(load_calibration(cal)) == {"a.local", "b.local"}
