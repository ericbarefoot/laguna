"""Frame naming shared by the DSLR and Pi cameras (laguna.camera.naming).

One convention, UTC, so frames from the same trigger can be paired by name and
the names do not depend on the machine's timezone.
"""

import re
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from laguna.camera.dslr import DslrCameraSubsystem
from laguna.camera.naming import frame_stamp, safe_name
from laguna.camera.network import CameraArray, CaptureResult

from dslr_fixtures import FakeBody, FakeBus, install_fake_gphoto2

EXPOSURE = {"iso": "800", "aperture": "5.6", "shutter": "1/125"}
STAMP = r"t\d{7}\.\d_\d{8}T\d{6}\.\d{3}Z"
EPOCH = 1_795_933_732.465  # 2026-11-29T06:28:52.465Z


@pytest.fixture
def los_angeles(monkeypatch):
    """Run the test as if the machine were set to a non-UTC timezone."""
    monkeypatch.setenv("TZ", "America/Los_Angeles")
    time.tzset()
    yield
    monkeypatch.undo()
    time.tzset()


def _epoch_of(stamp_part):
    """Parse the ``YYYYmmddTHHMMSS.fffZ`` part of a name back to Unix time."""
    return datetime.strptime(stamp_part, "%Y%m%dT%H%M%S.%fZ").replace(tzinfo=timezone.utc).timestamp()


class TestFrameStamp:
    def test_format_is_runtime_then_utc_to_the_millisecond(self):
        assert frame_stamp(12.5, EPOCH) == "t0000012.5_20261129T062852.465Z"

    def test_no_runtime_gives_just_the_wall_time(self):
        assert frame_stamp(None, EPOCH) == "20261129T062852.465Z"

    def test_is_utc_whatever_the_machine_timezone(self, los_angeles):
        assert frame_stamp(1.0, EPOCH) == "t0000001.0_20261129T062852.465Z"

    def test_default_wall_time_is_now_in_utc(self, los_angeles):
        got = _epoch_of(frame_stamp(None)[:-1] + "Z")
        assert abs(got - time.time()) < 5  # 8 hours off if it were local time

    def test_runtime_is_zero_padded_so_names_sort(self):
        names = [frame_stamp(r, EPOCH) for r in (5.0, 100.0, 1200.0)]
        assert names == sorted(names)


class TestSafeName:
    @pytest.mark.parametrize(
        "name, expected",
        [("antares.laguna", "antares.laguna"), ("192.168.1.5", "192.168.1.5"),
         ("Hangang", "Hangang"), ("pi 1/b", "pi_1_b"), ("..", "camera")],
    )  # fmt: skip
    def test_cases(self, name, expected):
        assert safe_name(name) == expected

    @pytest.mark.parametrize("name", ["../../etc/passwd", "..", ".", "a/b", "/abs", "x\\y"])
    def test_always_a_single_ordinary_path_component(self, name):
        cleaned = safe_name(name)
        assert "/" not in cleaned and "\\" not in cleaned
        assert cleaned not in ("", ".", "..")


class TestDslrNamesAreUtc:
    def test_files_carry_runtime_and_a_utc_stamp(self, tmp_path, monkeypatch, los_angeles):
        bus = FakeBus({"usb:001,005": FakeBody("111")})
        install_fake_gphoto2(monkeypatch, bus)
        dslr = DslrCameraSubsystem(cameras={
            "Nakdong": {"serial": "111", "exposure": EXPOSURE, "output_dir": str(tmp_path)}})
        assert dslr.connect()
        (record,) = dslr.capture_all(runtime_s=12.5).values()
        (path,) = record.files
        m = re.fullmatch(rf"Nakdong_(t0000012\.5_(\d{{8}}T\d{{6}}\.\d{{3}}Z))\.\w+", path.name)
        assert m, path.name
        assert abs(_epoch_of(m.group(2)) - time.time()) < 10  # UTC, not the LA wall clock


class TestPiFramePath:
    def _result(self, host="antares.laguna", **kw):
        base = dict(hostname=host, success=True, filename="/tmp/laguna_captures/capture_x.jpg",
                    runtime_s=12.5, target_pc=EPOCH)
        base.update(kw)
        return CaptureResult(**base)

    def test_one_subdirectory_per_pi_with_the_dslr_convention(self, tmp_path):
        path = CameraArray.frame_path(self._result(), tmp_path)
        assert path == tmp_path / "antares.laguna" / "antares.laguna_t0000012.5_20261129T062852.465Z.jpg"

    def test_every_pi_in_one_trigger_gets_the_same_stamp(self, tmp_path):
        a = CameraArray.frame_path(self._result("antares.laguna"), tmp_path)
        b = CameraArray.frame_path(self._result("sirius.laguna"), tmp_path)
        assert a.name.split("_", 1)[1] == b.name.split("_", 1)[1]
        assert a.parent != b.parent

    def test_name_does_not_depend_on_the_pis_own_filename_or_clock(self, tmp_path):
        a = CameraArray.frame_path(self._result(filename="/tmp/x/capture_1.jpg"), tmp_path)
        b = CameraArray.frame_path(self._result(filename="/tmp/x/other_2.jpg"), tmp_path)
        assert a == b

    def test_unexpected_remote_extension_falls_back_to_jpg(self, tmp_path):
        assert CameraArray.frame_path(self._result(filename="/tmp/x/capture"), tmp_path).suffix == ".jpg"
        assert CameraArray.frame_path(self._result(filename="/tmp/x/c.sh"), tmp_path).suffix == ".jpg"

    def test_hostile_hostname_stays_inside_the_output_directory(self, tmp_path):
        path = CameraArray.frame_path(self._result("../../evil"), tmp_path)
        assert tmp_path in path.parents and path.parent.parent == tmp_path

    def test_without_a_runtime_only_the_wall_time_is_used(self, tmp_path):
        path = CameraArray.frame_path(self._result(runtime_s=None), tmp_path)
        assert re.fullmatch(r"antares\.laguna_\d{8}T\d{6}\.\d{3}Z\.jpg", path.name)

    def test_simulated_placeholder_is_marked(self, tmp_path):
        path = CameraArray.frame_path(self._result(), tmp_path, simulated=True)
        assert path.name.endswith("Z_simulated.jpg")

    def test_dslr_and_pi_share_one_convention(self, tmp_path):
        pi = CameraArray.frame_path(self._result("antares"), tmp_path).stem
        dslr_like = f"Nakdong_{frame_stamp(12.5, EPOCH)}"
        assert re.fullmatch(rf"antares_{STAMP}", pi) and re.fullmatch(rf"Nakdong_{STAMP}", dslr_like)


class TestTriggerStampsTheResults:
    def _array(self, monkeypatch):
        arr = CameraArray(hosts=["a.lab", "b.lab"])
        monkeypatch.setattr(arr, "_measure_offsets", lambda: {})
        monkeypatch.setattr(
            arr, "_run_capture_on_host",
            lambda host, target, timeout=60.0: CaptureResult(hostname=host, success=True),
        )
        return arr

    def test_runtime_comes_from_the_attached_clock(self, monkeypatch):
        arr = self._array(monkeypatch)
        arr.attach_event_log(SimpleNamespace(log=lambda *a, **k: None), SimpleNamespace(elapsed=lambda: 7.0))
        results = arr.trigger_capture(lead_time=2.0)
        assert [r.runtime_s for r in results] == [7.0, 7.0]

    def test_an_explicit_runtime_wins(self, monkeypatch):
        arr = self._array(monkeypatch)
        arr.attach_event_log(SimpleNamespace(log=lambda *a, **k: None), SimpleNamespace(elapsed=lambda: 7.0))
        assert {r.runtime_s for r in arr.trigger_capture(lead_time=2.0, runtime_s=99.0)} == {99.0}

    def test_every_pi_shares_one_scheduled_instant_on_the_pc_clock(self, monkeypatch):
        arr = self._array(monkeypatch)
        before = time.time()
        results = arr.trigger_capture(lead_time=2.0)
        assert len({r.target_pc for r in results}) == 1
        assert before + 1.9 < results[0].target_pc < before + 3.0

    def test_no_clock_means_no_runtime_in_the_name(self, monkeypatch):
        arr = self._array(monkeypatch)
        assert {r.runtime_s for r in arr.trigger_capture(lead_time=2.0)} == {None}
