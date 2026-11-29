"""End-to-end: scheduled Pi and DSLR captures land in the routed directory.

``tests/test_run_context.py`` checks where ``output_dir`` is *set*. These
tests fire the real scheduled capture actions built by ``setup_run()`` and
check where the frames and the records of them actually end up. This is
recorded experiment data: a frame written to a stale or wrong path cannot be
re-acquired by rerunning, so the write path is covered directly (GH #97).

Two layers, because the simulated backends deliberately write no files:

* **Simulated** (``simulate=True``): the paths the capture reports, in the
  event log and run manifest, are under the routed directory.
* **Real write path**: the Pi array and DSLR subsystem are the real classes
  with only the wire faked (a fake SFTP / a fake gphoto2 bus), so files
  really are written, and the test lists the directory.
"""

import csv
import json
import re
from pathlib import Path

import pytest
import yaml

from laguna.camera.network import CameraArray, CaptureResult
from laguna.experiment.runner import setup_run

from dslr_fixtures import FakeBody, FakeBus, install_fake_gphoto2

EXPOSURE = {"iso": "800", "aperture": "5.6", "shutter": "1/125"}


def _write(tmp_path, body, run_dir=True):
    # The event log goes in tmp_path too: by default it appends to a CSV in the
    # working directory across runs, which would leak rows between tests.
    timing = body.setdefault("timing", {})
    timing["event_log"] = str(tmp_path / "events.csv")
    # run_dir defaults to ./runs, so "no run directory" has to be asked for.
    timing["run_dir"] = str(tmp_path / "runs") if run_dir else None
    path = tmp_path / "cfg.yaml"
    path.write_text(yaml.safe_dump(body))
    return str(path)


def _fire_scheduled_captures(lab, duration=0.3):
    """Run the lab's real scheduler long enough for trigger_at: [0] to fire."""
    lab.clock.start()
    lab.run.started()
    lab.scheduler.run(duration=duration)


def _event_rows(lab, subsystem, action):
    with open(lab.event_log._path, newline="") as f:
        return [
            r for r in csv.DictReader(f)
            if r["subsystem"] == subsystem and r["event_type"] == action
        ]


# <host>_t<runtime>_<UTC wall time>.jpg — the DSLR convention
def _pi_name(host):
    return re.compile(rf"{re.escape(host)}_t\d{{7}}\.\d_\d{{8}}T\d{{6}}\.\d{{3}}Z\.jpg")


def _files_under(root):
    return sorted(p for p in Path(root).rglob("*") if p.is_file())


# --------------------------------------------------------------------------- #
# Fakes for the real write path
# --------------------------------------------------------------------------- #


class _FakeSftp:
    PAYLOAD = b"\xff\xd8pi-frame"

    def __init__(self, removed):
        self.removed = removed

    def stat(self, remote):
        return type("S", (), {"st_size": len(self.PAYLOAD)})()

    def get(self, remote, local):
        Path(local).write_bytes(self.PAYLOAD)

    def remove(self, remote):
        self.removed.append(remote)

    def close(self):
        pass


class _FakeClient:
    def __init__(self, removed):
        self.removed = removed

    def open_sftp(self):
        return _FakeSftp(self.removed)

    def close(self):
        pass


def _fake_pi_wire(monkeypatch):
    """Make CameraArray's SSH/SFTP return one frame per host; return the removed list."""
    removed = []
    monkeypatch.setattr(CameraArray, "_connect", lambda self, host: _FakeClient(removed))
    monkeypatch.setattr(
        CameraArray, "trigger_capture",
        lambda self, lead_time=None, runtime_s=None: [
            CaptureResult(hostname=h, success=True, filename=f"/tmp/laguna_captures/capture_{h}.jpg",
                          capture_time_mid=0.0, capture_time_mid_pc=0.0, latency_ms=0.0,
                          runtime_s=runtime_s, target_pc=1_795_933_732.465)
            for h in self.hosts
        ],
    )
    return removed


# --------------------------------------------------------------------------- #
# Simulated rehearsal: reported paths
# --------------------------------------------------------------------------- #


class TestSimulatedRoutingIsReported:
    def _lab(self, tmp_path, body, run_dir=True):
        return setup_run(_write(tmp_path, body, run_dir), simulate=True, speed_factor=200.0)

    def test_pi_and_dslr_captures_are_reported_under_the_run_directory(self, tmp_path):
        lab = self._lab(tmp_path, {
            "pi_cameras": {"hosts": ["sirius.lab"], "trigger_at": [0]},
            "dslr_cameras": {"trigger_at": [0], "cameras": {"Nakdong": {}}},
        })
        _fire_scheduled_captures(lab)

        pi = _event_rows(lab, "pi_cameras", "capture")
        assert len(pi) == 1
        assert Path(_note(pi[0], "file")).parent == lab.run.directory / "pi_cameras" / "sirius.lab"

        dslr = _event_rows(lab, "dslr_cameras", "capture")
        assert len(dslr) == 1
        assert Path(_note(dslr[0], "file")).parent == lab.run.directory / "dslr_cameras" / "Nakdong"

        manifest = json.loads((lab.run.directory / "run.json").read_text())
        dslr_outputs = [o for o in manifest["outputs"] if o["subsystem"] == "dslr_cameras"]
        assert [Path(o["path"]).parent for o in dslr_outputs] == [
            lab.run.directory / "dslr_cameras" / "Nakdong"
        ]

    def test_a_configured_output_dir_gets_the_reports_and_the_run_directory_stays_clear(self, tmp_path):
        pi_drive, dslr_drive = tmp_path / "pi-drive", tmp_path / "dslr-drive"
        lab = self._lab(tmp_path, {
            "pi_cameras": {"hosts": ["sirius.lab"], "trigger_at": [0], "output_dir": str(pi_drive)},
            "dslr_cameras": {"trigger_at": [0],
                             "cameras": {"Hangang": {"output_dir": str(dslr_drive)}}},
        })
        _fire_scheduled_captures(lab)
        assert Path(_note(_event_rows(lab, "pi_cameras", "capture")[0], "file")).parent == pi_drive / "sirius.lab"
        assert Path(_note(_event_rows(lab, "dslr_cameras", "capture")[0], "file")).parent == dslr_drive
        assert not (lab.run.directory / "pi_cameras").exists()
        assert not (lab.run.directory / "dslr_cameras" / "Hangang").exists()

    def test_with_no_run_directory_pi_reports_captures_pi(self, tmp_path, monkeypatch):
        monkeypatch.chdir(tmp_path)
        lab = self._lab(tmp_path, {"pi_cameras": {"hosts": ["sirius.lab"], "trigger_at": [0]}},
                        run_dir=False)
        _fire_scheduled_captures(lab)
        file = Path(_note(_event_rows(lab, "pi_cameras", "capture")[0], "file"))
        assert file.parent == Path("./captures/pi/sirius.lab")

    def test_capture_reads_the_current_directory_not_the_one_at_setup(self, tmp_path):
        """The regression #97 names: a stale path read before the capture fires."""
        lab = self._lab(tmp_path, {"pi_cameras": {"hosts": ["sirius.lab"], "trigger_at": [0]}})
        moved = tmp_path / "moved-after-setup"
        lab.pi_cameras.output_dir = moved
        _fire_scheduled_captures(lab)
        assert Path(_note(_event_rows(lab, "pi_cameras", "capture")[0], "file")).parent == moved / "sirius.lab"


def _note(row, key):
    """Pull ``key=`` out of an event-log row's space-separated notes field."""
    for part in row["notes"].split():
        if part.startswith(key + "="):
            return part[len(key) + 1:]
    raise AssertionError(f"no {key}= in {row['notes']!r}")


# --------------------------------------------------------------------------- #
# Real write path: files on disk
# --------------------------------------------------------------------------- #


class TestPiFramesAreWrittenToTheRoutedDirectory:
    def _lab(self, tmp_path, body, run_dir=True):
        return setup_run(_write(tmp_path, body, run_dir))

    def test_under_the_run_directory(self, tmp_path, monkeypatch):
        _fake_pi_wire(monkeypatch)
        lab = self._lab(tmp_path, {"pi_cameras": {"hosts": ["a.lab", "b.lab"], "trigger_at": [0]}})
        _fire_scheduled_captures(lab)
        root = lab.run.directory / "pi_cameras"
        # one subdirectory per Pi, nothing loose at the top level
        assert sorted(p.name for p in root.iterdir()) == ["a.lab", "b.lab"]
        written = _files_under(root)
        assert [p.parent.name for p in written] == ["a.lab", "b.lab"]
        for p in written:
            assert _pi_name(p.parent.name).fullmatch(p.name), p.name
        assert all(p.read_bytes() == _FakeSftp.PAYLOAD for p in written)
        assert not list((lab.run.directory / "pi_cameras").glob("*.part"))

    def test_a_configured_output_dir_wins_and_the_run_directory_is_not_used(self, tmp_path, monkeypatch):
        _fake_pi_wire(monkeypatch)
        mine = tmp_path / "separate_drive"
        lab = self._lab(tmp_path, {
            "pi_cameras": {"hosts": ["a.lab"], "trigger_at": [0], "output_dir": str(mine)}})
        _fire_scheduled_captures(lab)
        (frame,) = _files_under(mine)
        assert frame.parent == mine / "a.lab" and _pi_name("a.lab").fullmatch(frame.name)
        assert not (lab.run.directory / "pi_cameras").exists()

    def test_with_no_run_directory_frames_go_to_captures_pi(self, tmp_path, monkeypatch):
        _fake_pi_wire(monkeypatch)
        monkeypatch.chdir(tmp_path)
        lab = self._lab(tmp_path, {"pi_cameras": {"hosts": ["a.lab"], "trigger_at": [0]}}, run_dir=False)
        _fire_scheduled_captures(lab)
        (frame,) = _files_under(tmp_path / "captures" / "pi")
        assert frame.parent == tmp_path / "captures" / "pi" / "a.lab"
        assert _pi_name("a.lab").fullmatch(frame.name)

    def test_the_pi_copy_is_removed_only_after_the_local_file_exists(self, tmp_path, monkeypatch):
        removed = _fake_pi_wire(monkeypatch)
        lab = self._lab(tmp_path, {"pi_cameras": {"hosts": ["a.lab"], "trigger_at": [0]}})
        _fire_scheduled_captures(lab)
        assert removed == ["/tmp/laguna_captures/capture_a.lab.jpg"]
        assert _files_under(lab.run.directory / "pi_cameras")


class TestDslrFramesAreWrittenToTheRoutedDirectory:
    @pytest.fixture
    def bus(self, monkeypatch):
        bus = FakeBus({"usb:001,005": FakeBody("111"), "usb:001,006": FakeBody("222")})
        install_fake_gphoto2(monkeypatch, bus)
        return bus

    def _body(self, tmp_path, **extra):
        cams = {
            "Nakdong": {"serial": "111", "exposure": EXPOSURE},
            "Hangang": {"serial": "222", "exposure": EXPOSURE, **extra},
        }
        return {"dslr_cameras": {"trigger_at": [0], "cameras": cams}}

    def test_under_the_run_directory_per_camera(self, bus, tmp_path):
        lab = setup_run(_write(tmp_path, self._body(tmp_path)))
        _fire_scheduled_captures(lab)
        root = lab.run.directory / "dslr_cameras"
        names = {d.name: [p.name for p in _files_under(d)] for d in root.iterdir()}
        assert set(names) == {"Nakdong", "Hangang"}
        assert all(len(files) == 1 for files in names.values())
        assert names["Nakdong"][0].startswith("Nakdong_t")

    def test_an_explicit_camera_output_dir_wins_for_that_camera_only(self, bus, tmp_path):
        drive = tmp_path / "hangang-drive"
        lab = setup_run(_write(tmp_path, self._body(tmp_path, output_dir=str(drive))))
        _fire_scheduled_captures(lab)
        assert len(_files_under(drive)) == 1
        assert not (lab.run.directory / "dslr_cameras" / "Hangang").exists()
        assert len(_files_under(lab.run.directory / "dslr_cameras" / "Nakdong")) == 1

    def test_the_manifest_lists_the_files_that_exist(self, bus, tmp_path):
        lab = setup_run(_write(tmp_path, self._body(tmp_path)))
        _fire_scheduled_captures(lab)
        manifest = json.loads((lab.run.directory / "run.json").read_text())
        recorded = [Path(o["path"]) for o in manifest["outputs"] if o["subsystem"] == "dslr_cameras"]
        assert len(recorded) == 2 and all(p.is_file() for p in recorded)
