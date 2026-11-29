"""Tests for CameraArray's simulated: True path — trigger_capture()/
fetch_images() succeed and log normally without real SSH, returning
placeholder filenames and NaN timing fields rather than fabricated data.
See laguna.simulation's module docstring.
"""

import math
import re
from types import SimpleNamespace

from laguna.camera.network import CameraArray, CaptureResult


class _FakeEventLog:
    def __init__(self):
        self.rows = []

    def log(self, runtime_s, subsystem, action, result="ok", notes=""):
        self.rows.append((runtime_s, subsystem, action, result, notes))


class _FakeClock:
    def elapsed(self):
        return 5.0


class TestCameraArraySimulated:
    def test_connect_succeeds(self):
        arr = CameraArray(hosts=["pi1.local"], simulated=True)
        assert arr.connect() is True

    def test_trigger_capture_returns_success_with_nan_timing(self):
        arr = CameraArray(hosts=["pi1.local", "pi2.local"], simulated=True)
        results = arr.trigger_capture()
        assert len(results) == 2
        for r in results:
            assert r.success is True
            assert r.filename == "<simulated>"
            assert math.isnan(r.capture_time_mid_pc)
            assert math.isnan(r.latency_ms)

    def test_fetch_images_returns_placeholder_paths_and_logs(self, tmp_path):
        arr = CameraArray(hosts=["pi1.local"], simulated=True)
        event_log = _FakeEventLog()
        arr.attach_event_log(event_log, _FakeClock())

        results = arr.trigger_capture()
        paths = arr.fetch_images(results, tmp_path)

        # one subdirectory per Pi; DSLR naming with the trigger's runtime (5.0 s
        # from the fake clock) and a UTC stamp; flagged as simulated
        assert paths["pi1.local"].parent == tmp_path / "pi1.local"
        assert re.fullmatch(
            r"pi1\.local_t0000005\.0_\d{8}T\d{6}\.\d{3}Z_simulated\.jpg", paths["pi1.local"].name
        ), paths["pi1.local"].name
        assert not paths["pi1.local"].exists()  # placeholder path, no real file
        assert event_log.rows == [(5.0, "pi_cameras", "capture", "ok",
                                    f"host=pi1.local file={paths['pi1.local']}")]

    def test_no_real_ssh_touched(self, monkeypatch):
        """The whole point: a simulated run must never call _connect()."""
        arr = CameraArray(hosts=["pi1.local"], simulated=True)

        def _fail_if_called(*a, **k):
            raise AssertionError("real SSH _connect() must not be called when simulated")

        monkeypatch.setattr(arr, "_connect", _fail_if_called)
        results = arr.trigger_capture()
        arr.fetch_images(results, "/tmp")  # must not raise


class _FakeSftp:
    def __init__(self, remote_files):
        self.remote_files = remote_files
        self.removed = []
        self.closed = False

    def get(self, remote_path, local_path):
        with open(local_path, "wb") as f:
            f.write(self.remote_files[remote_path])

    def stat(self, remote_path):
        return SimpleNamespace(st_size=len(self.remote_files[remote_path]))

    def remove(self, remote_path):
        if remote_path not in self.remote_files:
            raise FileNotFoundError(remote_path)
        del self.remote_files[remote_path]
        self.removed.append(remote_path)

    def close(self):
        self.closed = True


class _FakeSshClient:
    def __init__(self, sftp):
        self.sftp = sftp
        self.closed = False

    def open_sftp(self):
        return self.sftp

    def close(self):
        self.closed = True


class TestCameraArrayFetchCleanup:
    def test_fetch_images_deletes_remote_after_download(self, tmp_path, monkeypatch):
        remote = {"/tmp/laguna_captures/capture_1.jpg": b"jpeg-bytes"}
        sftp = _FakeSftp(remote)
        client = _FakeSshClient(sftp)
        arr = CameraArray(hosts=["pi1.local"])
        monkeypatch.setattr(arr, "_connect", lambda host: client)

        results = [CaptureResult(hostname="pi1.local", success=True, filename="/tmp/laguna_captures/capture_1.jpg")]
        paths = arr.fetch_images(results, tmp_path)

        assert paths["pi1.local"].read_bytes() == b"jpeg-bytes"
        assert sftp.removed == ["/tmp/laguna_captures/capture_1.jpg"]
        assert remote == {}
        assert sftp.closed and client.closed

    def test_fetch_images_keeps_remote_when_download_fails(self, tmp_path, monkeypatch):
        remote = {"/tmp/laguna_captures/capture_1.jpg": b"jpeg-bytes"}
        sftp = _FakeSftp(remote)

        def _failing_get(remote_path, local_path):
            raise OSError("network drop")

        sftp.get = _failing_get
        client = _FakeSshClient(sftp)
        arr = CameraArray(hosts=["pi1.local"])
        monkeypatch.setattr(arr, "_connect", lambda host: client)

        results = [CaptureResult(hostname="pi1.local", success=True, filename="/tmp/laguna_captures/capture_1.jpg")]
        paths = arr.fetch_images(results, tmp_path)

        assert paths == {}
        assert "/tmp/laguna_captures/capture_1.jpg" in remote
        assert sftp.removed == []
        assert sftp.closed and client.closed

    def test_fetch_images_rejects_empty_download(self, tmp_path, monkeypatch):
        remote = {"/tmp/laguna_captures/capture_1.jpg": b""}
        sftp = _FakeSftp(remote)
        client = _FakeSshClient(sftp)
        arr = CameraArray(hosts=["pi1.local"])
        monkeypatch.setattr(arr, "_connect", lambda host: client)

        results = [CaptureResult(hostname="pi1.local", success=True, filename="/tmp/laguna_captures/capture_1.jpg")]
        paths = arr.fetch_images(results, tmp_path)

        assert paths == {}
        assert sftp.removed == []
        assert sftp.closed and client.closed

    def test_fetch_images_keeps_remote_when_download_is_short(self, tmp_path, monkeypatch):
        remote = {"/tmp/laguna_captures/capture_1.jpg": b"jpeg-bytes"}
        sftp = _FakeSftp(remote)

        def _short_get(remote_path, local_path):
            with open(local_path, "wb") as f:
                f.write(remote[remote_path][:4])

        sftp.get = _short_get
        arr = CameraArray(hosts=["pi1.local"])
        monkeypatch.setattr(arr, "_connect", lambda host: _FakeSshClient(sftp))

        results = [CaptureResult(hostname="pi1.local", success=True, filename="/tmp/laguna_captures/capture_1.jpg")]
        paths = arr.fetch_images(results, tmp_path)

        assert paths == {}
        assert sftp.removed == []
        leftovers = [p for p in tmp_path.rglob("*") if p.is_file()]
        assert [p.parent for p in leftovers] == [tmp_path / "pi1.local"]
        assert leftovers[0].name.startswith("pi1.local_") and leftovers[0].name.endswith(".jpg.part")

    def test_fetch_images_keeps_the_capture_when_remote_removal_fails(self, tmp_path, monkeypatch):
        remote = {"/tmp/laguna_captures/capture_1.jpg": b"jpeg-bytes"}
        sftp = _FakeSftp(remote)

        def _failing_remove(remote_path):
            raise PermissionError(remote_path)

        sftp.remove = _failing_remove
        arr = CameraArray(hosts=["pi1.local"])
        monkeypatch.setattr(arr, "_connect", lambda host: _FakeSshClient(sftp))

        results = [CaptureResult(hostname="pi1.local", success=True, filename="/tmp/laguna_captures/capture_1.jpg")]
        paths = arr.fetch_images(results, tmp_path)

        assert paths["pi1.local"].read_bytes() == b"jpeg-bytes"
        assert "/tmp/laguna_captures/capture_1.jpg" in remote

    def test_fetch_images_can_preserve_remote_when_requested(self, tmp_path, monkeypatch):
        remote = {"/tmp/laguna_captures/capture_1.jpg": b"jpeg-bytes"}
        sftp = _FakeSftp(remote)
        client = _FakeSshClient(sftp)
        arr = CameraArray(hosts=["pi1.local"])
        monkeypatch.setattr(arr, "_connect", lambda host: client)

        results = [CaptureResult(hostname="pi1.local", success=True, filename="/tmp/laguna_captures/capture_1.jpg")]
        paths = arr.fetch_images(results, tmp_path, delete_remote=False)

        assert paths["pi1.local"].read_bytes() == b"jpeg-bytes"
        assert sftp.removed == []
        assert "/tmp/laguna_captures/capture_1.jpg" in remote


class TestOutputDir:
    """#95: one default, and the array honours a configured output_dir itself."""

    def test_default_is_the_single_constant(self):
        from pathlib import Path

        from laguna.camera.network import DEFAULT_PI_OUTPUT_DIR

        assert CameraArray(hosts=["pi1.local"]).output_dir == Path(DEFAULT_PI_OUTPUT_DIR)

    def test_runner_uses_the_same_constant(self):
        import inspect

        from laguna.experiment import runner

        assert "./captures/pi" not in inspect.getsource(runner)

    def test_explicit_output_dir_is_expanded(self, monkeypatch):
        from pathlib import Path

        monkeypatch.setenv("HOME", "/home/someone")
        arr = CameraArray(hosts=["pi1.local"], output_dir="~/frames")
        assert arr.output_dir == Path("/home/someone/frames")

    def test_from_config_reads_output_dir(self, tmp_path):
        import yaml

        from laguna.config import Config

        cfg_file = tmp_path / "c.yaml"
        cfg_file.write_text(yaml.safe_dump({
            "pi_cameras": {"hosts": ["a.local"], "output_dir": str(tmp_path / "drive")}}))
        assert CameraArray.from_config(Config(str(cfg_file))).output_dir == tmp_path / "drive"

    def test_from_config_without_output_dir_uses_the_default(self, tmp_path):
        import yaml

        from laguna.camera.network import DEFAULT_PI_OUTPUT_DIR
        from laguna.config import Config

        cfg_file = tmp_path / "c.yaml"
        cfg_file.write_text(yaml.safe_dump({"pi_cameras": {"hosts": ["a.local"]}}))
        arr = CameraArray.from_config(Config(str(cfg_file)))
        assert str(arr.output_dir) == str(__import__("pathlib").Path(DEFAULT_PI_OUTPUT_DIR))
