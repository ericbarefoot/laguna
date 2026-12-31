"""Shared pytest configuration for the laguna test suite."""

from pathlib import Path

import pytest

from laguna.robot.macron import commands as _macron_commands
from laguna.robot.macron import homing as _macron_homing


@pytest.fixture(autouse=True)
def _no_real_move_polling_sleeps(monkeypatch):
    """Collapse the sparse move-completion polling delays for offline tests.

    commands.poll_until_move_finished deliberately sleeps through most of a
    move's predicted duration and then polls every SPARSE_POLL_INTERVAL_S
    (0.5s) — that pacing is the point on real hardware (see that function's
    module note), but against FakeSnapConnection there is no physical move
    to wait for, and honoring it would add seconds of pure sleeping to the
    suite. Zeroing both knobs keeps the polling *logic* under test while
    removing the wall-clock cost.
    """
    monkeypatch.setattr(_macron_commands, "SPARSE_POLL_INTERVAL_S", 0.0)
    monkeypatch.setattr(_macron_commands, "PREDICTED_SLEEP_FRACTION", 0.0)
    monkeypatch.setattr(_macron_homing, "BRAKE_RELEASE_SETTLE_S", 0.0)


# Files laguna writes relative to the working directory. Tests must never touch
# the real ones: experiment_events.csv in particular ships as metadata with
# published data, and a test appending to it would mix rows into a real log.
_CWD_ARTIFACTS = (
    "experiment_events.csv",
    "experiment_events_simulated.csv",
    "experiment_checkpoint.json",
    "runs",
    "captures",
    "logs",
)
_REPO_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(autouse=True)
def _isolated_working_directory(tmp_path_factory, monkeypatch):
    """Run every test in its own empty working directory.

    laguna's defaults are relative paths (``./experiment_events.csv``,
    ``./runs``, ``./captures``), so a test that builds a FlumeLab without
    overriding them writes into whatever the working directory is. Isolating it
    stops tests leaking rows and folders into the repo root or into each other
    (GH #105). A test that needs a particular directory still calls
    ``monkeypatch.chdir`` itself.
    """
    monkeypatch.chdir(tmp_path_factory.mktemp("cwd"))


def _snapshot(root: Path) -> dict:
    snap = {}
    for name in _CWD_ARTIFACTS:
        path = root / name
        if path.is_file():
            snap[name] = ("file", path.stat().st_size)
        elif path.is_dir():
            snap[name] = ("dir", sum(1 for _ in path.rglob("*")))
    return snap


@pytest.fixture(autouse=True, scope="session")
def _suite_leaves_the_repo_root_alone():
    """Fail the session if any test run changed laguna's working-directory files.

    Anything pre-existing is compared by size / entry count, so a stray file
    left from before this guard existed does not itself fail the run; only a
    change during the run does.
    """
    before = _snapshot(_REPO_ROOT)
    yield
    after = _snapshot(_REPO_ROOT)
    changed = sorted(name for name in set(before) | set(after) if before.get(name) != after.get(name))
    assert not changed, (
        f"the test run wrote to the repo root: {changed}. A test is using a "
        "relative laguna path outside the isolated working directory (see GH #105)."
    )
