"""``lab.start()`` and ``lab.experiment()`` must refuse a rig that is not RUNNING.

They used to log "Experiment started" and run the clock and scheduler whatever
the safety state, while the scheduler's gate refused every action: experiment
time passed and nothing was collected.
"""

import threading
import time
from pathlib import Path

import pytest

from laguna import FlumeLab
from laguna.safety import SafetyState

HALTS = {
    "paused": (["pause"], SafetyState.PAUSED),
    "stopped": (["end_run"], SafetyState.STOPPED),
    "estopped": (["estop"], SafetyState.ESTOPPED),
    "rearmed": (["estop", "rearm"], SafetyState.PAUSED),
}


def _lab():
    lab = FlumeLab(simulate=True)
    fired = []
    for t in (0.0, 0.1, 0.2):
        lab.scheduler.at(t, lambda t=t: fired.append(t), name=f"at_{t}")
    return lab, fired


def _call(lab, verbs):
    for verb in verbs:
        getattr(lab, verb)()


def _wait(pred, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def _manifests():
    return list(Path("runs").rglob("run.json"))


@pytest.mark.parametrize("verbs, state", HALTS.values(), ids=HALTS.keys())
def test_start_is_refused_and_leaves_no_trace(verbs, state):
    lab, fired = _lab()
    _call(lab, verbs)
    log = Path(lab.event_log._path)
    before = log.read_text()
    threads = set(threading.enumerate())

    with pytest.raises(RuntimeError, match=state.name) as err:
        lab.start(0.3)

    assert "lab.resume()" in str(err.value)
    assert ("lab.rearm()" in str(err.value)) is (state is not SafetyState.PAUSED)
    assert lab.safety_state is state, "start() must not resume the rig itself"
    assert not lab.clock.is_running and lab.clock.elapsed() == 0.0
    assert not lab.scheduler.is_running
    assert set(threading.enumerate()) <= threads
    assert lab.run.started_wall is None and not _manifests()
    assert log.read_text() == before
    assert lab._duration is None and lab._start_wall is None
    assert fired == []


@pytest.mark.parametrize("verbs", [
    [],
    ["pause", "resume"],
    ["end_run", "rearm", "resume"],
    ["estop", "rearm", "resume"],
], ids=lambda v: "-".join(v) or "fresh")
def test_start_collects_everything_on_a_running_rig(verbs):
    lab, fired = _lab()
    _call(lab, verbs)

    lab.start(0.3).join(timeout=5)

    assert sorted(fired) == [0.0, 0.1, 0.2]
    assert _manifests()


def test_start_works_after_a_refusal_and_the_recovery_it_names():
    lab, fired = _lab()
    lab.estop()
    with pytest.raises(RuntimeError):
        lab.start(0.3)

    lab.rearm()
    lab.resume()
    lab.start(0.3).join(timeout=5)

    assert sorted(fired) == [0.0, 0.1, 0.2]


@pytest.mark.parametrize("verb, expected", [
    (None, "already begun"),
    ("pause", r"lab\.resume\(\) to continue"),
    ("end_run", "new FlumeLab"),
    ("estop", r"lab\.rearm\(\) and then lab\.resume\(\) to continue"),
])
def test_a_second_start_is_refused_without_touching_the_first_run(verb, expected):
    lab, _ = _lab()
    thread = lab.start(60)
    if verb:
        getattr(lab, verb)()
    started = lab._start_wall

    with pytest.raises(RuntimeError, match=expected):
        lab.start(5)

    assert lab._duration == 60, "resume() would run the wrong remaining time"
    assert lab._start_wall == started
    lab.estop()
    thread.join(timeout=2)


def test_a_new_lab_in_the_same_process_can_run_after_the_first_ended():
    first, _ = _lab()
    first.start(0.3).join(timeout=5)
    assert first.safety_state is SafetyState.STOPPED
    first.disconnect_all()

    second, fired = _lab()
    second.start(0.3).join(timeout=5)

    assert sorted(fired) == [0.0, 0.1, 0.2]
    assert second.run.run_id != first.run.run_id


@pytest.mark.parametrize("verb, state", [
    ("pause", SafetyState.PAUSED),
    ("end_run", SafetyState.STOPPED),
    ("estop", SafetyState.ESTOPPED),
])
class TestHaltDuringStart:
    """A halt landing while start() is under way must win, and lose no actions."""

    def _assert_halted_with_nothing_lost(self, lab, fired, thread, state):
        thread.join(timeout=2)
        assert not thread.is_alive()
        assert lab.safety_state is state
        assert lab.clock.is_paused and not lab.scheduler.is_running
        assert fired == []
        if state is SafetyState.STOPPED:
            return
        if state is SafetyState.ESTOPPED:
            assert lab.rearm() is True
        resumed = lab.resume()
        assert resumed is not None
        resumed.join(timeout=5)
        assert sorted(fired) == [0.0, 0.1, 0.2]

    def test_before_the_scheduler_thread_begins(self, monkeypatch, verb, state):
        lab, fired = _lab()
        started = lab.run.started

        def halt_then_write():
            getattr(lab, verb)()
            started()

        monkeypatch.setattr(lab.run, "started", halt_then_write)

        self._assert_halted_with_nothing_lost(lab, fired, lab.start(0.3), state)

    def test_just_before_stop_can_reach_the_loop(self, monkeypatch, verb, state):
        """The verb has signalled the scheduler, but not yet frozen the clock."""
        lab, fired = _lab()
        real_run = lab.scheduler.run
        in_pause, release = threading.Event(), threading.Event()

        def slow_quiesce(*args, **kwargs):
            in_pause.set()
            release.wait(5)
            return []

        halt = threading.Thread(target=getattr(lab, verb), daemon=True)

        def run_after_halt(*args, **kwargs):
            halt.start()
            assert in_pause.wait(2)
            real_run(*args, **kwargs)

        with monkeypatch.context() as patch:
            patch.setattr(lab, "_for_each_subsystem", slow_quiesce)
            # Keeps the clock running until the verb's own, later clock.pause().
            patch.setattr(lab.scheduler, "stop", lambda: lab.scheduler._stop_event.set())
            patch.setattr(lab.scheduler, "run", run_after_halt)
            thread = lab.start(0.3)
            thread.join(timeout=2)
            skipped = "skipped" in Path(lab.event_log._path).read_text()
            release.set()
            halt.join(timeout=2)
        assert not skipped, "a T=0 action was refused and used up"

        self._assert_halted_with_nothing_lost(lab, fired, thread, state)

    def test_waiting_for_the_state_lock(self, monkeypatch, verb, state):
        """A halt that arrives mid-check waits, then freezes the new clock."""
        lab, fired = _lab()
        real = lab._start_refusal
        halt = threading.Thread(target=getattr(lab, verb), daemon=True)

        def check(entry_point):
            result = real(entry_point)
            if lab._state_lock.locked():  # not the first check, made before taking the gantry
                halt.start()
                time.sleep(0.05)
            return result

        monkeypatch.setattr(lab, "_start_refusal", check)
        # Hold the scheduler thread back until the halt is through.
        started = lab.run.started
        monkeypatch.setattr(lab.run, "started", lambda: (halt.join(2), started()))

        self._assert_halted_with_nothing_lost(lab, fired, lab.start(0.3), state)


class TestExperimentContextManager:
    """lab.experiment() is the other way to begin a run, with the same gate."""

    @pytest.mark.parametrize("verbs, state", HALTS.values(), ids=HALTS.keys())
    def test_refused_on_a_halted_rig_and_leaves_no_trace(self, verbs, state):
        lab, fired = _lab()
        checkpoint = Path("cp.json")
        checkpoint.write_text('{"events": []}')
        _call(lab, verbs)
        log = Path(lab.event_log._path)
        before = log.read_text()
        entered = []

        with pytest.raises(RuntimeError, match=state.name) as err:
            with lab.experiment(checkpoint_file=str(checkpoint)):
                entered.append(True)

        assert "lab.resume(), then lab.experiment() again" in str(err.value)
        assert entered == [] and fired == []
        assert lab.safety_state is state
        assert not lab.clock.is_running and lab.clock.elapsed() == 0.0
        assert lab.run.started_wall is None and not _manifests()
        assert log.read_text() == before
        assert [p.name for p in Path(".").glob("cp.json*")] == ["cp.json"], (
            "the checkpoint of the run to recover was moved aside"
        )

    @pytest.mark.parametrize("verbs", [
        [], ["estop", "rearm", "resume"],
    ], ids=["fresh", "recovered"])
    def test_collects_everything_on_a_running_rig(self, verbs):
        lab, fired = _lab()
        _call(lab, verbs)

        with lab.experiment(checkpoint_file="cp.json"):
            lab.scheduler.run(0.3)

        assert _wait(lambda: len(fired) == 3)

    def test_refused_while_a_run_is_under_way(self):
        lab, _ = _lab()
        thread = lab.start(60)

        with pytest.raises(RuntimeError, match="already begun"):
            with lab.experiment(checkpoint_file="cp.json"):
                pass

        assert lab.clock.is_running and not lab.clock.is_paused
        assert lab.run.ended_wall is None, "the first run was closed out"
        lab.estop()
        thread.join(timeout=2)

    def test_a_halt_while_the_checkpoint_loads_is_refused(self, monkeypatch):
        import laguna.core as core

        lab, _ = _lab()
        real = core.CheckpointStore

        def halt_then_load(*args, **kwargs):
            lab.estop()
            return real(*args, **kwargs)

        monkeypatch.setattr(core, "CheckpointStore", halt_then_load)

        Path("cp.json").write_text('{"events": [1]}')

        with pytest.raises(RuntimeError, match="ESTOPPED"):
            with lab.experiment(checkpoint_file="cp.json"):
                pass

        assert not lab.clock.is_running and not _manifests()
        kept = [p.read_text() for p in Path(".").glob("cp.json*")]
        assert kept == ['{"events": [1]}'], "the old checkpoint must survive, if only as .bak"

    @pytest.mark.parametrize("verb", [None, "pause", "end_run", "estop"])
    @pytest.mark.parametrize("entry_point", ["start", "experiment"])
    def test_a_second_run_is_refused_after_the_block_has_exited(self, entry_point, verb):
        """It would reuse the run_id and overwrite run.json's started_wall."""
        lab, _ = _lab()
        with lab.experiment(checkpoint_file="cp.json"):
            pass
        if verb:
            getattr(lab, verb)()
        (manifest,) = _manifests()
        before = manifest.read_text()

        with pytest.raises(RuntimeError, match="new FlumeLab") as err:
            if entry_point == "start":
                lab.start(0.3)
            else:
                with lab.experiment(checkpoint_file="cp.json"):
                    pass

        assert "resume()" not in str(err.value), "there is no run left to continue"
        assert manifest.read_text() == before
