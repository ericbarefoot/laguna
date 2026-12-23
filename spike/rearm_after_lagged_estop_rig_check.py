"""
Rig check — estop during a pump spin-up lag, then rearm() and resume()

Verifies, on the real pump, the behaviour of branch hotfix/rearm-lands-paused:

  1. an estop during resume()'s resume_lag_s wait leaves the pump OFF, the
     valves closed and the experiment clock frozen;
  2. rearm() clears the estop but lands in PAUSED (not RUNNING): clock still
     frozen, scheduler stopped, scheduled actions refused, pump still off;
  3. resume() after that reopens nothing by itself, then runs the spin-up lag
     with the clock frozen, and only afterwards restarts the clock.

NO PUMP RUNS BY DEFAULT. Without --rig this is a software rehearsal on a
simulate=True lab (real scheduler, clock, event log and safety verbs; no
wire). With --rig it connects the real flow controller and RUNS THE PUMP at
--pump-lpm, opens and closes the qin valve, and asks you to confirm each
physical observation. It never touches the gantry.

Before --rig: water path safe to run, someone at the flume, and the
./ESTOP sentinel file (touch ./ESTOP) or the VFD's own stop within reach.
Ctrl+C at any point estops the lab.

    python sandbox/rearm_after_lagged_estop_rig_check.py --config config/config_phase2.yaml
    python sandbox/rearm_after_lagged_estop_rig_check.py --config config/config_phase2.yaml \\
        --rig --pump-lpm 1 --lag 10
"""

import argparse
import json
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from laguna import FlumeLab  # noqa: E402
from laguna.safety import SafetyState  # noqa: E402

RESULTS = []


def record(name, ok, detail=""):
    status = "PASS" if ok else "FAIL"
    RESULTS.append({"name": name, "status": status, "detail": str(detail)})
    print(f"{status:<5} {name}" + (f" — {detail}" if detail else ""))
    return ok


def skip(name, why):
    RESULTS.append({"name": name, "status": "SKIP", "detail": why})
    print(f"SKIP  {name} — {why}")


def observe(args, name, question):
    """A human observation on the rig; skipped in a software rehearsal."""
    if not args.rig:
        skip(name, "rehearsal: nothing physical to observe")
        return True
    return record(name, input(f"{question}  [y/n] ").strip().lower().startswith("y"), "human-confirmed")


def resume_in_background(lab):
    out = {}
    t = threading.Thread(target=lambda: out.setdefault("r", lab.resume()), daemon=True)
    t.start()
    return t, out


def run(args):
    lab = FlumeLab(args.config, simulate=not args.rig)
    if args.rig:
        lab.watch_for_safety()
    lab.add("flow")
    if not lab.connect_all():
        print("flow did not connect")
        return
    lab.flow.resume_lag_s = args.lag
    try:
        # ---- A. get the pump running, then pause it ------------------------
        lab.flow.qin = True
        lab.flow.set_flowrate(args.pump_lpm)
        lab.flow.start()
        lab.start(600.0)
        time.sleep(3.0)
        lab.pause(reason="rig check: setup pause")
        observe(args, "A pump stopped on pause", "Has the pump STOPPED?")
        frozen = lab.clock.elapsed()

        # ---- B. estop partway through the resume lag -----------------------
        print(f"\n-- resume(), then ESTOP 2 s into the {args.lag:g} s lag --")
        t, out = resume_in_background(lab)
        time.sleep(2.0)
        lab.estop(reason="rig check: estop mid-lag")
        t.join(args.lag + 30)
        record("B resume() returned (did not hang)", not t.is_alive() and out.get("r") is None)
        record("B rig ESTOPPED", lab.safety_state is SafetyState.ESTOPPED, lab.safety_state.name)
        record("B clock never restarted", abs(lab.clock.elapsed() - frozen) < 0.1,
               f"{lab.clock.elapsed() - frozen:+.3f}s")
        if args.rig:
            st = lab.flow.get_status()
            record("B qin/qaux closed", not st["qin_open"] and not st["qaux_open"], str(st))
        observe(args, "B pump is OFF", "Is the pump OFF / spinning down?")

        # ---- C. rearm: PAUSED, not RUNNING ---------------------------------
        print("\n-- rearm() --")
        if args.rig:
            input("Clear the cause of the estop (and delete ./ESTOP if you made one), then press Enter: ")
        record("C rearm() succeeded", lab.rearm() is True)
        record("C rig PAUSED, not RUNNING", lab.safety_state is SafetyState.PAUSED, lab.safety_state.name)
        record("C clock still frozen", lab.clock.is_paused and abs(lab.clock.elapsed() - frozen) < 0.1)
        record("C scheduler not running", not lab.scheduler.is_running)
        record("C scheduled actions refused", "PAUSED" in (lab._scheduler_gate() or ""))
        observe(args, "C pump is STILL off after rearm", "Is the pump still OFF?")

        # ---- D. resume: lag first, clock after -----------------------------
        print("\n-- resume() after rearm --")
        if args.rig:
            print("NOTE: estop closed the valves and resume() does not reopen them. Running the pump\n"
                  "against a closed valve is not what you want; the next step reopens qin by hand.")
            if not input("Reopen qin and resume (pump WILL start)?  [y/n] ").strip().lower().startswith("y"):
                skip("D resume after rearm", "not confirmed")
                return
        lab.flow.qin = True
        t, out = resume_in_background(lab)
        t0 = time.monotonic()
        time.sleep(args.lag * 0.8)
        record("D clock frozen late in the lag", abs(lab.clock.elapsed() - frozen) < 0.1,
               f"{lab.clock.elapsed() - frozen:+.3f}s")
        record("D rig still PAUSED during the lag", lab.safety_state is SafetyState.PAUSED, lab.safety_state.name)
        observe(args, "D pump at flow BEFORE the clock restarts",
                f"{args.lag * 0.8:.0f} s into the lag: is the pump at/near {args.pump_lpm} L/min?")
        t.join(args.lag + 30)
        dt = time.monotonic() - t0
        record("D resume() blocked ~lag", args.lag - 0.5 <= dt <= args.lag + 5.0, f"{dt:.2f}s")
        record("D rig RUNNING", lab.safety_state is SafetyState.RUNNING, lab.safety_state.name)
        e0 = lab.clock.elapsed()
        time.sleep(1.0)
        record("D clock running", lab.clock.elapsed() > e0 + 0.5)
        record("D scheduler running", lab.scheduler.is_running)
    except BaseException as exc:  # noqa: BLE001 — incl. Ctrl+C: halt first, report after
        print(f"\n!! {type(exc).__name__}: {exc} — estopping")
        lab.estop(reason=f"rig check aborted: {type(exc).__name__}")
        record("script ran to completion", False, f"{type(exc).__name__}: {exc}")
    finally:
        if lab.safety_state not in (SafetyState.ESTOPPED, SafetyState.STOPPED):
            lab.end_run(reason="rig check finished")
        observe(args, "E pump OFF at the end", "Is the pump OFF now?")
        lab.disconnect_all()


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--config", required=True, help="rig config with a flow: section")
    p.add_argument("--rig", action="store_true", help="REAL flow controller; RUNS THE PUMP")
    p.add_argument("--pump-lpm", type=float, default=None, help="flow rate for the pump (required with --rig)")
    p.add_argument("--lag", type=float, default=10.0, help="resume_lag_s to apply to the flow subsystem")
    args = p.parse_args()
    if args.rig and args.pump_lpm is None:
        p.error("--rig runs the pump: give --pump-lpm explicitly")
    if args.pump_lpm is None:
        args.pump_lpm = 1.0
    if args.rig:
        print(f"REAL RIG: pump at {args.pump_lpm:g} L/min, lag {args.lag:g} s. Ctrl+C estops.")
        if not input("Water path safe, someone at the flume, stop within reach?  [y/n] ").strip().lower().startswith("y"):
            print("not confirmed; nothing was started")
            return 1
    run(args)

    counts = {s: sum(r["status"] == s for r in RESULTS) for s in ("PASS", "FAIL", "SKIP")}
    print("\n", counts)
    out_dir = Path("tmp/rig_validation")
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"rearm_check_{datetime.now():%Y%m%d_%H%M%S}.json"
    out.write_text(json.dumps({"rig": args.rig, "lag": args.lag, "results": RESULTS}, indent=2))
    print("saved", out)
    return 1 if counts["FAIL"] else 0


if __name__ == "__main__":
    sys.exit(main())
