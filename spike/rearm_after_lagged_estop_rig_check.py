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

Before the pump or any valve is exercised, --rig runs a PREFLIGHT on the
confluence node (see preflight()): broker stability, that both status topics
are publishing, and N command/reply round trips per channel using only
safe-direction commands (stop_motor, close qin, close qaux; nothing opens a
valve or starts the pump). It reports latency, timeouts, rejected replies and
late replies, and the run stops if the node is not healthy. --preflight-only
stops after that, with the pump never started.

Before --rig: water path safe to run, someone at the flume, and the
./ESTOP sentinel file (touch ./ESTOP) or the VFD's own stop within reach.
Ctrl+C at any point estops the lab.

    python spike/rearm_after_lagged_estop_rig_check.py --config config/config_phase2.yaml
    python spike/rearm_after_lagged_estop_rig_check.py --config config/config_phase2.yaml \\
        --rig --pump-lpm 1 --lag 10
    python spike/rearm_after_lagged_estop_rig_check.py --config config/config_phase2.yaml --rig --preflight-only
"""

import argparse
import json
import statistics
import sys
import threading
import time
import uuid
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
    """Run lab.resume() on a thread; out["dt"] is measured inside it.

    Timed in the thread, not by the caller: the caller stops to ask the human
    questions, and that wait must not count as resume() time.
    """
    out = {}

    def target():
        t0 = time.monotonic()
        try:
            out["r"] = lab.resume()
        finally:
            out["dt"] = time.monotonic() - t0

    t = threading.Thread(target=target, daemon=True)
    t.start()
    return t, out


# ---------------------------------------------------------------------------
# Confluence-node preflight
# ---------------------------------------------------------------------------

#: Safe-direction commands only: nothing here starts the pump or opens a valve.
PROBES = (
    ("vfd stop_motor", "vfd", "stop_motor", None),
    ("valve close qin", "valve", "set_io", {"channel": 0, "state": False}),
    ("valve close qaux", "valve", "set_io", {"channel": 1, "state": False}),
)


def probe_channel(mqtt, commands_topic, replies_topic, command, args, n, timeout, late_s):
    """Send `command` n times and report what the node did with each.

    Built on the same envelope as laguna.mqtt.request_reply.request(), but it
    keeps listening for `late_s` after a timeout: a reply that shows up late
    means the node is slow, one that never shows up means it never handled
    the command (or the reply was lost).

    Returns:
        Dict with latencies_s (answered ok), timeouts, late (timed out but
        answered within late_s, with seconds), rejected (replies with ok False).
    """
    result = {"latencies_s": [], "timeouts": 0, "late": [], "rejected": []}
    mqtt.subscribe(replies_topic)
    for _ in range(n):
        request_id = uuid.uuid4().hex
        mqtt.drain(replies_topic)
        t0 = time.monotonic()
        mqtt.publish(commands_topic, {"request_id": request_id, "command": command, "args": args or {}})
        reply, deadline = None, t0 + timeout
        while time.monotonic() < deadline and reply is None:
            for msg in mqtt.drain(replies_topic):
                if isinstance(msg, dict) and msg.get("request_id") == request_id:
                    reply = msg
            time.sleep(0.02)
        if reply is not None:
            dt = time.monotonic() - t0
            if reply.get("ok", True):
                result["latencies_s"].append(dt)
            else:
                result["rejected"].append(reply)
            continue
        result["timeouts"] += 1
        late_deadline = time.monotonic() + late_s
        while time.monotonic() < late_deadline and reply is None:
            for msg in mqtt.drain(replies_topic):
                if isinstance(msg, dict) and msg.get("request_id") == request_id:
                    reply = msg
            time.sleep(0.02)
        if reply is not None:
            result["late"].append(round(time.monotonic() - t0, 2))
        if result["timeouts"] >= 3:
            break  # the node is not answering: do not keep hammering it
    return result


def watch_topic(mqtt, topic, max_s, want=3):
    """Watch `topic` until `want` messages arrive or `max_s` passes.

    Adaptive on purpose: a drive polled over Modbus can publish every several
    seconds, and a fixed short window mistakes that for silence.

    Returns:
        (gaps in seconds between consecutive messages, messages seen, seconds watched)
    """
    mqtt.subscribe(topic)
    mqtt.drain(topic)
    t0 = time.monotonic()
    stamps = []
    while time.monotonic() - t0 < max_s and len(stamps) < want:
        if mqtt.drain(topic):
            stamps.append(time.monotonic())
        time.sleep(0.05)
    return [b - a for a, b in zip(stamps, stamps[1:])], len(stamps), time.monotonic() - t0


def probe_estop_sequence(mqtt, flow, n, timeout, late_s):
    """Send estop's own commands back to back, in estop's order, n times.

    The per-channel probes cannot see a problem that only appears when
    commands arrive in a burst (the failure seen on the rig was the qaux
    close, third in this sequence, getting no reply).

    Returns:
        Per-step dicts like probe_channel()'s, in order.
    """
    steps = (
        (flow._vfd_commands_topic, flow._vfd_replies_topic, "stop_motor", None),
        (flow._valve_commands_topic, flow._valve_replies_topic, "set_io", {"channel": 0, "state": False}),
        (flow._valve_commands_topic, flow._valve_replies_topic, "set_io", {"channel": 1, "state": False}),
    )
    out = [{"latencies_s": [], "timeouts": 0, "late": [], "rejected": []} for _ in steps]
    for _ in range(n):
        for acc, (ct, rt, cmd, cargs) in zip(out, steps):
            r = probe_channel(mqtt, ct, rt, cmd, cargs, 1, timeout, late_s)
            acc["latencies_s"] += r["latencies_s"]
            acc["timeouts"] += r["timeouts"]
            acc["late"] += r["late"]
            acc["rejected"] += r["rejected"]
    return out


def preflight(lab, args):
    """Diagnose the confluence node before anything is actuated.

    Checks, in order: the broker connection stays up through a quiet window;
    both status topics keep publishing; and each command channel answers
    n round trips quickly with no timeouts, rejections or late replies.

    Returns:
        True if the node looks healthy enough to continue.
    """
    flow = lab.flow
    mqtt = flow._mqtt
    print(f"\n== PREFLIGHT: confluence node ({mqtt._host}:{mqtt._port}) ==")

    drops = []
    if mqtt._client is not None:
        original = mqtt._on_disconnect

        def counting(client, userdata, rc):
            drops.append((time.monotonic(), rc))
            original(client, userdata, rc)

        mqtt._client.on_disconnect = counting

    status_ok = True
    for label, topic in (("vfd status", flow._vfd_status_topic), ("valve status", flow._valve_status_topic)):
        gaps, count, watched = watch_topic(mqtt, topic, args.watch_s)
        detail = (f"{count} msgs in {watched:.1f}s, gap median {statistics.median(gaps):.2f}s max {max(gaps):.2f}s"
                  if gaps else f"{count} msgs in {watched:.1f}s")
        status_ok &= record(f"P {label} topic is publishing (>=2 msgs within {args.watch_s:g}s)", count >= 2, detail)

    ok = status_ok
    for label, which, command, cargs in PROBES:
        cmd_topic = flow._vfd_commands_topic if which == "vfd" else flow._valve_commands_topic
        rep_topic = flow._vfd_replies_topic if which == "vfd" else flow._valve_replies_topic
        r = probe_channel(mqtt, cmd_topic, rep_topic, command, cargs,
                          args.probe_n, flow._command_timeout_s, args.late_s)
        lat = r["latencies_s"]
        stats = (f"n={len(lat)} median {statistics.median(lat) * 1000:.0f} ms max {max(lat) * 1000:.0f} ms"
                 if lat else "no replies")
        healthy = (not r["timeouts"] and not r["rejected"] and lat and max(lat) <= args.max_latency_s)
        ok &= bool(healthy)
        extra = []
        if r["timeouts"]:
            extra.append(f"{r['timeouts']} TIMEOUT(S)")
        if r["late"]:
            extra.append(f"late replies after {r['late']} s (node is slow, not deaf)")
        if r["timeouts"] and not r["late"]:
            extra.append("no late reply either: command not handled or reply lost")
        if r["rejected"]:
            extra.append(f"rejected: {r['rejected'][0]}")
        record(f"P {label} answers promptly", bool(healthy), "; ".join([stats] + extra))

    seq = probe_estop_sequence(mqtt, flow, args.probe_n, flow._command_timeout_s, args.late_s)
    for (label, *_), r in zip(PROBES, seq):
        lat = r["latencies_s"]
        healthy = not r["timeouts"] and not r["rejected"] and lat and max(lat) <= args.max_latency_s
        ok &= bool(healthy)
        stats = f"n={len(lat)} max {max(lat) * 1000:.0f} ms" if lat else "no replies"
        extra = f"; {r['timeouts']} TIMEOUT(S), late {r['late']}" if r["timeouts"] else ""
        record(f"P estop-order burst: {label}", bool(healthy), stats + extra)

    record("P broker connection stayed up", not drops, f"{len(drops)} unexpected disconnect(s): {drops}" if drops else "")
    return ok and not drops


def run(args):
    lab = FlumeLab(args.config, simulate=not args.rig)
    if args.rig:
        lab.watch_for_safety()
    lab.add("flow")
    if not lab.connect_all():
        print("flow did not connect")
        return
    lab.flow.resume_lag_s = args.lag
    pump_used = False
    try:
        # ---- P. is the node healthy? Nothing is actuated until it is -------
        if args.rig:
            healthy = preflight(lab, args)
            if args.preflight_only:
                print("\n--preflight-only: done, the pump was never started.")
                return
            if not healthy:
                print("\nPreflight FAILED: not touching the pump or valves. Fix the node and re-run.")
                return
            print("\nPreflight passed.")
        else:
            skip("P confluence preflight", "rehearsal: simulated flow has no node")

        # ---- A. get the pump running, then pause it ------------------------
        pump_used = True
        lab.flow.qin = True
        lab.flow.set_flowrate(args.pump_lpm)
        lab.flow.start()
        lab.start(600.0)
        # Past the start lag, so the clock really runs before the pause and
        # "frozen" below means held at a nonzero runtime, not never started.
        time.sleep(args.lag + 3.0)
        lab.pause(reason="rig check: setup pause")
        frozen = lab.clock.elapsed()
        record("A clock ran before the pause", frozen > 1.0, f"{frozen:.1f}s")
        observe(args, "A pump stopped on pause", "Has the pump STOPPED?")

        # ---- B. estop partway through the resume lag -----------------------
        print(f"\n-- resume(), then ESTOP 2 s into the {args.lag:g} s lag --")
        t, out = resume_in_background(lab)
        time.sleep(2.0)
        te = time.monotonic()
        lab.estop(reason="rig check: estop mid-lag")
        estop_s = time.monotonic() - te
        t.join(args.lag + 30)
        record("B estop() returned promptly", estop_s <= args.max_estop_s,
               f"{estop_s:.2f}s (limit {args.max_estop_s:g}s; a valve close with no reply costs the full command timeout)")
        record("B resume() returned (did not hang)", not t.is_alive() and out.get("r") is None)
        record("B rig ESTOPPED", lab.safety_state is SafetyState.ESTOPPED, lab.safety_state.name)
        record("B clock never restarted", abs(lab.clock.elapsed() - frozen) < 0.1,
               f"{lab.clock.elapsed() - frozen:+.3f}s")
        if args.rig:
            st = lab.flow.get_status()
            record("B controller reports qin/qaux closed (CACHED, not a hardware readback)",
                   not st["qin_open"] and not st["qaux_open"], str(st))
        observe(args, "B pump is OFF", "Is the pump OFF / spinning down?")
        observe(args, "B BOTH valves physically CLOSED", "Are qin AND qaux physically CLOSED?")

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
        time.sleep(args.lag * 0.8)
        record("D clock frozen late in the lag", abs(lab.clock.elapsed() - frozen) < 0.1,
               f"{lab.clock.elapsed() - frozen:+.3f}s")
        record("D rig still PAUSED during the lag", lab.safety_state is SafetyState.PAUSED, lab.safety_state.name)
        observe(args, "D pump at flow BEFORE the clock restarts",
                f"{args.lag * 0.8:.0f} s into the lag: is the pump at/near {args.pump_lpm} L/min?")
        t.join(args.lag + 30)
        dt = out.get("dt", float("nan"))
        record("D resume() blocked ~lag (timed inside the thread)", args.lag - 0.5 <= dt <= args.lag + 3.0,
               f"{dt:.2f}s for a {args.lag:g}s lag, including the lagged subsystem's own resume()")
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
        if pump_used:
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
    p.add_argument("--preflight-only", action="store_true",
                   help="with --rig: only diagnose the confluence node; never start the pump")
    p.add_argument("--probe-n", type=int, default=5, help="round trips per command channel in the preflight")
    p.add_argument("--watch-s", type=float, default=20.0,
                   help="most seconds to wait for 3 status messages per topic (stops early once seen)")
    p.add_argument("--late-s", type=float, default=6.0, help="after a timeout, keep listening this long for a late reply")
    p.add_argument("--max-latency-s", type=float, default=1.0, help="slowest acceptable reply in the preflight")
    p.add_argument("--max-estop-s", type=float, default=2.0, help="slowest acceptable lab.estop() in the run")
    args = p.parse_args()
    if args.preflight_only and not args.rig:
        p.error("--preflight-only needs --rig (a rehearsal has no node)")
    if args.rig and args.pump_lpm is None and not args.preflight_only:
        p.error("--rig runs the pump: give --pump-lpm explicitly")
    if args.pump_lpm is None:
        args.pump_lpm = 1.0
    if args.rig:
        if args.preflight_only:
            print("REAL NODE, preflight only: sends stop_motor and CLOSE-qin/CLOSE-qaux commands. "
                  "The pump is never started and no valve is opened.")
        else:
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
