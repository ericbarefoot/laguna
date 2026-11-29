#!/usr/bin/env python3
"""Camera agent — runs on each Raspberry Pi.

CameraArray copies this file to /tmp/laguna_camera_agent.py and runs it with
a bare `python3`. The Pi does not have the laguna package installed, so this
file must stay standalone and must not import laguna.

Invoked by the coordinator over SSH:
    python3 camera_agent.py capture <target_unix_timestamp> [output_dir] [--controls JSON]
    python3 camera_agent.py calibrate [output_dir] [--warmup-s SECONDS]

``capture`` waits until target_unix_timestamp, takes one image, then writes a
single JSON line to stdout with timing metadata.

* Without ``--controls`` it uses picamzero, i.e. libcamera's automatic
  exposure and white balance (historical behaviour).
* With ``--controls`` it uses picamera2 directly, switches AE/AWB off and
  applies the fixed exposure time, gain and colour gains. If picamera2 is
  missing it returns an error rather than capturing in auto mode: a frame at
  the wrong exposure cannot be retaken.

``calibrate`` lets AE/AWB converge, then reports the values they settled on
(and a preview frame) for an operator to confirm. It is never run on a
schedule.
"""

import argparse
import importlib
import inspect
import json
import statistics
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

# Open the camera this long before target_time so camera start-up and
# settling are over before the target instead of delaying the capture. Camera
# start-up plus settling can take
# several seconds at still resolution, so this is generous; the coordinator
# uses a longer lead time in locked modes to make room for it.
PREOPEN_S = 6.0

# Settling is bounded by time, never by frame count alone: after set_controls()
# the agent discards frames until the camera reports the requested values (and
# at least this many frames have gone by, since exposure and gain land a few
# frames late), but gives up at target_time rather than capture late. A frame
# that still differs is reported as it is and flagged by the coordinator.
MIN_SETTLE_FRAMES = 3
SETTLE_TOLERANCE = 0.05

# Lower bound for FrameDurationLimits; libcamera clamps it to what the sensor
# mode supports. The upper bound is derived from the requested exposure.
FRAME_DURATION_MIN_US = 100
FRAME_DURATION_MARGIN_US = 100_000

# A SensorTimestamp converted to wall time is trusted only if it falls in the
# window around the capture call; otherwise the call-based times are used.
SENSOR_TIME_SLACK_S = 2.0

# Calibration reports an AE limit when the converged exposure reaches this
# fraction of the frame duration, or gain reaches this fraction of its maximum.
AT_LIMIT_FRACTION = 0.95

# Calibration samples frames over at least this long, and at least this many
# frames, after the warm-up, so slow AE drift shows up as spread.
CALIBRATION_WINDOW_S = 3.0
CALIBRATION_MIN_SAMPLES = 8
CALIBRATION_MAX_WINDOW_S = 30.0

# Relative spread (max-min)/median across the sampled frames at or below
# which AE/AWB are considered converged.
CONVERGED_SPREAD = 0.05


def utc_local_ts() -> tuple[str, str]:
    """Return (utc_str, local_str) with millisecond precision for log lines.

    Kept in this file on purpose: the script is executed on the Pi, outside
    the laguna package.
    """
    now = time.time()
    utc = time.strftime("%H:%M:%S", time.gmtime(now)) + f".{int(now % 1 * 1000):03d}Z"
    local = time.strftime("%H:%M:%S", time.localtime(now))
    return utc, local


def _log(msg: str) -> None:
    """Write a timestamped progress line to stderr so the coordinator can stream it."""
    utc, local = utc_local_ts()
    print(f"[agent {utc}/{local}] {msg}", file=sys.stderr, flush=True)


def _timestamp_name(target_time: float) -> str:
    """Millisecond UTC stamp used in capture file names."""
    return datetime.fromtimestamp(target_time, tz=timezone.utc).strftime("%Y%m%dT%H%M%S%f")[:-3] + "Z"


def _import_picamera2():
    """Return the ``Picamera2`` class, or None if picamera2 is not installed."""
    try:
        return importlib.import_module("picamera2").Picamera2
    except ImportError:
        return None


def _frame_values(metadata: dict) -> dict:
    """Pick exposure-relevant fields out of a libcamera metadata dict."""
    cg = metadata.get("ColourGains")
    return {
        "exposure_time_us": metadata.get("ExposureTime"),
        "analogue_gain": metadata.get("AnalogueGain"),
        "colour_gains": [float(cg[0]), float(cg[1])] if cg is not None else None,
        "frame_duration_us": metadata.get("FrameDuration"),
    }


def _sensor_wall_time(metadata: dict, t_before: float, t_after: float) -> "float | None":
    """Wall-clock time the sensor began exposing the frame, or None if unusable.

    ``capture_request()`` blocks until a frame arrives, so the time the call
    was made says nothing reliable about when the shutter fired (the frame can
    start up to a frame period earlier, and the call returns after readout and
    save). libcamera's ``SensorTimestamp`` is the instant the first row was
    exposed, in ns on CLOCK_BOOTTIME; the offset to wall time is read now.

    Args:
        metadata: Frame metadata from the request.
        t_before: Wall time just before ``capture_request()``.
        t_after: Wall time after the frame was saved.

    Returns:
        Wall time (s), or None if there is no timestamp, the platform has no
        CLOCK_BOOTTIME, or the converted time falls outside the call window
        (a wrong clock assumption is detected, not trusted).
    """
    ts = metadata.get("SensorTimestamp")
    clock = getattr(time, "CLOCK_BOOTTIME", None)
    if ts is None or clock is None:
        return None
    wall = (time.time_ns() - time.clock_gettime_ns(clock) + int(ts)) / 1e9
    if not (t_before - SENSOR_TIME_SLACK_S <= wall <= t_after + SENSOR_TIME_SLACK_S):
        _log(f"WARNING: SensorTimestamp maps {wall - t_before:+.3f}s from the capture call; ignoring")
        return None
    return wall


def _check_controls(controls: dict) -> dict:
    """Validate a controls dict from the coordinator; raise ValueError if unusable."""
    try:
        t = float(controls["exposure_time_us"])
        g = float(controls["analogue_gain"])
        r, b = (float(v) for v in controls["awb_gains"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"bad controls {controls!r}: {exc}") from None
    if not (t >= 1 and g >= 1 and r > 0 and b > 0):
        raise ValueError(f"controls out of range: {controls!r}")
    return {"exposure_time_us": int(round(t)), "analogue_gain": g, "awb_gains": (r, b)}


def _controls_applied(metadata: dict, fixed: dict) -> bool:
    """True if a frame's reported values match the requested fixed controls."""
    got = _frame_values(metadata)
    cg = got["colour_gains"]
    if got["exposure_time_us"] is None or got["analogue_gain"] is None or cg is None:
        return False
    pairs = (
        (got["exposure_time_us"], fixed["exposure_time_us"]),
        (got["analogue_gain"], fixed["analogue_gain"]),
        (cg[0], fixed["awb_gains"][0]),
        (cg[1], fixed["awb_gains"][1]),
    )
    return all(abs(g - w) <= SETTLE_TOLERANCE * abs(w) for g, w in pairs)


def _control_max(cam, name: str) -> "float | None":
    """Largest value the camera accepts for a control, or None if unknown."""
    try:
        return float(cam.camera_controls[name][1])
    except Exception:
        return None


def _ae_limits(med: dict, frame_durations: list, gain_max: "float | None") -> list:
    """Describe any AE limit the converged values are sitting on.

    AE converging is not the same as AE having enough range: in a dim scene
    it stops at the frame-duration ceiling on exposure and the gain maximum,
    and every locked frame is then under-exposed or noisy.

    Returns:
        Human-readable strings, empty if the values are comfortably inside range.
    """
    out = []
    durations = [d for d in frame_durations if d]
    if durations:
        fd = statistics.median(durations)
        if med["exposure_time_us"] >= AT_LIMIT_FRACTION * fd:
            out.append(
                f"exposure {med['exposure_time_us']:.0f}us is at the frame-duration "
                f"ceiling ({fd:.0f}us)"
            )
    if gain_max and med["analogue_gain"] >= AT_LIMIT_FRACTION * gain_max:
        out.append(f"gain {med['analogue_gain']:.2f} is at the sensor maximum ({gain_max:g})")
    return out


def _request_after(cam, flush_wall_time: float):
    """Capture a request whose frame began exposing after ``flush_wall_time``.

    A plain ``capture_request()`` returns whichever frame completes next, and
    that frame can have started exposing a frame or more before the call, so
    the shutter fires "early" by an amount that differs per Pi. With
    ``flush=<timestamp>`` picamera2 discards frames that started before it.
    The timestamp is compared with ``SensorTimestamp`` on the monotonic clock,
    which differs from CLOCK_BOOTTIME only by time spent suspended; a Pi
    running a capture agent does not suspend.

    Args:
        cam: The started ``Picamera2``.
        flush_wall_time: Wall-clock time (s) before which frames are discarded.

    Returns:
        ``(request, flushed)`` — ``flushed`` is False if this picamera2 has no
        ``flush`` argument, in which case the next frame is returned as before.
    """
    try:
        has_flush = "flush" in inspect.signature(cam.capture_request).parameters
    except (TypeError, ValueError):
        has_flush = False
    if not has_flush:
        _log("WARNING: this picamera2 has no capture_request(flush=...); frame may start early")
        return cam.capture_request(), False
    mono_ns = time.monotonic_ns() + int((flush_wall_time - time.time()) * 1e9)
    return cam.capture_request(flush=mono_ns), True


def _wait_until(target_time: float) -> None:
    """Sleep until the wall-clock time ``target_time``."""
    wait = target_time - time.time()
    if wait > 0:
        time.sleep(wait)


def _capture_locked(target_time: float, output_dir: str, controls: dict) -> dict:
    """Capture one frame with AE/AWB off and fixed controls (picamera2)."""
    Picamera2 = _import_picamera2()
    if Picamera2 is None:
        _log("ERROR: picamera2 not available — refusing to capture in auto mode")
        return {"error": "picamera2 not available on this host; cannot apply fixed exposure"}
    try:
        fixed = _check_controls(controls)
    except ValueError as exc:
        return {"error": str(exc)}

    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    wait = target_time - time.time()
    if wait < -2.0:
        _log(f"ERROR: target_time is {-wait:.3f}s in the past")
        return {
            "error": f"target_time is {-wait:.3f}s in the past — increase lead_time on coordinator"
        }

    if wait > PREOPEN_S:
        _log(f"Sleeping {wait - PREOPEN_S:.3f}s before opening camera...")
        time.sleep(wait - PREOPEN_S)

    cam = Picamera2()
    try:
        cam.configure(cam.create_still_configuration())
        cam.set_controls(
            {
                "AeEnable": False,
                "AwbEnable": False,
                "ExposureTime": fixed["exposure_time_us"],
                "AnalogueGain": fixed["analogue_gain"],
                "ColourGains": fixed["awb_gains"],
                # libcamera clamps exposure to the frame duration, and the
                # still configuration's default limits are short.
                "FrameDurationLimits": (
                    FRAME_DURATION_MIN_US,
                    fixed["exposure_time_us"] + FRAME_DURATION_MARGIN_US,
                ),
            }
        )
        cam.start()
        frames = 0
        while True:
            metadata = cam.capture_metadata()
            frames += 1
            if frames >= MIN_SETTLE_FRAMES and _controls_applied(metadata, fixed):
                break
            if time.time() >= target_time:
                _log(f"WARNING: target reached after {frames} frames before controls settled")
                break
        _log(f"Controls settled after {frames} frames (T{target_time - time.time():+.3f}s)")

        # Ask for the first frame that starts exposing after (target - half a
        # frame), so the frame start lands within half a frame period of the
        # target instead of anywhere in the preceding frames. Start waiting at
        # that instant, not at the target, or the frame that qualifies could
        # already have finished.
        frame_us = metadata.get("FrameDuration") or fixed["exposure_time_us"]
        flush_wall = target_time - frame_us / 2e6
        _wait_until(flush_wall)

        filename = str(out / f"capture_{_timestamp_name(target_time)}.jpg")
        t_before = time.time()
        request, flushed = _request_after(cam, flush_wall)
        try:
            request.save("main", filename)
            metadata = request.get_metadata()
        finally:
            request.release()
        t_after = time.time()
    finally:
        try:
            cam.stop()
        finally:
            cam.close()
    _log(f"capture done in {(t_after - t_before) * 1000:.0f}ms (frame flush: {flushed})")

    values = _frame_values(metadata)
    sensor_start = _sensor_wall_time(metadata, t_before, t_after)
    if sensor_start is not None and values["exposure_time_us"] is not None:
        # Midpoint of the exposure, from the sensor's own clock.
        t_mid = sensor_start + values["exposure_time_us"] / 2e6
        t_start = sensor_start
        timing_source = "sensor"
    else:
        # Falls back to the time of the capture call, which can be off by a
        # frame period plus readout and save time.
        t_mid = (t_before + t_after) / 2
        t_start = t_before
        timing_source = "call"

    return {
        "filename": filename,
        "target_time": target_time,
        "capture_time_start": t_start,
        "capture_time_end": t_after,
        "capture_time_mid": t_mid,
        "capture_duration_ms": (t_after - t_before) * 1000,
        "latency_ms": (t_start - target_time) * 1000,
        "timing_source": timing_source,
        "frame_flushed": flushed,
        "exposure_mode": "locked",
        **values,
    }


def _capture_auto(target_time: float, output_dir: str) -> dict:
    """Capture one frame with libcamera's automatic exposure/white balance (picamzero)."""
    _log("Starting — importing picamzero...")
    try:
        picamzero = importlib.import_module("picamzero")
        Camera = picamzero.Camera
    except ImportError:
        _log("ERROR: picamzero not available")
        return {"error": "picamzero not available on this host"}
    _log("picamzero imported OK")

    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)

    wait = target_time - time.time()

    if wait < -2.0:
        _log(f"ERROR: target_time is {-wait:.3f}s in the past")
        return {
            "error": f"target_time is {-wait:.3f}s in the past — increase lead_time on coordinator"
        }

    _log(f"Sleeping {wait:.3f}s until target_time...")
    if wait > 0:
        time.sleep(wait)
    _log("Sleep done — initializing Camera()...")

    cam = Camera()
    _log("Camera() initialized — calling take_photo()...")

    filename = str(out / f"capture_{_timestamp_name(target_time)}.jpg")
    t_before = time.time()
    cam.take_photo(filename)
    t_after = time.time()
    _log(f"take_photo() returned in {(t_after - t_before)*1000:.0f}ms — writing result")

    return {
        "filename": filename,
        "target_time": target_time,
        "capture_time_start": t_before,
        "capture_time_end": t_after,
        "capture_time_mid": (t_before + t_after) / 2,
        "capture_duration_ms": (t_after - t_before) * 1000,
        "latency_ms": (t_before - target_time) * 1000,
        "exposure_mode": "auto",
    }


def capture_at_time(
    target_time: float,
    output_dir: str = "/tmp/laguna_captures",
    controls: "dict | None" = None,
) -> dict:
    """Capture one image at a specific Unix timestamp on a remote Raspberry Pi.

    Args:
        target_time: Unix timestamp (seconds since epoch) when capture should occur.
        output_dir: Directory to write captured image files (default /tmp/laguna_captures).
        controls: Fixed exposure settings ``{"exposure_time_us", "analogue_gain",
            "awb_gains": [red, blue]}``. When given, AE and AWB are disabled and
            these are applied (picamera2). When None, libcamera's automatic
            exposure and white balance are used (picamzero).

    Returns:
        On success, a dict with filename, target_time, capture_time_start,
        capture_time_end, capture_time_mid, capture_duration_ms, latency_ms,
        exposure_mode ("locked" or "auto") and, for a locked capture, the
        exposure_time_us / analogue_gain / colour_gains the camera reported
        for the frame. On failure, a dict with an "error" key holding a string
        description.
    """
    if controls is not None:
        return _capture_locked(target_time, output_dir, controls)
    return _capture_auto(target_time, output_dir)


def calibrate(output_dir: str = "/tmp/laguna_captures", warmup_s: float = 5.0) -> dict:
    """Let AE/AWB converge and report the values they settled on.

    Args:
        output_dir: Directory for the preview frame.
        warmup_s: Seconds to run with AE/AWB on before sampling. Sampling then
            continues for a further CALIBRATION_WINDOW_S, so drift during that
            window counts against convergence.

    Returns:
        A dict with exposure_time_us, analogue_gain, colour_gains (medians over
        the sampled frames), at_limit (list of strings: AE ran out of range, so
        the scene is too dark to expose well), converged (bool), spread (largest relative
        max-min across the sampled frames), samples, and filename of a preview
        JPEG. On failure, a dict with an "error" key.
    """
    Picamera2 = _import_picamera2()
    if Picamera2 is None:
        return {"error": "picamera2 not available on this host; cannot calibrate"}

    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    cam = Picamera2()
    try:
        cam.configure(cam.create_still_configuration())
        cam.set_controls({"AeEnable": True, "AwbEnable": True})
        gain_max = _control_max(cam, "AnalogueGain")
        cam.start()
        _log(f"Warming up AE/AWB for {warmup_s:.1f}s...")
        deadline = time.time() + warmup_s
        while time.time() < deadline:
            cam.capture_metadata()

        samples = []
        window_start = time.time()
        while True:
            samples.append(_frame_values(cam.capture_metadata()))
            elapsed = time.time() - window_start
            if elapsed >= CALIBRATION_MAX_WINDOW_S:
                break
            if elapsed >= CALIBRATION_WINDOW_S and len(samples) >= CALIBRATION_MIN_SAMPLES:
                break
        if any(s["exposure_time_us"] is None or s["analogue_gain"] is None
               or s["colour_gains"] is None for s in samples):
            return {"error": "camera did not report ExposureTime/AnalogueGain/ColourGains"}

        filename = str(out / f"calibration_{_timestamp_name(time.time())}.jpg")
        request = cam.capture_request()
        try:
            request.save("main", filename)
        finally:
            request.release()
    finally:
        try:
            cam.stop()
        finally:
            cam.close()

    series = {
        "exposure_time_us": [float(s["exposure_time_us"]) for s in samples],
        "analogue_gain": [float(s["analogue_gain"]) for s in samples],
        "colour_red": [s["colour_gains"][0] for s in samples],
        "colour_blue": [s["colour_gains"][1] for s in samples],
    }
    med = {k: statistics.median(v) for k, v in series.items()}
    spread = max((max(v) - min(v)) / med[k] if med[k] else float("inf") for k, v in series.items())
    limits = _ae_limits(med, [s["frame_duration_us"] for s in samples], gain_max)
    return {
        "exposure_time_us": int(round(med["exposure_time_us"])),
        "analogue_gain": med["analogue_gain"],
        "colour_gains": [med["colour_red"], med["colour_blue"]],
        "at_limit": limits,
        "converged": spread <= CONVERGED_SPREAD,
        "spread": spread,
        "samples": len(samples),
        "filename": filename,
    }


def _parser() -> argparse.ArgumentParser:
    """Build the command-line parser."""
    p = argparse.ArgumentParser(prog="camera_agent.py")
    sub = p.add_subparsers(dest="action", required=True)
    c = sub.add_parser("capture", help="capture one image at a target time")
    c.add_argument("target_time", type=float, help="Unix timestamp to capture at")
    c.add_argument("output_dir", nargs="?", default="/tmp/laguna_captures")
    c.add_argument("--controls", help="JSON: fixed exposure_time_us, analogue_gain, awb_gains")
    k = sub.add_parser("calibrate", help="report converged AE/AWB values")
    k.add_argument("output_dir", nargs="?", default="/tmp/laguna_captures")
    k.add_argument("--warmup-s", type=float, default=5.0)
    return p


if __name__ == "__main__":
    args = _parser().parse_args()
    if args.action == "calibrate":
        result = calibrate(args.output_dir, args.warmup_s)
    else:
        ctrl = None
        if args.controls is not None:
            try:
                ctrl = json.loads(args.controls)
            except json.JSONDecodeError as exc:
                print(json.dumps({"error": f"--controls is not valid JSON: {exc}"}))
                sys.exit(1)
        result = capture_at_time(args.target_time, args.output_dir, ctrl)
    print(json.dumps(result))
