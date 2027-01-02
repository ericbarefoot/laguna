"""Take a picture or watch live video from a Raspberry Pi camera.

This is the `laguna-picam` command. Run it on the lab computer, or from
elsewhere through SSH. Image data is written to stdout or a file, and no
network port is opened.

A Pi camera serves one program at a time. If a stream is open when an
experiment wants to capture, that capture fails.
"""

from __future__ import annotations

import argparse
import os
import shlex
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Optional, Sequence

from .exposure import ExposureControls, ExposureSettings, save_calibration

# The Pi's libcamera pipeline admits one client at a time. A live view held
# open when a scheduled capture fires makes that capture fail, and a missed
# frame cannot be re-taken, so say so every time rather than only in the docs.
_EXCLUSIVE_NOTE = (
    "note: the Pi camera is exclusive — do not leave a stream open when a "
    "scheduled capture is due, or that capture will fail."
)

DEFAULT_SSH_USER = "ucrs"
_JPEG_MAGIC = b"\xff\xd8"


def load_pi_settings(config_path: Optional[str]) -> dict:
    """Read the `pi_cameras` section of a config file.

    Args:
        config_path: The config file, or None for defaults.

    Returns:
        Dict with `hosts`, `ssh_user`, `ssh_key` and `exposure`.
    """
    if not config_path:
        return {"hosts": [], "ssh_user": DEFAULT_SSH_USER, "ssh_key": None, "exposure": {}}
    from ..config import Config

    pi_cfg = Config(config_path).get("pi_cameras") or {}
    return {
        "hosts": list(pi_cfg.get("hosts", [])),
        "ssh_user": pi_cfg.get("ssh_user", DEFAULT_SSH_USER),
        "ssh_key": pi_cfg.get("ssh_key"),
        "exposure": dict(pi_cfg.get("exposure") or {}),
    }


def resolve_host(name: str, hosts: Sequence[str]) -> str:
    """Turn a camera argument into a hostname.

    Args:
        name: Hostname, or the camera's position in the config, counted from 1.
        hosts: Configured hostnames.

    Returns:
        The hostname. A name that is not in the config is returned as it is.

    Raises:
        SystemExit: If there is no camera at that position.
    """
    if name.isdigit():
        idx = int(name)
        if not 1 <= idx <= len(hosts):
            raise SystemExit(f"error: no configured camera #{idx} (have {len(hosts)})")
        return hosts[idx - 1]
    return name


def _remote_tool(tool: str, args: Sequence[str]) -> str:
    """Build the shell command that runs the Pi's camera program.

    Uses `rpicam-*` if the Pi has it, otherwise the older `libcamera-*`.

    Args:
        tool: `"still"` or `"vid"`.
        args: Options for the program.

    Returns:
        The command.
    """
    return (
        "T=rpicam; command -v rpicam-still >/dev/null 2>&1 || T=libcamera; "
        f"exec ${{T}}-{tool} " + " ".join(shlex.quote(a) for a in args)
    )


def build_ssh_command(host: str, user: str, ssh_key: Optional[str], remote: str) -> list[str]:
    """Build the SSH command line for a Pi.

    SSH will not ask for a password or a passphrase.

    Args:
        host: The Pi.
        user: User name on the Pi.
        ssh_key: Private key file, or None.
        remote: Command to run there.

    Returns:
        The command and its arguments.
    """
    cmd = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]
    if ssh_key:
        cmd += ["-i", os.path.expanduser(ssh_key)]
    return cmd + [f"{user}@{host}", remote]


def exposure_args(controls: Optional[ExposureControls]) -> list[str]:
    """Turn fixed exposure values into camera program options.

    Args:
        controls: The values, or None for automatic.

    Returns:
        The options. Empty for automatic.
    """
    if controls is None:
        return []
    return [
        "--shutter", str(int(controls.exposure_time_us)),
        "--gain", f"{controls.analogue_gain:g}",
        "--awbgains", f"{controls.awb_gains[0]:g},{controls.awb_gains[1]:g}",
    ]  # fmt: skip


def still_args(
    width: Optional[int],
    height: Optional[int],
    quality: int,
    controls: Optional[ExposureControls] = None,
) -> list[str]:
    """Build the options for one JPEG on stdout.

    Args:
        width: Width in pixels. Used only together with `height`.
        height: Height in pixels.
        quality: JPEG quality, up to 100.
        controls: Fixed exposure values, or None for automatic.

    Returns:
        The options.
    """
    args = ["-n", "-t", "500", "-e", "jpg", "-q", str(quality)]
    if width and height:
        args += ["--width", str(width), "--height", str(height)]
    return args + exposure_args(controls) + ["-o", "-"]


def stream_args(
    width: int,
    height: int,
    framerate: int,
    quality: int,
    controls: Optional[ExposureControls] = None,
) -> list[str]:
    """Build the options for live MJPEG video on stdout.

    Args:
        width: Width in pixels.
        height: Height in pixels.
        framerate: Frames per second.
        quality: JPEG quality, up to 100.
        controls: Fixed exposure values, or None for automatic.

    Returns:
        The options.
    """
    return [
        "-n", "-t", "0", "-v", "0", "--codec", "mjpeg",
        "--width", str(width), "--height", str(height),
        "--framerate", str(framerate), "-q", str(quality),
        *exposure_args(controls), "-o", "-",
    ]  # fmt: skip


def resolve_controls(args: argparse.Namespace, settings: dict, host: str) -> Optional[ExposureControls]:
    """Work out the exposure from the command line.

    Args:
        args: Parsed arguments.
        settings: Settings from `load_pi_settings()`.
        host: The Pi.

    Returns:
        Fixed values, or None for automatic.

    Raises:
        SystemExit: If the options conflict or are incomplete.
    """
    explicit = [args.shutter_us, args.gain, args.awbgains]
    if args.locked and any(v is not None for v in explicit):
        raise SystemExit("error: use either --locked or --shutter-us/--gain/--awbgains, not both")
    if args.locked:
        try:
            exposure = ExposureSettings.from_config(settings["exposure"])
            controls = exposure.controls_for(host)
        except (ValueError, KeyError) as exc:
            raise SystemExit(f"error: {exc}") from None
        if controls is None:
            raise SystemExit("error: --locked but pi_cameras.exposure.mode is 'auto'")
        return controls
    if all(v is None for v in explicit):
        return None
    if any(v is None for v in explicit):
        raise SystemExit("error: --shutter-us, --gain and --awbgains must be given together")
    try:
        red, blue = (float(v) for v in args.awbgains.split(","))
        return ExposureControls(int(args.shutter_us), float(args.gain), (red, blue))
    except ValueError as exc:
        raise SystemExit(f"error: {exc}") from None


def calibrate(settings: dict, args: argparse.Namespace, user: str, key: Optional[str]) -> int:
    """Calibrate every camera and save the values.

    Asks for confirmation unless `--yes` is given. Nothing is saved if a camera
    failed. If one had not settled, it is saved only after a person confirms or
    with `--allow-unconverged`.

    Args:
        settings: Settings from `load_pi_settings()`.
        args: Parsed arguments.
        user: User name on the Pis.
        key: Private key file, or None.

    Returns:
        Exit code. 0 if saved, 1 if not saved, 2 for a usage error.
    """
    from .network import CameraArray

    exposure_cfg = settings["exposure"]
    path = args.output or exposure_cfg.get("calibration_file")
    if not path:
        print("error: no calibration file: set pi_cameras.exposure.calibration_file "
              "or pass --output", file=sys.stderr)  # fmt: skip
        return 2
    path = Path(os.path.expanduser(path))
    if path.exists() and not args.overwrite:
        print(f"error: {path} already exists; pass --overwrite to replace it", file=sys.stderr)
        return 2
    if not settings["hosts"]:
        print("error: no pi_cameras.hosts configured", file=sys.stderr)
        return 2

    array = CameraArray(hosts=settings["hosts"], ssh_user=user, ssh_key=key)
    warmup = args.warmup_s if args.warmup_s is not None else float(exposure_cfg.get("warmup_s", 5.0))
    print(f"Calibrating {len(array.hosts)} camera(s): AE/AWB warm-up {warmup:g}s each.")
    print("Lighting and scene must be as they will be during the run.")
    results = array.calibrate(warmup_s=warmup)
    preview_dir = path.parent / f"{path.stem}_previews"
    array.fetch_calibration_previews(results, preview_dir)

    ok = True
    print()
    for host in array.hosts:
        r = results[host]
        if not r.success:
            ok = False
            print(f"  {host}: FAILED — {r.error}")
            continue
        c = r.controls
        note = "" if r.converged else f"  NOT CONVERGED (spread {r.spread:.1%}) — scene still changing?"
        print(f"  {host}: exposure={c.exposure_time_us}us gain={c.analogue_gain:.3f} "
              f"awb=({c.awb_gains[0]:.3f}, {c.awb_gains[1]:.3f}){note}")  # fmt: skip
        for limit in r.at_limit:
            print(f"      AT AE LIMIT: {limit} — scene too dark; add light, or frames will be "
                  "under-exposed or noisy")  # fmt: skip
        if r.local_preview:
            print(f"      preview: {r.local_preview}")
    if not ok:
        print("\nNot saved: a calibration must cover every camera.", file=sys.stderr)
        return 1

    unconverged = [h for h in array.hosts if not results[h].converged]
    if unconverged and not args.allow_unconverged:
        if args.yes or not sys.stdin.isatty():
            print(f"\nNot saved: {', '.join(unconverged)} had not converged (lighting still "
                  "changing?). Wait for it to settle and re-run, or pass --allow-unconverged.",
                  file=sys.stderr)  # fmt: skip
            return 1

    if not args.yes:
        if not sys.stdin.isatty():
            print("\nNot saved: confirmation needed (run interactively, or pass --yes).",
                  file=sys.stderr)  # fmt: skip
            return 1
        warn = (f"WARNING: {', '.join(unconverged)} NOT CONVERGED. " if unconverged else "")
        at_limit = [h for h in array.hosts if results[h].at_limit]
        if at_limit:
            warn += f"WARNING: {', '.join(at_limit)} AT AE LIMIT (too dark). "
        reply = input(f"\n{warn}Check the previews, then save these to {path}? [y/N] ")
        if reply.strip().lower() not in ("y", "yes"):
            print("Not saved.")
            return 1

    notes: Dict[str, object] = {
        "converged": {h: results[h].converged for h in array.hosts},
        "at_limit": {h: results[h].at_limit for h in array.hosts if results[h].at_limit},
        "warmup_s": warmup,
    }
    save_calibration(path, {h: results[h].controls for h in array.hosts},
                     overwrite=args.overwrite, notes=notes)  # fmt: skip
    print(f"Saved {path}")
    print("Set pi_cameras.exposure: {mode: calibrated, calibration_file: ...} to apply it.")
    return 0


def default_snap_path(host: str) -> Path:
    """Choose a file name for a picture.

    Args:
        host: The Pi.

    Returns:
        Name with the host and the UTC time, in the working directory.
    """
    ts = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return Path(f"{host}_{ts}.jpg")


def snap(cmd: list[str], out: str) -> int:
    """Take one picture and write it.

    Args:
        cmd: SSH command that outputs a JPEG.
        out: File to write, or `-` for stdout. An existing file is replaced.

    Returns:
        Exit code. 0 on success.
    """
    proc = subprocess.run(cmd, capture_output=True, timeout=60)
    if proc.returncode != 0 or not proc.stdout.startswith(_JPEG_MAGIC):
        sys.stderr.write(proc.stderr.decode(errors="replace"))
        print(
            f"error: capture failed (ssh exit {proc.returncode}, "
            f"{len(proc.stdout)} bytes). Camera busy, or laguna → pi key needs a passphrase?",
            file=sys.stderr,
        )
        return proc.returncode or 1
    if out == "-":
        sys.stdout.buffer.write(proc.stdout)
        sys.stdout.buffer.flush()
    else:
        Path(out).write_bytes(proc.stdout)
        print(f"saved {out} ({len(proc.stdout)} bytes)", file=sys.stderr)
    return 0


def stream(cmd: list[str]) -> int:
    """Write live video to stdout until interrupted.

    Refuses if stdout is a terminal.

    Args:
        cmd: SSH command that outputs the video.

    Returns:
        Exit code.
    """
    if sys.stdout.isatty():
        print("error: refusing to write a binary stream to a terminal; pipe it "
              "to a player (e.g. ... | ffplay -f mjpeg -i -)", file=sys.stderr)  # fmt: skip
        return 2
    print(_EXCLUSIVE_NOTE, file=sys.stderr)
    try:
        return subprocess.run(cmd, stdin=subprocess.DEVNULL).returncode
    except KeyboardInterrupt:
        return 0


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="laguna-picam", description=__doc__.split("\n\n")[0])
    p.add_argument("--config", default=os.environ.get("LAGUNA_CONFIG"),
                   help="laguna YAML config (default: $LAGUNA_CONFIG)")  # fmt: skip
    p.add_argument("--user", help="ssh user on the Pi (default: from config, else ucrs)")
    p.add_argument("--key", help="ssh private key for laguna → pi (default: from config)")
    sub = p.add_subparsers(dest="action", required=True)

    sub.add_parser("list", help="show configured cameras")

    s = sub.add_parser("snap", help="capture one JPEG")
    s.add_argument("camera", help="hostname, or 1-based index into pi_cameras.hosts")
    s.add_argument("-o", "--output", help="file to write; '-' for stdout (default: ./<host>_<utc>.jpg)")
    s.add_argument("--width", type=int)
    s.add_argument("--height", type=int)
    s.add_argument("--quality", type=int, default=95)
    _add_exposure_flags(s)

    v = sub.add_parser("stream", help="write a live MJPEG stream to stdout (pipe to a player)")
    v.add_argument("camera")
    v.add_argument("--width", type=int, default=1280)
    v.add_argument("--height", type=int, default=720)
    v.add_argument("--framerate", type=int, default=15)
    v.add_argument("--quality", type=int, default=60)
    _add_exposure_flags(v)

    c = sub.add_parser(
        "calibrate",
        help="converge AE/AWB on every Pi, confirm, and save a calibration file",
    )
    c.add_argument("--output", help="calibration file (default: pi_cameras.exposure.calibration_file)")
    c.add_argument("--warmup-s", type=float, help="AE/AWB warm-up seconds (default: from config, else 5)")
    c.add_argument("--overwrite", action="store_true", help="replace an existing calibration file")
    c.add_argument("-y", "--yes", action="store_true", help="save without the interactive confirmation")
    c.add_argument("--allow-unconverged", action="store_true",
                   help="save even if a camera's AE/AWB had not converged")  # fmt: skip
    return p


def _add_exposure_flags(sp: argparse.ArgumentParser) -> None:
    """Add the exposure options to a subcommand.

    Args:
        sp: Parser of the subcommand.
    """
    sp.add_argument("--locked", action="store_true",
                    help="use pi_cameras.exposure from the config for this camera")  # fmt: skip
    sp.add_argument("--shutter-us", type=int, help="fixed exposure time (microseconds)")
    sp.add_argument("--gain", type=float, help="fixed analogue gain")
    sp.add_argument("--awbgains", help="fixed white-balance gains: RED,BLUE")


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the `laguna-picam` command.

    Args:
        argv: Arguments. Defaults to the command line.

    Returns:
        Exit code.
    """
    args = _parser().parse_args(argv)
    settings = load_pi_settings(args.config)

    if args.action == "list":
        for i, h in enumerate(settings["hosts"], 1):
            print(f"{i}\t{h}")
        if not settings["hosts"]:
            print("no pi_cameras.hosts configured (pass --config or set $LAGUNA_CONFIG)", file=sys.stderr)
        return 0

    user = args.user or settings["ssh_user"]
    key = args.key or settings["ssh_key"]

    if args.action == "calibrate":
        return calibrate(settings, args, user, key)

    host = resolve_host(args.camera, settings["hosts"])
    controls = resolve_controls(args, settings, host)

    if args.action == "snap":
        remote = _remote_tool("still", still_args(args.width, args.height, args.quality, controls))
        out = args.output or str(default_snap_path(host))
        return snap(build_ssh_command(host, user, key, remote), out)

    remote = _remote_tool(
        "vid", stream_args(args.width, args.height, args.framerate, args.quality, controls)
    )
    return stream(build_ssh_command(host, user, key, remote))


if __name__ == "__main__":
    sys.exit(main())
