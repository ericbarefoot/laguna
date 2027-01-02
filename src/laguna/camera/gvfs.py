"""Free USB cameras for laguna on a Linux desktop.

GNOME mounts a camera as soon as it is plugged in, and then no other program
can open it.
"""

from __future__ import annotations

import fcntl
import glob
import logging
import os
import signal
import subprocess
import time

logger = logging.getLogger(__name__)

GVFS_GPHOTO2_PROCESS = "gvfsd-gphoto2"
USBDEVFS_RESET = 0x5514          # _IO('U', 20) — Linux USB device reset ioctl
CANON_VENDOR_ID = "04a9"         # Canon Inc.


def release_gphoto_usb() -> int:
    """Make the desktop let go of any camera it has mounted.

    Unmounts the cameras, then ends the current user's `gvfsd-gphoto2` processes.

    Returns:
        Number of processes that were told to stop.
    """
    # Step 1: clean unmount via gio so gvfsd calls camera.exit() before dying
    try:
        subprocess.run(
            ["gio", "mount", "-u", "gphoto2://"],
            capture_output=True, check=False, timeout=5,
        )
        logger.debug("gio unmount of gphoto2:// requested")
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass

    # Step 2: kill any surviving gvfsd-gphoto2 processes
    uid = os.getuid()
    try:
        result = subprocess.run(
            ["pgrep", "-u", str(uid), "-f", GVFS_GPHOTO2_PROCESS],
            capture_output=True, text=True, check=False,
        )
    except FileNotFoundError:
        logger.warning("pgrep not found; skipping gvfs release")
        return 0

    pids = [pid.strip() for pid in result.stdout.splitlines() if pid.strip()]
    if not pids:
        logger.debug("No %s processes found for uid %s", GVFS_GPHOTO2_PROCESS, uid)
        return 0

    stopped = 0
    for pid in pids:
        try:
            os.kill(int(pid), signal.SIGTERM)
            stopped += 1
            logger.info("Stopped %s (pid %s)", GVFS_GPHOTO2_PROCESS, pid)
        except (ProcessLookupError, PermissionError) as exc:
            logger.warning("Could not stop pid %s: %s", pid, exc)

    # Step 3: brief settle so the camera closes its PTP session
    if stopped:
        time.sleep(2)

    return stopped


def reset_usb_cameras(vendor_id: str = CANON_VENDOR_ID, settle_s: float = 5.0) -> list[str]:
    """Reset every USB device from one vendor.

    Use this for a camera left in a bad state by a crashed connection. Cameras get
    new USB ports afterwards, so connect again by serial number. Devices that
    cannot be reset are logged and skipped.

    Args:
        vendor_id: USB vendor ID in hex. Defaults to Canon.
        settle_s: Time to wait for the devices to come back, in seconds.

    Returns:
        Device paths that were reset.
    """
    reset_devs: list[str] = []

    id_paths = glob.glob(f"/sys/bus/usb/devices/*/idVendor")
    for id_path in id_paths:
        try:
            with open(id_path) as f:
                if f.read().strip() != vendor_id:
                    continue
        except OSError:
            continue

        # Resolve the sysfs device path to the /dev/bus/usb/BBB/DDD node
        device_dir = os.path.dirname(id_path)
        try:
            with open(os.path.join(device_dir, "busnum")) as f:
                bus = f.read().strip().zfill(3)
            with open(os.path.join(device_dir, "devnum")) as f:
                dev = f.read().strip().zfill(3)
        except OSError:
            continue

        dev_path = f"/dev/bus/usb/{bus}/{dev}"
        try:
            fd = os.open(dev_path, os.O_WRONLY)
            fcntl.ioctl(fd, USBDEVFS_RESET, 0)
            os.close(fd)
            reset_devs.append(dev_path)
            logger.info("USB reset sent to %s", dev_path)
        except PermissionError as exc:
            logger.warning("Could not reset %s (permission): %s", dev_path, exc)
        except OSError as exc:
            logger.warning("Could not reset %s: %s", dev_path, exc)

    if reset_devs:
        logger.info("Waiting %.1fs for camera re-enumeration...", settle_s)
        time.sleep(settle_s)

    return reset_devs


def detect_camera_ports() -> list[str]:
    """List the ports of attached cameras.

    Returns:
        gphoto2 port names, such as `usb:001,005`. Empty if gphoto2 is not
        installed.
    """
    try:
        import gphoto2 as gp
    except ImportError:
        logger.error("gphoto2 Python package not available")
        return []

    cameras = list(gp.Camera.autodetect())
    ports = [port for _name, port in cameras]
    logger.info("Detected camera ports: %s", ports)
    return ports
