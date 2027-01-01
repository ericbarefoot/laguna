"""Records a rangefinder profile while the gantry moves along one axis.

The pass runs on the Raspberry Pi beside the controller. It starts the move, reads the
sensor as fast as it can (measured at about 380 Hz), and writes a CSV file, which is
then copied here. The position of each sample is calculated from its time and the
commanded speed. It is not measured.

`FlumeLab.acquire_scan()` is the usual way to run one. `orient_profile()` turns the
result into coordinates in the experiment frame.
"""

from __future__ import annotations

import datetime as _dt
import logging
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, Optional, Sequence, Union

from ..motion_arbiter import DEFAULT_ARBITER
from .halt import MotionHalted

if TYPE_CHECKING:
    from .controller import GantryController
    import pandas as pd

    from ...frames import FrameRegistry
    from ...rangefinder.calibration import LinearCalibration

logger = logging.getLogger(__name__)

#: Which decoded CSV column a rangefinder's calibration is fitted against —
#: mirrors RangefinderSubsystem._calibration_raw_value()'s per-device
#: override (OD2000Rangefinder uses the base class's distance_mm;
#: WTT12LRangefinder overrides to current_ma, since the PowerProx's analog
#: bridge is calibrated against the raw current loop, not a pre-decoded
#: distance). Keep these two in sync if a new rangefinder type is added.
_CALIBRATION_RAW_COLUMN = {
    "od2000": "distance_mm",
    "wtt12l": "current_ma",
    "wtt12l_powerprox": "current_ma",
}


@dataclass
class ProfileResult:
    """A recorded profile.

    Attributes:
        path: The CSV file.
        metadata: Facts about the pass, such as the axis, speed and sample count.
        df: The samples as a pandas `DataFrame`, or None if the file could not be read.
    """

    path: Path
    metadata: Dict[str, Any]
    df: Any = field(default=None)  # pandas DataFrame, loaded lazily


class TopographicProfiler:
    """Runs rangefinder passes on a gantry that is connected through the Pi."""

    def __init__(
        self,
        gantry: "GantryController",
        pi_host: str,
        pi_user: str,
        pi_key: Optional[str] = None,
        pdin_port: int = 1,
        al1342_host: str = "",
        output_dir: str = "/tmp",
        sensor: str = "od2000",
    ):
        """Prepare without moving anything.

        Args:
            gantry: The gantry. Its connection must be a `PiGantryConnection`.
            pi_host: Host name of the Pi, for copying the files.
            pi_user: User name on the Pi.
            pi_key: Path of the SSH key. None uses the SSH agent or default keys.
            pdin_port: Port of the IO-Link master that the sensor is on, 1 to 8.
            al1342_host: IP address of the AL1342 IO-Link master, as seen from the Pi.
            output_dir: Directory on this computer for the files.
            sensor: `"od2000"`, or `"wtt12l_powerprox"` for the WTT12L's analog output
                read through a DP4200.

        Raises:
            ValueError: If `al1342_host` is empty.
        """
        if not al1342_host:
            raise ValueError("al1342_host must be specified")
        self._gantry = gantry
        self._pi_host = pi_host
        self._pi_user = pi_user
        self._pi_key = pi_key
        self._pdin_port = pdin_port
        self._al1342_host = al1342_host
        self._output_dir = Path(output_dir)
        self._sensor = sensor

    def scan(
        self,
        axis: str,
        end_mm: float,
        feed_rate_mm_s: float,
    ) -> ProfileResult:
        """Record one pass from the present position. Blocks until it is done.

        The path is checked against the fences first. If the pass is halted or fails, what
        was recorded is kept, and the error message says where.

        Warning:
            This moves the gantry. It refuses in `safe_mode`.

            The Pi uses a fixed 15 mm per controller unit and no coordinate offset. On an
            axis with another scale, such as Z, or with an offset, the real path differs
            from `end_mm` and from the path that was checked against the fences.

        Args:
            axis: The axis as the controller names it, such as `"A1"`.
            end_mm: End position, in mm.
            feed_rate_mm_s: Speed, in mm/s.

        Returns:
            The recorded profile.

        Raises:
            ImportError: If pandas is not installed.
            MotionBusyError: If something else is using the gantry.
            FenceViolation: If the path enters a fence.
            SnapMotionError: If the gantry cannot move or the Pi does not answer.
            MotionHalted: If the gantry is or was halted. Run the pass again.
            RuntimeError: If the pass failed on the Pi.
        """
        try:
            import pandas as pd  # type: ignore[import]
        except ImportError as e:
            raise ImportError(f"Missing dependency: {e}") from e

        # Millisecond resolution: two transects in the same second used to
        # collide and silently overwrite. Sensor name in the filename so a
        # directory holding both OD2000 and WTT12L output is sortable/
        # greppable without opening each file.
        timestamp = _dt.datetime.now(_dt.timezone.utc).strftime("%Y%m%d_%H%M%S_%f")[:-3]
        stem = f"profile_{self._sensor}_{timestamp}"
        remote_csv = f"/tmp/{stem}.csv"
        remote_meta = f"/tmp/{stem}_meta.json"
        local_csv = self._output_dir / f"{stem}.csv"
        local_meta = self._output_dir / f"{stem}_meta.json"

        # Held for the whole physical traverse, not just the individual
        # commands the transport already serialises — see motion_arbiter.
        # Without this, a scheduled Gocator scan (which holds the same
        # arbiter via scan_with_gantry()) could command the gantry mid-pass.
        arbiter = getattr(self._gantry, "arbiter", DEFAULT_ARBITER)
        with arbiter.hold(f"topographic scan {axis} -> {end_mm:.1f}mm"):
            guard = self._gantry.plan_scan_move(axis, end_mm)
            logger.info("Starting scan: %s -> %.3f mm at %.3f mm/s (sensor=%s)",
                        axis, end_mm, feed_rate_mm_s, self._sensor)
            with guard.issuing():
                ack = self._gantry.connection.start_scan(
                    axis, end_mm, feed_rate_mm_s, self._al1342_host, self._pdin_port, remote_csv,
                    sensor=self._sensor,
                )
            start_pos_mm = ack.get("start_pos_mm", 0.0)
            logger.info(
                "Scan started; start_pos=%.3f mm, accel=%.3f, decel=%.3f",
                start_pos_mm, ack.get("accel_mm_s2", 0), ack.get("decel_mm_s2", 0),
            )

            distance_mm = abs(end_mm - start_pos_mm)
            move_timeout = (distance_mm / feed_rate_mm_s if feed_rate_mm_s > 0 else 120.0) + 30.0

            result = self._gantry.connection.wait_for_scan_result(timeout=move_timeout)
            if "scan_error" in result:
                kept = ""
                if result.get("csv_path"):
                    self._output_dir.mkdir(parents=True, exist_ok=True)
                    try:
                        self._sftp_retrieve(remote_csv, local_csv, remote_meta, local_meta)
                        kept = f" — partial profile ({result.get('samples', 0)} samples) kept at {local_csv}"
                    except Exception as exc:
                        kept = f" — partial profile left on the Pi at {remote_csv} (retrieval failed: {exc})"
                raise RuntimeError(f"scan error: {result['scan_error']}{kept}")
            try:
                guard.check()
                halted = None
            except MotionHalted as exc:
                halted = exc

        logger.info(
            "Scan complete: %d samples, %.1f -> %.1f mm",
            result.get("samples", 0), result.get("actual_start_mm", 0), result.get("actual_end_mm", 0),
        )

        self._output_dir.mkdir(parents=True, exist_ok=True)
        self._sftp_retrieve(remote_csv, local_csv, remote_meta, local_meta)
        logger.info("Retrieved profile CSV -> %s", local_csv)
        if halted is not None:
            raise MotionHalted(
                f"{halted} — scan cut short after {result.get('samples', 0)} samples; "
                f"partial profile kept at {local_csv}, re-run the pass"
            )

        metadata = dict(result)
        metadata.update({
            "axis": axis,
            "end_mm": end_mm,
            "feed_rate_mm_s": feed_rate_mm_s,
            "actual_distance_mm": abs(
                result.get("actual_end_mm", end_mm) - result.get("actual_start_mm", start_pos_mm)
            ),
        })

        try:
            df = pd.read_csv(str(local_csv))
        except Exception as e:
            logger.warning("Could not load profile CSV as DataFrame: %s", e)
            df = None

        return ProfileResult(path=local_csv, metadata=metadata, df=df)

    def stop(self) -> None:
        """End a running pass early. `scan()` then returns what was recorded so far.

        Call it from another thread. The gantry's own `pause()` and `stop()` also end a pass,
        but make `scan()` raise.
        """
        self._gantry.connection.stop_scan()

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _sftp_retrieve(self, remote_csv: str, local_csv: Path, remote_meta: str, local_meta: Path) -> None:
        """Copy the files of a pass from the Pi.

        A missing metadata file is ignored.

        Args:
            remote_csv: The CSV file on the Pi.
            local_csv: Where to put it.
            remote_meta: The metadata file on the Pi.
            local_meta: Where to put it.

        Raises:
            ImportError: If paramiko is not installed.
        """
        try:
            import paramiko  # type: ignore[import]
        except ImportError as e:
            raise ImportError(f"Missing dependency: {e}") from e

        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        connect_kwargs: dict = {"username": self._pi_user, "port": 22}
        if self._pi_key:
            # paramiko does not tilde-expand key_filename — see pi_bridge.py.
            connect_kwargs["key_filename"] = os.path.expanduser(self._pi_key)
        client.connect(self._pi_host, **connect_kwargs)
        try:
            sftp = client.open_sftp()
            try:
                sftp.get(remote_csv, str(local_csv))
                try:
                    sftp.get(remote_meta, str(local_meta))
                except Exception:
                    pass
            finally:
                sftp.close()
        finally:
            client.close()


def recompute_positions(
    csv_path: Union[str, Path], meta_path: Union[str, Path, None] = None
) -> "pd.DataFrame":
    """Calculate the positions of a saved pass again, from its metadata.

    Use it for passes toward lower positions that were recorded before 2026-10-08. Their
    `pos_mm` is mirrored about the starting point. The files are not changed.

    Args:
        csv_path: The CSV file.
        meta_path: The metadata file. None looks for `_meta.json` beside the CSV.

    Returns:
        The samples, with corrected `pos_mm`.

    Raises:
        ValueError: If the metadata lacks a needed value.
    """
    import json

    import pandas as pd

    from .gantry_agent import _dead_reckoned_pos_mm

    csv_path = Path(csv_path)
    meta_path = Path(meta_path) if meta_path is not None else csv_path.with_name(csv_path.stem + "_meta.json")
    meta = json.loads(meta_path.read_text())
    needed = ("actual_start_mm", "end_mm", "feed_rate_mm_s", "accel_mm_s2", "t_move_start")
    missing = [k for k in needed if k not in meta]
    if missing:
        raise ValueError(f"{meta_path} lacks {missing}; cannot recompute positions")
    df = pd.read_csv(csv_path)
    df["pos_mm"] = [
        _dead_reckoned_pos_mm(
            t, meta["actual_start_mm"], meta["end_mm"], meta["feed_rate_mm_s"],
            meta["accel_mm_s2"], meta["t_move_start"],
        )
        for t in df["wall_time_unix"].to_numpy(dtype=float)
    ]
    return df


def orient_profile(
    result: ProfileResult,
    *,
    instrument: str,
    frames: "FrameRegistry",
    calibration: Optional["LinearCalibration"] = None,
    config: Optional[Dict[str, Any]] = None,
    axis: Optional[str] = None,
    gantry_start: Optional[Sequence[float]] = None,
    output: Optional[Union[str, Path]] = None,
) -> Any:
    """Place the samples of a pass in the experiment frame.

    Adds the columns `experiment_x_mm`, `experiment_y_mm` and `experiment_z_mm`, and with a
    calibration also `height_mm`. Without a calibration, `experiment_z_mm` is only the
    instrument's mounting height and says nothing about the surface.

    Args:
        result: The pass.
        instrument: Name of the rangefinder in the `frames` section.
        frames: The rig's coordinate frames, such as `lab.frames`.
        calibration: Converts the sensor's reading to a height.
        config: The instrument's configuration section. Its `calibration_file` is used
            if `calibration` is not given.
        axis: The axis of the pass, `"X"`, `"Y"` or `"Z"`. None takes it from the
            metadata.
        gantry_start: Gantry position at the start of the pass, in mm. None takes it from
            the metadata.
        output: CSV file to write the result to.

    Returns:
        A new `DataFrame`. `result` is not changed.

    Raises:
        ValueError: If the axis or starting position is not known, or a needed column is
            missing.
    """
    import numpy as np
    import pandas as pd

    if calibration is None and config is not None:
        calibration_file = config.get("calibration_file")
        if calibration_file:
            from ...rangefinder.calibration import LinearCalibration

            calibration = LinearCalibration.from_csv(calibration_file)

    df = result.df if result.df is not None else pd.read_csv(str(result.path))
    df = df.copy()

    axis_name = axis if axis is not None else result.metadata.get("gantry_axis")
    if gantry_start is None:
        gantry_start = result.metadata.get("gantry_start")
    if axis_name is None or gantry_start is None:
        raise ValueError(
            "orient_profile() needs gantry_axis/gantry_start — from "
            "metadata (only present if FlumeLab.acquire_scan() produced "
            "this scan, or its _meta.json sidecar was loaded into "
            "result.metadata) or passed explicitly as axis=/gantry_start="
        )
    axis_index = {"X": 0, "Y": 1, "Z": 2}.get(axis_name)
    if axis_index is None:
        raise ValueError(f"gantry_axis {axis_name!r} is not one of X/Y/Z")
    if "pos_mm" not in df.columns:
        raise ValueError("orient_profile() requires a 'pos_mm' column (the travel-axis position)")

    n = len(df)
    gantry_positions = np.tile(np.asarray(gantry_start[:3], dtype=float), (n, 1))
    gantry_positions[:, axis_index] = df["pos_mm"].to_numpy(dtype=float)

    local_points = np.zeros((n, 3))
    if calibration is not None:
        raw_col = _CALIBRATION_RAW_COLUMN.get(instrument, "distance_mm")
        if raw_col not in df.columns:
            raise ValueError(
                f"calibration for {instrument!r} needs column {raw_col!r}, "
                f"not present in this CSV (have {list(df.columns)})"
            )
        df["height_mm"] = calibration.slope * df[raw_col].to_numpy(dtype=float) + calibration.intercept
        local_points[:, 2] = df["height_mm"].to_numpy(dtype=float)
    else:
        logger.warning(
            "orient_profile(%s): no calibration given or configured — "
            "experiment_z_mm reflects only the constant mount offset, not a real height",
            instrument,
        )

    experiment_points = frames.to_experiment(instrument, local_points, gantry_positions)
    df["experiment_x_mm"] = experiment_points[:, 0]
    df["experiment_y_mm"] = experiment_points[:, 1]
    df["experiment_z_mm"] = experiment_points[:, 2]

    if output is not None:
        output_path = Path(output)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        df.to_csv(output_path, index=False)

    return df
