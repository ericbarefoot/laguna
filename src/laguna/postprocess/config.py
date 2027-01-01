"""Settings for post-processing, and the YAML file that holds them."""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml

from ..frames import AffineTransform, FrameRegistry
from .regions import Rect, Shape, shape_from_dict

#: Ways to put a scan into the coordinates the rest of the config uses.
ORIENT_MODES = ("scanner", "frame", "metadata")


@dataclass
class NoiseParams:
    """Settings for removing isolated points, with the LAStools program `lasnoise`.

    Attributes:
        enabled: Whether to do this step.
        step_xy: Horizontal cell size in mm.
        step_z: Vertical cell size in mm.
        isolated: Points with fewer neighbours than this are removed. Neighbours
            are counted in the 3 x 3 x 3 cells around the point. The LAStools manual
            is unclear about points with exactly this many.
    """

    enabled: bool = True
    step_xy: float = 3
    step_z: float = 3
    isolated: int = 8


@dataclass
class GroundParams:
    """Settings for finding ground points, with the LAStools program `lasground_new`.

    Attributes:
        enabled: Whether to do this step. If not, every point goes into the DEM.
        step: Cell size of the first rough ground grid, in mm.
        offset: Height above the ground surface at which a point still counts as
            ground, in mm.
        spike: Spikes larger than this are removed, in mm.
        bulge: How far the ground may bulge out from a flat triangle, in mm.
    """

    enabled: bool = True
    step: float = 10
    offset: float = 0.5
    spike: float = 1
    bulge: float = 1


@dataclass
class DemParams:
    """Settings for the grid, made with the LAStools program `las2dem`.

    Attributes:
        step: Cell size in mm.
        kill: Longest triangle side to fill across, in mm. Larger gaps stay empty.
        nodata: Value of empty cells.
    """

    step: float = 1
    kill: float = 25
    nodata: float = -9999


@dataclass
class PostprocessConfig:
    """All post-processing settings.

    Lengths are in mm, in the coordinates that `orient` selects.

    Attributes:
        roi: Rectangle to keep. It also sets the extent of the DEM, so DEMs made with
            the same settings line up cell by cell.
        orient: Coordinates to work in. `"scanner"` uses the scan as saved,
            `"frame"` applies `frame`, and `"metadata"` uses the gantry position
            stored in the scan's `.npz` file and the frames in `rig_config`.
        frame: Transform for `"frame"`, in the form that `AffineTransform.from_config()`
            reads.
        rig_config: Rig config file with a `frames` section, for `"metadata"`.
        include: If not empty, keep only points inside one of these shapes.
        exclude: Remove points inside any of these shapes.
        z_range: Lowest and highest z to keep, or None.
        noise: Noise removal settings.
        ground: Ground settings.
        dem: Grid settings.
        output_dir: Folder for the results.
        cores: Number of scans to process at once.
        base_dir: Folder that relative paths start from. `load_postprocess_config()`
            sets it to the folder of the config file.
    """

    roi: Rect
    orient: str = "scanner"
    frame: dict | None = None
    rig_config: str | None = None
    include: list[Shape] = field(default_factory=list)
    exclude: list[Shape] = field(default_factory=list)
    z_range: tuple[float, float] | None = None
    noise: NoiseParams = field(default_factory=NoiseParams)
    ground: GroundParams = field(default_factory=GroundParams)
    dem: DemParams = field(default_factory=DemParams)
    output_dir: str = "postprocessed"
    cores: int = 8
    base_dir: str = field(default=".", repr=False, compare=False)

    @property
    def out_path(self) -> Path:
        """Full path of the output folder."""
        return (Path(self.base_dir) / self.output_dir).resolve()

    @property
    def transform(self) -> AffineTransform:
        """Transform for `orient: frame`. For other modes, one that changes nothing."""
        if self.orient != "frame":
            return AffineTransform.identity()
        return AffineTransform.from_config(self.frame)

    def rig_frames_config(self) -> dict:
        """Read the `frames` section of the rig config file.

        Returns:
            The section.

        Raises:
            ValueError: If `rig_config` is not set or has no such section.
        """
        if not self.rig_config:
            raise ValueError(
                "orient: metadata needs rig_config, the rig YAML with a frames section"
            )
        path = Path(self.base_dir) / Path(self.rig_config).expanduser()
        frames = (yaml.safe_load(path.read_text()) or {}).get("frames")
        if not frames:
            raise ValueError(f"{path} has no frames section")
        return frames

    @property
    def frames(self) -> FrameRegistry:
        """Frames from the rig config file.

        Raises:
            ValueError: If `rig_config` is not set or has no `frames` section.
        """
        return FrameRegistry.from_config(self.rig_frames_config())

    def validate(self) -> None:
        """Check that the settings for `orient` are complete.

        Raises:
            ValueError: If they are not.
        """
        if self.orient not in ORIENT_MODES:
            raise ValueError(f"orient must be one of {ORIENT_MODES}, got {self.orient!r}")
        if self.orient == "frame":
            if not self.frame:
                raise ValueError("orient: frame needs a frame transform")
            AffineTransform.from_config(self.frame)
        if self.orient == "metadata":
            self.frames

    @property
    def grid_shape(self) -> tuple[int, int]:
        """Size of the DEM as (rows, columns)."""
        s = self.dem.step
        return (
            round((self.roi.ymax - self.roi.ymin) / s),
            round((self.roi.xmax - self.roi.xmin) / s),
        )

    def to_dict(self) -> dict:
        """Return the settings as plain values for YAML.

        Returns:
            Dict that `from_dict()` can read. `base_dir` is left out.
        """
        return {
            "orient": self.orient,
            "frame": self.frame,
            "rig_config": self.rig_config,
            "roi": self.roi.to_dict(),
            "include": [s.to_dict() for s in self.include],
            "exclude": [s.to_dict() for s in self.exclude],
            "z_range": list(self.z_range) if self.z_range else None,
            "noise": asdict(self.noise),
            "ground": asdict(self.ground),
            "dem": asdict(self.dem),
            "output_dir": self.output_dir,
            "cores": self.cores,
        }

    @classmethod
    def from_dict(cls, d: dict) -> PostprocessConfig:
        """Build the settings from plain values.

        Args:
            d: Settings. Only `roi` is required.

        Returns:
            The settings, not yet checked with `validate()`.

        Raises:
            ValueError: If a shape is not valid.
        """
        roi = shape_from_dict({"type": "rect", **d["roi"]})
        if not isinstance(roi, Rect):
            raise ValueError("roi must be a rectangle")
        return cls(
            roi=roi,
            orient=d.get("orient", "scanner"),
            frame=d.get("frame") or None,
            rig_config=d.get("rig_config"),
            include=[shape_from_dict(s) for s in d.get("include") or []],
            exclude=[shape_from_dict(s) for s in d.get("exclude") or []],
            z_range=tuple(d["z_range"]) if d.get("z_range") else None,
            noise=NoiseParams(**d.get("noise", {})),
            ground=GroundParams(**d.get("ground", {})),
            dem=DemParams(**d.get("dem", {})),
            output_dir=d.get("output_dir", "postprocessed"),
            cores=d.get("cores", 8),
        )

    def processing_hash(self) -> str:
        """Identify the settings that affect the results.

        A scan is processed again when this changes. Labels, the output folder and the
        number of cores do not count. With `orient: metadata`, the rig's frames do.

        Returns:
            A short hash.
        """
        d = self.to_dict()
        for k in ("output_dir", "cores", "rig_config"):
            d.pop(k)
        if self.orient != "frame":
            d.pop("frame")
        if self.orient == "metadata":
            d["rig_frames"] = self.rig_frames_config()
        for s in d["include"] + d["exclude"] + [d["roi"]]:
            s.pop("label", None)
        return hashlib.sha256(json.dumps(d, sort_keys=True).encode()).hexdigest()[:16]


def load_postprocess_config(path: str | Path, orient: str | None = None) -> PostprocessConfig:
    """Read and check a config file.

    Args:
        path: YAML file.
        orient: Value to use in place of the file's `orient`.

    Returns:
        The settings.

    Raises:
        ValueError: If a setting is not valid.
    """
    path = Path(path)
    cfg = PostprocessConfig.from_dict(yaml.safe_load(path.read_text()))
    cfg.base_dir = str(path.parent.resolve())
    if orient:
        cfg.orient = orient
    cfg.validate()
    return cfg


def save_postprocess_config(cfg: PostprocessConfig, path: str | Path) -> None:
    """Write the settings to a YAML file. An existing file is replaced.

    Args:
        cfg: The settings.
        path: File to write.
    """
    Path(path).write_text(yaml.safe_dump(cfg.to_dict(), sort_keys=False, default_flow_style=None))
