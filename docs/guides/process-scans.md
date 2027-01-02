# Process scans

You will load saved scans, put them in experiment coordinates, and make elevation maps
(DEMs). None of this needs the rig.

## Load and plot one scan

```bash
pip install "laguna[scanner,viz,postprocess]"
```

```python
from pathlib import Path

from laguna.scanner import SurfaceScan
from laguna.viz import plot_acquisition

path = sorted(Path("runs").glob("*/gocator/*.npz"))[-1]   # the newest
scan = SurfaceScan.from_npz(path)
print(scan.shape, scan.valid_count)
print(scan.metadata["runtime_s"], scan.metadata["gantry_start"])

fig, axes = plot_acquisition(scan)
fig.savefig("scan.png")
```

Missing returns are `nan`.

## Put it in experiment coordinates

This needs the same `frames` and `gocator.mounting` that the rig had for the scan:

```python
from laguna import FlumeLab
from laguna.frames import orient_scan

lab = FlumeLab("rig.yaml", simulate=True)
placed = orient_scan(scan, frames=lab.frames)
points = placed.to_points()   # one row for each point: x, y, z in mm
print(points.min(axis=0), points.max(axis=0))
```

`.npz` files carry the gantry position that this needs. `.laz` files alone do not.

## Make DEMs

### Install LAStools

The pipeline runs LAStools programs, which you install separately. It looks in
`$LASTOOLS_BIN`, then on your `PATH`, then in `~/lastools/bin`. Some of the tools need a
licence. A licence warning counts as a failure, because the output may be cut short.

### Write the settings

Start from `examples/example_postprocess.yaml`, which explains each option, or from this:

```yaml title="postprocess.yaml"
orient: metadata          # place each scan by its own recorded position
rig_config: rig.yaml      # where to find frames
roi: {type: rect, xmin: 0, ymin: -200, xmax: 600, ymax: 200}
exclude: []
z_range: null
dem: {step: 1, kill: 25, nodata: -9999}
output_dir: postprocessed
```

| Setting | Choose |
|---|---|
| `orient` | `metadata` needs `.npz` files. `scanner` keeps the saved coordinates. `frame` applies one fixed shift to all |
| `roi` | The area to keep, in the coordinates that `orient` gives. With `metadata`, the minimum and maximum printed above show where the scan lies. If the area misses the scan, `run` fails with "no points left" |
| `exclude` | Clamps, bolts and other things that are not the bed |
| `z_range` | `[low, high]` to drop points outside it |

The `roi` also sets the DEM grid, so keep it the same for every scan that you want to
compare.

To draw the areas on a real scan, use the notebook
`examples/example_16_postprocess_roi_editor.ipynb`.

### Run it

```bash
laguna-postprocess status runs/<run_id>/gocator -c postprocess.yaml
laguna-postprocess run runs/<run_id>/gocator -c postprocess.yaml
```

`status` lists the scans that still need work. `run` skips the ones that are up to date, so
you can repeat it after each experiment. Add `--force` to redo everything.

| In `postprocessed/` | Contents |
|---|---|
| `dem/` | One GeoTIFF for each scan |
| `clip/` | The clipped point clouds |
| `meta/`, `logs/` | Settings used and the output of each tool |
| `manifest.csv` | The status of every scan |

### Look at them

```bash
python scripts/view_dem.py postprocessed/dem --save dems.png
```

## Before you use the numbers

- Scans through water are not corrected for refraction
  ([#92](https://github.com/ericbarefoot/laguna/issues/92)). Drain the flume, or correct
  them yourself.
- Check a known height, such as a gauge block, in the DEM.
- Check that the map is not mirrored. See
  [Check the first scan](scan-the-bed.md#check-the-first-scan).
