# 4. Scan a surface

You will plan a laser survey of a bed, run it in strips, resume it after an interruption, and plot the result.

**This is a rehearsal.** The pretend scanner returns a small made-up surface, so you learn the workflow and not what your bed looks like.

You need the `viz` extra for the plot: `pip install -e ".[viz]"` in your clone.

## Describe the scanner

Save as `scan.yaml`:

```yaml title="scan.yaml"
gantry:
  safe_mode: true
gocator:
  travel_speed_mm_s: 20
  frame_rate_hz: 140
  fixed_length_mm: 200
  scan:
    axis: X
    end_mm: 200
    feed_rate_mm_s: 20
    formats: [npz]        # without this, scheduled scans are not saved
frames:
  instruments:
    gocator:
      translation: [0, 0, -325]
```

+Z is up, so the `-325` under `frames` says the scanner measures 325 mm below the point you command. To measure the bed at Z 0, the gantry goes to Z 325.

The Gocator measures one line at a time, and the gantry's travel turns lines into a surface. The spacing between lines is speed divided by frame rate, here 20 / 140 = 0.14 mm. Laguna uses `travel_speed_mm_s` to work out that spacing, so it must match the speed you really scan at, or the surface comes out stretched.

```python
import logging

from laguna import CheckpointStore, FlumeLab
from laguna.survey import SurveyRunner, Tile

lab = FlumeLab("scan.yaml", simulate=True)
logging.getLogger().setLevel(logging.ERROR)
lab.add_all()
lab.connect_all()
```

## Plan before you move

A bed is usually wider than one pass can see. A `Tile` covers it in overlapping strips:

```python
bed = Tile(
    origin=[0, 0, 0],       # corner of the area, mm
    length_mm=100,          # along the direction of travel
    width_mm=150,           # across it
    swath_mm=80,            # width one pass sees
    overlap=0.1,            # repeat 10% between strips
    scan_speed=20,          # must match travel_speed_mm_s
    travel_speed=100,       # between strips
)
print(bed.describe())
print("scanning time:", bed.duration_s(), "s")
```

The plan is two passes, in opposite directions to save travel. The time covers scanning only. Moving between strips is extra.

A dry run works out the gantry positions without moving or measuring:

```python
passes = SurveyRunner(lab, bed).run(dry_run=True)
print(len(passes), "passes planned")
```

## Run it, and survive an interruption

A checkpoint file records each strip as it finishes. To see it work, scan the first strip and then fail on the second:

```python
runner = SurveyRunner(lab, bed, checkpoint=CheckpointStore("bed.json"))
really_acquire = lab.gocator.acquire
calls = []

def fail_on_second(*args, **kwargs):
    calls.append(1)
    if len(calls) == 2:
        raise RuntimeError("pretend power cut")
    return really_acquire(*args, **kwargs)

lab.gocator.acquire = fail_on_second
try:
    runner.run()
except RuntimeError as error:
    print("Interrupted:", error)
lab.gocator.acquire = really_acquire
```

Now pick up where it stopped. `resume=True` is what makes it read the old file:

```python
store = CheckpointStore("bed.json", resume=True)
runner = SurveyRunner(lab, bed, checkpoint=store)
print("still to do:", [p.index for p in runner.pending()])
runner.run(keep_results=True)
print("finished:", runner.completed)
```

Only the second strip ran again. Strips are numbered from 0, so it is strip 1. If you change the plan, Laguna refuses the old checkpoint, because its finished strips no longer describe the same places. If you forget `resume=True`, the old file is renamed and kept, and the survey starts over.

## Plot a scan

```python
import matplotlib

matplotlib.use("Agg")       # draw to a file, no window needed
from laguna.frames import orient_scan
from laguna.viz import plot_acquisition

scan = runner.results[0]
placed = orient_scan(scan, frames=lab.frames)
figure, axes = plot_acquisition(placed)
figure.savefig("bed.png")
print(scan.valid_count, "points")
```

`orient_scan()` turns the scanner's own coordinates into positions in the flume. Open `bed.png` to see the footprint and the surface.

!!! note "The position in this plot is not meaningful"
    The surface lands about a metre away from the area you planned, because the pretend scanner reports a view 2 m wide. On a real rig, set `gocator.mounting` to say which way the sensor is turned, and check the plotted position against something you can measure.

## Find the saved files

```python
from pathlib import Path

for path in sorted(Path("data/scans").glob("*.npz")):
    print(path)
lab.disconnect_all()
```

There are two files, one per strip. A lab you build by hand, as here, saves to `data/scans`. One built with `setup_run()` saves to the run's own folder, `runs/<run id>/gocator/`.

Load one later with `SurfaceScan.from_npz(path)` from `laguna.scanner.pointcloud`.

## Put a survey on a schedule

To repeat the survey through an experiment, describe it in the config file instead and use `setup_run()`:

```yaml
surveys:
  bed:
    kind: tile
    origin: [0, 0, 0]
    length_mm: 100
    width_mm: 150
    swath_mm: 80
    scan_speed: 20
    travel_speed: 100
    interval_s: 1800
```

Keep `formats` set in the `gocator` section. Without it, a scheduled survey reports success and saves no scan files ([issue #149](https://github.com/ericbarefoot/laguna/issues/149)).

A misspelt key here is an error when you call `setup_run()`, before anything moves.

Next: [Schedule your own action](05-schedule-your-own-action.md).
