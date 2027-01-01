# Scan the bed

You will take one test scan, check it, and then plan a survey of a larger area.

The gantry moves during every scan. Follow
[Position the gantry](position-the-gantry.md) first, and keep the path clear.

## Take one scan

Move to the start of the line, then scan to `end_mm`. The positions are examples:

```python
from laguna import FlumeLab

ALLOW_MOTION = False  # change to True at the rig, after checking that it is clear

SCAN_Z = 100          # the height that you scan from on your rig

lab = FlumeLab("rig.yaml").add("gantry").add("gocator")
if not lab.connect_all():
    raise SystemExit("Not everything connected")

if ALLOW_MOTION:
    lab.gantry.set_safe_mode(False)

lab.gantry.move_to(Z=SCAN_Z, speed=10).wait()
lab.gantry.move_to(X=100, Y=200, speed=20).wait()

scan = lab.gocator.acquire(
    gantry=lab.gantry, axis="X", end_mm=300, feed_rate_mm_s=20, return_to_start=False
)
print(scan.shape, scan.valid_count)
files = lab.gocator.save_scan(scan, name="test_scan", formats=("npz",))
print(files)
```

## Check the first scan

Put something asymmetric on the bed, such as an L-shaped bracket, and plot the result:

```python
from laguna.viz import plot_acquisition

fig, axes = plot_acquisition(scan)
fig.savefig("test_scan.png")
```

- **Mirrored?** The signs in `gocator.mounting` are wrong. This has not been settled for
  the lab's own rig, so do check it.
- **Gaps?** The surface may be outside the scanner's range. Change Z or the `active_area`.
- **Stretched along the travel direction?** The gantry was not at the speed that the
  scanner was told. Use a longer `settle_s` or a lower speed.

## Plan a survey

Add the area to `rig.yaml`, in experiment coordinates:

```yaml
surveys:
  bed:
    kind: tile
    roi: {x_mm: [300, 900], y_mm: [200, 600], z_mm: 100}
    swath_mm: 200
    min_overlap: 0.1
    scan_speed: 20
    interval_s: 1800
```

Use `swath_mm: auto` to take the width from the scanner. Make sure that
`gocator.scan.formats` is set, or nothing is saved.

Preview it. This moves nothing:

```python
import logging

from laguna import CheckpointStore
from laguna.survey import SurveyRunner
from laguna.survey_config import build_survey

logging.basicConfig(level=logging.INFO)   # shows the gantry position of each pass
lab.config.load_from_file("rig.yaml")   # read the survey that you just added
survey, options = build_survey("bed", lab.config.get("surveys")["bed"], lab)
runner = SurveyRunner(
    lab, survey, checkpoint=CheckpointStore("bed_survey.json"), **options
)
runner.run(dry_run=True)
print(survey.describe())
print(survey.duration_s())   # a minimum, in seconds
```

The log line for each pass shows where the **gantry** will go. Check those positions
against the space that you have. If they are shifted by half the scanner's width along the
travel direction, `gocator.mounting` is missing or wrong. Passes run past both ends of the area so that the
speed is steady while measuring. The dry run does **not** check fences.

Run it now, by hand:

```python
if ALLOW_MOTION:
    done = runner.run()
    print(len(done), "passes finished")
```

Scans that you take by hand are saved in `data/scans/`, not in a run folder.

Or let `setup_run()` run it on the schedule, as in [Schedule a run](schedule-a-run.md). The
`interval_s` above makes it run every 30 minutes, starting at 30 minutes.

## Finish

```python
lab.gantry.set_safe_mode(True)
lab.disconnect_all()
```

Next: [process the scans](process-scans.md).
