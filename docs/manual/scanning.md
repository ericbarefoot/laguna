# Scanning

The Gocator laser scanner has no encoder. The gantry carries it at constant speed, and
laguna works out the distance along the travel direction from that speed. Steady motion is
therefore part of the measurement.

## Scans are not saved unless you ask

!!! danger "Set `gocator.scan.formats`"
    Without it, scheduled scans and surveys run and are logged as successful, but
    **no scan file is written**. This was confirmed in simulation ([#149](https://github.com/ericbarefoot/laguna/issues/149)).

```yaml
gocator:
  scan:
    formats: [npz, laz]
```

`npz` keeps the full scan with its metadata. `laz` is a point cloud for other tools and
needs the `scanner` extra: `pip install "laguna[scanner]"`.

## One scan

```python
scan = lab.gocator.acquire(
    gantry=lab.gantry, axis="X", end_mm=600, feed_rate_mm_s=20
)
files = lab.gocator.save_scan(scan, formats=("npz", "laz"))
```

The scan starts at the gantry's current position and ends at `end_mm`, both in gantry
coordinates. It moves the gantry, so safe mode must be off. The path is checked against
fences.

To run one on a schedule, put `axis`, `end_mm` and `feed_rate_mm_s` under `gocator.scan`.
Add `return_to_start: true`, or the next scan starts where the last one ended.

A scan that is paused is thrown away. So is one whose gantry move is halted.

## Settings that matter

| Setting | Effect |
|---|---|
| `travel_speed_mm_s` | Scales the travel direction. Scans with the gantry set it from the feed rate |
| `frame_rate_hz` | Profiles per second. Spacing along travel is speed divided by frame rate |
| `frame_rate_max: true` | Uses the sensor's highest rate instead. Do not set both |
| `active_area` | The region measured. A smaller one allows a higher rate. Anything outside is lost |
| `uniform_spacing` | `true` gives a height map, `false` a point cloud with native spacing |
| `mounting` | How the sensor's axes sit on the gantry |

`lab.gocator.solve_scan_rates(feed_rate_mm_s=20)` shows what the current settings give.

`mounting` also decides **where a survey drives the gantry**, so set it before you plan
one. See [Surveys](#surveys).

**Rig check:** the sign of the mounting is not settled
([#26](https://github.com/ericbarefoot/laguna/issues/26)). Scan something asymmetric and
make sure that the result is not mirrored.

## Surveys

A survey covers an area or a line with several passes.

| Kind | Use it for |
|---|---|
| `tile` | An area, as parallel passes that overlap |
| `traverse` | One line, with one or more instruments, repeated if you like |

```yaml
surveys:
  bed:
    kind: tile
    roi: {x_mm: [100, 700], y_mm: [0, 800], z_mm: 50}
    swath_mm: auto
    min_overlap: 0.1
    scan_speed: 20
    interval_s: 1800
```

Coordinates are in the experiment frame. `swath_mm: auto` reads the scanner's active area.

!!! danger "A survey needs the right `gocator.mounting`"
    A tile lines up the edge of the laser line with the edge of the area. It uses
    `mounting` and the active area to work out where that edge is. Without a mounting,
    laguna takes the laser line to lie along gantry X. A tile scanned along X is then
    shifted along X by half the scanner's width. In simulation, that moved it by 1000 mm.

!!! warning "Tile passes travel past both ends"
    Each pass starts before the tile and stops after it, so that the gantry is at steady
    speed while it measures. The extra distance at each end is speed² ÷ (2 × acceleration).
    `survey.describe()` shows it only after a dry run on the real gantry, because the
    acceleration is read from there. A rehearsal shows none. Leave room for it.

Preview a survey before it moves anything:

```python
import logging

from laguna.survey import SurveyRunner
from laguna.survey_config import build_survey

logging.basicConfig(level=logging.INFO)   # shows the gantry position of each pass
survey, options = build_survey("bed", lab.config.get("surveys")["bed"], lab)
SurveyRunner(lab, survey, **options).run(dry_run=True)
print(survey.describe())
```

`describe()` gives experiment coordinates. **Compare the gantry positions in the log
lines with the space that you really have.**

**A dry run does not check fences.** In simulation, a dry run passed for a tile that the
real run then refused.

A paused survey is logged as interrupted and is not repeated. See
[Re-acquire an interrupted survey](recovery.md#re-acquire-an-interrupted-survey).

## Rangefinders

`lab.od2000` and `lab.wtt12l` measure one distance at a time:

```python
lab.od2000.activate()
print(lab.od2000.read_mm())
lab.od2000.deactivate()
```

The `interval_s` and `trigger_at` settings are accepted for rangefinders but do nothing.
No rangefinder reading is ever scheduled.

`lab.acquire_scan("od2000", end=[...], feed_rate_mm_s=10)` records a line while the gantry
moves.

!!! danger "Use `acquire_scan()` only along X or Y, with zero offsets"
    The program on the Raspberry Pi converts distances with a fixed 15 mm per unit. It
    ignores an axis's own `mm_per_unit` and the gantry's `coordinate_offset`. With the
    default Z setting of 13.5, a scan asked to go to Z = 100 was sent to Z = 90. The
    fence check uses the position you asked for, not the one it goes to.
