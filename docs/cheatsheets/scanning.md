# Scanning cheatsheet

**Set `gocator.scan.formats: [npz, laz]`, or scheduled scans and surveys are not saved.**

## Scan

```python
scan = lab.gocator.acquire(gantry=lab.gantry, axis="X", end_mm=600, feed_rate_mm_s=20)
lab.gocator.save_scan(scan, formats=("npz", "laz"))
```

Starts where the gantry is. Needs safe mode off.

Spacing along travel = feed rate ÷ frame rate. 20 mm/s at 140 Hz gives 0.14 mm.

## Survey

```python
survey, options = build_survey("bed", lab.config.get("surveys")["bed"], lab)
runner = SurveyRunner(lab, survey, **options)
runner.run(dry_run=True)   # preview, no motion and NO fence check
print(survey.describe())
runner.run()
```

- Imports: `laguna.survey_config.build_survey` and `laguna.survey.SurveyRunner`.
- Set `gocator.mounting` first, or passes can be shifted by half the scanner's width. Check
  the gantry positions that the dry run logs.
- Passes travel past both ends by speed² ÷ (2 × acceleration).
- To finish an interrupted survey, add `checkpoint=CheckpointStore(path, resume=True)`.
  **Without `resume=True` it starts over.**

## Load and plot

```python
scan = SurfaceScan.from_npz(path)
placed = orient_scan(scan, frames=lab.frames)
points = placed.to_points()          # N x 3, mm
plot_acquisition(placed)
```

Imports: `laguna.scanner.SurfaceScan`, `laguna.frames.orient_scan`,
`laguna.viz.plot_acquisition`.

## DEMs

```bash
laguna-postprocess status runs/<run_id>/gocator -c postprocess.yaml
laguna-postprocess run runs/<run_id>/gocator -c postprocess.yaml
```

Needs LAStools. Add `--force` to redo finished scans.

## Rangefinder lines

Use `lab.acquire_scan()` along X or Y only, and with zero `coordinate_offset`.
