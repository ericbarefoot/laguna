# Bench-test the instruments

You will connect one instrument at a time and check that each does what it is told. Do
this after any change to the wiring, the mounting or the config.

!!! warning "Steps marked Moves or Runs act on real hardware"
    Each has a switch that is `False`. Change it to `True` only when someone is watching
    that instrument and can reach the physical e-stop.

Do not use `example_11`, `example_12` or `example_13` from the repository without reading
them first: [they act at once](../manual/safety.md#example-scripts-that-act-straight-away).

## Gauge

```python
from laguna import FlumeLab

lab = FlumeLab("rig.yaml").add("gauge")
lab.connect_all()
print(lab.gauge.read_mm())
```

Put a flat board under the sensor and read again. If the number does not change, the gauge
may be repeating an old reading.

```python
lab.disconnect_all()
```

## Valves (Runs)

```python
import time

ALLOW_ACTUATION = False  # change to True when someone is watching the valves

lab = FlumeLab("rig.yaml").add("flow")
lab.connect_all()
print(lab.flow.get_status())

if ALLOW_ACTUATION:
    try:
        lab.flow.qin = True
        time.sleep(3)
        lab.flow.qin = False
        lab.flow.qaux = True
        time.sleep(3)
    finally:
        lab.flow.stop()
```

Make sure that the right valve moves each time.

## Calibrate the pump

laguna's built-in pump numbers belong to another pump, and with them about 1 L/min already
means full speed. Measure your own.

With the same connected `lab`, run the pump at a fixed frequency and measure the discharge
with a bucket and a stopwatch. Repeat for at least three speeds. Five or more is better.

!!! danger "Walk the water circuit first"
    laguna cannot see the manual valves. Make sure that there is water for the pump and that
    it will not run against closed valves.

```python
ALLOW_ACTUATION = False  # change to True after walking the water circuit

if ALLOW_ACTUATION:
    try:
        lab.flow.qin = True  # if your circuit uses this valve
        if lab.flow.set_frequency_hz(20) and lab.flow.start():
            time.sleep(60)
        else:
            print("The drive did not answer")
    finally:
        lab.flow.stop()
```

Fit and save the results. These numbers are made up:

```python
from laguna.flow.calibration import PumpCalibration, PumpCalibrationPoint

points = [
    PumpCalibrationPoint(freq_hz=15, discharge_lpm=4.1),
    PumpCalibrationPoint(freq_hz=30, discharge_lpm=11.8),
    PumpCalibrationPoint(freq_hz=45, discharge_lpm=18.9),
    PumpCalibrationPoint(freq_hz=60, discharge_lpm=25.2),
]
calibration = PumpCalibration.fit("main pump", points)
print(calibration.r_squared, calibration.residuals_lpm())
print(calibration.hz_for_lpm(12.0))
calibration.to_csv("pump_calibration.csv")
```

Then add `calibration_file: pump_calibration.csv` under `flow`. From then on, a flow that
the pump cannot reach raises an error in place of running at full speed. Check one flow
between your measured points before you trust the fit.

```python
lab.disconnect_all()
```

## Weir (Moves)

```python
ALLOW_MOTION = False  # change to True when the weir is clear

lab = FlumeLab("rig.yaml").add("weir")
lab.connect_all()
print(lab.weir.get_elevation())

if ALLOW_MOTION:
    target = lab.weir.get_elevation() + 5
    if lab.weir.go_to_elevation(target):
        lab.weir.wait_for_move(timeout=60)
    print(target, lab.weir.get_elevation())
```

If the second pair of numbers differs, the move failed or timed out.

```python
lab.disconnect_all()
```

## Cameras

```python
lab = FlumeLab("rig.yaml").add("pi_cameras")
lab.connect_all()
print(lab.pi_cameras.check_connectivity())
print(lab.pi_cameras.check_clock_sync())
results = lab.pi_cameras.trigger_capture()
lab.pi_cameras.fetch_images(results, "bench_images")
lab.disconnect_all()
```

Open the images and check the focus, the framing and the exposure.

## Gantry and scanner

See [Position the gantry](position-the-gantry.md) and
[Scan the bed](scan-the-bed.md#check-the-first-scan).

When everything works, go through the [rig checks](../manual/rig-checks.md) that nobody
has done yet.
