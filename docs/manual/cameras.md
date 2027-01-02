# Cameras

## Raspberry Pi cameras

Set the hosts and a trigger in the config:

```yaml
pi_cameras:
  hosts: [pi1.local, pi2.local]
  ssh_user: ucrs
  ssh_key: ~/.ssh/id_ed25519
  interval_s: 30
```

Before every run:

```python
lab.pi_cameras.check_connectivity()   # True or False for each host
lab.pi_cameras.check_clock_sync()     # clock offsets for each host
```

**`connect()` always reports success**, even if a Pi is switched off, so the check above is
the only early warning. A failed capture is logged and does not pause the run.

Each trigger is sent ahead of time so that all cameras fire together: 5 s by default, or
10 s with fixed exposure. Keep `interval_s` longer than that plus the download time. If a
capture is still going when the next one is due, the run pauses.

### Exposure

By default, each frame sets its own exposure and white balance, so brightness and colour
drift through a run. To fix them:

```bash
laguna-picam --config rig.yaml calibrate --output pi_camera_calibration.json
```

```yaml
pi_cameras:
  exposure:
    mode: calibrated
    calibration_file: ./pi_camera_calibration.json
```

Calibrate with the lighting that you will use for the run.

### Quick looks

```bash
laguna-picam --config rig.yaml list
laguna-picam --config rig.yaml snap 1 --output test.jpg
```

## Canon DSLRs

Install with `pip install "laguna[dslr]"` (Linux only). Each camera is matched by its body
serial number, so the USB port does not matter.

```yaml
dslr_cameras:
  interval_s: 60
  capture_target: card
  cameras:
    Overhead:
      serial: "0123456789"
      exposure: {iso: "800", aperture: "5.6", shutter: "1/125"}
```

On each camera: mode dial on M, lens on MF, auto power-off disabled, card in and unlocked.
laguna checks these when it connects.

- **All or nothing.** If one configured camera is missing, none of them connect.
- **A failed capture pauses the whole run**, unlike the Pi cameras.
- With `capture_target: card`, a copy stays on the card. With `ram`, the download is the
  only copy.
