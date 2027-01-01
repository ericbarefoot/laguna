"""Cameras: networked Raspberry Pi cameras and USB Canon DSLRs.

- `CameraArray`: Raspberry Pi cameras, triggered together over SSH.
- `DslrCameraSubsystem`: Canon DSLRs on USB.
- `CameraManager`: several `CameraArray` and `LocalCamera` objects together.
- `LocalCamera`: placeholder for a camera on this computer. Not finished.
"""

from .dslr import DslrCameraSubsystem
from .local import CameraAcquisition, LocalCamera
from .manager import CameraManager
from .network import DEFAULT_LEAD_TIME, CameraArray, CaptureResult, _resolve_passphrase

__all__ = [
    "CameraManager",
    "CameraArray",
    "CaptureResult",
    "LocalCamera",
    "CameraAcquisition",
    "DslrCameraSubsystem",
]
