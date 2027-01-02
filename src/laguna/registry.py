"""Map from config-section name to subsystem class.

`FlumeLab.add(name)` and `FlumeLab.add_all()` look names up in
`SUBSYSTEM_REGISTRY`. Each class must provide
`from_config(cls, config: Config)`.

Two classes are left out on purpose. Build them yourself and pass the object
to `lab.add()`:

- `CameraManager` takes a list of cameras, not one config section.
- `MqttSubscriber` would open a second broker connection under `add_all()`,
  because the weir, gauge and flow subsystems each make their own.
"""

from typing import Dict, Type

from .camera.dslr import DslrCameraSubsystem
from .camera.network import CameraArray
from .flow.controller import SaflFlowController
from .gauge.sensor import SaflWaterLevelSensor
from .joystick.subsystem import JoystickSubsystem
from .rangefinder.subsystem import OD2000Rangefinder, WTT12LRangefinder
from .robot.macron.controller import GantryController
from .scanner.gocator import GocatorScanner
from .weir.controller import SaflWeirController

SUBSYSTEM_REGISTRY: Dict[str, Type] = {
    "gantry": GantryController,
    "weir": SaflWeirController,
    "gauge": SaflWaterLevelSensor,
    "flow": SaflFlowController,
    "gocator": GocatorScanner,
    "od2000": OD2000Rangefinder,
    "wtt12l": WTT12LRangefinder,
    "pi_cameras": CameraArray,
    "dslr_cameras": DslrCameraSubsystem,
    "joystick": JoystickSubsystem,
}
