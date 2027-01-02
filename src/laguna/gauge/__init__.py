"""Water-level gauge: abstract interface and the Massa ultrasonic sensor."""

from .sensor import SaflWaterLevelSensor, WaterLevelSensor

__all__ = ["WaterLevelSensor", "SaflWaterLevelSensor"]
