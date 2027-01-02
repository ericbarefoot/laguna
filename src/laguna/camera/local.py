"""Camera attached to this computer. Not finished."""

from typing import Any, Dict, Optional
import logging

logger = logging.getLogger(__name__)


class LocalCamera:
    """Placeholder for a camera on this computer.

    Warning:
        No camera is opened and no frames are recorded yet, although `start()` and
        `start_recording()` return True.

    Attributes:
        name: Camera name.
        device_id: Camera number.
        fps: Frames per second.
        resolution: Width and height in pixels.
        capture_format: Pixel format.
        camera: The open camera. Always None for now.
        is_recording: Whether `start()` has been called.
        frame_count: Number of `get_frame()` calls since `start()`.
    """

    def __init__(self, config: Dict[str, Any]) -> None:
        """Store the settings.

        Args:
            config: Settings `name`, `device_id`, `fps`, `resolution` and
                `capture_format`, all optional.
        """
        self.name = config.get("name", "local")
        self.device_id = config.get("device_id", 0)
        self.fps = config.get("fps", 30)
        self.resolution = tuple(config.get("resolution", (1920, 1080)))
        self.capture_format = config.get("capture_format", "BGR")

        self.camera = None
        self.is_recording = False
        self.frame_count = 0

        logger.info("LocalCamera '%s' initialised (device %s)", self.name, self.device_id)

    def start(self) -> bool:
        """Mark the camera as running. No camera is opened yet.

        Returns:
            Always True.
        """
        try:
            # TODO: implement with cv2.VideoCapture
            # import cv2
            # self.camera = cv2.VideoCapture(self.device_id)
            # self.camera.set(cv2.CAP_PROP_FPS, self.fps)
            self.is_recording = True
            self.frame_count = 0
            logger.info("LocalCamera '%s' started", self.name)
            return True
        except Exception as exc:
            logger.error("Failed to start LocalCamera '%s': %s", self.name, exc)
            return False

    def stop(self) -> None:
        """Mark the camera as stopped."""
        if self.is_recording:
            # TODO: self.camera.release()
            self.is_recording = False
            logger.info("LocalCamera '%s' stopped (frames: %d)", self.name, self.frame_count)

    def get_frame(self) -> Optional[Any]:
        """Count a frame. No image is read yet.

        Returns:
            Always None.
        """
        if not self.is_recording:
            logger.warning("LocalCamera '%s': not recording", self.name)
            return None
        try:
            # TODO: ret, frame = self.camera.read(); return frame if ret else None
            self.frame_count += 1
            return None
        except Exception as exc:
            logger.error("LocalCamera '%s' frame error: %s", self.name, exc)
            return None

    def start_recording(self, output_file: str) -> bool:
        """Not finished. No file is written.

        Args:
            output_file: File meant for the video.

        Returns:
            Always True.
        """
        try:
            # TODO: cv2.VideoWriter setup
            logger.info("LocalCamera '%s': recording to %s", self.name, output_file)
            return True
        except Exception as exc:
            logger.error("LocalCamera '%s': failed to start recording: %s", self.name, exc)
            return False

    def stop_recording(self) -> None:
        """Not finished. Only writes a log message."""
        logger.info("LocalCamera '%s': recording stopped", self.name)

    def get_frame_count(self) -> int:
        """Return the number of `get_frame()` calls since `start()`."""
        return self.frame_count


# Backwards-compatibility alias — existing code that imports CameraAcquisition still works.
CameraAcquisition = LocalCamera
