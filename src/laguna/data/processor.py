"""Buffer for experiment data. Not finished."""

import logging
from pathlib import Path
from typing import Any, Dict, List, Optional

logger = logging.getLogger(__name__)


class DataProcessor:
    """Holds data points in memory.

    Warning:
        Nothing is written to disk yet. Points are lost when the program ends.

    Attributes:
        config: The settings.
        output_directory: Folder meant for the output.
        compression: Compression meant for the output. Not used.
        data_buffer: The data points.
        is_processing: Not used.
    """

    def __init__(self, config: Dict[str, Any]):
        """Create an empty buffer and the output folder.

        Args:
            config: Settings. `output_directory` defaults to `./data/` and
                `compression` to `"gzip"`.
        """
        self.config = config
        self.output_directory = Path(config.get("output_directory", "./data/"))
        self.compression = config.get("compression", "gzip")

        # Ensure output directory exists
        self.output_directory.mkdir(parents=True, exist_ok=True)

        self.data_buffer: List[Dict[str, Any]] = []
        self.is_processing = False

        logger.info(f"Data processor initialized (output: {self.output_directory})")

    def add_data_point(self, data: Dict[str, Any]) -> None:
        """Add one data point to the buffer.

        Args:
            data: The data point.
        """
        self.data_buffer.append(data)

        if len(self.data_buffer) % 100 == 0:
            logger.debug(f"Data buffer size: {len(self.data_buffer)}")

    def add_data_points(self, data_list: List[Dict[str, Any]]) -> None:
        """Add several data points to the buffer.

        Args:
            data_list: The data points.
        """
        self.data_buffer.extend(data_list)
        logger.debug(f"Added {len(data_list)} data points (total: {len(self.data_buffer)})")

    def clear_buffer(self) -> None:
        """Delete all data points from the buffer."""
        self.data_buffer.clear()
        logger.debug("Data buffer cleared")

    def process_data(self) -> List[Dict[str, Any]]:
        """Return a copy of the buffer. No processing is done yet.

        Returns:
            The data points.
        """
        if not self.data_buffer:
            logger.warning("No data to process")
            return []

        # TODO: Implement data processing pipeline
        # - Apply calibration factors
        # - Filter outliers
        # - Interpolate missing values
        # - Resample if needed

        processed_data = self.data_buffer.copy()
        logger.info(f"Processed {len(processed_data)} data points")

        return processed_data

    def save_data(self, filename: str, data: Optional[List[Dict[str, Any]]] = None) -> bool:
        """Not finished.

        Args:
            filename: Name of the output file.
            data: Data points to save.

        Raises:
            NotImplementedError: Always.
        """
        raise NotImplementedError(
            "DataProcessor.save_data() does not write anything yet — "
            "HDF5/CSV export and compression are unimplemented. See "
            "docs/archive/COSCRIPTING_ROADMAP.md on the archive/docs-pre-rework branch."
        )

    def export_data(self, format: str = "csv") -> Optional[str]:
        """Not finished. Nothing is written.

        Args:
            format: File format.

        Returns:
            Always None.
        """
        if not self.data_buffer:
            logger.warning("No data to export")
            return None

        try:
            # TODO: Implement multi-format export
            processed_data = self.process_data()
            filename = f"export_{Path.cwd().name}.{format}"

            if self.save_data(filename, processed_data):
                return str(self.output_directory / filename)
            return None
        except Exception as e:
            logger.error(f"Failed to export data: {e}")
            return None

    def get_buffer_size(self) -> int:
        """Return the number of data points in the buffer."""
        return len(self.data_buffer)
