"""Storage backends. Only the interface exists; none of them copies files yet."""

import logging
from typing import Any, Dict

logger = logging.getLogger(__name__)


class StorageBackend:
    """Interface of a storage backend.

    Attributes:
        config: The settings.
    """

    def __init__(self, config: Dict[str, Any]):
        """Store the settings.

        Args:
            config: Settings for the backend.
        """
        self.config = config

    def connect(self) -> bool:
        """Connect to the storage.

        Returns:
            True if it worked.

        Raises:
            NotImplementedError: Always, in this base class.
        """
        raise NotImplementedError

    def disconnect(self) -> None:
        """Disconnect from the storage.

        Raises:
            NotImplementedError: Always, in this base class.
        """
        raise NotImplementedError

    def upload_file(self, local_path: str, remote_path: str) -> None:
        """Upload one file.

        Args:
            local_path: File on this computer.
            remote_path: Destination in the storage.

        Raises:
            NotImplementedError: Always, in this base class.
        """
        raise NotImplementedError

    def download_file(self, remote_path: str, local_path: str) -> None:
        """Download one file.

        Args:
            remote_path: File in the storage.
            local_path: Destination on this computer.

        Raises:
            NotImplementedError: Always, in this base class.
        """
        raise NotImplementedError

    def list_files(self, remote_path: str) -> list:
        """List files.

        Args:
            remote_path: Folder to list.

        Returns:
            The files.

        Raises:
            NotImplementedError: Always, in this base class.
        """
        raise NotImplementedError


class S3Backend(StorageBackend):
    """Placeholder for storage on Amazon S3. Copies nothing yet."""

    def connect(self) -> bool:
        """Do nothing yet.

        Returns:
            Always True.
        """
        # TODO: Implement S3 connection using boto3
        logger.info("S3 backend initialized (stub)")
        return True

    def disconnect(self) -> None:
        """Do nothing yet."""
        pass

    def upload_file(self, local_path: str, remote_path: str) -> None:
        """Do nothing yet. The file is not copied, and no error is raised.

        Args:
            local_path: File on this computer.
            remote_path: Destination in the storage.
        """
        # TODO: Implement S3 upload
        pass

    def download_file(self, remote_path: str, local_path: str) -> None:
        """Do nothing yet. The file is not copied, and no error is raised.

        Args:
            remote_path: File in the storage.
            local_path: Destination on this computer.
        """
        # TODO: Implement S3 download
        pass

    def list_files(self, remote_path: str) -> list:
        """Do nothing yet.

        Args:
            remote_path: Folder to list.

        Returns:
            Always an empty list.
        """
        # TODO: Implement S3 list
        return []


class SFTPBackend(StorageBackend):
    """Placeholder for storage on SFTP. Copies nothing yet."""

    def connect(self) -> bool:
        """Do nothing yet.

        Returns:
            Always True.
        """
        # TODO: Implement SFTP connection using paramiko
        logger.info("SFTP backend initialized (stub)")
        return True

    def disconnect(self) -> None:
        """Do nothing yet."""
        pass

    def upload_file(self, local_path: str, remote_path: str) -> None:
        """Do nothing yet. The file is not copied, and no error is raised.

        Args:
            local_path: File on this computer.
            remote_path: Destination in the storage.
        """
        # TODO: Implement SFTP upload
        pass

    def download_file(self, remote_path: str, local_path: str) -> None:
        """Do nothing yet. The file is not copied, and no error is raised.

        Args:
            remote_path: File in the storage.
            local_path: Destination on this computer.
        """
        # TODO: Implement SFTP download
        pass

    def list_files(self, remote_path: str) -> list:
        """Do nothing yet.

        Args:
            remote_path: Folder to list.

        Returns:
            Always an empty list.
        """
        # TODO: Implement SFTP list
        return []


class LocalBackend(StorageBackend):
    """Placeholder for storage on a local folder. Copies nothing yet."""

    def connect(self) -> bool:
        """Do nothing yet.

        Returns:
            Always True.
        """
        return True

    def disconnect(self) -> None:
        """Do nothing yet."""
        pass

    def upload_file(self, local_path: str, remote_path: str) -> None:
        """Do nothing yet. The file is not copied, and no error is raised.

        Args:
            local_path: File on this computer.
            remote_path: Destination in the storage.
        """
        # TODO: Implement local file copy
        pass

    def download_file(self, remote_path: str, local_path: str) -> None:
        """Do nothing yet. The file is not copied, and no error is raised.

        Args:
            remote_path: File in the storage.
            local_path: Destination on this computer.
        """
        # TODO: Implement local file copy
        pass

    def list_files(self, remote_path: str) -> list:
        """Do nothing yet.

        Args:
            remote_path: Folder to list.

        Returns:
            Always an empty list.
        """
        # TODO: Implement local directory listing
        return []
