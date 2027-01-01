"""Remote storage for experiment files. Not finished."""

import logging
from typing import Any, Dict, Optional

from .backends import LocalBackend, S3Backend, SFTPBackend, StorageBackend

logger = logging.getLogger(__name__)


class RemoteStorage:
    """Sends files to a storage backend.

    Warning:
        The backends are placeholders. `upload_file()` and `download_file()` return
        True without copying anything. Do not use this to back up data.

    Attributes:
        config: The settings.
        storage_type: `"s3"`, `"sftp"` or `"local"`.
        enabled: Whether storage is switched on.
        is_connected: Whether `connect()` succeeded with storage switched on.
        backend: The backend, or None if storage is off or the type is unknown.
    """

    def __init__(self, config: Dict[str, Any]):
        """Choose the backend without connecting.

        Args:
            config: Settings. `type` defaults to `"local"` and `enabled` to False.
        """
        self.config = config
        self.storage_type = config.get("type", "local")
        self.enabled = config.get("enabled", False)
        self.is_connected = False
        self.backend = None

        if self.enabled:
            self.backend = self._get_backend()

        logger.info(f"Remote storage initialized (type: {self.storage_type})")

    def connect(self) -> bool:
        """Connect to the backend.

        Returns:
            True if it worked, or if storage is switched off.
        """
        if not self.enabled:
            logger.info("Remote storage disabled")
            return True

        try:
            if self.backend:
                self.is_connected = self.backend.connect()
            logger.info(f"Connected to {self.storage_type} storage")
            return self.is_connected
        except Exception as e:
            logger.error(f"Failed to connect to remote storage: {e}")
            return False

    def disconnect(self) -> None:
        """Disconnect from the backend."""
        if self.backend and self.is_connected:
            self.backend.disconnect()
            self.is_connected = False
            logger.info("Disconnected from remote storage")

    def upload_file(self, local_path: str, remote_path: str) -> bool:
        """Ask the backend to upload a file. Never raises.

        Warning:
            No backend copies anything yet, even when this returns True.

        Args:
            local_path: File on this computer.
            remote_path: Destination in the storage.

        Returns:
            False if storage is off, not connected, or reported an error.
        """
        if not self.enabled or not self.is_connected:
            logger.warning("Remote storage not available")
            return False

        try:
            if self.backend:
                self.backend.upload_file(local_path, remote_path)
            logger.info(f"Uploaded {local_path} to {remote_path}")
            return True
        except Exception as e:
            logger.error(f"Failed to upload file: {e}")
            return False

    def download_file(self, remote_path: str, local_path: str) -> bool:
        """Ask the backend to download a file. Never raises.

        Warning:
            No backend copies anything yet, even when this returns True.

        Args:
            remote_path: File in the storage.
            local_path: Destination on this computer.

        Returns:
            False if storage is off, not connected, or reported an error.
        """
        if not self.enabled or not self.is_connected:
            logger.warning("Remote storage not available")
            return False

        try:
            if self.backend:
                self.backend.download_file(remote_path, local_path)
            logger.info(f"Downloaded {remote_path} to {local_path}")
            return True
        except Exception as e:
            logger.error(f"Failed to download file: {e}")
            return False

    def list_files(self, remote_path: str = "") -> Optional[list]:
        """List the files in the storage. Always empty for now.

        Args:
            remote_path: Folder to list.

        Returns:
            The files, or None if storage is off, not connected, or reported an error.
        """
        if not self.enabled or not self.is_connected:
            return None

        try:
            if self.backend:
                return self.backend.list_files(remote_path)
            return []
        except Exception as e:
            logger.error(f"Failed to list files: {e}")
            return None

    def _get_backend(self) -> Optional["StorageBackend"]:
        """Create the backend for the configured type.

        Returns:
            The backend, or None if the type is unknown.
        """
        storage_type = self.storage_type.lower()

        if storage_type == "s3":
            return S3Backend(self.config)
        elif storage_type == "sftp":
            return SFTPBackend(self.config)
        elif storage_type == "local":
            return LocalBackend(self.config)
        else:
            logger.warning(f"Unsupported storage type: {storage_type}")
            return None
