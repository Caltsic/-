"""Cross-process exclusive lock to prevent concurrent agent camera collisions."""

from __future__ import annotations

import errno
try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX host (unit test import only)
    fcntl = None  # type: ignore[assignment]
import os
import time
from pathlib import Path

from .exceptions import DeviceBusyError

DEFAULT_LOCK_PATHS = (
    Path("/run/lock/tspi-imx415.lock"),
    Path("/tmp/tspi-imx415.lock"),
)


def resolve_lock_path(custom_path: str | Path | None = None) -> Path:
    if custom_path is not None:
        return Path(custom_path)
    for candidate in DEFAULT_LOCK_PATHS:
        parent = candidate.parent
        if parent.exists() and os.access(parent, os.W_OK):
            return candidate
    return Path("/tmp/tspi-imx415.lock")


class CameraLock:
    """Context manager acquiring an advisory flock with timeout."""

    def __init__(self, timeout_sec: float = 15.0, path: str | Path | None = None) -> None:
        self.timeout_sec = max(0.0, float(timeout_sec))
        self.path = resolve_lock_path(path)
        self._fd: int | None = None

    def acquire(self) -> None:
        if self._fd is not None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        # Ensure lock file is writable by both root and lckfb users
        old_umask = os.umask(0)
        try:
            fd = os.open(str(self.path), os.O_CREAT | os.O_RDWR, 0o666)
        finally:
            os.umask(old_umask)

        deadline = time.monotonic() + self.timeout_sec
        while True:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self._fd = fd
                try:
                    os.ftruncate(fd, 0)
                    os.lseek(fd, 0, os.SEEK_SET)
                    os.write(fd, f"{os.getpid()}\n".encode("ascii"))
                except OSError:
                    pass
                return
            except OSError as exc:
                if exc.errno not in (errno.EACCES, errno.EAGAIN):
                    os.close(fd)
                    raise
                if time.monotonic() >= deadline:
                    holder = ""
                    try:
                        os.lseek(fd, 0, os.SEEK_SET)
                        holder = os.read(fd, 32).decode("ascii", errors="ignore").strip()
                    except OSError:
                        pass
                    os.close(fd)
                    raise DeviceBusyError(
                        f"Camera lock {self.path} busy after {self.timeout_sec:.1f}s"
                        + (f" (held by pid {holder})" if holder else "")
                    ) from exc
                time.sleep(0.05)

    def release(self) -> None:
        if self._fd is None:
            return
        fd = self._fd
        self._fd = None
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        finally:
            os.close(fd)

    def __enter__(self) -> "CameraLock":
        self.acquire()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.release()
