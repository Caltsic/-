"""Cross-process exclusive lock to prevent concurrent agent camera collisions.

Safe under Linux `fs.protected_regular = 2` (sticky `/run/lock` and `/tmp`) and
thread-safe (never mutates process-wide `os.umask`).
"""

from __future__ import annotations

import errno
try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX host (unit test import only)
    fcntl = None  # type: ignore[assignment]
import os
import stat
import time
from pathlib import Path

from .config import DEFAULT_RUNTIME_DIR
from .exceptions import DeviceBusyError

DEFAULT_LOCK_PATHS = (
    DEFAULT_RUNTIME_DIR / "imx415.lock",
    Path("/run/lock/tspi-imx415.lock"),
    Path("/tmp/tspi-imx415.lock"),
)


def resolve_lock_path(custom_path: str | Path | None = None) -> Path:
    """Select the canonical lock file path.

    Prefers the dedicated non-sticky group-owned `/run/tspi-cam/imx415.lock`
    directory (provisioned via tmpfiles.d / install_on_board.sh as root:video 2775),
    falling back to `/run/lock/tspi-imx415.lock` or `/tmp/tspi-imx415.lock`.
    """
    if custom_path is not None:
        return Path(custom_path)
    # If an existing lock file is already present in a preferred location and accessible,
    # prefer it consistently across users to avoid split-brain locks.
    for candidate in DEFAULT_LOCK_PATHS:
        if candidate.exists() and os.access(candidate, os.R_OK | os.W_OK):
            return candidate
    for candidate in DEFAULT_LOCK_PATHS:
        parent = candidate.parent
        if parent.exists() and os.access(parent, os.W_OK | os.X_OK):
            return candidate
    return Path("/tmp/tspi-imx415.lock")


def _open_lock_file_sticky_safe(path: Path) -> int:
    """Open or create a regular lock file without triggering Linux `fs.protected_regular=2` EACCES.

    Under Linux `may_create_in_sticky()` (`fs.protected_regular=2`), passing `O_CREAT` when
    opening an existing file owned by a different UID in a world-writable sticky directory
    (`/tmp`, `/run/lock`) fails with EACCES even for root. Opening without `O_CREAT` first
    and falling back to `O_CREAT | O_EXCL` on `FileNotFoundError` avoids that kernel denial
    completely while never mutating process-wide `os.umask`.
    """
    no_follow = getattr(os, "O_NOFOLLOW", 0)
    nonblock = getattr(os, "O_NONBLOCK", 0)
    last_exc: OSError | None = None
    for _ in range(8):
        try:
            fd = os.open(str(path), os.O_RDWR | no_follow | nonblock)
            st = os.fstat(fd)
            if not stat.S_ISREG(st.st_mode):
                os.close(fd)
                raise OSError(errno.EINVAL, f"Lock path {path} is not a regular file")
            return fd
        except FileNotFoundError:
            try:
                fd = os.open(str(path), os.O_CREAT | os.O_EXCL | os.O_RDWR | no_follow, 0o666)
                try:
                    os.fchmod(fd, 0o666)
                except OSError:
                    pass
                return fd
            except FileExistsError as exc:
                last_exc = exc
                continue
    raise OSError(errno.EAGAIN, f"Unable to open or create lock file {path}: {last_exc}")


def _describe_lock_holder(pid_str: str) -> str:
    """Resolve lock holder PID to a human/agent-actionable process description."""
    raw = pid_str.strip()
    if not raw:
        return ""
    if not (raw.isascii() and raw.isdigit()):
        return f"pid {raw}"
    proc_dir = Path("/proc") / raw
    name = ""
    try:
        cmdline = (proc_dir / "cmdline").read_bytes().split(b"\x00")
        args = [a.decode("utf-8", errors="ignore") for a in cmdline if a]
        if args:
            prog = Path(args[0]).name
            if prog.startswith("python") and len(args) >= 2:
                idx = 1
                while idx < len(args) and args[idx].startswith("-"):
                    flag = args[idx]
                    if flag == "-m" and idx + 1 < len(args):
                        name = args[idx + 1]
                        break
                    if flag in ("-c", "--"):
                        name = prog
                        break
                    if flag in ("-W", "-X") and idx + 1 < len(args):
                        idx += 2
                        continue
                    idx += 1
                if not name:
                    name = Path(args[idx]).name if idx < len(args) else prog
            else:
                name = prog
    except OSError:
        pass
    if not name:
        try:
            name = (proc_dir / "comm").read_text(encoding="utf-8", errors="ignore").strip()
        except OSError:
            pass
    if name:
        return f"pid {raw} ({name})"
    return f"pid {raw}"


class CameraLock:
    """Context manager acquiring an advisory flock with timeout."""

    def __init__(self, timeout_sec: float = 15.0, path: str | Path | None = None) -> None:
        self.timeout_sec = max(0.0, float(timeout_sec))
        self.path = resolve_lock_path(path)
        self._fd: int | None = None

    def acquire(self) -> None:
        if self._fd is not None:
            return
        if fcntl is None:
            raise DeviceBusyError("CameraLock requires POSIX fcntl.flock.")

        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd = _open_lock_file_sticky_safe(self.path)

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
                    holder_desc = _describe_lock_holder(holder)
                    hint = ""
                    if holder_desc:
                        hint = f" (held by {holder_desc}; close live preview or retry)"
                    raise DeviceBusyError(
                        f"Camera lock {self.path} busy after {self.timeout_sec:.1f}s{hint}"
                    ) from exc
                time.sleep(0.05)

    def release(self) -> None:
        if self._fd is None:
            return
        fd = self._fd
        self._fd = None
        try:
            if fcntl is not None:
                fcntl.flock(fd, fcntl.LOCK_UN)
        finally:
            os.close(fd)

    def __enter__(self) -> "CameraLock":
        self.acquire()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.release()
