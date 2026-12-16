"""Who may use the Pixhawk's USB port right now.

Only one program can talk to /dev/ttyACM0 at a time. The mission panel (8080:
RUN, THRUST TEST, MAVLink TCP forwarding) and the joystick panel (8090) are
separate processes, so they agree through an flock on one small file. The lock
is held for as long as the port is in use and the file says by whom. The kernel
drops the lock by itself if the holder crashes, so it can never get stuck.
"""
from __future__ import annotations

import fcntl
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DEFAULT_PATH = os.path.join(ROOT, ".panel_run", "pixhawk.lock")


class PortBusy(RuntimeError):
    pass


class PortLock:
    def __init__(self, path: str = DEFAULT_PATH):
        self.path = path
        self._fd: int | None = None

    @property
    def held(self) -> bool:
        return self._fd is not None

    def acquire(self, owner: str) -> None:
        """Take the lock (non-blocking). Raises PortBusy naming the holder."""
        if self._fd is not None:
            return
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(fd)
            raise PortBusy(f"the Pixhawk port is in use by {self.holder() or 'another program'}")
        os.ftruncate(fd, 0)
        os.write(fd, owner.encode())
        self._fd = fd

    def release(self) -> None:
        fd, self._fd = self._fd, None
        if fd is not None:
            try:
                os.ftruncate(fd, 0)
            finally:
                os.close(fd)              # closing drops the flock

    def holder(self) -> str | None:
        """Who holds it, or None when it is free (or held by us)."""
        if self._fd is not None:
            return None
        try:
            fd = os.open(self.path, os.O_RDONLY)
        except OSError:
            return None
        try:
            try:
                fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except OSError:
                return (os.read(fd, 200).decode(errors="replace").strip() or "another program")
            fcntl.flock(fd, fcntl.LOCK_UN)
            return None
        finally:
            os.close(fd)
