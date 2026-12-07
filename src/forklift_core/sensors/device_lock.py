"""The per-serial D435i lock every entry point takes before it writes an option or starts a stream
(docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1).

One path, whatever the environment says: ``/run/user/<uid>/forklift-locks/forklift-d435i-<serial>.lock``, held with
``flock(LOCK_EX | LOCK_NB)`` and the holder's PID written in it. ``$XDG_RUNTIME_DIR`` is not read, so two processes
of one user given different values still meet on one file. The host's first entry point makes ``forklift-locks/``
and a ``.host`` marker (machine id and boot id), published whole (written aside and linked) and checked against
this host whoever wrote it. Inside a container the directory must be the host's, bound at the
same path by the launcher, which also passes ``FORKLIFT_HOST_ID``: a container whose directory is missing, unmarked or
marked by another host is refused (``camera_lock_dir_unbound``) rather than locking a file nobody else sees. The
marker checks the bind; sharing the file is the bind's job.
"""

from __future__ import annotations

import errno
import fcntl
import os
import re
import tempfile
from pathlib import Path

RUN_USER_ROOT = "/run/user"
LOCK_DIR = "forklift-locks"
_SERIAL = re.compile(r"[A-Za-z0-9_-]+")


class CameraLockRefused(RuntimeError):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


class CameraBusy(CameraLockRefused):
    def __init__(self, serial: str, holder_pid: int | None):
        super().__init__("camera_busy", f"D435i {serial} held by pid {holder_pid}")
        self.serial, self.holder_pid = serial, holder_pid


def in_container() -> bool:
    return os.path.exists("/.dockerenv") or os.path.exists("/run/.containerenv")


def host_id() -> str:
    """This machine's id and boot id (``/etc/machine-id``, ``/proc/sys/kernel/random/boot_id``)."""
    parts = []
    for path in ("/etc/machine-id", "/proc/sys/kernel/random/boot_id"):
        try:
            parts.append(Path(path).read_text(encoding="utf-8").strip())
        except OSError:
            parts.append("unknown")
    return "/".join(parts)


def _lock_dir() -> Path:
    return Path(RUN_USER_ROOT) / str(os.getuid()) / LOCK_DIR


def d435i_lock_path(serial: str) -> Path:
    if not isinstance(serial, str) or not _SERIAL.fullmatch(serial):
        raise CameraLockRefused("camera_serial_invalid", repr(serial))
    return _lock_dir() / f"forklift-d435i-{serial}.lock"


def _checked_dir() -> Path:
    d = _lock_dir()
    if not d.parent.is_dir():
        raise CameraLockRefused("camera_lock_dir_unavailable", str(d.parent))
    marker = d / ".host"
    if in_container():
        want = os.environ.get("FORKLIFT_HOST_ID")
        try:
            have = marker.read_text(encoding="utf-8").strip()
        except OSError:
            have = None
        if not want or have is None or have != want:
            raise CameraLockRefused("camera_lock_dir_unbound",
                                    f"{d}: marker {have!r}, FORKLIFT_HOST_ID {want!r} (bind the host's directory)")
        return d
    mine = host_id()
    try:
        d.mkdir(mode=0o700, exist_ok=True)
    except OSError as exc:
        raise CameraLockRefused("camera_lock_dir_unavailable", f"{d}: {exc}") from exc
    if not marker.exists():
        _publish_marker(d, marker, mine)
    try:
        have = marker.read_text(encoding="utf-8").strip()
    except OSError as exc:
        raise CameraLockRefused("camera_lock_dir_unavailable", f"{marker}: {exc}") from exc
    if have != mine:
        raise CameraLockRefused("camera_lock_dir_unbound", f"{marker} says {have!r}, this host is {mine!r}")
    return d


def _publish_marker(d: Path, marker: Path, mine: str) -> None:
    """Write the marker aside and link it into place: it appears whole or not at all, and one another writer
    published first stays (the caller checks it against this host)."""
    try:
        fd, tmp = tempfile.mkstemp(prefix=".host.", dir=d)
    except OSError as exc:
        raise CameraLockRefused("camera_lock_dir_unavailable", f"{d}: {exc}") from exc
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(mine)
        try:
            os.link(tmp, marker)
        except FileExistsError:
            pass
        except OSError as exc:
            raise CameraLockRefused("camera_lock_dir_unavailable", f"{marker}: {exc}") from exc
    finally:
        os.unlink(tmp)


class DeviceLock:
    """``acquire()`` takes the lock or raises (``CameraBusy`` with the holder's PID, ``CameraLockRefused``);
    ``release()`` drops it (a second call does nothing). A process that dies releases it with its file."""

    def __init__(self, serial: str):
        self.serial = serial
        self._f = None

    @property
    def held(self) -> bool:
        return self._f is not None

    def acquire(self) -> DeviceLock:
        if self._f is not None:
            return self
        path = d435i_lock_path(self.serial)
        _checked_dir()
        # a raw descriptor, not a file object: a source dropped without a clean stop keeps the device locked until
        # the process ends (the kernel releases it), never by a garbage collector closing a file
        try:
            fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
        except OSError as exc:
            raise CameraLockRefused("camera_lock_dir_unavailable", f"{path}: {exc}") from exc
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            if exc.errno not in (errno.EWOULDBLOCK, errno.EAGAIN, errno.EACCES):
                os.close(fd)
                raise CameraLockRefused("camera_lock_dir_unavailable", f"{path}: {exc}") from exc
            text = os.pread(fd, 32, 0).decode("ascii", "replace").strip()
            os.close(fd)
            raise CameraBusy(self.serial, int(text) if text.isdigit() else None) from None
        try:
            os.ftruncate(fd, 0)
            os.pwrite(fd, str(os.getpid()).encode("ascii"), 0)
        except OSError as exc:
            # held but the holder's pid not written (a full disk): let go, or a process that goes on without the
            # camera (the teleop console) would keep the device from the next run (Codex camera b r1 P2)
            try:
                fcntl.flock(fd, fcntl.LOCK_UN)
            finally:
                os.close(fd)
            raise CameraLockRefused("camera_lock_dir_unavailable", f"{path}: {exc}") from exc
        self._f = fd
        return self

    def release(self) -> None:
        f, self._f = self._f, None
        if f is None:
            return
        try:
            fcntl.flock(f, fcntl.LOCK_UN)
        finally:
            os.close(f)


__all__ = ["CameraBusy", "CameraLockRefused", "DeviceLock", "d435i_lock_path", "host_id", "in_container"]
