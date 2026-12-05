"""The scan receiver's lifetime lock (docs/plans/2026-12-03-real-full-pipeline.md 3.1, ④a Task 1).

A receiver of the scan adapter's datagrams owns its socket name through ``<socket>.lock`` in the same folder: an
``flock`` taken before the bind and held for the receiver's life. The kernel drops it when the process dies however it
dies, so the next receiver judges a name left behind *inside* the lock, where no other lock-aware receiver can bind.
The lock file is never removed -- removing it would let one process lock the old inode and another a new file, both
holding "the" lock. A socket bound by a holder that knows no lock is still found by a connect probe and never taken
over.

The lock fd is close-on-exec, so an executed child never holds it. A ``fork()`` without ``exec`` shares the open file
description: the flock then lasts until both processes have closed it -- fork only to exec.

``claim`` gives a ``Receiver``; ``scan_feed.bind_socket`` gives the same receiver as a ``HeldSocket`` (a socket whose
``close()`` ends the receiver), so its callers stay as they were. A ``close()`` overridden on a socket is not called
by garbage collection: callers close it in ``finally``."""

from __future__ import annotations

import errno
import fcntl
import os
import socket
import stat
import sys
import time
from pathlib import Path


class ReceiverBusy(FileExistsError):
    """The name has a live receiver: ``holder`` is the lock's content (``{"pid", "cmd"}``) when it holds the lock,
    None for a socket bound by one that knows no lock."""

    def __init__(self, path, holder: dict | None, why: str = "held by a running receiver"):
        super().__init__(f"{path} is {why}" + ("" if holder is None else f" (pid {holder.get('pid')})"))
        self.path, self.holder, self.why = str(path), holder, why


def lock_path(path) -> Path:
    p = Path(path)
    return p.with_name(p.name + ".lock")


def _read_holder(fd: int) -> dict | None:
    try:
        raw = os.pread(fd, 256, 0).decode("utf-8", "replace").split()
    except OSError:
        return None
    if not raw:
        return None
    try:
        pid = int(raw[0])
    except ValueError:
        return None
    return {"pid": pid, "cmd": raw[1] if len(raw) > 1 else ""}


def _command() -> str:
    try:
        return Path("/proc/self/comm").read_text(encoding="utf-8").strip() or "?"
    except OSError:
        return Path(sys.argv[0] or "?").name


def _lstat_retried(path, tries: int = 3, gap_s: float = 0.05):
    for i in range(tries):
        try:
            return os.lstat(path)
        except FileNotFoundError:
            raise
        except OSError:
            if i == tries - 1:
                raise
            time.sleep(gap_s)
    raise AssertionError("unreachable")


class Receiver:
    """A bound, non-blocking receiving socket with its name and lock. ``close()`` removes the name only while it is
    still this receiver's inode, then closes the socket, then releases the lock -- each step tried even if the one
    before failed; the second call does nothing."""

    def __init__(self, path: Path, sock: socket.socket, lock_fd: int, ino):
        self.path, self.sock, self._lock_fd, self.ino = path, sock, lock_fd, ino
        self._closed = False

    @property
    def closed(self) -> bool:
        return self._closed

    def close(self) -> str | None:
        """None when the name is gone (removed here, or no longer this receiver's); otherwise why it was left."""
        if self._closed:
            return None
        self._closed = True
        left = None
        try:
            try:
                st = _lstat_retried(self.path)
            except FileNotFoundError:
                st = None
            if st is not None:
                if self.ino is None:
                    left = "inode_unknown"
                elif (st.st_dev, st.st_ino) == self.ino:
                    os.unlink(self.path)
        except OSError as err:
            left = f"{type(err).__name__}:{err}"
        finally:
            try:
                socket.socket.close(self.sock)  # never the HeldSocket override: that one calls back here
            finally:
                os.close(self._lock_fd)
        return left


class HeldSocket(socket.socket):
    """``scan_feed.bind_socket``'s socket: ``close()`` is its receiver's ``close()`` (once). A ``dup()`` of it is a
    plain copy without the receiver."""

    _receiver: Receiver | None = None

    def close(self):  # noqa: D401
        r = self._receiver
        if r is None:
            return socket.socket.close(self)
        r.close()
        return None


def _inode(path: Path):
    """(st_dev, st_ino) of the name itself, None when it cannot be read."""
    try:
        st = os.lstat(path)
    except OSError:
        return None
    return (st.st_dev, st.st_ino)


def claim(path, *, rcvbuf: int = 1 << 20, cls=socket.socket) -> Receiver:
    """The receiver at ``path``: the lock first (``ReceiverBusy`` when another holds it), then the name -- bound when
    free, a stale socket (connect refused) replaced, a live unlocked one refused (``ReceiverBusy``), anything that is not
    a socket refused (``FileExistsError``). Group-writable for the container's user, non-blocking. Whatever fails, what
    was taken (socket, name, lock) is given back before the error."""
    p = Path(path)
    fd = os.open(lock_path(p), os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as err:
            if err.errno not in (errno.EWOULDBLOCK, errno.EAGAIN):
                raise
            raise ReceiverBusy(p, _read_holder(fd)) from None
        if p.is_symlink() or (p.exists() and not stat.S_ISSOCK(p.stat().st_mode)):
            raise FileExistsError(f"{p} exists and is not a socket")  # never delete a file given by mistake
        if p.exists():
            seen = _inode(p)
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            try:
                probe.connect(str(p))
            except ConnectionRefusedError:
                # a socket nobody holds: a crash left it behind -- removed only if it is still the inode probed (a
                # lock-unaware receiver may have bound the name anew in between; Codex ④a impl round 1 P2). Best
                # effort: a replacement given the same inode number at once (tmpfs/ext4 reuse freed numbers) is not
                # told apart -- a lock-unaware receiver beside a locked one is unsupported (deploy/jetson/README.md)
                if seen is None or _inode(p) != seen:
                    raise ReceiverBusy(p, None, "the name changed while it was probed") from None
                p.unlink()
            except FileNotFoundError:
                pass
            else:
                raise ReceiverBusy(p, None, "held by a running receiver without the lock")
            finally:
                probe.close()
        os.ftruncate(fd, 0)
        os.pwrite(fd, f"{os.getpid()} {_command()}\n".encode(), 0)
        s = cls(socket.AF_UNIX, socket.SOCK_DGRAM)
        ino = None
        bound = False
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, int(rcvbuf))
            s.bind(str(p))
            bound = True
            st = _lstat_retried(p)
            ino = (st.st_dev, st.st_ino)
            os.chmod(p, 0o660)
            s.setblocking(False)
            r = Receiver(p, s, fd, ino)
            if isinstance(s, HeldSocket):
                s._receiver = r  # noqa: SLF001
            return r
        except BaseException:
            # the name first, by the inode bound, while the socket still holds it; then the socket (Codex ④a impl
            # round 1 P2). An inode never read cannot tell this name from a replacement: nothing is removed, and the
            # next claim judges what is there (a stale socket replaced, anything else refused; round 2 P2)
            try:
                if bound and ino is not None and _inode(p) == ino:
                    os.unlink(p)
            except OSError:
                pass
            finally:
                if isinstance(s, HeldSocket):
                    s._receiver = None  # noqa: SLF001
                socket.socket.close(s)
            raise
    except BaseException:
        os.close(fd)
        raise


def holder(path) -> dict | None:
    """Who holds the receiver at ``path`` (display only): the lock tried without waiting and released at once; None
    when free or never claimed. A claim racing this look may be refused once as busy."""
    try:
        fd = os.open(lock_path(path), os.O_RDONLY | os.O_CLOEXEC)
    except FileNotFoundError:
        return None
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except OSError as err:
            if err.errno not in (errno.EWOULDBLOCK, errno.EAGAIN):
                raise
            return _read_holder(fd) or {"pid": None, "cmd": ""}
        fcntl.flock(fd, fcntl.LOCK_UN)
        return None
    finally:
        os.close(fd)


__all__ = ["HeldSocket", "Receiver", "ReceiverBusy", "claim", "holder", "lock_path"]
