"""The scan receiver's lifetime lock (docs/plans/2026-12-03-real-full-pipeline.md 3.1, ④a Task 1): a never-removed
``<socket>.lock`` flock taken before the bind and held for the receiver's life, stale names judged inside the lock
(with a connect probe for a holder that knows no lock), and a close that removes only its own inode."""

import os
import signal
import socket
import subprocess
import sys
from pathlib import Path

import pytest

from forklift_core.sensors import scan_feed as sf
from forklift_core.sensors import scan_receiver as sr

SRC = str(Path(__file__).resolve().parents[3] / "src")


def _fds() -> int:
    return len(os.listdir("/proc/self/fd"))


def _child_env():
    env = dict(os.environ)
    env["PYTHONPATH"] = SRC + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    return env


def test_a_held_receiver_refuses_a_second_claim_and_keeps_its_name(tmp_path):
    path = tmp_path / "scan.sock"
    a = sr.claim(path)
    try:
        with pytest.raises(sr.ReceiverBusy) as busy:
            sr.claim(path)
        assert isinstance(busy.value, FileExistsError)  # callers that catch the old error keep working
        assert busy.value.holder["pid"] == os.getpid()
        assert path.exists()
        assert sr.holder(path)["pid"] == os.getpid()
    finally:
        assert a.close() is None
    assert not path.exists()
    assert (tmp_path / "scan.sock.lock").exists()  # never removed: removing it would let two holders lock
    assert sr.holder(path) is None


def test_a_receiver_killed_holding_its_lock_leaves_a_stale_name_the_next_claim_replaces(tmp_path):
    path = tmp_path / "scan.sock"
    code = ("import os, signal, sys\n"
            "from forklift_core.sensors import scan_receiver as sr\n"
            "sr.claim(sys.argv[1])\n"
            "os.kill(os.getpid(), signal.SIGKILL)\n")
    done = subprocess.run([sys.executable, "-c", code, str(path)], env=_child_env(), check=False)
    assert done.returncode == -signal.SIGKILL
    assert path.exists()  # the name the killed receiver left
    b = sr.claim(path)
    try:
        assert path.exists()
    finally:
        b.close()


def test_a_live_socket_bound_without_the_lock_is_never_taken_over(tmp_path):
    path = tmp_path / "scan.sock"
    old = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    old.bind(str(path))
    try:
        with pytest.raises(sr.ReceiverBusy):
            sr.claim(path)
        assert path.exists()
        assert sr.holder(path) is None  # the lock was released again
    finally:
        old.close()


def test_a_regular_file_or_a_symlink_is_refused_and_kept(tmp_path):
    f = tmp_path / "notes.txt"
    f.write_text("keep me")
    link = tmp_path / "link.sock"
    link.symlink_to(f)
    for p in (f, link):
        before = _fds()
        with pytest.raises(FileExistsError) as err:
            sr.claim(p)
        assert not isinstance(err.value, sr.ReceiverBusy)
        assert _fds() == before
    assert f.read_text() == "keep me" and link.is_symlink()


def test_an_ending_receiver_never_removes_a_newer_receivers_name(tmp_path):
    path = tmp_path / "scan.sock"
    a = sr.claim(path)
    with pytest.raises(sr.ReceiverBusy):
        sr.claim(path)
    a.close()
    b = sr.claim(path)  # after A has ended
    try:
        assert a.close() is None  # the second close does nothing
        assert path.exists()
    finally:
        b.close()


def test_close_removes_only_its_own_inode(tmp_path):
    path = tmp_path / "scan.sock"
    a = sr.claim(path)
    os.unlink(path)
    other = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    other.bind(str(path))  # someone else's name at the same path
    try:
        a.close()
        assert path.exists()
    finally:
        other.close()
        os.unlink(path)


def test_close_reports_a_name_it_could_not_remove_and_still_releases(tmp_path, monkeypatch):
    path = tmp_path / "scan.sock"
    a = sr.claim(path)
    real_unlink = os.unlink

    def refused(p, *aa, **kw):
        if str(p) == str(path):
            raise PermissionError("refused")
        return real_unlink(p, *aa, **kw)

    monkeypatch.setattr(sr.os, "unlink", refused)
    left = a.close()
    monkeypatch.setattr(sr.os, "unlink", real_unlink)
    assert left.startswith("PermissionError")
    assert sr.holder(path) is None  # the socket and the lock were still released
    assert a.sock.fileno() == -1


def test_the_receiving_socket_is_non_blocking_and_keeps_its_buffer(tmp_path):
    path = tmp_path / "scan.sock"
    a = sr.claim(path, rcvbuf=1 << 18)
    try:
        with pytest.raises(BlockingIOError):
            a.sock.recv(16)
        assert a.sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF) >= 1 << 18
        assert (os.stat(path).st_mode & 0o777) == 0o660
    finally:
        a.close()


def test_a_duplicate_closed_first_leaves_the_original_receiving(tmp_path):
    path = tmp_path / "scan.sock"
    a = sr.claim(path)
    try:
        d = a.sock.dup()
        with pytest.raises(BlockingIOError):
            d.recv(16)  # the copy is non-blocking too
        d.close()
        tx = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        tx.sendto(b"x", str(path))
        tx.close()
        assert a.sock.recv(16) == b"x"
    finally:
        a.close()


@pytest.mark.parametrize("stage", ["make", "setsockopt", "bind", "chmod", "receiver"])
def test_a_failure_at_any_stage_gives_back_the_socket_name_and_lock(tmp_path, monkeypatch, stage):
    path = tmp_path / "scan.sock"

    class Failing(socket.socket):
        def __init__(self, *a, **kw):
            if stage == "make":
                raise OSError("make")
            super().__init__(*a, **kw)

        def setsockopt(self, *a):
            if stage == "setsockopt":
                raise OSError("setsockopt")
            return super().setsockopt(*a)

        def bind(self, addr):
            if stage == "bind":
                raise OSError("bind")
            return super().bind(addr)

    if stage == "chmod":
        def chmod(*a, **kw):
            raise PermissionError("chmod")

        monkeypatch.setattr(sr.os, "chmod", chmod)
    if stage == "receiver":  # Codex ④a impl round 1 P2: the Receiver itself inside the give-back
        def no_receiver(*a, **kw):
            raise MemoryError("receiver")

        monkeypatch.setattr(sr, "Receiver", no_receiver)
    before = _fds()
    with pytest.raises((OSError, MemoryError)):
        sr.claim(path, cls=Failing)
    monkeypatch.undo()
    assert _fds() == before
    assert not path.exists()
    assert sr.holder(path) is None
    sr.claim(path).close()


def test_a_failure_after_the_bind_removes_only_the_name_it_bound(tmp_path, monkeypatch):
    """Codex ④a impl round 1 P2: the give-back removes the name by the inode bound, before closing -- a name another
    (lock-unaware) process put there meanwhile is kept."""
    path = tmp_path / "scan.sock"
    other = tmp_path / "other"

    def chmod(p, *a, **kw):
        os.replace(other, p)  # someone else's file took the name
        raise PermissionError("chmod")

    other.write_text("theirs")
    monkeypatch.setattr(sr.os, "chmod", chmod)
    with pytest.raises(PermissionError):
        sr.claim(path)
    monkeypatch.undo()
    assert path.read_text() == "theirs" and sr.holder(path) is None


def test_a_stale_name_replaced_while_probed_is_not_removed(tmp_path, monkeypatch):
    """Codex ④a impl round 1 P2: the stale name is removed only when it is still the inode probed; a name that changed
    in between (a lock-unaware receiver bound anew) is refused as busy and kept."""
    path = tmp_path / "scan.sock"
    dead = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    dead.bind(str(path))
    dead.close()
    live = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    real_connect = socket.socket.connect

    def connect(self, addr):
        if self is not live:
            try:
                real_connect(self, addr)
            except ConnectionRefusedError:
                # the old inode kept allocated (a hard link): the replacement gets a new inode number -- a number
                # reused at once (tmpfs/ext4 do) cannot be told from the name probed (claim's docstring)
                os.link(addr, str(tmp_path / "old_inode"))
                os.unlink(addr)
                live.bind(addr)  # a new receiver came between the refusal and the removal
                raise
        return real_connect(self, addr)

    monkeypatch.setattr(socket.socket, "connect", connect)
    try:
        with pytest.raises(sr.ReceiverBusy):
            sr.claim(path)
        monkeypatch.undo()
        probe = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            probe.connect(str(path))  # still the live one
        finally:
            probe.close()
        assert sr.holder(path) is None
    finally:
        live.close()


def test_the_lock_is_not_inherited_by_an_executed_child(tmp_path):
    path = tmp_path / "scan.sock"
    a = sr.claim(path)
    child = subprocess.Popen(["sleep", "30"], close_fds=False)
    try:
        a.close()
        b = sr.claim(path)  # the child still runs: it must not hold the lock or the socket
        b.close()
    finally:
        child.kill()
        child.wait()


def test_bind_socket_returns_a_held_socket_whose_close_ends_the_receiver(tmp_path):
    path = tmp_path / "scan.sock"
    s = sf.bind_socket(path)
    assert isinstance(s, socket.socket) and isinstance(s, sr.HeldSocket)
    with pytest.raises(BlockingIOError):
        s.recv(16)
    with pytest.raises(FileExistsError):
        sf.bind_socket(path)
    s.close()
    assert not path.exists() and sr.holder(path) is None
    s.close()  # the second close does nothing
    n = sf.bind_socket(path)
    try:
        s.close()
        assert path.exists()  # the old socket's close never touches the newer name
    finally:
        n.close()


def test_a_held_socket_closed_by_a_with_block(tmp_path):
    path = tmp_path / "scan.sock"
    with sf.bind_socket(path):
        assert path.exists()
    assert not path.exists() and sr.holder(path) is None


def test_a_transient_inode_read_after_the_bind_is_retried(tmp_path, monkeypatch):
    """Codex U3e-1 implementation round 5 P2 (moved from the operating run's binder): the first lstat after the bind
    failing (ESTALE) is retried while the socket is held, and the name is still this receiver's at the close."""
    import errno

    path = tmp_path / "scan.sock"
    real_lstat, calls = os.lstat, []

    def flaky(p, *a, **k):
        if str(p) == str(path) and not calls:
            calls.append(p)
            raise OSError(errno.ESTALE, "Stale file handle")
        return real_lstat(p, *a, **k)

    monkeypatch.setattr(sr.os, "lstat", flaky)
    a = sr.claim(path)
    assert calls and a.ino is not None
    assert a.close() is None and not path.exists()


def test_a_bound_name_whose_inode_cannot_be_read_is_left_to_the_next_claim(tmp_path, monkeypatch):
    """Codex ④a impl round 2 P2: without the inode the give-back cannot tell its name from a replacement, so it removes
    nothing; the next claim judges what is there (a stale socket is replaced, anything else refused)."""
    import errno as errno_

    path = tmp_path / "scan.sock"
    other = tmp_path / "other"
    other.write_text("theirs")
    real_lstat = os.lstat

    def lstat(p, *a, **kw):
        if str(p) == str(path):
            if other.exists():
                os.replace(other, p)  # replaced right after the bind
            raise OSError(errno_.ESTALE, "stale")
        return real_lstat(p, *a, **kw)

    monkeypatch.setattr(sr.os, "lstat", lstat)
    with pytest.raises(OSError):
        sr.claim(path)
    monkeypatch.undo()
    assert path.read_text() == "theirs" and sr.holder(path) is None
