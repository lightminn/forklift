"""P4b-1a (docs/design/2026-12-04-p4b-executor-wiring.md §1-1, 1-2, 1-3 last item, 1-5, 1-6): the real link transport's
explicit claim of the durable recovery record right after the executor lock, the read-only ``ownership`` it publishes
only after the opening finished, the one release path ``discard_fd`` (release before close, twice, then the terminal
``abandoned``), the three-way continuation result and the boot change as a stop reason -- all inert without a claim."""

import os
import sys
import threading
import tty
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import recovery_record as rec
from forklift_core.mcu_link.messages import Drive, encode
from forklift_core.plant.mcu_host import Outgoing

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import real_loop_transport as rlt  # noqa: E402


def pair():
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    os.set_blocking(slave, False)
    return master, slave


def paths(tmp_path):
    return rec.RecordPaths(record=tmp_path / "recovery.json", lock=tmp_path / "state.lock")


def opened(tmp_path, *, claim="run-1", product_reader=None, order=None):
    m, s = pair()
    name = os.ttyname(s)
    order = [] if order is None else order

    record = tmp_path / "recovery.json"

    def opener(path, before_config=None, before_close=None):
        order.append("open")
        before_config(s)
        order.append(("configured", "claimed" if record.exists() else "no record"))
        return s

    t = rlt.RealTtyTransport.open(name, opener=opener, lock=lambda fd: order.append("lock"),
                                  product_reader=product_reader or (lambda fd: "p"), serial_reader=lambda fd: "s",
                                  allow_pty=True, claim=claim, recovery_paths=paths(tmp_path))
    return m, s, t


def closed(fd):
    try:
        os.fstat(fd)
    except OSError:
        return True
    return False


def test_without_a_claim_there_is_no_ownership_and_no_record(tmp_path):
    m, s, t = opened(tmp_path, claim=None)
    assert t.ownership is None
    assert not (tmp_path / "recovery.json").exists()
    os.close(m)
    os.close(s)


def test_a_claim_is_taken_right_after_the_lock_before_anything_is_configured(tmp_path):
    order = []
    m, s, t = opened(tmp_path, order=order)
    assert order == ["open", "lock", ("configured", "claimed")]
    assert isinstance(t.ownership, rec.Ownership) and t.ownership.run_id == "run-1"
    assert rec.read_record(paths(tmp_path)).generation == "run-1"
    os.close(m)
    os.close(s)


def test_a_failure_after_the_claim_releases_the_claim_before_closing_the_fd(tmp_path, monkeypatch):
    m, s = pair()
    name = os.ttyname(s)
    order = []
    real_release, real_close = rec.Ownership.release, os.close
    monkeypatch.setattr(rec.Ownership, "release", lambda self, timeout_s=1.0: (order.append("release"),
                                                                             real_release(self, timeout_s))[1])
    monkeypatch.setattr(rlt.os, "close", lambda fd: (fd == s and order.append(("close", fd)), real_close(fd))[1])

    def opener(path, before_config=None, before_close=None):
        before_config(s)
        return s

    def boom(fd):
        raise RuntimeError("no sysfs")

    with pytest.raises(RuntimeError):
        rlt.RealTtyTransport.open(name, opener=opener, lock=lambda fd: None, product_reader=boom,
                                  serial_reader=lambda fd: "s", allow_pty=True, claim="run-1",
                                  recovery_paths=paths(tmp_path))
    assert order == ["release", ("close", s)]  # the claim released before its fd closed
    assert closed(s)
    real_close(m)


def test_discard_without_ownership_closes_at_once(tmp_path):
    m, s, t = opened(tmp_path, claim=None)
    assert t.discard_fd("run_end") is True
    assert closed(s) and t.abandoned is False
    assert t.discard_fd("run_end") is True  # the second call does nothing
    os.close(m)


def test_discard_releases_the_claim_then_closes(tmp_path):
    m, s, t = opened(tmp_path)
    own = t.ownership
    assert t.discard_fd("run_end") is True
    assert closed(s) and own.still_current() is False
    os.close(m)


def test_a_release_that_times_out_twice_leaves_the_fd_open_and_ends_in_abandoned(tmp_path):
    m, s, t = opened(tmp_path)
    holding, done = threading.Event(), threading.Event()

    def hold():
        with rec.state_lock(paths(tmp_path), 1.0):
            holding.set()
            done.wait(10)

    th = threading.Thread(target=hold)
    th.start()
    holding.wait(5)
    try:
        assert t.discard_fd("run_end", timeout_s=0.05) is False
        assert t.abandoned is True and not closed(s)  # never closed while a guard may still write through it
        assert t.discard_fd("run_end", timeout_s=0.05) is False  # terminal: nothing is retried
        drive = Outgoing("DRIVE", 3, encode(Drive(0.0, 0.0, 0.0, 0.0, 100, True, 1, 7, 1000), 3), None, 0)
        t._poison_at = None
        assert t._write_first(drive, None) == "eagain"  # nothing more is written through an abandoned transport
    finally:
        done.set()
        th.join()
    os.close(s)
    os.close(m)


def test_a_continuation_refused_by_the_revocation_is_its_own_result(tmp_path):
    m, s, t = opened(tmp_path, claim=None)
    drive = Outgoing("DRIVE", 3, encode(Drive(0.0, 0.0, 0.0, 0.0, 100, True, 1, 7, 1000), 3), None, 0)
    t._poison_at = None
    t._cur, t._cur_at = drive, 5
    t.revoke("test")
    assert t._write_rest(drive, None) == "refused" and t._cur_at == 5
    os.close(m)
    os.close(s)


def test_a_refused_continuation_resyncs_at_once_and_is_not_booked_as_written(tmp_path):
    m, s, t = opened(tmp_path, claim=None)
    drive = Outgoing("DRIVE", 3, encode(Drive(0.0, 0.0, 0.0, 0.0, 100, True, 1, 7, 1000), 3), None, 0)
    t._poison_at = None
    t._cur, t._cur_at = drive, 5
    t.revoke("test")
    seen = []
    host = SimpleNamespace(frame_written=lambda f, ns: seen.append("written"),
                           frame_abandoned=lambda f, at, ns: seen.append("abandoned"),
                           next_frame=lambda ns: None, disconnected=lambda ns: None)

    def gate(f, write):
        write()
        return True

    t._transmit(host, 0, gate, [])
    assert seen == ["abandoned"] and t._cur is None and t.resyncs == 1
    os.close(m)
    os.close(s)


def test_a_revocation_ends_the_run_only_with_a_claim():
    from forklift_core.live.real_run import RealRun

    def reason(ownership):
        tr = SimpleNamespace(lost=None, revoked="boot_changed", ownership=ownership)
        run = SimpleNamespace(sources=SimpleNamespace(transport=tr, replay=None), loop=SimpleNamespace(fatal_source=None))
        return RealRun.stop_reason(run, 0, 10**12, None)

    assert reason(None) is None  # inert: today's behaviour
    assert reason(object()) == "revoked:boot_changed"


def test_a_port_setting_that_fails_after_the_claim_releases_it_before_the_fd_closes(tmp_path, monkeypatch):
    import termios

    m, s = pair()
    name = os.ttyname(s)
    os.close(s)
    order = []
    real_release = rec.Ownership.release
    monkeypatch.setattr(rec.Ownership, "release", lambda self, timeout_s=1.0: (order.append("release"),
                                                                             real_release(self, timeout_s))[1])
    monkeypatch.setattr(termios, "tcsetattr", lambda *a, **k: (_ for _ in ()).throw(termios.error("EINTR")))
    with pytest.raises(OSError):
        rlt.RealTtyTransport.open(name, lock=lambda fd: None, product_reader=lambda fd: "p",
                                  serial_reader=lambda fd: "s", allow_pty=True, claim="run-1",
                                  recovery_paths=paths(tmp_path))
    assert order == ["release"]
    assert rec.read_record(paths(tmp_path)).generation == "run-1"  # the claim was taken, then handed back
    os.close(m)


def test_guard_arguments_name_the_motion_purpose_for_arm_and_drive_only(tmp_path):
    from forklift_core.mcu_link.messages import Disarm

    m, s, t = opened(tmp_path, claim=None)
    drive = Outgoing("DRIVE", 3, encode(Drive(0.0, 0.0, 0.0, 0.0, 100, True, 1, 7, 1000), 3), None, 0)
    disarm = Outgoing("DISARM", 4, encode(Disarm(), 4), None, 0)
    arm = SimpleNamespace(kind="ARM", seq=5)
    assert t.motion_purpose == "autonomy"
    assert t._guard_args(drive) == ("autonomy", {}) and t._guard_args(arm) == ("autonomy", {})
    assert t._guard_args(disarm) is None  # a DISARM is never guarded
    t.motion_purpose = "home"
    assert t._guard_args(drive) == ("home", {})
    os.close(m)
    os.close(s)


# --- Codex P4b-1 round 1 ---------------------------------------------------------------------------------------------

import contextlib  # noqa: E402

import real_mcu_link as rml  # noqa: E402


class TimingOut:
    """A claim whose release times out ``n`` times first."""

    def __init__(self, n):
        self.n, self.released = n, 0

    def release(self, timeout_s=1.0):
        if self.n:
            self.n -= 1
            raise rec.LockTimeout("held")
        self.released += 1


class EmptyHost:
    def next_frame(self, now_ns):
        return None

def test_an_opening_whose_release_times_out_twice_says_so(monkeypatch, tmp_path):
    """P2-1: a failure after the claim whose release times out twice keeps the fd and raises ClaimReleaseTimeout, so
    the executor can end with release_timeout (it never got a transport to ask)."""
    own = TimingOut(2)
    monkeypatch.setattr(rec, "claim_ownership", lambda run_id, lock, paths=None: own)
    monkeypatch.setattr(rec, "mcu_lock_of", lambda fd, path: ("lock", fd))
    master, slave = os.openpty()
    try:
        def broken_product(fd):
            raise OSError("no product")

        with pytest.raises(rlt.ClaimReleaseTimeout):
            rlt.RealTtyTransport.open(os.ttyname(slave), lock=lambda fd: None, allow_pty=True, claim="run-1",
                                      product_reader=broken_product, serial_reader=lambda fd: None)
    finally:
        os.close(master)
        os.close(slave)


def test_an_opening_whose_port_setting_fails_and_release_times_out_says_so(monkeypatch):
    own = TimingOut(2)
    monkeypatch.setattr(rec, "claim_ownership", lambda run_id, lock, paths=None: own)
    monkeypatch.setattr(rec, "mcu_lock_of", lambda fd, path: ("lock", fd))
    monkeypatch.setattr(rml, "_configure", lambda fd, baud, strict=False: (_ for _ in ()).throw(OSError("termios")))
    master, slave = os.openpty()
    try:
        with pytest.raises(rlt.ClaimReleaseTimeout):
            rlt.RealTtyTransport.open(os.ttyname(slave), lock=lambda fd: None, allow_pty=True, claim="run-1")
    finally:
        os.close(master)


def test_an_injected_opener_is_given_the_release_before_close(monkeypatch):
    """P3-1: with a claim the opener is handed ``before_close`` too, so an injected one can release before closing."""
    got = {}

    def opener(path, before_config=None, before_close=None):
        got["before_close"] = before_close
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        before_config(fd)
        return fd

    monkeypatch.setattr(rec, "claim_ownership", lambda run_id, lock, paths=None: TimingOut(0))
    monkeypatch.setattr(rec, "mcu_lock_of", lambda fd, path: ("lock", fd))
    master, slave = os.openpty()
    try:
        t = rlt.RealTtyTransport.open(os.ttyname(slave), opener=opener, lock=lambda fd: None, allow_pty=True,
                                      claim="run-1", product_reader=lambda fd: None, serial_reader=lambda fd: None)
        assert callable(got["before_close"])
        t.discard_fd("test")
    finally:
        os.close(master)


@pytest.mark.parametrize("times_out", [0, 2])
def test_nothing_reaches_the_fd_after_discard(times_out):
    """P2-2: after discard_fd -- released and closed, or abandoned -- not one byte more, the poison included."""
    writes = []
    t = rlt.RealTtyTransport(-1, writer=lambda fd, data: writes.append(bytes(data)) or len(data),
                             usb_product=None, usb_serial=None, locked=True)
    t._ownership = TimingOut(times_out)
    t._poison_at = 0  # an opening's poison still due
    with contextlib.suppress(OSError):
        t.discard_fd("test")
    host = EmptyHost()
    t.transmit(host, 0, lambda f, write: write() or True)
    assert writes == []


def test_the_hil_link_takes_a_claim_on_its_pty_guards_motion_and_releases_before_close(tmp_path):
    """Transport plan PR-a 6: the HIL ``LoopTtyTransport`` takes an explicit claim (opt-in, a run's own state
    directory) on its pty: ``ownership`` published, a missing record opened unconfirmed, ARM/DRIVE inside the loop's
    recovery guard (``_guard_args``), and ``release_claim`` ends it before the fd is closed. Without a claim nothing
    changes: ``ownership`` None."""
    m, s = pair()
    try:
        t = rlt.LoopTtyTransport(s)
        assert t.ownership is None
        assert t._guard_args(SimpleNamespace(kind="DRIVE")) == ("autonomy", {})
        assert t._guard_args(SimpleNamespace(kind="DISARM")) is None
        own = t.claim("run-hil", os.ttyname(s), paths(tmp_path))
        assert t.ownership is own and own.record.status == "open" and own.record.opened["unconfirmed"] is True
        assert own.still_current()
        assert t.release_claim() is True
        assert not own.still_current() and t.ownership is None
        assert not closed(s)  # the caller closes the fd after the release
    finally:
        os.close(m)
        os.close(s)
