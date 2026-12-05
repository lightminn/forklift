"""P4b-1 1-4 / 1-5 (docs/design/2026-12-04-p4b-executor-wiring.md): the links of the teleop bridge, the bench console
and bring-up carry the durable recovery record's send guard at their last write, and one release path.

Without a claim nothing changes (the guard is not asked, closing is ``os.close``). With one: a motion frame's every
piece is written only inside an ``ok`` guard; a first piece refused is not written (busy: handed back; a refusal:
refused with its reason); a later piece refused is abandoned and the poison goes before the next frame; ``not_owner``
ends the link for good. ``ReconnectingLink`` claims right after the executor lock on every opening, releases before
it closes, and stops for good when a release times out twice (``abandoned``: nothing read, written or reopened)."""

import contextlib
import errno
import os
import sys
import tty
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import recovery_record as rec
from forklift_core.plant.mcu_host import Outgoing

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import real_mcu_link as rml  # noqa: E402


class FakeOwnership:
    def __init__(self, *answers, release_timeouts=0):
        self.answers, self.calls, self.released = list(answers) or ["ok"], [], 0
        self.release_timeouts, self.inside = release_timeouts, False

    @contextlib.contextmanager
    def send_guard(self, actor, **kw):
        reason = self.answers.pop(0) if len(self.answers) > 1 else self.answers[0]
        self.calls.append((actor, kw, reason))
        self.inside = True
        try:
            yield SimpleNamespace(reason=reason, ok=reason == "ok")
        finally:
            self.inside = False

    def held_here(self):
        return self.inside

    def release(self, timeout_s=1.0):
        if self.release_timeouts:
            self.release_timeouts -= 1
            raise rec.LockTimeout("held")
        self.released += 1


class Host:
    def __init__(self, frames):
        self.queue, self.log = list(frames), []

    def next_frame(self, now_ns):
        return self.queue.pop(0) if self.queue else None

    def unsent(self, f, now_ns):
        self.log.append(("unsent", f.kind))
        self.queue.insert(0, f)

    def frame_written(self, f, t):
        self.log.append(("written", f.kind))

    def frame_refused(self, f, now_ns, why):
        self.log.append(("refused", f.kind, why))

    def frame_abandoned(self, f, n, now_ns):
        self.log.append(("abandoned", f.kind, n))


def frame(kind="DRIVE", seq=1, size=20):
    return Outgoing(kind, seq, bytes([0x11]) * (size - 1) + b"\x00", None, 0, nonzero=True)


def motion(actor):
    return lambda f: (actor, {}) if f.kind in ("ARM", "DRIVE") else None


def _pty():
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    os.set_blocking(slave, False)
    return master, slave


def _drain(fd):
    out = b""
    while True:
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            return out
        if not chunk:
            return out
        out += chunk


@pytest.fixture
def pty():
    master, slave = _pty()
    yield master, slave
    for fd in (master, slave):
        with contextlib.suppress(OSError):
            os.close(fd)


def tty_link(fd, own=None, guard=None):
    lk = rml.TtyLink(fd)
    lk._poison_at = None  # the opening's poison already out
    lk.ownership, lk.guard_args = own, guard
    return lk


# --- TtyLink's write boundary ----------------------------------------------------------------------------------------

def test_without_a_claim_the_link_writes_as_before(pty):
    master, slave = pty
    host = Host([frame()])
    tty_link(master, None, motion("teleop")).pump_writes(host, 0)
    assert host.log == [("written", "DRIVE")] and _drain(slave) == frame().data


def test_a_motion_frame_is_written_inside_an_ok_guard_and_others_outside(pty):
    master, slave = pty
    own = FakeOwnership("ok")
    host = Host([frame("DRIVE", 1), frame("DISARM", 2)])
    tty_link(master, own, motion("teleop")).pump_writes(host, 0)
    assert host.log == [("written", "DRIVE"), ("written", "DISARM")]
    assert [c[0] for c in own.calls] == ["teleop"]  # the DISARM never asked


def test_a_first_piece_the_record_refuses_is_not_written_and_refused_with_its_reason(pty):
    master, slave = pty
    host = Host([frame()])
    tty_link(master, FakeOwnership("recovery_open"), motion("teleop")).pump_writes(host, 0)
    assert host.log == [("refused", "DRIVE", "recovery:recovery_open")] and _drain(slave) == b""


def test_a_first_piece_with_the_record_busy_goes_back_unsent(pty):
    master, slave = pty
    host = Host([frame()])
    tty_link(master, FakeOwnership("busy"), motion("teleop")).pump_writes(host, 0)
    assert host.log == [("unsent", "DRIVE")] and len(host.queue) == 1 and _drain(slave) == b""


def test_a_lost_claim_ends_the_link_before_a_byte(pty):
    master, slave = pty
    host = Host([frame()])
    with pytest.raises(rml.OwnerLost):
        tty_link(master, FakeOwnership("not_owner"), motion("teleop")).pump_writes(host, 0)
    assert host.log == [("refused", "DRIVE", "recovery_owner_lost")] and _drain(slave) == b""


class Writes:
    """os.write stand-in: per-call byte limits (0 = EAGAIN), afterwards everything."""

    def __init__(self, plan=()):
        self.plan, self.out = list(plan), bytearray()

    def __call__(self, fd, data):
        if self.plan:
            n = self.plan.pop(0)
            if n == 0:
                raise BlockingIOError
            data = data[:n]
        self.out += data
        return len(data)


def test_a_later_piece_refused_is_abandoned_and_the_poison_precedes_the_next_frame(monkeypatch):
    w = Writes([5, 0])
    monkeypatch.setattr(rml.os, "write", w)
    own = FakeOwnership("ok")
    host = Host([frame("DRIVE", 1), frame("DISARM", 2)])
    lk = tty_link(-1, own, motion("teleop"))
    lk.pump_writes(host, 0)  # 5 bytes, then EAGAIN
    assert bytes(w.out) == bytes([0x11]) * 5
    own.answers = ["recovery_open"]
    lk.pump_writes(host, 0)
    assert host.log == [("abandoned", "DRIVE", 5), ("written", "DISARM")]
    assert bytes(w.out) == bytes([0x11]) * 5 + rml.POISON + frame("DISARM", 2).data


def test_every_piece_is_written_while_the_guard_is_held(monkeypatch):
    own = FakeOwnership("ok")
    seen = []

    def write(fd, data):
        seen.append(own.inside)
        return min(len(data), 7)

    monkeypatch.setattr(rml.os, "write", write)
    host = Host([frame("DRIVE", 1, size=20)])
    tty_link(-1, own, motion("teleop")).pump_writes(host, 0)
    assert seen == [True, True, True] and len(own.calls) == 3


# --- BenchTtyLink ---------------------------------------------------------------------------------------------------

def allow(f, write):
    write()
    return True


def bench(own, guard, writer, gate=allow):
    lk = rml.BenchTtyLink(-1, gate=gate, writer=writer)
    lk._poison_at = None
    lk.ownership, lk.guard_args = own, guard
    return lk


def test_the_bench_link_asks_the_record_before_its_gate():
    order = []
    own = FakeOwnership("ok")

    def gate(f, write):
        order.append(("gate", own.inside))
        write()
        return True

    host = Host([frame("COMMISSION")])
    bench(own, lambda f: ("bench", {"scope": "t1"}), Writes(), gate).pump_writes(host, 0)
    assert order == [("gate", True)] and own.calls[0][:2] == ("bench", {"scope": "t1"})
    assert host.log == [("written", "COMMISSION")]


def test_the_bench_link_refusal_busy_and_lost_claim():
    w = Writes()
    host = Host([frame("COMMISSION")])
    bench(FakeOwnership("busy"), lambda f: ("bench", {}), w).pump_writes(host, 0)
    assert host.log == [("unsent", "COMMISSION")] and w.out == b""
    host = Host([frame("COMMISSION")])
    bench(FakeOwnership("recovery_open"), lambda f: ("bench", {}), w).pump_writes(host, 0)
    assert host.log == [("refused", "COMMISSION", "recovery:recovery_open")] and w.out == b""
    host = Host([frame("COMMISSION")])
    with pytest.raises(rml.OwnerLost):
        bench(FakeOwnership("not_owner"), lambda f: ("bench", {}), w).pump_writes(host, 0)
    assert host.log == [("refused", "COMMISSION", "recovery_owner_lost")] and w.out == b""


def test_the_bench_link_later_piece_refused_is_abandoned_with_the_poison():
    w = Writes([5])
    own = FakeOwnership("ok")
    host = Host([frame("COMMISSION", size=20)])
    lk = bench(own, lambda f: ("bench", {}), w)
    w.plan = [5, 0]
    lk.pump_writes(host, 0)
    own.answers = ["recovery_open"]
    lk.pump_writes(host, 0)
    assert host.log[0] == ("abandoned", "COMMISSION", 5) and bytes(w.out).endswith(rml.POISON)


# --- ReconnectingLink: claim, ownership, one release path ------------------------------------------------------------

class Claims:
    def __init__(self, fail=None, release_timeouts=0):
        self.made, self.fail, self.release_timeouts, self.order = [], fail, release_timeouts, []

    def __call__(self, run_id, mcu_lock, paths=None):
        self.order.append("claim")
        if self.fail is not None:
            raise self.fail
        own = FakeOwnership("ok", release_timeouts=self.release_timeouts)
        own.run_id = run_id
        self.made.append(own)
        return own


def reconnecting(monkeypatch, path, claims, **kw):
    order = claims.order
    monkeypatch.setattr(rec, "claim_ownership", claims)
    monkeypatch.setattr(rec, "mcu_lock_of", lambda fd, p: ("lock", fd, p))
    monkeypatch.setattr(rml, "lock_fd", lambda fd, p: order.append("lock"))
    return rml.ReconnectingLink(path, exclusive=True, product_reader=lambda fd: "MCU", claim="run-1",
                                guard_args=motion("teleop"), **kw)


class NullHost:
    def __init__(self):
        self.disconnects = 0

    def link_identity(self, product):
        return []

    def on_bytes(self, data, now_ns):
        return []

    def tick(self, now_ns):
        return []

    def next_frame(self, now_ns):
        return None

    def disconnected(self, now_ns):
        self.disconnects += 1
        return []


def test_a_reconnecting_link_without_a_claim_has_no_ownership(pty, monkeypatch):
    master, slave = pty
    link = rml.ReconnectingLink(os.ttyname(slave), exclusive=False, product_reader=lambda fd: "MCU")
    link.service(NullHost(), 0)
    assert link.link is not None and link.ownership is None
    assert link.close("exit") is True and link.link is None


def test_a_claim_is_taken_right_after_the_lock_and_published_on_the_link(pty, monkeypatch):
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    assert claims.order == ["lock", "claim"]
    assert link.ownership is claims.made[0] and link.link.ownership is claims.made[0]
    assert link.link.guard_args is link.guard_args


def test_a_claim_needs_the_executor_lock():
    with pytest.raises(ValueError):
        rml.ReconnectingLink("/dev/null", exclusive=False, claim="run-1")


def test_a_failed_claim_fails_the_opening_and_is_tried_again(pty, monkeypatch):
    master, slave = pty
    claims = Claims(fail=rec.NotOwner("moved"))
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    events = link.service(NullHost(), 0)
    assert link.link is None and any(e.kind == "claim_failed" for e in events)
    claims.fail = None
    link.service(NullHost(), link.retry_ns + 1)
    assert link.link is not None and link.ownership is claims.made[0]


def test_a_construction_failure_after_the_claim_releases_before_the_fd_closes(pty, monkeypatch):
    master, slave = pty
    claims = Claims()

    def broken(fd):
        raise OSError("no link")

    link = reconnecting(monkeypatch, os.ttyname(slave), claims, link_factory=broken)
    link.service(NullHost(), 0)
    assert link.link is None and claims.made[0].released == 1


def test_a_lost_device_releases_then_reopens_with_a_new_claim(pty, monkeypatch):
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = NullHost()
    link.service(host, 0)
    first = claims.made[0]

    def lost(*a, **k):
        raise rml.LinkLost("gone")

    link.link.read_available = lost
    link.service(host, 1)
    assert first.released == 1 and link.link is None and host.disconnects == 1
    link.service(host, link.retry_ns + 2)
    assert len(claims.made) == 2 and link.ownership is claims.made[1]


def test_a_lost_claim_ends_the_link_for_good(pty, monkeypatch):
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = NullHost()
    link.service(host, 0)

    def owner_lost(*a, **k):
        raise rml.OwnerLost("recovery_owner_lost")

    link.link.pump_writes = owner_lost
    events = link.service(host, 1)
    assert link.link is None and link.ended == "recovery_owner_lost" and claims.made[0].released == 1
    assert any(e.kind == "link_ended" for e in events)
    link.service(host, link.retry_ns * 10)
    assert len(claims.made) == 1  # never reopened


def test_a_release_timing_out_twice_is_terminal(pty, monkeypatch):
    master, slave = pty
    claims = Claims(release_timeouts=2)
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = NullHost()
    link.service(host, 0)
    fd = link.link.fd
    assert link.close("exit") is False
    assert link.abandoned and link.ended == "release_timeout"
    os.fstat(fd)  # the fd kept: a guard already passed may still be writing through it
    assert link.close("exit") is False  # a second call does nothing more
    link.service(host, link.retry_ns * 10)
    assert len(claims.made) == 1


def test_closing_twice_after_a_release_is_a_no_op(pty, monkeypatch):
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    assert link.close("exit") is True and link.close("exit") is True
    assert claims.made[0].released == 1


# --- Codex P4b-1 round 2 ---------------------------------------------------------------------------------------------

def test_a_claimed_link_needs_its_guard_mapping():
    """P1: a claim without guard_args would write every frame unguarded -- refused at construction."""
    with pytest.raises(ValueError):
        rml.ReconnectingLink("/dev/null", exclusive=True, claim="run-1")


def test_the_motion_guard_names_the_actor_for_motion_frames_only():
    g = rml.motion_guard("teleop")
    assert [g(frame(k)) for k in ("ARM", "DRIVE", "COMMISSION", "BENCH_HOLD", "BENCH_ARM")] == [("teleop", {})] * 5
    assert [g(frame(k)) for k in ("DISARM", "STOP", "CLEAR_FAULTS", "BENCH_SET")] == [None] * 4


def test_a_port_setting_failure_whose_release_times_out_is_terminal(pty, monkeypatch):
    """P2-1: the fd kept by open_raw (the claim not handed back) ends the link -- not a retry that meets its own lock."""
    master, slave = pty
    claims = Claims(release_timeouts=2)
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    monkeypatch.setattr(rml, "_configure", lambda fd, baud, strict=False: (_ for _ in ()).throw(OSError("termios")))
    events = link.service(NullHost(), 0)
    assert link.ended == "release_timeout" and link.abandoned and link.link is None
    assert any(e.kind == "release_timeout" for e in events)
    link.service(NullHost(), link.retry_ns * 10)
    assert len(claims.made) == 1  # never opened again


def test_an_identity_read_failure_with_a_claim_publishes_nothing(pty, monkeypatch):
    """P2-1: the device's identity is part of the opening -- with a claim, a failed read releases and closes before
    anything is published or written."""
    master, slave = pty
    claims = Claims()

    def broken(fd):
        raise OSError("no product")

    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.product_reader = broken
    host = NullHost()
    link.service(host, 0)
    assert link.link is None and link.ownership is None and claims.made[0].released == 1
    assert _drain(master) == b""


@pytest.mark.parametrize("how", ["closed", "abandoned"])
def test_an_inner_link_writes_and_reads_nothing_once_discarded(pty, monkeypatch, how):
    """P2-3: an old TtyLink reference after the release (its fd number may be reused) or after an abandonment."""
    master, slave = pty
    claims = Claims(release_timeouts=2 if how == "abandoned" else 0)
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    inner = link.link
    link.close("exit")
    os.write(master, b"pending")
    host = Host([frame("DISARM", 9)])
    inner.pump_writes(host, 0)
    assert _drain(master) == b"" and host.log == [] and inner.read_available() == b""


# --- Codex P4b-1 round 3 ---------------------------------------------------------------------------------------------

def test_a_mapping_that_leaves_a_motion_frame_out_refuses_it(pty):
    """P1: with a claim, a frame that arms or moves an axis is never written outside the guard -- a mapping that
    returns None for it refuses it (guard_unmapped); a DISARM still goes out unguarded."""
    master, slave = pty
    own = FakeOwnership("ok")
    host = Host([frame("DRIVE", 1), frame("DISARM", 2)])
    tty_link(master, own, lambda f: ("teleop", {}) if f.kind == "ARM" else None).pump_writes(host, 0)
    assert host.log == [("refused", "DRIVE", "recovery:guard_unmapped"), ("written", "DISARM")]
    assert own.calls == [] and _drain(slave) == frame("DISARM", 2).data


def test_the_bench_link_refuses_an_unmapped_motion_frame():
    w = Writes()
    host = Host([frame("COMMISSION")])
    bench(FakeOwnership("ok"), lambda f: None, w).pump_writes(host, 0)
    assert host.log == [("refused", "COMMISSION", "recovery:guard_unmapped")] and w.out == b""


def test_a_release_that_cannot_be_confirmed_is_not_a_release():
    """P2-4: the state lock not even openable (PermissionError) -- False like a timeout, never an exception."""
    class Denied:
        def release(self, timeout_s=1.0):
            raise PermissionError(13, "state.lock")

    assert rml.release_twice(Denied()) is False


def test_a_port_setting_failure_whose_release_errors_is_terminal(pty, monkeypatch):
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    monkeypatch.setattr(rml, "_configure", lambda fd, baud, strict=False: (_ for _ in ()).throw(OSError("termios")))
    real = FakeOwnership.release

    def denied(self, timeout_s=1.0):
        raise PermissionError(13, "state.lock")

    monkeypatch.setattr(FakeOwnership, "release", denied)
    events = link.service(NullHost(), 0)
    monkeypatch.setattr(FakeOwnership, "release", real)
    assert link.ended == "release_timeout" and link.abandoned
    assert any(e.kind == "release_timeout" for e in events)


def test_closing_an_inner_link_again_never_closes_a_reused_number():
    """P2-5: the second close of a discarded link touches nothing (its number may be another file's now)."""
    r0, w0 = os.pipe()
    lk = rml.TtyLink(r0)
    lk.close()
    r1, w1 = os.pipe()  # the lowest free numbers: r1 is likely r0's
    try:
        lk.close()
        os.fstat(r1)
        os.fstat(w1)
    finally:
        os.close(w0)
        os.close(r1)
        os.close(w1)


def test_an_abandoned_inner_link_keeps_its_fd_on_a_direct_close(pty, monkeypatch):
    master, slave = pty
    claims = Claims(release_timeouts=2)
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    inner = link.link
    assert link.close("exit") is False
    inner.close()
    os.fstat(inner.fd)  # still open: a guard already passed may hold it


# --- Codex P4b-1 round 4 ---------------------------------------------------------------------------------------------

@pytest.mark.parametrize("kind", ["tty", "bench"])
def test_a_close_from_another_thread_waits_for_the_write_in_progress(kind):
    """P2-1: the fd is closed only between pumps -- the close waits for the pump in progress, never writing to a number
    another file took. Since round 9 the close detaches first: the pump writes nothing more and hands its frame back."""
    import threading

    rd, wr = os.pipe()  # the bytes stay readable after the writer's close
    os.set_blocking(rd, False)
    inside, go = threading.Event(), threading.Event()

    class SlowHost(Host):
        def next_frame(self, now_ns):
            f = super().next_frame(now_ns)
            if f is not None:
                inside.set()
                go.wait(2)
            return f

    host = SlowHost([frame("DISARM", 2)])
    if kind == "tty":
        lk = rml.TtyLink(wr)
    else:
        lk = rml.BenchTtyLink(wr, gate=allow)
    pump = threading.Thread(target=lk.pump_writes, args=(host, 0))
    pump.start()
    assert inside.wait(2)
    closed = threading.Event()
    closer = threading.Thread(target=lambda: (lk.close(), closed.set()))
    closer.start()
    assert not closed.wait(0.1)  # the close waits for the pump
    go.set()
    pump.join(2)
    closer.join(2)
    try:
        assert closed.is_set() and _drain(rd) == b"" and host.log == [("unsent", "DISARM")]
    finally:
        os.close(rd)


def test_a_disarm_never_reaches_the_mapping_or_the_guard(pty):
    """P2-2: a tool's mapping that names an actor for everything still leaves a DISARM outside the guard."""
    master, slave = pty
    own = FakeOwnership("recovery_open")
    host = Host([frame("DISARM", 2)])
    tty_link(master, own, lambda f: ("bench", {})).pump_writes(host, 0)
    assert host.log == [("written", "DISARM")] and own.calls == []
    w = Writes()
    host = Host([frame("DISARM", 3)])
    bench(own, lambda f: ("bench", {}), w).pump_writes(host, 0)
    assert host.log == [("written", "DISARM")] and own.calls == []


def test_a_claim_the_state_lock_refuses_is_a_claim_failure(pty, monkeypatch):
    """P3: an OS error while claiming (the state lock unopenable) says claim_failed, not a plain open failure."""
    master, slave = pty
    claims = Claims(fail=PermissionError(13, "state.lock"))
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    events = link.service(NullHost(), 0)
    assert link.link is None and any(e.kind == "claim_failed" and "PermissionError" in e.detail["why"]
                                     for e in events)


def test_every_cleanup_step_runs_and_the_first_error_goes_on():
    """P2-3: a step that raises does not skip the ones after it."""
    ran = []

    def boom(tag):
        def step():
            ran.append(tag)
            raise RuntimeError(tag)
        return step

    with pytest.raises(RuntimeError, match="a"):
        rml.run_all(boom("a"), lambda: ran.append("b"), boom("c"), lambda: ran.append("d"))
    assert ran == ["a", "b", "c", "d"]
    rml.run_all(lambda: ran.append("e"))
    assert ran[-1] == "e"


# --- Codex P4b-1 round 5 ---------------------------------------------------------------------------------------------

def _link_of(kind, fd):
    return rml.TtyLink(fd) if kind == "tty" else rml.BenchTtyLink(fd, gate=allow)


@pytest.mark.parametrize("kind", ["tty", "bench"])
def test_a_close_from_the_pump_s_own_callback_writes_nothing_after_it(kind):
    """P2-2: closed from inside the pump (a host callback on the same thread), its number taken by a pipe at once --
    the pump writes nothing more, to either."""
    r0, w0 = os.pipe()
    os.set_blocking(r0, False)
    lk = _link_of(kind, w0)
    lk._poison_at = None
    got = {}

    class Closing(Host):
        def next_frame(self, now_ns):
            f = super().next_frame(now_ns)
            if f is not None and "pipe" not in got:
                r1, w1 = os.pipe()  # opened first, so neither end takes w0's number
                lk.close()
                os.dup2(w1, w0)  # a writable file on the old number (Codex round 6 P3)
                os.close(w1)
                os.set_blocking(r1, False)
                got["pipe"] = (r1, w0)
            return f

    host = Closing([frame("DISARM", 2)])
    lk.pump_writes(host, 0)
    r1, w1 = got["pipe"]
    try:
        assert _drain(r1) == b"" and _drain(r0) == b""
    finally:
        for fd in (r0, r1, w1):
            os.close(fd)


@pytest.mark.parametrize("kind", ["tty", "bench"])
def test_an_abandonment_during_a_pump_stops_it_after_the_piece_in_hand(kind):
    """P2-1: abandoned from another thread while a pump runs (here: right after its first frame) -- the next frame is
    never written."""
    r0, w0 = os.pipe()
    os.set_blocking(r0, False)
    lk = _link_of(kind, w0)
    lk._poison_at = None

    class Abandoning(Host):
        def frame_written(self, f, t):
            super().frame_written(f, t)
            lk.discarded = True  # what ReconnectingLink.close does on a release that timed out twice

    host = Abandoning([frame("DISARM", 2), frame("DISARM", 3)])
    lk.pump_writes(host, 0)
    try:
        assert _drain(r0) == frame("DISARM", 2).data
    finally:
        os.close(r0)
        os.close(w0)


def test_a_discarded_link_answers_without_waiting_for_its_lock():
    """P2-1: a new read or pump on a discarded link returns at once, even while a stuck pump holds the lock."""
    import threading

    lk = rml.TtyLink(-1)
    held, done = threading.Event(), threading.Event()

    def hold():
        with lk._io:
            held.set()
            done.wait(2)

    th = threading.Thread(target=hold)
    th.start()
    assert held.wait(2)
    lk.discarded = True
    try:
        t0 = __import__("time").monotonic()
        assert lk.read_available() == b""
        lk.pump_writes(Host([frame()]), 0)
        assert __import__("time").monotonic() - t0 < 0.5
    finally:
        done.set()
        th.join(2)


# --- Codex P4b-1 round 6 ---------------------------------------------------------------------------------------------

class Released(FakeOwnership):
    """A claim already released: any guard opened on it is the caller's mistake."""

    @contextlib.contextmanager
    def send_guard(self, actor, **kw):
        raise AssertionError("a guard opened on a discarded link")
        yield  # pragma: no cover


@pytest.mark.parametrize("kind", ["tty", "bench"])
def test_a_close_from_the_callback_never_opens_the_guard(kind):
    """P2: closed in the host's callback, then handed a DRIVE -- the pump ends quietly, before the guard."""
    r0, w0 = os.pipe()
    lk = _link_of(kind, w0)
    lk._poison_at = None
    lk.ownership, lk.guard_args = Released(), rml.motion_guard("teleop")

    class Closing(Host):
        def next_frame(self, now_ns):
            f = super().next_frame(now_ns)
            lk.close()
            return f

    f = frame("DRIVE", 4)
    host = Closing([f])
    lk.pump_writes(host, 0)  # no AssertionError, no OwnerLost
    assert host.log == [("unsent", "DRIVE")] and host.queue == [f] and lk._cur is None  # round 7 P3
    os.close(r0)


def test_a_loss_after_the_link_was_closed_is_handled(pty, monkeypatch):
    """P2: the loss path on a link the tool already closed (self.link None) -- disconnected, no AttributeError."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = NullHost()
    link.service(host, 0)
    old = link.link
    link.close("exit")
    link._lost(host, 1, rml.OwnerLost("recovery_owner_lost"), old)
    assert host.disconnects == 1


def test_closing_a_discarded_inner_link_does_not_wait_for_its_lock():
    """P3: an abandoned link's direct close returns at once, even with a stuck pump holding the lock."""
    import threading
    import time as time_

    lk = rml.TtyLink(-1)
    held, done = threading.Event(), threading.Event()

    def hold():
        with lk._io:
            held.set()
            done.wait(2)

    th = threading.Thread(target=hold)
    th.start()
    assert held.wait(2)
    lk.discarded = True
    try:
        t0 = time_.monotonic()
        lk.close()
        assert time_.monotonic() - t0 < 0.5
    finally:
        done.set()
        th.join(2)


# --- Codex P4b-1 round 7 ---------------------------------------------------------------------------------------------

def test_a_stale_loss_leaves_the_reopened_link_alone(pty, monkeypatch):
    """P2: the old link's loss handled after another thread closed it and a new claim reopened the device -- the new
    link keeps its fd and claim, nothing ends, no disconnect is reported for it."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = NullHost()
    link.service(host, 0)
    old = link.link
    assert link.close("exit")
    link.service(host, 1)
    new = link.link
    assert new is not None and new is not old and len(claims.made) == 2
    before = host.disconnects  # the close's own settling before the reopening (round 11)
    link._lost(host, 2, rml.OwnerLost("recovery_owner_lost"), old)
    assert link.link is new and not new.discarded and claims.made[1].released == 0
    assert link.ended is None and host.disconnects == before
    link.close("exit")


def test_a_close_from_the_tick_callback_skips_the_writes(pty, monkeypatch):
    """P2: ``host.tick`` closes the link inside ``service`` -- no write is pumped on it afterwards, no AttributeError."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)

    class TickClosing(NullHost):
        armed = False

        def tick(self, now_ns):
            if self.armed:
                link.close("exit")
            return []

        def next_frame(self, now_ns):
            if self.armed:
                raise AssertionError("pumped after the close")
            return None

    host = TickClosing()
    link.service(host, 0)  # opens
    assert link.link is not None
    host.armed = True
    link.service(host, 1)  # the tick closes it: no pump, no AttributeError
    assert link.link is None and claims.made[0].released == 1


# --- Codex P4b-1 round 8 ---------------------------------------------------------------------------------------------

# --- Codex P4b-1 round 9 ---------------------------------------------------------------------------------------------

def test_no_reopening_while_the_old_fd_is_still_being_closed(pty, monkeypatch):
    """P2: between the release and the old fd's close (done outside the lifecycle lock) a service never opens the
    device again -- the old fd still holds the executor lock and the old pump may still be writing."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = NullHost()
    link.service(host, 0)
    lk = link.link
    real = lk.close_fd
    seen = {}

    def close_fd():
        link.service(host, 10**12)  # past retry_s
        seen["opened"] = len(claims.made)
        real()

    lk.close_fd = close_fd
    assert link.close("exit")
    assert seen["opened"] == 1
    link.service(host, 2 * 10**12)
    assert len(claims.made) == 2 and link.link is not None
    link.close("exit")


def test_a_close_inside_a_send_guard_is_refused_before_anything_changes(pty, monkeypatch):
    """P3: closing from inside a guard on this thread (a bench gate callback) would take the state lock again -- refused
    as such, the claim not voided, the link still open."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    with claims.made[0].send_guard("bench"):
        with pytest.raises(rml.CloseInsideGuard):
            link.close("gate")
    assert link.link is not None and not link.link.discarded and claims.made[0].released == 0
    assert link.close("exit") and claims.made[0].released == 1


# --- Codex P4b-1 round 10 --------------------------------------------------------------------------------------------

def test_a_close_from_the_opening_s_callback_closes_the_fd_outside_every_lifecycle_hold(pty, monkeypatch):
    """P2-1: ``host.link_identity`` (inside the opening, lifecycle lock held) closes the link -- the fd's close (which
    waits for the pump's I/O lock) runs only after the outermost lifecycle hold is let go, so no lock-order deadlock."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    seen = []
    real = rml.TtyLink.close_fd

    def close_fd(self):
        seen.append(link._life._is_owned())
        real(self)

    monkeypatch.setattr(rml.TtyLink, "close_fd", close_fd)

    class Identifying(NullHost):
        def link_identity(self, product):
            link.close("identity")
            return []

    link.service(Identifying(), 0)
    assert seen == [False] and link.link is None and link._closing == 0 and claims.made[0].released == 1


@pytest.mark.parametrize("exc", [rml.LinkLost("gone"), rml.OwnerLost("recovery_owner_lost")])
def test_a_raising_disconnect_callback_still_closes_the_fd_and_settles_the_link(pty, monkeypatch, exc):
    """P2-2: ``host.disconnected`` raises inside the loss -- the fd is still closed (outside the lifecycle lock), nothing
    is left closing, an owner loss has already ended the link; since round 11 a plain loss ends it too
    (``disconnect_failed``: the host may still hold the old connection's frames)."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    lk = link.link

    class Raising(NullHost):
        def disconnected(self, now_ns):
            raise RuntimeError("callback")

    with pytest.raises(RuntimeError):
        link._lost(Raising(), 1, exc, lk)
    assert lk.discarded and link._closing == 0 and link.link is None and claims.made[0].released == 1
    assert link.ended == ("recovery_owner_lost" if isinstance(exc, rml.OwnerLost) else "disconnect_failed")
    link.service(NullHost(), 10**12)
    assert link.link is None and len(claims.made) == 1


def test_a_close_inside_a_guard_is_refused_without_waiting_for_the_lifecycle_lock(pty, monkeypatch):
    """P3-1: another thread holds the lifecycle lock (a release waiting for this very guard) -- the close from inside
    the guard is refused at once instead of waiting behind it."""
    import threading
    import time as time_

    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    held, done = threading.Event(), threading.Event()

    def hold():
        with link._life:
            held.set()
            done.wait(2)

    t = threading.Thread(target=hold, daemon=True)
    t.start()
    assert held.wait(2)
    try:
        with claims.made[0].send_guard("bench"):
            t0 = time_.monotonic()
            with pytest.raises(rml.CloseInsideGuard):
                link.close("gate")
            assert time_.monotonic() - t0 < 0.5
    finally:
        done.set()
        t.join(2)
    link.close("exit")


def test_a_close_while_the_bench_gate_waits_hands_the_frame_back(pty):
    """P3-2: the bench gate (past the post-``next_frame`` check, before the first byte) sees the link closed -- the
    frame goes back unsent and the old link keeps nothing in hand."""
    r0, w0 = os.pipe()
    os.set_blocking(r0, False)
    box = {}

    def closing_gate(f, write):
        box["lk"].close()
        write()
        return True

    lk = rml.BenchTtyLink(w0, gate=closing_gate)
    lk._poison_at = None
    box["lk"] = lk
    host = Host([frame("DISARM", 2)])
    lk.pump_writes(host, 0)
    try:
        assert _drain(r0) == b"" and host.log == [("unsent", "DISARM")] and lk._cur is None
    finally:
        os.close(r0)


# --- Codex P4b-1 round 11 --------------------------------------------------------------------------------------------

class SettlingHost(NullHost):
    def __init__(self, raise_on=()):
        super().__init__()
        self.log, self.raise_on = [], set(raise_on)

    def frame_abandoned(self, f, n, now_ns):
        if "abandoned" in self.raise_on:
            raise OSError("log failed")
        self.log.append(("abandoned", f.kind, n))

    def disconnected(self, now_ns):
        if "disconnected" in self.raise_on:
            raise OSError("log failed")
        self.log.append(("disconnected",))
        return super().disconnected(now_ns)


@pytest.mark.parametrize("where", ["disconnected", "abandoned"])
def test_a_raising_loss_callback_ends_the_link_with_its_claim_and_fd_let_go(pty, monkeypatch, where):
    """P2-1 / P2-2: the host's loss callbacks raise (its queue may still hold old frames) -- the claim is released,
    the fd closed, and the link ends instead of reopening into a host that never forgot the old connection."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    lk = link.link
    lk._cur, lk._off = frame("ARM", 3), 1  # a frame part-way out
    with pytest.raises(OSError):
        link._lost(SettlingHost({where}), 1, rml.LinkLost("gone"), lk)
    assert claims.made[0].released == 1 and lk.discarded and link._closing == 0 and link.link is None
    with pytest.raises(OSError) as e:
        os.fstat(lk.fd)  # closed (round 12 P3)
    assert e.value.errno == errno.EBADF
    assert link.ended == "disconnect_failed"
    link.service(NullHost(), 10**12)
    assert len(claims.made) == 1 and link.link is None


def test_a_reopening_after_a_close_first_settles_the_old_link_with_the_host(pty, monkeypatch):
    """P3: closed while its pump rested with a frame part-way out -- before the device is opened again the host is
    told: that frame abandoned, then disconnected (its queue and receive state forgotten)."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = SettlingHost()
    link.service(host, 0)
    lk = link.link
    lk._cur, lk._off = frame("DRIVE", 5), 1
    assert link.close("swap")
    link.service(host, 10**12)
    assert host.log == [("abandoned", "DRIVE", 1), ("disconnected",)] and lk._cur is None
    assert len(claims.made) == 2 and link.link is not None
    link.close("exit")


# --- Codex P4b-1 round 12 --------------------------------------------------------------------------------------------

@pytest.mark.parametrize("call", ["close", "service", "transmit"])
def test_a_second_thread_is_refused_and_changes_nothing(pty, monkeypatch, call):
    """The link is single-threaded (every tool drives it from its one loop): a call from another thread -- the
    cross-thread swaps and deadlocks of rounds 8-12 -- raises WrongThread before anything changes."""
    import threading

    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    link.service(NullHost(), 0)
    lk = link.link
    got = {}

    def other():
        try:
            if call == "close":
                link.close("other")
            elif call == "service":
                link.service(NullHost(), 1)
            else:
                link.transmit(NullHost(), 1)
        except Exception as exc:  # noqa: BLE001 -- the refusal is what is checked
            got["exc"] = exc

    t = threading.Thread(target=other)
    t.start()
    t.join(2)
    assert isinstance(got.get("exc"), rml.WrongThread)
    assert link.link is lk and not lk.discarded and claims.made[0].released == 0
    assert link.close("exit") and claims.made[0].released == 1


def test_a_late_loss_of_an_older_link_leaves_the_closed_one_waiting_to_be_settled(pty, monkeypatch):
    """P2-3: A closed, B opened and closed, then A's loss arrives -- B stays the link to settle (its frame part-way
    out is abandoned and the host disconnected before the next opening), nothing ends."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = SettlingHost()
    link.service(host, 0)
    a = link.link
    assert link.close("a")
    link.service(host, 10**12)
    b = link.link
    b._cur, b._off = frame("DRIVE", 7), 1
    assert link.close("b")
    log_before = list(host.log)
    link._lost(host, 2 * 10**12, rml.OwnerLost("recovery_owner_lost"), a)
    assert link.ended is None and link._unsettled is b and host.log == log_before
    link.service(host, 3 * 10**12)
    assert host.log[len(log_before):] == [("abandoned", "DRIVE", 1), ("disconnected",)]
    assert link.link is not None and len(claims.made) == 3
    link.close("exit")


# --- Codex P4b-1 round 13 --------------------------------------------------------------------------------------------

def test_a_second_thread_s_receive_leaves_the_writes_on(pty, monkeypatch):
    """P2-1: ``receive`` from another thread is refused before it turns the writes off."""
    import threading

    master, slave = pty
    link = reconnecting(monkeypatch, os.ttyname(slave), Claims())
    link.service(NullHost(), 0)
    got, writes = {}, []
    owner = threading.current_thread()

    class Watched(type(link)):
        def __setattr__(self, name, value):
            if name == "tx_enabled" and threading.current_thread() is not owner:
                writes.append(value)  # the refused thread touched it (with the owner's receive in between, it sticks)
            super().__setattr__(name, value)

    link.__class__ = Watched

    def other():
        try:
            link.receive(NullHost(), 1)
        except rml.WrongThread as exc:
            got["exc"] = exc

    t = threading.Thread(target=other)
    t.start()
    t.join(2)
    assert "exc" in got and writes == [] and link.tx_enabled is True
    link.close("exit")


def test_open_first_after_a_close_settles_the_old_connection_first(pty, monkeypatch):
    """P2-2: close then ``open_first`` -- the host is told the old connection is over before the device opens again."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    host = SettlingHost()
    link.service(host, 0)
    assert link.close("swap")
    link._next_try = 0
    link.open_first(host, 1)
    assert host.log == [("disconnected",)] and link.link is not None and len(claims.made) == 2
    link.close("exit")


class QueueHost(SettlingHost):
    """A host with a queue the link pumps from; ``disconnected`` forgets it."""

    def __init__(self, frames, on_next=None):
        super().__init__()
        self.queue, self.on_next = list(frames), on_next

    def next_frame(self, now_ns):
        f = self.queue.pop(0) if self.queue else None
        if f is not None and self.on_next is not None:
            cb, self.on_next = self.on_next, None
            cb()
        return f

    def unsent(self, f, now_ns):
        self.log.append(("unsent", f.kind))
        self.queue.insert(0, f)

    def disconnected(self, now_ns):
        self.queue.clear()
        return super().disconnected(now_ns)


def test_a_reopening_from_inside_the_pump_waits_for_the_pump_to_end(pty, monkeypatch):
    """P2-3: a host callback inside the pump closes the link and calls ``service`` -- nothing is settled or reopened
    until the pump has ended; the frame it handed back is then forgotten with the old connection, never sent on the
    new one."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    seen = {}

    def inside():
        link.close("callback")
        link.service(host, 10**12)
        seen["claims"], seen["log"] = len(claims.made), list(host.log)

    host = QueueHost([frame("ARM", 3)], on_next=inside)
    link.service(NullHost(), 0)
    link.transmit(host, 1)
    assert seen == {"claims": 1, "log": []}  # nothing settled or reopened from inside the pump
    assert host.queue and host.queue[0].kind == "ARM"  # handed back when the pump ended
    link.service(host, 2 * 10**12)
    assert ("disconnected",) in host.log and host.queue == [] and len(claims.made) == 2
    link.close("exit")


def test_a_thread_reusing_the_first_one_s_ident_is_still_refused(pty, monkeypatch):
    """P3 (round 13, test redone in round 15): the owner is the first caller's Thread object, not its ident -- inside
    the link module both threads are made to show the same number; a later thread is still refused."""
    import threading
    from types import SimpleNamespace as NS

    monkeypatch.setattr(rml, "threading", NS(get_ident=lambda: 1, current_thread=threading.current_thread,
                                             RLock=threading.RLock, Lock=threading.Lock, Thread=threading.Thread))
    master, slave = pty
    link = reconnecting(monkeypatch, os.ttyname(slave), Claims())
    first = threading.Thread(target=lambda: link.close("first"))  # the owner; nothing opened, no fd left
    first.start()
    first.join(2)
    got = {}

    def later():
        try:
            link.close("later")
        except rml.WrongThread as exc:
            got["exc"] = exc

    t = threading.Thread(target=later)
    t.start()
    t.join(2)
    assert "exc" in got


# --- Codex P4b-1 round 14 --------------------------------------------------------------------------------------------

def test_a_service_from_inside_the_settling_waits_for_it(pty, monkeypatch):
    """P2: the host's ``disconnected`` (settling a closed connection) calls ``service`` on the same thread -- nothing is
    reopened until the settling has returned; the next service then opens."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    seen = {}

    class Reentering(SettlingHost):
        def disconnected(self, now_ns):
            if "inner" not in seen:
                seen["inner"] = True
                link.service(self, 10**12)
                seen["claims"] = len(claims.made)
            return super().disconnected(now_ns)

    host = Reentering()
    link.service(host, 0)
    assert link.close("swap")
    link.service(host, 10**12)
    assert seen["claims"] == 1  # not reopened from inside the settling
    assert link.link is not None and len(claims.made) == 2  # the outer service opened after it
    link.close("exit")


def test_open_first_twice_does_not_repeat_the_first_connection_s_events(pty, monkeypatch):
    """P3-1: ``open_first`` → close → ``open_first`` before any service -- each event comes out once."""
    master, slave = pty
    link = reconnecting(monkeypatch, os.ttyname(slave), Claims())

    class Identity(SettlingHost):
        n = 0

        def link_identity(self, product):
            self.n += 1
            return [rml.HostEvent("identity", {"n": self.n})]

    host = Identity()
    link.open_first(host, 0)
    assert link.close("swap")
    link._next_try = 0
    link.open_first(host, 1)
    names = [(e.kind, e.detail.get("n")) for e in link.service(host, 2) if e.kind == "identity"]
    assert names == [("identity", 1), ("identity", 2)]
    link.close("exit")


# --- Codex P4b-1 round 15 --------------------------------------------------------------------------------------------

def test_a_service_from_inside_a_loss_s_settling_waits_for_it(pty, monkeypatch):
    """P2: the pump's callback closes the link and the device is then lost -- the loss settles the closed link, and
    a service re-entered from ``host.disconnected`` neither settles nor reopens until that settling returns."""
    master, slave = pty
    claims = Claims()
    link = reconnecting(monkeypatch, os.ttyname(slave), claims)
    seen = {}

    class Host2(QueueHost):
        def disconnected(self, now_ns):
            if "inner" not in seen:
                seen["inner"] = True
                link.service(self, 10**12)
                seen["claims"] = len(claims.made)
            return super().disconnected(now_ns)

    def inside():
        link.close("callback")
        raise rml.LinkLost("gone")

    host = Host2([frame("ARM", 3)], on_next=inside)
    link.service(NullHost(), 0)
    link.transmit(host, 1)
    assert seen["claims"] == 1 and link.link is None
    link.service(host, 10**12)
    assert link.link is not None and len(claims.made) == 2 and host.queue == []
    link.close("exit")


# --- Codex P4b-1 round 16 --------------------------------------------------------------------------------------------

def test_two_first_calls_at_once_leave_exactly_one_owner(pty, monkeypatch):
    """P3: two threads make a new link's first call at once -- one owns it, the other gets WrongThread (the owner is
    registered under a lock, never overwritten)."""
    import threading

    master, slave = pty
    link = reconnecting(monkeypatch, os.ttyname(slave), Claims())
    second_done = threading.Event()
    first_name = "first-caller"

    class Paused(type(link)):
        def __setattr__(self, name, value):
            if name == "_thread" and value is not None and threading.current_thread().name == first_name:
                second_done.wait(0.3)  # the first caller pauses between its check and its registration
            super().__setattr__(name, value)

    link.__class__ = Paused
    refused = []

    def call(done=None):
        try:
            link.close("first")  # opens nothing
        except rml.WrongThread:
            refused.append(threading.current_thread().name)
        finally:
            if done is not None:
                done.set()

    a = threading.Thread(target=call, name=first_name)
    b = threading.Thread(target=call, kwargs={"done": second_done}, name="second-caller")
    a.start()
    b.start()
    a.join(2)
    b.join(2)
    assert len(refused) == 1


# --- P4b-2a (design 22nd edition §2): the tool links take no verify hook ----------------------------------------------

def test_a_tool_link_refuses_a_mapping_with_a_verify_hook(pty):
    """A third value (verify) from guard_args is refused, never run and never ignored: the hook is the autonomy
    gate's only (Codex P4b round 14)."""
    master, slave = pty
    own = FakeOwnership("ok")
    ran = []
    host = Host([frame("DRIVE", 1), frame("DISARM", 2)])
    tty_link(master, own, lambda f: ("teleop", {}, lambda g: ran.append(g))).pump_writes(host, 0)
    assert host.log == [("refused", "DRIVE", "recovery:verify_unsupported"), ("written", "DISARM")]
    assert ran == [] and own.calls == [] and _drain(slave) == frame("DISARM", 2).data


def test_the_bench_link_refuses_a_mapping_with_a_verify_hook():
    w = Writes()
    ran = []
    host = Host([frame("COMMISSION")])
    bench(FakeOwnership("ok"), lambda f: ("bench", {}, lambda g: ran.append(g)), w).pump_writes(host, 0)
    assert host.log == [("refused", "COMMISSION", "recovery:verify_unsupported")] and w.out == b"" and ran == []


class VoidHost(Host):
    """A host whose in-flight DRIVE was voided (the DEGRADE latch, teleop degraded parts Codex impl review round 6)."""

    def __init__(self, frames):
        super().__init__(frames)
        self.void = None

    def voided(self, f):
        return f is self.void


def test_a_voided_frame_partly_written_is_abandoned_with_the_poison_before_the_next(monkeypatch):
    """Codex impl review round 6 P1-2: a DRIVE 5 bytes out when the latch voids it is not finished -- the next pump
    abandons it, writes the poison (the board drops the piece) and then the next frame."""
    w = Writes([5, 0])
    monkeypatch.setattr(rml.os, "write", w)
    old, new = frame("DRIVE", 1), frame("DRIVE", 2)
    host = VoidHost([old])
    lk = tty_link(-1)
    lk.pump_writes(host, 0)  # 5 bytes, then EAGAIN
    host.void = old
    host.queue.append(new)
    lk.pump_writes(host, 0)
    assert host.log == [("abandoned", "DRIVE", 5), ("written", "DRIVE")]
    assert bytes(w.out) == old.data[:5] + rml.POISON + new.data


def test_a_frame_not_voided_is_finished_as_before(monkeypatch):
    w = Writes([5, 0])
    monkeypatch.setattr(rml.os, "write", w)
    old = frame("DRIVE", 1)
    host = VoidHost([old])
    lk = tty_link(-1)
    lk.pump_writes(host, 0)
    lk.pump_writes(host, 0)
    assert host.log == [("written", "DRIVE")] and bytes(w.out) == old.data
