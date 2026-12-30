"""The real recognition feed's read pool (read-speed plan ``docs/plans/2026-12-07-read-frame-speed.md`` 3): the same
reads as in the parent, and every failure ends the read within its bound with every child reaped."""
from __future__ import annotations

import os
import threading
import time

import pytest

from forklift_core.live import read_pool as rp

HELPERS = "read_pool_helpers:read"


def _ready(pool, timeout=60.0):
    end = time.monotonic() + timeout
    while pool.state == "starting" and time.monotonic() < end:
        time.sleep(0.05)
    return pool.state


def _reaped(pids, timeout=10.0):
    """Every PID gone (reaped: ``os.kill(pid, 0)`` fails), not merely killed."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        alive = []
        for pid in pids:
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                continue
            alive.append(pid)
        if not alive:
            return True
        time.sleep(0.05)
    return False


@pytest.fixture
def pool():
    made = []

    def make(**kw):
        kw.setdefault("read_target", HELPERS)
        p = rp.ReadPool(**kw).start()
        made.append(p)
        return p

    yield make
    for p in made:
        p.close()


def test_the_children_read_every_frame_in_frame_order_as_the_parent_would(pool):
    import read_pool_helpers as h

    p = pool(read_target="read_pool_helpers:same_as_parent")
    assert _ready(p) == "ready"
    scenes = [{"k": k} for k in range(10)]
    got = p.read(scenes, "spec", "B", {"q": 1}, True)
    want = [h.same_as_parent(s, "spec", stage="B", b_openings_through=True, params={"q": 1}) for s in scenes]
    assert got == want
    assert p.read(scenes[:4], "spec", "C", None, None) == [
        h.same_as_parent(s, "spec", stage="C", b_openings_through=None) for s in scenes[:4]]


def test_several_scenes_of_one_read_are_sent_one_by_one_and_arrive_together(pool):
    """One message of three scenes holds the loop's threads for as long as it takes to pickle them all (2026-12-29)."""
    p = pool(read_target="read_pool_helpers:same_as_parent")
    assert _ready(p) == "ready"
    sent = [[] for _ in p._children]  # noqa: SLF001
    for c, kept in zip(p._children, sent):  # noqa: SLF001
        put = c.out.put
        c.out.put = lambda m, put=put, kept=kept: (kept.append(m), put(m))
    runs = [tuple({"k": (r, i)} for i in range(n)) for r, n in enumerate((3, 3, 1, 5, 3))]
    for _ in range(2):  # the next window's are its own
        assert [g["scene"] for g in p.read(runs, "spec", "C", None, None)] == runs
    assert [g["scene"] for g in p.read([{"k": 9}] * 4, "spec", "C", None, None)] == [{"k": 9}] * 4
    for m in (m for kept in sent for m in kept if m is not None):
        assert m[0] == "part" or not isinstance(m[2], tuple) or len(m[2]) == 1


def test_three_children_niced_with_one_blas_thread_each(pool):
    before = {k: os.environ.get(k) for k in rp.BLAS_VARS}
    p = pool()
    assert _ready(p) == "ready"
    pids = {r["pid"] for r in p.reports}
    assert len(pids) == 3 and os.getpid() not in pids
    assert {r["nice"] for r in p.reports} == {min(19, os.nice(0) + rp.NICE)}  # the kernel caps nice at 19
    for r in p.reports:
        assert set(r["env"].values()) == {"1"} and (r["blas_threads"] in (None, 1))
        assert r["main"] is None  # the launching script (here pytest) is not imported again in the child
        assert r["module"] == os.path.realpath(rp.__file__)  # this tree's code, not another install's
    got = p.read(list(range(9)), "s", "B", None, None)
    assert {g["pid"] for g in got} == pids  # round robin: the first window uses every child
    assert [g["scene"] for g in got] == list(range(9))
    assert {k: os.environ.get(k) for k in rp.BLAS_VARS} == before  # the parent's environment is left as it was


def test_a_read_before_the_pool_is_ready_is_refused_at_once(pool):
    p = pool(read_target="read_pool_slow_import:read", ready_s=2.0)
    t0 = time.monotonic()
    with pytest.raises(rp.PoolUnavailable):
        p.read([1], "s", "B", None, None)
    assert time.monotonic() - t0 < 1.0
    assert _ready(p, timeout=10) == "broken" and p.reason == "ready_timeout"
    assert _reaped(p.pids())


def test_a_child_that_cannot_import_the_read_gives_the_pool_up(pool):
    p = pool(read_target="read_pool_helpers:no_such_read")
    assert _ready(p) == "broken" and p.reason == "init_failed"
    assert _reaped(p.pids())
    with pytest.raises(rp.PoolUnavailable):
        p.read([1], "s", "B", None, None)


def test_a_child_whose_read_raises_fails_the_window_and_the_next_window_is_not_mixed(pool):
    p = pool()
    assert _ready(p) == "ready"
    # frame 1 raises at once; frames 0 and 2 answer late, after the window was given up
    with pytest.raises(rp.ChildFailed, match="ValueError"):
        p.read([("sleep", 0.6, "late0"), ("bad",), ("sleep", 0.6, "late2")], "s", "B", None, None)
    assert p.state == "ready"
    time.sleep(0.2)
    got = p.read([("sleep", 0.8, "a"), "b", "c"], "s", "B", None, None)
    assert [g["scene"] for g in got] == ["a", "b", "c"]


def test_a_stopped_child_breaks_the_pool_within_the_stall_and_is_reaped(pool):
    p = pool(stall_s=2.0)
    assert _ready(p) == "ready"
    pids = p.pids()
    t0 = time.monotonic()
    with pytest.raises(rp.PoolUnavailable, match="stalled"):
        p.read(["a", ("stop",), "c"], "s", "B", None, None)
    assert time.monotonic() - t0 < 2.0 + 6.0
    assert p.state == "broken" and p.reason == "stalled"
    assert _reaped(pids)
    with pytest.raises(rp.PoolUnavailable):
        p.read(["a"], "s", "B", None, None)


def test_a_child_that_dies_breaks_the_pool_and_every_child_is_reaped(pool):
    p = pool()
    assert _ready(p) == "ready"
    pids = p.pids()
    with pytest.raises(rp.PoolUnavailable, match="died"):
        p.read(["a", ("die",), ("sleep", 5, "c")], "s", "B", None, None)
    assert p.state == "broken" and p.reason == "died"
    assert _reaped(pids)


def test_closing_during_a_read_ends_it_as_closed_and_reaps_the_children(pool):
    p = pool()
    assert _ready(p) == "ready"
    pids = p.pids()
    out = {}

    def run():
        try:
            p.read([("sleep", 30, "a"), ("stop",), "c"], "s", "B", None, None)
        except Exception as exc:  # noqa: BLE001
            out["exc"] = exc

    th = threading.Thread(target=run)
    th.start()
    time.sleep(0.5)
    t0 = time.monotonic()
    p.close()
    th.join(5)
    assert not th.is_alive() and isinstance(out.get("exc"), rp.ReadPoolClosed)
    assert time.monotonic() - t0 < 1.0 + 5.0 + 1.0
    assert _reaped(pids)
    with pytest.raises(rp.ReadPoolClosed):
        p.read(["a"], "s", "B", None, None)


def test_close_before_ready_stops_the_start(pool):
    p = pool(read_target="read_pool_slow_import:read", ready_s=60.0)
    time.sleep(0.3)
    p.close()
    assert p.state == "closed"
    p._starter.join(5)  # noqa: SLF001
    assert not p._starter.is_alive()  # noqa: SLF001
    assert _reaped(p.pids())


def test_idle_children_ending_on_close_end_the_read_as_closed_not_as_a_death(pool):
    """Codex impl round 1 P2-2: one child computing, two idle; ``close`` ends the idle ones first."""
    p = pool()
    assert _ready(p) == "ready"
    out = {}

    def run():
        try:
            p.read([("sleep", 30, "a")], "s", "B", None, None)
        except Exception as exc:  # noqa: BLE001
            out["exc"] = exc

    th = threading.Thread(target=run)
    th.start()
    time.sleep(0.5)
    p.close(grace_s=2.0)
    th.join(5)
    assert isinstance(out.get("exc"), rp.ReadPoolClosed), out
    assert p.state == "closed" and p.reason is None


def test_close_does_not_wait_for_a_slow_child_start(pool, monkeypatch):
    """Codex impl round 1 P2-3: a ``Popen`` that hangs does not hold ``close`` past its bounds."""
    real = rp.subprocess.Popen

    def slow(*a, **kw):
        time.sleep(2.0)
        return real(*a, **kw)

    monkeypatch.setattr(rp.subprocess, "Popen", slow)
    p = pool()
    time.sleep(0.3)
    t0 = time.monotonic()
    p.close(grace_s=0.0, join_s=0.05)
    assert time.monotonic() - t0 < 0.5
    p._starter.join(10)  # noqa: SLF001
    assert not p._starter.is_alive()  # noqa: SLF001
    assert all(proc.returncode is not None for proc in p._procs)  # noqa: SLF001 -- started late, reaped anyway


def _failing_thread(name_to_fail):
    real = threading.Thread

    class T(real):
        def start(self):
            if self.name == name_to_fail:
                raise RuntimeError("can't start new thread")
            return super().start()

    return T


def test_a_starter_thread_that_cannot_start_gives_the_pool_up_without_raising(monkeypatch):
    """Codex impl round 1 P2-4: the feed keeps its frame-by-frame read."""
    monkeypatch.setattr(rp.threading, "Thread", _failing_thread("read-pool-start"))
    p = rp.ReadPool(read_target=HELPERS).start()
    assert p.state == "broken" and p.reason == "start_failed:RuntimeError"
    with pytest.raises(rp.PoolUnavailable, match="start_failed"):
        p.read(["a"], "s", "B", None, None)
    p.close()


def test_a_receiver_that_cannot_start_leaves_no_thread_socket_or_child(monkeypatch):
    """Codex impl round 1 P2-5."""
    monkeypatch.setattr(rp.threading, "Thread", _failing_thread("read-pool-recv-0"))
    p = rp.ReadPool(read_target=HELPERS).start()
    assert _ready(p, timeout=20) == "broken" and p.reason == "start_failed:RuntimeError"
    procs = list(p._procs)  # noqa: SLF001
    assert len(procs) == 1
    procs[0].wait(timeout=10)  # broken is published before the reap finishes (impl r2 P2-5)
    child = p._children[0]  # noqa: SLF001
    assert child.conn.closed
    child.sender.join(2)
    assert not child.sender.is_alive()
    p.close()


def test_a_close_while_a_stall_is_given_up_still_ends_the_read_as_closed(pool, monkeypatch):
    """Codex impl round 2 P2-1."""
    p = pool(stall_s=1.0)
    assert _ready(p) == "ready"
    real_kill = p._kill_all  # noqa: SLF001

    def kill_and_close(join_s):
        p._closing.set()  # noqa: SLF001 -- close arrives while the stall is being given up
        real_kill(join_s)

    monkeypatch.setattr(p, "_kill_all", kill_and_close)
    with pytest.raises(rp.ReadPoolClosed):
        p.read([("stop",)], "s", "B", None, None)


def test_the_ready_deadline_is_checked_before_every_child_start(pool, monkeypatch):
    """Codex impl round 2 P2-2: a slow first start does not start the second past the deadline."""
    real = rp.subprocess.Popen
    calls = []

    def slow(*a, **kw):
        calls.append(1)
        time.sleep(0.3)
        return real(*a, **kw)

    monkeypatch.setattr(rp.subprocess, "Popen", slow)
    p = pool(ready_s=0.1)
    assert _ready(p, timeout=20) == "broken" and p.reason == "ready_timeout"
    assert len(calls) == 1
    for proc in p._procs:  # noqa: SLF001
        proc.wait(timeout=10)


def test_a_window_nobody_wants_any_more_holds_up_the_next_no_longer_than_its_children_read_it(pool):
    """docs/plans/2026-12-30-pallet-read-time.md: a look begun early and given up."""
    p = pool(workers=2)
    assert _ready(p) == "ready"
    t0 = time.monotonic()
    with pytest.raises(rp.ReadDropped):
        p.read([("sleep", 3.0, "a")], "s", "C", None, None, dropped=lambda: time.monotonic() - t0 > 0.2)
    assert time.monotonic() - t0 < 1.5
    got = p.read(["b", "c"], "s", "C", None, None)  # the late "a" is not taken for one of these
    assert [r["scene"] for r in got] == ["b", "c"] and p.state == "ready"


def test_a_pool_warmed_first_is_ready_and_reads(pool):
    p = pool(workers=1, warm_first=True)
    assert _ready(p) == "ready" and p.read(["a"], "s", "B", None, None)[0]["scene"] == "a"
