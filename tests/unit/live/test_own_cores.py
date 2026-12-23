"""The operating run has two of the truck computer's six cores, what it starts the other four (truck 2026-12-23)."""
import os
import threading
import time

import pytest

from forklift_core import own_cores as oc


@pytest.fixture
def six(monkeypatch):
    """This computer's own cores in place of the truck's six: the first one the run's. Given back afterwards."""
    had = os.sched_getaffinity(0)
    if len(had) < 2:
        pytest.skip("one core")
    monkeypatch.setattr(oc, "ALL", frozenset(had))
    monkeypatch.setattr(oc, "RUN", frozenset([min(had)]))
    monkeypatch.setattr(oc, "_whole", lambda: frozenset(had))
    monkeypatch.setattr(oc, "_took", False)
    yield frozenset(had)
    for tid in os.listdir("/proc/self/task"):
        try:
            os.sched_setaffinity(int(tid), had)
        except OSError:
            continue


def _cores(pid):
    return frozenset(os.sched_getaffinity(pid))


def test_every_thread_of_the_run_goes_and_a_later_one_with_it(six):
    out, go = {}, threading.Event()

    def look(name):
        go.wait(10)
        out[name] = _cores(0)

    before = threading.Thread(target=look, args=("before",))
    before.start()
    assert oc.take() == sorted(oc.RUN)
    later = threading.Thread(target=look, args=("later",))
    later.start()
    go.set()
    before.join(10), later.join(10)
    assert out == {"before": oc.RUN, "later": oc.RUN} and _cores(0) == oc.RUN
    with oc.elsewhere():
        assert _cores(0) == six - oc.RUN
    assert _cores(0) == oc.RUN
    assert oc.others_text() == ",".join(str(c) for c in sorted(six - oc.RUN))
    oc.give_back()
    assert _cores(0) == six and oc.others_text() is None


def test_the_readers_the_planner_and_the_depth_check_run_on_the_other_cores(six):
    from forklift_core.live import insert_depth_real as idr
    from forklift_core.live import read_pool as rp
    from forklift_core.planning.plan_worker import PlanWorker

    oc.take()
    pool, planner, depth = rp.ReadPool(workers=2, read_target="read_pool_helpers:read").start(), PlanWorker(), idr.MatchWorker()
    try:
        depth.start()
        end = time.monotonic() + 60
        while pool.state == "starting" and time.monotonic() < end:
            time.sleep(0.05)
        pids = [p.pid for p in pool._procs] + [planner.proc.pid] + list(depth._ex._processes)
        assert len(pids) == 4 and {_cores(p) for p in pids} == {six - oc.RUN}
        assert _cores(0) == oc.RUN
    finally:
        pool.close(), planner.close(), depth.close()


@pytest.mark.parametrize("whole, now", [(12, range(12)), (6, range(4)), (12, range(6))])
def test_another_computer_or_a_share_of_one_is_left_alone(monkeypatch, whole, now):
    put = []
    monkeypatch.setattr(oc.os, "cpu_count", lambda: whole)
    monkeypatch.setattr(oc.os, "sched_getaffinity", lambda tid: set(now))
    monkeypatch.setattr(oc.os, "sched_setaffinity", lambda tid, cores: put.append(cores))
    assert oc.take() is None and oc.others_text() is None
    with oc.elsewhere():
        pass
    assert put == []


def test_a_start_already_held_to_the_runs_cores_is_left_alone(monkeypatch):
    """Codex round 1: a service allowed cores 1,2 only took nothing, yet its children were sent to cores it has not."""
    put = []
    monkeypatch.setattr(oc, "_took", False)
    monkeypatch.setattr(oc.os, "cpu_count", lambda: 6)
    monkeypatch.setattr(oc.os, "sched_getaffinity", lambda tid: {1, 2})
    monkeypatch.setattr(oc.os, "sched_setaffinity", lambda tid, cores: put.append(cores))
    assert oc.take() is None and oc.others_text() is None
    with oc.elsewhere():
        pass
    assert put == []


def test_cores_that_may_not_be_set_are_left_as_they_were(six, monkeypatch):
    """Codex round 2: a computer that forbids it (EPERM) started before; it still does, undivided."""
    put, real = [], os.sched_setaffinity

    def forbidden(tid, cores):
        put.append((tid, frozenset(cores)))
        if len(put) == 2:
            raise PermissionError(1, "not permitted")
        real(tid, cores)

    monkeypatch.setattr(oc.os, "sched_setaffinity", forbidden)
    monkeypatch.setattr(oc.os, "listdir", lambda path: [str(os.getpid()), str(os.getpid())])
    assert oc.take() is None and oc.others_text() is None
    assert _cores(0) == six  # the thread already moved is back


def test_a_core_gone_after_the_split_keeps_later_children_off_the_runs(six, monkeypatch):
    oc.take()
    monkeypatch.setattr(oc, "_whole", lambda: frozenset(sorted(six)[:-1]))
    with oc.elsewhere():
        assert _cores(0) == six - oc.RUN


def test_the_bridges_cores_are_a_setting(six):
    """Where SLAM goes was not measured on the truck: any core, or the named ones, without a change of code."""
    assert oc.slam_text("others") is None  # nothing taken on this computer: no core named
    oc.take()
    assert oc.slam_text("others") == oc.others_text() and oc.slam_text("any") is None and oc.slam_text("3,4") == "3,4"
    for bad in ("", "3-4", "a", "3,,4", "3, 4"):
        with pytest.raises(ValueError):
            oc.slam_text(bad)


def test_the_bridges_container_has_the_other_cores_and_still_no_more_than_two_of_them():
    from pathlib import Path

    from forklift_core.live import real_slam_launch as rsl

    kw = dict(cli=["docker"], name="n", label="l", image_id="i", laser="x", repo=Path("/r"), bundle=Path("/b"),
              params=Path("/p"), sock_dir=Path("/s"), out=Path("/o"))
    argv = rsl.create_argv(**kw, cpus="2", cpuset="0,3,4,5")
    assert argv[argv.index("--cpuset-cpus") + 1] == "0,3,4,5" and argv[argv.index("--cpus") + 1] == "2"
    assert "--cpus" not in rsl.create_argv(**kw, cpus=None, cpuset="7") and "--cpuset-cpus" not in rsl.create_argv(**kw, cpus="2", cpuset=None)
