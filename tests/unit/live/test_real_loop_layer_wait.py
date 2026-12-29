"""docs/plans/2026-12-18-layer-compute-late.md: an obstacle map that comes late stands the truck as before; past a second
the mission is kept and waits on the slow program's hold (its raise of sunk forks, its evidence, its clock), and only
ten seconds end it. Before the ARM nothing moves: it waits the same ten seconds."""

import pytest

from forklift_core.live import real_autonomy as ra

from real_loop_rig import Rig
from test_real_loop_layer import run_until as run_until_
from test_real_loop_operator_wait import at, back, cut, drives, resume, run_until, seconds, sink, still
from test_real_loop_scan_wait import slow_take
from test_real_loop_slow_hold import slow


def held(r, on=True):
    """The map's computations held back from here (a busy computer), or let go."""
    if not hasattr(r.layer.worker, "slow"):
        r.layer.worker.__class__ = type("Slow", (type(r.layer.worker),), {"take": slow_take})
    r.layer.worker.slow = on


def late_at(phase):
    r = at(phase)
    r.layer.overdue_end_s = 10.0  # config/real/obstacle_layer.yaml
    held(r)
    return r


def holds(r):
    return [e for e in r.rows if e.get("t") == "slow_hold"]


@pytest.mark.parametrize("phase", ["approach", "insert", "transport"])
def test_a_map_three_seconds_late_stands_the_truck_and_the_mission_goes_on(phase):
    r = late_at(phase)
    mission, sent = r.core.commands.mission_id, len(r.transport.sent)
    seconds(r, 3.0)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running", r.loop.records[-1]
    assert (holds(r)[-1]["event"], holds(r)[-1]["why_held"]) == ("start", "layer_overdue")
    assert all(still(m) for m in drives(r, sent + 25))  # from half a second on, the hold's frames included
    held(r, False)
    run_until(r, lambda rec: holds(r)[-1]["event"] == "end", 400)
    assert holds(r)[-1]["why"] == "resumed" and r.core.commands.mission_id == mission
    run_until(r, lambda rec: r.core.commands.status == "idle")
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def test_a_map_late_for_less_than_a_second_opens_no_hold():
    r = late_at("transport")
    seconds(r, 0.9)
    held(r, False)
    seconds(r, 2.0)
    assert holds(r) == [] and r.core.commands.status == "running"


def test_ten_seconds_without_a_map_disarm_the_truck_and_it_goes_on_with_the_next_one():
    r = late_at("transport")
    seconds(r, 10.0)
    assert r.core.commands.status == "running"
    seconds(r, 0.6)  # the first 0.1-0.4 s were not late yet
    assert r.core.commands.status == "running" and r.permit.rearming and not r.loop.kept_for_person
    assert any(x.reason == "layer_latency_exceeded" and x.branch == "emergency" for x in r.loop.records[-40:])
    seconds(r, 25.0)
    held(r, False)
    run_until(r, lambda rec: r.core.commands.status == "idle")
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def test_a_map_late_again_and_again_is_told_and_the_truck_goes_on():
    r = late_at("transport")
    r.loop.SLOW_HOLDS_MAX = 3  # the rule itself, in a transport of the rig's length
    r.loop.SLOW_PROGRESS_M = 99.0  # as a truck that gets nowhere
    for k in range(3):
        assert r.core.commands.status == "running", k
        held(r)
        seconds(r, 2.0)
        held(r, False)
        seconds(r, 1.0)
    assert not r.loop.kept_for_person and r.permit.state == ra.DRIVING
    assert len([w for w in r.loop.warnings if w["kind"] == "computer_too_slow"]) == 1


@pytest.mark.parametrize("sank_at_s", [0.5, 1.6])
def test_forks_that_sank_in_the_wait_are_raised_before_the_wheels_turn(sank_at_s):
    """Codex P1: on the plain wait the first frame after it raised the forks and turned the wheels together. In its
    second round: so did forks that sank in the first second, before the hold is opened."""
    r = late_at("transport")
    was = r.loop._measured_lift()  # noqa: SLF001
    seconds(r, sank_at_s)
    sink(r, 0.012)
    seconds(r, 2.6 - sank_at_s)
    assert holds(r)[-1]["event"] == "start"
    sent = len(r.transport.sent)
    held(r, False)
    run_until(r, lambda rec: holds(r)[-1]["event"] == "end", 400)
    run_until(r, lambda rec: not all(still(m) for m in drives(r, sent)), 800)
    assert r.loop._measured_lift() >= was - r.core.LIFT_REACH_M - 1e-6  # noqa: SLF001 -- back up before the first turn


@pytest.mark.parametrize("other", ["operator", "slow"])
def test_another_wait_begun_while_the_map_is_late_raises_the_forks_to_the_same_height(other):
    """Codex round 3: the other wait took the sunk height as its own."""
    r = late_at("transport")
    was = r.loop._measured_lift()  # noqa: SLF001
    seconds(r, 0.48)
    sink(r, 0.012)
    seconds(r, 0.12)
    cut(r) if other == "operator" else slow(r)
    seconds(r, 1.0)
    sent = len(r.transport.sent)
    held(r, False)
    if other == "operator":
        back(r)
        seconds(r, 0.5)
        resume(r)
    run_until(r, lambda rec: not all(still(m) for m in drives(r, sent)), 1500)
    assert r.loop._measured_lift() >= was - r.core.LIFT_REACH_M - 1e-6  # noqa: SLF001


def test_before_the_arm_a_late_map_is_waited_for_and_the_mission_starts():
    r = Rig(frames=True, operator=[(1, "confirm")], real_layer=True)
    r.layer.overdue_end_s = 10.0
    r.start()
    r.tick(40)
    r.submit()
    run_until_(r, lambda rec: r.core.commands.status in ("accepted", "preparing"), 60)
    held(r)  # the mission's first planning map is the long one
    r.tick(250)  # 5 s
    assert r.permit.state == ra.OFF and r.core.commands.status in ("accepted", "preparing"), r.core.commands.end_reason
    view = r.loop.real_status(r.now)["layer_wait"]
    assert view["limit_s"] == 10.0 and 3.0 < view["since_s"] < 5.1 and view["scans"] is True
    held(r, False)
    run_until_(r, lambda rec: r.permit.state == ra.DRIVING)
    assert r.loop.real_status(r.now)["layer_wait"] is None


def test_the_wait_tells_the_scans_that_stopped_from_the_map_that_is_late():
    r = late_at("transport")
    seconds(r, 2.0)
    assert r.loop.real_status(r.now)["layer_wait"]["scans"] is True
    r.scan_on = False
    seconds(r, 1.5)
    assert r.loop.real_status(r.now)["layer_wait"]["scans"] is False


def test_a_threads_computation_is_timed_and_told_once():
    from forklift_core.live.real_layer import ThreadWorker
    import time

    w = ThreadWorker()
    job = {"key": 1}
    w.submit(job, lambda j: time.sleep(0.02) or {})
    for _ in range(200):
        if (got := w.take()):
            break
        time.sleep(0.005)
    w.close()
    assert 0.015 < got[0][0]["compute_s"] < 0.5


def test_each_computation_is_a_row_with_whether_it_planned():
    r = at("transport")
    plain = type(r.layer.worker).take

    def timed(self):
        out = plain(self)
        for job, _ in out:
            job["compute_s"] = 0.031
        return out

    r.layer.worker.__class__ = type("Timed", (type(r.layer.worker),), {"take": timed})
    n = len(r.rows)
    seconds(r, 1.0)
    rows = [e for e in r.rows[n:] if e.get("t") == "layer_compute"]
    assert len(rows) >= 5 and {e["ms"] for e in rows} == {31.0} and {e["planning"] for e in rows} <= {True, False}
    first = [e["first_use_ms"] for e in rows if e["first_use_ms"] is not None]
    assert first and all(0.0 <= v < 200.0 for v in first)
    assert len(first) == len({e["scan_id"] for e in rows if e["first_use_ms"] is not None})  # once for each scan
