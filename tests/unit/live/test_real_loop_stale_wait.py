"""Refusal bundle 1, plan 2.4 (lead decision 4): a stale SLAM answer while driving is a wheels-zero wait of at most
5 s on the existing wait path -- the mission frozen, the travel charged, the timer from the first stale instant --
and past it the run ends on the SLAM link (``slam_stale_timeout``) unless an independent latch named the end first."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_slam_end as se

from real_loop_rig import MS, Rig
from test_real_autonomy_assembly import NOW, evidence


def run_until(r, cond, limit=6000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: {r.loop.records[-1]}")


def driving():
    r = Rig(frames=True, reloc=True, real_layer=True)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0)
    return r


def silence(r):
    """The SLAM link goes quiet: no reply from now on (the tick that sees the answer stale opens the wait)."""
    r.slam.auto = False
    run_until(r, lambda rec: r.loop._stale_wait is not None, 60)  # noqa: SLF001
    return r.loop._stale_wait  # noqa: SLF001


# --- the readiness order ---------------------------------------------------------------------------------------------
STALE = {"slam": lambda n: ra.SlamView("tracking", n - 10**9)}


def test_a_stale_answer_while_driving_is_a_wait_only_when_the_loop_allows_it():
    ev = evidence(**STALE)
    assert ra.auto_ready_refusal(NOW, "drive", ev) == "slam:stale"
    assert ra.auto_ready_refusal(NOW, "drive", ev, slam_wait=lambda: False) == "slam:stale"
    assert ra.auto_ready_refusal(NOW, "drive", ev, slam_wait=lambda: True) == "wait:slam_stale"
    assert ra.auto_ready_refusal(NOW, "submit", ev, slam_wait=lambda: True) == "slam:stale"  # a submit never waits
    none_ = evidence(slam=lambda n: ra.SlamView("tracking", None))  # no processed reply in the epoch: the latch
    assert ra.auto_ready_refusal(NOW, "drive", none_, slam_wait=lambda: True) == "slam:stale"


@pytest.mark.parametrize("over, why", [
    ({"slam": lambda n: ra.SlamView("holding", n - 10**9, 0.0, 2, 1.0)}, "slam:hold_not_this_missions"),
    ({"slam": lambda n: ra.SlamView("holding", n - 10**9, 1.5, 3, 1.0)}, "slam:hold_too_long"),
    ({**STALE, "snapshot": lambda n: ra.SnapshotView((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), n - 10**9, False, 4, 4)},
     "snapshot:scan_stale"),
    ({**STALE, "snapshot": lambda n: ra.SnapshotView((0.0, 0.0, 0.0), (0.1, 0.0, 0.0), n, False, 4, 4)},
     "wait:slam_stale"),  # the wait itself ranks ahead of the other waits
])
def test_independent_latches_rank_ahead_of_the_stale_wait(over, why):
    assert ra.auto_ready_refusal(NOW, "drive", evidence(**over), slam_wait=lambda: True) == why


# --- the wait on the loop --------------------------------------------------------------------------------------------
def test_a_quiet_link_while_driving_waits_with_wheels_zero_and_the_mission_frozen():
    r = driving()
    follows = []
    plain = r.core.follow
    r.core.follow = lambda *a, **k: follows.append(a[0]) or plain(*a, **k)
    w = silence(r)
    assert w["mission_id"] == r.core.commands.mission_id and w["epoch"] == r.loop.epoch
    assert w["deadline_ns"] - w["since_ns"] == int(5.0 * 1e9)
    phase = r.core.ms.phase
    n = len(follows)
    r.tick(60)  # 1.2 s of silence
    assert r.permit.state in (ra.READY, ra.DRIVING) and r.loop.fatal_source is None
    assert all(rec.branch != "emergency" for rec in r.loop.records[-60:])
    assert len(follows) == n and r.core.ms.phase == phase  # no follow, arrival or phase change
    assert r.loop._ready(r.now, "drive") == "wait:slam_stale"  # noqa: SLF001
    assert r.loop.book.confirmed is not None and r.loop.book.confirmed.speed_mps == 0.0  # the wait frame went out
    assert r.loop._stale_wait["since_ns"] == w["since_ns"]  # noqa: SLF001 -- one timer from the first stale instant


def test_a_reply_before_the_deadline_ends_the_wait_and_the_mission_goes_on():
    r = driving()
    seen = []
    r.loop.events = seen.append
    silence(r)
    r.tick(50)  # 1 s
    r.slam.auto = True
    run_until(r, lambda rec: r.loop._stale_wait is None, 60)  # noqa: SLF001
    rows = [(e["event"], e.get("why")) for e in seen if e.get("t") == "slam_stale_wait"]
    assert rows == [("start", None), ("end", "fresh")], rows
    assert r.loop.fatal_source is None and r.permit.state in (ra.READY, ra.DRIVING)
    run_until(r, lambda rec: r.loop.book.confirmed is not None and r.loop.book.confirmed.speed_mps != 0.0, 400)


def test_past_the_deadline_the_run_ends_on_the_slam_link_and_a_late_reply_undoes_nothing():
    r = driving()
    w = silence(r)
    while r.now + r.step_ns < w["deadline_ns"]:
        r.tick()
    assert r.loop.fatal_source is None
    r.slam.auto = True  # the reply comes in the very tick the deadline passes
    rec = r.tick()
    assert rec.branch == "emergency" and rec.reason == "source_fatal:slam_stale_timeout", rec
    assert r.loop.fatal_source == "slam_stale_timeout" and r.loop._stale_wait is None  # noqa: SLF001
    got = r.loop.slam_end_fields(r.now)
    assert got["class"] == "link" and got["reason"] == "slam_stale_timeout"
    r.loop.mark_fatal("link_stuck")  # a later cause never replaces the first
    assert r.loop.fatal_source == "slam_stale_timeout"
    assert se.end_line(got, {}) == se.LINE_RECOVERY  # no evidence passed: never the teleop line


def test_the_travel_charged_while_waiting_over_the_holds_limit_is_the_latch():
    r = driving()
    silence(r)
    x, y, yaw = r.odom_base()
    r.tracker.mode = "tracking"
    r.tracker.hold(odom_from_base=(x - ra.HOLD_MAX_M - 0.1, y, yaw))
    rec = r.tick()
    assert rec.branch == "emergency" and rec.reason == "slam:hold_too_long", rec
    assert r.loop.fatal_source is None
    assert [w["where"] for w in r.loop.warnings if w["kind"] == "slam_hold_too_long"] == ["stale_wait"]


def test_the_wait_asks_no_plan_and_releases_nothing():
    r = driving()
    calls = []
    plain_hold, plain_gate = r.core.job_hold, r.core.release_gate
    r.core.job_hold = lambda *a, **k: calls.append(("hold", k.get("adopt", True))) or plain_hold(*a, **k)
    r.core.release_gate = lambda *a, **k: calls.append(("gate", k.get("waiting", False))) or plain_gate(*a, **k)
    silence(r)
    calls.clear()
    r.tick(5)
    assert ("gate", True) in calls and ("gate", False) not in calls
    assert all(adopt is False for kind, adopt in calls if kind == "hold")
    assert r.loop._release_allowed(r.now) is False  # noqa: SLF001


def test_a_stop_discards_the_timer_and_a_stale_answer_off_authority_latches_as_before():
    r = driving()
    silence(r)
    r.loop.permit.state = ra.LATCHED  # an independent latch (or STOP / DISARM) took the authority
    r.loop._stale_wait_head(r.now)  # noqa: SLF001
    assert r.loop._stale_wait is None  # noqa: SLF001
    assert r.loop._stale_wait_eligible() is False  # noqa: SLF001
    stale = ra.auto_ready_refusal(NOW, "drive", evidence(**STALE), slam_wait=r.loop._stale_wait_eligible)  # noqa: SLF001
    assert stale == "slam:stale"
