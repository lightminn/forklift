"""Refusal bundle 1, plan 2.4 (lead decision 4): a stale SLAM answer while driving is a wheels-zero wait of at most
5 s on the existing wait path -- the mission frozen, the travel charged, the timer from the first stale instant --
and past it the run ends on the SLAM link (``slam_stale_timeout``) unless an independent latch named the end first."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_slam_end as se

from real_loop_rig import MS, Rig
from test_real_autonomy_assembly import NOW, evidence


@pytest.fixture(autouse=True)
def half_a_second(monkeypatch):
    """The rules here are tried at a limit of 0.5 s on the pose's age, whatever the run's is (1.0 s since 2026-12-28)."""
    monkeypatch.setattr(ra, "SLAM_MAX_AGE_S", 0.5)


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


# --- before the start (lead 2026-12-17, ws1 job 29826) ---------------------------------------------------------------
class HeldAnswers(dict):
    """The planner's answers kept back until ``held`` is cleared: the preparation lasts."""

    held = True

    def __contains__(self, key):
        return self.held or dict.__contains__(self, key)


def preparing():
    r = Rig(frames=True, reloc=True, real_layer=True)
    r.start()
    r.jobs.answers = HeldAnswers(r.jobs.answers)
    r.seen = []
    r.loop.events = r.seen.append
    r.submit()
    run_until(r, lambda rec: r.core.commands.status == "preparing", 60)
    r.tick(5)
    return r


def test_answers_back_after_1_5_s_in_the_preparation_and_the_mission_starts():
    r = preparing()
    w = silence(r)
    assert w["mission_id"] == r.core.commands.mission_id
    r.jobs.answers.held = False  # the plan is out: not adopted on an old pose
    r.tick(50)
    assert r.core.commands.status == "preparing" and r.permit.state == ra.OFF
    view = r.loop.real_status(r.now)["slam_wait"]
    assert view["limit_s"] == 5.0 and 0.9 < view["since_s"] < 1.2
    assert not [e for e in r.seen if e.get("t") == "frame_written" and e["kind"] in ("ARM", "DRIVE")]
    r.slam.auto = True
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0, 400)
    assert r.loop.fatal_source is None and r.loop.real_status(r.now)["slam_wait"] is None
    rows = [(e["event"], e.get("why")) for e in r.seen if e.get("t") == "slam_stale_wait"]
    assert rows == [("start", None), ("end", "fresh")], rows


def test_no_answer_for_5_s_in_the_preparation_ends_the_run_on_the_slam_link():
    r = preparing()
    w = silence(r)
    while r.now + r.step_ns < w["deadline_ns"]:
        r.tick()
    assert r.loop.fatal_source is None and r.core.commands.status == "preparing"
    rec = r.tick()
    assert rec.reason == "source_fatal:slam_stale_timeout", rec
    assert r.core.commands.status == "cancelled"
    assert not [e for e in r.seen if e.get("t") == "frame_written" and e["kind"] in ("ARM", "DRIVE")]


def test_no_arm_after_a_scan_silence_until_an_answer_of_a_newer_scan():
    """Codex impl review P2-1: the plan adopted, the scans silent and back, the answer still one from before them --
    the ARM went out on the pose's 0.5 s age alone."""
    r = preparing()
    r.jobs.answers.held = False
    run_until(r, lambda rec: r.core.commands.status == "running" and r.permit.state == ra.OFF, 60)
    r.slam.auto = False
    r.loop.real_layer.quiet_from_s = r.loop._t(r.now)  # noqa: SLF001 -- a silence ended: every answer so far is older
    r.tick(10)  # well inside the pose's 0.5 s
    assert r.core.commands.status == "running"
    assert not [e for e in r.seen if e.get("t") == "frame_written" and e["kind"] in ("ARM", "DRIVE")]
    r.slam.auto = True
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 400)
    assert r.loop.fatal_source is None


def test_a_stop_in_the_preparations_wait_ends_the_mission_at_once():
    r = preparing()
    silence(r)
    r.tick(10)
    r.say("stop")
    r.tick(3)
    assert r.core.commands.status not in ("accepted", "preparing", "running"), r.core.commands.status
    assert r.loop._stale_wait is None and r.loop.fatal_source is None  # noqa: SLF001


@pytest.mark.parametrize("how", ["stop", "lease"])
def test_a_stop_or_a_lost_operator_before_the_planning_map_ends_the_wait_and_starts_nothing(how):
    """Codex impl review P2-2: the accepted mission was left waiting, or ended as the SLAM's fault."""
    r = Rig(frames=True, reloc=True, real_layer=True)
    r.start()
    seen = []
    r.loop.events = seen.append
    r.loop._planning_ready = lambda: False  # noqa: SLF001 -- no planning grid yet
    r.submit()
    r.tick(5)
    assert r.core.commands.status == "accepted"
    silence(r)
    if how == "stop":
        r.say("stop")
    else:
        r.channels.disconnect("c1", "op")
        r.lease = None
    r.tick(2)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("idle", "prepare:stopped")
    assert r.permit.state == ra.OFF and r.loop._stale_wait is None  # noqa: SLF001
    r.tick(100)
    assert r.permit.state == ra.OFF and r.loop._stale_read is False, r.loop.records[-1]  # noqa: SLF001
    r.slam.auto = True
    r.tick(300)
    assert r.loop.fatal_source is None and r.loop._stale_read is False  # noqa: SLF001
    assert not [e for e in seen if e.get("t") == "frame_written" and e["kind"] in ("ARM", "DRIVE")]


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


# --- Codex impl round 1 ----------------------------------------------------------------------------------------------
def test_a_reply_received_after_the_deadline_in_a_tick_begun_before_it_does_not_end_the_wait():
    """P1-1: the wait ends on a processed reply's receipt before the deadline, not on the tick's start."""
    r = driving()
    w = silence(r)
    while r.now + 2 * r.step_ns < w["deadline_ns"]:
        r.tick()
    plain = r.slam.replies

    def late(now_ns):
        out = plain(now_ns)
        r.tick_cost_ns = 25 * MS  # the read returns past the deadline (the tick began 20 ms before it)
        return out

    r.slam.auto, r.slam.replies = True, late
    rec = r.tick()
    r.slam.replies, r.tick_cost_ns = plain, 0
    assert r.now < w["deadline_ns"] and rec.branch != "emergency"
    assert r.loop._stale_wait is not None  # noqa: SLF001 -- not ended by that reply
    rec = r.tick()
    assert rec.reason == "source_fatal:slam_stale_timeout", rec


def test_no_leg_is_asked_while_waiting():
    """P2-2: live_leg is not asked on the wait's pose."""
    r = driving()
    silence(r)
    asked = []
    plain = r.core.live_leg
    r.core.live_leg = lambda *a, **k: asked.append(a[0]) or plain(*a, **k)
    r.tick(10)
    assert asked == []


def test_the_grid_limit_still_runs_while_waiting_and_nothing_is_submitted():
    """P2-3: the grid wait's limit is a watch; only the ask waits."""
    from types import SimpleNamespace

    r = driving()
    silence(r)
    submitted = []
    t = r.loop._t(r.now)  # noqa: SLF001
    r.core.grid_need = SimpleNamespace(site="live_leg", newer_than=None, submit=lambda *a: submitted.append(a))
    r.core.grid_since = t - 1.0
    r.tick(3)
    assert submitted == [] and all(rec.branch != "emergency" for rec in r.loop.records[-3:])
    r.core.grid_since = t - r.core.GRID_WAIT_S - 1.0
    rec = r.tick()
    assert rec.branch == "emergency" and "grid_wait_timeout:live_leg" in (rec.reason or ""), rec
    assert submitted == []


def test_the_collection_judges_the_holds_expiry_before_the_wait():
    """P2-4: a hold over its limit at the collection asks for the relocalization (and warns) even while waiting."""
    r = driving()
    silence(r)
    x, y, yaw = r.odom_base()
    r.tracker.mode = "tracking"
    r.tracker.hold(odom_from_base=(x, y, yaw))
    r.tracker.hold_travel_m = ra.HOLD_MAX_M + 0.1
    assert r.loop._release_allowed(r.now) == "relocalize"  # noqa: SLF001
    assert [w["where"] for w in r.loop.warnings if w["kind"] == "slam_hold_too_long"] == ["collection"]


# --- Codex impl round 2 ----------------------------------------------------------------------------------------------
def test_a_reply_taken_into_the_tracker_after_the_deadline_does_not_end_the_wait():
    """P1: received before the deadline but taken in after it -- the instant compared is the take-in's."""
    r = driving()
    w = silence(r)
    while r.now + 2 * r.step_ns < w["deadline_ns"]:
        r.tick()
    plain = r.core.slam_replies

    def slow(*a, **k):
        out = plain(*a, **k)
        r.tick_cost_ns = 25 * MS  # the tracker's take-in returns past the deadline
        return out

    r.slam.auto, r.core.slam_replies = True, slow
    r.tick()
    r.core.slam_replies, r.tick_cost_ns = plain, 0
    assert r.loop._stale_wait is not None  # noqa: SLF001
    assert r.tick().reason == "source_fatal:slam_stale_timeout"


def test_the_plan_watch_runs_on_the_expiry_tick_first():
    """P2: a grid limit passing on the deadline's tick names the end, not the SLAM timeout."""
    from types import SimpleNamespace

    r = driving()
    w = silence(r)
    while r.now + r.step_ns < w["deadline_ns"]:
        r.tick()
    r.core.grid_need = SimpleNamespace(site="live_leg", newer_than=None, submit=lambda *a: None)
    r.core.grid_since = r.loop._t(r.now) - r.core.GRID_WAIT_S - 1.0  # noqa: SLF001
    rec = r.tick()
    assert rec.branch == "emergency" and "grid_wait_timeout:live_leg" in rec.reason, rec
    assert r.loop.fatal_source is None


def test_the_missions_timers_stay_frozen_when_an_independent_latch_lands_while_waiting():
    """P2: no lift-and-timers step on a waiting tick, whatever the readiness says."""
    from dataclasses import replace

    r = driving()
    silence(r)
    stepped = []
    plain = r.core.lift_and_timers
    r.core.lift_and_timers = lambda *a, **k: stepped.append(a[0]) or plain(*a, **k)
    ev = r.loop.evidence
    r.loop.evidence = replace(ev, snapshot=lambda n: ra.SnapshotView((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), n - 10**9,
                                                                    False, 0, 0))
    r.tick()
    assert stepped == []


def test_an_emergency_from_the_tick_head_still_ends_the_waits_record():
    """P3: a source fatal at the head (no control tick) closes the wait with its end row."""
    r = driving()
    seen = []
    r.loop.events = seen.append
    silence(r)
    r.loop.mark_fatal("scan:OSError:gone")
    r.tick()
    rows = [(e["event"], e.get("why")) for e in seen if e.get("t") == "slam_stale_wait"]
    assert rows[-1][0] == "end" and rows[-1][1].startswith("emergency:"), rows
    assert r.loop._stale_wait is None  # noqa: SLF001


# --- Codex impl round 3 ----------------------------------------------------------------------------------------------
def _to_expiry(r, w):
    while r.now + r.step_ns < w["deadline_ns"]:
        r.tick()


def test_a_stop_queued_in_the_expiry_tick_is_judged_before_the_slam_timeout():
    """P2-2: a STOP that came after the tick's batch ends the run as a stop, not as the SLAM link."""
    r = driving()
    w = silence(r)
    _to_expiry(r, w)
    plain = r.slam.replies
    r.slam.replies = lambda now_ns: (r.say("stop"), plain(now_ns))[1]
    rec = r.tick()
    r.slam.replies = plain
    # the send's gate takes the STOP queued since the batch (first_byte:emergency_event), as on any tick
    assert rec.reason == "first_byte:emergency_event" and r.loop.fatal_source is None, rec
    r.tick(3)
    assert r.loop.fatal_source is None and r.loop._stale_wait is None  # noqa: SLF001


def test_the_timeout_ticks_collection_releases_no_hold():
    """P2-1: the wait's end (by the timeout) still refuses a release in that tick's collection."""
    r = driving()
    w = silence(r)
    _to_expiry(r, w)
    rec = r.tick()
    assert rec.reason == "source_fatal:slam_stale_timeout"
    assert r.loop._stale_wait is None and r.loop._release_allowed(r.now) is False  # noqa: SLF001


def test_the_closing_ends_the_waits_record():
    """P3: a signal's closing (no emergency) closes the wait with its end row."""
    r = driving()
    seen = []
    r.loop.events = seen.append
    silence(r)
    r.loop.begin_closing(r.now, "signal")
    rows = [(e["event"], e.get("why")) for e in seen if e.get("t") == "slam_stale_wait"]
    assert rows[-1] == ("end", "closing:signal") and r.loop._stale_wait is None  # noqa: SLF001


# --- Codex impl round 4 ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("event", ["disconnect", "stop_during_readiness"])
def test_an_authority_change_up_to_the_decision_defers_the_slam_timeout(event):
    """P2: a connection change in the expiry tick's SLAM read, or a STOP while its last readiness is read, is taken
    before the SLAM end (the decision under the channels' lock, as a write)."""
    r = driving()
    w = silence(r)
    _to_expiry(r, w)
    if event == "disconnect":
        plain = r.slam.replies
        r.slam.replies = lambda now_ns: (r.channels.disconnect("c1", "op"), plain(now_ns))[1]
    else:
        plain = r.loop._ready  # noqa: SLF001

        def ready(*a, **k):
            if r.loop._stale_wait is not None and r.now >= w["deadline_ns"]:  # noqa: SLF001
                r.say("stop")
            return plain(*a, **k)
        r.loop._ready = ready  # noqa: SLF001
    rec = r.tick()
    if event == "disconnect":
        r.slam.replies = plain
    else:
        r.loop._ready = plain  # noqa: SLF001
    assert rec.reason != "source_fatal:slam_stale_timeout" and r.loop.fatal_source is None, rec
    r.tick(3)
    assert r.loop.fatal_source is None


def test_the_end_row_is_never_before_the_start_row():
    """P3: the end row at the instant it ended."""
    r = driving()
    seen = []
    r.loop.events = seen.append
    silence(r)
    r.loop.begin_closing(r.now - 5 * MS, "signal")  # an end instant handed in earlier than the clock
    start = next(e for e in seen if e.get("t") == "slam_stale_wait" and e["event"] == "start")
    end = [e for e in seen if e.get("t") == "slam_stale_wait" and e["event"] == "end"][-1]
    assert end["ns"] >= start["ns"]


# --- Codex impl round 5 ----------------------------------------------------------------------------------------------
def test_a_measurement_gone_stale_by_the_decision_names_the_end():
    """P2: the time-bound protections at the decision's clock, not the tick's start."""
    from types import SimpleNamespace

    r = driving()
    w = silence(r)
    _to_expiry(r, w)
    plain = r.loop.host.health
    tick_ns = r.now + r.step_ns
    r.loop.host.health = lambda ns: SimpleNamespace(fresh=False) if ns > tick_ns else plain(ns)
    r.tick_cost_ns = 5 * MS
    rec = r.tick()
    r.loop.host.health, r.tick_cost_ns = plain, 0
    assert rec.reason == "measurement_stale" and r.loop.fatal_source is None, rec


# --- Codex impl round 6 ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("event", ["stop", "lease"])
def test_an_event_or_lease_end_during_the_final_checks_defers_the_slam_timeout(event):
    """P2: the serial and the lease compared again after the protections ran (as send_boundary)."""
    r = driving()
    w = silence(r)
    _to_expiry(r, w)
    loop = r.loop
    plain_latch, plain_lease = loop._stale_end_latch, loop._lease_valid  # noqa: SLF001
    calls = []

    def latch(*a):
        out = plain_latch(*a)
        calls.append("latch")
        if event == "stop":
            r.say("stop")
        return out

    loop._stale_end_latch = latch  # noqa: SLF001
    if event == "lease":
        loop._lease_valid = lambda ns: plain_lease(ns) and not calls  # noqa: SLF001 -- runs out during the checks
    rec = r.tick()
    loop._stale_end_latch, loop._lease_valid = plain_latch, plain_lease  # noqa: SLF001
    assert calls == ["latch"]
    assert rec.reason != "source_fatal:slam_stale_timeout" and loop.fatal_source is None, rec


def test_the_decision_reads_the_imu_first_and_judges_on_the_clock_after_it():
    """Rounds 6-7 P2: the IMU samples up to the decision are pulled first; the measurement is judged on the clock
    after that read; an IMU read that cannot judge its newest is no latch (the 5 s bound still ends the run)."""
    from types import SimpleNamespace

    r = driving()
    w = silence(r)
    _to_expiry(r, w)
    pulls, judged = [], []
    r.loop.imu_watch = type("W", (), {"judge": lambda self, ns: judged.append(ns)})()

    def pull(*a):
        pulls.append(a)
        r.tick_cost_ns = 5 * MS  # the read itself takes time
        r.loop.imu_backlog, r.loop.imu_gen_unknown = False, True
    r.loop._pull_imu = pull  # noqa: SLF001
    plain = r.loop.host.health
    r.loop.host.health = lambda ns: SimpleNamespace(fresh=False) if ns > r.now else plain(ns)
    assert r.loop._stale_end_latch(r.now) == "measurement_stale" and pulls  # noqa: SLF001
    r.loop.host.health = plain
    assert r.loop._stale_end_latch(r.now) is None and judged == [r.now + 5 * MS]  # noqa: SLF001
    r.tick_cost_ns = 0


# --- Codex impl round 8 ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("end", ["signal", "deadline"])
def test_the_runs_own_end_reached_during_the_final_checks_defers_the_slam_timeout(end):
    """P2 (round 9 P3: both ends on the whole control path): the run's stop flag or deadline reached while the checks
    ran -- no fatal source, no SLAM end; the run's stop_reason names that end."""
    r = driving()
    w = silence(r)
    _to_expiry(r, w)
    loop = r.loop
    plain = loop._stale_end_latch  # noqa: SLF001
    loop.operating, loop.run_deadline_ns = True, None
    flag = []
    loop.run_stopping = lambda: bool(flag)

    def latch(*a):
        out = plain(*a)
        if end == "signal":
            flag.append(1)
        else:
            loop.run_deadline_ns = int(loop.clock())
        return out

    loop._stale_end_latch = latch  # noqa: SLF001
    now = r.now + r.step_ns
    loop._control_and_output(now, loop._t(now), r.loop.records[-1])  # noqa: SLF001
    assert loop.fatal_source is None and loop.slam_end_fields(now) is None
    assert loop._stale_wait is not None and loop._run_ending(int(loop.clock()))  # noqa: SLF001
