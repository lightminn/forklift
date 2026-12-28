"""docs/plans/2026-12-17-short-stall-hold.md: three slow ticks in a row while driving stand the truck armed; it goes on
by itself on a pose and a map from after them, and only a program that keeps being slow ends the mission."""

import math

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_run import RUN_STATE_DELAY_S

import real_loop_rig as rig
from real_loop_rig import MS
from test_real_loop_operator_wait import STAGES, at, carrying, cut, drives, run_until, seconds, sink, still


def slow(r, ms=70, n=3):
    """``n`` ticks started ``ms`` after the one before; then the 20 ms ones again."""
    step, r.step_ns = r.step_ns, int(ms * MS)
    rec = r.tick(n)
    r.step_ns = step
    return rec


def told(r):
    return [w for w in r.rows if w.get("t") == "warning" and w["kind"] == "computer_too_slow"]


def rows(r):
    return [e for e in r.rows if e.get("t") == "slow_hold"]


@pytest.mark.parametrize("phase", STAGES)
@pytest.mark.parametrize("ms", [40, 60])
def test_every_second_start_missed_is_no_stand(monkeypatch, phase, ms):
    """The truck, 2026-12-28 (op1): a tick's work of 21-26 ms misses one 20 ms start, so the next is 40 ms on: a
    start always comes on the run's 20 ms grid.
    Three of those in a row stood it 0.5 s, over and over, until computer_too_slow 13 s into the first operating run; and one
    of 60 ms did, 178 times in the round trip of 20:52."""
    monkeypatch.setattr(rig, "STATE_DELAY_S", RUN_STATE_DELAY_S)
    r = at(phase)
    sent, was = len(r.transport.sent), r.loop.odom_travel
    r.tick_cost_ns = 23 * MS
    if ms == 40:
        slow(r, ms=ms, n=20)
    else:  # one now and then, as there (87 of 12548): a scan it falls into is not placed, so not in every one
        for _ in range(2):
            slow(r, ms=ms, n=1)
            r.tick(20)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running", r.loop.records[-1]
    assert not rows(r) and not [w for w in r.rows if w.get("t") == "warning" and w["kind"] == "loop_slow"]
    assert "wait:loop_slow" not in {rec.reason for rec in r.loop.records} and len(drives(r, sent)) >= 15
    if phase not in ("lift", "lower"):  # those stand on their wheels
        # after 60 ms the scan it fell into is in no map: about 0.25 s of ``layer_overdue``
        n, way = (10, 0.01) if ms == 40 else (5, 0.003)
        assert sum(not still(m) for m in drives(r, sent)) >= n and r.loop.odom_travel - was > way, phase


def costly(r, ms, n=1):
    """``n`` ticks whose own work takes ``ms``, each on the 20 ms grid after it, then the quick ones again."""
    cost, r.tick_cost_ns = r.tick_cost_ns, int(ms * MS)
    rec = r.tick(n)
    r.tick_cost_ns = cost
    return rec


def rolling(phase):
    r, n = at(phase), 0
    while n < 15:  # ticks in a row whose DRIVE moves
        r.tick()
        n = n + 1 if r.loop._moving_out is not None else 0  # noqa: SLF001
    return r


@pytest.mark.parametrize("phase", ["approach", "insert", "transport", "withdraw"])
def test_a_tick_too_slow_for_its_frame_leaves_the_last_one_to_act_on(phase):
    """The truck, 2026-12-28: 21 % of its driving ticks (26 to 45 ms of work) sent a zero, and the wheels were braked each time."""
    r = rolling(phase)
    sent = len(r.transport.sent)
    for _ in range(5):
        rec = costly(r, 38)
        assert (rec.branch, rec.reason, rec.seqs) == ("auto", "tick_slow_carried", [])
        assert r.tick().branch == "auto"
    out = drives(r, sent)
    assert len(out) == 5 and not any(still(m) for m in out) and r.permit.state == ra.DRIVING and not rows(r)


@pytest.mark.parametrize("ms", [24, 28, 33])
def test_a_tick_of_the_trucks_usual_length_sends_its_own_frame(ms):
    """28 % of the truck's moving frames of 2026-12-28 were refused for coming 25 ms or more after their tick began."""
    r = rolling("transport")
    sent, was = len(r.transport.sent), r.loop.odom_travel
    r.step_ns = 40 * MS
    costly(r, ms, n=20)
    out = drives(r, sent)
    assert len(out) == 20 and not any(still(m) for m in out) and r.loop.odom_travel - was > 0.06


def test_a_last_command_grown_old_is_not_leaned_on():
    r = rolling("transport")
    sent = len(r.transport.sent)
    got = [costly(r, 38).reason for _ in range(6)]
    n = got.index("tick_slow")
    assert set(got[:n]) == {"tick_slow_carried"} and 1 <= n <= 4, got  # 80 ms from its decision
    assert still(drives(r, sent)[0])  # then the zero, before the board's own 150 ms end it


def test_a_slow_tick_that_would_slow_down_or_stand_sends_its_zero():
    r = rolling("transport")
    last = r.loop._moving_out  # noqa: SLF001
    assert last is not None and r.loop._acts_on(r.now, last[1])  # noqa: SLF001
    for speed in (0.0, -last[1], last[1] * 0.5):
        assert not r.loop._acts_on(r.now, speed), speed  # noqa: SLF001
    r.loop._moving_out = (last[0], last[1], ("another", last[2][1]))  # noqa: SLF001
    assert not r.loop._acts_on(r.now, last[1])  # noqa: SLF001


@pytest.mark.parametrize("phase", STAGES)
def test_three_slow_ticks_stand_the_truck_and_the_stage_goes_on(phase):
    r = at(phase)
    lift, sent = r.core.ms.lift_command, len(r.transport.sent)
    slow(r)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running", r.loop.records[-1]
    start = rows(r)[-1]
    assert (start["event"], start["phase"], start["in_window"]) == ("start", phase, 1)
    r.slam.auto = False  # before the next tick: a pose of that very tick is newer than the slow ones, and enough to go on
    r.tick()
    seconds(r, 0.3)
    assert len(drives(r, sent)) > 10 and all(still(m) for m in drives(r, sent + 2)), phase  # from the third slow tick on
    assert abs(r.core.ms.lift_command - lift) < 0.02 and r.core.ms.phase == phase
    assert r.loop.real_status(r.now)["slow_hold"]["in_window"] == 1
    r.slam.auto = True
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    end = rows(r)[-1]
    assert end["why"] == "resumed" and [start["time"], end["time"]] in r.core.commands.waits
    assert r.loop.real_status(r.now)["slow_hold"] is None
    run_until(r, lambda rec: r.core.commands.status == "idle")
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason
    assert [w["count"] for w in r.rows if w.get("t") == "warning" and w["kind"] == "loop_slow"] == [1]


def test_it_goes_on_only_on_a_pose_and_a_map_of_after_the_slow_ticks():
    r = at("transport")
    plain, asked = r.loop._evidence_after, []  # noqa: SLF001 -- the rule itself: test_real_loop_operator_wait.py
    r.loop._evidence_after = lambda ns: asked.append(ns) or False  # noqa: SLF001
    slow(r)
    sent, at_ns = len(r.transport.sent), r.now
    seconds(r, 1.0)
    assert rows(r)[-1]["event"] == "start" and all(still(m) for m in drives(r, sent)) and set(asked) == {at_ns}
    r.loop._evidence_after = plain  # noqa: SLF001
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 100)
    assert rows(r)[-1]["why"] == "resumed"


def test_ten_seconds_without_going_on_keep_the_mission_for_a_person():
    r = at("transport")
    r.loop._evidence_after = lambda ns: False  # noqa: SLF001
    slow(r)
    seconds(r, 9.9)
    assert r.core.commands.status == "running"
    seconds(r, 0.2)
    assert r.core.commands.status == "running" and rows(r)[-1]["why"] == "kept" and r.loop.kept_for_person
    assert r.permit.state == ra.REARMING


def test_slow_again_while_standing_waits_for_newer_evidence_and_gives_no_more_time():
    r = at("transport")
    slow(r)
    first = rows(r)[-1]["time"]
    slow(r)
    assert [e["event"] for e in rows(r)] == ["start", "again"] and rows(r)[-1]["in_window"] == 1  # one hold, one time
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert [first, rows(r)[-1]["time"]] in r.core.commands.waits


@pytest.mark.parametrize("every_s, ends", [(2.0, True), (3.0, False)])
def test_the_tenth_time_in_a_minute_is_told_and_the_truck_goes_on(every_s, ends):
    """No person makes the computer faster: it called four times in one insertion (2026-12-28), each press lasting 10-15 s."""
    r = at("transport")
    r.loop.SLOW_HOLDS_MAX = 3  # the rule itself, in a transport of the rig's length
    r.loop.SLOW_HOLDS_WINDOW_S = 5.0  # all three within the rig's short transport: a next phase is getting on
    r.loop.SLOW_PROGRESS_M = 99.0  # as a truck that gets nowhere
    for k in range(3):
        assert r.core.commands.status == "running", k
        slow(r)
        if k < 2:
            seconds(r, every_s)
    assert r.core.ms.phase == "transport"
    assert r.core.commands.status == "running" and not r.loop.kept_for_person
    assert len(told(r)) == int(ends)
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed"


def test_a_truck_that_goes_on_between_its_stands_is_not_given_to_a_person():
    """2026-12-24: the tenth late map in a minute stopped a carrying truck that had gone on after each of the nine."""
    r = at("transport")
    r.loop.SLOW_HOLDS_MAX = 3
    for k in range(6):
        slow(r)
        run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
        seconds(r, 2.0)
        assert r.core.commands.status == "running" and not told(r), k
    assert max(e["in_window"] for e in rows(r)) >= 6  # each still counted and shown


def test_a_truck_that_gets_nowhere_over_its_stands_is_told():
    r = at("transport")
    r.loop.SLOW_HOLDS_MAX = 3
    for k in range(3):
        assert not told(r), k
        slow(r)
        run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert len(told(r)) == 1 and not r.loop.kept_for_person


@pytest.mark.parametrize("before, lifted, stuck", [(0, 0.0, True), (0, 0.045, False), (1, 0.0, True)])
def test_what_counts_as_getting_on_over_the_last_stands(monkeypatch, before, lifted, stuck):
    """The forks that rise are (the first stands of a lift, no wheel turns); a way driven before the last ten stands is not."""
    r = at("transport")
    n, lift = r.loop.SLOW_HOLDS_MAX, r.loop._slow_lift()
    now, height = r.now, {"m": lift}
    monkeypatch.setattr(r.loop, "_slow_lift", lambda: height["m"])
    for k in range(before):
        r.loop._slow_count(now + k)
        r.loop.odom_travel += 0.06
    for k in range(n):
        height["m"] = lift + lifted * k / (n - 1)
        r.loop._slow_count(now + int((1 + 4 * k) * 1e9))
    assert r.loop._slow_stuck() is stuck


def test_the_shipped_numbers():
    from forklift_core.live.real_loop import RealLoop

    assert (RealLoop.SLOW_HOLDS_MAX, RealLoop.SLOW_HOLDS_WINDOW_S, RealLoop.SLOW_HOLD_S,
            RealLoop.SLOW_PROGRESS_M, RealLoop.SLOW_PROGRESS_LIFT_M) == (10, 60.0, 10.0, 0.05, 0.01)


def test_a_stop_in_the_hold_ends_at_once():
    r = at("transport")
    slow(r)
    r.say("stop")
    r.tick(2)
    assert r.core.commands.status != "running" and rows(r)[-1]["event"] == "end"


def test_an_operator_lost_in_the_hold_is_the_operators_wait():
    r = at("transport")
    slow(r)
    cut(r)
    assert rows(r)[-1]["why"] == "operator_lost" and r.arbiter.operator_wait is not None
    seconds(r, 3.0)
    assert r.arbiter.operator_wait is not None and r.core.commands.status == "running"


def late_start(r, ms=95):
    slow(r, ms=ms, n=1)


def next_start(r, spent_ms):
    """The runner's ticks start on its 20 ms grid: the ones that passed meanwhile are left out."""
    slow(r, ms=20 * math.ceil((spent_ms + 2) / 20), n=1)


def late_work(r, ms=65):
    """The tick's own work takes so long."""
    r.tick_cost_ns = ms * MS
    r.tick()
    r.tick_cost_ns = 0
    next_start(r, ms)


def late_write(r, ms=65):
    """The same, only the first write comes so late."""
    real = r.transport.transmit

    def slow_(host, now, gate):
        r.tick_cost_ns = ms * MS
        try:
            return real(host, now, gate)
        finally:
            r.tick_cost_ns = 0

    r.transport.transmit = slow_
    r.tick()
    r.transport.transmit = real
    next_start(r, ms)


LATE = {"start": late_start, "start-120": lambda r: late_start(r, 120), "work": late_work, "work-55": lambda r: late_work(r, 55), "write": late_write,
        "write-55": lambda r: late_write(r, 55)}


@pytest.mark.parametrize("phase, how", [(p, h) for p in STAGES for h in LATE if p == "transport" or h in ("start", "work")])
def test_one_late_tick_stands_the_truck_and_the_stage_goes_on(phase, how):
    r = at(phase)
    lift, sent = r.core.ms.lift_command, len(r.transport.sent)
    LATE[how](r)
    if not how.startswith("start"):
        assert [m for m in drives(r, sent)[:1] if still(m)], "the late tick itself sends the zero"
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running", r.loop.records[-1]
    if phase == "approach" and how == "start" and not rows(r):  # armed, and not begun to move: it is only told
        assert [w["count"] for w in r.rows if w.get("t") == "warning" and w["kind"] == "loop_slow"] == [1]
        run_until(r, lambda rec: r.core.commands.status == "idle")
        assert r.core.commands.end_reason == "complete", r.core.commands.end_reason
        return
    assert [(e["event"], e["in_window"], e["why_held"]) for e in rows(r)] == [("start", 1, "loop_slow")]
    assert abs(r.core.ms.lift_command - lift) < 0.02 and r.core.ms.phase == phase
    after = len(r.transport.sent)
    r.tick(3)
    assert drives(r, after) and all(still(m) for m in drives(r, sent)), phase
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed"
    run_until(r, lambda rec: r.core.commands.status == "idle")
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


@pytest.mark.parametrize("how", ["start", "work", "write"])
def test_ticks_that_stay_late_stand_it_ten_seconds_at_most(how):
    """A loaded computer for 0.5 s is waited out in one hold; one that stays so keeps the mission for a person: on the map that comes too late
    for over 1 s, or on the hold's ten seconds."""
    r = at("transport")
    for _ in range(int(0.5 / (0.095 if how == "start" else 0.1))):
        LATE[how](r)
        assert r.core.commands.status == "running", rows(r)[-1]
    assert {e["event"] for e in rows(r)} == {"start", "again"} and rows(r)[-1]["in_window"] == 1
    at_ns = rows(r)[-1]["slow_ns"]
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 100)
    assert rows(r)[-1]["why"] == "resumed" and r.now > at_ns
    r = at("transport")
    r.step_ns = 95 * MS
    if how != "start":
        r.step_ns = 80 * MS
        r.tick_cost_ns = 65 * MS
    began = r.now
    run_until(r, lambda rec: r.loop.kept_for_person, 200)
    assert 1.0e9 < r.now - began < 10.4e9 and r.arbiter.operator_wait.reason in ("loop_slow", "layer_latency_exceeded", "layer:missing")
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running"


def test_late_ticks_apart_from_each_other_are_counted():
    r = at("transport")
    r.loop.SLOW_HOLDS_MAX = 3
    for k in range(3):
        assert r.core.commands.status == "running", k
        late_start(r)
        run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert len(told(r)) == 1 and not r.loop.kept_for_person


def test_a_late_tick_with_the_link_gone_quiet_lets_go_and_stands():
    """No STATE came while it was late: the authorization is gone, the mission stands for a new one (test_real_loop_rearm)."""
    r = at("transport")
    sent = len(r.transport.sent)
    r.transport.silent = True
    late_work(r)
    r.tick(3)
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running" and rows(r)[-1]["event"] != "end"
    assert all(still(m) for m in drives(r, sent)[1:])


@pytest.mark.parametrize("ms", [170, 230])
def test_a_start_past_what_a_drive_lives_on_the_board_stands_for_a_new_arm(ms):
    """About 140 ms after the last DRIVE the board has let go by itself (its command ran out)."""
    r = at("transport")
    late_start(r, ms)
    r.tick(3)
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running"


def test_late_ticks_before_the_arm_do_not_count_after_it():
    from real_loop_rig import Rig

    r = Rig(frames=True, reloc=True, real_layer=True)
    r.rows = []
    r.loop.events = r.rows.append
    r.start()
    for _ in range(12):
        late_start(r)
    assert len([w for w in r.rows if w.get("t") == "warning" and w["kind"] == "loop_slow"]) == 12 and not rows(r)
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING)
    late_start(r)
    assert r.core.commands.status == "running" and rows(r)[-1]["in_window"] == 1


def test_before_the_arm_slow_ticks_are_only_told():
    from real_loop_rig import Rig

    r = Rig(frames=True, reloc=True, real_layer=True)
    r.rows = []
    r.loop.events = r.rows.append
    r.start()
    slow(r)
    assert [w["kind"] for w in r.rows if w.get("t") == "warning"] == ["loop_slow"] and not rows(r)
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING)


def test_a_permit_lost_in_the_hold_leaves_nothing_of_it_to_the_next_mission(monkeypatch):
    """The permit ends the mission by itself (a STATE gap), without the loop's emergency (Codex implementation P2-1)."""
    r = at("transport")
    slow(r)
    start = rows(r)[-1]["time"]
    with monkeypatch.context() as m:
        m.setattr(type(r.loop.permit.host), "authorized", property(lambda self: False))
        m.setattr(r.loop, "_may_rearm", lambda now: False)  # for good, not for a new ARM
        r.tick()
    assert r.core.commands.status != "running" and r.permit.reason == "authorization_revoked"
    assert r.loop._slow_hold is None and r.loop._lift_back is None  # noqa: SLF001
    end = rows(r)[-1]
    assert end["event"] == "end" and [start, end["time"]] in r.loop.session.results[-1]["clock"]["waits"]


def test_forks_that_stay_down_have_one_limit_however_often_the_program_is_slow():
    r = carrying()
    slow(r)
    sink(r, 0.012)
    r.mcu.LIFT_RATE = 0.0
    t0 = r.now
    for _ in range(3):  # each inside the raise's 10 s
        seconds(r, 6.0)
        slow(r)
    told = [w for w in r.loop.warnings if w["kind"] == "operator_wait_lift_not_restored"]
    assert told and told[0]["time_s"] - r.loop._t(t0) < 14.0  # noqa: SLF001


def test_the_ten_seconds_are_up_at_ten_seconds_even_with_the_evidence_there():
    r = at("transport")
    r.loop._evidence_after = lambda ns: False  # noqa: SLF001
    slow(r)
    began = r.loop._slow_hold["ns"]  # noqa: SLF001
    while r.now + 2 * r.step_ns < began + 10_000 * MS:
        r.tick()
    r.loop._evidence_after = lambda ns: True  # noqa: SLF001
    r.tick_cost_ns = began + 10_000 * MS - r.now - r.step_ns + 4 * MS  # over it by the decision's own instant
    sent = len(r.transport.sent)
    r.tick()
    assert all(still(m) for m in drives(r, sent)) and rows(r)[-1]["event"] != "end"
    r.tick_cost_ns = 0
    r.tick()
    assert rows(r)[-1]["why"] == "kept"


def test_the_window_is_a_minute_to_the_nanosecond_and_the_arming_end_comes_first(monkeypatch):
    r = at("transport")
    loop = r.loop
    first = r.now
    for k in range(9):
        loop._slow_times.append(first + k * 6_000 * MS)  # noqa: SLF001
    assert loop._slow_start(first + 60_000 * MS, loop._t(first + 60_000 * MS)) is None  # noqa: SLF001
    assert len(loop._slow_times) == 9  # noqa: SLF001
    with monkeypatch.context() as m:
        m.setattr(loop.permit, "state", ra.ARMING)
        assert loop._slow_start(first + 60_001 * MS, loop._t(first + 60_001 * MS)) == "loop_slow"  # noqa: SLF001
    assert loop._slow_start(first + 60_002 * MS, loop._t(first + 60_002 * MS)) is None  # the same hold, one time  # noqa: SLF001
    loop._slow_hold = None  # noqa: SLF001
    assert loop._slow_start(first + 60_002 * MS, loop._t(first + 60_002 * MS)) is None and len(told(r)) == 1  # noqa: SLF001


def test_a_permit_lost_in_the_operators_wait_leaves_nothing_of_it_to_the_next_mission(monkeypatch):
    """Codex review 2026-12-18: the wait's row stayed, so the next mission's first loss was taken for it -- its sunk
    forks were not raised before the wheels."""
    r = at("transport")
    cut(r)
    start = r.loop._operator_row["time"]  # noqa: SLF001
    with monkeypatch.context() as m:
        m.setattr(type(r.loop.permit.host), "authorized", property(lambda self: False))
        m.setattr(r.loop, "_may_rearm", lambda now: False)  # for good, not for a new ARM
        r.tick()
    assert r.core.commands.status != "running" and r.permit.reason == "authorization_revoked"
    assert r.loop._operator_row is None and r.loop._lift_back is None  # noqa: SLF001
    assert [x for x in r.rows if x.get("t") == "operator_wait"][-1]["event"] == "end"
    waits = r.loop.session.results[-1]["clock"]["waits"]
    assert any(w[0] == start and w[1] is not None for w in waits), waits
