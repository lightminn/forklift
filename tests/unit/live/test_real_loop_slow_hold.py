"""docs/plans/2026-12-17-short-stall-hold.md: three slow ticks in a row while driving stand the truck armed; it goes on
by itself on a pose and a map from after them, and only a program that keeps being slow ends the mission."""

import pytest

from forklift_core.live import real_autonomy as ra

from real_loop_rig import MS
from test_real_loop_operator_wait import STAGES, at, cut, drives, run_until, seconds, still


def slow(r, ms=40, n=3):
    """``n`` ticks started ``ms`` after the one before; then the 20 ms ones again."""
    step, r.step_ns = r.step_ns, ms * MS
    rec = r.tick(n)
    r.step_ns = step
    return rec


def rows(r):
    return [e for e in r.rows if e.get("t") == "slow_hold"]


@pytest.mark.parametrize("phase", STAGES)
def test_three_slow_ticks_stand_the_truck_and_the_stage_goes_on(phase):
    r = at(phase)
    lift, sent = r.core.ms.lift_command, len(r.transport.sent)
    slow(r)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running", r.loop.records[-1]
    start = rows(r)[-1]
    assert (start["event"], start["phase"], start["in_window"]) == ("start", phase, 1)
    r.tick()
    r.slam.auto = False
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


def test_ten_seconds_without_going_on_end_the_mission():
    r = at("transport")
    r.loop._evidence_after = lambda ns: False  # noqa: SLF001
    slow(r)
    seconds(r, 9.9)
    assert r.core.commands.status == "running"
    seconds(r, 0.2)
    assert r.core.commands.status != "running" and rows(r)[-1]["why"] == "loop_slow"
    assert r.permit.state in (ra.DISARMING, ra.LATCHED, ra.OFF)


def test_slow_again_while_standing_waits_for_newer_evidence_and_gives_no_more_time():
    r = at("transport")
    slow(r)
    first = rows(r)[-1]["time"]
    slow(r)
    assert [e["event"] for e in rows(r)] == ["start", "again"] and rows(r)[-1]["in_window"] == 2
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert [first, rows(r)[-1]["time"]] in r.core.commands.waits


@pytest.mark.parametrize("every_s, ends", [(5.0, True), (7.0, False)])
def test_the_tenth_time_in_a_minute_is_a_computer_too_slow(every_s, ends):
    r = at("transport")
    r.loop.SLOW_HOLDS_MAX = 3  # the rule itself, in a transport of the rig's length
    r.loop.SLOW_HOLDS_WINDOW_S = 12.0
    for k in range(3):
        assert r.core.commands.status == "running", k
        slow(r)
        if k < 2:
            seconds(r, every_s)
    assert (r.core.commands.status != "running") is ends
    if ends:
        assert r.core.commands.end_reason == "computer_too_slow" or r.loop.records[-1].reason == "computer_too_slow"


def test_the_shipped_numbers():
    from forklift_core.live.real_loop import RealLoop

    assert (RealLoop.SLOW_HOLDS_MAX, RealLoop.SLOW_HOLDS_WINDOW_S, RealLoop.SLOW_HOLD_S) == (10, 60.0, 10.0)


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


def test_one_interval_over_60_ms_still_ends():
    r = at("transport")
    slow(r, ms=70, n=1)
    assert r.core.commands.status != "running"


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
