"""docs/plans/2026-12-31-blocked-way-waits.md, "보러 다가가는 길": with one press, a look's own straight move whose way something
stands in is asked for again from the same stand, look by look, and goes by itself once the way is free."""

import dataclasses

import pytest
from real_loop_rig import Path_, Plan
from test_real_loop_b_mission import ended, run_until
from test_real_loop_one_press import camera_at_the_stand, near_and_off_the_line, notes, press_rig, pressed, put
from test_real_loop_operator_wait import back, cut

from forklift_core.live import real_loop as rl_mod

SHUT_S, HIDDEN_S = 1.0, 3.0
STEP_M = 0.10


@pytest.fixture(autouse=True)
def short(monkeypatch):
    monkeypatch.setattr(rl_mod, "RELOOK_SHUT_S", SHUT_S)
    monkeypatch.setattr(rl_mod, "RELOOK_HIDDEN_S", HIDDEN_S)


class NoWay(Plan):
    """The planner's word on the move: no."""

    success = False

    def __init__(self, status):
        super().__init__()
        self.status = f"approach:{status}"


def last(r):
    return r.loop.relook_last or {}


def asks_to_move(step=(-STEP_M, None)):
    """At the stand with nothing to read from there, one straight move wanted (``step``; a callable: by the seconds since it
    was first asked for)."""
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r, off=1.0)
    r.asked_at = None
    r.loop._relook_step = lambda rl: step(since(r)) if callable(step) else step  # noqa: SLF001
    run_until(r, lambda: "waiting" in notes(r) or notes(r)[-1:] == ["person"], limit=4000)
    assert "waiting" in notes(r), last(r)
    x0 = float(r.loop.recognition.handoff["end_odom_rear"][0])
    r.plan = Plan(approach_to=x0 - STEP_M)
    r.plan.approach = Path_(x0, x0 - STEP_M, -1)
    return r, x0


def since(r):
    if r.asked_at is None and "submitted" in notes(r):
        r.asked_at = r.now
    return 0.0 if r.asked_at is None else (r.now - r.asked_at) / 1e9


def in_the_way(r, there):
    """The rig's planner refuses the move as long as ``there`` (seconds since it was first asked) says something is there."""
    free = r.plan

    def tick():
        r.plan = NoWay("straight_collision") if there(since(r)) else free

    return tick


def until(r, tick, over, limit=6000):
    for _ in range(limit):
        tick()
        r.tick()
        if over():
            return last(r)
    raise AssertionError((last(r), notes(r)[-12:]))


@pytest.mark.parametrize("there_s", [0.5 * SHUT_S, 1.5 * SHUT_S, 10.0 * SHUT_S])
def test_what_stands_in_the_move_s_way_is_waited_for_and_then_it_moves_by_itself(there_s):
    r, x0 = asks_to_move()
    end = until(r, in_the_way(r, lambda s: s < there_s), lambda: last(r).get("state") in ("moved", "person"))
    assert end["state"] == "moved" and "person" not in notes(r), (end, notes(r))
    assert r.core.hooks.rear()[0] == pytest.approx(x0 - STEP_M, abs=0.03)
    told = [e for e in r.got if e.get("t") == "c_relook" and e.get("called")]
    assert bool(told) == (there_s > SHUT_S), told


def test_it_says_what_it_waits_for_and_nothing_moves_as_long_as_it_is_there():
    r, x0 = asks_to_move()
    tick = in_the_way(r, lambda s: True)
    end = until(r, tick, lambda: last(r).get("called"))
    assert (end["state"], end["shut"], end["shut_s"] >= SHUT_S) == ("observing", "way_taken", True), end
    assert end["shut_step_m"] == -STEP_M
    until(r, tick, lambda: last(r).get("shut_s", 0.0) > 10.0 * SHUT_S)
    assert "person" not in notes(r) and r.core.hooks.rear()[0] == pytest.approx(x0, abs=0.005)


def test_a_stop_ends_the_wait():
    r, _ = asks_to_move()
    tick = in_the_way(r, lambda s: True)
    until(r, tick, lambda: last(r).get("called"))
    r.say("stop")
    end = until(r, tick, lambda: last(r).get("state") == "person", limit=300)
    assert end["why"].split(":")[-1] == "stopped", end


@pytest.mark.parametrize("hidden_s", [0.6 * HIDDEN_S, 3.0 * HIDDEN_S])
def test_with_no_move_left_beside_what_stands_there_it_looks_on_for_a_minute(hidden_s):
    """Someone who comes up to the forks leaves no room for the move itself: not the last word on the pallet yet."""
    r, _ = asks_to_move(lambda s: (None, "surface_too_close") if 0.0 < s < hidden_s else (-STEP_M, None))
    end = until(r, in_the_way(r, lambda s: s < 0.5 * SHUT_S), lambda: last(r).get("state") in ("moved", "person"))
    assert end["state"] == ("moved" if hidden_s < HIDDEN_S else "person"), (end, notes(r))


def test_a_step_back_to_line_up_again_that_was_never_made_is_no_try():
    """Codex: read out of line time after time from one stand, its step back refused each time: the third called the person."""
    r = press_rig()
    near_and_off_the_line(r)
    r.asked_at, free = None, r.plan
    n = notes(r).count("submitted")

    def tick():
        r.plan = NoWay("straight_collision") if notes(r).count("submitted") < n + 6 else free

    end = until(r, tick, lambda: notes(r).count("submitted") >= n + 6 or last(r).get("state") == "person")
    assert end["state"] != "person" and len(r.loop._relook["lines"]) == 1, end  # noqa: SLF001


def test_the_time_the_page_was_away_is_not_time_hidden_and_the_looks_kept_are_few():
    r, _ = asks_to_move(lambda s: (None, "surface_too_close") if s > 0.0 else (-STEP_M, None))
    r.arbiter.config = dataclasses.replace(r.arbiter.config, auto_lease_loss="wait")
    tick = in_the_way(r, lambda s: True)
    until(r, tick, lambda: (r.loop._relook.get("taken") or {}).get("hidden_ns"))  # noqa: SLF001
    cut(r)
    r.tick(int(1.2 * HIDDEN_S / 0.02))
    back(r)
    r.tick(5)
    assert "person" not in notes(r), last(r)
    first = r.now
    until(r, tick, lambda: last(r).get("state") == "person")
    assert r.now - first > 0.9 * HIDDEN_S * 1e9
    assert len(r.loop._relook["low"][1]) <= rl_mod.RELOOK_LOWS + 1  # noqa: SLF001


def test_without_the_one_press_the_refusal_is_the_person_s_as_before():
    r, _ = asks_to_move()
    r.loop._relook["goes_on"] = False  # noqa: SLF001
    r.loop._relook["looks"] = 1  # noqa: SLF001
    tick = in_the_way(r, lambda s: True)
    end = until(r, tick, lambda: last(r).get("state") == "person")
    assert end["why"] == "move_ended:prepare:known:approach:straight_collision", end


def test_another_refusal_of_the_move_is_the_person_s_as_before():
    r, _ = asks_to_move()
    r.plan = NoWay("invalid_start")
    end = until(r, lambda: None, lambda: last(r).get("state") == "person")
    assert end["why"] == "move_ended:prepare:known:approach:invalid_start", end
