"""The mission planner's curvature margin rung (docs/plans/2026-12-11-mission-curvature-ladder.md): with a known half
play the runner sets ``PlannerConfig.margin_ratio``; every leg search first tries one attempt at that share of the
curvature limit and takes it when it plans, else runs the unchanged ladder at the full limit. Without the field set
nothing changes -- the same calls, the same records."""

import time
from dataclasses import replace

import numpy as np
import pytest

from forklift_core import determinism
from forklift_core.planning import pallet_mission
from forklift_core.planning.hybrid_astar import PlannerConfig, planner_config_record


def config(ratio=None):
    return pallet_mission.make_transport_planner_config(curvature_limit_inv_m=0.2283, clearance_m=0.10,
                                                        max_expansions=30000,
                                                        **({} if ratio is None else {"margin_ratio": ratio}))


def result(ok, status="no_path", expanded=100):
    return pallet_mission.PlanResult(ok, "success" if ok else status, np.zeros((2 if ok else 0, 3)),
                                     np.zeros(2 if ok else 0, np.int8), np.zeros(2 if ok else 0), 0.0, expanded)


def stub(received, answer):
    def plan(*args, **kwargs):
        received.append((args[-1], kwargs.get("deadline")))
        return answer(args[-1], len(received))
    return plan


def plans_at_or_above(curvature):
    return lambda c, n: result(c.curvature_limit_inv_m >= curvature - 1e-12)


def test_the_field_is_off_by_default_and_left_out_of_the_record():
    assert PlannerConfig().margin_ratio is None
    assert "margin_ratio" not in planner_config_record(config())
    assert planner_config_record(config(0.84))["margin_ratio"] == 0.84
    for bad in (0.0, -0.1, 1.2, float("nan")):
        with pytest.raises(ValueError):
            config(bad)


def test_an_open_leg_plans_at_the_margin_in_one_attempt(monkeypatch):
    received = []
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(received, plans_at_or_above(0.0)))
    out = pallet_mission._search(None, None, [], None, None, config(0.84))
    assert out.success and len(received) == 1
    rung, _ = received[0]
    assert rung.curvature_limit_inv_m == pytest.approx(0.2283 * 0.84) and rung.margin_ratio is None
    assert replace(rung, curvature_limit_inv_m=0.2283, margin_ratio=0.84) == config(0.84)  # nothing else changed
    assert out.margin_attempt["adopted"] is True and out.margin_attempt["status"] == "success"
    assert out.margin_attempt["curvature_inv_m"] == pytest.approx(0.2283 * 0.84)
    assert out.search_attempts == ()  # the rung is not a ladder row


def test_a_narrow_leg_falls_back_to_the_unchanged_ladder_at_the_limit(monkeypatch):
    received, plain = [], []
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(received, plans_at_or_above(0.2283)))
    out = pallet_mission._search(None, None, [], None, None, config(0.84))
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(plain, plans_at_or_above(0.2283)))
    ref = pallet_mission._search(None, None, [], None, None, config())
    assert out.success and received[0][0].curvature_limit_inv_m == pytest.approx(0.2283 * 0.84)
    # after the rung: exactly the calls the field-less search makes (the field aside), and its records
    assert [replace(c, margin_ratio=None) for c, _ in received[1:]] == [c for c, _ in plain]
    assert out.search_attempts == ref.search_attempts
    assert out.margin_attempt["adopted"] is False and out.margin_attempt["status"] == "no_path"


def test_without_the_field_the_search_is_unchanged(monkeypatch):
    received = []
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(received, plans_at_or_above(0.0)))
    out = pallet_mission._search(None, None, [], None, None, config())
    assert len(received) == 1 and received[0][0] == config() and received[0][1] is None
    assert out.margin_attempt is None


def test_a_margin_failure_does_not_hide_a_boxed_start(monkeypatch):
    received = []
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar",
                        stub(received, lambda c, n: result(False, "no_path", expanded=1)))
    out = pallet_mission._search(None, None, [], None, None, config(0.84))
    assert pallet_mission.boxed_start(out) and out.margin_attempt["adopted"] is False


def test_a_budgeted_rung_takes_at_most_a_quarter_of_the_budget_and_five_seconds(monkeypatch):
    for seconds, share in ((20.0, 5.0), (8.0, 2.0)):
        received = []
        monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(received, plans_at_or_above(0.2283)))
        t0 = time.monotonic()
        budget = pallet_mission.SearchBudget(seconds)
        out = pallet_mission._search(None, None, [], None, None, config(0.84), deadline=budget)
        rung_deadline, full_deadline = received[0][1], received[1][1]
        assert rung_deadline <= t0 + share + 0.5 and rung_deadline >= t0 + share - 0.5
        assert full_deadline == pytest.approx(t0 + seconds, abs=0.5)  # the budget's own deadline, the rung counted
        assert out.success and len(budget.spent_s) == 1


def test_a_shared_deadline_bounds_the_rung_and_a_late_fallback_is_a_timeout(monkeypatch):
    received = []
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(received, plans_at_or_above(0.2283)))
    shared = time.monotonic() + 8.0
    pallet_mission._search(None, None, [], None, None, config(0.84), deadline=shared)
    assert received[0][1] <= shared and received[0][1] <= time.monotonic() + 2.0 + 0.5
    assert received[1][1] == shared

    def late(c, n):
        if c.curvature_limit_inv_m < 0.2283 - 1e-12:
            return result(False)
        time.sleep(0.05)  # back after the shared deadline with a kept path
        return result(True)

    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub([], late))
    out = pallet_mission._search(None, None, [], None, None, config(0.84), deadline=time.monotonic() + 0.02)
    assert out.status == "timeout" and not out.success


def test_a_rung_back_past_its_own_deadline_is_not_taken(monkeypatch):
    def slow_margin(c, n):
        if c.curvature_limit_inv_m < 0.2283 - 1e-12:
            time.sleep(0.06)
        return result(True)

    received = []
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(received, slow_margin))
    out = pallet_mission._search(None, None, [], None, None, config(0.84), deadline=time.monotonic() + 0.2)
    assert out.success and len(received) == 2  # the margin path came back late: the limit's ladder planned
    assert out.margin_attempt["adopted"] is False and out.margin_attempt["status"] == "success:late"


def test_deterministic_mode_gives_the_rung_the_cap_and_ends_the_run_past_it(monkeypatch):
    received = []
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub(received, plans_at_or_above(0.2283)))
    determinism.configure(True)
    try:
        t0 = time.monotonic()
        pallet_mission._search(None, None, [], None, None, config(0.84))
        assert received[0][1] == pytest.approx(t0 + determinism.WALL_CAP_S, abs=1.0)  # the cap, not a share
        monkeypatch.setattr(pallet_mission.time, "monotonic", lambda: t0 + 2 * determinism.WALL_CAP_S)
        with pytest.raises(determinism.DeterministicBroken):
            pallet_mission._search(None, None, [], None, None, config(0.84), deadline=t0 + determinism.WALL_CAP_S)
    finally:
        determinism.configure(False)


def test_the_margin_record_follows_the_path_through_its_delivery_straight():
    search = replace(result(True), margin_attempt={"adopted": True})
    joined = pallet_mission._append_straight(search, result(True))
    assert joined.margin_attempt == {"adopted": True}
    assert pallet_mission._append_straight(result(True), result(True)).margin_attempt is None


def test_the_leg_record_names_the_final_path_source():
    assert pallet_mission.margin_record(result(True)) == {}  # no rung: the record as before
    margin = replace(result(True), margin_attempt={"adopted": True})
    limit = replace(result(True), margin_attempt={"adopted": False})
    assert pallet_mission.margin_record(margin) == {"margin_attempt": {"adopted": True}, "path_source": "margin"}
    assert pallet_mission.margin_record(limit)["path_source"] == "limit"
    failed = replace(result(False), margin_attempt={"adopted": False})
    assert pallet_mission.margin_record(failed)["path_source"] is None  # no path


def test_a_turnaround_that_replaces_a_margin_path_says_so():
    direct = replace(result(True), margin_attempt={"adopted": True, "status": "success"})
    sub = result(True)
    joined = pallet_mission._join_turnaround(np.zeros(3), [np.zeros(3)], -0.2, 0.5, sub, config(), direct)
    assert joined.margin_attempt == {"adopted": True, "status": "success", "replaced_by": "turnaround"}
    assert pallet_mission.margin_record(joined)["path_source"] == "turnaround"
    assert pallet_mission._join_turnaround(np.zeros(3), [np.zeros(3)], -0.2, 0.5, sub, config(),
                                           result(True)).margin_attempt is None


def test_deterministic_with_no_caller_deadline_a_fallback_past_the_cap_ends_the_run(monkeypatch):
    clock = [1000.0]

    def answer(c, n):
        clock[0] += 250.0 if n == 1 else 70.0  # the rung fails at 250 s, the ladder returns a path at 320 s
        return result(c.curvature_limit_inv_m >= 0.2283 - 1e-12)

    monkeypatch.setattr(pallet_mission.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", stub([], answer))
    determinism.configure(True)
    try:
        with pytest.raises(determinism.DeterministicBroken):
            pallet_mission._search(None, None, [], None, None, config(0.84))
    finally:
        determinism.configure(False)


def test_the_plan_worker_takes_the_deterministic_switch():
    from forklift_core.planning import plan_worker

    determinism.configure(True)
    try:
        assert plan_worker.worker_env("reference")[determinism.ENV] == "1"
    finally:
        determinism.configure(False)
    assert plan_worker.worker_env("reference")[determinism.ENV] == "0"


def ways_round(monkeypatch, needs, wrap=lambda r: r, ok=lambda r: r.success, caller=None, search=None, share=60.0):
    """``other_pallets.ways`` over the real ``_search`` on a fake clock: each way round needs ``needs[k]`` seconds at the
    limit and finds nothing with room. (the way taken, its note, what each search took, the clock)"""
    from forklift_core.planning import other_pallets as op

    now, seen = [100.0], []
    monkeypatch.setattr(time, "monotonic", lambda: now[0])

    def plan(*args, **kwargs):
        rects, c, deadline = args[2], args[-1], kwargs.get("deadline")
        room = c.curvature_limit_inv_m < 0.2283 - 1e-9
        if not rects:
            return result(not room)
        need, found = needs[rects[0]], True
        if callable(need):  # by where the search starts: (seconds, whether it finds one)
            need, found = need(args[0])
        need = 1e9 if room else need
        took = need if deadline is None else max(0.0, min(need, deadline - now[0]))
        now[0] += took
        seen.append((rects[0], room, round(took, 3)))
        return result(took == need and found, "timeout" if took < need else "invalid_goal")
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", plan)
    monkeypatch.setattr(op, "search_rectangles", lambda *a: [[k] for k in needs])
    search = search or (lambda rects, deadline: pallet_mission._search(None, None, rects, None, None, config(0.84),
                                                                       deadline=deadline))
    judged = iter([{"blocking": ["B"]}] + [{}] * 9)
    got, note, _ = op.ways(lambda rects, limit: wrap(search(rects, op.sooner(caller, limit))), ok,
                           lambda r: next(judged), ["B"], None, (), 0.1, budget_s=share)
    return got, note, seen, now[0] - 100.0


def test_the_try_with_room_takes_no_time_from_the_ways_round_other_pallets(monkeypatch):
    """Codex review 2026-12-18: two ways round share 60 s; the first is hopeless, the second needs 27 s at the limit.
    Five seconds of room tried first in each left 25."""
    got, note, seen, _ = ways_round(monkeypatch, {"hopeless": 1e9, "way": 27.0})
    assert got is not None and got.success and note == {}, seen
    # each way: a short look first (a third of its time), then one that starts anew with the whole of it
    def look(k):
        return [(k, True, 2.5), (k, False, 10.0), (k, True, 5.0)]

    assert seen == [*look("hopeless"), ("hopeless", False, 30.0), *look("way"), ("way", False, 27.0)]


def test_the_ways_of_bs_approach_keep_their_time_too(monkeypatch):
    """B's search answers with the plan inside another record."""
    from types import SimpleNamespace as NS

    got, note, seen, _ = ways_round(monkeypatch, {"hopeless": 1e9, "way": 27.0}, wrap=lambda r: NS(plan=NS(success=r.success)),
                                    ok=lambda g: g.plan.success)
    assert got is not None and got.plan.success and note == {}, seen


def test_two_searches_of_one_way_both_get_back_what_room_took(monkeypatch):
    """``_transport_search``: 10 s from the straight's end find nothing, then 18 s from the start do, of 30."""
    def twice(rects, deadline):
        out = [pallet_mission._search(start, None, rects, None, None, config(0.84), deadline=deadline)
               for start in (("end", "start") if rects else ("start",))]
        return out[-1]
    got, note, seen, _ = ways_round(monkeypatch, {"way": lambda start: (18.0, True) if start == "start" else (10.0, False)},
                                    search=twice, share=30.0)
    assert got is not None and got.success and note == {}, seen


def test_the_time_given_back_never_passes_the_callers_own_deadline(monkeypatch):
    """Codex review 2026-12-18: the way's end at 31 s, the caller's at 33, room 5: the answer came at 35 and was taken."""
    got, note, seen, spent = ways_round(monkeypatch, {"way": 29.5}, share=31.0, caller=133.0)
    assert spent <= 33.0 + 1e-9 and (got is None or not got.success) and note.get("out_of_time"), (seen, spent)
