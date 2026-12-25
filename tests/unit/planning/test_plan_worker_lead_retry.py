"""The registered approach's second plan (mock day 2026-12-17): a first plan whose last reverse ends inside the D5 lead
is planned once more with a longer final straight, so the reverse is done before the stand for the pocket."""

from dataclasses import dataclass
from types import SimpleNamespace

import pytest

from forklift_core.planning import pallet_mission as pm
from forklift_core.planning import plan_worker

LEAD = {"lead_m": 1.0, "straight_m": 1.01}


@dataclass(frozen=True)
class Geometry:
    alignment_straight_m: float = 0.8


def plan(tail_m, success=True, reverse=True):
    """Forward 0.4 m, back 0.3 m, then ``tail_m`` forward to the approach's end."""
    xs = [0.0, 0.4, 0.1, 0.1 + tail_m]
    approach = SimpleNamespace(poses=[(x, 0.0, 0.0) for x in xs], directions=[1, 1, -1 if reverse else 1, 1])
    return SimpleNamespace(success=success, status="success" if success else "approach:no_path",
                           approach=approach if success else None)


def run(monkeypatch, answers, **payload):
    asked = []

    def planner(world, config, *, geometry, trace, legs_of=None):
        asked.append(geometry.alignment_straight_m)
        assert legs_of is (answers[0] if len(asked) == 2 else None)
        trace.append({"stage": "approach_search", "try": len(asked)})
        return answers[len(asked) - 1]

    monkeypatch.setattr(pm, "plan_transport", planner)
    got = plan_worker._run("plan_transport", {"args": ("world", "cfg"),  # noqa: SLF001
                                             "kwargs": {"geometry": Geometry(), "trace": []}, **payload})
    return got, asked


def test_a_first_plan_clear_of_the_lead_is_the_answer_as_before(monkeypatch):
    first = plan(1.2)
    got, asked = run(monkeypatch, [first], lead_retry=LEAD)
    assert got == {"result": first, "trace": [{"stage": "approach_search", "try": 1}]} and asked == [0.8]


def test_a_reverse_inside_the_lead_is_planned_once_more_with_the_longer_straight(monkeypatch):
    first, second = plan(0.85), plan(1.05)
    got, asked = run(monkeypatch, [first, second], lead_retry=LEAD)
    assert got["result"] is second and asked == [0.8, 1.01] and [r["try"] for r in got["trace"]] == [2]
    assert got["lead_retry"] == {**LEAD, "status": "success", "taken": True}


@pytest.mark.parametrize("second, status", [(plan(0.0, success=False), "approach:no_path"), (plan(0.9), "success")])
def test_a_second_plan_that_does_not_clear_the_lead_leaves_the_first_to_be_refused(monkeypatch, second, status):
    first = plan(0.85)
    got, _ = run(monkeypatch, [first, second], lead_retry=LEAD)
    assert got["result"] is first and [r["try"] for r in got["trace"]] == [1]
    assert got["lead_retry"] == {**LEAD, "status": status, "taken": False}


def test_without_the_request_or_without_a_plan_there_is_one_try(monkeypatch):
    for first, payload in ((plan(0.85), {}), (plan(0.0, success=False), {"lead_retry": LEAD}),
                           (plan(0.5, reverse=False), {"lead_retry": LEAD})):
        got, asked = run(monkeypatch, [first], **payload)
        assert got["result"] is first and asked == [0.8] and "lead_retry" not in got


@pytest.mark.parametrize("far", [(0.8,), (1.01,), (0.8, 1.01)])
def test_the_longer_straight_and_the_near_grid_help_together(monkeypatch, far):
    """Plan 2026-12-17-far-growth-replan: a far wall's growth refuses the first plan, the longer one or both -- each is
    asked once more on the near grid, and the longer straight is still weighed on what comes of it."""
    import numpy as np

    from forklift_core.planning.grid_collision import OccupancyGrid

    grid = OccupancyGrid(0.0, 0.0, 0.05, np.ones((2, 2), bool), near=np.zeros((2, 2), bool))
    asked = []

    def planner(world, config, *, geometry, trace, occupancy, legs_of=None):
        straight, grown = geometry.alignment_straight_m, bool(occupancy.occupied.any())
        asked.append((straight, grown))
        trace.append({"stage": "approach_search", "asked": asked[-1]})
        if grown and straight in far:
            return plan(0.0, success=False)
        return plan(0.85 if straight == 0.8 else 1.05)

    monkeypatch.setattr(pm, "plan_transport", planner)
    got = plan_worker._run("plan_transport", {"args": ("world", "cfg"), "lead_retry": LEAD,  # noqa: SLF001
                                             "kwargs": {"geometry": Geometry(), "trace": [], "occupancy": grid}})
    assert asked == [x for s in (0.8, 1.01) for x in ((s, True), *(((s, False),) if s in far else ()))]
    assert got["result"].success and got["lead_retry"]["taken"] and [r["asked"] for r in got["trace"]] == [(1.01, 1.01 not in far)]
    assert got.get("near_growth") == ("approach:no_path" if 1.01 in far else None)


def test_a_later_leg_refused_on_the_grown_grid_is_not_asked_there_again(monkeypatch):
    # the first plan's transport failed on the grown grid: the same legs would again, so the longer approach goes
    # straight to the near grid the first plan came from, onto its legs
    import numpy as np

    from forklift_core.planning.grid_collision import OccupancyGrid

    grid = OccupancyGrid(0.0, 0.0, 0.05, np.ones((2, 2), bool), near=np.zeros((2, 2), bool))
    asked, first, refused = [], plan(0.85), SimpleNamespace(success=False, status="transport:invalid_goal")

    def planner(world, config, *, geometry, trace, occupancy, legs_of=None):
        grown = bool(occupancy.occupied.any())
        asked.append((geometry.alignment_straight_m, grown, legs_of is first))
        trace.extend([{"stage": "approach_search", "try": len(asked)}] + ([] if legs_of else [{"stage": "transport_search"}]))
        return refused if grown else plan(1.05) if geometry.alignment_straight_m > 1.0 else first

    monkeypatch.setattr(pm, "plan_transport", planner)
    got = plan_worker._run("plan_transport", {"args": ("world", "cfg"), "lead_retry": LEAD,  # noqa: SLF001
                                             "kwargs": {"geometry": Geometry(), "trace": [], "occupancy": grid}})
    assert asked == [(0.8, True, False), (0.8, False, False), (1.01, False, True)] and got["lead_retry"]["taken"]
    assert got["near_growth"] == "transport:invalid_goal"
    assert got["trace"] == [{"stage": "approach_search", "try": 3}, {"stage": "transport_search"}]


@pytest.fixture(scope="module")
def close_start():
    """The pallet's front 25 cm before the fork tips, the first plan backs up inside the lead (test_real_run_operating_
    bundle2): (args, kwargs, lead_retry) as the known pallet's preparation asks."""
    import dataclasses

    from forklift_core.planning.geometry import Bounds, Pose2D

    geometry = pm.SyntheticMissionGeometry()
    start, bounds = Pose2D(0.0, 0.0, 0.0), Bounds(-3.0, 8.0, -4.0, 4.0)
    pick = pm.PalletSite(geometry.approach_offset_m + 0.15, 0.0, 0.0)
    world = pm.TransportScenario(0, start, pick, pm.PalletSite(5.0, -2.0, -1.5708), (), bounds)
    lead = geometry.alignment_straight_m + 0.2
    return ((world, pm.make_transport_planner_config()), {"geometry": geometry, "return_to": start},
            {"lead_m": lead, "straight_m": lead + 0.01}, dataclasses)


def test_the_second_try_plans_the_approach_alone_and_the_answer_is_the_whole_second_plan(monkeypatch, close_start):
    # the straight before the pocket enters no leg after the approach: planned again whole it took the same time twice
    # (28.9 s + 33.1 s on a laptop, 2026-12-22)
    import numpy as np

    args, kwargs, lead, dataclasses = close_start
    longer = dataclasses.replace(kwargs["geometry"], alignment_straight_m=lead["straight_m"])
    trace = []
    whole = pm.plan_transport(*args, **{**kwargs, "geometry": longer}, trace=trace)
    searches, real = [], pm._transport_search
    monkeypatch.setattr(pm, "_transport_search", lambda *a, **k: searches.append(1) or real(*a, **k))
    got = plan_worker._run("plan_transport", {"args": args, "kwargs": {**kwargs, "trace": []},  # noqa: SLF001
                                             "lead_retry": lead})
    assert got["lead_retry"]["taken"] and len(searches) == 1
    for leg in ("approach", "insert", "extract", "transport", "withdraw", "return_home"):
        a, b = getattr(got["result"], leg), getattr(whole, leg)
        assert np.array_equal(a.poses, b.poses) and np.array_equal(a.directions, b.directions), leg
    assert [(r["stage"], r["status"], r["length_m"]) for r in got["trace"]] == \
        [(r["stage"], r["status"], r["length_m"]) for r in trace]


def test_a_second_plan_there_was_no_time_for_is_told_as_that(monkeypatch):
    first, second = plan(0.85), plan(0.0, success=False)
    second.status, second.out_of_time = "approach:timeout", True
    got, _ = run(monkeypatch, [first, second], lead_retry=LEAD)
    assert got["result"] is first
    assert got["lead_retry"] == {**LEAD, "status": "approach:timeout", "taken": False, "late": True}


@pytest.mark.parametrize("far, near, late", [((False, "a"), (True, "b"), True), ((True, "a"), (False, "b"), True),
                                             ((False, "a"), (False, "b"), False)])
def test_either_grids_search_without_enough_time_leaves_the_answer_open(monkeypatch, far, near, late):
    """The near grid's plan takes the first one's place in the answer: that one's lack of time stays in it."""
    answers = [pm.MissionPlan(False, f"transport:{s}", out_of_time=o) for o, s in (far, near)]
    monkeypatch.setattr(pm, "plan_transport", lambda *a, **k: answers.pop(0))
    monkeypatch.setattr(plan_worker, "near_kwargs", lambda kwargs: dict(kwargs))
    got = plan_worker._run("plan_transport", {"args": ("world", "cfg"), "kwargs": {"trace": []}})  # noqa: SLF001
    assert got["result"].out_of_time is late


@pytest.mark.parametrize("status, others, late", [("timeout", None, True), ("no_path", {"out_of_time": True}, True),
                                                  ("no_path", {"blocking": ["P-2"]}, False)])
def test_a_failed_stage_says_whether_its_time_ran_out(status, others, late):
    got = pm._failed("transport", SimpleNamespace(status=status, other_pallets=others))  # noqa: SLF001
    assert got.out_of_time is late and got.status == f"transport:{status}"


def test_the_ways_of_the_maps_check_are_gone_on_with_and_searched_anew_only_where_one_is_blocked(monkeypatch):
    """docs/plans/2026-12-25-start-with-found-way.md."""
    asked = []

    def planner(world, config, *, geometry, trace, found=None, legs_of=None):
        asked.append((geometry.alignment_straight_m, found))
        return blocked if "approach" in (found or {}) and not clear else good

    monkeypatch.setattr(pm, "plan_transport", planner)
    good, blocked = plan(1.2), SimpleNamespace(success=False, status="approach:found_blocked")
    job = {"args": ("world", "cfg"), "kwargs": {"geometry": Geometry(), "trace": []}, "lead_retry": LEAD,
           "found": {"approach": "way", "transport": "carry", "straight_m": 1.01}}
    clear = True
    got = plan_worker._run("plan_transport", job)  # noqa: SLF001
    assert got["result"] is good and got["found"] == "taken"
    assert asked == [(1.01, {"approach": "way", "transport": "carry"})]
    asked.clear()
    clear = False
    got = plan_worker._run("plan_transport", job)  # noqa: SLF001
    assert got["result"] is good and got["found"] == "blocked"
    assert asked == [(1.01, {"approach": "way", "transport": "carry"}), (0.8, {"transport": "carry"})]


def test_a_found_approach_whose_longer_straight_is_blocked_is_planned_anew_and_not_on_the_near_grid(monkeypatch):
    """Codex 2026-12-25: the check's 1.01 m straight met something since; the 0.8 m one is free."""
    asked = []

    def planner(world, config, *, geometry, trace, found=None, legs_of=None):
        asked.append(geometry.alignment_straight_m)
        return good if geometry.alignment_straight_m == 0.8 else pm.MissionPlan(False, "approach:straight_collision")

    monkeypatch.setattr(pm, "plan_transport", planner)
    monkeypatch.setattr(plan_worker, "near_kwargs", lambda kwargs: pytest.fail("the near grid"))
    good = plan(1.2)
    got = plan_worker._run("plan_transport", {  # noqa: SLF001
        "args": ("world", "cfg"), "kwargs": {"geometry": Geometry(), "trace": []}, "lead_retry": LEAD,
        "found": {"approach": "way", "transport": "carry", "straight_m": 1.01}})
    assert got["result"] is good and got["found"] == "blocked" and asked == [1.01, 0.8]
