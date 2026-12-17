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

    def planner(world, config, *, geometry, trace):
        asked.append(geometry.alignment_straight_m)
        trace.append({"try": len(asked)})
        return answers[len(asked) - 1]

    monkeypatch.setattr(pm, "plan_transport", planner)
    got = plan_worker._run("plan_transport", {"args": ("world", "cfg"),  # noqa: SLF001
                                             "kwargs": {"geometry": Geometry(), "trace": []}, **payload})
    return got, asked


def test_a_first_plan_clear_of_the_lead_is_the_answer_as_before(monkeypatch):
    first = plan(1.2)
    got, asked = run(monkeypatch, [first], lead_retry=LEAD)
    assert got == {"result": first, "trace": [{"try": 1}]} and asked == [0.8]


def test_a_reverse_inside_the_lead_is_planned_once_more_with_the_longer_straight(monkeypatch):
    first, second = plan(0.85), plan(1.05)
    got, asked = run(monkeypatch, [first, second], lead_retry=LEAD)
    assert got["result"] is second and asked == [0.8, 1.01] and got["trace"] == [{"try": 2}]
    assert got["lead_retry"] == {**LEAD, "status": "success", "taken": True}


@pytest.mark.parametrize("second, status", [(plan(0.0, success=False), "approach:no_path"), (plan(0.9), "success")])
def test_a_second_plan_that_does_not_clear_the_lead_leaves_the_first_to_be_refused(monkeypatch, second, status):
    first = plan(0.85)
    got, _ = run(monkeypatch, [first, second], lead_retry=LEAD)
    assert got["result"] is first and got["trace"] == [{"try": 1}]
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

    def planner(world, config, *, geometry, trace, occupancy):
        straight, grown = geometry.alignment_straight_m, bool(occupancy.occupied.any())
        asked.append((straight, grown))
        trace.append(asked[-1])
        if grown and straight in far:
            return plan(0.0, success=False)
        return plan(0.85 if straight == 0.8 else 1.05)

    monkeypatch.setattr(pm, "plan_transport", planner)
    got = plan_worker._run("plan_transport", {"args": ("world", "cfg"), "lead_retry": LEAD,  # noqa: SLF001
                                             "kwargs": {"geometry": Geometry(), "trace": [], "occupancy": grid}})
    assert asked == [x for s in (0.8, 1.01) for x in ((s, True), *(((s, False),) if s in far else ()))]
    assert got["result"].success and got["lead_retry"]["taken"] and got["trace"] == [(1.01, 1.01 not in far)]
    assert got.get("near_growth") == ("approach:no_path" if 1.01 in far else None)
