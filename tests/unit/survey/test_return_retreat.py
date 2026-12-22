"""The way home backs out along the way just driven when it is found by no plan (plan 2026-10-27, 2026-12-22)."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
for d in ("tests/unit/survey", "tests/unit/tools", "tools"):
    sys.path.insert(0, str(REPO / d))

import test_bridge_scan as bscan  # noqa: E402 -- the real scan permit on synthetic scans and wheel counts
from survey_tour import TourDriver  # noqa: E402
from test_explore import FOOTPRINT, PLANNER, _fake_plan  # noqa: E402

from forklift_core.planning.hybrid_astar import PlanResult  # noqa: E402
from forklift_core.survey.explore import FREE, OCCUPIED, ExploreConfig, Explorer, from_site, to_site  # noqa: E402

ZONE = (-3.0, 8.0, -4.0, 4.0)
NO_PATH = PlanResult(False, "no_path", np.zeros((0, 3)), np.zeros(0, np.int8), np.zeros(0), 0.0, 1)


def explorer(monkeypatch, plans, states=None, **cfg):
    """On the way home over open floor (``states``: another map), each plan the next of ``plans`` (then the last)."""
    ex = Explorer(ZONE, (0.0, 0.0, 0.0), FOOTPRINT, PLANNER, ExploreConfig(**cfg))
    st = np.full((ex.map.nx, ex.map.ny), FREE, dtype=ex.map.states().dtype) if states is None else states(ex)
    monkeypatch.setattr(ex.map, "states", lambda: st)
    ex.map.scans = 10
    ex.mode, ex.result = "return", "partial"
    left = list(plans)
    monkeypatch.setattr(ex, "_plan", lambda *a, **k: left.pop(0) if len(left) > 1 else left[0])
    return ex


def arc(n, kappa=0.0, start=(0.0, 0.0, 0.0), ds=0.05):
    q, out = tuple(start), [tuple(start)]
    for _ in range(n):
        q = (q[0] + ds * math.cos(q[2]), q[1] + ds * math.sin(q[2]), q[2] + ds * kappa)
        out.append(q)
    return out


def drive(ex, poses):
    for q in poses:
        ex.drove(q)
    return tuple(poses[-1])


def test_a_return_no_plan_finds_backs_about_a_metre_along_the_way_driven(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH, _fake_plan(2.0)])
    way = arc(60, kappa=0.25)
    here = drive(ex, way)
    d = ex.decide(here, 0.0, 3.0)
    assert d.kind == "return" and np.allclose(d.plan.poses[0], here, atol=1e-6)
    assert (np.asarray(d.plan.directions) == -1).all() and 0.9 <= d.plan.length_m <= 1.05
    for q in d.plan.poses:  # on the way driven, not a straight line back
        assert min(math.hypot(q[0] - w[0], q[1] - w[1]) for w in way) < 0.01
    assert np.allclose(d.plan.curvatures_inv_m, 0.25, atol=0.03)
    TourDriver(d.plan.poses, d.plan.directions, d.plan.curvatures_inv_m, waypoints=[])  # a path the tracker takes
    for q in d.plan.poses:
        ex.drove(q)
    ex.report("arrived")
    d = ex.decide(tuple(d.plan.poses[-1]), 1.0, 4.0)
    assert d.kind == "return" and d.plan.length_m == 2.0 and ex.return_tries == 1  # the failed plan is no attempt


def test_the_way_back_is_taken_from_where_the_match_puts_the_truck(monkeypatch):
    # the look at the stand moved the believed pose: the metre behind the truck keeps its shape and hangs on it
    ex = explorer(monkeypatch, [NO_PATH])
    way = arc(40, kappa=0.2)
    here = drive(ex, way)
    moved = from_site(here, (0.3, -0.2, math.radians(4.0)))
    d = ex.decide(moved, 0.0, 2.0)
    assert np.allclose(d.plan.poses[0], moved, atol=1e-6)
    rel = [to_site(tuple(q), moved) for q in d.plan.poses]
    was = [to_site(q, here) for q in way]
    for q in rel:
        assert min(math.hypot(q[0] - w[0], q[1] - w[1]) for w in was) < 0.01


def test_the_retreats_are_counted_and_then_the_return_fails_as_before(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH])
    here, ends = drive(ex, arc(100)), []
    for k in range(20):
        d = ex.decide(here, float(k), 5.0)
        if d.kind == "done":
            break
        if d.kind == "return":
            for q in d.plan.poses:
                ex.drove(q)
            here = tuple(d.plan.poses[-1])
            ends.append(round(here[0], 2))
            ex.report("arrived")
    # each goes on back along the same way, never forward again over the last one
    assert len(ends) == ex.cfg.return_retreats == 2 and ends == pytest.approx([4.0, 3.0], abs=0.06)
    assert ex.end == "return_failed"
    assert [e["status"] for e in ex.events if e["event"] == "return_plan_failed"][-1] == "no_path"


def test_a_way_back_the_map_has_since_filled_is_not_driven(monkeypatch):
    def states(ex):
        st = np.full((ex.map.nx, ex.map.ny), FREE, dtype=np.int8)
        ix, iy = ex.map.cell(np.array([1.2]), np.array([0.0]))  # behind the truck at x = 2: its rear end is at 1.83
        st[int(ix[0]) - 1:int(ix[0]) + 2, int(iy[0]) - 3:int(iy[0]) + 4] = OCCUPIED
        return st
    ex = explorer(monkeypatch, [NO_PATH], states=states)
    d = ex.decide(drive(ex, arc(40)), 0.0, 2.0)
    assert d.kind == "return" and 0.3 <= d.plan.length_m < 0.63  # up to it
    ex = explorer(monkeypatch, [NO_PATH], states=states)
    d = ex.decide(drive(ex, arc(28)), 0.0, 1.4)  # rear end at 1.23, against it: nothing to back along
    assert d.kind == "wait" and ex.return_tries == 1


def test_no_way_driven_is_no_retreat(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH])
    assert ex.decide((3.0, 0.0, 0.0), 0.0, 0.0).kind == "wait"


def test_look_stops_that_get_nearer_home_are_no_attempts_and_the_others_are(monkeypatch):
    ex = explorer(monkeypatch, [_fake_plan(20.0 - k) for k in range(15)] + [_fake_plan(6.0)])
    for k in range(15):  # more than the eight stops that were free before
        assert ex.decide((4.0, 0.0, 0.0), float(k), 0.0).kind == "return"
        ex.report("look")
    assert ex.end is None and ex.return_tries == 0
    for k in range(ex.cfg.return_attempts + 1):  # the way home as long as before: each is an attempt
        d = ex.decide((4.0, 0.0, 0.0), 20.0 + k, 0.0)
        ex.report("look")
    d = ex.decide((4.0, 0.0, 0.0), 30.0, 0.0)
    assert d.kind == "done" and ex.end == "return_failed"


@pytest.mark.parametrize("box", (None, (-0.9, -0.6, -0.2, 0.2)))
def test_the_permit_stops_a_retreat_the_estimate_is_wrong_about(monkeypatch, box):
    """The wheels slipped on the way in: the truck believes a metre lies open behind it, it came 0.3 m. The box it
    started from stands in the way of the retreat; the drive permit, on live scans, stops the truck short of it."""
    w = bscan.World([] if box is None else [box])
    w.pose_x = 0.3  # the truth; the counts begin here
    w.step(60)
    ex = explorer(monkeypatch, [NO_PATH])
    x = drive(ex, arc(20))[0]  # the estimate: 1.0 m from the start
    d = ex.decide((x, 0.0, 0.0), 0.0, 1.0)
    assert d.kind == "return" and d.plan.length_m > 0.9 and (np.asarray(d.plan.directions) == -1).all()
    came, held = 0.0, 0
    while came < d.plan.length_m and held < 100:  # two seconds held is a stop (one scan's unseen cell is not)
        lim, why = w.ask(-1)
        held = held + 1 if lim <= 0.0 else 0
        v = min(0.13, lim)
        w.step(1, speed=-v)
        came += v * 0.02
    rear_end = w.pose_x - FOOTPRINT.rear_m
    if box is None:
        assert held == 0 and came >= d.plan.length_m, why
    else:
        assert held == 100 and rear_end > box[1] + 0.05, (came, rear_end, why)
