"""A narrow aisle's way missed by a few cm is joined again from where the truck stands (docs/plans/2026-12-31-rejoin-the-way.md)."""
import math
from pathlib import Path
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_b_approach import _across  # noqa: E402

from forklift_core.planning import b_approach as ba  # noqa: E402
from forklift_core.planning import rejoin as rj  # noqa: E402
from forklift_core.planning.geometry import Pose2D  # noqa: E402


@pytest.fixture(scope="module")
def way():
    got, _ = _across(2.40)
    assert got.plan.success
    p = got.plan.approach
    return p.poses, p.directions, p.curvatures_inv_m


def _missed(way, at, beside_m, turned_rad):
    """What is left of ``way`` from sample ``at``, and the truck ``beside_m`` beside it there."""
    poses, directions, curvatures = way
    x, y, yaw = poses[at]
    start = Pose2D(x - beside_m * math.sin(yaw), y + beside_m * math.cos(yaw), yaw + turned_rad)
    return (poses[at:], directions[at:], curvatures[at:]), start


def _rejoined(monkeypatch, way, at, beside_m, turned_rad, **kw):
    left, start = _missed(way, at, beside_m, turned_rad)
    monkeypatch.setattr(ba, "_search", lambda *a, **k: pytest.fail("a whole new search"))
    whole = ba.plan_approach
    monkeypatch.setattr(ba, "plan_approach", lambda *a, **k: whole(*a, **{**k, "start_rear": start, "on_way": left}))
    began = time.monotonic()
    got, _ = _across(2.40, **kw)
    return got, start, left, time.monotonic() - began


@pytest.mark.parametrize("beside_m, turned_rad", [(0.03, 0.0), (-0.03, 0.02), (0.02, -0.03), (0.0, 0.0)])
def test_missed_by_a_few_cm_it_joins_what_is_left(monkeypatch, way, beside_m, turned_rad):
    got, start, left, took = _rejoined(monkeypatch, way, len(way[0]) // 3, beside_m, turned_rad, permit_clearance_m=0.04)
    assert got.plan.success, got.plan.status
    path = got.plan.approach
    assert path.poses[0] == pytest.approx([start.x_m, start.y_m, start.yaw_rad])
    assert path.poses[-1] == pytest.approx(left[0][-1], abs=1e-6)  # the same stop
    assert len(path.poses) == len(path.directions) == len(path.curvatures_inv_m)
    steps = np.hypot(*np.diff(path.poses[:, :2], axis=0).T)
    assert steps.max() < 0.2 and path.length_m == pytest.approx(steps.sum(), abs=0.02)
    assert np.abs(path.curvatures_inv_m).max() <= np.abs(way[2]).max() + 1e-9
    assert took < 3.0


def test_no_stroke_too_short_to_drive(monkeypatch, way):
    got, _, left, _ = _rejoined(monkeypatch, way, len(way[0]) // 3, 0.03, 0.02, permit_clearance_m=0.04)
    first = rj.strokes_m(got.plan.approach.poses, got.plan.approach.directions)
    was = rj.strokes_m(left[0], left[1])
    assert min(first) >= min(rj.STROKE_LEAST_M, min(was)) - 1e-6


def test_the_way_drives_as_drawn(monkeypatch, way):
    """Each sample is reached from the one before it with the gear and the curvature told for it."""
    from forklift_core.planning.hybrid_astar import _advance

    got, _, _, _ = _rejoined(monkeypatch, way, len(way[0]) // 3, 0.03, 0.02, permit_clearance_m=0.04)
    p = got.plan.approach
    for a, b, d, k in zip(p.poses, p.poses[1:], p.directions[1:], p.curvatures_inv_m[1:]):
        chord = math.hypot(b[0] - a[0], b[1] - a[1])
        arc = chord if abs(k) < 1e-9 else 2 / abs(k) * math.asin(min(1.0, chord * abs(k) / 2))
        assert _advance(tuple(a), d * arc, k)[:2] == pytest.approx(b[:2], abs=2e-3)


def test_a_way_something_stands_in_now_is_no_answer(monkeypatch, way):
    left, start = _missed(way, len(way[0]) // 3, 0.03, 0.0)
    free = rj.join(start, left, lambda pose, margin: True, lambda pose, margin: True, 0.04, 0.30)
    assert free is not None
    x, y, _ = left[0][-1]
    assert rj.join(start, left, lambda p, m: True, lambda p, m: math.dist(p[:2], (x, y)) > 0.05, 0.04, 0.30) is None


def test_what_is_in_the_way_beside_the_first_of_it_is_joined_past(way):
    """Only what is driven has to be free: the way is met past the place."""
    left, start = _missed(way, len(way[0]) // 3, 0.03, 0.0)
    x, y, _ = left[0][2]
    got = rj.join(start, left, lambda p, m: math.dist(p[:2], (x, y)) > 0.01, lambda p, m: True, 0.04, 0.30)
    assert got is not None and got.poses[-1] == pytest.approx(left[0][-1], abs=1e-6)


def test_its_time_ended_there_is_none(way):
    left, start = _missed(way, len(way[0]) // 3, 0.03, 0.0)
    assert rj.join(start, left, lambda p, m: True, lambda p, m: True, 0.04, 0.30, until=time.monotonic() - 1.0) is None


def test_the_worker_joins_first_and_searches_where_it_cannot(monkeypatch, way):
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import MissionPlan

    asked, found = [], [True]

    def plan(*a, **k):
        asked.append((k.get("on_way") is not None, round(k.get("permit_clearance_m", 0.0), 3)))
        ok = k.get("on_way") is None or found[0]
        return ba.BApproach(MissionPlan(ok, "approach_only" if ok else "approach:no_way_back"), 0.3, (), None, 1.0)
    monkeypatch.setattr(ba, "plan_approach", plan)
    job = {"args": (None, None), "kwargs": {"permit_clearance_m": 0.06}, "begins": pw.AISLE_LESS_M,
           "rejoin": {"way": way, "until": time.monotonic() + 10.0}}
    got = pw._run("plan_approach", job)
    assert got["rejoined"] is True and asked == [(True, 0.0)]
    asked.clear()
    found[0] = False
    got = pw._run("plan_approach", job)
    assert got["result"].success and not got.get("rejoined")
    assert asked == [(True, 0.0), (True, 0.06), (True, 0.04), (False, 0.0)]
