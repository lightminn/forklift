"""The ladder's denser analytic intervals open the very nodes its first search opened (the interval only says at which
of them the goal is tried), so they take that search's nodes instead of opening them again: 47 -> 25 s for a start 25 cm
before the pallet (2026-12-22). The answer is the re-searched one's, field by field."""

import dataclasses
import math
import random
import time
import types

import numpy as np
import pytest

from forklift_core.planning import hybrid_astar, pallet_mission
from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle

FOOT, ZONE = Footprint(1.29, 0.17, 0.36), Bounds(-1.5, 6.0, -2.5, 2.5)


def config(**kw):
    return dataclasses.replace(pallet_mission.make_transport_planner_config(curvature_limit_inv_m=0.36), **kw)


def searched_again(start, goal, obstacles, cfg):
    """The ladder with every step searched from its start."""
    def fresh(*args, trail=None, **kwargs):
        return hybrid_astar.plan_hybrid_astar(*args, **kwargs)
    kept, pallet_mission.plan_hybrid_astar = pallet_mission.plan_hybrid_astar, fresh
    try:
        return pallet_mission._search(start, goal, obstacles, FOOT, ZONE, cfg, extended=False)
    finally:
        pallet_mission.plan_hybrid_astar = kept


def same(a, b):
    for f in dataclasses.fields(a):
        x, y = getattr(a, f.name), getattr(b, f.name)
        assert np.array_equal(x, y) if isinstance(x, np.ndarray) else x == y, f.name


def cases(n):
    rng = random.Random(4)
    for _ in range(n):
        yield (Pose2D(0.0, rng.uniform(-1, 1), rng.uniform(-1, 1)),
               Pose2D(rng.uniform(2, 4.4), rng.uniform(-1.2, 1.2), rng.uniform(-math.pi, math.pi)),
               [Rectangle(rng.uniform(1.5, 5), rng.uniform(-2, 2), 0.3, 0.3, 0.0)])


def test_a_step_entered_past_its_deadline_times_out_however_few_nodes_were_kept():
    # Codex 2026-12-22: two kept nodes and the interval 4 left nothing to walk, and the clock was not read
    cfg, trail = config(max_expansions=2, xy_resolution_m=0.1, yaw_resolution_rad=math.pi / 36), []
    start, goal = Pose2D(0.0, 0.0, 0.0), Pose2D(2.0, 1.0, 0.0)
    first = hybrid_astar.plan_hybrid_astar(start, goal, [], FOOT, ZONE, cfg, trail=trail)
    assert len(trail) == 2
    got = hybrid_astar.reconnect(trail, first, (8,), goal, [], FOOT, ZONE,
                                 dataclasses.replace(cfg, analytic_expansion_interval=4), deadline=0.0)
    assert (got.success, got.status, got.expanded_nodes) == (False, "timeout", 0)


@pytest.mark.parametrize("most, late, status, expanded", [
    (5, 1, "expansion_limit", 5),  # Codex r2: the clock ran out in the last shot -- the search does not look again
    (300, 1, "timeout", 256),
])
def test_the_clock_is_read_where_a_fresh_search_reads_it(monkeypatch, most, late, status, expanded):
    clock, start, goal = [0.0], Pose2D(0.0, 0.0, 0.0), Pose2D(2.0, 1.0, 0.0)
    cfg, trail = config(max_expansions=most, ladder_steps=2, xy_resolution_m=0.1, yaw_resolution_rad=math.pi / 36), []
    monkeypatch.setattr(hybrid_astar, "_connection", lambda *a, **k: (None, None, None, None))  # no shot connects
    first = hybrid_astar.plan_hybrid_astar(start, goal, [], FOOT, ZONE, cfg, trail=trail)
    assert len(trail) == most
    monkeypatch.setattr(hybrid_astar, "time", types.SimpleNamespace(monotonic=lambda: clock[0], perf_counter=time.perf_counter))
    shots = []

    def shot(*a, **k):
        shots.append(1)
        clock[0] = 10.0 if len(shots) >= late else 0.0
        return None, None, None, None

    monkeypatch.setattr(hybrid_astar, "_connection", shot)
    denser = dataclasses.replace(cfg, analytic_expansion_interval=4)
    again = hybrid_astar.reconnect(trail, first, (8,), goal, [], FOOT, ZONE, denser, deadline=5.0)
    clock[0], shots = 0.0, []
    fresh = hybrid_astar.plan_hybrid_astar(start, goal, [], FOOT, ZONE, denser, deadline=5.0)
    assert (again.status, again.expanded_nodes) == (fresh.status, fresh.expanded_nodes) == (status, expanded)


@pytest.mark.parametrize("most", [60, 150])
def test_the_ladder_answers_as_if_every_step_was_searched_from_its_start(most):
    ended = []
    for start, goal, obstacles in cases(40):
        cfg = config(max_expansions=most)
        got = pallet_mission._search(start, goal, obstacles, FOOT, ZONE, cfg, extended=False)
        same(got, searched_again(start, goal, obstacles, cfg))
        ended.append((got.success, len(got.search_attempts)))
    # the cases reach what is compared: found at a denser interval (steps 3-5), and never found
    assert any(ok and n >= 3 for ok, n in ended) and any(not ok and n == 5 for ok, n in ended), ended


def test_the_nodes_are_opened_once_for_the_first_search_and_its_denser_steps(monkeypatch):
    opened = []
    real = hybrid_astar.plan_hybrid_astar

    def seen(*args, **kwargs):
        opened.append(args[5].analytic_expansion_interval)
        return real(*args, **kwargs)
    monkeypatch.setattr(pallet_mission, "plan_hybrid_astar", seen)
    for start, goal, obstacles in cases(40):
        opened.clear()
        got = pallet_mission._search(start, goal, obstacles, FOOT, ZONE, config(max_expansions=60), extended=False)
        if len(got.search_attempts) == 5:
            assert opened == [8, 8]  # the first and the finer lattice's; 4, 2 and 1 from the first's nodes
            return
    raise AssertionError("no case went down the ladder")


@pytest.mark.parametrize("most, patience, connection", [(60, 2000, "reeds_shepp"), (60, 10, "reeds_shepp"), (60, 3, "dubins"),
                                                        (150, 40, "dubins")])
def test_a_ladder_with_capped_shots_answers_the_same_too(most, patience, connection):
    """docs/plans/2026-12-29-shorter-ways.md: the truck's ways are searched with a cap; a search that found nothing passed no shot
    over, so its nodes are the denser steps' too, up to where one passed over there ends them."""
    over = kept = 0
    for start, goal, obstacles in cases(40):
        cfg = config(max_expansions=most, shot_cap_m=0.0, shot_cap_patience=patience, goal_connection=connection)
        got = pallet_mission._search(start, goal, obstacles, FOOT, ZONE, cfg, extended=False)
        same(got, searched_again(start, goal, obstacles, cfg))
        kept += len(got.search_attempts) >= 3
        over += len(got.search_attempts) >= 3 and got.shot_fallback
    assert kept and over, (kept, over)


def test_past_its_deadline_a_step_from_the_kept_nodes_times_out():
    for start, goal, obstacles in cases(40):
        cfg, trail = config(max_expansions=60), []
        first = hybrid_astar.plan_hybrid_astar(start, goal, obstacles, FOOT, ZONE, cfg, trail=trail)
        if not first.success and first.status == "expansion_limit":
            got = hybrid_astar.reconnect(trail, first, (8,), goal, obstacles, FOOT, ZONE,
                                         dataclasses.replace(cfg, analytic_expansion_interval=1), deadline=0.0)
            assert (got.success, got.status) == (False, "timeout")
            return
    raise AssertionError("no case ran out")
