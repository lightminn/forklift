"""Turning where the truck stands (planning/spot_turn.py): the company's aisle at the truck's scale."""
from __future__ import annotations

import math
import time
from dataclasses import replace
from math import cos, pi, sin
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.planning import hybrid_astar as ha
from forklift_core.planning import spot_turn as st
from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle

K = 0.300  # what the truck's steering surely reaches
BOX = Footprint(1.29, 0.17, 0.36)
BOUNDS = Bounds(-4.0, 4.0, -4.0, 4.0)
CONFIG = ha.PlannerConfig(curvature_limit_inv_m=K, clearance_m=0.06, max_expansions=4000, primitive_length_m=0.5,
                          obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp", yaw_resolution_rad=pi / 36)


def aisle(wide):
    return tuple(Rectangle(0.0, s * (wide / 2 + 0.5), 8.0, 1.0, 0.0) for s in (1, -1))


def checked(plan, start, goal, obstacles):
    """Every sample free, each step what its gear and curvature say, the ends exact."""
    free = ha.make_checker(obstacles, BOX, BOUNDS, None)
    assert np.allclose(plan.poses[0], start) and np.allclose(plan.poses[-1][:2], goal[:2], atol=1e-6)
    assert abs(ha._wrap(plan.poses[-1][2] - goal[2])) < 1e-6
    assert len(plan.poses) == len(plan.directions) == len(plan.curvatures_inv_m)
    assert np.abs(plan.curvatures_inv_m).max() <= K + 1e-9
    total = 0.0
    for a, b, gear, bend in zip(plan.poses[:-1], plan.poses[1:], plan.directions[1:], plan.curvatures_inv_m[1:], strict=True):
        assert free.free(tuple(b), CONFIG.clearance_m - 1e-9)
        d = float(np.hypot(*(b[:2] - a[:2])))
        mid = a[2] + ha._wrap(b[2] - a[2]) / 2
        assert (b[0] - a[0]) * cos(mid) * gear + (b[1] - a[1]) * sin(mid) * gear == pytest.approx(d, abs=1e-4)
        assert ha._wrap(b[2] - a[2]) == pytest.approx(gear * d * bend, abs=1e-3)
        total += d
    assert plan.length_m == pytest.approx(total, abs=0.02)


def test_the_truck_is_turned_across_an_aisle_the_search_has_no_way_in():
    walls, start, goal = aisle(1.98), (0.0, 0.0, 0.0), (0.4, -0.5, pi / 2)
    assert not ha.plan_hybrid_astar(Pose2D(*start), Pose2D(*goal), walls, BOX, BOUNDS, CONFIG).success
    plan = st.plan(Pose2D(*start), Pose2D(*goal), walls, BOX, BOUNDS, CONFIG, deadline=time.monotonic() + 20)
    assert plan.success, plan.status
    checked(plan, start, goal, walls)
    assert st.gear_changes(plan) >= 3  # nothing less turns it with 3.3 m of radius


def test_a_join_that_is_there_is_found_before_the_others_are_searched_through(monkeypatch):
    """ws1 34206, 2026-12-27: on the map the truck had made itself, its walls a cell nearer, 60 joins with no way took 45 s to their limit
    before the first that has one: 48 s, "timeout", and the round stood. The blocks and the gap between them as that map had them."""
    walls = (Rectangle(-1.507, -1.6, 3.0, 1.352, 0.0), Rectangle(2.593, -1.6, 1.8, 1.352, 0.0), Rectangle(3.5, -2.4, 13.0, 0.5, 0.0),
             Rectangle(3.5, 1.85, 13.0, 0.5, 0.0), Rectangle(2.6, 1.1375, 0.555, 0.395, 0.0))
    monkeypatch.setattr(st, "JOIN_EXPANSIONS", st.FIRST_EXPANSIONS)
    start, goal, config = (0.4, 0.0, 0.0), (2.6, -0.649, pi / 2), replace(CONFIG, clearance_m=0.03, xy_resolution_m=0.2)
    plan = st.plan(Pose2D(*start), Pose2D(*goal), walls, BOX, Bounds(-2.9, 9.9, -2.14, 1.585), config, deadline=time.monotonic() + 30)
    assert plan.success, plan.status


def test_strokes_turn_one_way_and_change_gear_each_time():
    checker = ha.make_checker(aisle(1.98), BOX, BOUNDS, None)
    for turn in (1, -1):
        got = st.strokes((0.4, -0.5, pi / 2), turn, 1, checker, CONFIG)
        assert got and all(b[1] == -a[1] for a, b in zip(got[:-1], got[1:], strict=True))
        assert all(turn * ha._wrap(way[-1][2] - way[0][2]) > 0 for way, _, _ in got)
        assert all(a[0][-1] == b[0][0] for a, b in zip(got[:-1], got[1:], strict=True))


def test_no_room_at_all_ends_as_no_way():
    """A box with 8 cm round the truck: no stroke, so the failure, and at once."""
    box = Footprint(1.29, 0.17, 0.36)
    tight = (Rectangle(0.56, 0.95, 3.0, 1.0, 0.0), Rectangle(0.56, -0.95, 3.0, 1.0, 0.0),
             Rectangle(1.87, 0.0, 1.0, 3.0, 0.0), Rectangle(-0.75, 0.0, 1.0, 3.0, 0.0))
    began = time.monotonic()
    got = st.plan(Pose2D(0, 0, 0), Pose2D(0.0, 0.0, 0.02), tight, box, BOUNDS, CONFIG, deadline=time.monotonic() + 5)
    assert not got.success and got.status in ("no_path", "invalid_goal") and time.monotonic() - began < 5


def test_an_end_in_a_wall_is_said_as_the_search_says_it():
    walls = aisle(1.98)
    assert st.plan(Pose2D(0, 0.7, 0), Pose2D(0, 0, 0), walls, BOX, BOUNDS, CONFIG).status == "invalid_start"
    assert st.plan(Pose2D(0, 0, 0), Pose2D(0, 0.7, 0), walls, BOX, BOUNDS, CONFIG).status == "invalid_goal"


def test_the_time_given_is_kept():
    began = time.monotonic()
    got = st.plan(Pose2D(0, 0, 0), Pose2D(0.4, -0.5, pi / 2), aisle(1.98), BOX, BOUNDS, CONFIG, deadline=began)
    assert got.status == "timeout" and time.monotonic() - began < 0.5


def test_a_barred_way_is_not_taken_by_the_strokes_either():
    """What held the truck once is left out of the next way: at the start in the gear it drives, at the goal in the gear it arrives in."""
    start, goal = (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)
    for gear in (1, -1):
        for end, k in ((start, 1), (goal, -1)):
            plan = st.plan(Pose2D(*start), Pose2D(*goal), (), BOX, BOUNDS, CONFIG, deadline=time.monotonic() + 20, barred=((*end, gear),))
            assert plan.success, plan.status
            checked(plan, start, goal, ())
            assert int(plan.directions[k]) == -gear


def test_no_sample_of_a_stroke_is_at_a_barred_way():
    bar = (0.21, 0.0, 0.0, 1)
    plan = st.plan(Pose2D(0, 0, 0), Pose2D(-0.41986368669068636, -0.011038894112292199, 0.024), (), BOX, BOUNDS, CONFIG, barred=(bar,))
    assert plan.success and not any(ha._through_bar(tuple(q), int(g), (bar,)) for q, g in zip(plan.poses[1:], plan.directions[1:], strict=True))


def test_standing_at_the_goal_nothing_is_driven():
    plan = st.plan(Pose2D(0, 0, 0), Pose2D(0, 0, 0), (), BOX, BOUNDS, CONFIG)
    assert plan.success and plan.length_m == 0.0


@pytest.mark.parametrize("start", [(-3.5, 1.2, 0.0), (-3.0, -1.0, pi / 2), (-2.5, 0.0, 0.0)])
def test_between_two_walls_it_lines_up_before_them_and_goes_straight_in(start):
    """A trailer 1.35 m wide inside, the pallets' line 0.43 m off its left wall: 5 cm kept on that side."""
    walls = [Rectangle(1.0, 0.43 + 0.5, 3.0, 1.0, 0.0), Rectangle(1.0, -0.92 - 0.5, 3.0, 1.0, 0.0)]
    config = replace(CONFIG, clearance_m=0.05)
    bounds = Bounds(-6.0, 3.0, -3.0, 3.0)
    for x in (0.3, 0.7, 1.1):
        got = st.search(Pose2D(*start), Pose2D(x, 0.0, 0.0), walls, BOX, bounds, config, deadline=time.monotonic() + 24)
        assert got.success, (x, got.status)
        ends = np.asarray(got.poses[[0, -1]], float)
        assert np.allclose(ends, [start, (x, 0.0, 0.0)], atol=0.02)
        checker = ha.make_checker(walls, BOX, bounds, None)
        assert all(checker.free(tuple(q), 0.045) for q in got.poses)
        assert np.hypot(*np.diff(got.poses[:, :2], axis=0).T).max() < 0.11 and got.length_m < 12.0


def test_a_way_found_first_is_kept_when_the_time_runs_out_after_it(monkeypatch):
    """Codex 2026-12-27: more than FEW_CHANGES gear changes sent it looking on, and a later failure was what came back."""
    found = SimpleNamespace(success=True, status="success", directions=np.array([1, -1] * 8))
    none = SimpleNamespace(success=False, status="timeout")
    monkeypatch.setattr(st.ha, "plan_hybrid_astar", lambda *a, **k: none)
    monkeypatch.setattr(st, "lined_up", lambda *a, **k: None)
    monkeypatch.setattr(st, "plan", lambda *a, shots=False, **k: found if shots else none)
    assert st.search(None, None, (), None, None, None, deadline=time.monotonic() + 5) is found


@pytest.mark.parametrize("left_m, off", [(2.5, 0.0), (2.5, 0.01), (2.5, -0.03), (0.8, 0.0), (0.8, -0.01), (0.8, -0.03)])
def test_a_truck_a_centimetre_off_its_line_between_walls_goes_on_without_driving_out(left_m, off):
    """HIL 2026-12-27, a pallet carried into a trailer: 0.8 m before the place and 1 cm beside its line it drove out 1.6 m to come in
    again, and put the pallet down 0.29 m short."""
    walls = [Rectangle(1.0, 0.39 + 0.5, 3.0, 1.0, 0.0), Rectangle(1.0, -0.92 - 0.5, 3.0, 1.0, 0.0)]
    box, bounds, config = Footprint(1.42, 0.17, 0.345), Bounds(-6.0, 3.0, -3.0, 3.0), replace(CONFIG, clearance_m=0.005)
    start, goal = Pose2D(1.0 - left_m, off, 0.01), Pose2D(1.0, 0.0, 0.0)
    got = st.straight_on(start, goal, walls, box, bounds, config)
    assert got is not None and got.directions.min() > 0 and got.length_m < left_m + 0.05
    assert abs(got.poses[-1][1]) <= st.BESIDE_MOST_M + 1e-6 and got.poses[-1][0] == pytest.approx(1.0, abs=1e-6)
    checker = ha.make_checker(walls, box, bounds, None)
    assert all(checker.free(tuple(q), 0.004) for q in got.poses)


@pytest.mark.parametrize("start", [(0.0, 0.2, 0.0), (0.0, 0.0, 0.2)], ids=("far beside", "turned"))
def test_anything_else_is_searched_for(start):
    assert st.straight_on(Pose2D(*start), Pose2D(1.0, 0.0, 0.0), (), BOX, BOUNDS, CONFIG) is None


def test_only_the_straight_between_the_walls_goes_nearer_to_them():
    """Lead 2026-12-27: what is given up beside a trailer's walls is not given up on the ground before it."""
    walls = [Rectangle(2.5, 0.43 + 0.5, 3.0, 1.0, 0.0), Rectangle(2.5, -0.92 - 0.5, 3.0, 1.0, 0.0)]  # from x = 1 on
    tight, usual, bounds = Footprint(1.42, 0.17, 0.345), Footprint(1.42, 0.17, 0.36), Bounds(-6.0, 4.5, -3.0, 3.0)
    near, config = replace(CONFIG, clearance_m=0.005), replace(CONFIG, clearance_m=0.06)
    inside, ground = Pose2D(2.0, 0.0, 0.0), Pose2D(-3.0, 0.8, 0.3)
    wide = ha.make_checker(walls, usual, bounds, None)
    for start, goal in ((ground, inside), (inside, ground)):
        got = st.by_straights(start, goal, walls, (tight, usual), bounds, (near, config))
        assert got.success
        for (x, y, yaw), k in zip(got.poses, got.curvatures_inv_m):
            assert wide.free((x, y, yaw), 0.055) or (abs(k) < 1e-9 and abs(y) < 1e-6 and abs(yaw) < 1e-6), (x, y, yaw, k)
        assert got.poses[0][:2] == pytest.approx((start.x_m, start.y_m)) and math.dist(got.poses[-1][:2], (goal.x_m, goal.y_m)) < 0.06


def test_a_truck_a_little_turned_between_the_walls_is_evened_out_on_its_way_out():
    walls = [Rectangle(2.5, 0.89, 3.0, 1.0, 0.0), Rectangle(2.5, -1.46, 3.0, 1.0, 0.0), Rectangle(4.1, 0.0, 0.2, 3.0, 0.0)]  # Codex 2026-12-27
    tight, usual, bounds = Footprint(1.42, 0.17, 0.345), Footprint(1.42, 0.17, 0.36), Bounds(-6.0, 4.5, -3.0, 3.0)
    configs = (replace(CONFIG, clearance_m=0.005), replace(CONFIG, clearance_m=0.06))
    start = Pose2D(2.0, 0.0, math.radians(-4.0))
    got = st.by_straights(start, Pose2D(-3.0, -0.8, 0.0), walls, (tight, usual), bounds, configs)
    assert got.success and abs(got.curvatures_inv_m[1]) >= 0.1 and st.kept(got, start, Pose2D(-3.0, -0.8, 0.0), ha.make_checker(walls, usual, bounds, None), 0.06)
    near = ha.make_checker(walls, tight, bounds, None)
    assert all(near.free(tuple(q), 0.004) for q in got.poses)
    assert st.by_straights(Pose2D(1.9, 0.14, 0.0), Pose2D(-3.0, -0.8, 0.0), walls, (tight, usual), bounds, configs).status == "invalid_start"


@pytest.mark.parametrize("y, yaw", [(0.10, 0.0), (0.09, -0.01), (-0.10, 0.0)], ids=("left", "a little turned", "right"))
def test_a_truck_that_stands_nearer_to_a_wall_as_drawn_than_it_is_taken_wide_goes_straight_out(y, yaw):
    """The company's trailer (HIL 2027-01-02): the pallet picked up, its walls drawn 2 cm nearer than they are, and no way out for 300 s."""
    walls = [Rectangle(2.5, side * (0.44 + 0.5), 3.0, 1.0, 0.0) for side in (1, -1)]  # from x = 1 on
    bounds, configs = Bounds(-6.0, 4.5, -3.0, 3.0), (replace(CONFIG, clearance_m=0.005), replace(CONFIG, clearance_m=0.06))
    tight, usual, own = (Footprint(1.42, 0.17, half) for half in (0.345, 0.36, 0.315))
    start, goal = Pose2D(2.0, y, yaw), Pose2D(-3.0, -0.8, 0.0)
    assert st.by_straights(start, goal, walls, (tight, usual), bounds, configs).status == "invalid_start"
    got = st.by_straights(start, goal, walls, (tight, usual, own), bounds, configs)
    assert got.success and st.kept(got, start, goal, ha.make_checker(walls, usual, bounds, None), 0.06)
    truck = ha.make_checker(walls, own, bounds, None)
    assert all(truck.free(tuple(q), 0.004) for q in got.poses)
    # to such a place it does not go, and where it stands with the room it had, its way is the one it was
    assert st.by_straights(goal, start, walls, (tight, usual, own), bounds, configs).status == "invalid_goal"
    there = Pose2D(2.0, 0.0, 0.0)
    a, b = (st.by_straights(there, goal, walls, f, bounds, configs) for f in ((tight, usual), (tight, usual, own)))
    assert a.success and np.array_equal(a.poses, b.poses)


def test_a_goal_behind_on_the_same_line_is_backed_to():
    """Codex 2026-12-27: 0.6 m back between the walls was no way, or 10.6 m out and in."""
    walls = [Rectangle(2.0, 0.88, 4.0, 1.0, 0.0), Rectangle(2.0, -1.47, 4.0, 1.0, 0.0)]
    box, bounds = Footprint(1.42, 0.17, 0.345), Bounds(-6.0, 4.5, -3.0, 3.0)
    got = st.straight_on(Pose2D(2.0, 0.005, 0.0), Pose2D(1.4, 0.005, 0.0), walls, box, bounds, replace(CONFIG, clearance_m=0.005))
    assert got is not None and got.directions.max() < 0 and got.length_m < 0.7


def test_a_curve_past_something_is_not_let_nearer_to_it():
    """Codex 2026-12-27: a post 0.42 m beside a curve 1 m across, passed by the clearance meant for a wall gone along."""
    post, start, goal = [Rectangle(2.0, 0.92, 0.02, 0.02, 0.0)], Pose2D(0.0, 0.0, 0.0), Pose2D(4.0, 1.0, 0.0)
    around = (post, Footprint(1.42, 0.17, 0.345), Bounds(-6.0, 6.0, -3.0, 3.0), replace(CONFIG, clearance_m=0.005))
    usual = ha.make_checker(post, Footprint(1.42, 0.17, 0.36), around[2], None)
    assert st.straight_on(start, goal, *around) is not None
    assert st.straight_on(start, goal, *around, ok=lambda plan: st.kept(plan, start, goal, usual, 0.06)) is None


def test_the_joins_by_one_curve_are_not_tried_twice(monkeypatch):
    """In vain they took the time the longer joins needed: given 1.15 s, a way found in 1.09 was not found any more (Codex, 2026-12-31)."""
    asked = []
    monkeypatch.setattr(st, "lined_up", lambda *a, **k: None)
    monkeypatch.setattr(ha, "plan_hybrid_astar", lambda a, b, *rest, **k: asked.append((rest[3].max_expansions, a, b)) or ha._failure("no_path"))
    assert not st.search(Pose2D(0.0, 0.0, 0.0), Pose2D(0.4, -0.5, pi / 2), aisle(1.98), BOX, BOUNDS, CONFIG).success
    each = {n: [ends for m, *ends in asked if m == n] for n in {m for m, *_ in asked}}
    assert set(each) == {st.SHOT["max_expansions"], st.FIRST_EXPANSIONS, st.JOIN_EXPANSIONS, CONFIG.max_expansions}
    assert len(each[st.SHOT["max_expansions"]]) == len(each[st.JOIN_EXPANSIONS]) > 20


@pytest.mark.parametrize("turning", ["timeout", "no_path"])
def test_out_of_time_in_the_turning_is_said_as_out_of_time(monkeypatch, turning):
    """The place to put is looked for again after a "timeout", and the round ends before it began on a "no_path"."""
    monkeypatch.setattr(st, "lined_up", lambda *a, **k: None)
    monkeypatch.setattr(ha, "plan_hybrid_astar", lambda *a, **k: ha._failure("no_path"))
    monkeypatch.setattr(st, "plan", lambda *a, **k: ha._failure(turning))
    assert st.search(Pose2D(0.0, 0.0, 0.0), Pose2D(1.0, 0.0, 0.0), (), BOX, BOUNDS, CONFIG, deadline=time.monotonic() + 5.0).status == turning
