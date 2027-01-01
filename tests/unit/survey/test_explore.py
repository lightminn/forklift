"""The autonomous survey explorer on synthetic rooms (plan A-v6 6.6, CPU stage PR-1)."""

from __future__ import annotations

import dataclasses
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))

import explore_scenes  # noqa: E402
from room_sim import FOOTPRINT, ISAAC_MOUNT, TRUCK_MOUNT, MOUNT, Room, coverage, run  # noqa: E402

from forklift_core import kernels  # noqa: E402
from forklift_core.planning import hybrid_astar  # noqa: E402
from forklift_core.planning.hybrid_astar import PlannerConfig, PlanResult  # noqa: E402
from forklift_core.survey import explore  # noqa: E402
from forklift_core.survey.explore import (  # noqa: E402
    FREE,
    OCCUPIED,
    UNKNOWN,
    ExploreConfig,
    ExploreMap,
    Explorer,
    from_site,
    frontier_clusters,
    to_site,
)
from forklift_core.survey.standing_match import StandingMatcher  # noqa: E402

PLANNER = PlannerConfig(curvature_limit_inv_m=0.36, clearance_m=0.10, max_expansions=20000, primitive_length_m=0.3,
                        obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp")


SEARCH_READ_S = 0.27  # what the 256 nodes between two of the search's looks at its clock take on the laptop (2026-12-31)


@pytest.fixture(autouse=True)
def searches_end_by_their_nodes(monkeypatch):
    """The limits in seconds as on the laptop, whatever else the node runs: the clock goes on by ``SEARCH_READ_S`` with each
    look of the way search, and stands for everything else. On a busy node a search that took 2.3 s there ended without a
    way, and the rooms were left unseen."""
    now = [1000.0]

    def searching():
        now[0] += SEARCH_READ_S
        return now[0]
    for module, clock in ((hybrid_astar, searching), (explore, lambda: now[0])):
        monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=clock))


def factory(config=None):
    def make(zone, start, home=None):
        return Explorer(zone, start, FOOTPRINT, PLANNER, config or ExploreConfig(plan_deadline_s=2.0), home_rear=home)
    return make


ROOMS = {
    "rectangle": (Room(-1.0, 9.0, -3.0, 3.0), (0.5, 0.0, 0.0)),
    "l_shape": (Room(-1.0, 9.0, -3.0, 6.0, boxes=[(-1.0, 4.0, 1.5, 6.0)]), (0.5, -0.5, 0.0)),
    "pillars": (Room(-1.0, 9.0, -3.0, 3.0, boxes=[(2.5, 3.1, -1.6, -1.0), (2.5, 3.1, 1.0, 1.6), (5.5, 6.1, -0.3, 0.3)]),
                (0.5, 0.0, 0.0)),
    "dead_end": (Room(-1.0, 10.0, -3.0, 3.0, boxes=[(3.0, 10.0, -3.0, -0.6), (3.0, 7.0, 1.2, 3.0)]), (0.5, 0.3, 0.0)),
}


def zone_of(room):
    return (room.x0, room.x0 + room.occ.shape[0] * room.res, room.y0, room.y0 + room.occ.shape[1] * room.res)


@pytest.mark.parametrize("name", sorted(ROOMS))
def test_rooms_complete_cover_and_return(name):
    room, start = ROOMS[name]
    ex, path, legs = run(room, zone_of(room), start, factory())
    left = ex.left()
    assert ex.end == ("partial" if left else "complete"), ex.events[-5:]
    assert sum(u["size_m"] for u in left) <= 1.5, left  # corners not worth their way, told
    assert coverage(room, ex) >= 0.90
    assert not room.overlaps(path)
    x, y, yaw = path[-1]
    assert math.hypot(x - start[0], y - start[1]) <= 0.3
    if name != "rectangle":  # the rectangle is seen whole from the start; the others need a drive
        assert legs >= 2


@pytest.mark.parametrize("name", sorted(ROOMS))
def test_the_rooms_are_covered_with_the_lidar_turned_as_the_truck_s_is(name):
    room, start = ROOMS[name]
    ex, path, _ = run(room, zone_of(room), start, factory(), mount=TRUCK_MOUNT)
    assert ex.end in ("complete", "partial") and coverage(room, ex) >= 0.90 and not room.overlaps(path)
    assert math.hypot(path[-1][0] - start[0], path[-1][1] - start[1]) <= 0.3


@pytest.mark.parametrize("mast_deg", [0.0, 10.0])
def test_real_zone_handover_at_m3_returns_to_start_t(mast_deg):
    # the widened default zone (plan 6.3, PR-4), the handover at M3 (x 4.0 m), the return to the start T
    room = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.4, 1.5, 2.5), (1.5, 2.5, -2.5, -1.7)])
    home = (0.0, 0.0, 0.0)
    # the explorer is told what its own body hides, as the probe tells it from the bridge's self mask: without that it
    # drove twice to stands whose cells lay behind the mast, saw nothing there and parked them (2026-12-22)
    blind = ((-math.radians(mast_deg), math.radians(mast_deg)),) if mast_deg else ()
    ex, path, legs = run(room, (-1.0, 7.0, -2.5, 2.5), (4.0, 0.0, 0.0), factory(ExploreConfig(blind_rad=blind, worth_cells_per_m=0.0)),
                         home=home, mast_deg=mast_deg)
    assert ex.end == "complete", ex.events[-5:]
    assert legs >= 2  # at least one exploring leg besides the return
    assert not room.overlaps(path)
    x, y, yaw = path[-1]
    assert math.hypot(x - home[0], y - home[1]) <= 0.3 and abs(math.remainder(yaw - home[2], 2 * math.pi)) <= 0.17
    assert coverage(room, ex, mast_deg=mast_deg) >= 0.90


@pytest.mark.parametrize("matched", [True, False])
def test_heading_bias_keeps_clear_of_walls(matched):
    room, start = ROOMS["pillars"]
    # plan 6.6: the run goes to its end and never touches a truth wall. As the real survey drives: its looks matched
    # every metre out and every 3 m home
    how = {"matcher": StandingMatcher(FOOTPRINT, MOUNT), "look_every_m": 1.0, "return_look_every_m": 3.0} if matched else {}
    ex, path, legs = run(room, zone_of(room), start, factory(), heading_bias_per_m=math.radians(0.5), **how)
    assert ex.end in ("complete", "partial") if matched else ex.end in ("complete", "partial", "return_failed"), ex.end
    assert legs >= 2
    if not matched and room.overlaps(path):  # this alone is the known failure: the end and the legs above still count
        pytest.xfail("without matching nothing holds the position and the truck touches a truth wall at 0.5 degrees a "
                     "metre. The real survey matches its looks (--explore-pose match, the default); --explore-pose "
                     "odom warns on the page and the terminal (2026-12-22)")
    assert not room.overlaps(path)


def _left_by(worth, reach=0.0, room=None, start=(1.0, 0.0, 0.0), zone=None):
    room = room or Room(-1.0, 13.0, -3.0, 3.0, boxes=[(11.4, 12.4, -3.0, -2.2), (3.2, 4.4, 2.4, 3.0)])
    ex, path, _ = run(room, zone or zone_of(room), start, factory(ExploreConfig(worth_cells_per_m=worth, reach_m=reach, path_budget_m=1e3)))
    p = np.asarray(path)
    assert not room.overlaps(path)
    return ex, float(np.hypot(*np.diff(p[:, :2], axis=0).T).sum()), p


def test_a_corner_that_shows_little_for_its_way_is_left_and_told():
    every, every_m, _ = _left_by(0.0)
    ex, m, _ = _left_by(ExploreConfig().worth_cells_per_m)
    left, few = ex.left(), sum(u["size_m"] for u in every.left())
    assert m < every_m - 3.0 and any(u["why"] == "far" for u in left), (m, every_m, left)
    assert sum(u["size_m"] for u in left) <= few + 3.0 and all(u["why"] in ("far", "no_way", "slow", "looked") for u in left), left


def test_an_open_door_is_driven_through_no_farther_than_the_reach():
    # a room of 6 x 5 m whose door opens on a corridor 24 m long each way
    room = Room(-20.0, 28.0, -2.6, 5.4, boxes=[(-20.0, -1.4, -2.6, 2.6), (6.0, 28.0, -2.6, 2.6), (-1.4, 2.8, 2.4, 2.6), (4.8, 6.0, 2.4, 2.6)])
    ex, _m, p = _left_by(8.0, reach=8.0, room=room, start=(0.0, 0.0, 0.0), zone=(-12.0, 12.0, -12.0, 12.0))
    assert ex.end in ("complete", "partial"), ex.end
    assert p[:, 1].max() > 2.6  # it went through
    assert np.hypot(p[:, 0], p[:, 1]).max() <= 9.5  # nor round by way of what lies past it


def test_unreachable_frontier_parks_and_ends_partial():
    # a 0.5 m gap (narrower than the truck) into an unseen room: its frontier is parked, the survey is partial
    room = Room(-1.0, 9.0, -3.0, 6.0, boxes=[(-1.0, 3.75, 2.0, 2.4), (4.25, 9.0, 2.0, 2.4)])
    ex, path, legs = run(room, zone_of(room), (0.5, 0.0, 0.0), factory())
    assert ex.end == "partial"
    assert any(e["event"] == "parked" for e in ex.events)
    assert not room.overlaps(path)


def test_budget_ends_partial_and_returns():
    room, start = ROOMS["dead_end"]
    ex, path, legs = run(room, zone_of(room), start, factory(ExploreConfig(path_budget_m=6.0, plan_deadline_s=0.5)))
    assert ex.end == "partial"
    assert any(e["event"] == "budget" for e in ex.events)
    gotos = [e for e in ex.events if e["event"] == "goto"]
    assert all(e["length_m"] <= e["budget_left_m"] for e in gotos)  # no leg leaves past the budget


def test_map_ignores_invalid_beams_and_own_body():
    cfg = ExploreConfig()
    m = ExploreMap((-1.0, 5.0, -2.0, 2.0), cfg)
    rear = (0.0, 0.0, 0.0)
    ranges = np.array([np.nan, np.inf, 0.05, 0.5, 2.5, 2.5])  # nan, inf, inside range_min, own forks, two walls
    angles = np.array([0.5, 1.0, 1.5, 0.0, math.pi / 2, -math.pi / 2])
    for _ in range(3):
        for r, a in zip(ranges, angles, strict=True):
            m.add_scan((0.22, 0.0, 0.0), [r], a, 0.0, rear, FOOTPRINT)
    st = m.states()
    # no cell along the nan / inf / short beams' directions, beyond the truck, turned free or occupied
    for a in (0.5, 1.0):
        i, j = m.cell(0.22 + 2.5 * math.cos(a), 2.5 * math.sin(a))
        assert st[i, j] == UNKNOWN
    i, j = m.cell(0.72, 0.0)  # the forks' return (inside the outline + margin) marks nothing
    assert st[i, j] != OCCUPIED
    i, j = m.cell(0.22, 2.5)
    assert st[i, j] == OCCUPIED
    i, j = m.cell(0.22, 1.2)
    assert st[i, j] == FREE


def test_one_scan_never_decides():
    room, start = ROOMS["rectangle"]
    ex = factory()(zone_of(room), start)
    lidar, r, a0, da = room.scan(start)
    ex.observe(lidar, r, a0, da, start)
    assert ex.decide(start, 0.0, 0.0).kind == "wait"
    ex.observe(lidar, r, a0, da, start)
    assert ex.decide(start, 0.0, 0.0).kind != "wait" or ex.map.scans >= 2


def _fake_plan(length):
    poses = np.array([[0.0, 0.0, 0.0]]) if length == 0 else np.array([[0.0, 0.0, 0.0], [length, 0.0, 0.0]])
    return PlanResult(True, "success", poses, np.ones(len(poses), np.int8), np.zeros(len(poses)), float(length), 1)


def _looked(room, start, config=None):
    ex = factory(config)(zone_of(room), start)
    for _ in range(3):
        lidar, r, a0, da = room.scan(start)
        ex.observe(lidar, r, a0, da, start)
    return ex


def test_zero_length_plan_is_no_leg(monkeypatch):
    room, start = ROOMS["l_shape"]
    ex = _looked(room, start)
    answers = iter([_fake_plan(0), _fake_plan(2.0)])
    monkeypatch.setattr(ex, "_plan", lambda rear, goal, grid, deadline_s=None: next(answers))
    d = ex.decide(start, 0.0, 0.0)
    assert d.kind == "goto" and d.plan.length_m == 2.0


def test_scans_without_usable_beams_do_not_count():
    room, start = ROOMS["rectangle"]
    ex = factory()(zone_of(room), start)
    lidar, r, a0, da = room.scan(start)
    for _ in range(3):
        ex.observe(lidar, np.full_like(r, np.nan), a0, da, start)
    assert ex.decide(start, 0.0, 0.0).kind == "wait"
    assert ex.decide(start, 1e4, 0.0).end == "aborted"  # no evidence by the time budget is no 'complete'


def test_cluster_left_untried_by_the_cap_is_not_failed(monkeypatch):
    room = Room(-1.0, 9.0, -3.0, 6.0, boxes=[(2.0, 2.6, -3.0, 0.8), (2.0, 2.6, 1.6, 6.0)])  # a wall with one door
    start = (0.3, 1.2, 0.0)
    ex = _looked(room, start, ExploreConfig(max_plans=1, max_plans_per_cluster=1))
    states = ex.map.states()
    clusters = [m for m in frontier_clusters(states, ex.map.in_zone, 6)
                if ex._behind(states, m) >= ex.cfg.min_gain_cells]
    fail = PlanResult(False, "no_path", np.zeros((0, 3)), np.zeros(0, np.int8), np.zeros(0), 0.0, 0)
    calls = []
    monkeypatch.setattr(ex, "_plan", lambda rear, goal, grid, deadline_s=None: calls.append(goal) or fail)
    d = ex.decide(start, 0.0, 0.0)
    # one candidate planned: the cluster still has candidates, so nothing is failed and the next decision goes on
    assert d.kind == "wait" and d.note["untried_left"]
    assert not ex.failures
    while not ex.failures and len(calls) < 500:
        ex.decide(start, 0.0, 0.0)
    # the first failure comes only once every candidate of that cluster has been planned, each exactly once
    assert ex.failures and len(calls) > 1 and len(set(calls)) == len(calls)
    assert clusters


def test_site_frame_round_trip_with_a_rotated_start():
    start_t = (3.0, -1.0, 0.7)
    pose = (4.2, 0.5, 1.9)
    back = from_site(to_site(pose, start_t), start_t)
    assert np.allclose(back[:2], pose[:2]) and abs(math.remainder(back[2] - pose[2], 2 * math.pi)) < 1e-12
    assert np.allclose(to_site(start_t, start_t), (0.0, 0.0, 0.0))


def test_narrow_scans_do_not_count():
    # usable beams in one direction only: a blind survey, not an exhausted one (Codex code round 2)
    room, start = ROOMS["rectangle"]
    ex = factory()(zone_of(room), start)
    lidar, r, a0, da = room.scan(start)
    narrow = np.full_like(r, np.nan)
    narrow[:21] = r[:21]
    for _ in range(3):
        ex.observe(lidar, narrow, a0, da, start)
    assert ex.decide(start, 0.0, 0.0).kind == "wait"


def test_behind_at_the_grid_edge():
    room, start = ROOMS["rectangle"]
    ex = Explorer(zone_of(room), start, FOOTPRINT, PLANNER, ExploreConfig(margin_m=0.3))
    states = ex.map.states()
    edge = np.array([[ex.map.nx - 1, j] for j in range(5, 15)])
    assert ex._behind(states, edge) >= 0


def test_records_cleared_when_a_leg_is_taken(monkeypatch):
    room, start = ROOMS["l_shape"]
    ex = _looked(room, start, ExploreConfig(path_budget_m=10.0))
    ex.budget_limited.add((99, 99))
    ex.tried_goals[(99, 99)] = {(0.0, 0.0, 0.0)}
    monkeypatch.setattr(ex, "_plan", lambda rear, goal, grid, deadline_s=None: _fake_plan(2.0))
    assert ex.decide(start, 0.0, 0.0).kind == "goto"
    assert not ex.budget_limited and not ex.tried_goals


def test_coverage_counts_a_narrow_corridor_start():
    # a 0.96 m wide corridor: the start fits, the lattice points around it may not (Codex code round 3)
    room = Room(-1.0, 8.0, -0.48, 0.48)
    ex = factory()((-1.0, 8.0, -0.48, 0.48), (0.5, 0.0, 0.0))
    ex.bounds = type(ex.bounds)(-1.0, 8.0, -0.48, 0.48)
    for _ in range(3):
        lidar, r, a0, da = room.scan((0.5, 0.0, 0.0))
        ex.observe(lidar, r, a0, da, (0.5, 0.0, 0.0))
    assert coverage(room, ex) > 0.5


@pytest.mark.parametrize("scene", sorted(explore_scenes.BLOCKS_SITE))
def test_isaac_scene_rooms_complete(scene):
    # the PR-2a Isaac scenes' rooms (tools/explore_scenes.py) on the CPU: complete, covered, home, no wall touched
    room = Room(*explore_scenes.ROOM_SITE, boxes=explore_scenes.BLOCKS_SITE[scene])
    ex, path, legs = run(room, explore_scenes.ZONE_SITE, (0.0, 0.0, 0.0), factory(), mount=ISAAC_MOUNT)
    assert ex.end == "complete", ex.events[-5:]
    assert legs >= 2
    assert coverage(room, ex) >= 0.90
    assert not room.overlaps(path)
    x, y, yaw = path[-1]
    assert math.hypot(x, y) <= 0.3


def test_return_plans_with_its_own_deadline(monkeypatch):
    room, start = ROOMS["rectangle"]
    ex = Explorer(zone_of(room), start, FOOTPRINT, PLANNER, ExploreConfig(plan_deadline_s=0.5, return_deadline_s=7.0))
    deadlines = []
    monkeypatch.setattr(ex, "_plan", lambda rear, goal, grid, deadline_s=None: deadlines.append(deadline_s)
                        or _fake_plan(2.0))
    ex.mode, ex.result = "return", "complete"
    d = ex._return(ex.map.states(), (3.0, 1.0, 0.0))
    assert d.kind == "return" and deadlines == [7.0]


def test_gain_is_scored_at_the_lidar_origin():
    # a wall face in line with the rear axle: the LiDAR 0.22 m behind it (heading away) sees past nothing new, ahead
    # of it (heading towards) sees the unknown strip beyond (a candidate scores the smaller of this and the rear axle's
    # view; the PR-1 rooms, dead_end above all, fail if it scores the LiDAR's alone)
    cfg = ExploreConfig()
    ex = Explorer((0.0, 6.0, -2.0, 2.0), (0.5, 0.0, 0.0), FOOTPRINT, PLANNER, cfg)
    states = np.full((ex.map.nx, ex.map.ny), FREE, np.int8)
    wx = ex.map.cell(np.array([3.0]), np.array([0.0]))[0][0]
    wy0 = ex.map.cell(np.array([3.0]), np.array([0.2]))[1][0]
    states[wx, wy0:] = OCCUPIED  # a wall along x = 3.0 from y 0.2 north
    states[wx + 1:wx + 4, wy0 + 2:] = UNKNOWN  # the strip just east of its face, unseen
    behind = ex._gain(states, 3.0 - cfg.lidar_ahead_m, -0.5)
    ahead = ex._gain(states, 3.0 + cfg.lidar_ahead_m, -0.5)
    assert ahead > behind


def test_an_interrupted_leg_is_no_cluster_failure():
    room, start = ROOMS["rectangle"]
    ex = Explorer(zone_of(room), start, FOOTPRINT, PLANNER, ExploreConfig())
    ex.pending = {"kind": "goto", "cluster": (3, 2), "unknown_before": 100}
    ex.report("interrupted")
    assert ex.failures == {} and ex.pending is None
    ex.pending = {"kind": "goto", "cluster": (3, 2), "unknown_before": 100}
    ex.report("stalled")
    assert ex.failures == {(3, 2): 1}


def test_search_bounds_hold_the_truck_but_never_leave_the_zone():
    zone = (-1.0, 7.0, -2.5, 2.5)
    ex = Explorer(zone, (0.0, 0.0, 0.0), FOOTPRINT, PLANNER, ExploreConfig())
    assert ex.search_bounds((3.0, 0.0, 0.0)) == ex.bounds  # well inside: the inset bounds
    b = ex.search_bounds((2.6, -1.82, 2.96))  # a leg ended beside the inset's south edge
    assert b.y_min_m < ex.bounds.y_min_m and b.y_min_m >= zone[2]
    assert (b.x_min_m, b.x_max_m, b.y_max_m) == (ex.bounds.x_min_m, ex.bounds.x_max_m, ex.bounds.y_max_m)
    b = ex.search_bounds((6.9, 2.4, 0.0))  # past the zone itself: clipped to it
    assert b.x_max_m == zone[1] and b.y_max_m == zone[3]


def test_the_odometry_guard_grows_the_inset_with_the_path_and_keeps_home_inside():
    """PR-4b (the real truck surveys on odometry): the inset grows 0.05 m per metre driven up to 0.6 m, in 5 cm
    steps with an event each; the bounds keep the home outline plus clearance and a step, never past the base inset's
    bounds. The defaults leave the bounds as they were."""
    zone, home = (-1.0, 7.0, -2.5, 2.5), (0.0, 0.0, 0.0)
    plain = Explorer(zone, (4.0, 0.0, 0.0), FOOTPRINT, PLANNER, ExploreConfig(), home_rear=home)
    plain._grow_inset(100.0)
    b = plain.bounds
    assert (b.x_min_m, b.x_max_m, b.y_min_m, b.y_max_m) == pytest.approx((-0.7, 6.7, -2.2, 2.2))
    assert not [e for e in plain.events if e["event"] == "inset"]
    ex = Explorer(zone, (4.0, 0.0, 0.0), FOOTPRINT, PLANNER,
                  ExploreConfig(zone_inset_per_m=0.05, zone_inset_max_m=0.6), home_rear=home)
    ex._grow_inset(0.5)
    assert ex.inset == pytest.approx(0.3)  # under a 5 cm step: unchanged
    ex._grow_inset(4.0)
    grow = PLANNER.clearance_m + PLANNER.primitive_length_m
    assert ex.inset == pytest.approx(0.5)
    b = ex.bounds
    assert b.x_min_m == pytest.approx(-FOOTPRINT.rear_m - grow)  # home's rear outline beats -1.0 + 0.5
    assert (b.x_max_m, b.y_min_m, b.y_max_m) == pytest.approx((6.5, -2.0, 2.0))
    for inset in (0.6, 0.45):
        wide = Explorer(zone, (4.0, 0.0, 0.0), FOOTPRINT, PLANNER, ExploreConfig(), home_rear=(-0.2, 1.9, 0.0))
        # a home near a corner: its outline reaches past the base bounds (y 2.66 against 2.2), yet every side stays
        # within them -- the guard never makes a side wider than it started (Codex PR-4b r1 P2-3)
        g = wide._bounds_for(0.3 + inset)
        assert g.x_min_m >= -0.7 - 1e-9 and g.x_max_m <= 6.7 + 1e-9 and g.y_min_m >= -2.2 - 1e-9
        assert g.y_max_m <= 2.2 + 1e-9
    ex._grow_inset(100.0)
    assert ex.inset == pytest.approx(0.6) and ex.summary()["inset_m"] == 0.6
    assert [round(e["inset_m"], 2) for e in ex.events if e["event"] == "inset"] == [0.5, 0.6]


def test_a_guarded_run_at_the_isaac_drift_rate_ends_by_itself_from_the_m3_handover():
    # the Isaac odometry's heading drift (about 0.9 degree per metre, plan 6.2), the real zone and the M3 handover:
    # the guarded run grows its inset and ends by itself without touching the room. Not a proof of the guard: this
    # room is also clear without it at this rate, and past about 1.1 degree per metre the map itself goes
    # inconsistent with or without it (2026-12-12 sweep) -- what PR-4c's standing-look match is for
    room = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.4, 1.5, 2.5), (1.5, 2.5, -2.5, -1.7)])
    cfg = ExploreConfig(plan_deadline_s=2.0, zone_inset_per_m=0.05, zone_inset_max_m=0.6, path_budget_m=30.0)
    ex, path, legs = run(room, (-1.0, 7.0, -2.5, 2.5), (4.0, 0.0, 0.0), factory(cfg), home=(0.0, 0.0, 0.0),
                         heading_bias_per_m=math.radians(0.9), mount=ISAAC_MOUNT)
    assert ex.end in ("complete", "partial", "return_failed")
    assert legs >= 2 and not room.overlaps(path)
    assert any(e["event"] == "inset" for e in ex.events)


def test_a_site_zone_tight_on_the_start_t_keeps_the_start_t_a_goal():
    """Codex PR-4b r2 P2: a site record's zone may hold the start T nearer its edge than the inset (here 0.4 m behind
    it, the inset 0.3): with ``home_in_bounds`` (the real survey) the home outline plus the clearance and a step is
    within the bounds, up to the zone's edge -- before, the return to the T was an invalid goal. Off (the default),
    the bounds are the inset zone as before."""
    zone, home, m3 = (-0.4, 6.0, -2.5, 2.5), (0.0, 0.0, 0.0), (4.0, 0.0, 0.0)
    reach = FOOTPRINT.rear_m + PLANNER.clearance_m + PLANNER.primitive_length_m
    plain = Explorer(zone, m3, FOOTPRINT, PLANNER, ExploreConfig(), home_rear=home)
    assert plain.bounds.x_min_m == pytest.approx(-0.1) and -reach < -0.1  # the T's outline outside: no way home
    for cfg in (ExploreConfig(home_in_bounds=True),
                ExploreConfig(home_in_bounds=True, zone_inset_per_m=0.05, zone_inset_max_m=0.6)):
        ex = Explorer(zone, m3, FOOTPRINT, PLANNER, cfg, home_rear=home)
        ex._grow_inset(100.0)
        assert ex.bounds.x_min_m == pytest.approx(max(-0.4, -reach))


def test_an_inset_past_half_a_narrow_zone_keeps_valid_bounds_with_home_inside():
    # Codex PR-4b r3 P2: a 1.1 m wide site zone (the truck and its clearance fit) and the guard at 0.6 m -- the
    # inset bounds would invert (y 0.05 > -0.05) and raise before the return was planned; now a strip on the centre
    # line, widened by the home outline
    zone, home = (-1.0, 7.0, -0.55, 0.55), (0.0, 0.0, 0.0)
    ex = Explorer(zone, (4.0, 0.0, 0.0), FOOTPRINT, PLANNER,
                  ExploreConfig(home_in_bounds=True, zone_inset_per_m=0.05, zone_inset_max_m=0.6), home_rear=home)
    ex._grow_inset(6.0)
    b = ex.bounds
    assert ex.inset == pytest.approx(0.6) and b.y_min_m < b.y_max_m
    assert b.y_min_m == pytest.approx(-0.55) and b.y_max_m == pytest.approx(0.55)  # home's outline to the edges


@pytest.mark.parametrize("off", ((-0.02, 0.01, 0.01), (0.0, -0.02, -0.01)))
def test_a_frontier_whose_ring_holds_no_goal_is_seen_from_where_the_truck_can_stand(off):
    # the dead end from two starts a few centimetres off: the largest frontier runs along the whole room, its centroid's
    # ring held no standing pose (or one whose plan ran out), and the survey went home without a leg while hundreds of
    # poses it could reach saw 20 unknown cells and more (2026-12-22)
    room, s0 = ROOMS["dead_end"]
    start = tuple(a + b for a, b in zip(s0, off, strict=True))
    ex, path, legs = run(room, zone_of(room), start, factory())
    assert legs >= 3 and coverage(room, ex) > 0.9 and not room.overlaps(path), (legs, ex.end)


def test_the_standing_places_scored_are_capped(monkeypatch):
    room, start = ROOMS["dead_end"]
    ex = _looked(room, start, ExploreConfig(standoff_m=(), max_stands=10))
    n = []
    real = ex._gain
    monkeypatch.setattr(ex, "_gain", lambda *a: n.append(1) or real(*a))
    monkeypatch.setattr(ex, "_plan", lambda *a, **k: _fake_plan(0))
    ex.decide(start, 0.0, 0.0)
    clusters = max(len(e["tried"]) for e in ex.events if e["event"] == "no_plan")
    assert clusters and n and len(n) <= clusters * 10 * 5  # each position from the rear axle and at most four LiDAR places


def test_a_goal_is_not_sent_to_see_what_the_truck_hides():
    room, start = ROOMS["dead_end"]
    ex = _looked(room, start, ExploreConfig(blind_rad=((-0.5, 0.5),)))
    st = np.full((ex.map.nx, ex.map.ny), 0, dtype=ex.map.states().dtype)  # all unknown
    all_round, ahead_hidden = ex._gain(st, 3.0, 0.0), ex._gain(st, 3.0, 0.0, 0.0)
    assert 0.6 * all_round < ahead_hidden < 0.95 * all_round
    # the sector turns with the truck, across the seam at +-pi too: unknown cells only behind it
    st[:] = 1
    ix, _ = ex.map.cell(np.array([2.5]), np.array([0.0]))
    st[:int(ix[0])] = 0
    seen = [ex._gain(st, 3.0, 0.0, yaw) for yaw in (0.0, math.pi, -math.pi)]
    assert seen[0] == ex._gain(st, 3.0, 0.0) and seen[1] == seen[2] < seen[0]


def test_a_hidden_sector_told_in_two_pieces_across_the_seam_hides_its_ends_too():
    # the mask of a LiDAR turned 180 degrees, +-10 degrees ahead of the truck: a beam on the sector's very end once
    # passed by a rounding of the angle and sent the truck to see what its mast hides
    room, start = ROOMS["dead_end"]
    turned = [(math.radians(a) + math.pi, math.radians(b) + math.pi) for a, b in ((-180.0, -170.0), (170.0, 180.0))]
    ex = _looked(room, start, ExploreConfig(blind_rad=tuple(turned)))
    for yaw in (0.0, math.pi / 2, 1.234, math.pi):
        st = np.ones((ex.map.nx, ex.map.ny), dtype=ex.map.states().dtype)
        xs = ex.map.x0 + (np.arange(ex.map.nx) + 0.5) * ex.cfg.resolution_m
        ys = ex.map.y0 + (np.arange(ex.map.ny) + 0.5) * ex.cfg.resolution_m
        dx, dy = np.meshgrid(xs - 4.0, ys, indexing="ij")
        off = np.abs(np.remainder(np.arctan2(dy, dx) - yaw + math.pi, 2 * math.pi) - math.pi)
        st[(off < math.radians(9.0)) & (np.hypot(dx, dy) > 1.0)] = 0  # unknown only well inside the hidden sector
        assert ex._gain(st, 4.0, 0.0) > 20 and ex._gain(st, 4.0, 0.0, yaw) == 0, yaw


def test_two_frontiers_on_one_key_are_tried_together_and_fail_once_a_round(monkeypatch):
    # pillars' first look: 141 and 12 cells, both on key (9, 5); the second got no standing place of its own and the
    # pair counted two failures in one decision, which parks a cluster
    room, start = ROOMS["pillars"]
    ex = _looked(room, start, ExploreConfig(stand_plans=99, worth_cells_per_m=0.0))
    keys = [ex._key(m) for m in frontier_clusters(ex.map.states(), ex.map.in_zone, 3)]
    twin = next(k for k in keys if keys.count(k) > 1)
    monkeypatch.setattr(ex, "_plan", lambda *a, **k: _fake_plan(0))
    fails, given = [], []
    real_fail, real_stands = ex._fail, ex._stands
    monkeypatch.setattr(ex, "_fail", lambda key, *a: fails.append(key) or real_fail(key, *a))
    monkeypatch.setattr(ex, "_stands", lambda st, r, m, c: given.append((ex._key(m), len(m))) or real_stands(st, r, m, c))
    for _ in range(12):
        n = len(fails)
        ex.decide(start, 0.0, 0.0)
        assert all(fails[n:].count(k) <= 1 for k in fails[n:])
        if twin in fails:
            break
    assert twin in fails and any(size >= 150 for _, size in given)


def test_a_standing_place_two_clusters_share_is_planned_once_a_decision(monkeypatch):
    room, start = ROOMS["pillars"]
    ex = _looked(room, start, ExploreConfig(standoff_m=()))
    goals = []
    monkeypatch.setattr(ex, "_plan", lambda rear, goal, *a, **k: goals.append(tuple(goal)) or _fake_plan(0))
    ex.decide(start, 0.0, 0.0)
    assert goals and len(goals) == len(set(goals)) <= ex.cfg.max_plans


def test_a_place_no_search_reached_in_its_seconds_is_told_apart_and_so_is_the_end(monkeypatch):
    room, start = ROOMS["dead_end"]
    ex = _looked(room, start)
    monkeypatch.setattr(ex, "_plan", lambda *a, **kw: SimpleNamespace(success=False, status="timeout", length_m=0.0))
    for k in range(60):
        if ex.decide(start, float(k), 0.0).kind != "wait" or ex.mode != "explore":
            break
    assert ex.mode == "return" and ex.ended_by in ("rest_left", "no_way")
    assert ex.summary()["ended_by"] == ex.ended_by
    assert {u["why"] for u in ex.left()} == {"slow"}


def test_the_end_says_what_ended_it():
    room, start = ROOMS["rectangle"]
    ex, _, _ = run(room, zone_of(room), start, factory())
    assert ex.ended_by == ("rest_left" if ex.left() else "all_seen")
    room, start = ROOMS["dead_end"]
    ex, _, _ = run(room, zone_of(room), start, factory(ExploreConfig(path_budget_m=3.0, plan_deadline_s=0.5)))
    assert ex.ended_by == "budget"
    ex = _looked(room, start)
    assert ex.summary()["ended_by"] is None
    ex.go_home("match_lost", path_m=1.0)
    assert ex.ended_by == "match_lost"


def test_a_look_round_does_not_stand_for_good_over_what_is_not_worth_its_way(request):
    """That kept a corner from ever having been tried: the truck stood for the 7200 s it had (mock 2027-01-02, 5 of 40 rooms)."""
    before = kernels.mode()
    pytest.importorskip("numba")
    kernels.set_mode("numba")
    kernels.warm_route_search()  # as the survey's own process searches; the way is the same without, and takes 30 s
    request.addfinalizer(lambda: kernels.set_mode(before))
    room = Room(-1.5, 10.15, -4.21, 4.21, boxes=[(0.62, 1.18, -2.12, -1.13), (7.46, 8.74, 1.75, 2.77), (9.35, 9.97, 1.06, 1.61), (5.37, 6.03, 0.92, 1.48),
                                                 (6.18, 6.9, -3.27, -1.74)])
    planner = dataclasses.replace(PLANNER, curvature_limit_inv_m=0.252, primitive_length_m=0.5)
    cfg = ExploreConfig(time_budget_s=7200.0, path_budget_m=1000.0, plan_deadline_s=5.0, home_in_bounds=True, zone_inset_per_m=0.05, zone_inset_max_m=0.6)
    ex, path, _ = run(room, zone_of(room), (0.0, 0.0, 0.0), lambda z, s, h: Explorer(z, s, FOOTPRINT, planner, cfg, home_rear=h), max_steps=100,
                      look_every_m=1.0, return_look_every_m=3.0)
    p = np.asarray(path)
    assert ex.end == "partial" and ex.ended_by == "rest_left" and math.hypot(*p[-1, :2]) < 0.35 and not room.overlaps(path)
    assert np.hypot(*np.diff(p[:, :2], axis=0).T).sum() < 60.0


@pytest.mark.parametrize("lengths, given_up", [
    ((5.0, 9.0, 8.0, 7.0, 6.0, 5.0, 4.0), False),  # once longer, for what came into sight on the way
    ((8.0, 8.1, 6.0, 6.1, 4.0, 4.1, 2.0), False),  # longer each other time, and nearer all the while (Codex q138)
    ((7.0, 6.0, 7.0, 6.0, 7.0, 6.0, 7.0, 6.0), True), ((3.0, 3.0, 3.0, 3.0, 3.0), True)])
@pytest.mark.parametrize("apart", [1.0, 0.3])
def test_only_a_goal_that_comes_no_nearer_is_given_up(monkeypatch, lengths, given_up, apart):
    """In metres driven, for a survey may stand to look every 0.3 m: what a few such stops do not bring nearer is no to and fro."""
    given_up = given_up and apart == 1.0
    ex, ways = factory()((-1.0, 9.0, -3.0, 3.0), (0.5, 0.0, 0.0)), list(lengths)
    monkeypatch.setattr(ex, "_score", lambda *a: (1.0, 100))
    monkeypatch.setattr(ex, "_explore", lambda *a: None)
    monkeypatch.setattr(ex, "_no_longer", lambda plan, *a: plan)
    monkeypatch.setattr(ex, "_prefix_leg", lambda plan: plan)
    monkeypatch.setattr(ex, "_plan", lambda *a, **k: SimpleNamespace(success=True, status="success", length_m=ways.pop(0), poses=np.zeros((9, 3)), directions=np.ones(8)))
    monkeypatch.setattr(ex, "_driven_length_m", lambda plan: plan.length_m)
    monkeypatch.setattr(ex, "_return", lambda *a: explore.Decision("wait"))
    ex.resume = {"cluster": (1, 1), "unknown_before": 0, "goal": (5.0, 0.0, 0.0)}
    ex.map.scans = ex.cfg.min_scans
    for _ in lengths:
        if ex.resume is None:
            break
        ex.decide((0.5, 0.0, 0.0), now_s=0.0, driven_m=0.0)
        if ex.pending is not None:
            ex.report("look", apart)
            ex.pending = None
    told = [e["event"] for e in ex.events]
    assert ("resume_failed" in told) is given_up and bool(ex.failures) is given_up and (given_up or told.count("resume") == len(lengths))


def test_a_truck_held_on_the_way_is_not_one_that_comes_no_nearer(monkeypatch):
    ex = factory()((-1.0, 9.0, -3.0, 3.0), (0.5, 0.0, 0.0))
    for name, does in (("_score", lambda *a: (1.0, 100)), ("_no_longer", lambda plan, *a: plan), ("_prefix_leg", lambda plan: plan), ("_driven_length_m", lambda plan: plan.length_m),
                       ("_plan", lambda *a, **k: SimpleNamespace(success=True, status="success", length_m=3.0, poses=np.zeros((9, 3)), directions=np.ones(8)))):
        monkeypatch.setattr(ex, name, does)
    ex.resume, ex.map.scans = {"cluster": (1, 1), "unknown_before": 0, "goal": (5.0, 0.0, 0.0)}, ex.cfg.min_scans
    for _ in range(8):
        assert ex.decide((0.5, 0.0, 0.0), now_s=0.0, driven_m=0.0).kind == "goto"
        ex.report("paused", 0.0)
        ex.pending = None


@pytest.mark.parametrize("held", [False, True])
def test_a_way_lost_at_every_stop_on_it_is_the_clusters_failure(monkeypatch, held):
    """Found from one stand and not from the next, a metre on: back out and up to it again, 108 times (mock 2027-01-02). Something in the way just
    now, which the permit tells of, is no such thing."""
    ex = factory()((-1.0, 9.0, -3.0, 3.0), (0.5, 0.0, 0.0))
    for name, does in (("_score", lambda *a: (1.0, 100)), ("_no_longer", lambda plan, *a: plan), ("_plan", lambda *a, **k: SimpleNamespace(success=False, status="timeout")),
                       ("_explore", lambda *a: explore.Decision("wait"))):
        monkeypatch.setattr(ex, name, does)
    ex.map.scans = ex.cfg.min_scans
    for n in range(6):
        ex.resume, ex.held_rects = {"cluster": (1, 1), "unknown_before": 0, "goal": (5.0, 0.0, 0.0)}, [(3.0, 0.0, 0.0, 0.2, 0.2)] if held else []
        ex.decide((0.5, 0.0, 0.0), now_s=0.0, driven_m=0.0)
        assert bool(ex.parked) is (n == 5 and not held), n
    assert held or ex.parked_why[(1, 1)] == "slow"


def test_a_place_put_aside_for_want_of_time_alone_is_gone_to_once_more_at_the_very_end(monkeypatch):
    """In twice the time, and from where the truck then stands (1 of 80 mock rooms: 87 to 93 % seen). One that no way leads to is not."""
    room, start = ROOMS["rectangle"]
    ex, asked = factory()(zone_of(room), start), []
    lidar, r, a0, da = room.scan(start)
    for _ in range(3):
        ex.observe(lidar, r, a0, da, start)
    keys = [ex._key(m) for m in ex._clusters(ex.map.states())]
    monkeypatch.setattr(explore, "plan_hybrid_astar", lambda *a, deadline, **kw: asked.append((round(deadline - explore.time.monotonic(), 1), a[5].max_expansions)) or hybrid_astar._failure("timeout"))
    monkeypatch.setattr(ex, "_return", lambda *a: explore.Decision("done"))
    ex.parked, ex.parked_why = {k: 10**9 for k in keys}, {k: "slow" for k in keys}
    ends = [ex.decide(start, now_s=0.0, driven_m=0.0).kind for _ in range(40)]
    assert asked and min(t for t, _ in asked) >= 2 * ex.cfg.plan_deadline_s and {n for _, n in asked} == {2 * ex.planner.max_expansions}
    assert ends[-1] == "done" and [e["event"] for e in ex.events].count("slow_again") == 1 and ex.ended_by == "rest_left"
    assert {u["why"] for u in ex.left()} <= {"slow", "far"}

    ex = factory()(zone_of(room), start)
    for _ in range(3):
        ex.observe(lidar, r, a0, da, start)
    monkeypatch.setattr(ex, "_return", lambda *a: explore.Decision("done"))
    ex.parked, ex.parked_why, asked[:] = {k: 10**9 for k in keys}, {k: "no_way" for k in keys}, []
    assert ex.decide(start, now_s=0.0, driven_m=0.0).kind == "done" and not asked
