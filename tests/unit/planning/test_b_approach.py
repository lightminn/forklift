"""Plan docs/plans/2026-12-06-recognition-bc-open.md, 10b-2 "Plan the approach only" and "Range hull": B's straight
rule, the conservative range rectangle and the approach-only planner job."""

import dataclasses
import math
import time

import numpy as np
import pytest

from forklift_core.planning import b_approach as ba
from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle
from forklift_core.planning.pallet_mission import PalletSite, SyntheticMissionGeometry, TransportScenario, site_poses

C_STOP = 0.8
LENS_TO_TIP = 0.33
G = SyntheticMissionGeometry()
PAL = PalletSite(4.0, 0.0, 0.0)


# --- straight rule -----------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("d_now, straight", [(2.00, 0.80), (1.50, 0.60), (1.35, 0.45)])
def test_the_straight_is_the_room_left_before_the_stop(d_now, straight):
    got, warnings = ba.b_straight_m(d_now, C_STOP, G.alignment_straight_m)
    assert got == pytest.approx(straight) and warnings == ()


def test_too_close_plans_at_the_floor_with_a_warning():
    got, warnings = ba.b_straight_m(1.15, C_STOP, G.alignment_straight_m)
    assert got == pytest.approx(ba.B_MIN_STRAIGHT_M) == pytest.approx(0.30)
    assert warnings == ("b_too_close",)


def test_the_lens_face_distance_of_the_stand_pose_is_c_stop():
    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=0.6)
    stand = Pose2D(PAL.x_m - geo.approach_offset_m, PAL.y_m, 0.0)
    assert ba.lens_face_distance(geo, stand, PAL, LENS_TO_TIP) == pytest.approx(C_STOP)
    assert geo.alignment_straight_m == pytest.approx(0.6)
    assert geo.approach_gap_m == pytest.approx(C_STOP - LENS_TO_TIP)


def test_a_lens_past_the_stop_refuses_the_geometry():
    with pytest.raises(ValueError, match="b_geometry"):
        ba.b_geometry(G, c_stop_distance_m=0.3, lens_to_fork_tip_m=0.33, straight_m=0.6)


# --- range rectangle -----------------------------------------------------------------------------------------------------
def _footprint_corners(x, y, yaw, depth, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v) for u in (-depth / 2, depth / 2) for v in (-width / 2, width / 2)]


def test_the_rectangle_covers_a_mid_yaw_corner_the_end_poses_miss():
    """The counterexample: a corner at a yaw between the range ends lies outside the union of the end-pose
    rectangles' bounding box in the range frame, but inside the conservative rectangle."""
    depth, width, half_m, half_deg = 0.30, 0.42, 0.0, 45.0
    rect = ba.range_rectangle((0.0, 0.0, 0.0), half_m, half_deg, depth, width)
    ends = [p for yaw in (-math.radians(half_deg), math.radians(half_deg))
            for p in _footprint_corners(0.0, 0.0, yaw, depth, width)]
    end_along = max(abs(p[0]) for p in ends)
    # the lateral reach peaks at atan(d/w) = 35.5 deg, inside +-45 deg; the along reach peaks at 54.5 deg, outside
    lat_peak = max(abs(p[1]) for yaw in np.radians(np.arange(-45, 45.05, 0.1))
                   for p in _footprint_corners(0.0, 0.0, yaw, depth, width))
    end_lat = max(abs(p[1]) for p in ends)
    assert lat_peak > end_lat + 1e-3  # a mid-yaw corner reaches farther sideways than either end
    assert rect.width_m / 2 >= lat_peak - 1e-9 and rect.length_m / 2 >= end_along - 1e-9


@pytest.mark.parametrize("cx, cy, yaw_deg", [(0.15, 0.15, 15.0), (-0.15, 0.1, -15.0), (0.0, -0.15, 7.0)])
def test_every_footprint_in_the_range_is_inside_the_rectangle(cx, cy, yaw_deg):
    centre = (2.0, 1.0, math.radians(20.0))
    rect = ba.range_rectangle(centre, 0.15, 15.0, 0.30, 0.42)
    c, s = math.cos(centre[2]), math.sin(centre[2])
    x, y = centre[0] + c * cx - s * cy, centre[1] + s * cx + c * cy
    for px, py in _footprint_corners(x, y, centre[2] + math.radians(yaw_deg), 0.30, 0.42):
        a = c * (px - rect.x_m) + s * (py - rect.y_m)
        b = -s * (px - rect.x_m) + c * (py - rect.y_m)
        assert abs(a) <= rect.length_m / 2 + 1e-9 and abs(b) <= rect.width_m / 2 + 1e-9


def test_the_clearance_grows_the_rectangle_on_every_side():
    a = ba.range_rectangle((0.0, 0.0, 0.0), 0.15, 15.0, 0.30, 0.42)
    b = ba.range_rectangle((0.0, 0.0, 0.0), 0.15, 15.0, 0.30, 0.42, grow_m=0.05)
    assert b.length_m == pytest.approx(a.length_m + 0.10) and b.width_m == pytest.approx(a.width_m + 0.10)


# --- planner job ----------------------------------------------------------------------------------------------------------
def _scenario(start):
    return TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi),
                             props=(), bounds=Bounds(-1.0, 7.0, -3.0, 3.0))


def _start_at(d_now, geo, lateral=0.0):
    along = d_now + G.pallet_depth_m / 2 + geo.axle_to_fork_tip_m - LENS_TO_TIP
    return Pose2D(PAL.x_m - along, PAL.y_m + lateral, 0.0)


def _plan(d_now, lateral=0.0, **kw):
    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=G.alignment_straight_m)
    start = _start_at(d_now, geo, lateral)
    return ba.plan_approach(_scenario(start), geometry=G, target_pickup=PAL, start_rear=start,
                            c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, **kw)


@pytest.mark.parametrize("d_now, straight", [(1.50, 0.60), (2.00, 0.80)])
def test_plan_approach_plans_only_the_approach_forward(d_now, straight):
    got = _plan(d_now)
    plan = got.plan
    assert plan.success, plan.status
    assert plan.approach is not None and plan.insert is None and plan.transport is None
    assert got.straight_m == pytest.approx(straight) and got.warnings == ()
    assert np.all(np.asarray(plan.approach.directions) > 0)
    end = plan.approach.poses[-1]
    assert ba.lens_face_distance(got.geometry, Pose2D(*end), PAL, LENS_TO_TIP) == pytest.approx(C_STOP, abs=1e-6)


def test_a_too_close_start_plans_at_the_floor():
    """1.15 m: inside the 0.10 m margin (b_too_close) but the floor's prealign (1.10 m) is still ahead -- no reverse."""
    got = _plan(1.15)
    assert got.plan.success, got.plan.status
    assert got.straight_m == pytest.approx(0.30) and got.warnings == ("b_too_close",)


def test_a_start_inside_the_floor_reverses_and_warns_it():
    """1.00 m: the floor's prealign lies behind the truck, so the plan reverses (b_reverse)."""
    got = _plan(1.00)
    assert got.plan.success, got.plan.status
    assert got.straight_m == pytest.approx(0.30) and got.warnings == ("b_too_close", "b_reverse")
    assert np.any(np.asarray(got.plan.approach.directions) < 0)


def test_a_transport_the_planner_could_not_reach_does_not_refuse_b():
    """plan_transport would fail on the destination behind a wall; B never plans it."""
    got = _plan(1.75)
    assert got.plan.success and got.plan.transport is None


def _slot(gap_m):
    """A mark ``gap_m`` (more, by less than a cell) beside the truck where its last straight begins."""
    from forklift_core.planning.grid_collision import OccupancyGrid

    geo = _plan(2.6).geometry
    marks = np.zeros((800, 600), dtype=bool)
    i = int((site_poses(PAL, geo)["prealign"].x_m + 1.0) / 0.01)
    marks[i, math.ceil((G.unloaded_footprint.half_width_m + gap_m + 3.0) / 0.01 - 1e-9)] = True
    return OccupancyGrid(-1.0, -3.0, 0.01, marks)


@pytest.mark.parametrize("gap_m, plain, permit", [(0.15, True, True), (0.08, False, True), (0.04, False, False)])
def test_a_way_with_none_at_the_planners_clearance_is_looked_for_at_the_permissions(gap_m, plain, permit):
    """docs/plans/2026-12-25-return-in-narrow.md 6: the later legs had it already."""
    from forklift_core.planning.plan_worker import _run

    grid = _slot(gap_m)
    before = _plan(2.6, occupancy=grid)
    assert before.plan.success is plain, before.plan.status
    start = _start_at(2.6, before.geometry)
    kw = dict(geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP,
              occupancy=grid, permit_clearance_m=0.06, trace=[])
    got = _run("plan_approach", {"args": (_scenario(start),), "kwargs": kw})
    assert got["result"].success is permit, got["result"].status
    searched = [r["clearance_m"] for r in got["trace"] if r["stage"] in ("approach_search", "approach_line")]
    assert searched == [0.10 if plain or not permit else 0.06]
    if plain:
        assert np.array_equal(got["result"].approach.poses, before.plan.approach.poses)


def _beside_a_wall(aside_m, turned_rad, gap_m=0.08, d_now=2.3, **more):
    """The approach's job from 2.3 m before the pallet, ``aside_m`` off its line, a wall ``gap_m`` beside the truck all along."""
    from forklift_core.planning.grid_collision import OccupancyGrid
    from forklift_core.planning.plan_worker import _run

    at = _start_at(d_now, _plan(2.6).geometry)
    marks = np.zeros((800, 600), dtype=bool)
    marks[:, math.ceil((G.unloaded_footprint.half_width_m + gap_m + 3.0) / 0.01 - 1e-9)] = True
    start = Pose2D(at.x_m, at.y_m + aside_m, turned_rad)
    kw = dict(geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP,
              occupancy=OccupancyGrid(-1.0, -3.0, 0.01, marks), permit_clearance_m=0.06, trace=[], **more)
    return start, _run("plan_approach", {"args": (_scenario(start),), "kwargs": kw})


@pytest.mark.parametrize("d_now, goes", [(0.95, True), (2.3, False)])
def test_another_pallet_is_judged_on_the_way_straight_on_alone(d_now, goes):
    """15 cm before the stand, one beside where the usual last straight would begin is behind the truck already (Codex)."""
    from forklift_core.planning.other_pallets import OtherPallet

    body, fork = (0.02, 0.17, 0.36, 0.0), (1.29, 0.0, 0.10, 0.0)
    begins = site_poses(PAL, _plan(1.15).geometry)["prealign"]
    beside = OtherPallet("P2", begins.x_m - body[1] + 0.02, PAL.y_m - 0.30, 0.0, 0.10, 0.10)
    start, got = _beside_a_wall(0.0, 0.0, d_now=d_now, others=(beside,), truck_parts=(body, fork), back_off_m=1.2)
    assert got["result"].success is goes, got["result"].status
    if goes:
        assert "approach_line" in [r["stage"] for r in got["trace"]] and got["result"].approach.length_m == pytest.approx(0.15)
        assert got["b"]["straight_m"] == pytest.approx(0.15)


@pytest.mark.parametrize("aside_m, turned_rad", [(0.0, 0.0), (-0.003, 0.0003), (-0.006, 0.001)])
def test_in_line_with_the_pallet_beside_a_wall_it_goes_straight_on(monkeypatch, aside_m, turned_rad):
    """HIL start_by_a_wall, 2026-12-31: 3 mm off its line, 4-7 cm to the wall as marked, the search took 8 s to come back onto the
    line (the slow ones, up to 46 s, ended with the truck going back instead)."""
    asked, real = [], ba._search
    monkeypatch.setattr(ba, "_search", lambda *a, **k: asked.append(a[5].clearance_m) or real(*a, **k))
    start, got = _beside_a_wall(aside_m, turned_rad)
    way = got["result"].approach
    assert got["result"].success and set(np.asarray(way.directions).tolist()) == {1} and not np.any(way.curvatures_inv_m)
    assert np.allclose(way.poses[0], (start.x_m, start.y_m, turned_rad))
    # on the stand itself: a stop's replan from millimetres aside is taken only where it ends where the way under way does (Codex)
    stand = site_poses(PAL, _plan(2.6).geometry)["approach"]
    assert np.allclose(way.poses[-1], (stand.x_m, stand.y_m, stand.yaw_rad), atol=1e-9)
    assert 0.06 not in asked


@pytest.mark.parametrize("more_m", [0.0, 1e-12, 1e-10, 1e-7])
def test_a_start_where_the_last_straight_begins_has_no_part_before_it(more_m):
    """The rounding of 0.30 m made a first part of no length, which no tracker takes (Codex)."""
    from forklift_core.control.path_tracking import RearAxlePathTracker

    _, got = _beside_a_wall(0.0, 0.0, d_now=C_STOP + ba.B_MIN_STRAIGHT_M + more_m)
    way = got["result"].approach
    assert "approach_line" in [r["stage"] for r in got["trace"]]
    assert np.hypot(*np.diff(way.poses[:, :2], axis=0).T).min() > 1e-3
    RearAxlePathTracker(way.poses, way.directions, way.curvatures_inv_m)


def _marked_beside(d_now, gap_m, begins, half_rad=math.radians(38.0), from_m=0.45, ahead_m=None):
    """The one press's first question from ``d_now`` before the pallet: 25 cm of a wall, from ``from_m`` ahead of the rear axle, marked ``gap_m`` beside the truck; ``ahead_m``: a thing
    so far before the tips as well."""
    from forklift_core.planning.grid_collision import OccupancyGrid
    from forklift_core.planning.plan_worker import _run

    start = _start_at(d_now, _plan(2.6).geometry)
    marks = np.zeros((1200, 600), dtype=bool)
    i = int((start.x_m + from_m + 6.0) / 0.01)
    marks[i:i + 25, math.ceil((G.unloaded_footprint.half_width_m + gap_m + 3.0) / 0.01 - 1e-9)] = True
    if ahead_m is not None:
        k = int((start.x_m + G.unloaded_footprint.front_m + ahead_m + 6.0) / 0.01)
        marks[k:k + 4, 280:320] = True
    kw = dict(geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP,
              occupancy=OccupancyGrid(-6.0, -3.0, 0.01, marks), permit_clearance_m=0.06, back_off_m=1.2, read_half_rad=half_rad, trace=[],
              pickup_bounds=Bounds(-6.0, 6.0, -3.0, 3.0))
    return start, _run("plan_approach", {"args": (_scenario(start),), "kwargs": kw, "tells": True, "begins": begins})


def test_a_wall_marked_beside_the_start_is_no_pallet_too_near(monkeypatch):
    """HIL start_by_a_wall, 2026-12-31: 4 cm from a few marks it searched for 45 s from a metre farther back, where the marks are
    in the way all the same, and went back to read; the way straight on at the beginning's own clearance was never asked for."""
    from_, real = [], ba._search
    monkeypatch.setattr(ba, "_search", lambda s, *a, **k: from_.append(s.x_m) or real(s, *a, **k))
    start, got = _marked_beside(2.3, 0.03, True)
    way = got["result"].approach
    assert got["result"].success and set(np.asarray(way.directions).tolist()) == {1}
    assert set(from_[1:]) == {start.x_m}  # the first is the helper's own


@pytest.mark.parametrize("d_now, from_m, ends", [(0.9, 1.24, "near"), (2.3, 0.45, "stand"), (1.2, 0.45, "far")])
def test_shut_in_by_a_wall_it_goes_back_to_read_no_farther_than_it_reads(d_now, from_m, ends):
    """No way from where it stands at any clearance: from farther back the wall is seen anew. The truck's camera reads the pallet
    for sure to 1.2 m (127 recorded looks, 2026-12-29): with no room before that, back and in at once, and where the map has
    no way in either, back all the same (unread there it comes nearer again)."""
    start, got = _marked_beside(d_now, 0.0, True, from_m=from_m)
    way = got["result"].approach
    assert got["result"].success and way.directions[1] == -1
    assert ("b_reads_first" in got["b"]["warnings"]) is (ends != "stand")
    stand, end = site_poses(PAL, _plan(2.6).geometry)["approach"], way.poses[-1, :2]
    if ends == "stand":
        assert np.allclose(end, (stand.x_m, stand.y_m), atol=1e-6)
    else:
        assert (d_now + math.dist(way.poses[0, :2], end) <= 1.2 + 1e-9) is (ends == "near")


def test_back_beyond_the_reading_distance_is_tried_at_the_planners_clearance_too():
    """Codex: 7 cm beside the wall the start is free at the permission's clearance, where nothing goes back to read; at the planner's
    own it is not, and from there it went back before."""
    got = _marked_beside(1.21, 0.07, True, ahead_m=0.32)[1]
    assert got["result"].success and "b_reads_first" in got["b"]["warnings"]


def test_from_beside_a_mark_with_no_way_past_it_it_still_backs_out(monkeypatch):
    """5 mm beside the fork tips, 25 cm before the face, all clear behind: back past the mark and in, once nothing else has a way (Codex)."""
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.grid_collision import OccupancyGrid

    start, fp = _start_at(0.55, _plan(2.6).geometry), G.unloaded_footprint
    marks = np.zeros((1200, 600), dtype=bool)
    i = int((start.x_m + fp.front_m - 0.05 + 6.0) / 0.01)
    marks[i:i + 3, math.ceil((fp.half_width_m + 0.005 + 3.0) / 0.01 - 1e-9)] = True
    kw = dict(geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP,
              occupancy=OccupancyGrid(-6.0, -3.0, 0.01, marks), permit_clearance_m=0.06, back_off_m=1.2, turns_s=0.2, trace=[],
              pickup_bounds=Bounds(-6.0, 6.0, -3.0, 3.0))
    got = pw._run("plan_approach", {"args": (_scenario(start),), "kwargs": kw, "begins": True})
    assert got["result"].success, got["result"].status
    assert -1 in np.asarray(got["result"].approach.directions)


def test_the_edge_of_the_map_is_no_pallet_too_near():
    """3.4 m off, askew, a corner 4 cm inside the map's edge: nothing to back off from or to read from farther (Codex)."""
    at, fp = _start_at(3.4, _plan(2.6).geometry), G.unloaded_footprint
    start = Pose2D(at.x_m, at.y_m, 0.2)
    top = start.y_m + fp.front_m * math.sin(0.2) + fp.half_width_m * math.cos(0.2) + 0.04
    got = ba.plan_approach(_scenario(start), geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP,
                           lens_to_fork_tip_m=LENS_TO_TIP, permit_clearance_m=0.06, back_off_m=1.2, read_half_rad=math.radians(38.0),
                           pickup_bounds=Bounds(-6.0, 6.0, -3.0, top))
    assert not got.plan.success


def test_farther_off_its_line_the_way_is_searched_as_before(monkeypatch):
    asked, real = [], ba._search
    monkeypatch.setattr(ba, "_search", lambda *a, **k: asked.append(a[5].clearance_m) or real(*a, **k))
    _, got = _beside_a_wall(-0.03, 0.0)
    assert 0.06 in asked and "approach_line" not in [r["stage"] for r in got["trace"]]


def test_the_target_itself_is_kept_as_far_from_as_before(monkeypatch):
    """Nearer to what stands about, not to the pallet: its rectangle grows by what the clearance gives up."""
    seen, real = [], ba._search

    def spy(start, end, rects, footprint, bounds, config, **k):
        seen.append((config.clearance_m, rects[-1]))
        return real(start, end, rects, footprint, bounds, config, **k)

    monkeypatch.setattr(ba, "_search", spy)
    _plan(2.6, 0.05)
    _plan(2.6, 0.05, permit_clearance_m=0.06)
    (far, hull), (near, wide) = seen
    assert (far, near) == (0.10, 0.06)
    assert wide.length_m - hull.length_m == pytest.approx(0.08) and wide.width_m - hull.width_m == pytest.approx(0.08)
    # in line with it no search is made: the straight way keeps as far from it
    kept, free = [], ba.collision_free_path
    monkeypatch.setattr(ba, "collision_free_path", lambda poses, rects, *a, **k: kept.append((k["margin_m"], rects[-1])) or free(poses, rects, *a, **k))
    assert _plan(2.6, permit_clearance_m=0.06).plan.success and len(seen) == 2
    assert [m for m, _ in kept] == [0.06, 0.06] and {(x.length_m, x.width_m) for _, x in kept} == {(wide.length_m, wide.width_m)}


def test_the_target_obstacle_is_the_given_hull():
    hull = ba.range_rectangle((PAL.x_m, PAL.y_m, PAL.yaw_rad), 0.15, 15.0, G.pallet_depth_m, G.pallet_width_m,
                              grow_m=0.6)  # grown into the stand: the straight's end collides
    got = _plan(1.75, pickup_obstacle=hull)
    assert not got.plan.success and got.plan.status.startswith("approach:")


# --- bounds: clearance, envelope, sweep (10b-2 "Range hull" / "B path-following stop") -----------------------------------
BOUNDS = {"tape_tolerance_m": 0.02, "slam_pose_error_m": 0.075, "slam_pose_error_rad": 0.016,
          "slam_pose_error_qualified": False, "cross_track_max_m": 0.10, "heading_max_deg": 5.0,
          "stop_error_m": 0.03, "observed_pose_error_m": 0.10, "observed_pose_error_deg": 15.0}


def test_the_clearance_grows_along_by_position_errors_and_sideways_by_the_path_bounds_too():
    along, lateral = ba.b_clearance(BOUNDS, axle_to_fork_tip_m=1.29)
    assert along == pytest.approx(0.02 + 0.075)
    swing = 1.29 * math.sin(math.radians(5.0) + 0.016)
    assert lateral == pytest.approx(0.02 + 0.075 + 0.10 + swing)


@pytest.mark.parametrize("key", sorted(BOUNDS))
def test_a_missing_bound_is_clearance_unknown(key):
    with pytest.raises(ValueError, match="clearance_unknown"):
        ba.b_clearance({k: v for k, v in BOUNDS.items() if k != key}, axle_to_fork_tip_m=1.29)


def test_the_rectangle_grows_along_and_sideways_apart():
    a = ba.range_rectangle((0.0, 0.0, 0.0), 0.15, 15.0, 0.30, 0.42)
    b = ba.range_rectangle((0.0, 0.0, 0.0), 0.15, 15.0, 0.30, 0.42, grow_m=0.05, grow_lateral_m=0.20)
    assert b.length_m == pytest.approx(a.length_m + 0.10) and b.width_m == pytest.approx(a.width_m + 0.40)


def test_fork_clearance_of_the_stand_against_the_rectangle():
    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=0.6)
    stand = Pose2D(PAL.x_m - geo.approach_offset_m, PAL.y_m, 0.0)
    hull = ba.range_rectangle((PAL.x_m, PAL.y_m, 0.0), 0.0, 0.0, G.pallet_depth_m, G.pallet_width_m)
    tip_gap = ba.fork_clearance(stand, geo.unloaded_footprint, hull)
    assert tip_gap == pytest.approx(C_STOP - LENS_TO_TIP)  # the face at the nominal pose: the stop's own gap
    far = Pose2D(stand.x_m + tip_gap - 0.01, stand.y_m, 0.0)
    assert ba.fork_clearance(far, geo.unloaded_footprint, hull) == pytest.approx(0.01)
    inside = Pose2D(stand.x_m + tip_gap + 0.05, stand.y_m, 0.0)
    assert ba.fork_clearance(inside, geo.unloaded_footprint, hull) == 0.0


def test_the_envelope_holds_a_straight_b_and_not_a_wide_detour():
    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=0.8)
    start = _start_at(1.75, geo)
    stand = Pose2D(PAL.x_m - geo.approach_offset_m, PAL.y_m, 0.0)
    area = ba.b_envelope(start, stand, geo.unloaded_footprint, start_tol_m=0.10, grow_m=0.2)
    xs = np.linspace(start.x_m, stand.x_m, 20)
    straight = np.column_stack((xs, np.zeros(20), np.zeros(20)))
    assert ba.path_inside(straight, geo.unloaded_footprint, area)
    detour = straight.copy()
    detour[10, 1] = 0.9
    assert not ba.path_inside(detour, geo.unloaded_footprint, area)


def test_the_plan_hash_is_stable_and_names_the_poses():
    p = np.array([[0.0, 0.0, 0.0], [0.5, 0.0, 0.0]])
    assert ba.b_path_hash(p) == ba.b_path_hash(p.copy()) and ba.b_path_hash(p) != ba.b_path_hash(p + 0.01)


# the sweep: both blades through the full stop at the bound speed over the steering interval
FP = G.unloaded_footprint


def _sweep(rear, v, kappa=0.5, hull=None, area=None):
    hull = hull or ba.range_rectangle((PAL.x_m, 0.0, 0.0), 0.0, 0.0, 0.6, 0.8)
    area = area or ba.Rectangle(2.0, 0.0, 6.0, 3.0, 0.0)
    return ba.b_sweep_refusal(rear, FP, hull, area, speed_mps=v, latency_s=0.2, decel_mps2=0.3,
                              kappa_max_inv_m=kappa)


def test_a_slow_stop_well_short_of_the_pallet_passes():
    tip_x = PAL.x_m - 0.3 - 0.30  # 0.30 m short of the face
    assert _sweep(Pose2D(tip_x - FP.front_m, 0.0, 0.0), 0.06) is None


def test_a_fast_stop_that_reaches_the_pallet_is_b_sweep_bound():
    tip_x = PAL.x_m - 0.3 - 0.30
    assert _sweep(Pose2D(tip_x - FP.front_m, 0.0, 0.0), 0.8) == "b_sweep_bound"


def test_the_full_steering_range_counts_a_corner_swing():
    """At the same speed, a stop that clears straight ahead reaches the pallet once the steering interval's curvature
    swings the far fork corner: 5 cm straight ahead, 6.1 cm at 1.2 1/m."""
    tip_x = PAL.x_m - 0.3 - 0.056
    rear = Pose2D(tip_x - FP.front_m, 0.0, 0.0)
    assert _sweep(rear, 0.1, kappa=0.0) is None
    assert _sweep(rear, 0.1, kappa=1.2) == "b_sweep_bound"


def test_a_stop_leaving_the_confirmed_area_is_b_sweep_bound():
    rear = Pose2D(1.0, 0.0, 0.0)
    tight = ba.Rectangle(rear.x_m + (FP.front_m - FP.rear_m) / 2, 0.0, FP.front_m + FP.rear_m + 0.02,
                         2 * FP.half_width_m + 0.02, 0.0)
    assert _sweep(rear, 0.0, area=tight) is None
    assert _sweep(rear, 0.3, area=tight) == "b_sweep_bound"


def test_path_deviation_is_against_the_local_segment():
    poses = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
    ct, hd = ba.path_deviation(poses, Pose2D(1.5, 0.12, 0.1))
    assert ct == pytest.approx(0.12) and hd == pytest.approx(0.1)
    ct, hd = ba.path_deviation(poses, Pose2D(0.5, -0.03, -0.2))
    assert ct == pytest.approx(0.03) and hd == pytest.approx(0.2)


def test_the_widened_area_grows_by_the_stopping_reach():
    """Codex 10b-2 impl round 2 P2-4."""
    import numpy as np

    from forklift_core.planning import b_approach as ba_
    from forklift_core.planning.geometry import Rectangle as Rect_

    fp = type("FP", (), {"front_m": 0.9, "rear_m": 0.3, "half_width_m": 0.3})()
    area = Rect_(1.0, 0.0, 2.0, 1.0, 0.0)
    poses = np.array([[0.0, 0.4, 0.0], [1.0, 0.4, 0.0]])
    bare = ba_.widened_area(area, poses, fp)
    wide = ba_.widened_area(area, poses, fp, grow_m=0.1)
    assert wide.width_m == pytest.approx(bare.width_m + 0.1) or wide.width_m >= bare.width_m + 0.1 - 1e-9
    assert ba_.path_inside(poses, fp, wide, margin_m=0.1 - 1e-9)
    assert not ba_.path_inside(poses, fp, bare, margin_m=0.05)
    reach = ba_.sweep_reach(fp, speed_mps=0.09, latency_s=0.1, decel_mps2=0.3, kappa_max_inv_m=2.0, margin_m=0.05)
    s_ = 0.09 * 0.1 + 0.09 ** 2 / 0.6 + 0.05
    assert s_ < reach < s_ * (1.0 + float(np.hypot(0.9, 0.3)) * 2.0)


@pytest.mark.parametrize("v, k", [(0.12, 0.0), (0.12, 0.589), (0.16, 0.787), (0.26, 0.589), (0.30, 1.0)])
def test_the_reach_holds_every_stop_and_not_much_more(v, k):
    """docs/plans/2026-12-31-narrow-aisle-approach.md: the tips' swing to the side was counted as coming forward too, and the truck
    stood 0.58 m before the pallet with no way there in an aisle of 2.40 m. Stops drawn at random, the steering turned anywhere
    meanwhile, forward, back or both: none goes farther out than the reach, and one comes near it."""
    fp, stop = Footprint(1.29, 0.17, 0.36), dict(speed_mps=v, latency_s=0.30, decel_mps2=0.5, margin_m=0.05)
    reach, s = ba.sweep_reach(fp, kappa_max_inv_m=k, **stop), ba.stop_way(**stop)
    rng = np.random.default_rng(3)
    ends = [(a, a, a) for a in (1.0, -1.0)] + [tuple(rng.uniform(-1.0, 1.0, 3)) for _ in range(60)]
    at, u = [], np.radians(np.arange(0.0, 360.0, 1.0))
    for way in (1.0, -1.0):
        for bends in ends:
            x = y = yaw = 0.0
            for i in range(60):
                x, y, yaw = x + way * s / 60 * math.cos(yaw), y + way * s / 60 * math.sin(yaw), yaw + way * s / 60 * k * bends[i // 20]
                at.append((x, y, yaw))
    out = np.concatenate([ba._corners(p, fp) for p in at])  # noqa: SLF001
    own = ba._corners((0.0, 0.0, 0.0), fp)  # noqa: SLF001
    grown = max(float((out @ (math.cos(a), math.sin(a))).max() - (own @ (math.cos(a), math.sin(a))).max()) for a in u)
    assert grown < reach < grown + 0.025
    assert reach < s * (1.0 + 1.3393 * k) or k == 0.0


def test_the_reach_is_quick_enough_for_a_control_tick():
    fp, t = Footprint(1.29, 0.17, 0.36), time.perf_counter()
    for i in range(50):
        ba.sweep_reach(fp, speed_mps=0.12 + i * 1e-4, latency_s=0.30, decel_mps2=0.5, kappa_max_inv_m=0.787, margin_m=0.05)
    assert (time.perf_counter() - t) / 50 < 2e-3


def test_the_planner_ends_on_a_moved_back_stand():
    """Codex 10b-2 impl round 5 P2: the loop moves the stand back by giving the planner a longer lens stop -- the plan's
    end moves back by exactly that much along the pallet's heading."""
    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=G.alignment_straight_m)
    start = _start_at(2.0, geo)
    kw = dict(geometry=G, target_pickup=PAL, start_rear=start, lens_to_fork_tip_m=LENS_TO_TIP)
    plain = ba.plan_approach(_scenario(start), c_stop_distance_m=C_STOP, **kw)
    moved = ba.plan_approach(_scenario(start), c_stop_distance_m=C_STOP + 0.05, **kw)
    assert plain.plan.success and moved.plan.success
    a, b = plain.plan.approach.poses[-1], moved.plan.approach.poses[-1]
    assert float(a[0] - b[0]) == pytest.approx(0.05, abs=1e-6) and float(a[1] - b[1]) == pytest.approx(0.0, abs=1e-6)


# --- C's relook move (docs/design/2026-12-22-c-relook-mission-path.md 2.4) ---------------------------------------------
@pytest.mark.parametrize("d", [-0.10, -0.20, 0.10])
def test_the_relook_move_is_a_straight_from_the_stand_along_its_heading(d):
    got = _plan(0.80, relook_m=d)
    plan = got.plan
    assert plan.success, plan.status
    poses = np.asarray(plan.approach.poses)
    start = _start_at(0.80, ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP,
                                          straight_m=G.alignment_straight_m))
    assert poses[0] == pytest.approx([start.x_m, start.y_m, 0.0])
    assert poses[-1] == pytest.approx([start.x_m + d, start.y_m, 0.0])
    assert np.all(np.asarray(plan.approach.directions) == (1 if d > 0 else -1))
    assert plan.insert is None and plan.transport is None


def test_a_relook_straight_into_the_hull_is_refused_never_searched_round():
    hull = ba.range_rectangle((PAL.x_m, PAL.y_m, PAL.yaw_rad), 0.15, 15.0, G.pallet_depth_m, G.pallet_width_m,
                              grow_m=0.6)
    got = _plan(0.80, relook_m=0.30, pickup_obstacle=hull)
    assert not got.plan.success and got.plan.status == "approach:straight_collision"


def test_what_a_relook_straight_leaves_behind_does_not_keep_it_from_going():
    """UBAI 2026-12-23: something 0.12 m behind the tail kept the truck from going forward, away from it -- its marks,
    grown, reached into the tail. Beside it and where it goes the clearance is as ever."""
    from dataclasses import replace
    from types import SimpleNamespace

    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=G.alignment_straight_m)
    start, fp = _start_at(0.80, geo), geo.unloaded_footprint

    def way(d, x_m, y_m=0.0):
        thing = SimpleNamespace(rectangle=ba.Rectangle(start.x_m + x_m, start.y_m + y_m, 0.10, 0.10, 0.0),
                                asset=SimpleNamespace(uri="box", height_m=1.5))
        scen = replace(_scenario(start), props=(thing,))
        return ba.plan_approach(scen, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP,
                                lens_to_fork_tip_m=LENS_TO_TIP, relook_m=d).plan.success

    behind = -fp.rear_m - 0.05  # the near face of a 0.10 m thing at the tail
    assert way(0.10, behind - 0.02) and way(0.10, behind + 0.05)  # the second: a mark 5 cm into the tail
    assert not way(-0.10, behind - 0.12)
    ahead = fp.front_m + 0.05
    assert way(-0.10, ahead + 0.02) and not way(0.10, ahead + 0.12)
    assert not way(0.10, 0.0, fp.half_width_m + 0.05 + 0.02) and not way(-0.10, 0.0, fp.half_width_m + 0.05 + 0.02)


def test_a_relook_straight_past_the_bounds_is_refused():
    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=G.alignment_straight_m)
    start = _start_at(0.80, geo)
    scen = TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                             bounds=Bounds(start.x_m - 0.25, 7.0, -3.0, 3.0))  # the back wall 8 cm behind the rear
    got = ba.plan_approach(scen, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP,
                           lens_to_fork_tip_m=LENS_TO_TIP, relook_m=-0.20)
    assert not got.plan.success


def test_a_relook_straight_into_a_pallet_only_the_map_knows_is_refused():
    """Codex switch PR round 1 P1-1: the relook's straight is judged by the map's other pallets too -- the LiDAR passes
    over them, and B's camera saw nothing behind the truck."""
    from dataclasses import replace

    from forklift_core.planning import other_pallets as op

    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=G.alignment_straight_m)
    start = _start_at(0.80, geo)
    fp = geo.unloaded_footprint
    behind = op.OtherPallet("P-MAP", start.x_m - fp.rear_m - 0.05 - 0.15, start.y_m, 0.0, 0.30, 0.42)
    known = op.OthersOnRoute((behind,), ((fp.front_m, fp.rear_m, fp.half_width_m, 0.0),))
    kw = dict(geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP)
    back = ba.plan_approach(replace(_scenario(start), others=known), relook_m=-0.10, **kw)
    assert not back.plan.success and back.plan.status == "approach:path_collision", back.plan.status
    assert back.blocking_pallets
    ahead = ba.plan_approach(replace(_scenario(start), others=known), relook_m=0.10, **kw)
    assert ahead.plan.success, ahead.plan.status  # away from it


@pytest.mark.parametrize("turned_deg", [10.0, 20.0, 25.0])
def test_a_way_to_a_turned_pallet_keeps_the_stop_reach_its_adoption_asks_for(turned_deg):
    """The adoption refuses a way that comes nearer the range rectangle than the stop's reach (``hull_clear_of_reach``);
    the search kept 0.10 m alone, so its way round to a turned pallet was found and then refused ``b_fork_clearance``
    (HIL 2026-12-23, 25 deg)."""
    from forklift_core.planning.geometry import Rectangle
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    t, reach = math.radians(turned_deg), 0.286
    pal = PalletSite(2.709 + 0.15 * math.cos(t), 0.15 * math.sin(t), t)
    hull = Rectangle(pal.x_m, pal.y_m, 0.83, 1.38, t)
    start = Pose2D(0.0, 0.0, 0.0)
    scenario = TransportScenario(1, start, pal, PalletSite(-2.0, 0.0, 0.0), (), Bounds(-3.0, 4.5, -3.0, 3.0))
    config = make_transport_planner_config(curvature_limit_inv_m=0.30)
    geo = dataclasses.replace(G, axle_to_fork_tip_m=1.29, unloaded_footprint=Footprint(1.29, 0.17, 0.36),
                              pallet_depth_m=0.30, pallet_width_m=0.42)
    ask = dict(geometry=geo, target_pickup=pal, start_rear=start, c_stop_distance_m=0.886, lens_to_fork_tip_m=0.331)
    keep = ba.search_hull(hull, reach, min(config.clearance_m, (0.886 - 0.331) / 2))
    got = ba.plan_approach(scenario, config, pickup_obstacle=keep, **ask)
    assert got.plan.success, got.plan.status
    assert ba.hull_clear_of_reach(got.plan.approach.poses, geo.unloaded_footprint, hull, reach)


def test_a_reach_the_clearance_already_holds_leaves_the_hull_as_it_is():
    from forklift_core.planning.geometry import Rectangle

    hull = Rectangle(1.0, 2.0, 0.8, 1.4, 0.3)
    assert ba.search_hull(hull, 0.05, 0.10) == hull
    wide = ba.search_hull(hull, 0.286, 0.10)
    assert wide.length_m == pytest.approx(0.8 + 2 * 0.188) and wide.width_m == pytest.approx(1.4 + 2 * 0.188)


def test_a_whole_ways_checks_answer_as_pose_by_pose_and_measure_only_the_near_ones(monkeypatch):
    """They run inside a control tick: a 9 m way took 35-45 ms of it pose by pose (HIL 2026-12-23), and a tick over
    60 ms stops the truck."""
    fp, rng = Footprint(1.29, 0.17, 0.36), np.random.default_rng(3)
    hull = ba.Rectangle(2.0, 0.3, 0.7, 0.8, 0.4)
    seen = set()
    for _ in range(400):
        poses = np.column_stack((rng.uniform(-2, 5, 3), rng.uniform(-3, 3, 3), rng.uniform(-3.2, 3.2, 3)))
        apart = [ba.polygon_distance(ba._corners(p, fp), ba._rect_corners(hull)) for p in poses]  # noqa: SLF001
        assert (ba._apart_at_least(poses, fp, hull) <= np.array(apart) + 1e-9).all()  # noqa: SLF001
        reach = float(rng.choice((0.0, 0.1, 0.286, min(apart), 0.999 * min(apart))))
        clear = all(a > reach for a in apart)
        assert ba.hull_clear_of_reach(poses, fp, hull, reach) is clear, (poses, reach, apart)
        area = ba.Rectangle(1.5, 0.0, float(rng.uniform(6, 14)), float(rng.uniform(5, 12)), 0.2)
        inside = all(abs(v) <= h - 0.2 + 1e-9 for p in poses for q in ba._corners(p, fp)  # noqa: SLF001
                     for v, h in zip(ba._local(area, q), (area.length_m / 2, area.width_m / 2)))  # noqa: SLF001
        assert ba.path_inside(poses, fp, area, margin_m=0.2) is inside
        seen |= {("clear", clear), ("inside", inside)}
    assert len(seen) == 4  # each answer came up
    calls, exact = [], ba.polygon_distance
    monkeypatch.setattr(ba, "polygon_distance", lambda *a: calls.append(1) or exact(*a))
    way = [(x, 0.0, 0.0) for x in np.linspace(-9.0, 0.0, 900)]
    assert ba.hull_clear_of_reach(way, fp, ba.Rectangle(2.0, 0.0, 0.7, 0.8, 0.1), 0.286) and len(calls) < 9
    assert not ba.hull_clear_of_reach([(math.nan, 0.0, 0.0)], fp, hull, 0.1)


@pytest.mark.parametrize("read, half_m", [((2.859, 0.140, 4.0), 0.12), ((2.959, -0.149, 19.0), 0.15)])
def test_the_stand_a_turned_read_moves_back_to_is_one_the_search_takes(read, half_m):
    """Codex PR 1109 rounds 1-3: the stand was moved back to the reach the adoption asks for alone; the search's own
    outline, wider at the middle of its last step, still met the range rectangle -- by a side, then by a corner."""
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    reach, t = 0.286, math.radians(read[2])
    config = make_transport_planner_config(curvature_limit_inv_m=0.30)
    fp = Footprint(1.29, 0.17, 0.36)
    hull = ba.range_rectangle((2.859, 0.0, 0.0), half_m, 15.0, 0.30, 0.42, grow_m=0.095, grow_lateral_m=0.30)
    near = Pose2D(read[0] - 1.6 * math.cos(t), read[1] - 1.6 * math.sin(t), t)
    stand, back = ba.stand_back(near, fp, hull, need_m=reach + 0.005, reach_m=reach, clearance_m=config.clearance_m)
    assert back > 0.0 and math.dist((stand.x_m, stand.y_m), (near.x_m, near.y_m)) == pytest.approx(back)
    assert ba.fork_clearance(stand, fp, hull) >= reach + 0.005 - 1e-9
    pal = PalletSite(read[0], read[1], t)
    start = Pose2D(stand.x_m - 0.6885 * math.cos(t), stand.y_m - 0.6885 * math.sin(t), t)
    geo = dataclasses.replace(G, axle_to_fork_tip_m=1.29, unloaded_footprint=fp, pallet_depth_m=0.30, pallet_width_m=0.42)
    tips = 1.6 + back - 1.29 - 0.15
    got = ba.plan_approach(TransportScenario(1, start, pal, PalletSite(-2.0, 0.0, 0.0), (), Bounds(-3.0, 4.5, -3.0, 3.0)),
                           config, geometry=geo, target_pickup=pal, start_rear=start, c_stop_distance_m=0.331 + tips,
                           lens_to_fork_tip_m=0.331, pickup_obstacle=ba.search_hull(hull, reach, config.clearance_m))
    assert got.plan.success, got.plan.status


def test_a_square_stand_moves_back_no_farther_than_its_reach():
    fp, hull = Footprint(1.29, 0.17, 0.36), ba.range_rectangle((2.859, 0.0, 0.0), 0.12, 15.0, 0.30, 0.42)
    near = Pose2D(1.2, 0.0, 0.0)
    stand, back = ba.stand_back(near, fp, hull, need_m=0.291, reach_m=0.286, clearance_m=0.10)
    assert ba.fork_clearance(stand, fp, hull) == pytest.approx(0.291, abs=1e-6)
    assert ba.stand_back(stand, fp, hull, need_m=0.291, reach_m=0.286, clearance_m=0.10)[1] == pytest.approx(0.0, abs=1e-6)


def _wandering_stops(rng, s, k, n=40):
    """End poses of stops whose steering moves meanwhile, the first way or back: (x, y, yaw) in the truck's frame."""
    out = []
    for _ in range(n):
        ds, pose = s / 24, np.zeros(3)
        kappa, sign = rng.uniform(-k, k), rng.choice((-1.0, 1.0))
        for _ in range(int(rng.integers(1, 25))):
            if rng.random() < 0.1:  # a stop may begin the one way and end the other
                sign, kappa = -sign, -kappa
            kappa = float(np.clip(kappa + rng.uniform(-k, k), -k, k)) if rng.random() < 0.5 else math.copysign(k, kappa)
            mid = pose[2] + sign * ds * kappa / 2
            pose = pose + np.array((sign * ds * math.cos(mid), sign * ds * math.sin(mid), sign * ds * kappa))
            out.append(tuple(pose))
    return out


def test_no_stop_leaves_the_shape_it_is_judged_by():
    """C's move forward to read (2026-12-23): the reach counted the tips' swing sideways as forward. The shape is the true
    one -- it holds every stop, the steering moving through all its range meanwhile -- and stays far under the old number."""
    rng = np.random.default_rng(5)
    fp = Footprint(1.29, 0.17, 0.36)
    for _ in range(60):
        s, k = float(rng.uniform(0.02, 0.15)), float(rng.uniform(0.0, 1.5))
        rear = (float(rng.uniform(-1, 1)), float(rng.uniform(-1, 1)), float(rng.uniform(-3, 3)))
        hull = ba.Rectangle(rear[0] + 1.75 * math.cos(rear[2] + 0.1), rear[1] + 1.75 * math.sin(rear[2] + 0.1),
                            float(rng.uniform(0.3, 0.7)), 0.8, rear[2] + float(rng.uniform(-0.4, 0.4)))
        area = ba.Rectangle(rear[0] + 0.5 * math.cos(rear[2]), rear[1] + 0.5 * math.sin(rear[2]),
                            float(rng.uniform(1.6, 2.2)), float(rng.uniform(0.6, 1.2)), rear[2])
        clear, inside = ba.stop_shape_clear([rear], fp, hull, s, k), ba.stop_shape_inside([rear], fp, area, s, k)
        c, sn = math.cos(rear[2]), math.sin(rear[2])
        for x, y, yaw in _wandering_stops(rng, s, k):
            p = (rear[0] + c * x - sn * y, rear[1] + sn * x + c * y, rear[2] + yaw)
            assert not clear or ba.polygon_distance(ba._corners(p, fp), ba._rect_corners(hull)) > 0.0  # noqa: SLF001
            assert not inside or ba.path_inside([p], fp, area)


def test_the_shape_comes_forward_by_the_way_and_the_corners_turn():
    """The table of docs/plans/2026-12-23-c-near-read.md 2, a hull across the way ahead."""
    fp, s = Footprint(1.29, 0.17, 0.36), 0.1004
    for k, forward in ((0.48, 0.117), (0.90, 0.129), (1.43, 0.140)):
        def clear(gap, k=k):
            return ba.stop_shape_clear([(0.0, 0.0, 0.0)], fp, ba.Rectangle(1.29 + gap + 0.5, 0.0, 1.0, 3.0, 0.0), s, k)
        assert clear(forward + 0.003) and not clear(forward - 0.003), k
        one = ba.sweep_reach(fp, speed_mps=0.12, latency_s=0.30, decel_mps2=0.5, kappa_max_inv_m=k, margin_m=0.05)
        assert ba.stop_way(speed_mps=0.12, latency_s=0.30, decel_mps2=0.5, margin_m=0.05) == pytest.approx(s)
        assert forward < one < s * (1.0 + 1.3393 * k)  # the same shape in whatever direction it goes farthest
    assert not ba.stop_shape_clear([(math.nan, 0.0, 0.0)], fp, ba.Rectangle(9.0, 0.0, 1.0, 1.0, 0.0), s, 0.5)
    assert not ba.stop_shape_inside([(math.nan, 0.0, 0.0)], fp, ba.Rectangle(0.0, 0.0, 9.0, 9.0, 0.0), s, 0.5)


def test_the_shape_of_a_way_is_asked_at_every_pose_of_it():
    fp, hull = Footprint(1.29, 0.17, 0.36), ba.Rectangle(2.01, 0.0, 0.4, 3.0, 0.0)
    way = [(x, 0.0, 0.0) for x in np.linspace(0.0, 0.40, 21)]  # the tips end 0.12 m before it
    assert ba.stop_shape_clear(way[:-2], fp, hull, 0.1004, 0.48) and not ba.stop_shape_clear(way, fp, hull, 0.1004, 0.9)


def _free_step_by_step(start, to, fp, hull, area, s, kappa, need):
    """The way of C's move to read as it was judged before: one pose after the other."""
    x, y, yaw = start
    d, out = 0.0, to > 0.0  # straight back it is asked about the pallet from where it is clear of it on
    for f in np.linspace(0.0, to, 2 + int(math.ceil(abs(to) / 0.005))):
        pose = (x + f * math.cos(yaw), y + f * math.sin(yaw), yaw)
        clear = ba.stop_shape_clear([pose], fp, hull, s, kappa) and ba.fork_clearance(pose, fp, hull) >= need
        if out and not clear:
            return d, "hull_too_close"
        out = clear
        if not ba.stop_shape_inside([pose], fp, area, s, kappa):
            return d, "outside_area"
        d = float(f) if out else 0.0
    return (d, None) if out else (0.0, "hull_too_close")


def test_the_free_way_straight_is_judged_at_once_and_as_one_pose_after_the_other(monkeypatch):
    """It is asked inside a control tick: 52 poses one by one took 50 ms there, and one cycle over 60 ms ends the mission
    (UBAI 2026-12-24)."""
    fp = Footprint(1.29, 0.17, 0.36)
    rng, whys = np.random.default_rng(7), []
    exact, asked = ba.fork_clearance, []
    for _ in range(300):
        start = (*rng.uniform(-0.3, 0.3, 2), rng.uniform(-0.6, 0.6))
        ahead = fp.front_m + rng.uniform(0.02, 0.8)
        hull = Rectangle(start[0] + ahead * math.cos(start[2]) + 0.2, start[1] + ahead * math.sin(start[2]) + rng.uniform(-0.7, 0.7),
                         0.4, 0.5, rng.uniform(-0.6, 0.6))
        area = Rectangle(0.4, 0.0, rng.uniform(2.2, 4.5), rng.uniform(1.0, 3.0), rng.uniform(-0.2, 0.2))
        to, s, kappa, need = rng.choice((-0.1, 0.12, 0.26, 0.5)), rng.uniform(0.0, 0.2), rng.uniform(0.0, 1.4), rng.uniform(0.0, 0.1)
        want = _free_step_by_step(start, to, fp, hull, area, s, kappa, need)
        monkeypatch.setattr(ba, "fork_clearance", lambda *a: asked.append(1) or exact(*a))
        n = len(asked)
        got = ba.straight_free(start, to, fp, hull, area, s_m=s, kappa_max_inv_m=kappa, need_m=need)
        monkeypatch.setattr(ba, "fork_clearance", exact)
        assert got[0] == pytest.approx(want[0], abs=1e-12) and got[1] == want[1]
        assert len(asked) - n <= 3, "the exact distance is asked where the bound does not tell, not at every pose"
        whys.append((got[1], got[0] > 0.0))
    assert {("hull_too_close", True), ("outside_area", True), (None, True)} <= set(whys), set(whys)


def test_a_truck_standing_in_the_pallets_reach_backs_straight_out_of_it_and_never_goes_nearer():
    """Truck 2026-12-28: called a person with 0.30 m free behind it, its stand itself 3 mm inside what a stop could reach."""
    fp, s, kappa = Footprint(1.29, 0.17, 0.36), 0.1004, 0.9
    hull, area = Rectangle(fp.front_m + 0.06 + 0.2, 0.0, 0.4, 0.6, 0.0), Rectangle(0.0, 0.0, 9.0, 9.0, 0.0)

    def free(to, area=area):
        return ba.straight_free((0.0, 0.0, 0.0), to, fp, hull, area, s_m=s, kappa_max_inv_m=kappa, need_m=0.05)

    assert free(0.05) == (0.0, "hull_too_close")
    assert free(-0.30) == (pytest.approx(-0.30), None)
    assert free(-0.02) == (0.0, "hull_too_close"), "not out of it yet: no stand to leave the truck at"
    assert free(-0.30, Rectangle(0.6, 0.0, 1.6, 9.0, 0.0)) == (0.0, "outside_area")  # what is behind is asked all the way
    back = [(-d, 0.0, 0.0) for d in np.linspace(0.0, 0.30, 31)]
    assert ba.shape_clear_leaving(back, fp, hull, s, kappa) and not ba.stop_shape_clear(back, fp, hull, s, kappa)
    assert not ba.shape_clear_leaving(back[:2], fp, hull, s, kappa)
    assert not ba.shape_clear_leaving([*back, back[0]], fp, hull, s, kappa)


def _stored_leg(name):
    """A gear change a run stood at: its next leg, and the way the tracker is predicted to take from that stand."""
    import json
    from pathlib import Path

    from forklift_core.control import cusp_stall
    from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig

    case = json.loads((Path(__file__).resolve().parents[2] / "fixtures" / name).read_text())
    path = case.get("path") or case["transport_path"]
    stall = case.get("stall") or {"rear": case["rear"], "leg_index": case["stalled_leg"]}
    tracker = RearAxlePathTracker(*(np.asarray(path[k], float) for k in ("poses", "directions", "curvatures_inv_m")),
                                  TrackerConfig(**(case.get("config") or case["tracker_config"])))
    tracker.skip_legs(int(stall["leg_index"]))
    steps = cusp_stall.next_leg_steps(tracker, stall["rear"], lambda pose: True)
    try:
        while True:
            next(steps)
    except StopIteration as done:
        way = done.value[1]
    at, ends = int(tracker.leg_end_index), [int(e) for e in tracker._leg_ends]  # noqa: SLF001
    return np.asarray(path["poses"], float)[at:min(e for e in ends if e > at) + 1], np.asarray(way, float)


def _made_leg(sign):
    rng = np.random.default_rng(5)
    s = np.linspace(0.0, 4.0, 201)
    leg = np.column_stack((sign * np.sin(s / 2.0) * 2.0, 2.0 - 2.0 * np.cos(s / 2.0), sign * s / 2.0))
    leg = np.insert(leg, 50, leg[50], axis=0)  # a pose twice: a segment without a length
    on = leg[rng.integers(0, len(leg), 60)]  # half of them on the path's own poses: two segments equally near
    return leg, np.vstack((on, on + rng.normal(0.0, (0.05, 0.05, 0.1), on.shape)))


@pytest.mark.parametrize("made", [
    lambda: _stored_leg("cusp_goal_stall/seed4_return.json"), lambda: _stored_leg("scene_replan_line_m_s1_m3_cusp.json"),
    lambda: _made_leg(1.0), lambda: _made_leg(-1.0)], ids=["return", "transport", "made", "made_reversed"])
def test_a_whole_ways_deviations_are_its_poses_own_to_the_last_bit(made):
    """All of a predicted way against all of a leg at once (a control tick has 20 ms), as one by one."""
    leg, way = made()
    assert len(leg) > 10 and len(way) > 10
    for poses in (leg, leg[::-1], leg[:1]):
        one = [ba.path_deviation(poses, tuple(float(v) for v in p)) for p in way]
        assert [(a.hex(), b.hex()) for a, b in ba.path_deviations(poses, way)] == [
            (float(a).hex(), float(b).hex()) for a, b in one]


# --- a start too close to the pallet (the brief's cases C and D; lead 2026-12-27) ---------------------------------------------
CLOSE_HULL = ba.range_rectangle((PAL.x_m, PAL.y_m, PAL.yaw_rad), 0.12, 15.0, G.pallet_depth_m, G.pallet_width_m,
                                grow_m=0.10, grow_lateral_m=0.20)
REACH = 0.31


def _close(gap_m, lateral=0.0, *, props=(), bounds=None, back_off_m=1.20, heading=0.0, pallet=PAL, **kw):
    """The way to the stand from a truck whose tips are ``gap_m`` before the pallet's face."""
    start = Pose2D(pallet.x_m - G.pallet_depth_m / 2 - gap_m - G.axle_to_fork_tip_m, pallet.y_m + lateral, heading)
    sc = TransportScenario(seed=0, start_rear=start, pickup=pallet, destination=PalletSite(0.5, 3.0, math.pi),
                           props=tuple(props), bounds=bounds or Bounds(-4.0, 7.0, -4.0, 4.0))
    stand_back_m = 0.25
    return start, ba.plan_approach(sc, geometry=G, target_pickup=pallet, start_rear=start, c_stop_distance_m=C_STOP + stand_back_m,
                                   lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10),
                                   back_off_m=back_off_m, **kw)


@pytest.mark.parametrize("lateral", [0.0, 0.45])
@pytest.mark.parametrize("gap_m", [-0.10, 0.0, 0.05, 0.20, 0.40])
def test_a_start_too_close_to_the_pallet_backs_straight_off_first(gap_m, lateral):
    start, got = _close(gap_m, lateral)
    assert got.plan.success, got.plan.status
    poses, dirs = np.asarray(got.plan.approach.poses), np.asarray(got.plan.approach.directions)
    n = ba.leaving(poses, dirs, G.unloaded_footprint, CLOSE_HULL, REACH)
    assert n > 0 and np.all(dirs[:n + 1] < 0) and np.all(poses[:n + 1, 2] == pytest.approx(start.yaw_rad))
    assert ba.hull_clear_of_reach(poses[n:], G.unloaded_footprint, CLOSE_HULL, REACH)
    assert "b_backs_off" in got.warnings and got.back_off["length_m"] > 0.0


def test_the_way_from_far_enough_is_as_before():
    _, on = _close(1.2, 0.3)
    _, off = _close(1.2, 0.3, back_off_m=0.0)
    assert on.back_off is None and "b_backs_off" not in on.warnings
    assert np.array_equal(on.plan.approach.poses, off.plan.approach.poses)


def _last_straight(path):
    """The length of the way's end that lies on the pallet's axis, forward."""
    poses, dirs = np.asarray(path.poses), np.asarray(path.directions)
    off = (dirs <= 0) | (np.abs(poses[:, 1] - PAL.y_m) > 0.002) | (np.abs(poses[:, 2] - PAL.yaw_rad) > 0.002)
    return float(poses[-1, 0] - poses[int(np.flatnonzero(off)[-1]) + 1 if off.any() else 0, 0])


def test_lined_up_from_farther_off_the_last_straight_is_that_much_longer():
    """docs/plans/2026-12-29-lines-up-again.md: a start right before the pallet, that has not lined up twice."""
    _, near = _close(0.05, 0.05)
    _, far = _close(0.05, 0.05, farther_m=0.30)
    assert far.plan.success and far.straight_m == pytest.approx(G.alignment_straight_m + 0.30)
    assert _last_straight(far.plan.approach) > _last_straight(near.plan.approach) + 0.30
    assert np.allclose(far.plan.approach.poses[-1], near.plan.approach.poses[-1])


def test_with_no_room_for_the_longer_straight_it_lines_up_as_near_as_before():
    room = Bounds(PAL.x_m - 3.2, 7.0, -4.0, 4.0)
    _, near = _close(0.05, bounds=room)
    _, far = _close(0.05, bounds=room, farther_m=1.0)
    assert near.plan.success and far.plan.success and far.straight_m == near.straight_m
    assert np.array_equal(far.plan.approach.poses, near.plan.approach.poses)


def test_the_longer_straight_s_search_leaves_time_for_the_usual_one(monkeypatch):
    """Codex: both had the one deadline, and the first could use it up."""
    given, search = [], ba._search

    def slow(*a, deadline=None, **kw):
        given.append(deadline)
        return search(*a, deadline=deadline, **kw)

    monkeypatch.setattr(ba, "_search", slow)
    end = time.monotonic() + 8.0
    room = Bounds(PAL.x_m - 3.2, 7.0, -4.0, 4.0)
    _, got = _close(0.05, bounds=room, farther_m=1.0, deadline=end)
    assert got.plan.success and min(given) <= end - 3.5 and max(given) == end


def test_drawn_again_on_its_way_it_does_not_go_back_for_the_longer_straight():
    """A stop's replan 1.5 m before the face: past where the longer straight would begin."""
    assert np.array_equal(_plan(1.50, farther_m=0.30).plan.approach.poses, _plan(1.50).plan.approach.poses)


def test_without_the_option_a_start_too_close_is_refused_as_before():
    assert _close(0.20, back_off_m=0.0)[1].plan.status == "approach:invalid_start"


def test_a_pallet_behind_the_truck_is_not_backed_into():
    """Its forks point away from the pallet: straight back is where the pallet is."""
    start, got = _close(0.0, heading=0.0, pallet=PalletSite(PAL.x_m, PAL.y_m, 0.0))
    assert got.plan.success
    behind = Pose2D(PAL.x_m + G.pallet_depth_m / 2 + 0.05 + G.unloaded_footprint.rear_m, PAL.y_m, 0.0)
    sc = TransportScenario(seed=0, start_rear=behind, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                           bounds=Bounds(-4.0, 9.0, -4.0, 4.0))
    again = ba.plan_approach(sc, geometry=G, target_pickup=PAL, start_rear=behind, c_stop_distance_m=C_STOP + 0.25,
                             lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10), back_off_m=1.20)
    assert again.plan.status == "approach:invalid_start"


def test_only_a_straight_reverse_from_the_start_counts_as_leaving():
    start, got = _close(0.20)
    poses, dirs = np.array(got.plan.approach.poses), np.array(got.plan.approach.directions)
    fp = G.unloaded_footprint
    assert ba.leaving(poses, -dirs, fp, CLOSE_HULL, REACH) == 0
    turned = poses.copy()
    turned[2, 2] += 0.05
    assert ba.leaving(turned, dirs, fp, CLOSE_HULL, REACH) == 0
    far = poses.copy()
    far[:, 0] -= 2.0
    assert ba.leaving(far, dirs, fp, CLOSE_HULL, REACH) == 0  # nothing to leave


from forklift_core.planning.grid_collision import rasterize  # noqa: E402

LEAST = ba.search_hull(Rectangle(PAL.x_m, PAL.y_m, G.pallet_depth_m, G.pallet_width_m, 0.0), REACH, 0.10)
# how far back of its nominal stop the stand is put for that rectangle (``b_plan_inputs``)
BACK = ba.stand_back(Pose2D(PAL.x_m - G.pallet_depth_m / 2 - G.axle_to_fork_tip_m - (C_STOP - LENS_TO_TIP), PAL.y_m, 0.0),
                     G.unloaded_footprint, CLOSE_HULL, need_m=REACH + 0.005, reach_m=REACH, clearance_m=0.10)[1]


@pytest.mark.parametrize("room_m, blocked", [(0.35, True), (0.75, False), (1.10, False)])
def test_with_something_behind_it_goes_as_far_back_as_there_is_and_looks_from_there(room_m, blocked):
    """The brief's D: "back up only as far as the obstacle allows and align with the pallet"."""
    gap = 0.20
    start = Pose2D(PAL.x_m - G.pallet_depth_m / 2 - gap - G.axle_to_fork_tip_m, PAL.y_m, 0.0)
    tail = start.x_m - G.unloaded_footprint.rear_m
    wall = Rectangle(tail - room_m - 0.10, start.y_m, 0.20, 0.72, 0.0)
    sc = TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                           bounds=Bounds(-4.0, 7.0, -4.0, 4.0))
    seen = rasterize([wall], sc.bounds, 0.02)

    def ask(least):
        return ba.plan_approach(sc, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP + BACK,
                                lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10),
                                back_off_m=1.20, back_off_least=least, occupancy=seen)
    got = ask(LEAST)
    assert got.plan.success, (got.plan.status, got.back_off)
    assert got.back_off["blocked"] is blocked and (got.back_off["clip_m"] > 0.0) is blocked
    poses, dirs = np.asarray(got.plan.approach.poses), np.asarray(got.plan.approach.directions)
    fp, hull = G.unloaded_footprint, ba.clipped(CLOSE_HULL, got.back_off["clip_m"])
    n = ba.leaving(poses, dirs, fp, hull, REACH)
    assert n > 0 and ba.hull_clear_of_reach(poses[n:], fp, hull, REACH)
    assert ba.hull_clear_of_reach(poses[n:], fp, Rectangle(PAL.x_m, PAL.y_m, G.pallet_depth_m, G.pallet_width_m, 0.0), REACH)
    assert min(ba.fork_clearance(p, fp, wall) for p in poses) >= 0.10 - 0.02
    lens = PAL.x_m - G.pallet_depth_m / 2 - (poses[-1][0] + G.axle_to_fork_tip_m) + LENS_TO_TIP
    assert lens == pytest.approx(C_STOP + BACK - got.back_off["clip_m"], abs=1e-3)
    assert ask(None).plan.success is not blocked


def test_with_no_room_at_all_behind_and_the_pallet_at_the_tips_there_is_no_way():
    start = Pose2D(PAL.x_m - G.pallet_depth_m / 2 - 0.05 - G.axle_to_fork_tip_m, PAL.y_m, 0.0)
    wall = Rectangle(start.x_m - G.unloaded_footprint.rear_m - 0.12 - 0.10, 0.0, 0.20, 3.0, 0.0)
    sc = TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                           bounds=Bounds(-4.0, 7.0, -4.0, 4.0))
    seen = rasterize([wall], sc.bounds, 0.02)
    got = ba.plan_approach(sc, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP + BACK,
                           lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10),
                           back_off_m=1.20, back_off_least=LEAST, occupancy=seen)
    assert got.plan.status == "approach:invalid_start"


def test_another_pallet_on_the_nominal_straight_does_not_close_the_shorter_one():
    """Codex 2026-12-27: beside the start, where the nominal last straight begins and the shorter one does not."""
    from forklift_core.planning.other_pallets import OtherPallet

    room, gap = 0.45, 0.20
    start = Pose2D(PAL.x_m - G.pallet_depth_m / 2 - gap - G.axle_to_fork_tip_m, PAL.y_m, 0.0)
    tail = start.x_m - G.unloaded_footprint.rear_m
    wall = Rectangle(tail - room - 0.10, start.y_m, 0.20, 0.72, 0.0)
    sc = TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                           bounds=Bounds(-4.0, 7.0, -4.0, 4.0))
    seen = rasterize([wall], sc.bounds, 0.02)
    fp = G.unloaded_footprint
    parts = ((fp.front_m, fp.rear_m, fp.half_width_m, 0.0),)

    def ask(others, on):
        return ba.plan_approach(sc, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP + BACK,
                                lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10),
                                back_off_m=on, back_off_least=LEAST, occupancy=seen, others=others,
                                truck_parts=parts if others else None)
    free = ask((), 1.20)
    assert free.plan.success and free.back_off["straight_m"] < free.straight_m
    other = OtherPallet("P2", tail - 0.60, PAL.y_m, 0.0, 0.10, 0.10)
    on, off = ask((other,), 1.20), ask((other,), 0.0)
    assert off.plan.status == "approach:straight_collision"
    assert on.plan.success and on.other_gaps["P2"] > 0.0


NEAR_HULL = ba.range_rectangle((PAL.x_m, PAL.y_m, PAL.yaw_rad), 0.10, 5.0, G.pallet_depth_m, G.pallet_width_m)


def _boxed(room_m, aside_m, *, back_m=0.0, side=True):
    """The brief's D, the truck ``aside_m`` beside the pallet's line: something behind it and beside the pallet."""
    start = Pose2D(PAL.x_m - G.pallet_depth_m / 2 - 0.20 - G.axle_to_fork_tip_m, PAL.y_m - aside_m, 0.0)
    walls = [Rectangle(start.x_m - G.unloaded_footprint.rear_m - room_m - 0.20, start.y_m, 0.40, 2.0, 0.0)]
    if side:
        walls.append(Rectangle(PAL.x_m - 0.80, PAL.y_m + 0.36 + 0.55 + 0.20, 0.80, 0.40, 0.0))
    start = Pose2D(start.x_m - back_m, start.y_m, 0.0)
    sc = TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                           bounds=Bounds(-4.0, 7.0, -4.0, 4.0))
    return start, sc, rasterize(walls, sc.bounds, 0.05)


@pytest.mark.parametrize("room_m, sees", [(0.40, False), (0.80, True), (1.60, True)])
def test_a_start_too_close_goes_straight_back_to_where_the_pallet_is_in_the_picture(room_m, sees):
    start, sc, seen = _boxed(room_m, 0.45)
    half = math.radians(38.0)
    got = ba.plan_approach(sc, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP + BACK,
                           lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10),
                           back_off_m=1.20, back_off_least=LEAST, occupancy=seen, read_half_rad=half)
    assert got.plan.success and {"b_backs_off", "b_reads_first"} <= set(got.warnings), got.plan.status
    poses, dirs = np.asarray(got.plan.approach.poses), np.asarray(got.plan.approach.directions)
    assert np.all(dirs < 0) and np.allclose(poses[:, 1:], [start.y_m, 0.0])
    ahead = PAL.x_m - G.pallet_depth_m / 2 - (poses[-1][0] + G.axle_to_fork_tip_m - LENS_TO_TIP)
    assert (math.atan2(0.45 + G.pallet_width_m / 2, ahead) <= half + 1e-9) is sees
    hull = ba.clipped(CLOSE_HULL, got.back_off["clip_m"])
    assert ba.hull_clear_of_reach(poses[-1:], G.unloaded_footprint, hull, REACH)
    assert start.x_m - poses[-1][0] <= room_m - 0.05


def test_a_start_that_is_not_too_close_is_not_sent_back_to_read():
    start, sc, seen = _boxed(3.0, 0.0, back_m=1.5, side=False)
    got = ba.plan_approach(sc, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP + BACK,
                           lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10),
                           back_off_m=1.20, back_off_least=LEAST, occupancy=seen, read_half_rad=math.radians(38.0))
    assert not got.plan.success


def test_short_turns_find_the_way_the_search_has_not():
    """Read from where it backed off to: the outline as read, 0.8 m behind where it stood."""
    start, sc, seen = _boxed(0.80, 0.45, back_m=0.47)
    stand, back = ba.stand_back(Pose2D(PAL.x_m - G.pallet_depth_m / 2 - G.axle_to_fork_tip_m - (C_STOP - LENS_TO_TIP), PAL.y_m, 0.0),
                                G.unloaded_footprint, NEAR_HULL, need_m=REACH + 0.005, reach_m=REACH, clearance_m=0.10)

    def ask(turns_s):
        return ba.plan_approach(sc, geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP + back,
                                lens_to_fork_tip_m=LENS_TO_TIP, pickup_obstacle=ba.search_hull(NEAR_HULL, REACH, 0.10),
                                back_off_m=1.20, occupancy=seen, turns_s=turns_s, deadline=time.monotonic() + 2.0)
    assert not ask(0.0).plan.success
    got = ask(8.0)
    assert got.plan.success, got.plan.status
    poses = np.asarray(got.plan.approach.poses)
    assert ba.hull_clear_of_reach(poses, G.unloaded_footprint, NEAR_HULL, REACH) and "b_short_turns" in got.warnings
    assert poses[-1] == pytest.approx([stand.x_m, stand.y_m, 0.0], abs=2e-3)


def _beside(gap_m, *, front=False):
    """A truck on its way to the pallet that stands ``gap_m`` beside a wall, held there before it backs on along the way."""
    start = Pose2D(1.0, 1.0, 0.0)
    fp = G.unloaded_footprint
    walls = [Rectangle(start.x_m - 0.6, start.y_m + fp.half_width_m + gap_m + 0.10, 1.2, 0.20, 0.0)]
    if front:
        walls.append(Rectangle(start.x_m + fp.front_m + 0.10 + 0.05, start.y_m, 0.20, 1.2, 0.0))
    sc = TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                           bounds=Bounds(-4.0, 7.0, -4.0, 4.0))
    kw = dict(geometry=G, target_pickup=PAL, start_rear=start, c_stop_distance_m=C_STOP + BACK, lens_to_fork_tip_m=LENS_TO_TIP,
              pickup_obstacle=ba.search_hull(CLOSE_HULL, REACH, 0.10), back_off_m=1.20, back_off_least=LEAST,
              occupancy=rasterize(walls, sc.bounds, 0.02), permit_clearance_m=0.06, turns_s=8.0, trace=[])
    xs = np.linspace(0.0, -1.0, 26)
    held = (np.column_stack((start.x_m + xs, np.full(26, start.y_m), np.zeros(26))), np.full(26, -1, np.int8), np.zeros(26))
    now = time.monotonic()
    job = {"args": (sc, None), "kwargs": {**kw, "deadline": now + 5.0}, "same_as": {"poses": held[0], "remaining_m": 1.0},
           "short": {"held": (-1, 0), "first": False, "tried": [], "way": held, "until": now + 20.0}}
    return start, walls, job


def test_a_stand_no_way_begins_at_is_left_by_a_short_move_first():
    """Mocks lkrep4 and dm_rb, 2026-12-27: beside a pillar, ``approach:invalid_start`` every 30 s for 20 min, a metre free ahead."""
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    start, walls, job = _beside(0.03)
    job["args"] = (job["args"][0], make_transport_planner_config())
    without = pw._run("plan_approach", {k: v for k, v in job.items() if k != "short"} | {"kwargs": {**job["kwargs"], "turns_s": 0.0}})
    assert without["result"].status == "approach:invalid_start"
    got = pw._run("plan_approach", job)
    assert got["result"].success, got["result"].status
    way = got["result"].approach
    poses = np.asarray(way.poses)
    assert got["short_move"][2] in (0.4, 0.2) and got["same_path"] is False and "late" not in got
    assert poses[0] == pytest.approx([start.x_m, start.y_m, start.yaw_rad]) and way.start_backoff["status"] == "prefix"
    assert min(ba.fork_clearance(p, G.unloaded_footprint, w) for p in poses for w in walls) >= 0.0
    lens = PAL.x_m - G.pallet_depth_m / 2 - (poses[-1][0] + G.axle_to_fork_tip_m) + LENS_TO_TIP
    assert lens == pytest.approx(C_STOP + BACK, abs=1e-3)  # on to the stand, as any way
    again = pw._run("plan_approach", {**job, "short": {**job["short"], "tried": [tuple(got["short_move"])], "until": time.monotonic() + 20.0},
                                      "kwargs": {**job["kwargs"], "deadline": time.monotonic() + 5.0}})
    assert tuple(again.get("short_move", ())) != tuple(got["short_move"])  # never the same one from here


@pytest.mark.parametrize("why", ["no way from there either", "every one tried", "walls all round"])
def test_after_a_short_move_with_no_way_from_its_end_the_way_it_was_held_on_is_gone_on(monkeypatch, why):
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import MissionPlan, make_transport_planner_config

    start, _, job = _beside(0.03, front=why == "walls all round")
    job["args"] = (job["args"][0], make_transport_planner_config())
    if why == "every one tried":
        job["short"]["tried"] = [(gear, turn, m) for gear in (1, -1) for turn in (-1, 0, 1) for m in (0.4, 0.2)]
    asked = []

    def none(*a, **k):
        asked.append((k["start_rear"], k.get("turns_s", 0.0)))
        return ba.BApproach(MissionPlan(False, "approach:no_path"), 0.3, (), None, 1.0)
    monkeypatch.setattr(ba, "plan_approach", none)
    got = pw._run("plan_approach", job)
    assert sum(s for _, s in asked) <= 20.0 / 4 + 0.01  # the short turns leave the short move its time
    if why != "no way from there either":
        assert not got["result"].success and "short_move" not in got and all(p == start for p, _ in asked)
        return
    held, poses = job["short"]["way"][0], np.asarray(got["result"].approach.poses)
    assert got["result"].success and asked[-1][0] != start
    assert poses[0] == pytest.approx(held[0]) and poses[-1] == pytest.approx(held[-1])
    assert min(np.hypot(*(poses[1:-1] - held[0])[:, :2].T)) < 0.03  # back past where it stood


def _to_begin(gap_m, **kw):
    """The first plan of a mission: no way it is held on, and the pallet's own back-off as the operating run asks it."""
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    start, walls, job = _beside(gap_m, **kw)
    return start, walls, {"args": (job["args"][0], make_transport_planner_config()), "begins": True,
                          "kwargs": {k: v for k, v in job["kwargs"].items() if k not in ("deadline", "turns_s")}}


def _lens(poses):
    return PAL.x_m - G.pallet_depth_m / 2 - (poses[-1][0] + G.axle_to_fork_tip_m) + LENS_TO_TIP


@pytest.mark.parametrize("gap_m, begins", [(0.055, True), (0.04, True), (0.03, True), (-0.03, False)])
def test_a_mission_begins_beside_a_wall_as_near_as_the_permission_lets_it(gap_m, begins):
    """Scenario round 1, 2026-12-29: 30 cm beside a wall, its marks 4 cm from the truck: the person was called after 8 s. The
    planner's marks reach 5 cm farther than those the permission judges a truck at 0.20 m/s by."""
    from forklift_core.planning import plan_worker as pw

    start, walls, job = _to_begin(gap_m)
    got = pw._run("plan_approach", job)
    held = pw._run("plan_approach", {k: v for k, v in job.items() if k != "begins"})  # a truck on its way: as before
    assert held["result"].status == "approach:invalid_start"
    if not begins:
        assert got["result"].status == "approach:invalid_start"
        return
    assert got["result"].success, got["result"].status
    poses = np.asarray(got["result"].approach.poses)
    assert min(ba.fork_clearance(p, G.unloaded_footprint, w) for p in poses for w in walls) >= 0.01 - 1e-6
    assert min(ba.fork_clearance(p, G.unloaded_footprint, CLOSE_HULL) for p in poses[-1:]) > 0.0
    assert _lens(poses) == pytest.approx(C_STOP + BACK, abs=1e-3)  # to the stand, as any way


@pytest.mark.parametrize("d, bend", [(0.30, None), (-0.10, None), (0.30, [-0.1125, 0.0])])
@pytest.mark.parametrize("gap_m, goes", [(0.12, True), (0.07, True), (0.04, True), (-0.03, False)])
def test_the_move_to_look_again_goes_beside_a_wall_as_near_too(d, bend, gap_m, goes):
    """Scenario round 2, 2026-12-29: 30 cm beside a wall each move of the second look was refused at the planner's own 10 cm, and the
    person was called four to six times."""
    from forklift_core.planning import plan_worker as pw

    start, walls, job = _to_begin(gap_m)
    more = {"relook_m": d, **({} if bend is None else {"relook_bend": {
        "bend": bend, "area": [start.x_m, start.y_m, 6.0, 6.0, 0.0], "stop": [0.05, 0.02], "need_m": 0.02}})}
    kwargs = {k: v for k, v in {**job["kwargs"], **more}.items() if k not in ("back_off_m", "back_off_least")}
    got = pw._run("plan_approach", {**job, "kwargs": kwargs})
    assert got["result"].success is goes, got["result"].status
    if goes:
        poses = np.asarray(got["result"].approach.poses)
        assert min(ba.fork_clearance(p, G.unloaded_footprint, w) for p in poses for w in walls) >= 0.01 - 1e-6


@pytest.mark.parametrize("d", [0.30, -0.10])
def test_the_move_to_look_again_keeps_its_room_where_it_goes(d):
    """Only its sides are nearer: 7 cm of marks before it (behind it, going back) stop it as before."""
    from forklift_core.planning import plan_worker as pw

    start, _, job = _to_begin(0.04)
    fp, occ = G.unloaded_footprint, job["kwargs"]["occupancy"]
    for off, goes in ((0.07, False), (0.16, True)):
        x = start.x_m + d + (fp.front_m + off if d > 0 else -fp.rear_m - off)
        grid = np.array(occ.occupied)
        grid[int((x - occ.origin_x_m) / occ.resolution_m), int((start.y_m - occ.origin_y_m) / occ.resolution_m)] = True
        kwargs = {**job["kwargs"], "relook_m": d, "occupancy": dataclasses.replace(occ, occupied=grid)}
        got = pw._run("plan_approach", {**job, "kwargs": kwargs})
        assert got["result"].success is goes, (off, got["result"].status)


@pytest.mark.parametrize("ahead_m, begins", [(0.07, True), (0.03, False)])
def test_what_lies_before_the_stop_keeps_its_room(ahead_m, begins):
    """Codex: with 1 cm before the stop too, the permission stood the truck 3.5 cm short of it, and nothing asked again."""
    from forklift_core.planning import plan_worker as pw

    _, _, job = _to_begin(0.04)
    poses = np.asarray(pw._run("plan_approach", job)["result"].approach.poses)
    x, y, yaw = poses[-1]
    tip = x + G.unloaded_footprint.front_m * math.cos(yaw), y + G.unloaded_footprint.front_m * math.sin(yaw)
    occ = job["kwargs"]["occupancy"]
    grid = np.array(occ.occupied)
    i = math.ceil((tip[0] + ahead_m - occ.origin_x_m) / occ.resolution_m - 1e-9)  # the first cell wholly past it
    grid[i, int((tip[1] - occ.origin_y_m) / occ.resolution_m)] = True
    got = pw._run("plan_approach", {**job, "kwargs": {**job["kwargs"], "occupancy": dataclasses.replace(occ, occupied=grid)}})
    assert got["result"].success is begins, got["result"].status


def test_a_start_with_room_is_asked_no_more_than_before(monkeypatch):
    from forklift_core.planning import plan_worker as pw

    rooms, whole = [], ba.plan_approach
    monkeypatch.setattr(ba, "plan_approach", lambda *a, **k: rooms.append(k.get("permit_clearance_m", 0.0)) or whole(*a, **k))
    assert pw._run("plan_approach", _to_begin(0.15)[2])["result"].success and rooms == [0.0]


@pytest.mark.parametrize("found", [True, False])
def test_off_its_way_one_short_move_after_the_other_is_looked_from(monkeypatch, found):
    """2.45 m aisle, 2026-12-31: ten searches from the same spot had the same answer. From other spots there may be a way,
    at the least clearance the asker begins with; with none anywhere it stays, and does not go back to the way it left."""
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import MissionPlan, make_transport_planner_config

    start, _, job = _beside(0.20)
    job["args"] = (job["args"][0], make_transport_planner_config())
    job["short"]["from_any"] = True
    job["begins"] = pw.AISLE_LESS_M
    whole, ends, rooms = ba.plan_approach, [], set()

    def search(*a, **k):
        at = k["start_rear"]
        if at != start:
            if at not in ends:
                ends.append(at)
            rooms.add(round(k.get("permit_clearance_m", 0.0), 3))
            if found and len(ends) == 3:
                return whole(*a, **k)
        return ba.BApproach(MissionPlan(False, "approach:no_path"), 0.3, (), None, 1.0)
    monkeypatch.setattr(ba, "plan_approach", search)
    got = pw._run("plan_approach", job)
    assert {0.0, 0.06, 0.04} <= rooms
    if found:
        assert got["result"].success and len(ends) == 3 and got["short_move"]
        assert np.asarray(got["result"].approach.poses)[0] == pytest.approx([start.x_m, start.y_m, start.yaw_rad])
    else:
        assert not got["result"].success and "short_move" not in got and len(ends) >= 6


def test_the_short_moves_a_search_had_no_time_for_are_looked_from_by_the_next(monkeypatch):
    """Codex 2026-12-31: a long search from the first of them took all the time, in every request."""
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import MissionPlan, make_transport_planner_config

    start, _, job = _beside(0.20)
    job["args"] = (job["args"][0], make_transport_planner_config())
    job["short"].update(from_any=True, looked=[])
    clock, ends = [0.0], []
    monkeypatch.setattr(pw.time, "monotonic", lambda: clock[0])

    def search(*a, **k):
        if k["start_rear"] != start:
            ends.append(k["start_rear"])
            clock[0] = max(clock[0], k["deadline"])  # each takes all it is given
        return ba.BApproach(MissionPlan(False, "approach:timeout"), 0.3, (), None, 1.0)
    monkeypatch.setattr(ba, "plan_approach", search)
    seen, first = [], set()
    for _ in range(12):
        clock[0] = 0.0
        job["short"]["until"], job["kwargs"]["deadline"], ends[:] = 20.0, 5.0, []
        got = pw._run("plan_approach", job)
        assert not got["result"].success
        assert len(set(ends)) >= (1 if seen else 3)  # none takes the others' time
        seen += ends
        first.add(ends[0])  # the one with the most time
        job["short"]["looked"] = got["short_looked"]
    assert first == set(seen) and len(first) >= 8, (len(first), len(set(seen)))  # each comes first in its turn


def test_asked_again_from_a_spot_the_least_clearance_comes_first(monkeypatch):
    """HIL 2.35 m aisle, 2026-12-31: at 10 and 6 cm there is no way, which takes all the time to know; at 4 cm there is."""
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import MissionPlan, make_transport_planner_config

    start, _, job = _beside(0.20)
    job = {k: v for k, v in job.items() if k not in ("short", "same_as")}
    job.update(args=(job["args"][0], make_transport_planner_config()), begins=pw.AISLE_LESS_M)
    clock, whole = [0.0], ba.plan_approach
    monkeypatch.setattr(pw.time, "monotonic", lambda: clock[0])

    def search(*a, **k):
        if round(k.get("permit_clearance_m", 0.0), 3) == 0.04:
            return whole(*a, **{**k, "deadline": None})
        clock[0] += 13.0
        return ba.BApproach(MissionPlan(False, "approach:timeout" if clock[0] > 25.0 else "approach:ladder_stopped"), 0.3, (), None, 1.0)
    monkeypatch.setattr(ba, "plan_approach", search)
    for first in (False, True):
        clock[0], job["kwargs"]["deadline"] = 0.0, 25.0
        assert pw._run("plan_approach", {**job, "least_first": first})["result"].success is first


def test_the_least_ones_way_being_the_held_one_the_wider_are_searched_too(monkeypatch):
    """Codex 2026-12-31: the held way again, every time, and the way round at a wider clearance never looked for."""
    from forklift_core.planning import plan_worker as pw

    _, _, job = _beside(0.20)
    job = {k: v for k, v in job.items() if k != "short"}
    job.update(begins=pw.AISLE_LESS_M, least_first=True)
    asked, whole = [], ba.plan_approach

    def search(*a, **k):
        asked.append(round(k.get("permit_clearance_m", 0.0), 3))
        return whole(*a, **k)
    monkeypatch.setattr(ba, "plan_approach", search)
    held = pw._run("plan_approach", {**job, "same_as": None})["result"].approach
    assert asked == [0.04]
    asked.clear()
    pw._run("plan_approach", {**job, "same_as": {"poses": held.poses, "remaining_m": float(held.length_m)}})
    assert asked[0] == 0.04 and len(asked) > 1


def test_a_short_move_keeps_off_the_neighbour_as_seen_not_as_the_map_has_it():
    """Codex: both have one name, and the later one replaced the earlier in the check."""
    from types import SimpleNamespace

    from forklift_core.planning import other_pallets as op
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import MissionPlan, make_transport_planner_config

    start, _, job = _beside(0.03)
    fp = G.unloaded_footprint
    parts = ((fp.front_m, fp.rear_m, fp.half_width_m, 0.0),)
    seen = op.OtherPallet("P2", start.x_m + fp.front_m + 0.05 + 0.15, start.y_m, 0.0, 0.3, 1.2)  # right before it
    behind = op.OtherPallet("P3", start.x_m - fp.rear_m - 0.05 - 0.15, start.y_m, 0.0, 0.3, 1.2)
    far = dataclasses.replace(seen, x_m=6.0, y_m=3.0)
    more = SimpleNamespace(on=lambda leg: (far, behind), parts=parts)
    job["args"] = (dataclasses.replace(job["args"][0], others=more), make_transport_planner_config())
    job["kwargs"].update(others=(seen,), truck_parts=parts)
    none = ba.BApproach(MissionPlan(False, "approach:no_path"), 0.3, (), None, 1.0)
    got, move = pw._short_approach(ba, job, {k: v for k, v in job["kwargs"].items() if k not in ("permit_clearance_m", "turns_s")}, 0.06, none)
    assert got is none and move is None


# --- docs/plans/2026-12-28-steered-step.md: the step steered, or straight where that is not clear -----------------------
def _bent(gap=0.95, d=0.25, area=None, need_m=0.0, props=(), stop=(0.02, 0.5), **kw):
    from dataclasses import replace

    start = _start_at(gap, ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP,
                                         straight_m=G.alignment_straight_m))
    bend = {"bend": [0.3, -0.2], "area": area or [start.x_m, start.y_m, 6.0, 6.0, 0.0], "stop": list(stop), "need_m": need_m}
    got = ba.plan_approach(replace(_scenario(start), props=props), geometry=G, target_pickup=PAL, start_rear=start,
                           c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, relook_m=d, relook_bend=bend, **kw)
    return start, got.plan


def test_a_steered_step_ends_as_far_on_and_a_little_to_the_side():
    start, plan = _bent()
    assert plan.success, plan.status
    end = np.asarray(plan.approach.poses)[-1]
    assert end[0] == pytest.approx(start.x_m + 0.25, abs=2e-3) and end[1] > start.y_m + 1e-3
    assert np.any(plan.approach.curvatures_inv_m) and plan.approach.curvatures_inv_m[-1] == 0.0


@pytest.mark.parametrize("over_m, steered", [(0.004, True), (0.012, True), (0.04, False)])
def test_a_step_whose_bent_way_ends_a_little_too_near_is_steered_and_a_little_shorter(over_m, steered):
    """Mock rounds, 2026-12-29: the step is as long as a stop on it lets the truck go straight; bent, 13 of 60 were 5-10 mm too
    long, were driven straight, and most of those did not come in line (45 s each)."""
    from forklift_core.planning import step_bend

    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=G.alignment_straight_m)
    fp, stop, pallet = geo.unloaded_footprint, (0.15, 0.82), ba.Rectangle(PAL.x_m, PAL.y_m, geo.pallet_depth_m, geo.pallet_width_m, 0.0)

    def reach(gap):  # how far the bent way goes from there before a stop on it would reach the pallet
        start = _start_at(gap, geo)
        return next(d for d in np.arange(0.40, 0.15, -0.001) if ba.stop_shape_clear(
            step_bend.way((start.x_m, start.y_m, start.yaw_rad), (0.3, -0.2), d)[0], fp, pallet, *stop))
    d = float(reach(0.85)) + over_m
    start, plan = _bent(gap=0.85, d=d, stop=stop)
    assert plan.success, plan.status
    assert bool(np.any(plan.approach.curvatures_inv_m)) is steered
    if steered:
        assert d - 0.02 - 1e-9 <= plan.approach.length_m < d
        assert ba.stop_shape_clear(np.asarray(plan.approach.poses), fp, pallet, *stop)


def test_a_steered_step_not_clear_is_driven_straight_and_one_neither_way_is_refused():
    from types import SimpleNamespace

    start, _ = _bent()
    small = [start.x_m, start.y_m, 0.5, 0.5, 0.0]  # an area the truck does not fit in: the bent way's alone to ask
    for kw in ({"area": small}, {"need_m": 5.0}):
        _, plan = _bent(**kw)
        assert plan.success and not np.any(plan.approach.curvatures_inv_m), kw
    fp = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP,
                       straight_m=G.alignment_straight_m).unloaded_footprint

    def thing(x, y):
        return (SimpleNamespace(rectangle=ba.Rectangle(start.x_m + x, start.y_m + y, 0.10, 0.10, 0.0),
                                asset=SimpleNamespace(uri="box", height_m=1.5)),)
    # beside the tail: the straight leaves it behind, the bent way's tail swings toward it
    _, plan = _bent(props=thing(-fp.rear_m, fp.half_width_m + 0.05 + 0.02))
    assert plan.success and not np.any(plan.approach.curvatures_inv_m)
    _, plan = _bent(props=thing(fp.front_m + 0.15, 0.0))
    assert not plan.success


def _insertion(gap_m):
    """The first plan of a mission that goes in from the look, a wall along the truck and the pallet."""
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    g = dataclasses.replace(G, pallet_width_m=0.455)  # the bundled pallet, narrower than the truck
    start = Pose2D(PAL.x_m - 2.2, PAL.y_m, PAL.yaw_rad)
    wall = Rectangle(PAL.x_m - 1.5, PAL.y_m + G.unloaded_footprint.half_width_m + gap_m + 0.10, 4.0, 0.20, 0.0)
    sc = TransportScenario(seed=0, start_rear=start, pickup=PAL, destination=PalletSite(0.5, 3.0, math.pi), props=(),
                           bounds=Bounds(-4.0, 7.0, -4.0, 4.0))
    job = {"args": (sc, make_transport_planner_config()), "begins": True,
           "kwargs": dict(geometry=g, target_pickup=Pose2D(PAL.x_m, PAL.y_m, PAL.yaw_rad), start_rear=start, trace=[],
                          occupancy=rasterize([wall], sc.bounds, 0.02), search_later_legs=False, permit_clearance_m=0.06)}
    return wall, job


@pytest.mark.parametrize("gap_m, way", [(0.12, True), (0.055, True), (0.04, True), (-0.03, False)])
def test_the_insertion_begins_beside_a_wall_as_near_too(gap_m, way):
    """Scenario round 2, 2026-12-29: the wall went on along the pallet, and the mission that goes in from the look was refused where
    the one that came there had begun."""
    from forklift_core.planning import plan_worker as pw

    wall, job = _insertion(gap_m)
    got, before = pw._run("plan_transport", job), pw._run("plan_transport", {**job, "begins": False})
    assert before["result"].success is (gap_m >= 0.06) and got["result"].success is way
    if not way:
        assert got["result"].status == before["result"].status
        assert [row["status"] for row in got["trace"] if row.get("begins")] == ["invalid_start", "invalid_start"]  # that was tried
        return
    poses = np.concatenate((got["result"].approach.poses, got["result"].insert.poses))
    assert min(ba.fork_clearance(p, G.unloaded_footprint, wall) for p in poses) >= 0.01 - 1e-6


@pytest.mark.parametrize("ahead_m, way", [(0.07, True), (0.03, False)])
def test_what_lies_before_the_insertions_end_keeps_its_room(ahead_m, way):
    """Codex: the insertion too was stood short of its end by the permission with 1 cm before it."""
    from forklift_core.planning import plan_worker as pw

    _, job = _insertion(0.04)
    x, y, _ = np.asarray(pw._run("plan_transport", job)["result"].insert.poses)[-1]
    occ = job["kwargs"]["occupancy"]
    grid = np.array(occ.occupied)
    i = math.ceil((x + G.unloaded_footprint.front_m + ahead_m - occ.origin_x_m) / occ.resolution_m - 1e-9)
    grid[i, int((y - occ.origin_y_m) / occ.resolution_m)] = True
    got = pw._run("plan_transport", {**job, "kwargs": {**job["kwargs"], "occupancy": dataclasses.replace(occ, occupied=grid)}})
    # (the way out judges it by the load, which reaches farther than the forks)
    assert [row["status"] for row in got["trace"] if row["stage"] == "insert_permit"] == ["success" if way else "straight_collision"]


def test_an_insertion_whose_last_try_ran_out_of_time_is_asked_again(monkeypatch):
    """Codex: told as no way, the mission ended where a longer search would have gone on."""
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.pallet_mission import MissionPlan

    said = [MissionPlan(False, "approach:invalid_start"), MissionPlan(False, "approach:no_path", out_of_time=True)]
    monkeypatch.setattr(pw, "_mission", lambda pm, payload: {"result": said.pop(0), "trace": []})
    got = pw._run("plan_transport", _insertion(0.04)[1])["result"]
    assert got.status == "approach:invalid_start" and got.out_of_time and not said


# --- an aisle no wider than the last straight ------------------------------------------------------------------------------
def _across(width_m, **kw):
    """The truck along an aisle ``width_m`` wide, the bundled pallet in its side; the stop as the operating mode asks (0.957 m)."""
    geo = SyntheticMissionGeometry(unloaded_footprint=Footprint(1.29, 0.17, 0.36), pallet_depth_m=0.295, pallet_width_m=0.4225,
                                   axle_to_fork_tip_m=1.29, carriage_limit_m=0.346)
    pal = PalletSite(2.6, 1.3725, math.pi / 2)
    face = pal.y_m - 0.1475
    start = Pose2D(0.0, face - width_m / 2, 0.0)
    world = TransportScenario(seed=0, start_rear=start, pickup=pal, destination=PalletSite(5.0, face - 1.0, 0.0), props=(),
                              bounds=Bounds(-1.0, 6.2, face - width_m, face + 0.6))
    trace = []
    return ba.plan_approach(world, geometry=geo, target_pickup=pal, start_rear=start, c_stop_distance_m=0.957,
                            lens_to_fork_tip_m=0.374, trace=trace, **kw), trace


@pytest.mark.parametrize("width_m, straight", [(2.40, 0.15), (2.25, 0.05)])
def test_an_aisle_too_narrow_for_the_last_straight_takes_a_shorter_one(width_m, straight):
    """2026-12-29: where the usual straight begins, the truck's tail had the aisle's other side within the clearance:
    ``approach:invalid_goal`` every 31 s for 23 min, 2.45 m wide, where the stop itself and a way there were free."""
    got, _ = _across(width_m)
    assert got.plan.success, got.plan.status
    assert got.straight_m == straight
    end = got.plan.approach.poses[-1]
    assert abs(end[0] - 2.6) < 1e-6 and abs(end[2] - math.pi / 2) < 1e-6  # the stop is where it was
    assert end[1] == pytest.approx(1.3725 - 0.1475 - 0.957 + 0.374 - 1.29, abs=1e-6)


def test_the_shortest_straight_is_asked_where_the_one_before_it_has_no_way(monkeypatch):
    """Codex 2026-12-29: ``no_path`` to where one straight begins says nothing of the next; and they leave half the time."""
    whole, asked, left = ba._search, [], []

    def search(start, goal, *a, deadline=None, **kw):
        asked.append(goal), left.append(deadline)
        if len(asked) == 2:
            return dataclasses.replace(whole(start, goal, *a, deadline=deadline, **kw), success=False, status="no_path")
        return whole(start, goal, *a, deadline=deadline, **kw)

    monkeypatch.setattr(ba, "_search", search)
    until = time.monotonic() + 60.0
    got, trace = _across(2.40, deadline=until)
    assert got.plan.success and got.straight_m == 0.05 and len(asked) == 3
    assert left[0] == until and until - 31.0 < left[1] < until - 29.0 and until - 31.0 < left[2] < until - 25.0


@pytest.mark.parametrize("ends", [("no_path", "timeout"), ("timeout", "no_path"), ("timeout", "timeout")])
def test_a_shorter_straight_whose_time_ended_is_told_beside_the_answer(monkeypatch, ends):
    """Codex 2026-12-29: told as the answer it kept the asker from its nearer try, not told nobody asked again, longer."""
    whole, n = ba._search, []

    def search(*a, **kw):
        n.append(1)
        got = whole(*a, **kw)
        return got if len(n) == 1 else dataclasses.replace(got, success=False, status=ends[len(n) - 2])

    monkeypatch.setattr(ba, "_search", search)
    got, _ = _across(2.40)
    assert len(n) == 3 and got.short_late and got.plan.status == ("approach:no_path" if "no_path" in ends else "approach:invalid_goal")


def test_with_no_room_for_the_stop_itself_the_answer_is_as_it_was():
    got, trace = _across(2.10)
    assert got.plan.status == "approach:invalid_goal" and got.straight_m == ba.B_MIN_STRAIGHT_M
    assert [t["status"] for t in trace] == ["invalid_goal"] * 3


def test_where_the_usual_straight_has_a_place_it_is_searched_alone():
    got, trace = _across(2.60)
    assert got.plan.success and got.straight_m == ba.B_MIN_STRAIGHT_M
    assert [t["stage"] for t in trace] == ["approach_search", "approach_straight"]


def _across_with_another(x_m, y_m, width_m):
    from forklift_core.planning.other_pallets import OtherPallet

    return _across(width_m, others=(OtherPallet("P2", x_m, y_m, 0.0, 0.295, 0.4225),), truck_parts=((1.29, 0.17, 0.36, 0.0),), back_off_m=1.2,
                   back_off_least=None)


def test_a_way_round_another_pallet_asks_the_usual_straight_first_too():
    """Codex 2026-12-29: what the first way had taken stayed for the ways after it."""
    got, trace = _across_with_another(1.6, 0.59, 2.25)
    assert got.plan.success and got.straight_m == 0.05 and got.other_gaps["P2"] > 0.0, (got.plan.status, trace)


def test_the_geometry_goes_with_the_straight_taken():
    got, _ = _across(2.10)
    assert got.geometry.alignment_straight_m == ba.B_MIN_STRAIGHT_M and got.straight_m == ba.B_MIN_STRAIGHT_M
    took, _ = _across(2.40)
    assert took.geometry.alignment_straight_m == took.straight_m == 0.15


def _chair(x, y, half=0.15, res=0.05):
    from forklift_core.planning.grid_collision import OccupancyGrid

    cells = np.zeros((160, 120), dtype=bool)
    i, j = (np.arange(n) * res + o + res / 2 for n, o in ((160, -1.0), (120, -3.0)))
    cells[np.ix_(np.abs(i - x) < half, np.abs(j - y) < half)] = True
    return OccupancyGrid(-1.0, -3.0, res, cells)


def test_what_stands_where_the_last_straight_begins_is_told_and_asked_of_a_newer_map():
    """docs/plans/2026-12-29-goes-on-when-cleared.md"""
    ends = site_poses(PAL, _plan(3.0).geometry)
    chair = _chair(ends["prealign"].x_m + 0.4, 0.1)
    got = _plan(3.0, occupancy=chair)
    assert got.plan.status == "approach:invalid_goal"
    shut = got.shut
    # on the chair, in the part of it that stands in the shortest straight's way (the last one tried)
    assert shut["back_m"] == pytest.approx(ba.BACK_OFF_STRAIGHTS_M[-1])
    assert shut["at"] == pytest.approx((ends["prealign"].x_m + 0.4, 0.1), abs=0.15)
    assert ba.shut_by(chair, shut) == pytest.approx(shut["at"])
    assert ba.shut_by(_chair(ends["prealign"].x_m + 0.4, 2.0), shut) is None  # carried aside
    assert ba.shut_by(None, shut) is None


def test_a_way_there_is_or_one_that_is_missing_elsewhere_names_no_place():
    assert _plan(3.0).shut is None
    assert _plan(3.0, occupancy=_chair(PAL.x_m, 2.5)).shut is None


def test_the_worker_tells_it_before_the_long_searches_only_where_asked_to(monkeypatch):
    from forklift_core.planning import plan_worker

    asked = []
    plain = ba.plan_approach
    monkeypatch.setattr(ba, "plan_approach", lambda *a, **k: asked.append(1) or plain(*a, **k))
    geo = ba.b_geometry(G, c_stop_distance_m=C_STOP, lens_to_fork_tip_m=LENS_TO_TIP, straight_m=G.alignment_straight_m)
    start = _start_at(3.0, geo)
    chair = _chair(site_poses(PAL, geo)["prealign"].x_m + 0.4, 0.1)
    job = {"args": (_scenario(start),), "kwargs": {"geometry": G, "target_pickup": PAL, "start_rear": start, "c_stop_distance_m": C_STOP,
                                                   "lens_to_fork_tip_m": LENS_TO_TIP, "occupancy": chair}}
    got = plan_worker._run("plan_approach", {**job, "tells": True})  # noqa: SLF001
    assert got["more"] and got["b"]["shut"]["at"] and not got["result"].success and len(asked) == 1
    got = plan_worker._run("plan_approach", job)  # noqa: SLF001
    assert "more" not in got and got["b"]["shut"]["at"] and not got["result"].success
    free = {**job, "kwargs": {**job["kwargs"], "occupancy": None}, "tells": True}
    got = plan_worker._run("plan_approach", free)  # noqa: SLF001
    assert got["result"].success and "more" not in got and "shut" not in got["b"]


@pytest.mark.parametrize("yaw_deg", [0.0, 35.0])
def test_a_cell_beside_the_straight_shuts_it_just_where_the_planner_has_it_hit(yaw_deg):
    from forklift_core.planning.grid_collision import GridFootprintChecker, OccupancyGrid

    yaw, fp = math.radians(yaw_deg), G.unloaded_footprint
    shut = {"end": [3.0, 3.0, yaw], "back_m": 0.8, "truck": [fp.front_m, fp.rear_m, fp.half_width_m], "clearance_m": 0.10}
    hit = 0
    for i in range(0, 120, 4):
        for j in range(0, 120, 5):
            cells = np.zeros((120, 120), dtype=bool)
            cells[i, j] = True
            grid = OccupancyGrid(0.0, 0.0, 0.05, cells)
            check = GridFootprintChecker(grid, fp, Bounds(-9.0, 15.0, -9.0, 15.0))
            free = all(check.free((3.0 - b * math.cos(yaw), 3.0 - b * math.sin(yaw), yaw), 0.10) for b in np.linspace(0.0, 0.8, 41))
            assert (ba.shut_by(grid, shut) is None) == free, (i, j)
            hit += not free
    assert hit > 20


def test_of_two_things_one_is_pointed_at_and_not_the_room_between():
    one, two = _chair(2.0, 0.3, 0.06), _chair(2.0, -0.3, 0.06)
    both = dataclasses.replace(one, occupied=one.occupied | two.occupied)
    fp = G.unloaded_footprint
    x, y = ba.shut_by(both, {"end": [1.5, 0.0, 0.0], "back_m": 0.8, "truck": [fp.front_m, fp.rear_m, fp.half_width_m], "clearance_m": 0.1})
    assert both.occupied[int((x + 1.0) / 0.05), int((y + 3.0) / 0.05)]
