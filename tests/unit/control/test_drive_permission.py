"""Drive permission from the obstacle grid (priority-5 plan D4); synthetic grids only.

The Codex L0 review counterexamples are kept as tests: an obstacle cell just
outside the body, a steering-held stop that leaves a curving path, FREE
evidence older than its limit, and a short path end.
"""

import math

import numpy as np

from forklift_core.control.drive_permission import (
    DrivePermission,
    PermissionConfig,
    StoppingModel,
    arc_poses,
)
from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, UNKNOWN, GridSnapshot
from forklift_core.planning.geometry import Footprint

FOOT = Footprint(1.29, 0.17, 0.36)
BODY = Footprint(0.75, 0.17, 0.36)
STOP = StoppingModel(latency_s=0.3, decel_mps2=1.0, margin_m=0.05)
CONFIG = PermissionConfig(STOP, envelope_offset_m=0.05, evidence_max_age_s=0.2)
STRAIGHT = np.column_stack((np.linspace(0, 6, 121), np.zeros(121), np.zeros(121)))


def snapshot(fill=FREE, stamp=0.0, free_at=0.0):
    state = np.full((200, 120), fill, dtype=np.uint8)  # x -1..9, y -3..3
    free_stamp = np.where(state == FREE, free_at, np.nan)
    return GridSnapshot(state, free_stamp, stamp, (0.0, 0.0, 0.0), 0, 1, {"low": stamp}, -1.0, -3.0, 0.05)


def set_cell(snap, x, y, value):
    i, j = int(math.floor((x + 1.0) / 0.05)), int(math.floor((y + 3.0) / 0.05))
    snap.state[i, j] = value
    snap.free_stamp[i, j] = np.nan if value != FREE else 0.0


def allowed(perm, t, pose=(0.0, 0.0, 0.0), curvature=0.0, direction=1, cap=0.6, sensors=None):
    return perm.allowed_speed(
        t, sensors if sensors is not None else {"low": t}, current_pose=pose, curvature_inv_m=curvature,
        direction=direction, footprint=FOOT, own_footprint=BODY, speed_cap_mps=cap,
    )


def test_the_stopping_model_inverts():
    for v in (0.0, 0.1, 0.3, 0.6):
        assert math.isclose(STOP.speed_for(STOP.distance_m(v)), v, abs_tol=1e-12)
    assert STOP.speed_for(0.01) == 0.0


def test_arcs_follow_the_curvature_in_both_directions():
    poses, s = arc_poses((0.0, 0.0, 0.0), 0.5, 1, math.pi, 0.05)  # a quarter turn of radius 2
    assert math.isclose(poses[-1, 0], 2.0, abs_tol=1e-9) and math.isclose(poses[-1, 1], 2.0, abs_tol=1e-9)
    back, _ = arc_poses((0.0, 0.0, 0.0), 0.0, -1, 1.0, 0.05)
    assert math.isclose(back[-1, 0], -1.0)


def test_a_free_corridor_allows_the_cap():
    perm = DrivePermission(CONFIG)
    perm.update(snapshot(), STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    speed, _ = allowed(perm, 0.05)
    assert speed >= 0.6


def test_an_obstacle_cell_just_outside_the_body_is_not_exempt():
    # Codex: body front 0.75, cell [0.775, 0.825] ahead was ignored with an envelope-grown exclusion.
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    set_cell(snap, 0.80, 0.0, OCCUPIED)
    check = perm.update(snap, STRAIGHT, BODY, BODY, current_pose=(0, 0, 0))
    assert check.blocked == "occupied" and check.verified_m < 0.1
    speed, why = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=1,
                                    footprint=BODY, own_footprint=BODY, speed_cap_mps=0.6)
    assert speed == 0.0 and why == "occupied"


def test_a_steering_held_stop_is_checked_not_the_curving_plan():
    # Codex: the plan turns left, the wheels are straight; an obstacle on the straight line.
    left_turn, _ = arc_poses((0.0, 0.0, 0.0), 0.8, 1, 1.5, 0.02)
    snap = snapshot()
    set_cell(snap, 1.50, -0.35, OCCUPIED)
    perm = DrivePermission(CONFIG)
    check = perm.update(snap, left_turn, FOOT, BODY, current_pose=(0, 0, 0))
    assert check.blocked is None  # the plan itself is clear
    speed, why = allowed(perm, 0.05, curvature=0.0)
    assert why == "occupied" and speed <= STOP.speed_for(0.25)


def test_free_evidence_expires_cell_by_cell():
    perm = DrivePermission(CONFIG)
    snap = snapshot(stamp=0.15, free_at=0.0)  # the FREE cells came from a scan at t = 0
    perm.update(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    assert allowed(perm, 0.19)[0] > 0
    assert allowed(perm, 0.22) == (0.0, "evidence_stale")


def test_a_silent_sensor_stops_the_truck():
    perm = DrivePermission(CONFIG)
    perm.update(snapshot(stamp=1.0, free_at=1.0), STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    assert allowed(perm, 1.05, sensors={"low": 1.0, "rear": 0.7}) == (0.0, "sensor_silent:rear")


def test_a_short_path_end_still_limits_the_speed():
    # Codex: verified to an end 0.01 m away used to give an unlimited speed.
    perm = DrivePermission(CONFIG)
    short = np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]])
    check = perm.update(snapshot(), short, FOOT, BODY, current_pose=(0, 0, 0))
    assert check.reached_end
    speed, _ = allowed(perm, 0.05)
    assert speed <= max(STOP.speed_for(0.01 + STOP.margin_m), CONFIG.end_creep_mps) + 1e-12


def path_end(perm, t, slack, cap=0.05):
    return perm.allowed_speed(t, {"low": t}, current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1,
                              footprint=FOOT, own_footprint=BODY, speed_cap_mps=cap, path_end_slack_m=slack)


def test_an_end_slack_moves_only_a_clear_ends_target():
    """U3e-1b (docs/plans/2026-11-27-real-path-end-hold.md 3): a path verified to its end, unblocked, lets a stop end
    ``path_end_slack_m`` past it; 0 is as before."""
    perm = DrivePermission(CONFIG)
    perm.update(snapshot(), np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0))
    target, _ = path_end(perm, 0.05, 0.0)
    slack, why = path_end(perm, 0.05, 0.008, cap=0.6)
    assert target <= max(STOP.speed_for(0.01 + STOP.margin_m), CONFIG.end_creep_mps) + 1e-12  # as before
    assert math.isclose(slack, STOP.speed_for(0.018 + STOP.margin_m)) and why == "ok"
    assert allowed(perm, 0.05, cap=0.05) == path_end(perm, 0.05, 0.0)  # the default is no slack
    perm.advance(0.015)  # 5 mm past the end: no creep for the command, a stop within the slack for the motion
    assert path_end(perm, 0.05, 0.0)[0] == 0.0
    assert math.isclose(path_end(perm, 0.05, 0.008, cap=0.6)[0], STOP.speed_for(0.003 + STOP.margin_m))
    perm.advance(0.0025)  # 7.5 mm past: 0.5 mm of slack left -- no end creep floor (Codex U3e-1b round 4 P1)
    left = path_end(perm, 0.05, 0.008, cap=0.6)[0]
    assert math.isclose(left, STOP.speed_for(0.0005 + STOP.margin_m)) and left < CONFIG.end_creep_mps
    assert STOP.distance_m(left) - STOP.margin_m <= 0.0005 + 1e-12


def test_the_nearer_of_path_left_and_the_callers_distance_counts():
    """U3e-1b (Codex round 5 P2): the caller's own distance to the end, when nearer than this check's path_left."""
    perm = DrivePermission(CONFIG)
    perm.update(snapshot(), np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0))
    near = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1,
                              footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.6, path_end_slack_m=0.008,
                              path_end_ahead_m=0.004)[0]
    far = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1,
                             footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.6, path_end_slack_m=0.008,
                             path_end_ahead_m=0.02)[0]
    assert math.isclose(near, STOP.speed_for(0.012 + STOP.margin_m))
    assert math.isclose(far, STOP.speed_for(0.018 + STOP.margin_m))  # path_left 0.01 is the nearer


def test_an_end_slack_leaves_a_blocked_or_unfinished_path_as_it_is():
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    set_cell(snap, 1.40, 0.0, OCCUPIED)  # in the path's sweep: blocked short of its end
    perm.update(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    assert perm.path_check.blocked == "occupied"
    assert path_end(perm, 0.05, 0.008) == path_end(perm, 0.05, 0.0)
    perm.update(snapshot(), STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))  # 6 m: the walk ends before the path
    assert not perm.path_check.reached_end
    assert path_end(perm, 0.05, 0.008, cap=0.6) == path_end(perm, 0.05, 0.0, cap=0.6)


def test_unknown_ahead_blocks_but_the_cells_under_the_body_do_not():
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    for x in np.arange(-0.15, 0.6, 0.05):
        for y in np.arange(-0.34, 0.35, 0.05):
            set_cell(snap, x, y, UNKNOWN)
    assert perm.update(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0)).blocked is None
    set_cell(snap, 2.5, 0.3, UNKNOWN)
    check = perm.update(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    assert check.blocked == "unknown" and check.verified_m < 1.3


def test_a_cell_the_body_only_partly_covers_is_still_checked():
    # Codex L0b: body end x = 0.763, obstacle at x = 0.780 in the cell [0.75, 0.80].
    body = Footprint(0.763, 0.17, 0.36)
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    set_cell(snap, 0.78, 0.0, OCCUPIED)
    perm.update(snap, STRAIGHT, body, body, current_pose=(0, 0, 0))
    speed, why = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=1,
                                    footprint=body, own_footprint=body, speed_cap_mps=0.6)
    assert speed == 0.0 and why == "occupied"


def test_the_sweep_between_samples_is_covered():
    # Codex L0b: kappa 0.6 from the origin grazes [1.30, 1.35] x [-0.40, -0.35] at s = 8.3 mm.
    snap = snapshot()
    set_cell(snap, 1.32, -0.37, OCCUPIED)
    perm = DrivePermission(CONFIG)
    perm.update(snap, STRAIGHT[:2] * [0, 0, 0] + STRAIGHT[:2], FOOT, BODY, current_pose=(0, 0, 0))
    speed, why = allowed(perm, 0.05, curvature=0.6)
    assert why == "occupied" and speed < 0.6


def test_the_occupancy_grid_keeps_its_own_copy():
    from forklift_core.planning.grid_collision import GridFootprintChecker, OccupancyGrid
    from forklift_core.planning.geometry import Bounds

    raw = np.zeros((200, 200), dtype=bool)
    grid = OccupancyGrid(-5.0, -5.0, 0.05, raw)
    raw[100, 100] = True  # the caller edits its array afterwards
    checker = GridFootprintChecker(grid, FOOT, Bounds(-5, 5, -5, 5))
    assert checker.free((-0.5, 0.0, 0.0)) and not grid.occupied.flags.writeable


def test_an_unknown_cell_beside_the_body_blocks_a_turning_stop():
    # Codex checkpoint: half width 0.36, kappa 0.6, 0.3 m/s; the side cell
    # [0.45, 0.50] x [0.35, 0.40] is entered after 7.5 cm of the stop.
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    set_cell(snap, 0.475, 0.375, UNKNOWN)
    perm.update(snap, STRAIGHT, BODY, BODY, current_pose=(0, 0, 0))
    speed, why = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.6, direction=1,
                                    footprint=BODY, own_footprint=BODY, speed_cap_mps=0.3)
    assert why == "unknown" and speed < 0.3


# Body + fork blades (D4: the gap between the blades is not the truck). Blades
# as the provisional model: x 0.870..1.290 from the rear axle, y +-0.1445,
# half width 0.0275.
BLADE = Footprint(0.21, 0.21, 0.0275)
SHAPE = [(BODY, 0.0, 0.0), (BLADE, 0.1445, 1.08), (BLADE, -0.1445, 1.08)]


def test_reversing_away_from_an_unseen_fork_gap_is_allowed():
    snap = snapshot()
    set_cell(snap, 0.95, 0.0, UNKNOWN)  # between the blades, ahead of the body face (0.75)
    perm = DrivePermission(CONFIG)
    back = np.column_stack((np.linspace(0, -0.6, 13), np.zeros(13), np.zeros(13)))  # grid starts at x -1
    assert perm.update(snap, back, SHAPE, BODY, current_pose=(0.0, 0.0, 0.0), direction=-1).blocked is None
    # The hull would have refused it.
    assert perm.update(snap, back, FOOT, BODY, current_pose=(0.0, 0.0, 0.0), direction=-1).blocked == "unknown"


def test_driving_forward_into_an_object_between_the_blades_is_refused():
    snap = snapshot()
    set_cell(snap, 0.82, 0.0, OCCUPIED)  # in the gap, within the body face's stop
    perm = DrivePermission(CONFIG)
    check = perm.update(snap, STRAIGHT, SHAPE, BODY, current_pose=(0.0, 0.0, 0.0), direction=1)
    assert check.blocked == "occupied" and check.verified_m < 0.1


def test_an_unseen_cell_under_a_blade_tip_blocks_forward():
    snap = snapshot()
    set_cell(snap, 1.31, 0.1445, UNKNOWN)
    perm = DrivePermission(CONFIG)
    check = perm.update(snap, STRAIGHT, SHAPE, BODY, current_pose=(0.0, 0.0, 0.0), direction=1)
    assert check.blocked == "unknown" and check.verified_m < 0.1


def test_shape_meets_uses_the_parts_not_their_hull():
    from forklift_core.control.drive_permission import shape_meets
    from forklift_core.planning.geometry import Rectangle

    in_gap = Rectangle(1.1, 0.0, 0.1, 0.1, 0.0)
    on_blade = Rectangle(1.1, 0.15, 0.04, 0.04, 0.0)
    assert not shape_meets(in_gap, SHAPE, (0.0, 0.0, 0.0))
    assert shape_meets(in_gap, FOOT, (0.0, 0.0, 0.0))
    assert shape_meets(on_blade, SHAPE, (0.0, 0.0, 0.0))



def test_a_cell_whose_corners_lie_in_the_union_but_not_in_one_part_is_not_wholly_own():
    # Codex checkpoint P1: the body + blades union is not convex.
    from forklift_core.control.drive_permission import DrivePermission

    snap = snapshot()
    # A cell straddling the body's front corner and the left blade's root: its
    # corners can lie in the union while its interior pokes out of both.
    whole, partial = DrivePermission._own_cells(snap, (0.0, 0.0, 0.0), SHAPE)
    for a, b in whole:
        x0, y0 = -1.0 + a * 0.05, -3.0 + b * 0.05
        assert any(
            (lon - fp.rear_m <= x0 and x0 + 0.05 <= lon + fp.front_m
             and abs(lat) - fp.half_width_m <= min(abs(y0), abs(y0 + 0.05))
             and max(abs(y0 - lat), abs(y0 + 0.05 - lat)) <= fp.half_width_m)
            for fp, lat, lon in SHAPE
        )


def test_shape_cells_union_matches_a_row_wise_unique():
    from forklift_core.control.drive_permission import footprint_cells, shape_cells
    from forklift_core.perception.obstacle_grid import GridSnapshot

    rng = np.random.default_rng(3)
    for _ in range(50):
        snap = _snap_for_shape_test(rng)
        pose = (float(rng.uniform(-1, 1)), float(rng.uniform(-1, 1)), float(rng.uniform(-3, 3)))
        shape = ((Footprint(0.6, 0.5, 0.36), 0.0, 0.0), (Footprint(0.21, 0.21, 0.0275), 0.145, 0.74),
                 (Footprint(0.21, 0.21, 0.0275), -0.145, 0.74))
        got, _ = shape_cells(snap, pose, shape, 0.01, direction=1)
        parts = [footprint_cells(snap, pose, fp, 0.01, direction=1, lateral_m=lat, longitudinal_m=lon)[0]
                 for fp, lat, lon in shape]
        assert np.array_equal(got, np.unique(np.concatenate(parts), axis=0))


def _snap_for_shape_test(rng):
    state = np.full((120, 120), FREE, dtype=np.int8)
    free_stamp = np.zeros((120, 120))
    return GridSnapshot(state, free_stamp, 0.0, (0.0, 0.0, 0.0), 0, 1, {"low": 0.0}, -3.0, -3.0, 0.05)


# Obstacle recovery v4 D1 (docs/plans/2026-10-04-lidar-obstacle-map.md): a candidate is checked
# before it is installed, without changing the permission the drive loop uses.
def test_check_path_is_update_without_changing_the_permission():
    perm = DrivePermission(CONFIG)
    first = snapshot()
    installed = perm.update(first, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    other = snapshot()
    set_cell(other, 2.0, 0.0, OCCUPIED)
    candidate = perm.check_path(other, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    assert candidate.blocked == "occupied" and candidate.verified_m < 1.0
    assert perm.snapshot is first and perm.path_check is installed
    fresh = DrivePermission(CONFIG)
    assert fresh.update(other, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0)) == candidate


def test_check_arc_is_the_stop_arc_allowed_speed_walks():
    snap = snapshot()
    set_cell(snap, 1.32, -0.37, OCCUPIED)
    perm = DrivePermission(CONFIG)
    perm.update(snap, STRAIGHT[:2], FOOT, BODY, current_pose=(0, 0, 0))
    allowed(perm, 0.05, curvature=0.6)
    arc = perm.check_arc(snap, (0, 0, 0), 0.6, 1, FOOT, BODY, 0.6)
    assert arc == perm.last_estop and arc.blocked == "occupied"
    assert perm.snapshot is snap


def test_an_extra_margin_ramps_from_zero_over_its_length():
    # Driving forward, a cell 0.03 m beyond the side and envelope beside the rear axle: an extra 0.05 m
    # at once blocks there (once this config's own envelope has ramped in); ramped from zero over 1 m it
    # does not (the body leaves it by s ~ 0.22 m, 11 mm of extra). The same cell beside the body near
    # the end of the metre blocks.
    beside = 0.36 + 0.05 + 0.03 + 0.025  # a point in the cell whose near edge is 0.03 m past side + envelope
    near = snapshot()
    set_cell(near, 0.02, beside, OCCUPIED)
    perm = DrivePermission(CONFIG)
    path = STRAIGHT[:21]  # 1 m
    kw = {"current_pose": (0, 0, 0), "direction": 1}
    assert perm.check_path(near, path, FOOT, BODY, **kw).blocked is None
    flat = perm.check_path(near, path, FOOT, BODY, extra_margin_m=0.05, **kw)
    assert flat.blocked == "occupied" and flat.verified_m < 0.2
    assert perm.check_path(near, path, FOOT, BODY, extra_margin_m=0.05, extra_ramp_m=1.0, **kw).blocked is None
    far = snapshot()
    set_cell(far, 2.2, beside, OCCUPIED)
    assert perm.check_path(far, path, FOOT, BODY, **kw).blocked is None
    late = perm.check_path(far, path, FOOT, BODY, extra_margin_m=0.05, extra_ramp_m=1.0, **kw)
    assert late.blocked == "occupied" and late.verified_m > 0.5


def test_an_unknown_passing_walk_finds_an_occupied_cell_behind_unknown_ones():
    # Cusp position stall (plan design v7): the default walk stops at the first unknown cell; the
    # unknown-passing walk goes on, noting it, so an occupied cell further along still blocks.
    snap = snapshot()
    for y in np.arange(-0.6, 0.65, 0.05):
        set_cell(snap, 2.0, y, UNKNOWN)  # a band across the path ahead of the body
    set_cell(snap, 3.0, 0.0, OCCUPIED)
    perm = DrivePermission(CONFIG)
    kw = {"current_pose": (0, 0, 0), "direction": 1}
    default = perm.check_path(snap, STRAIGHT, FOOT, BODY, **kw)
    assert default.blocked == "unknown" and default.first_unknown_m is None
    passing = perm.check_path(snap, STRAIGHT, FOOT, BODY, unknown_passes=True, **kw)
    assert passing.blocked == "occupied" and passing.first_unknown_m is not None
    assert passing.first_unknown_m <= default.verified_m + CONFIG.step_m
    clear = snapshot()
    for y in np.arange(-0.6, 0.65, 0.05):
        set_cell(clear, 2.0, y, UNKNOWN)
    open_ = perm.check_path(clear, STRAIGHT, FOOT, BODY, unknown_passes=True, **kw)
    assert open_.blocked is None and open_.first_unknown_m is not None


def test_an_unknown_passing_walk_checks_the_part_inside_the_grid_past_its_edge():
    # Codex cusp implementation review P1: a sample partly outside the grid still has its cells inside
    # checked -- an occupied cell next to the edge blocks.
    snap = snapshot()
    edge_path = np.column_stack((np.linspace(0, 6, 121), np.full(121, 2.7), np.zeros(121)))
    set_cell(snap, 3.0, 2.8, OCCUPIED)
    perm = DrivePermission(CONFIG)
    kw = {"current_pose": (0.0, 2.7, 0.0), "direction": 1}
    assert perm.check_path(snap, edge_path, FOOT, BODY, **kw).blocked == "edge"
    passing = perm.check_path(snap, edge_path, FOOT, BODY, unknown_passes=True, **kw)
    assert passing.blocked == "occupied" and passing.first_unknown_m == 0.0 and passing.verified_m == 0.0
    clear = snapshot()
    assert perm.check_path(clear, edge_path, FOOT, BODY, unknown_passes=True, **kw).blocked is None


def test_an_unknown_passing_walk_counts_the_free_evidence_behind_the_unknown():
    # Codex cusp implementation review P1: the FREE cells it walked past unknown ones to are relied on
    # (no occupied there), so their age counts; verified_m stops at the first unknown.
    snap = snapshot(free_at=10.0)
    for y in np.arange(-0.6, 0.65, 0.05):
        set_cell(snap, 2.0, y, UNKNOWN)
    i = int(math.floor((3.0 + 1.0) / 0.05))
    snap.free_stamp[i, :] = 9.7  # older FREE evidence past the band
    perm = DrivePermission(CONFIG)
    kw = {"current_pose": (0, 0, 0), "direction": 1}
    default = perm.check_path(snap, STRAIGHT, FOOT, BODY, **kw)
    passing = perm.check_path(snap, STRAIGHT, FOOT, BODY, unknown_passes=True, **kw)
    assert default.oldest_free_s == 10.0 and passing.oldest_free_s == 9.7
    assert passing.verified_m == default.verified_m


def test_one_check_can_walk_farther_than_the_configured_lookahead():
    """The return turnaround checks a whole reverse arc, longer than the 3 m walk
    (docs/plans/2026-10-12-return-forward-turnaround.md)."""
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    short = perm.check_path(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0))
    assert short.blocked is None and not short.reached_end
    assert short.verified_m <= CONFIG.lookahead_m + 1e-9
    whole = perm.check_path(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0), lookahead_m=6.05)
    assert whole.blocked is None and whole.reached_end
    set_cell(snap, 6.5, 0.0, OCCUPIED)  # ahead of the body only beyond the 3 m walk
    assert perm.check_path(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0)).blocked is None
    assert perm.check_path(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0), lookahead_m=6.05).blocked == "occupied"
    assert perm.snapshot is None  # a check leaves the permission as it is


def test_a_motion_against_the_paths_direction_is_held_to_its_arc_not_to_the_paths_end():
    """HIL full transport (2026-12-06, hold:direction_unsure for 30 s at a leg's end): the real truck's possible
    reverse motion while it creeps to a forward path's end was limited by that path's end (the end creep), a limit
    of the forward path the reverse motion never follows -- below its possible speed with reason ``ok``. With the path's
    direction known, a motion the other way is held to its own stop arc; the path's way keeps the end limit."""
    perm = DrivePermission(CONFIG)
    perm.update(snapshot(), np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0),
                direction=1)
    perm.path_direction = 1  # as the real layer installs it
    end_limit = max(STOP.speed_for(0.01 + STOP.margin_m), CONFIG.end_creep_mps)
    forward, _ = allowed(perm, 0.05, direction=1, cap=0.05)
    reverse, why = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=-1,
                                      footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.05,
                                      against_path_arc_only=True)
    assert forward <= end_limit + 1e-12
    assert reverse >= 0.05 and why == "ok"
    assert allowed(perm, 0.05, direction=-1, cap=0.05)[0] <= end_limit + 1e-12  # the asked direction: as before


def test_a_path_of_unknown_direction_limits_both_ways_as_before():
    """Without the path's direction (the default, every caller but the real layer -- the simulation's layer passes
    its direction to ``update`` and keeps its limits), as before: the end limit for both."""
    perm = DrivePermission(CONFIG)
    perm.update(snapshot(), np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0),
                direction=1)
    assert perm.path_direction == 0
    end_limit = max(STOP.speed_for(0.01 + STOP.margin_m), CONFIG.end_creep_mps)
    assert perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=-1,
                              footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.05,
                              against_path_arc_only=True)[0] <= end_limit + 1e-12
    assert allowed(perm, 0.05, direction=-1, cap=0.05)[0] <= end_limit + 1e-12


def test_a_reverse_arc_blocked_behind_still_stops_the_reverse_motion():
    """The arc keeps its own check: an occupied cell just behind the body stops the reverse motion."""
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    set_cell(snap, -0.20, 0.0, OCCUPIED)
    perm.update(snap, np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0), direction=1)
    perm.path_direction = 1
    speed, why = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=-1,
                                    footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.05, against_path_arc_only=True)
    assert speed < 0.05 and why == "occupied"


def test_stop_arc_only_answers_the_arc_alone_in_either_direction():
    """The possible-motion check's question whether the asked way's own arc covers its possible motion: the arc's
    answer whatever the path's end (forward, the path's own way) and an occupied arc still answers occupied."""
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    perm.update(snap, np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0), direction=1)
    kw = dict(current_pose=(0, 0, 0), curvature_inv_m=0.0, footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.05,
              stop_arc_only=True)
    assert perm.allowed_speed(0.05, {"low": 0.05}, direction=1, **kw) == (perm.allowed_speed(
        0.05, {"low": 0.05}, direction=1, **kw)[0], "ok")
    assert perm.allowed_speed(0.05, {"low": 0.05}, direction=1, **kw)[0] >= 0.05
    set_cell(snap, 1.40, 0.0, OCCUPIED)
    perm.update(snap, np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0), direction=1)
    speed, why = perm.allowed_speed(0.05, {"low": 0.05}, direction=1, **kw)
    assert why == "occupied" and speed < 0.05


def test_an_occupied_path_keeps_its_limit_on_the_motion_against_it():
    """Codex review round 3 P2: only a clear path end is not the other way's limit -- a path blocked (or unknown) ahead
    keeps its limit and its reason on the motion against it, as before."""
    perm = DrivePermission(CONFIG)
    snap = snapshot()
    set_cell(snap, 1.40, 0.0, OCCUPIED)
    check = perm.update(snap, STRAIGHT, FOOT, BODY, current_pose=(0, 0, 0), direction=1)
    assert check.blocked == "occupied"
    perm.path_direction = 1
    speed, why = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.3, direction=-1,
                                    footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.6, against_path_arc_only=True)
    plain = perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0, 0, 0), curvature_inv_m=0.3, direction=-1,
                               footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.6)
    assert (speed, why) == plain and why == "occupied"
