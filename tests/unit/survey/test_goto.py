"""Drive-to-spot plan D1-D4 (docs/plans/2026-12-22-drive-to-spot.md): the map as grid and reference, the goal snap,
arrival and the rear encoders' odometry."""

import dataclasses
import math
import time
import types
from pathlib import Path

import numpy as np
import pytest

from forklift_core.planning import spot_turn
from forklift_core.planning.geometry import Footprint, Pose2D
from forklift_core.planning.hybrid_astar import PlannerConfig, plan_hybrid_astar
from forklift_core.survey import goto

FP = Footprint(1.29, 0.17, 0.36)
PLANNER = PlannerConfig(curvature_limit_inv_m=0.3, clearance_m=0.10, max_expansions=20000, primitive_length_m=0.5,
                        obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp")
RES = 0.05


def room(w=9.0, h=6.0, wall_at=None, unknown_box=None):
    """A free room (-1.5 .. w-1.5, -h/2 .. h/2) with walls on its border, as a bundle grid with 0.5 m of unknown
    outside."""
    x0, y0 = -2.0, -h / 2 - 0.5
    nx, ny = int(round((w + 1.0) / RES)), int(round((h + 1.0) / RES))
    d = np.full((ny, nx), -1, np.int8)
    cx = x0 + (np.arange(nx) + 0.5) * RES
    cy = y0 + (np.arange(ny) + 0.5) * RES
    inside = (cx[None, :] > -1.5) & (cx[None, :] < w - 1.5) & (np.abs(cy[:, None]) < h / 2)
    d[inside] = 0
    border = (cx[None, :] > -1.6) & (cx[None, :] < w - 1.4) & (np.abs(cy[:, None]) < h / 2 + 0.1) & ~inside
    d[border] = 100
    if wall_at is not None:
        bx0, bx1, by0, by1 = wall_at
        d[(cx[None, :] >= bx0) & (cx[None, :] <= bx1) & (cy[:, None] >= by0) & (cy[:, None] <= by1)] = 100
    if unknown_box is not None:
        bx0, bx1, by0, by1 = unknown_box
        d[(cx[None, :] >= bx0) & (cx[None, :] <= bx1) & (cy[:, None] >= by0) & (cy[:, None] <= by1)] = -1
    return goto.DriveMap(d, (x0, y0, 0.0), RES, (-1.5, w - 1.5, -h / 2, h / 2), "m1")


def test_the_grid_blocks_walls_unknown_and_outside_the_zone():
    m = room(unknown_box=(2.0, 2.5, 0.0, 0.5))
    g = m.grid()
    i = lambda x, y: (int((x - g.origin_x_m) / RES), int((y - g.origin_y_m) / RES))  # noqa: E731
    assert not g.occupied[i(1.0, 0.0)]
    assert g.occupied[i(2.2, 0.2)]  # unknown
    assert g.occupied[i(-1.55, 0.0)]  # the wall
    small = goto.DriveMap(m.data, m.origin, RES, (0.0, 5.0, -1.0, 1.0))
    assert small.grid().occupied[i(-0.5, 0.0)]  # free on the map, outside the zone


def test_wall_points_are_the_occupied_cell_centres():
    m = room()
    pts = m.wall_points()
    assert len(pts) == int((np.asarray(m.data) >= 50).sum())
    assert pts[:, 0].min() > -1.65 and pts[:, 0].max() < 7.65


def test_a_free_click_is_taken_as_clicked():
    s = goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), (4.0, 0.0), 0.0)
    assert s.reason == "as_clicked" and s.pose == pytest.approx((4.0, 0.0, 0.0)) and s.plan.success
    assert not s.confirm


def test_a_click_on_the_wall_moves_to_the_nearest_standing_pose_and_keeps_the_dragged_heading():
    s = goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), (4.0, 2.95), 0.0)
    assert s.reason == "moved" and s.pose[2] == 0.0 and s.plan.success
    assert 0.2 < s.moved_m < 0.8 and s.pose[1] < 2.95


def test_a_plain_click_picks_a_heading_with_the_shortest_path():
    s = goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), (4.0, 0.0), None)
    assert s.pose is not None and abs(math.remainder(s.pose[2], 2 * math.pi)) < math.radians(1.0)


def test_a_far_move_asks_for_a_second_press():
    m = room(wall_at=(3.0, 5.0, -1.0, 1.0))
    s = goto.snap_goal(m, FP, PLANNER, (0.0, -2.0, 0.0), (4.0, 0.0), 0.0)
    assert s.pose is not None and s.moved_m > goto.SNAP_CONFIRM_M and s.confirm


def test_no_standing_pose_in_reach_says_no_spot():
    m = room(wall_at=(-1.5, 7.5, -3.0, 3.0))  # the whole room a wall
    s = goto.snap_goal(m, FP, PLANNER, (0.0, 0.0, 0.0), (4.0, 0.0), 0.0, budget_s=1.0)
    assert s.pose is None and s.reason == "no_spot"


def test_a_spent_budget_says_timeout_not_no_path():
    t = iter([0.0, 10.0, 10.0, 10.0, 10.0, 10.0])
    s = goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), (4.0, 0.0), 0.0, budget_s=5.0, clock=lambda: next(t))
    assert s.pose is None and s.reason == "timeout"


@pytest.mark.parametrize(("at", "free"), [
    (None, math.inf), ((-0.50, 0.0), 0.33), ((-0.60, 0.25), 0.43),  # a leg behind it
    ((-0.50, 0.55), math.inf), ((0.10, 0.50), math.inf)])  # beside the way back; a wall beside the truck
def test_what_stands_behind_the_truck_is_told_from_what_stands_beside_it(at, free):
    """The lidar 0.2 m ahead of the axle, its zero behind (as on the truck), walls of a trailer 0.37 m and 0.98 m beside: only what is in the way back."""
    da, mount = math.radians(0.225), (0.2, 0.0, math.pi)
    a = np.arange(1600) * da - math.pi
    c, s = np.cos(a + math.pi), np.sin(a + math.pi)
    with np.errstate(divide="ignore"):
        r = np.where(s > 0, 0.37 / np.where(s > 0, s, 1.0), 0.98 / np.where(s < 0, -s, 1.0))
    r = np.where(r < 12.0, r, np.nan)
    if at is not None:  # 10 cm thick
        for k in range(len(a)):
            u = np.linspace(0.15, 3.0, 1000)
            hit = u[np.hypot(0.2 + u * c[k] - at[0], u * s[k] - at[1]) < 0.05]
            r[k] = min(np.nan_to_num(r[k], nan=99.0), hit[0]) if len(hit) else r[k]
    r[[3, 700]] = 0.3  # stray ones
    assert goto.clear_behind((r, -math.pi, da), mount, 0.17) == (free if free == math.inf else pytest.approx(free - 0.05, abs=0.02))


def test_arrival_tolerances():
    assert goto.arrived((1.0, 0.1, 0.1), (1.0, 0.0, 0.0), True)
    assert not goto.arrived((1.0, 0.2, 0.0), (1.0, 0.0, 0.0), True)
    assert not goto.arrived((1.0, 0.0, 0.2), (1.0, 0.0, 0.0), True)
    assert goto.arrived((1.0, 0.0, 2.0), (1.0, 0.0, 0.0), False)


def test_wheel_odometry_turns_by_the_difference_over_the_track():
    o = goto.WheelOdometry(track_m=0.5)
    assert o.update(0.0, 0.0)
    r = 2.0  # a left arc of radius 2 m about the axle middle: the wheels at 1.75 and 2.25 m
    for k in range(1, 101):
        a = k * (math.pi / 2) / 100
        assert o.update(1.75 * a, 2.25 * a)
    assert o.pose == pytest.approx([r, r, math.pi / 2], abs=2e-3)
    assert o.distance_m == pytest.approx(r * math.pi / 2, abs=1e-6)
    assert not o.update(100.0, 100.0)  # a jump is not driven


def test_the_goto_planner_plans_on_the_sure_reach_with_five_degree_bins():
    """The curvature the table surely reaches at the command limit, 5 deg heading bins; the tracker's limit is all the
    table gives there, so a truck drifting off its tightest arc can be turned harder (truck 2026-12-23 19:20)."""
    from forklift_core.plant import steer_link as sl

    link = sl.load(use="loose")
    cfg, track_k = goto.goto_planner(link, math.radians(30.0), wheelbase_m=0.66)
    assert cfg.curvature_limit_inv_m == pytest.approx(sl.reach_curvature(link, math.radians(30.0), 0.66)) == pytest.approx(0.300, abs=1e-3)
    assert track_k == pytest.approx(0.388, abs=1e-3)
    client = sl.ClientSteer(link, wheelbase_m=0.66, q_max_rad=math.radians(30.0))
    assert math.degrees(client.motor_for(track_k)) == pytest.approx(30.0, abs=0.1)  # the weaker side at the command limit
    assert cfg.yaw_resolution_rad == pytest.approx(math.radians(5.0))
    assert cfg.goal_connection == "reeds_shepp" and cfg.primitive_length_m == 0.5


def test_localize_tries_the_seeds_in_order_and_names_the_one_that_held():
    """Plan D8: the seeds in order; the first the matcher accepts wins, one accepted elsewhere is its rival."""
    calls = []

    class M:
        def look(self, believed, scans, driven, commit=True):
            calls.append(tuple(believed))
            ok = abs(believed[0] - 2.0) < 1e-9
            return type("R", (), {"status": "accepted" if ok else "refused", "reason": None if ok else "far",
                                  "rear": believed, "stats": {}})()

        def commit(self, res):
            calls.append(("commit", res.status))

    got = goto.localize(M(), [("end", (5.0, 0.0, 0.0)), ("start", (2.0, 0.0, 0.0))], scans=[1], driven_m=0.0)
    assert got.seed == "start" and got.result.status == "accepted"
    assert calls == [(5.0, 0.0, 0.0), (2.0, 0.0, 0.0), ("commit", "accepted")]
    none = goto.localize(M(), [("end", (5.0, 0.0, 0.0))], scans=[1], driven_m=0.0)
    assert none.seed is None and [r for _, r in none.tried][0].reason == "far"
    # the client commits itself, once it checked the truck stood still meanwhile (Codex BC r2 P1-8)
    calls.clear()
    held = goto.localize(M(), [("start", (2.0, 0.0, 0.0))], scans=[1], driven_m=0.0, commit=False)
    assert held.seed == "start" and calls == [(2.0, 0.0, 0.0)] and held.rivals == []


def test_localize_names_the_other_places_the_same_scans_are_accepted_at():
    """Codex impl r2 P1-1: two alike places both held and the first was taken for the truth."""
    class M:
        def look(self, believed, scans, driven, commit=True):
            return type("R", (), {"status": "accepted", "reason": None, "rear": tuple(believed), "stats": {}})()

    seeds = [("start", (0.0, 0.0, 0.0)), ("end", (0.0, 4.0, 0.0)), ("start_as_surveyed", (0.05, 0.0, 0.01)),
             ("end_as_surveyed", (0.0, 4.05, 0.0))]
    got = goto.localize(M(), seeds, scans=[1], driven_m=0.0, commit=False)
    assert got.seed == "start" and got.rivals == [(0.0, 4.0, 0.0)]


def test_a_place_the_scans_fit_past_the_bound_is_still_a_rival():
    """Codex impl r3 P1-2: the true place, refused 0.04 deg past the matcher's bound, was dropped and the wrong one
    stood alone. One that comes to the held place itself, or does not fit, is none."""
    def res(status, reason, rear, corr=(0.0, 0.0, 0.0)):
        return type("R", (), {"status": status, "reason": reason, "rear": rear, "correction": corr, "stats": {}})()

    class M:
        def look(self, believed, scans, driven, commit=True):
            return {0.0: res("accepted", "ok", believed), 4.0: res("refused", "bound", believed, (0.0, 0.0, 0.0357)),
                    0.6: res("refused", "bound", believed, (0.0, -0.6, 0.0)),
                    9.0: res("refused", "too_few_inliers", believed)}[believed[1]]

    for order in ((0.0, 4.0, 0.6, 9.0), (4.0, 9.0, 0.6, 0.0)):  # before or after the one that holds
        got = goto.localize(M(), [(str(y), (0.0, y, 0.0)) for y in order], scans=[1], driven_m=0.0, commit=False)
        assert got.seed == "0.0" and got.rivals == [(0.0, 4.0, 0.0357)], order


def test_a_survey_map_localizes_the_truck_from_the_seed_near_it():
    """Plan D1 + D8 on a synthetic room: the map's wall points as the frozen reference, a seed 1.2 m off refused, the
    start seed 4 cm / 1 deg off accepted and pulled to the truth."""
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).parent))
    from room_sim import FOOTPRINT, MOUNT, Room  # noqa: PLC0415

    from forklift_core.survey.standing_match import StandingMatcher  # noqa: PLC0415

    rm = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.4, 1.5, 2.5), (1.5, 2.5, -2.5, -1.7)])
    # the room as a bundle grid (rows = y, 0 free, 100 wall)
    dmap = goto.DriveMap(np.where(rm.occ.T, 100, 0).astype(np.int8), (rm.x0, rm.y0, 0.0), rm.res,
                         (-1.0, 7.0, -2.5, 2.5), "syn")
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.preset(dmap.wall_points())
    truth = (3.0, 0.4, 0.1)
    scans = [rm.scan(truth)[1:] for _ in range(3)]
    got = goto.localize(m, [("end", (4.2, 0.4, 0.1)), ("start", (3.04, 0.37, 0.1 + math.radians(1.0)))],
                        scans=scans, driven_m=0.0)
    assert got.seed == "start", [(n, r.status, r.reason) for n, r in got.tried]
    assert math.hypot(got.result.rear[0] - truth[0], got.result.rear[1] - truth[1]) < 0.03
    assert abs(got.result.rear[2] - truth[2]) < 0.01


def _counts_for(dist_l, dist_r, radius=0.05, cpr=1000.0):
    return int(round(dist_l / (2 * math.pi * radius) * cpr)), int(round(dist_r / (2 * math.pi * radius) * cpr))


def test_the_wheel_count_pose_turns_on_the_encoders_difference():
    """Plan D2: distance the two wheels' mean, heading their difference over the track; a quarter circle of radius
    1 m to the left from counts alone."""
    w = goto.WheelCountPose(track_m=0.53, wheel_radius_m=(0.05, 0.05), counts_per_wheel_rev=(1000.0, 1000.0))
    assert w.view() is None
    r_mid, n = 1.0, 200
    for k in range(n + 1):
        a = (math.pi / 2) * k / n
        cl, cr = _counts_for(a * (r_mid - 0.265), a * (r_mid + 0.265))
        w.update(boot_id=1, mcu_time_us=1000 * k, count_left=cl, count_right=cr, both_ok=True, stamp_s=0.01 * k)
    v = w.view()
    assert v["x_m"] == pytest.approx(1.0, abs=0.01) and v["y_m"] == pytest.approx(1.0, abs=0.01)
    assert v["yaw_rad"] == pytest.approx(math.pi / 2, abs=0.01) and v["restarts"] == 0
    assert v["stamp_s"] == pytest.approx(2.0) and v["driven_m"] == pytest.approx(math.pi / 2, abs=0.01)


def test_the_wheel_count_pose_restarts_on_a_new_boot_or_an_untrusted_wheel():
    w = goto.WheelCountPose(track_m=0.53, wheel_radius_m=(0.05, 0.05), counts_per_wheel_rev=(1000.0, 1000.0))
    t = [0]

    def drive(boot, c0, metres, ok=True):
        # 1 cm per STATE, straight; returns the last count
        n = int(round(metres / 0.01))
        for k in range(n + 1):
            t[0] += 10
            c = c0 + _counts_for(0.01 * k, 0.01 * k)[0]
            w.update(boot_id=boot, mcu_time_us=t[0], count_left=c, count_right=c, both_ok=ok, stamp_s=t[0] / 1e6)
        return c

    c = drive(1, 0, 1.0)
    assert w.view()["x_m"] == pytest.approx(1.0, abs=0.01)
    t[0] += 10
    w.update(boot_id=1, mcu_time_us=t[0], count_left=c + 30, count_right=c + 30, both_ok=False, stamp_s=1.0)
    assert w.view() is None and w.restarts == 1  # one wheel not trusted: no pose until both are again
    c = drive(1, c + 60, 1.0)
    v = w.view()
    assert v["restarts"] == 1 and v["x_m"] == pytest.approx(1.0, abs=0.01)  # a new origin from the re-reference
    t[0] += 10
    w.update(boot_id=1, mcu_time_us=t[0], count_left=c + 5000, count_right=c + 5000, both_ok=True, stamp_s=2.0)
    assert w.view() is None and w.restarts == 2  # 1.57 m in one STATE: a jump, not a step
    w.update(boot_id=2, mcu_time_us=5, count_left=0, count_right=0, both_ok=True, stamp_s=2.1)
    w.update(boot_id=2, mcu_time_us=4, count_left=10, count_right=10, both_ok=True, stamp_s=2.2)
    assert w.view() is None  # an older MCU time changes nothing
    w.update(boot_id=3, mcu_time_us=1, count_left=0, count_right=0, both_ok=True, stamp_s=2.3)
    assert w.restarts == 3  # a new boot


def test_the_clearance_test_needs_no_scipy_and_matches_the_distance_transform():
    """Codex BC r1 P2-18: the installs name no SciPy; the NumPy test equals the Euclidean distance transform's."""
    import numpy as np

    from forklift_core.survey.goto import near_blocked

    rng = np.random.default_rng(3)
    occ = rng.random((40, 30)) < 0.05
    for radius in (1.0, 2.5, 6.0):
        try:
            from scipy.ndimage import distance_transform_edt
        except ImportError:
            pytest.skip("no scipy to compare against")
        assert np.array_equal(near_blocked(occ, radius), distance_transform_edt(~occ) < radius)


def test_one_candidate_timing_out_says_timeout_even_with_budget_left():
    """Codex BC r1 P2-17: the first candidate spent its own share and the rest failed fast, the whole budget not
    spent -- "timeout" (try another spot), not "no path"."""
    from types import SimpleNamespace

    calls = []

    def plan(*a, **k):
        calls.append(1)
        return types.SimpleNamespace(success=False, status="timeout" if len(calls) == 1 else "no_path")

    s = goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), (4.0, 0.0), 0.0, budget_s=8.0, plan=plan,
                       clock=lambda: 0.0)
    assert s.pose is None and s.reason == "timeout" and len(calls) > 1


def test_a_loaded_truck_going_by_its_place_is_not_there_yet():
    """Mock 2027-01-01, a trailer 1.35 m wide: 11 and 14 cm aside of the drop place and 6.6 and 7 deg off it the way went on to it exactly, and
    the leg ended as it went by: the pallet stood 16 and 17 cm aside."""
    goal, turn = (1.0, 0.0, 0.0), math.radians(7.0)
    near = goto.LOADED_PASS
    for y, w in ((0.08, 0.0), (0.0, turn)):
        by = [(x, y, w) for x in (0.9, 0.95, 1.0, 1.05, 1.1)]
        empty, loaded = goto.GoalPass(goal, True), goto.GoalPass(goal, True, *near)
        assert any(empty.step(q) for q in by) and not any(loaded.step(q) for q in by)
    there = goto.GoalPass(goal, True, *near)
    assert any(there.step((x, 0.03, math.radians(2.0))) for x in (0.9, 0.95, 1.0, 1.05, 1.1))


def test_a_leg_ends_at_its_nearest_to_the_goal():
    """HIL 2026-12-22 [turned]: over the goal, then on along the rest of the path."""
    goal = (3.6, -1.2, -0.785)
    p = goto.GoalPass(goal, False)
    assert [p.step((x, -1.2, 0.5)) for x in (3.45, 3.52, 3.57, 3.59)] == [False, False, False, True]  # over it
    p = goto.GoalPass(goal, False)
    aside = [p.step((x, -1.13, 0.5)) for x in (3.55, 3.60, 3.604, 3.65)]  # 7 cm aside: once it goes away again
    assert aside == [False, False, False, True]
    p = goto.GoalPass(goal, False)
    assert [p.step((x, -1.102, 0.5)) for x in (3.57, 3.60, 3.64)] == [False, False, True]  # 9.8 cm aside
    p = goto.GoalPass(goal, True)
    assert not p.step((3.6, -1.2, 0.0)) and p.step((3.6, -1.2, -0.75))  # a heading given: reached with it only


def test_scans_with_too_little_in_view_do_not_prove_a_place_wrong():
    """Codex impl r4 P1-2: the true place's match fell just short of the information asked (49.94 of 50), was dropped,
    and the wrong place's free cells let the truck back towards a post."""
    def res(reason):
        return types.SimpleNamespace(status="refused", reason=reason, rear=(1.0, 2.0, 0.0), correction=(0.01, 0.0, 0.0))
    assert goto.fits_at(res("degenerate")) == pytest.approx((1.01, 2.0, 0.0))
    assert goto.fits_at(res("few_inliers")) is None and goto.fits_at(res("large_residual")) is None


def test_a_drive_maps_cells_are_its_own_and_do_not_change():
    """Codex impl r4 P2-2: sums read from the map once stayed when its cells were changed."""
    cells = np.zeros((40, 40), dtype=np.int8)
    m = goto.DriveMap(cells, (0.0, 0.0, 0.0), 0.05, (0.1, 1.9, 0.1, 1.9))
    cells[5, 5] = 100
    assert m.data[5, 5] == 0
    with pytest.raises(ValueError):
        m.data[5, 5] = 100


PALLET = [3.0, 0.0, math.radians(20.0), 0.295, 0.455]


def test_a_box_to_avoid_is_blocked_with_its_pad_for_the_plans_and_stays_no_wall():
    m = room()
    near = m.avoiding([PALLET], goto.AVOID_PAD_M)
    g, was = near.grid(), m.grid()
    i = lambda x, y: (int((x - g.origin_x_m) / RES), int((y - g.origin_y_m) / RES))  # noqa: E731
    c, s = math.cos(PALLET[2]), math.sin(PALLET[2])
    at = lambda u, v: i(3.0 + u * c - v * s, u * s + v * c)  # noqa: E731 -- in the box's own frame
    assert g.occupied[at(0.0, 0.0)] and g.occupied[at(0.38, 0.0)] and g.occupied[at(0.0, -0.46)]
    assert not g.occupied[at(0.50, 0.0)] and not g.occupied[at(0.0, 0.60)]
    assert not was.occupied[at(0.0, 0.0)] and len(m.wall_points()) < len(near.wall_points())  # the survey's stay its own
    assert m.avoiding([], goto.AVOID_PAD_M) is m


def test_a_box_the_truck_stands_near_takes_no_more_of_its_place_than_it_leaves():
    """HIL 2027-01-01: straight back from the pallet put down ended 27 cm before it, for want of room beside; with 25 cm and its own
    clearance round the pallet the truck stood in the way of its own way home, and there was none."""
    m, box, clear = room(), (3.0, 0.0, 0.0, 0.295, 0.455), PLANNER.clearance_m
    free = lambda pose, **k: goto.make_checker((), FP, m.bounds(), m.avoiding([box], goto.AVOID_PAD_M, **k).grid()).free(pose, clear)  # noqa: E731
    at = lambda gap, y=0.0: (3.0 - 0.1475 - gap - FP.front_m, y, 0.0)  # noqa: E731
    near, far = at(0.27), at(0.45)
    assert not free(near) and free(near, stands=(near, FP, clear))
    home = goto.snap_goal(m.avoiding([box], goto.AVOID_PAD_M, stands=(near, FP, clear)), FP, PLANNER, near, (0.0, 0.0), 0.0, clearance_m=clear)
    assert home.plan is not None and max(p[0] for p in home.plan.poses) <= near[0] + 0.03
    assert not free(at(0.14), stands=(near, FP, clear))  # no nearer than it stands
    same = m.avoiding([box], goto.AVOID_PAD_M, stands=(far, FP, clear)).grid().occupied
    assert np.array_equal(same, m.avoiding([box], goto.AVOID_PAD_M).grid().occupied)  # from farther off: as ever
    wall = (7.0, 0.0, 0.0)  # what holds it here is the wall before it, no box
    assert np.array_equal(m.avoiding([box], goto.AVOID_PAD_M, stands=(wall, FP, clear)).grid().occupied, same)


LOADED = [1.42, 0.17, 0.36]


def off_others(m, others, poses, loaded=True):
    """How near (m) the truck's own shape comes to ``others`` over ``poses``, in cm steps up to 20."""
    boxes = [goto.Rectangle(x, y, d, w, h) for x, y, h, d, w in others]
    parts = Footprint(0.944, 0.17, 0.36), Footprint(1.31, 0.0, 0.2275) if loaded else Footprint(1.29, 0.0, 0.1225)
    checkers = [goto.FootprintCollisionChecker(boxes, p, goto.Bounds(-99.0, 99.0, -99.0, 99.0)) for p in parts]
    return next((e / 100 for e in range(20) if not all(c.free(q, e / 100) for c in checkers for q in poses)), 0.20)


def test_a_place_another_pallet_stands_in_is_not_gone_to():
    """Codex 2027-01-02: it was left out of the map, the LiDAR sees none of it, and the truck was sent into it."""
    fp, m, start, goal = goto.grown(FP, LOADED), room(h=7.0), (0.0, -2.4, 0.0), (3.3, -0.65, 0.0)
    there = [goal[0] + 1.42 - 0.1475, goal[1], 0.0, 0.295, 0.455]  # where the one on the forks would come down
    out = m.round_pallets([there], start, goal, FP, LOADED, PLANNER.clearance_m)
    assert len(out.pallets) == 1 and out.pallets[0].width_m == pytest.approx(0.455 + 2 * goto.PALLET_PAD_M)
    s = goto.snap_goal(out, fp, PLANNER, start, goal[:2], goal[2], clearance_m=PLANNER.clearance_m, near=True)
    assert s.pose is not None and s.reason == "moved" and off_others(out, [there], [s.pose]) >= 0.09


def test_the_way_goes_round_the_other_pallets_but_to_a_place_beside_one():
    """The company's scattered pallets (HIL 2027-01-02): put down side by side 20 cm apart, the next one's way led over the last."""
    fp, m = goto.grown(FP, LOADED), room(h=7.0)
    others = [[4.75, y, 0.0, 0.295, 0.455] for y in (-1.95, -1.3)]  # the next place: between them and the middle of the room
    start, goal = (0.0, -2.4, 0.0), (3.3, -0.65, 0.0)
    out = m.round_pallets(others, start, goal, FP, LOADED, PLANNER.clearance_m)
    s = goto.snap_goal(out, fp, PLANNER, start, goal[:2], goal[2], clearance_m=PLANNER.clearance_m, near=True)
    assert s.plan is not None and math.dist(s.pose[:2], goal[:2]) < 0.06
    assert off_others(m, others, s.plan.poses) >= 0.10
    assert m.round_pallets([], start, None, FP, LOADED, 0.1) is m and not isinstance(m.grid(), goto.WithPallets)
    first, last = out.pallets  # kept off as ever, and by what is left beside the place
    assert first.width_m == pytest.approx(0.455 + 2 * goto.PALLET_PAD_M) and first.width_m > last.width_m > 0.455 - 0.24


def test_one_the_truck_is_taken_to_stand_on_holds_it_no_more():
    """A mark that much off: no way would begin there."""
    m, here = room(), (0.0, 0.0, 0.0)
    assert not m.round_pallets([[0.4, 0.0, 0.0, 0.295, 0.455]], here, None, FP, None, 0.1).pallets
    assert goto.parts_of(FP, None, 0.455)[1].half_width_m < 0.2 < goto.parts_of(FP, LOADED, 0.455)[1].half_width_m


@pytest.mark.parametrize("to_it", [False, True])
@pytest.mark.parametrize("side", [1, -1])
def test_out_from_between_others_and_in_between_them_straight(side, to_it):
    """A rack's bay with a pallet 7 cm to either side (HIL 2027-01-02, every round): the outline is the truck's whole width to the end of the
    load, so there was no way out, or the load turned in the room left out for it and met them."""
    out_and_in = spot_turn.out_and_in
    fp, m, clear = goto.grown(FP, LOADED), room(h=7.0, wall_at=(-1.5, 0.95, -3.5, 3.5)), 0.06
    others = [[3.1475, k * (0.455 + 0.07), 0.0, 0.295, 0.455] for k in (-1, 1)]
    bay, away = (3.0 - 1.015, 0.0, 0.0), (1.6, side * 1.9, side * math.pi / 2)
    start, goal = (away, bay) if to_it else (bay, away)
    near, whole = (m.round_pallets(others, *at, FP, LOADED, clear, 0.05).grid() for at in ((start, goal), (None, None)))
    cfg = dataclasses.replace(PLANNER, clearance_m=clear)

    def way(search):
        return search(Pose2D(*start), Pose2D(*goal), (), fp, m.bounds(), cfg, occupancy=near, deadline=time.monotonic() + 20.0)
    got = way(out_and_in(spot_turn.search, whole))
    assert got.success and np.allclose(got.poses[0], start) and np.allclose(got.poses[-1][:2], goal[:2], atol=0.02)
    assert off_others(m, others, got.poses) >= 0.05 and len(got.poses) == len(got.directions) == len(got.curvatures_inv_m)
    assert np.hypot(*np.diff(got.poses[:, :2], axis=0).T).sum() == pytest.approx(got.length_m, abs=0.05)
    checker = goto.make_checker((), fp, m.bounds(), near)
    assert all(checker.free(q, clear) for q in got.poses)
    # stood across them, with no straight way out: as ever
    athwart = out_and_in(lambda a, b, *_, occupancy, **k: occupancy, whole)
    assert athwart(Pose2D(2.6, 0.5, 0.0), Pose2D(*away), (), fp, m.bounds(), cfg, occupancy=near) is near


def test_the_way_goes_round_a_box_and_a_click_on_it_moves_off_it():
    m = room().avoiding([PALLET], goto.AVOID_PAD_M)
    s = goto.snap_goal(m, FP, PLANNER, (0.0, 0.0, 0.0), (5.5, 0.0), None)
    assert s.pose is not None and s.plan is not None
    checker = goto.make_checker((), FP, m.bounds(), m.grid())
    assert all(checker.free(tuple(p[:3]), 0.0) for p in s.plan.poses)
    assert max(abs(p[1]) for p in s.plan.poses) > 0.3  # straight on goes over it
    on = goto.snap_goal(m, FP, PLANNER, (0.0, 0.0, 0.0), (3.0, 0.0), 0.0)
    assert on.reason == "moved" and checker.free(on.pose, 0.0)


def test_the_outline_with_a_load_only_grows_the_trucks():
    assert goto.grown(FP, None) is FP
    assert goto.grown(FP, [1.35, 0.1, 0.30]) == Footprint(1.35, 0.17, 0.36)


def test_the_loaded_truck_stands_farther_from_the_wall():
    """The room ends at x 7.5: the empty truck with its clearance stands at 6.0, one that reaches 0.2 m farther does not."""
    at = (6.0, 0.0)
    assert goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), at, 0.0).reason == "as_clicked"
    s = goto.snap_goal(room(), goto.grown(FP, [1.49, 0.17, 0.36]), PLANNER, (0.0, 0.0, 0.0), at, 0.0)
    assert s.reason == "moved" and s.pose[0] < 6.0


def test_a_spot_is_only_taken_with_its_way_back_free():
    """A 0.6 m free strip behind the spot is cut by a wall: standing there is fine, leaving it backwards is not."""
    m = room(wall_at=(2.4, 2.5, -0.2, 0.2))
    assert goto.snap_goal(m, FP, PLANNER, (0.0, 1.5, 0.0), (3.0, 0.0), 0.0).reason == "as_clicked"
    s = goto.snap_goal(m, FP, PLANNER, (0.0, 1.5, 0.0), (3.0, 0.0), 0.0, back_m=0.75)
    assert s.reason == "moved" and (s.pose[0] - 0.75 - 0.17 > 2.5 or abs(s.pose[1]) > 0.2 + 0.36)


def _look_from(dmap, pose, mount=(0.21, 0.0, 0.0)):
    """A 720-beam scan of the map's walls from a rear pose, as a look's scans."""
    walls = dmap.wall_points()
    c, s = math.cos(pose[2]), math.sin(pose[2])
    lx, ly = pose[0] + c * mount[0], pose[1] + s * mount[0]
    a = np.arctan2(walls[:, 1] - ly, walls[:, 0] - lx) - pose[2]
    beam = np.floor(np.remainder(a + math.pi, 2 * math.pi) / (2 * math.pi) * 720).astype(int) % 720
    r = np.full(720, np.nan)
    d = np.hypot(walls[:, 0] - lx, walls[:, 1] - ly)
    for i in np.argsort(-d):
        r[beam[i]] = d[i]
    return [(r, -math.pi + math.pi / 720, 2 * math.pi / 720, (0.0, 0.0, 0.0))]


def _matcher(dmap):
    from forklift_core.survey.standing_match import (
        StandingMatchConfig,
        StandingMatcher,
    )

    m = StandingMatcher(FP, (0.21, 0.0, 0.0), StandingMatchConfig(range_max_m=14.0, agree_m=0.06, max_iterations=80))
    m.preset(dmap.wall_points())
    return m


@pytest.mark.parametrize("line, aside_at_least, aside_at_most", [(0.0, 0.1, 0.5), (0.5, 0.0, 0.001)])
def test_a_spot_the_truck_goes_straight_on_from_is_moved_back_on_its_line_first(line, aside_at_least, aside_at_most):
    """콘솔-화면개편's run of 2026-12-25: the spot before a platform went 0.18 m aside, and the pallet was put down there."""
    fp, start = goto.grown(FP, [1.42, 0.17, 0.36]), (5.716, 0.171, 0.171)
    m = room(w=11.0, h=8.0).round_platforms([[7.197, 0.4347, 0.17453, 0.5, 0.7, 0.12], [5.0, -2.2, -0.17453, 0.6, 1.0, 0.1]], start, fp, 0.10)
    goal = (3.2263, -1.9225, -0.17453)
    s = goto.snap_goal(m, fp, PLANNER, start, goal[:2], goal[2], clearance_m=0.10, back_m=0.75, line_m=line)
    dx, dy = s.pose[0] - goal[0], s.pose[1] - goal[1]
    aside = dy * math.cos(goal[2]) - dx * math.sin(goal[2])
    assert s.reason == "moved" and not s.confirm and s.pose[2] == pytest.approx(goal[2])
    assert aside_at_least <= abs(aside) <= aside_at_most, (s.pose, aside)


BOARD = (2.8214, 0.2097, math.radians(11.0), 0.94, 0.80, 0.03)  # of 2026-12-29


@pytest.mark.parametrize("asked, most", [((1.4660, -0.7157, -0.04363), 0.09), ((1.4660, -0.7557, -0.04363), 0.05), ((1.4660, -0.95, -0.04363), 0.0)])
def test_a_spot_near_a_platform_is_moved_no_farther_than_the_plans_own_room_asks(asked, most):
    """The truck, 2026-12-29: the pallet to the floor beside the board, 12.5 cm between them. It was put down 20 cm from where it was shown:
    the rings are 10 cm apart and asked 10 cm more than any way keeps."""
    from forklift_core.survey.platform_scan import apart

    fp, start = goto.grown(FP, [1.42, 0.17, 0.36]), (0.45, -0.40, 0.25)
    m = room().round_platforms([BOARD], start, fp, 0.10)
    s = goto.snap_goal(m, fp, PLANNER, start, asked[:2], asked[2], clearance_m=0.10, back_m=0.75, near=True, plan=goto.straight_to(plan_hybrid_astar))
    assert s.pose is not None and s.moved_m <= most and s.pose[2] == pytest.approx(asked[2]) and s.reason == ("moved" if most else "as_clicked")
    assert apart(BOARD[:5], s.pose, (1.42, 0.17, 0.36)) >= 0.15  # the plan's 10 cm and the platform's 5: as on any way


@pytest.mark.parametrize("asked", [-0.07, -0.06, 0.06, 0.07])
def test_a_place_hardly_wider_than_the_truck_is_found_between_the_rings(asked):
    """The second of two pallets side by side in the company's trailer (HIL 2027-01-02): 2 cm of room, and it was put down half a metre short."""
    fp = goto.beside(goto.grown(FP, [1.42, 0.17, 0.36]), 0.005)
    m = room(h=7.0).avoiding([[4.5, side * (0.5 + 0.42), 0.0, 3.0, 1.0] for side in (1, -1)], 0.0)
    near = dataclasses.replace(PLANNER, clearance_m=0.005)
    s = goto.snap_goal(m, fp, near, (0.0, -0.3, 0.0), (4.4, asked), 0.0, clearance_m=0.005, back_m=0.75, near=True, extra_m=0.01,
                       plan=lambda a, b, o, f, bounds, config, **kw: spot_turn.by_straights(
                           a, b, o, (f, dataclasses.replace(f, half_width_m=0.36)), bounds, (config, dataclasses.replace(config, clearance_m=0.06)), **kw))
    assert s.pose is not None and math.dist(s.pose[:2], (4.4, asked)) < 0.09, s


@pytest.mark.parametrize("y", [-0.95, -1.05])
def test_a_spot_with_all_its_room_is_planned_to_as_before(y):
    """The same one search to the same place: nothing of the finer steps nor of the last straight."""
    fp, start, plans = goto.grown(FP, [1.42, 0.17, 0.36]), (0.0, 0.0, 0.0), []
    m = room().round_platforms([BOARD], start, fp, 0.10)

    def plan(a, b, *args, **kw):
        plans.append((b.x_m, b.y_m, b.yaw_rad))
        return plan_hybrid_astar(a, b, *args, **kw)

    s = goto.snap_goal(m, fp, PLANNER, start, (1.4660, y), -0.04363, clearance_m=0.10, back_m=0.75, near=True, plan=goto.straight_to(plan))
    assert s.moved_m == 0.0 and plans == [pytest.approx((1.4660, y, -0.04363))]
    was = plan_hybrid_astar(Pose2D(*start), Pose2D(1.4660, y, -0.04363), (), fp, m.bounds(), PLANNER, occupancy=m.grid())
    assert np.array_equal(np.asarray(s.plan.poses), np.asarray(was.poses))


def test_a_goal_the_search_would_not_close_on_is_come_to_straight():
    """Beside the board the search ran out its 3 s, or went 6.7 m for 4.8."""

    fp, start, end = goto.grown(FP, [1.42, 0.17, 0.36]), Pose2D(0.0, 0.0, 0.0), Pose2D(1.4552, -0.7950, -0.04363)
    m = room().round_platforms([BOARD], (0.0, 0.0, 0.0), fp, 0.10)
    got = goto.straight_to(plan_hybrid_astar)(start, end, (), fp, m.bounds(), PLANNER, occupancy=m.grid(), deadline=time.monotonic() + 3.0)
    poses = np.asarray(got.poses)
    assert got.success and got.length_m < 5.0 and tuple(poses[-1]) == pytest.approx((end.x_m, end.y_m, end.yaw_rad))
    assert len(poses) == len(got.directions) == len(got.curvatures_inv_m)
    assert np.hypot(*np.diff(poses[:, :2], axis=0).T).sum() == pytest.approx(got.length_m, abs=0.05)
    checker = goto.make_checker((), fp, m.bounds(), m.grid())
    assert all(checker.free(tuple(p), PLANNER.clearance_m) for p in poses[-6:]) and not checker.free(tuple(poses[-1]), 0.20)


def test_a_last_straight_does_not_lead_through_where_the_truck_was_held():
    """Codex: backed off 60 cm, then straight on again through the bar 40 cm before the goal: held there a second time."""
    fp, start, end = goto.grown(FP, [1.42, 0.17, 0.36]), Pose2D(0.0, 0.0, 0.0), Pose2D(1.4552, -0.7950, -0.04363)
    m, bar = room().round_platforms([BOARD], (0.0, 0.0, 0.0), fp, 0.10), (1.0556, -0.7776, -0.04363, 1)
    got = goto.straight_to(plan_hybrid_astar)(start, end, (), fp, m.bounds(), PLANNER, occupancy=m.grid(), deadline=time.monotonic() + 1.0, barred=(bar,))
    on = [p for p, d in zip(got.poses, got.directions, strict=True) if d > 0]
    assert not any(math.dist(p[:2], bar[:2]) < 0.10 and abs(p[2] - bar[2]) < 0.1 for p in on)


def _walls(turn_deg, *, sides=(1, -1), half=0.675, off=0.0, length=5.5, thick=2, bend_deg=0.0):
    """A trailer's side walls turned by ``turn_deg`` in a free room, its middle line through the origin: marks as the LiDAR leaves them."""
    m = room(w=9.0, h=6.0)
    g, rng = np.array(m.data), np.random.default_rng(3)
    for side in sides:
        a, bend = math.radians(turn_deg), math.tan(math.radians(bend_deg if side > 0 else 0.0))
        for u in np.arange(0.0, length, 0.02):
            for k in range(thick):
                v = side * (half + 0.05 * k) + off + bend * (u - 2.5) + rng.normal(0.0, 0.01)
                x, y = u * math.cos(a) - v * math.sin(a), u * math.sin(a) + v * math.cos(a)
                row, col = int((y - m.origin[1]) / RES), int((x - m.origin[0]) / RES)
                if 0 <= row < g.shape[0] and 0 <= col < g.shape[1]:
                    g[row, col] = 100
    return dataclasses.replace(m, data=g)


@pytest.mark.parametrize("sides", [(1, -1), (1,), (-1,)])
@pytest.mark.parametrize("turn", [0.0, 12.0, -31.0])
@pytest.mark.parametrize("wrong", [0.0, 3.0, -3.0, 4.5])
def test_the_walls_beside_a_marked_place_say_its_angle(sides, turn, wrong):
    m, a = _walls(turn, sides=sides), math.radians(turn)
    face = (3.5 * math.cos(a), 3.5 * math.sin(a))
    got = goto.along_walls(m, face, a + math.radians(wrong), (0.675, 0.675))
    assert got is not None and abs(math.degrees(math.remainder(got - a, 2 * math.pi))) <= 0.3


@pytest.mark.parametrize("step_m", [0.10, 0.15, -0.10])
@pytest.mark.parametrize("at_m", [1.0, 1.45, 1.9])
@pytest.mark.parametrize("both", [False, True])
def test_a_shelf_before_the_wall_and_the_wall_are_no_slanted_wall(step_m, at_m, both):
    """Read as one line they said 3 deg, and the place was turned 15 cm aside at the door (Codex q108)."""
    m = room(w=9.0, h=6.0)
    g = np.array(m.data)
    g[:] = 0
    row, col = (lambda y: int((y - m.origin[1]) / RES)), (lambda x: int((x - m.origin[0]) / RES))
    g[row(-0.925 + step_m), col(0.75):col(0.75 + at_m)] = 100
    g[row(-0.925), col(0.75 + at_m):col(3.5)] = 100
    if both:
        g[row(0.43), col(0.75):col(3.5)] = 100
    got = goto.along_walls(dataclasses.replace(m, data=g), (4.5, 0.0), 0.0, (0.43, 0.92))
    assert got is None or abs(math.degrees(got)) <= 0.7


@pytest.mark.parametrize("walls, wrong", [(dict(turn_deg=0.0), 7.0),  # turned farther than a mark is wrong: it stands so
                                          (dict(turn_deg=0.0, sides=()), 3.0),  # no wall seen
                                          (dict(turn_deg=0.0, half=1.2), 3.0),  # none where it was said to be
                                          (dict(turn_deg=0.0, length=1.35), 3.0),  # a corner's length (0.85 m of it looked at) says no angle
                                          (dict(turn_deg=0.0, bend_deg=4.0), 1.0)])  # the two sides say different things
def test_where_the_walls_say_no_angle_the_mark_stays(walls, wrong):
    assert goto.along_walls(_walls(**walls), (3.5, 0.0), math.radians(wrong), (0.675, 0.675)) is None


@pytest.mark.parametrize("turn, shift, half, less", [(-3.0, -0.03, 0.675, True), (-3.0, -0.03, 0.725, True), (3.0, 0.03, 0.675, False), (3.0, 0.03, 0.725, False),
                                                     (0.0, 0.0, 0.675, False)])
@pytest.mark.parametrize("sides", [(1, -1), (1,), (-1,)])
def test_the_room_beside_the_way_in_along_a_marked_line_and_along_the_walls(turn, shift, half, less, sides):
    """The column stands 0.245 m to the left. Marked to the right the way comes within 0 to 7 cm of the jamb and the truck was held there; marked to the
    left it keeps more than straight in, and turned to the walls it was held (mock, 2026-12-31). A wall the map has not stands where it was said to; a
    mark past the spot, where the truck does not come, says nothing (Codex q109)."""
    m, w = _walls(0.0, half=half, sides=sides), math.radians(turn)
    face, fp = (2.3, 0.245 + shift), goto.Footprint(1.29, 0.17, 0.36)
    marked, along = ((face[0] - 2.0 * math.cos(a), face[1] - 2.0 * math.sin(a), a) for a in (w, 0.0))
    g = np.array(m.data)
    g[int((0.4 - m.origin[1]) / RES), int((face[0] - 2.0 + 1.29 + 0.22 - m.origin[0]) / RES)] = 100
    m = dataclasses.replace(m, data=g)
    walls = goto.said_walls(face, 0.0, (half - 0.245, half + 0.245))
    rooms = [goto.room_beside(m, fp, p, walls) for p in (marked, along)]
    assert (rooms[0] < goto.ALONG_ROOM_M and rooms[1] > rooms[0] + 0.01) == less, rooms


def test_a_near_spot_that_is_not_come_to_takes_no_time_from_the_others():
    """Codex: 3 s of the 8 gone on it left the second of the farther ones too little."""
    fp, start, t, asked = goto.grown(FP, [1.42, 0.17, 0.36]), (0.45, -0.40, 0.25), [0.0], []
    m = room().round_platforms([BOARD], start, fp, 0.10)

    def plan(a, b, *args, deadline=None, **kw):
        asked.append(deadline - t[0])
        t[0] = deadline
        return types.SimpleNamespace(success=False, status="timeout")

    goto.snap_goal(m, fp, PLANNER, start, (1.4660, -0.7157), -0.04363, clearance_m=0.10, back_m=0.75, near=True, plan=plan, clock=lambda: t[0])
    assert asked[0] == pytest.approx(goto.NEAR_TRY_S) and sum(asked[1:]) == pytest.approx(goto.SNAP_BUDGET_S)


def test_where_the_search_closes_on_no_near_spot_the_farther_ones_are_tried_as_before():
    fp, start, asked = goto.grown(FP, [1.42, 0.17, 0.36]), (0.45, -0.40, 0.25), []
    m = room().round_platforms([BOARD], start, fp, 0.10)

    def plan(a, b, *args, **kw):
        asked.append((b.x_m, b.y_m))
        return plan_hybrid_astar(a, b, *args, **kw) if len(asked) > 1 else types.SimpleNamespace(success=False, status="expansion_limit")

    s = goto.snap_goal(m, fp, PLANNER, start, (1.4660, -0.7157), -0.04363, clearance_m=0.10, back_m=0.75, near=True, plan=plan)
    assert s.reason == "moved" and 0.09 < s.moved_m < 0.35 and math.dist(asked[0], (1.4660, -0.7157)) < 0.09


def test_with_the_line_shut_a_spot_beside_it_is_still_taken():
    fp = goto.grown(FP, [1.42, 0.17, 0.36])
    m = room(wall_at=(0.0, 3.0, 0.45, 0.6))  # along the way to the goal's left: every spot on the line too near it
    s = goto.snap_goal(m, fp, PLANNER, (0.0, -1.5, 0.0), (1.5, 0.0), 0.0, clearance_m=0.10, line_m=0.5)
    assert s.reason == "moved" and s.pose[1] < -0.05


@pytest.mark.parametrize("off", [(0.0, 0.0, 0.0), (0.7, 0.0, 20.0), (-0.5, 0.6, -20.0), (0.3, -0.8, 12.0)])
def test_a_place_the_operator_shows_roughly_finds_the_truck_round_it(off):
    """D8: the press is up to 0.8 m and the drag up to 20 deg off; the look alone from there is refused, the search
    round it holds at the truck."""
    dmap = room(wall_at=(2.5, 3.0, 1.0, 1.6))
    truth, m = (1.0, 0.3, 0.4), _matcher(dmap)
    scans = _look_from(dmap, truth)
    shown = (truth[0] + off[0], truth[1] + off[1], truth[2] + math.radians(off[2]))
    got = goto.localize_shown(m, dmap, shown, scans=scans, driven_m=7.5)
    assert got.seed == "shown" and got.rivals == []
    assert math.dist(got.result.rear[:2], truth[:2]) < 0.05 and abs(got.result.rear[2] - truth[2]) < math.radians(1.0)
    assert m.driven_at_accept == 0.0 and m.counts["accepted"] == 0  # committed by the caller only
    m.commit(got.result)
    assert m.driven_at_accept == 7.5  # the path really driven, not the seed's bound
    if any(off):
        assert m.look(shown, scans, 0.0, commit=False).status == "refused"


def test_a_place_shown_where_the_truck_is_not_holds_nothing():
    dmap = room(wall_at=(2.5, 3.0, 1.0, 1.6))
    got = goto.localize_shown(_matcher(dmap), dmap, (5.0, -1.0, 2.0), scans=_look_from(dmap, (1.0, 0.3, 0.4)), driven_m=0.0)
    assert got.result is None and got.seed is None
    assert goto.seeds_round(dmap, np.zeros((3, 2)), (0.0, 0.0, 0.0)) == []
    assert goto.seeds_round(dmap, _matcher(dmap).look_points(_look_from(dmap, (1.0, 0.3, 0.4))), (90.0, 0.0, 0.0)) == []


def test_round_a_shown_place_the_best_fit_is_held_and_a_rival_fits_as_well(monkeypatch):
    from types import SimpleNamespace

    from forklift_core.survey.standing_match import LookMatch

    fits = {0.0: ("accepted", 0.70), 1.0: ("accepted", 1.0), 2.0: ("accepted", 0.95), 3.0: ("refused", 1.0)}
    m = SimpleNamespace(driven_at_accept=2.0, look_points=lambda scans: None, look=lambda p, scans, d, commit: LookMatch(
        fits[p[0]][0], "ok", p, (0.0, 0.0, 0.0), {"inlier_fraction": fits[p[0]][1]}))
    monkeypatch.setattr(goto, "seeds_round", lambda *a: [(x, 0.0, 0.0) for x in fits])
    def rear(*no):
        got = goto.localize_shown(m, None, (0.0, 0.0, 0.0), scans=[], driven_m=5.0, barred=lambda p: p[0] in no)
        assert got.result.driven_m == 5.0
        return got.result.rear[0], [q[0] for q in got.rivals]

    assert rear() == (1.0, [2.0])
    assert rear(1.0) == (2.0, [])  # a place the operator denied gives way to another that fits
    assert rear(1.0, 2.0) == (0.0, [])
    assert rear(0.0, 1.0, 2.0) == (1.0, [2.0])  # nothing else fits there: the caller says so


def test_a_barred_place_is_tried_and_neither_held_nor_a_rival():
    dmap, truth = room(wall_at=(2.5, 3.0, 1.0, 1.6)), (1.0, 0.3, 0.4)
    m, scans = _matcher(dmap), _look_from(dmap, truth)
    got = goto.localize(m, [("a", truth)], scans=scans, driven_m=0.0, commit=False, barred=lambda p: True)
    assert got.result is None and got.tried[0][1].status == "accepted"
    assert goto.localize(m, [("a", truth)], scans=scans, driven_m=0.0, commit=False, barred=lambda p: False).seed == "a"


@pytest.mark.parametrize("yaw", [0.0, math.radians(3.3), math.radians(-60.0)])
@pytest.mark.parametrize("ahead", [1.0, 2.0, 3.0, -1.0, -2.0])
def test_a_plain_click_straight_ahead_or_behind_is_driven_straight(yaw, ahead):
    """The map's 45 deg headings sent a truck 3.3 deg off them 3.85 m forward and 1.97 m back for a spot 2 m ahead."""
    s = goto.snap_goal(room(w=12.0, h=12.0), FP, PLANNER, (4.5, 0.0, yaw),
                       (4.5 + ahead * math.cos(yaw), ahead * math.sin(yaw)), None)
    assert s.reason == "as_clicked" and s.pose[2] == pytest.approx(yaw, abs=1e-6)
    assert goto.gear_changes(s.plan) == 0 and s.plan.length_m == pytest.approx(abs(ahead), abs=0.02)


@pytest.mark.parametrize(("x", "y"), [(3.0, 0.4), (3.0, -0.4), (2.0, 1.0), (-3.0, 0.4), (-2.0, -1.0)])
def test_the_easy_heading_is_the_one_an_arc_arrives_with(x, y):
    yaw = math.radians(20.0)
    c, s = math.cos(yaw), math.sin(yaw)
    h = goto.easy_heading((1.0, -1.0, yaw), 1.0 + c * x - s * y, -1.0 + s * x + c * y, 0.5)
    k = 2.0 * y / (x * x + y * y)  # the circle through both, the truck's own heading its tangent
    assert (math.sin(h - yaw) / k, (1.0 - math.cos(h - yaw)) / k) == pytest.approx((x, y), abs=1e-9)
    assert abs(h - yaw) < math.pi / 2


def test_a_spot_inside_the_tightest_circle_has_no_easy_heading():
    assert goto.easy_heading((0.0, 0.0, 0.0), 0.0, 1.0, 0.5) is None
    assert goto.easy_heading((0.0, 0.0, 0.0), 0.0, 0.0, 0.5) is None


def test_of_the_paths_that_change_gears_the_shortest_is_taken_and_a_dragged_heading_stands():
    from types import SimpleNamespace

    lengths = iter([9.0, 4.0, 6.0, 5.0, 1.0])
    seen = []

    def plan(a, b, *_args, **_kw):
        seen.append(b)
        return SimpleNamespace(success=True, status="success", length_m=next(lengths), directions=(1, 1, -1))

    s = goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), (3.0, 1.0), None, plan=plan)
    assert s.plan.length_m == 4.0 and s.tried == len(seen) == goto.SNAP_COMPARE and s.reason == "as_clicked"
    seen.clear()
    lengths = iter([9.0, 4.0])
    s = goto.snap_goal(room(), FP, PLANNER, (0.0, 0.0, 0.0), (3.0, 1.0), 0.3, plan=plan)
    assert s.plan.length_m == 9.0 and len(seen) == 1 and s.pose[2] == pytest.approx(0.3)


def test_the_other_paths_of_the_same_ring_are_compared_past_a_farther_ring():
    """Codex 2026-12-22: the rings come 0.5, 0.6, 0.6, 0.5 m; 11.0 m with two gear changes was taken over 5.8 m."""
    from dataclasses import replace

    planner = replace(PLANNER, curvature_limit_inv_m=0.38, yaw_resolution_rad=math.radians(5.0))
    s = goto.snap_goal(room(), FP, planner, (0.0, 0.0, math.radians(150.0)), (4.0, 2.95), None)
    assert s.moved_m == pytest.approx(0.5, abs=0.01) and s.plan.length_m < 7.0 and goto.gear_changes(s.plan) == 0


def test_a_click_straight_to_the_side_has_a_heading_too():
    """Codex 2026-12-22: with the spot exactly beside the truck the arc's formula divided by zero."""
    for y in (7.0, -7.0):
        h = goto.easy_heading((3.0, 0.0, 0.0), 3.0, y, 0.3)
        assert abs(math.cos(h) + 1.0) < 1e-9  # half round the circle: facing the other way
    back = goto.easy_heading((0.0, 0.0, 0.0), -3.0, 0.3, 0.3)
    assert math.sin(back) == pytest.approx(math.sin(2.0 * math.atan(-0.1)))  # reversing: as before
    assert math.cos(back) > 0.9


def test_the_looks_settings_are_the_files_and_wrong_ones_are_refused(tmp_path):
    from forklift_core.survey import goto as G

    assert G.look_settings(Path(__file__).parents[3] / "config" / "real" / "goto_look.yaml") == (3, math.radians(1.0))
    f = tmp_path / "goto_look.yaml"
    for text in ("scans: 0\nmap_yaw_step_deg: 1.0", "scans: 3\nmap_yaw_step_deg: 0.1", "scans: 3", "scans: 3.0\nmap_yaw_step_deg: 1"):
        f.write_text("schema: goto_look/1\n" + text)
        with pytest.raises(ValueError, match="goto_look"):
            G.look_settings(f)


def test_a_platform_is_gone_round_and_one_the_truck_stands_at_does_not_hold_it():
    m, drawn = room(), [[3.0, 0.0, 0.0, 0.6, 0.8, 0.1]]
    far = m.round_platforms(drawn, (0.0, 0.0, 0.0), FP, 0.10)
    s = goto.snap_goal(far, FP, PLANNER, (0.0, 0.0, 0.0), (5.5, 0.0), None)
    checker = goto.make_checker((), FP, far.bounds(), far.grid())
    assert s.plan is not None and all(checker.free(tuple(p[:3]), 0.0) for p in s.plan.poses)
    assert max(abs(p[1]) for p in s.plan.poses) > 0.3  # straight on goes over it
    assert (np.asarray(m.data) != np.asarray(far.data)).sum() * RES**2 == pytest.approx(0.7 * 0.9, abs=0.15)
    # its tips 3 cm before it, or over it by a drawing that is off: there is a way off, and the rest of it stays in the way
    for x in (3.0 - 0.3 - 0.03 - FP.front_m, 3.0 - FP.front_m):
        near = m.round_platforms(drawn, (x, 0.0, 0.0), FP, PLANNER.clearance_m)
        s = goto.snap_goal(near, FP, PLANNER, (x, 0.0, 0.0), (0.0, 1.0), None)
        assert s.plan is not None, (x, s.reason)
        g = near.grid()
        assert g.occupied[int((3.29 - g.origin_x_m) / RES), int((0.0 - g.origin_y_m) / RES)]
    assert m.round_platforms([], (0.0, 0.0, 0.0), FP, 0.1) is m


def test_a_short_move_out_of_a_place_goes_where_the_map_has_room():
    """HIL 2026-12-25: backing turned held the nose's corner; straight back and 0.4 m ahead were free."""
    from forklift_core.planning.geometry import Bounds, Footprint
    from forklift_core.planning.grid_collision import OccupancyGrid

    fp, bounds, here = Footprint(1.29, 0.17, 0.36), Bounds(-5, 5, -5, 5), (0.0, 0.0, 0.0)
    occ = np.zeros((200, 200), bool)
    free = OccupancyGrid(-5.0, -5.0, 0.05, occ)
    plan, move = goto.short_move(here, (-1, -1), [], free, fp, bounds, 0.24)
    assert move == (-1, 0, 0.4) and plan.success and plan.poses[-1][0] == pytest.approx(-0.4) and set(plan.directions) == {-1}
    made = []
    while (got := goto.short_move(here, (-1, -1), made, free, fp, bounds, 0.24)) is not None:
        made.append(got[1])
    assert len(made) == len(set(made)) == 12 and made[1] == (-1, 1, 0.4)
    wall = occ.copy()
    wall[:int((5.0 - 0.17 - 0.05) / 0.05)] = True  # right behind
    plan, move = goto.short_move(here, (-1, -1), [], OccupancyGrid(-5.0, -5.0, 0.05, wall), fp, bounds, 0.24)
    assert move == (1, 0, 0.4) and plan.poses[-1][0] == pytest.approx(0.4)
    assert goto.short_move(here, (1, 0), [], OccupancyGrid(-5.0, -5.0, 0.05, ~occ), fp, bounds, 0.24) is None


def test_the_long_way_off_a_wall_is_straight_and_as_long_as_there_is_room():
    m, at = room(), lambda x: (x, 0.0, 0.0)
    ask = lambda x, tried=(): goto.short_move(at(x), (-1, 0), tried, m.grid(), FP, m.bounds(), 0.3, far=True)  # noqa: E731
    west = next(x for x in np.arange(3.0, -9.0, -0.05) if ask(x) is None)  # the rear at the room's end
    assert ask(west + 3.0)[1] == (-1, 0, 1.2) and ask(west + 0.2)[1] == (-1, 0, 0.8)
    assert ask(west + 3.0, [(-1, 0, 1.2)])[1] == (-1, 0, 0.8)


def test_beside_a_wall_a_short_move_bends_a_little_away_from_it_first():
    """HIL 2027-01-01: 1.8 deg to a trailer's wall and 4 cm off it, the way straight back held at its rear corner; the full bends had
    no room for the nose, straight back was held too, and the home drive ended after ten minutes."""
    from forklift_core.planning.geometry import Bounds
    from forklift_core.planning.grid_collision import OccupancyGrid

    here, fp = (4.467, 0.247, -0.031), Footprint(1.29, 0.17, 0.33)
    y = -5.0 + 0.05 * (np.arange(200) + 0.5)
    grid = OccupancyGrid(0.0, -5.0, 0.05, np.broadcast_to((y > 0.65) | (y < -0.65), (160, 200)).copy())
    of = lambda way, seen, made=(): goto.short_move(here, (way, 0), list(made), grid, fp, Bounds(0, 8, -5, 5), 0.65, seen=seen)  # noqa: E731
    plan, move = of(-1, (-0.25, 0.39))
    assert move == (-1, -goto.GENTLE, 0.4) and plan.poses[-1][2] > here[2]  # its nose to the wall, its rear off it
    assert of(-1, (-0.25, -0.39))[1] == (-1, goto.GENTLE, 0.4) and of(1, (1.4, 0.39))[1] == (1, -goto.GENTLE, 0.4)
    # the permit's own band for the steering has straight on in it with that little: the full bend that way before straight
    assert of(-1, (-0.25, 0.39), [move, (-1, -1, 0.4)])[1][:2] == (-1, 0) and of(-1, None)[1] == (-1, 0, 0.4)
    made = []
    while (got := of(-1, (-0.25, 0.39), made)) is not None:
        made.append(got[1])
    assert len(set(made)) == len(made) and {t for _, t, _ in made} >= {0, goto.GENTLE, -goto.GENTLE}


@pytest.mark.parametrize(("gap", "length"), [(0.27, 0.2), (0.11, 0.1), (-0.05, None)])
def test_held_by_a_wall_the_other_way_goes_before_the_held_one_however_short(gap, length):
    """HIL 2027-01-01, a trailer 1.45 m wide: 3 deg to the wall and its rear corner at it, the pallet put down half a metre ahead. The
    0.4 m back were made first, three of them held as the way was, and what had room ahead was never tried: a person called."""
    from forklift_core.planning.geometry import Bounds
    from forklift_core.planning.grid_collision import OccupancyGrid

    here, fp = (4.40, 0.25, -0.055), Footprint(1.29, 0.17, 0.33)
    y, x = -5.0 + 0.05 * (np.arange(200) + 0.5), 0.05 * (np.arange(160) + 0.5)
    grid = OccupancyGrid(0.0, -5.0, 0.05, (np.abs(y) > 0.70)[None, :] | (x > 4.40 + 1.29 + 0.05 + gap)[:, None])
    of = lambda made=(), seen=(-0.24, 0.378): goto.short_move(here, (1, 0), list(made), grid, fp, Bounds(0, 8, -5, 5), 0.3, seen=seen)  # noqa: E731
    move = of()[1]
    assert move == ((1, goto.GENTLE, length) if length else (-1, -goto.GENTLE, 0.4))
    if length:
        assert of([move])[1] == (1, 1, length)
        assert of(seen=None)[1][:1] == (-1,)  # not between walls: the longer first, as ever


def test_a_short_move_ends_where_a_plan_can_begin_and_touches_no_platform():
    """Codex on #1201: the map the plans use leaves out a platform beside the truck, and no scan shows it."""
    from forklift_core.planning.geometry import Bounds, Footprint
    from forklift_core.planning.grid_collision import OccupancyGrid

    fp, bounds, here = Footprint(1.29, 0.17, 0.36), Bounds(-5, 5, -5, 5), (0.0, 0.0, 0.0)
    occ = np.zeros((200, 200), bool)
    free = OccupancyGrid(-5.0, -5.0, 0.05, occ)
    low = [[1.3, 0.62, 0.0, 0.6, 0.4, 0.1]]  # beside the forks' tip, on the left
    made = []
    while (got := goto.short_move(here, (1, 1), made, free, fp, bounds, 0.24, platforms=low)) is not None:
        made.append(got[1])
    assert (1, 1, 0.4) not in made and (-1, -1, 0.4) not in made and (1, 0, 0.4) in made and (1, -1, 0.4) in made
    wall = occ.copy()
    wall[:int((5.0 - 0.17 - 0.45) / 0.05)] = True  # 0.45 m behind: 0.4 m back would leave no room to plan from
    grid = OccupancyGrid(-5.0, -5.0, 0.05, wall)
    assert goto.short_move(here, (-1, 0), [], grid, fp, bounds, 0.24)[1] == (-1, 0, 0.4)
    assert goto.short_move(here, (-1, 0), [], grid, fp, bounds, 0.24, clearance_m=0.12)[1] == (1, 0, 0.4)


def test_a_truck_across_an_aisle_stands_nearer_what_is_behind_it_than_its_half_width():
    """HIL 2026-12-27, the aisle at 1.98 m: the spot was left out for the axle's 0.34 m to the block, and one 10 cm beside it taken."""
    d = np.zeros((200, 200), dtype=np.int8)
    d[:94, :] = 100  # up to y = -0.30 of the grid below
    m = goto.DriveMap(d, (-5.0, -5.0, 0.0), 0.05, (-4.9, 4.9, -4.9, 4.9), "x")
    ask = dict(clearance_m=0.06, extra_m=0.01, plan=lambda *a, **k: types.SimpleNamespace(success=True, length_m=1.0, directions=np.ones(3)))
    usual = goto.snap_goal(m, FP, PLANNER, (0.0, 1.0, math.pi / 2), (1.0, 0.03), math.pi / 2, **ask)
    got = goto.snap_goal(m, FP, PLANNER, (0.0, 1.0, math.pi / 2), (1.0, 0.03), math.pi / 2, reach_m=FP.rear_m, **ask)
    assert usual.reason == "moved" and got.reason == "as_clicked"


def test_a_look_refused_for_a_place_five_centimetres_on_holds_and_one_farther_does_not():
    """Page mock 2026-12-27 (ws1 34241): a wall two cells thick held the look at two places 7 cm apart, 0.99 of it on the walls at
    both; refused for that, the truck was asked about a place 8 m off that 0.72 of it fit."""
    from forklift_core.survey.standing_match import LookMatch

    def refused(rivals, *, reason="ambiguous", shift=0.01, bound=0.6):
        return LookMatch("refused", reason, (-2.247, 0.327, 0.070), (0.011, 0.007, -0.006),
                         {"inlier_fraction": 0.99, "shift_m": shift, "bound_m": bound, "turn_rad": 0.006, "bound_rad": 0.17,
                          "rivals": rivals})

    near, far = [-2.192, 0.29, 0.068], [-1.7, 0.33, 0.07]
    held = goto.one_place(refused([near]))
    assert held.status == "accepted" and held.rear == pytest.approx((-2.236, 0.334, 0.064)) and held.stats["rivals"] == []
    for r in (refused([near, far]), refused([[-2.236, 0.334, 0.2]]), refused([near], reason="degenerate")):
        assert goto.one_place(r) is r
    assert goto.one_place(refused([near], shift=0.7)).reason == "bound"
    assert goto.one_place(None) is None


def _asked(answers):
    """A search that gives the next of ``answers`` ((gear changes, length, the first direction) or a failure's status), and what it was asked with."""
    seen = []

    def plan(start, end, obstacles, footprint, bounds, config, *, deadline=None, **kw):
        seen.append((round(config.curvature_limit_inv_m, 3), None if deadline is None else deadline - time.monotonic()))
        a = answers[len(seen) - 1]
        if isinstance(a, str):
            return types.SimpleNamespace(success=False, status=a)
        return types.SimpleNamespace(success=True, status="success", bend=seen[-1][0], length_m=a[1], directions=np.array([a[2] * (-1) ** k for k in range(a[0] + 1)]))

    return plan, seen


@pytest.mark.parametrize("answers, taken", [
    ([(0, 3.0, 1), (0, 3.0, 1)], 1), ([(1, 3.0, -1), (1, 3.2, -1)], 1), ([(2, 3.0, 1), (1, 3.0, 1)], 1), ([(1, 3.0, 1), (2, 3.0, 1)], 0),
    ([(1, 3.75, 1), (1, 11.01, 1)], 0), ([(1, 3.0, 1), (1, 3.0, -1)], 0),  # Codex q107: three times as long, and off the other way
    ([(0, 3.0, 1), "no_path"], 0), ([(2, 3.0, 1), "timeout"], 0), (["no_path"], 0), (["timeout"], 0)])
def test_a_way_with_bend_to_spare_is_taken_where_it_is_much_the_same_way(answers, taken):
    plan, seen = _asked(answers)
    got = goto.bend_to_spare(plan)(None, None, (), None, None, PlannerConfig(curvature_limit_inv_m=0.3), deadline=time.monotonic() + 5.0)
    assert [k for k, _ in seen] == [0.3, 0.261][:len(answers)]
    want = answers[taken]
    assert got.status == want if isinstance(want, str) else (goto.gear_changes(got), got.length_m, got.bend) == (*want[:2], (0.3, 0.261)[taken])
    assert 4.9 < seen[0][1] <= 5.0 and all(s <= goto.SPARED_TRY_S for _, s in seen[1:])  # the first has all its time


def test_the_way_with_bend_to_spare_is_looked_for_with_no_less_room():
    """Codex q107: between walls the usual search takes less room when it finds no way else; the second came 1.5 cm off a wall for 9 cm."""
    plan, seen = _asked([(1, 3.0, 1)])
    roomy, asked = _asked(["no_path"])
    got = goto.bend_to_spare(plan, roomy)(None, None, (), None, None, PlannerConfig(curvature_limit_inv_m=0.3))
    assert got.bend == 0.3 and len(seen) == len(asked) == 1 and asked[0][0] == 0.261


def test_a_way_through_the_open_leaves_the_tracker_some_of_the_bend(monkeypatch):
    monkeypatch.setattr(goto, "SPARED_TRY_S", 60.0)  # however slow this machine is
    dmap = room()
    cfg = PlannerConfig(curvature_limit_inv_m=0.3, yaw_resolution_rad=goto.GOTO_YAW_BIN_RAD)
    ask = (Pose2D(0.0, -1.0, 0.0), Pose2D(4.5, 0.4, 0.0), (), FP, dmap.bounds(), cfg)
    full = plan_hybrid_astar(*ask, occupancy=dmap.grid())
    got = goto.bend_to_spare(plan_hybrid_astar)(*ask, occupancy=dmap.grid())
    assert got.success and goto.gear_changes(got) <= goto.gear_changes(full)
    assert abs(full.curvatures_inv_m).max() == pytest.approx(0.3) and abs(got.curvatures_inv_m).max() == pytest.approx(0.261)
