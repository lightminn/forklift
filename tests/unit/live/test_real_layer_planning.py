"""docs/design/2026-11-19-real-safety-wiring.md 2 (stage 5a): the planning grid's split of the registered pallet's
returns on the real planner. One scan of the S10-A field with the pallet ahead goes through the real layer into the
assembly's occupancy hooks and ``plan_transport``: without the split the approach straight collides with the face's
returns (placed with their error bound), with it the mission plans, and a separate box beside the approach still
blocks it (Codex 5a impl round 3 P3)."""

import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_assembly import docking_occupancy, scenario_of
from forklift_core.live.real_layer import ManualWorker, RealLayer, RealScan, real_layer_configs
from forklift_core.perception.obstacle_grid import AgeErrorTable, snapshot_to_occupancy
from forklift_core.planning.geometry import Footprint, Rectangle
from forklift_core.planning.pallet_mission import PalletSite, SyntheticMissionGeometry, plan_transport

ROOT = Path(__file__).resolve().parents[3]
LAYER = yaml.safe_load((ROOT / "config/real/obstacle_layer_real.yaml").read_text())
G = SyntheticMissionGeometry()
PAL = (3.0, 0.0, 0.0)
KEY = ("P1", PAL, 0)


def _corners(cx, cy, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * u - s * v, cy + s * u + c * v)
            for u, v in ((length / 2, width / 2), (length / 2, -width / 2), (-length / 2, -width / 2),
                         (-length / 2, width / 2))]


def _raycast(rects, n=720):
    """A LiDAR at the start's rear axle (the map origin) seeing the rectangles' edges."""
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    r = np.full(n, np.inf)
    for k, a in enumerate(ang):
        dx, dy = math.cos(a), math.sin(a)
        for cs in rects:
            for (ax, ay), (bx, by) in zip(cs, cs[1:] + cs[:1]):
                ex, ey = bx - ax, by - ay
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                tt = (ax * ey - ay * ex) / den
                uu = (ax * dy - ay * dx) / den
                if tt > 0.0 and 0.0 <= uu <= 1.0:
                    r[k] = min(r[k], tt)
    return ang, r


def _layer(rects, n=720, looked_past=False, on_points=False):
    age = json.loads((ROOT / LAYER["odometry_age"]).read_text())
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    hall = SimpleNamespace(x_min_m=-1.0, x_max_m=6.0, y_min_m=-2.5, y_max_m=2.5)
    grid, perm = real_layer_configs(LAYER, error_table=table, budget_s=0.1, scan_period_s=0.1, state_delay_s=0.05,
                                    v_scan_mps=0.225, kappa_max_inv_m=1.0, hall=hall)
    body = Footprint(0.35, 0.2, 0.3)
    lay = RealLayer(grid, perm, sensors={"lidar": ((0.0, 0.0, 0.0), True, {"measured": False})}, unloaded=body,
                    loaded=body, body=body, placer=lambda a, b: (0.0, 0.0, 0.0), budget_s=0.1, overdue_end_s=1.0,
                    scan_period_s=0.1, scan_max_age_s=0.35, worker=ManualWorker())
    lay.looked_past, lay.on_points = looked_past, on_points
    # the loop's rectangle (RealLoop._layer_tick): the registered pallet's half sizes (the worker grows them)
    lay.planning_pallet = ((*PAL, G.pallet_depth_m / 2, G.pallet_width_m / 2), KEY)
    ang, r = _raycast(rects, n)
    lay.add_scan(RealScan("lidar", 1.0, 1.1, ang, r, np.ones(len(ang), bool), np.zeros(len(ang), bool),
                          np.full(len(ang), np.inf)), 1.1)
    lay.worker.step()
    lay.install_ready(1.12)
    return lay


def _occupancy(rects, split: bool, on_points: bool = False):
    lay = _layer(rects, on_points=on_points)
    return lay.planning_grid(KEY) if split else snapshot_to_occupancy(lay.snapshot)


def _plan(occ):
    """As the assembly's grid hooks hand it to the planner (RealHooks.grid_kwargs for a mission)."""
    scenario = scenario_of(replace(ra.load_s10a(ROOT / "config/real/s10a.yaml"), check_pallet_pose=PAL))
    target = PalletSite(*PAL)
    return plan_transport(scenario, geometry=G, occupancy=occ, docking_occupancy=docking_occupancy(occ, target, G),
                          pickup_obstacle=Rectangle(PAL[0], PAL[1], G.pallet_depth_m, G.pallet_width_m, PAL[2]))


PALLET = _corners(*PAL, G.pallet_depth_m, G.pallet_width_m)


def test_without_the_split_the_face_returns_block_the_approach():
    plan = _plan(_occupancy([PALLET], split=False))
    assert not plan.success and plan.status.startswith("approach:"), plan.status


def test_with_the_split_the_mission_plans():
    assert _plan(_occupancy([PALLET], split=True)).success


def test_a_box_beside_the_approach_still_blocks_with_the_split():
    box = _corners(2.2, 0.75, 0.0, 0.3, 0.3)
    plan = _plan(_occupancy([PALLET, box], split=True))
    assert not plan.success and plan.status.startswith("approach:"), plan.status


def test_a_narrow_aisles_walls_are_where_the_points_are_for_the_plan_and_for_the_permit():
    """--narrow-aisle: a wall 0.45 m beside stands within a cell of itself, and the pallet's own returns are off the plan."""
    walls = [_corners(1.0, side * 0.55, 0.0, 4.0, 0.2) for side in (1, -1)]

    def nearest(occ, near=(0.5, 2.0)):
        i, j = np.nonzero(occ.occupied)
        x, y = occ.origin_x_m + (i + 0.5) * occ.resolution_m, occ.origin_y_m + (j + 0.5) * occ.resolution_m
        return np.abs(y[(x > near[0]) & (x < near[1])]).min()

    for split in (True, False):
        assert nearest(_occupancy([PALLET, *walls], split)) < 0.35
        assert 0.42 < nearest(_occupancy([PALLET, *walls], split, on_points=True)) < 0.50
    occ = _occupancy([PALLET], True, on_points=True)
    assert not occ.occupied.any() and not occ.near.any()
    assert _occupancy([PALLET], False, on_points=True).occupied.any()


def test_in_a_narrow_aisle_a_pole_seen_and_then_answered_by_no_beam_does_not_become_free():
    """Codex 2026-12-27: the wall's marks gave way 0.5 m round its points, and a pole beside it, a few beams of whose bearings came back
    from nothing for 0.4 s, went with them."""
    from forklift_core.perception.obstacle_grid import FREE, OCCUPIED

    pole, wall = _corners(-0.45, 0.31, 0.0, 0.018, 0.018), _corners(0.0, 0.551, 0.0, 6.0, 0.2)
    lay = _layer([pole, wall], looked_past=True, on_points=True)
    snap = lay.snapshot
    at = tuple(int((v - o) / snap.resolution_m) for v, o in zip((-0.45, 0.31), (snap.origin_x_m, snap.origin_y_m)))
    assert snap.state[at] == OCCUPIED
    ang, r = _raycast([wall], 720)
    r[np.abs(np.arctan2(np.sin(ang - math.atan2(0.31, -0.45)), np.cos(ang - math.atan2(0.31, -0.45)))) < math.radians(4.0)] = np.inf
    for k in range(1, 7):
        t = 1.0 + 0.1 * k
        lay.add_scan(RealScan("lidar", t, t + 0.1, ang, r, np.ones(len(ang), bool), np.zeros(len(ang), bool), np.full(len(ang), np.inf)), t + 0.1)
        lay.worker.step()
        lay.install_ready(t + 0.12)
        snap = lay.snapshot
        assert snap.stamp_s > t and snap.state[at] != FREE, k
    assert snap.state[at[0] + 12, at[1]] == FREE  # 0.6 m along the wall, looked past


def test_in_a_narrow_aisle_no_unseen_row_is_left_before_the_marks_of_a_corner_behind():
    """ws1 33865: standing at (2.533, -0.303, 0.826) the row of cells before the block's face stayed UNKNOWN, 2 cm nearer than what
    was seen, and the truck was stopped there 31 times until its time was over."""
    from forklift_core.perception.obstacle_grid import OCCUPIED, UNKNOWN

    x, y, yaw, width, depth, turn = 2.678, -1.422, 0.826, 1.7714, 1.2, 0.0524  # the block opposite, in the map
    c, s, lidar = math.cos(yaw), math.sin(yaw), 0.21
    dx, dy = x - 2.533, y + 0.303
    snap = _layer([_corners(c * dx + s * dy - lidar, c * dy - s * dx, turn - yaw, width, depth)], n=360, looked_past=True, on_points=True).snapshot
    i, j = np.indices(snap.state.shape)
    u, v = snap.origin_x_m + (i + 0.5) * snap.resolution_m + lidar, snap.origin_y_m + (j + 0.5) * snap.resolution_m
    off = np.hypot(np.maximum(np.maximum(-0.17 - u, u - 1.29), 0.0), np.maximum(np.abs(v) - 0.315, 0.0))  # of the truck's outline
    near = {what: off[(snap.state == what) & (off > 0.0)].min() for what in (UNKNOWN, OCCUPIED)}
    assert near[UNKNOWN] > near[OCCUPIED] + 0.05, near


def test_no_unseen_row_is_left_between_a_wall_and_the_ground_before_it():
    """In an aisle 2.12 m wide, between a wall's marks, given way to the points, and what the layer calls free."""
    from forklift_core.perception.obstacle_grid import FREE, OCCUPIED

    snap = _layer([_corners(1.0, side * 0.95, 0.0, 6.0, 0.2) for side in (1, -1)], looked_past=True, on_points=True).snapshot
    i = [int((x - snap.origin_x_m) / snap.resolution_m) for x in np.arange(0.4, 2.0, 0.05)]
    y = snap.origin_y_m + (np.arange(snap.state.shape[1]) + 0.5) * snap.resolution_m
    assert (snap.state[np.ix_(i, np.abs(y) < 0.78)] == FREE).all() and (snap.state[np.ix_(i, np.abs(np.abs(y) - 0.85) < 0.05)] == OCCUPIED).any()


def test_beside_what_it_marks_the_layer_leaves_nothing_unseen_that_the_beams_went_past():
    """ws1 33704, 33705: the operating truck stood 25 min before one UNKNOWN cell beside the corner of what it saw, the beams, 1 degree
    apart, gone past it to the wall behind; at a pillar's face the same (2026-12-27)."""
    from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, UNKNOWN

    box, wall = _corners(1.0, 0.6, 0.0, 0.4, 0.4), _corners(1.8, 0.0, 0.0, 0.2, 5.0)
    was, now = (_layer([box, wall], n=360, looked_past=on).snapshot for on in (False, True))
    x = was.origin_x_m + (np.arange(was.state.shape[0]) + 0.5) * was.resolution_m
    y = was.origin_y_m + (np.arange(was.state.shape[1]) + 0.5) * was.resolution_m
    changed = was.state != now.state
    assert changed.any() and (was.state[changed] == UNKNOWN).all() and (now.state[changed] == FREE).all()
    assert (now.free_stamp[changed] == 1.0).all()  # the scan's: it grows old as the layer's own
    for beside in (np.ix_((x > 0.65) & (x < 0.8), (y > 0.95) & (y < 1.2)), np.ix_((x > 1.3) & (x < 1.6), (y > -0.6) & (y < 0.0))):
        assert (was.state[beside] == UNKNOWN).any() and not (now.state[beside] == UNKNOWN).any()  # the box's corner, the wall's face
    hidden = np.ix_((x > 1.25) & (x < 1.6), (y > 0.85) & (y < 0.95))  # behind the box
    assert (now.state[hidden] != FREE).all()
    assert (now.state[x > 1.95] != FREE).all()  # behind the wall
    assert ((now.state == OCCUPIED) == (was.state == OCCUPIED)).all()


@pytest.mark.parametrize("n", [360, 397])  # the HIL's beams, the A2M12's in its Standard mode
@pytest.mark.parametrize("wide", [0.03, 0.05])
def test_a_thin_pole_between_two_beams_is_not_free(n, wide):
    """A pole no beam meets, half a metre before a wall: the layer does not know it, and neither do the beams beside it."""
    met = missed = 0
    for x in np.arange(0.6, 4.4, 0.4):
        for k in (0, 3, 4):
            a = (0.05 + k / 8) * 2 * math.pi / n  # from on a beam to between two
            pole, wall = _corners(x * math.cos(a), x * math.sin(a), a, wide, wide), _corners(x + 0.5, 0.0, 0.0, 0.2, 5.0)
            was, now = (_layer([pole, wall], n=n, looked_past=on).snapshot for on in (False, True))
            i, j = int((x * math.cos(a) - now.origin_x_m) / now.resolution_m), int((x * math.sin(a) - now.origin_y_m) / now.resolution_m)
            hit = np.isfinite(_raycast([pole], n)[1]).any()
            met, missed = met + hit, missed + (not hit)
            assert now.state[i, j] == was.state[i, j], (x, k, hit)
    assert met and missed


def _c_layer(c_raw: bool, exempt=None, less=None):
    age = json.loads((ROOT / LAYER["odometry_age"]).read_text())
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    hall = SimpleNamespace(x_min_m=-1.0, x_max_m=6.0, y_min_m=-2.5, y_max_m=2.5)
    grid, perm = real_layer_configs(LAYER, error_table=table, budget_s=0.1, scan_period_s=0.1, state_delay_s=0.05,
                                    v_scan_mps=0.225, kappa_max_inv_m=1.0, hall=hall)
    body = Footprint(0.35, 0.2, 0.3)
    lay = RealLayer(grid, perm, sensors={"lidar": ((0.0, 0.0, 0.0), True, {"measured": False})}, unloaded=body,
                    loaded=body, body=body, placer=lambda a, b: (0.2, -0.1, 0.05), budget_s=0.1, overdue_end_s=1.0,
                    scan_period_s=0.1, scan_max_age_s=0.35, worker=ManualWorker())
    lay.c_raw = c_raw
    lay.scan_less = None if less is None else lambda _a, _b: less
    lay.exempt = exempt
    pallet = _corners(*PAL, G.pallet_depth_m, G.pallet_width_m)
    ang, r = _raycast([pallet])
    lay.add_scan(RealScan("lidar", 1.0, 1.1, ang, r, np.ones(len(ang), bool), np.zeros(len(ang), bool),
                          np.full(len(ang), np.inf)), 1.1)
    lay.worker.step()
    lay.install_ready(1.12)
    return lay


def test_a_c_layer_job_returns_the_raw_snapshot_and_its_placed_scans():
    """10b-3b-1 (plan "sized_for", Codex 3b plan round 3 P2-1): with ``c_raw`` the worker returns the raw
    ``GridSnapshot`` (before the exemption: ``exempt_region`` needs its state and free stamps) and the rear pose in the
    map and age of every scan placed in it, both from the same job as the driving snapshot."""
    region = (PAL[0], PAL[1], G.pallet_depth_m + 0.4, G.pallet_width_m + 0.4, PAL[2])
    lay = _c_layer(True, exempt=region)
    got = lay.installed_c_raw()
    assert got is not None
    raw, rears, planned = got
    assert planned is raw  # no scan placed closer than the table
    assert raw.stamp_s == lay.snapshot.stamp_s and raw.correction == lay.snapshot.correction
    assert raw.occupied.any() and (raw.occupied & ~lay.snapshot.occupied).any()  # the exemption freed raw marks
    assert len(rears) == 1
    x, y, yaw, age = rears[0]
    assert (x, y, yaw) == (0.2, -0.1, 0.05) and abs(age - 0.1) < 1e-9


def test_c_plans_with_the_marks_a_moving_truck_meets():
    """Codex 2026-12-25 P2: planned standing (its scans placed closer), driven with the table's marks."""
    lays = [_c_layer(True), _c_layer(True, less=(0.05, 0.02))]
    (raw, _r, planned), (raw_less, _r, planned_less) = (lay.installed_c_raw() for lay in lays)
    assert raw_less.occupied.sum() < raw.occupied.sum()
    assert (planned_less.occupied == planned.occupied).all()


def test_without_c_raw_the_job_carries_no_raw_snapshot():
    assert _c_layer(False).installed_c_raw() is None


# --- plan 2026-12-17-far-growth-replan: a far wall's growth ------------------------------------------------------
def _leg(occ, drop, near_on=("invalid_goal", "straight_collision")):
    from forklift_core.planning import plan_worker as pw
    from forklift_core.planning.geometry import Bounds, Pose2D
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    scenario = scenario_of(replace(ra.load_s10a(ROOT / "config/real/s10a.yaml"), check_pallet_pose=PAL))
    scenario = replace(scenario, destination=PalletSite(*drop), bounds=Bounds(-1.0, 7.0, -3.0, 3.0))
    return pw._run("leg", {"kind": "transport", "near_on": near_on,
                           "args": (scenario, Pose2D(0.0, 0.0, 0.0), make_transport_planner_config()),
                           "kwargs": {"geometry": G, "occupancy": occ}})


def test_a_drop_beside_a_far_column_is_planned_as_the_column_looks_from_near():
    """Mock day 29773: the pose before the put-down clears the column by 0.45 m, the column seen from 3-4 m is grown
    0.46 m -- five plans said invalid_goal with the pallet on the forks."""
    from forklift_core.planning.pallet_mission import site_poses

    drop = (3.6, -1.2, -math.pi / 2)
    at = site_poses(PalletSite(*drop), G)["predelivery"]
    column = _corners(at.x_m + G.pallet_width_m / 2 + 0.45 + 0.2, at.y_m, 0.0, 0.4, 1.0)
    occ = _occupancy([column], split=True)
    assert occ.near is not None and occ.occupied.any()
    assert not (occ.near & ~occ.occupied).any()  # never more than the grid itself
    assert occ.near.sum() < occ.occupied.sum()
    assert occ.near.any()  # the column is still there
    got = _leg(occ, drop)
    assert got["result"].success and got["near_growth"] in ("invalid_goal", "straight_collision")
    assert not _leg(replace(occ, near=None), drop)["result"].success


def test_a_column_on_the_drop_stays_refused():
    from forklift_core.planning.pallet_mission import site_poses

    drop = (3.6, -1.2, -math.pi / 2)
    at = site_poses(PalletSite(*drop), G)["predelivery"]
    occ = _occupancy([_corners(at.x_m, at.y_m, 0.0, 0.4, 0.4)], split=True)
    assert not _leg(occ, drop)["result"].success


def test_the_docking_grids_near_one_is_without_the_target_too():
    occ = docking_occupancy(_occupancy([PALLET], split=False), PalletSite(*PAL), G)
    assert occ.near is None
    both = _occupancy([PALLET, _corners(4.5, 1.5, 0.0, 0.4, 0.4)], split=True)
    got = docking_occupancy(both, PalletSite(*PAL), G)
    i, j = got.cell_of(PAL[0], PAL[1])
    assert got.near is not None and not got.near[i, j] and got.near.any()


def test_a_withdraw_is_checked_on_the_near_grid_with_the_clearance_then_without():
    from forklift_core.planning.geometry import Bounds, Pose2D
    from forklift_core.planning.grid_collision import OccupancyGrid
    from forklift_core.planning.pallet_mission import withdraw_from_stop

    def column(gap_m):  # beside the load, its near face gap_m off the outline
        cells = np.zeros((200, 200), bool)
        cells[100:110, int(round((5.0 + G.loaded_footprint.half_width_m + gap_m) / 0.05)):] = True
        return cells

    def check(near):
        grid = OccupancyGrid(-5.0, -5.0, 0.05, column(0.0), near=near)
        return withdraw_from_stop(Pose2D(0.0, 0.0, 0.0), 0.7, (), G.loaded_footprint, Bounds(-5.0, 5.0, -5.0, 5.0),
                                  0.10, grid)

    for gap, clearance in ((0.20, 0.10), (0.05, 0.0)):
        plan, evidence = check(column(gap))
        assert plan.success and evidence["near_clearance_m"] == clearance
        assert evidence["near_growth"] == "straight_collision"
    for near in (None, column(0.0)):
        plan, evidence = check(near)
        assert not plan.success and "near_growth" not in evidence and evidence["blocked_samples"] > 0
