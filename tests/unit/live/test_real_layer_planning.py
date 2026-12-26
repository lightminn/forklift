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


def _occupancy(rects, split: bool, on_points: bool = False):
    age = json.loads((ROOT / LAYER["odometry_age"]).read_text())
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    hall = SimpleNamespace(x_min_m=-1.0, x_max_m=6.0, y_min_m=-2.5, y_max_m=2.5)
    grid, perm = real_layer_configs(LAYER, error_table=table, budget_s=0.1, scan_period_s=0.1, state_delay_s=0.05,
                                    v_scan_mps=0.225, kappa_max_inv_m=1.0, hall=hall)
    body = Footprint(0.35, 0.2, 0.3)
    lay = RealLayer(grid, perm, sensors={"lidar": ((0.0, 0.0, 0.0), True, {"measured": False})}, unloaded=body,
                    loaded=body, body=body, placer=lambda a, b: (0.0, 0.0, 0.0), budget_s=0.1, overdue_end_s=1.0,
                    scan_period_s=0.1, scan_max_age_s=0.35, worker=ManualWorker())
    lay.on_points = on_points
    # the loop's rectangle (RealLoop._layer_tick): the registered pallet's half sizes (the worker grows them)
    lay.planning_pallet = ((*PAL, G.pallet_depth_m / 2, G.pallet_width_m / 2), KEY)
    ang, r = _raycast(rects)
    lay.add_scan(RealScan("lidar", 1.0, 1.1, ang, r, np.ones(len(ang), bool), np.zeros(len(ang), bool),
                          np.full(len(ang), np.inf)), 1.1)
    lay.worker.step()
    lay.install_ready(1.12)
    if split is None:
        return lay.snapshot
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


def test_beside_a_corner_what_the_beams_went_past_is_free_and_what_it_hides_is_not():
    """ws1 33704, 33705, 33752: the operating truck stood 25 min before one cell 15 cm beside the corner of what it saw. The beams, 1
    degree apart, had gone past it to the wall behind."""
    from forklift_core.perception.point_marks import looked_through

    box, wall = _corners(1.6, 0.4, 0.0, 0.4, 0.4), _corners(3.0, 0.0, 0.0, 0.2, 6.0)
    ang, r = _raycast([box, wall], n=360)
    hit = np.isfinite(r)
    points = np.column_stack((r * np.cos(ang), r * np.sin(ang)))[hit]
    look = [((0.0, 0.0), ang[hit], r[hit])]
    seen = looked_through((80, 80), (0.0, -2.0), 0.05, points, look)
    at = lambda x, y: seen[int(x / 0.05 + 1e-6), int((y + 2.0) / 0.05 + 1e-6)]  # noqa: E731
    assert all(at(x, y) for x in np.arange(1.375, 1.8, 0.05) for y in np.arange(-0.225, 0.125, 0.05))  # beside its near corner
    assert all(at(2.775, y) for y in np.arange(-1.375, 0.2, 0.05))  # before the wall, between the beams too
    assert not any(at(x, 0.425) for x in np.arange(1.475, 2.7, 0.05))  # in the box and behind it
    assert not at(3.225, -1.0)  # behind the wall
    few = [((0.0, 0.0), ang[hit][::8], r[hit][::8])]  # beams 8 degrees apart say nothing of what is between them
    assert not looked_through((80, 80), (0.0, -2.0), 0.05, points, few).any()


def test_no_unseen_row_is_left_between_a_wall_and_the_ground_before_it():
    """In an aisle 2.12 m wide, between a wall's marks, given way to the points, and what the layer calls free."""
    from forklift_core.perception.obstacle_grid import FREE, OCCUPIED

    snap = _occupancy([_corners(1.0, side * 0.95, 0.0, 6.0, 0.2) for side in (1, -1)], None, on_points=True)
    i = [int((x - snap.origin_x_m) / snap.resolution_m) for x in np.arange(0.4, 2.0, 0.05)]
    y = snap.origin_y_m + (np.arange(snap.state.shape[1]) + 0.5) * snap.resolution_m
    assert (snap.state[np.ix_(i, np.abs(y) < 0.78)] == FREE).all() and (snap.state[np.ix_(i, np.abs(np.abs(y) - 0.85) < 0.05)] == OCCUPIED).any()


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
