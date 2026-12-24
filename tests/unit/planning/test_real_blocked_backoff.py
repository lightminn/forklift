"""The real 8.1 blocked return replan's start backoff (docs/plans/2026-12-11-real-blocked-escape.md D2/D3): the HIL run
that stalled (ws1 job 27494) stood at rear (1.837, 0.317, 0.212) with the fixed obstacle's return marked one cell from
the body. The return search's start is invalid at the planner clearance; the existing backoff finds no straight at that
clearance but does with ``backoff_straight_clearance_m`` 0 -- the straight only must not touch, its end and the return
after it keep the planner's own clearance. The grid is rebuilt here from the HIL scene's exact synthetic scan at the
stall pose and the run's layer configuration, plus the cell the run's record names as the stopping arc's blocked cell
(``motion_hold`` arc_cells [96, 89] = (2.825, 0.975)): one scan at the stall pose alone does not mark it, the run's
scans on the way in did."""

import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from forklift_core.live import synthetic_sources as ss
from forklift_core.live.real_layer import real_layer_configs
from forklift_core.perception.obstacle_grid import OCCUPIED, AgeErrorTable, ObstacleGrid, ObstacleScan
from forklift_core.planning import Footprint, Pose2D
from forklift_core.planning import pallet_mission as pm
from forklift_core.planning.grid_collision import OccupancyGrid, make_checker
from forklift_core.planning.pallet_mission import Bounds, PalletSite, SyntheticMissionGeometry, TransportScenario

REPO = Path(__file__).resolve().parents[3]
STALL = (1.8374441660335499, 0.31719865965753685, 0.21195663014942442)  # 27494's rear pose from 405 s
RECORDED_CELL = (2.825, 0.975)  # 27494's motion_hold arc_cells [96, 89] (the 5 cm layer grid from (-2.0, -3.5))
# HIL 2026-12-17: the run that came home (ws1 29297) stood at the first and recorded advice 0.57 m; 29283 and 29297's
# other transport stood farther ahead of the box and every replan ended invalid_start under the 0.60 m cap. The layer
# grows a mark with its scan's age: at AGED_S the first gives the recorded 0.57 m and the recorded cell by itself, the
# others 0.71 and 0.80 m (29297's is past 0.60 m at every age, 29283's only from about 0.25 s).
HOME_STAND = (1.8769255546206358, 0.3294634692076155, 0.20923551239239796)
FAR_STANDS = ((2.06029704828112, 0.33437510988363983, 0.24911999057529788),
              (2.144436289356169, 0.36674651632273275, 0.23114384766933285))
AGED_S = 0.31
RUN_DELAY_S = 0.05 + 0.10  # the STATE's delay, and the second revolution the runs' layer counted (until 2026-12-24)
BOX = (2.6, 1.4, 0.3, 0.2, 0.0)  # config/real/s10a_hil.yaml hil.obstacles[0]
FOOTPRINT = Footprint(1.29, 0.17, 0.36)
BOUNDS = Bounds(-1.0, 6.0, -2.5, 2.5)
CURVATURE = 0.3616  # the AUTO command curvature cap of config/real/vehicle.yaml
GEOMETRY = SyntheticMissionGeometry(unloaded_footprint=FOOTPRINT, alignment_straight_m=2.1, delivery_straight_m=1.5,
                                    withdrawal_m=0.55, carriage_limit_m=0.346, insertion_reserve_m=0.016)


def stall_occupancy(with_box: bool = True, start=STALL, age_s: float = 0.05) -> OccupancyGrid:
    layer = yaml.safe_load((REPO / "config/real/obstacle_layer_real.yaml").read_text())
    t = json.loads((REPO / "config/obstacle_odometry_age_team_spec.json").read_text())
    table = AgeErrorTable(tuple(t["ages_s"]), tuple(t["position_max_m"]), tuple(t["yaw_max_rad"]))
    hall = SimpleNamespace(x_min_m=-2.0, x_max_m=7.0, y_min_m=-3.5, y_max_m=3.5)
    # the HIL run's layer: max_speed 0.15 (v_scan 1.5x), ``RUN_DELAY_S``
    g, _ = real_layer_configs(layer, error_table=table, budget_s=0.1, scan_period_s=0.10, state_delay_s=RUN_DELAY_S,
                              v_scan_mps=0.225, kappa_max_inv_m=CURVATURE, hall=hall)
    scan = ss.SyntheticScan.__new__(ss.SyntheticScan)
    scan.odom_pose, scan.mount, scan.sensor = (lambda: start), (0.22, 0.0, 0.0), "lidar"
    scan._boxes = [BOX] if with_box else []
    rs = scan._cast(0, 0)
    grid = ObstacleGrid(g)
    for i in range(4):
        grid.add_scan(ObstacleScan(10.0 + 0.1 * i, "lidar", start, (0.22, 0.0, 0.0), np.asarray(rs.angles_rad),
                                   np.asarray(rs.ranges_m), np.zeros(len(rs.ranges_m), bool), True,
                                   (1.29, 0.17, 0.36)))
    snap = grid.snapshot(10.3 + age_s, (0.0, 0.0, 0.0))
    occupied = snap.state == OCCUPIED
    if with_box:
        i, j = (int(math.floor((RECORDED_CELL[0] - snap.origin_x_m) / snap.resolution_m)),
                int(math.floor((RECORDED_CELL[1] - snap.origin_y_m) / snap.resolution_m)))
        assert (i, j) == (96, 89)
        occupied[i, j] = True
    return OccupancyGrid(snap.origin_x_m, snap.origin_y_m, snap.resolution_m, occupied)


@pytest.fixture(scope="module")
def occ():
    return stall_occupancy()


def scenario() -> TransportScenario:
    return TransportScenario(seed=0, start_rear=Pose2D(0.0, 0.0, 0.0), pickup=PalletSite(2.6, 0.0, 0.0),
                             destination=PalletSite(4.0, -1.5, -1.5708), props=(), bounds=BOUNDS)


def test_the_stall_start_is_invalid_at_the_planner_clearance_and_clear_of_contact(occ):
    checker = make_checker([], FOOTPRINT, BOUNDS, occ)
    assert not checker.free(STALL, 0.10) and checker.free(STALL, 0.0)
    assert make_checker([], FOOTPRINT, BOUNDS, stall_occupancy(with_box=False)).free(STALL, 0.10)


@pytest.mark.parametrize("straight", [0.10, 0.05, 0.0])
def test_only_a_contact_checked_straight_backs_off_the_stall(occ, straight):
    got = pm.return_start_backoff(Pose2D(*STALL), [], FOOTPRINT, BOUNDS, 0.10, [], straight, 0.60, occupancy=occ)
    assert (got["status"] == "prefix") == (straight == 0.0)
    if straight == 0.0:
        assert 0.0 < got["advice_m"] < got["length_m"] <= 0.60


def operating_limit_m() -> float:
    from forklift_core.live import real_run
    return real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)["real_blocked_backoff_m"]


def plan(occ, start=STALL, **kw):
    cfg = pm.make_transport_planner_config(curvature_limit_inv_m=CURVATURE)
    return pm.plan_return_leg(scenario(), Pose2D(*start), Pose2D(0.0, 0.0, 0.0), cfg, geometry=GEOMETRY,
                              occupancy=occ, **kw)


def test_the_blocked_return_from_the_stall_backs_off_then_keeps_the_planner_clearance(occ):
    assert plan(occ).status == "invalid_start"
    assert plan(occ, return_start_backoff_m=0.60).status == "invalid_start"  # the straight at the planner clearance
    got = plan(occ, return_start_backoff_m=0.60, backoff_straight_clearance_m=0.0)
    assert got.success and got.start_backoff["status"] == "prefix"
    length = got.start_backoff["length_m"]
    poses = np.asarray(got.poses, dtype=float)
    checker = make_checker(pm.leg_obstacles("return", scenario(), GEOMETRY)[0], FOOTPRINT, BOUNDS, occ)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(poses[:, :2], axis=0).T))])
    after = poses[s >= length + 1e-6]
    assert len(after) and all(checker.free(tuple(p), 0.10) for p in after)  # past the prefix: the planner clearance
    assert all(checker.free(tuple(p), 0.0) for p in poses)  # the whole path: no contact


def test_none_keeps_the_planner_clearance_on_the_straight():
    occ_ = stall_occupancy()
    a = plan(occ_, return_start_backoff_m=0.60)
    b = plan(occ_, return_start_backoff_m=0.60, backoff_straight_clearance_m=None)
    assert a.status == b.status and a.start_backoff == b.start_backoff


def test_the_aged_layer_gives_the_distance_the_run_recorded():
    got = plan(stall_occupancy(start=HOME_STAND, age_s=AGED_S), HOME_STAND, return_start_backoff_m=0.60, backoff_straight_clearance_m=0.0)
    assert got.success and got.start_backoff["advice_m"] == pytest.approx(0.57)


@pytest.mark.parametrize("start", FAR_STANDS)
def test_a_stand_farther_ahead_of_the_box_backs_off_within_the_operating_limit(start):
    """HIL 2026-12-17: these stands need 0.71 and 0.80 m, so the 0.60 m cap left every replan invalid_start."""
    occ_ = stall_occupancy(start=start, age_s=AGED_S)
    old = plan(occ_, start, return_start_backoff_m=0.60, backoff_straight_clearance_m=0.0)
    assert old.status == "invalid_start" and old.start_backoff["status"] == "unmet:no_advice"
    got = plan(occ_, start, return_start_backoff_m=operating_limit_m(), backoff_straight_clearance_m=0.0)
    assert got.success and 0.60 < got.start_backoff["advice_m"] < got.start_backoff["length_m"] <= operating_limit_m()
    poses = np.asarray(got.poses, dtype=float)
    checker = make_checker(pm.leg_obstacles("return", scenario(), GEOMETRY)[0], FOOTPRINT, BOUNDS, occ_)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(poses[:, :2], axis=0).T))])
    assert all(checker.free(tuple(p), 0.10) for p in poses[s >= got.start_backoff["length_m"] + 1e-6])
    assert all(checker.free(tuple(p), 0.0) for p in poses)


def test_a_stand_the_old_limit_freed_keeps_its_prefix():
    """Codex 2026-12-17: 1 cm more of pad turned this return (reverse all the way, 1.96 m) into a 4.46 m one with two
    direction changes; a return the 0.60 m limit gives stays that plan."""
    start = (1.93, 0.34002, 0.195)
    occ_ = stall_occupancy(start=start, age_s=AGED_S)
    a, b = (plan(occ_, start, return_start_backoff_m=m, backoff_straight_clearance_m=0.0)
            for m in (0.60, operating_limit_m()))
    assert a.success and b.success and 0.57 < a.start_backoff["advice_m"] <= 0.59
    assert b.start_backoff["length_m"] == a.start_backoff["length_m"] == 0.60
    assert np.array_equal(a.poses, b.poses) and np.array_equal(a.directions, b.directions)


def test_a_cut_prefix_with_no_return_from_its_end_is_taken_uncut():
    """Codex 2026-12-17: clear at 0.59 m, but no path from the 0.60 m cut; the uncut 0.62 m prefix comes home."""
    start = (1.8955, 0.3334, 0.209)
    occ_ = stall_occupancy(start=start, age_s=AGED_S)
    old = plan(occ_, start, return_start_backoff_m=0.60, backoff_straight_clearance_m=0.0)
    assert not old.success and old.start_backoff["status"].startswith("unmet:search_")
    got = plan(occ_, start, return_start_backoff_m=operating_limit_m(), backoff_straight_clearance_m=0.0)
    assert got.success and got.start_backoff["length_m"] == pytest.approx(0.62)
    status, _, zero_ticks = drive_home(got, start, 0.0, occ_.occupied)
    assert status == "arrived" and zero_ticks == 0


@pytest.mark.parametrize("start", FAR_STANDS)
def test_the_longer_backoff_is_driven_home_under_the_permission(start):
    """From the steering the backoff's standing steer leaves (0, section 8), the cells at the stand held all the way."""
    occ_ = stall_occupancy(start=start, age_s=AGED_S)
    got = plan(occ_, start, return_start_backoff_m=operating_limit_m(), backoff_straight_clearance_m=0.0)
    status, progress, zero_ticks = drive_home(got, start, 0.0, occ_.occupied)
    assert status == "arrived" and progress > got.start_backoff["length_m"] and zero_ticks == 0


def test_the_installed_return_drives_off_the_stall_under_the_permission(occ):
    """The lead's deterministic check (2026-12-11): from the stall pose, steering where it stood (-0.232 rad), the installed
    return -- the 0.35 m backoff straight then the search -- is followed home with the real permission on the grid it
    builds from a synthetic scan every 0.1 s, the recorded cell held occupied throughout (the worst case). The command
    is the tracker's speed capped by the permission's limit at the measured curvature, ramped at 0.3 m/s^2; the
    curvature moves at the steering rate (1 rad/s over the 0.66 m wheelbase). The run arrives and the permission never
    holds the output at zero, so no blocked need would open again on the way."""
    got = plan(occ, return_start_backoff_m=0.60, backoff_straight_clearance_m=0.0)
    assert got.success and got.start_backoff["length_m"] == pytest.approx(0.35)
    held = np.zeros((180, 140), bool)
    held[96, 89] = True  # the recorded cell, held
    status, progress, zero_ticks = drive_home(got, STALL, math.tan(-0.232) / 0.66, held)
    assert status == "arrived" and progress > got.start_backoff["length_m"]
    assert zero_ticks == 0


def drive_home(got, start, kappa, held):
    """The return followed as the test above says, the ``held`` cells occupied throughout: (status, progress, ticks the
    permission held a moving command at zero)."""
    from dataclasses import replace

    from forklift_core.control.drive_permission import DrivePermission
    from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig

    layer = yaml.safe_load((REPO / "config/real/obstacle_layer_real.yaml").read_text())
    tb = json.loads((REPO / "config/obstacle_odometry_age_team_spec.json").read_text())
    table = AgeErrorTable(tuple(tb["ages_s"]), tuple(tb["position_max_m"]), tuple(tb["yaw_max_rad"]))
    hall = SimpleNamespace(x_min_m=-2.0, x_max_m=7.0, y_min_m=-3.5, y_max_m=3.5)
    gcfg, pcfg = real_layer_configs(layer, error_table=table, budget_s=0.1, scan_period_s=0.10, state_delay_s=RUN_DELAY_S,
                                    v_scan_mps=0.225, kappa_max_inv_m=CURVATURE, hall=hall)
    perm, grid = DrivePermission(pcfg), ObstacleGrid(gcfg)

    def cast(pose, ts):
        scan = ss.SyntheticScan.__new__(ss.SyntheticScan)
        scan.odom_pose, scan.mount, scan.sensor, scan._boxes = (lambda: tuple(pose)), (0.22, 0.0, 0.0), "lidar", [BOX]
        rs = scan._cast(0, 0)
        grid.add_scan(ObstacleScan(ts, "lidar", tuple(pose), (0.22, 0.0, 0.0), np.asarray(rs.angles_rad),
                                   np.asarray(rs.ranges_m), np.zeros(len(rs.ranges_m), bool), True,
                                   (1.29, 0.17, 0.36)))

    def snapshot(ts):
        snap = grid.snapshot(ts, (0.0, 0.0, 0.0))
        state = np.array(snap.state, copy=True)
        assert state.shape == held.shape
        state[held] = OCCUPIED
        return replace(snap, state=state)

    tracker = RearAxlePathTracker(got.poses, got.directions, got.curvatures_inv_m,
                                  TrackerConfig(cruise_speed_mps=0.12, max_curvature_inv_m=CURVATURE,
                                                max_acceleration_mps2=0.3))
    pose, v, dt, now = np.array(start, dtype=float), 0.0, 0.02, 10.0
    for k in range(4):
        cast(pose, now - 0.4 + 0.1 * k)
    zero_ticks, status = 0, None
    for step in range(int(120 / dt)):
        if step % 5 == 0:
            cast(pose, now)
            leg, d = tracker.leg_ahead()
            perm.update(snapshot(now), leg, FOOTPRINT, FOOTPRINT, current_pose=tuple(pose), direction=int(d))
        cmd = tracker.update(pose, v, dt)
        status = cmd.status
        if status in ("arrived", "failed"):
            break
        d = 1 if cmd.speed_mps > 0 else (-1 if cmd.speed_mps < 0 else tracker.leg_ahead()[1])
        allowed, _ = perm.allowed_speed(now, {"lidar": now}, current_pose=tuple(pose), curvature_inv_m=kappa,
                                        direction=int(d), footprint=FOOTPRINT, own_footprint=FOOTPRINT,
                                        speed_cap_mps=max(abs(cmd.speed_mps), abs(v)))
        zero_ticks += int(allowed <= 0.0 and cmd.speed_mps != 0.0)
        want = math.copysign(min(abs(cmd.speed_mps), allowed), cmd.speed_mps) if cmd.speed_mps else 0.0
        v += max(-0.3 * dt, min(0.3 * dt, want - v))
        kappa += max(-dt / 0.66, min(dt / 0.66, cmd.curvature_inv_m - kappa))
        pose = pose + np.array([v * math.cos(pose[2]) * dt, v * math.sin(pose[2]) * dt, v * kappa * dt])
        perm.advance(v * dt)
        now += dt
    return status, tracker.progress_m(), zero_ticks


def walled(*rects) -> OccupancyGrid:
    """The stall's own grid without the box, and the cells of ``rects`` (x0, x1, y0, y1)."""
    free = stall_occupancy(with_box=False)
    occupied = np.zeros_like(free.occupied)
    for x0, x1, y0, y1 in rects:
        (i0, j0), (i1, j1) = free.cell_of(x0, y0), free.cell_of(x1, y1)
        occupied[i0:i1 + 1, j0:j1 + 1] = True
    return OccupancyGrid(free.origin_x_m, free.origin_y_m, free.resolution_m, occupied)


@pytest.mark.parametrize("kind", ["near", "behind"])
def test_a_backoff_not_found_says_what_is_in_the_way(kind):
    """Lead 2026-12-17: an operator sees why the truck stands -- a wall alongside for the whole limit, or one behind."""
    start = (2.0, 0.0, 0.0)
    side = (0.0, 4.0, 0.41, 0.44)  # inside the planner clearance, clear of the body itself
    occ_ = walled(side) if kind == "near" else walled(side, (1.0, 1.04, -0.2, 0.2))
    got = plan(occ_, start, return_start_backoff_m=1.20, backoff_straight_clearance_m=0.0)
    assert not got.success and got.start_backoff["status"] == "unmet:no_advice"
    by = got.start_backoff["blocked_by"]
    assert by["kind"] == kind and by["cells_xy"]
    if kind == "near":
        assert by["at_m"] == pytest.approx(1.20) and all(0.40 < y < 0.45 for _, y in by["cells_xy"])
    else:
        assert 0.7 < by["at_m"] < 0.85 and all(abs(x - 1.025) < 0.06 for x, _ in by["cells_xy"])
    if kind == "near":  # off a sample of the straight's own check, and still alongside (Codex 2026-12-17)
        by = plan(occ_, (2.0, 0.0201, 0.0), return_start_backoff_m=1.20,
                  backoff_straight_clearance_m=0.0).start_backoff["blocked_by"]
        assert by["kind"] == "near" and by["cells_xy"]
    else:  # one ahead the truck already meets is not behind it (Codex 2026-12-17)
        by = plan(walled(side, (3.25, 3.29, -0.05, 0.0)), start, return_start_backoff_m=1.20,
                  backoff_straight_clearance_m=0.0).start_backoff["blocked_by"]
        assert (by["kind"], by["at_m"]) == ("here", 0.0) and by["cells_xy"][0][0] > 3.0
    # the limits the other callers pass carry the record as before
    old = plan(occ_, start, return_start_backoff_m=0.60, backoff_straight_clearance_m=0.0)
    assert "blocked_by" not in old.start_backoff
