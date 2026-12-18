"""plan_approach_leg (docs/plans/2026-12-18-approach-stop-replan.md): the real approach's stop replan from a pose off
the installed approach to the same approach end, ending on the approach line (straight and forward over the D5 lead)
and refusing a line an obstacle crosses, as plan_transport's approach does."""

import math
from dataclasses import replace

import numpy as np

from forklift_core.planning import Pose2D, Rectangle
from forklift_core.planning import pallet_mission as pm
from forklift_core.planning.path_compare import reverse_within_end

LEAD_M = 0.8 + 0.20  # alignment_straight_m + KNOWN_FRAME_LEAD_M
LINE_M = LEAD_M + 0.01  # the lead retry's straight


def first_plan():
    # the pallet off to the side and turned: an approach that curves in before its straight
    scenario = pm.TransportScenario(0, Pose2D(0.0, 0.0, 0.0), pm.PalletSite(3.6, 1.2, 0.6), pm.PalletSite(0.0, -2.0, math.pi),
                                    (), pm.Bounds(-3.0, 7.0, -4.0, 5.0))
    geometry = pm.SyntheticMissionGeometry()
    config = pm.make_transport_planner_config()
    plan = pm.plan_transport(scenario, config, geometry=geometry)
    assert plan.success
    return scenario, geometry, config, plan


def line_of(end):
    x, y, yaw = (float(v) for v in end)
    return Pose2D(x - LINE_M * math.cos(yaw), y - LINE_M * math.sin(yaw), yaw), Pose2D(x, y, yaw)


def pallet_box(scenario, geometry):
    p = scenario.pickup
    return Rectangle(p.x_m, p.y_m, geometry.pallet_depth_m, geometry.pallet_width_m, p.yaw_rad)


def test_from_a_pose_off_the_approach_it_ends_on_the_same_end_straight_over_the_lead():
    scenario, geometry, config, plan = first_plan()
    poses = plan.approach.poses
    mid = poses[len(poses) // 3]
    start = Pose2D(float(mid[0]) + 0.043, float(mid[1]) - 0.02, float(mid[2]) + 0.058)  # ws1 30116's miss
    line_start, line_end = line_of(poses[-1])
    got = pm.plan_approach_leg(scenario, start, line_start, line_end, config, geometry=geometry,
                               pickup_obstacle=pallet_box(scenario, geometry))
    assert got.success, got.status
    assert np.allclose(got.poses[-1][:2], poses[-1][:2], atol=1e-6)
    assert abs(math.remainder(float(got.poses[-1][2] - poses[-1][2]), math.tau)) < 1e-6
    assert not reverse_within_end(got, LEAD_M)
    along = [(p[0] - line_start.x_m) * math.cos(line_end.yaw_rad) + (p[1] - line_start.y_m) * math.sin(line_end.yaw_rad)
             for p in got.poses]
    side = [-(p[0] - line_start.x_m) * math.sin(line_end.yaw_rad) + (p[1] - line_start.y_m) * math.cos(line_end.yaw_rad)
            for p in got.poses]
    on_line = [abs(s) for a, s in zip(along, side) if a >= 0.0 and a <= LINE_M + 1e-6]
    # every sample of the last LINE_M lies on the approach line (Codex impl r2 P3-4)
    left = np.r_[np.cumsum(np.hypot(*np.diff(got.poses[::-1, :2], axis=0).T))[::-1], 0.0]
    last = [abs(sd) for sd, lm in zip(side, left) if lm <= LINE_M - 1e-6]
    assert on_line and last and max(last) < 1e-6
    assert set(np.asarray(got.directions)[-10:].tolist()) == {1}


def test_an_obstacle_on_the_approach_line_is_refused():
    scenario, geometry, config, plan = first_plan()
    poses = plan.approach.poses
    line_start, line_end = line_of(poses[-1])
    mid_x, mid_y = (line_start.x_m + line_end.x_m) / 2, (line_start.y_m + line_end.y_m) / 2
    box = Rectangle(mid_x, mid_y, 0.2, 0.2, 0.0)
    blocked = replace(scenario, props=tuple(scenario.props) + (pm.PlacedProp(pm.AssetSpec("box", 0.2, 0.2, 0.5), box),))
    start = Pose2D(*(float(v) for v in poses[len(poses) // 3]))
    got = pm.plan_approach_leg(blocked, start, line_start, line_end, config, geometry=geometry,
                               pickup_obstacle=pallet_box(scenario, geometry))
    assert not got.success
