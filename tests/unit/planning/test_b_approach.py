"""Plan docs/plans/2026-12-06-recognition-bc-open.md, 10b-2 "Plan the approach only" and "Range hull": B's straight
rule, the conservative range rectangle and the approach-only planner job."""

import math

import numpy as np
import pytest

from forklift_core.planning import b_approach as ba
from forklift_core.planning.geometry import Bounds, Pose2D
from forklift_core.planning.pallet_mission import PalletSite, SyntheticMissionGeometry, TransportScenario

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


def test_the_target_obstacle_is_the_given_hull():
    hull = ba.range_rectangle((PAL.x_m, PAL.y_m, PAL.yaw_rad), 0.15, 15.0, G.pallet_depth_m, G.pallet_width_m,
                              grow_m=0.6)  # grown into the stand: the straight's end collides
    got = _plan(1.75, pickup_obstacle=hull)
    assert not got.plan.success and got.plan.status.startswith("approach:")
