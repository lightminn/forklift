"""The pallets seen beside the target on B's approach (docs/plans/2026-12-17-other-pallets-as-obstacles.md)."""
import math

import pytest

from forklift_core.planning import b_approach as ba
from forklift_core.planning import other_pallets as op
from forklift_core.planning.geometry import Bounds, Pose2D
from forklift_core.planning.pallet_mission import (PalletSite, SyntheticMissionGeometry, TransportScenario,
                                                   make_transport_planner_config)

D, W = 0.295, 0.455
PARTS = ((0.94, 0.17, 0.36, 0.0), (1.29, 0.0, 0.0275, 0.095), (1.29, 0.0, 0.0275, -0.095))


def pallet(x, y, yaw=0.0, name="B2"):
    return op.OtherPallet(name, x, y, yaw, D, W, error_m=0.12, error_deg=15.0)


def plan(others, start=(-3.5, 0.0, 0.0), bounds=(-6.0, 3.0, -3.0, 3.0)):
    geo = SyntheticMissionGeometry(pallet_depth_m=D, pallet_width_m=W)
    target = PalletSite(0.0, 0.0, 0.0)
    sc = TransportScenario(seed=0, start_rear=Pose2D(*start), pickup=target, destination=PalletSite(2.0, 2.0, 0.0),
                           props=(), bounds=Bounds(*bounds))
    return ba.plan_approach(sc, make_transport_planner_config(), geometry=geo, target_pickup=target,
                            start_rear=Pose2D(*start), c_stop_distance_m=0.9, lens_to_fork_tip_m=0.6, others=others,
                            truck_parts=PARTS if others else None)


def test_the_gap_is_the_real_outlines_not_the_wide_box():
    # between the body's front and the tips, beside the blades: the planner's 0.72 m box would hit it
    beside = pallet(1.15, 0.40)
    clear = op.gaps([(0.0, 0.0, 0.0)], PARTS, [beside])
    assert clear["B2"] == pytest.approx(0.40 - W / 2 - 0.1225, abs=1e-6) and not op.touched(clear)
    assert op.near(clear, [beside]) == ("B2",)
    assert op.touched(op.gaps([(0.0, 0.0, 0.0)], PARTS, [pallet(1.15, 0.30)])) == ("B2",)


def test_a_pallet_between_two_poses_is_met():
    assert op.touched(op.gaps([(0.0, 0.0, 0.0), (3.0, 0.0, 0.0)], PARTS, [pallet(2.0, 0.0)])) == ("B2",)


@pytest.mark.parametrize("gap", [0.05, 0.15, 0.30, 0.60])
def test_a_pallet_beside_the_target_does_not_refuse_b(gap):
    got = plan((pallet(0.0, W + gap),))
    assert got.plan.success and got.other_gaps["B2"] > 0.0 and not got.blocking_pallets


def test_a_pallet_on_the_way_is_driven_around():
    far = {"start": (-7.5, 0.0, 0.0), "bounds": (-9.0, 3.0, -4.0, 4.0)}
    alone, got = plan((), **far), plan((pallet(-4.6, 0.0),), **far)
    assert alone.plan.success and alone.other_gaps is None
    assert got.plan.success and got.other_gaps["B2"] >= 0.05


def test_a_pallet_before_the_target_fails_the_plan_by_name():
    got = plan((pallet(-0.35, 0.0, name="B7"), pallet(0.0, 1.5, name="S9")))
    assert not got.plan.success and got.blocking_pallets == ("B7",)
    assert got.plan.status.startswith("approach:")


def test_a_start_beside_a_pallet_still_leaves():
    got = plan((pallet(-3.0, 0.36 + W / 2 + 0.02),))
    assert got.plan.success and "other_pallet_close" in got.warnings


def test_no_way_at_all_names_nobody():
    got = plan((pallet(0.0, 1.5),), start=(-9.0, 0.0, 0.0))
    assert not got.plan.success and got.blocking_pallets == ()


def test_the_grown_rectangle_holds_the_turned_and_moved_pallet():
    g = pallet(0.0, 0.0).grown
    assert g.length_m / 2 == pytest.approx(0.12 + D / 2 * math.cos(math.radians(15)) + W / 2 * math.sin(math.radians(15)))
