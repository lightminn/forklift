"""PR B of docs/plans/2026-12-17-other-pallets-as-obstacles.md: every plan after B's approach -- C's insertion, the
transport, the put-down, the withdraw and the return -- keeps clear of the pallets that are not the target, by what
would really touch, and a refused one names them."""

import math
from dataclasses import replace

import numpy as np
import pytest

from forklift_core.planning import other_pallets as op
from forklift_core.planning import pallet_mission as pm
from forklift_core.planning.geometry import Bounds, Pose2D

GEO = pm.SyntheticMissionGeometry(pallet_depth_m=0.42, pallet_width_m=0.35)
TIP = GEO.axle_to_fork_tip_m
EMPTY = ((TIP - GEO.carriage_limit_m, GEO.unloaded_footprint.rear_m, GEO.unloaded_footprint.half_width_m, 0.0),
         (TIP, 0.0, 0.03, 0.08), (TIP, 0.0, 0.03, -0.08))
PICK, DROP, HOME = pm.PalletSite(3.2, 0.0, 0.0), pm.PalletSite(3.2, 2.6, 0.0), Pose2D(0.0, 0.0, 0.0)
WORLD = pm.TransportScenario(0, HOME, PICK, DROP, (), Bounds(-2.5, 6.0, -3.0, 5.5))
CFG = pm.make_transport_planner_config(curvature_limit_inv_m=0.8)


def pallet(x, y, yaw=0.0, name="other_1", error=0.12, deg=15.0):
    return op.OtherPallet(name, x, y, yaw, 0.42, 0.35, error, deg)


def world(*others):
    return replace(WORLD, others=op.OthersOnRoute(tuple(others), EMPTY)) if others else WORLD


def mission(*others, **kw):
    return pm.plan_transport(world(*others), CFG, geometry=GEO, return_to=HOME, **kw)


def stages(plan):
    load = (*EMPTY, op.load_part(GEO))
    return ((plan.approach, EMPTY), (plan.insert, EMPTY), (plan.extract, load), (plan.transport, load),
            (plan.withdraw, EMPTY), (plan.return_home, EMPTY))


def test_the_load_part_is_the_pallet_where_the_forks_hold_it():
    front, rear, half, lat = op.load_part(GEO)
    assert front + rear == pytest.approx(0.42) and half == pytest.approx(0.175) and lat == 0.0
    assert front == pytest.approx(GEO.inserted_offset_m + 0.21)


def test_without_other_pallets_the_plan_is_the_same():
    a, b = mission(), pm.plan_transport(replace(WORLD, others=op.OthersOnRoute((), EMPTY)), CFG, geometry=GEO,
                                        return_to=HOME)
    for (p, _), (q, _) in zip(stages(a), stages(b)):
        assert np.array_equal(p.poses, q.poses) and p.other_pallets is None is q.other_pallets


@pytest.mark.parametrize("gap", [0.05, 0.15, 0.25, 0.45])
def test_a_pallet_beside_the_target_does_not_refuse_the_insertion(gap):
    """The planner's one wide box refused these (plan section 1); the body stops short of the neighbour's face."""
    beside = pallet(3.2, -(0.35 + gap))
    plan = mission(beside)
    assert plan.success, plan.status
    for p, parts in stages(plan):
        assert op.gaps(p.poses, parts, [beside])["other_1"] > 0.0


def test_the_transport_and_the_return_go_round_one_on_their_way():
    free = mission()
    mid = free.transport.poses[len(free.transport.poses) // 2]
    on_way = pallet(float(mid[0]), float(mid[1]))
    assert op.gaps(free.transport.poses, stages(free)[3][1], [on_way])["other_1"] == 0.0
    plan = mission(on_way)
    assert plan.success, (plan.status, plan.blocking_pallets)
    for p, parts in stages(plan):
        assert op.gaps(p.poses, parts, [on_way])["other_1"] > 0.0


@pytest.mark.parametrize("where,stage", [((3.45, 0.10), "insert"), ((3.2, 2.5), "transport")])
def test_one_in_the_way_is_named_with_the_stage(where, stage):
    plan = mission(pallet(*where, name="P-S10-2"))
    assert not plan.success and plan.status.startswith(stage) and plan.blocking_pallets == ("P-S10-2",)


def test_one_never_in_the_way_is_not_blamed_for_another_failure():
    plan = pm.plan_transport(replace(world(pallet(-1.5, 4.5)), bounds=Bounds(-2.5, 6.0, -3.0, 2.0)), CFG, geometry=GEO,
                             return_to=HOME)
    assert not plan.success and plan.blocking_pallets == ()


def test_a_leg_asked_from_where_the_truck_stands_goes_round_too():
    free = pm.plan_return_leg(WORLD, Pose2D(1.4, 2.6, 0.0), HOME, CFG, geometry=GEO)
    mid = free.poses[len(free.poses) // 2]
    on_way = pallet(float(mid[0]), float(mid[1]))
    got = pm.plan_return_leg(world(on_way), Pose2D(1.4, 2.6, 0.0), HOME, CFG, geometry=GEO)
    assert got.success and op.gaps(got.poses, EMPTY, [on_way])["other_1"] > 0.0
    start = Pose2D(*(float(v) for v in mission().extract.poses[-1]))
    leg = pm.plan_transport_leg(world(pallet(3.2, 2.5)), start, CFG, geometry=GEO)
    assert not leg.success and leg.other_pallets == {"blocking": ["other_1"]}


def test_a_truck_that_already_meets_one_by_the_estimate_may_leave_it_but_not_come_back():
    """The estimate is off, not the truck: refusing would hold it there for good."""
    at = pallet(0.9, 0.36)
    out = np.array([[x, 0.0, 0.0] for x in np.linspace(0.0, -1.5, 40)])
    assert op.judged(out, EMPTY, [at]) == {"at_start": ["other_1"]}
    back = np.vstack([out, out[::-1]])
    assert op.judged(back, EMPTY, [at]) == {"blocking": ["other_1"]}


def test_the_withdraw_from_the_stop_names_one_behind_the_truck():
    start = Pose2D(2.0, 0.0, 0.0)
    args = (start, 0.55, [], GEO.unloaded_footprint, WORLD.bounds, 0.0)
    ok, said = pm.withdraw_from_stop(*args, others=op.OthersOnRoute((pallet(0.5, 0.0),), EMPTY))
    assert ok.success and said == {}
    bad, said = pm.withdraw_from_stop(*args, others=op.OthersOnRoute((pallet(1.4, 0.0),), EMPTY))
    assert not bad.success and said == {"blocking_pallets": ["other_1"]}


def test_a_redrawn_docking_checks_them_too():
    pick = pm.site_poses(PICK, GEO)["prealign"]
    here = Pose2D(pick.x_m + 0.1, pick.y_m, 0.0)
    got, rec = pm.redraw_docking(world(pallet(3.2, -0.45)), here, PICK, CFG, geometry=GEO)
    assert got is not None, rec
    got, rec = pm.redraw_docking(world(pallet(3.45, 0.10)), here, PICK, CFG, geometry=GEO)
    assert got is None and rec["blocking_pallets"] == ["other_1"] and not math.isnan(rec["offsets"]["lateral_m"]
                                                                                     if "lateral_m" in rec["offsets"] else 0.0)
