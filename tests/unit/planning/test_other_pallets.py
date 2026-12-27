"""The pallets seen beside the target on B's approach (docs/plans/2026-12-17-other-pallets-as-obstacles.md)."""
import math
import time

import numpy as np
import pytest

from forklift_core.planning import b_approach as ba
from forklift_core.planning import other_pallets as op
from forklift_core.planning import pallet_mission as pm
from forklift_core.planning.geometry import Bounds, Pose2D
from forklift_core.planning.hybrid_astar import PlanResult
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
    assert op.near([(0.0, 0.0, 0.0)], PARTS, [beside]) == ("B2",)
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


def test_a_corner_that_swings_through_between_two_poses_is_a_touch():
    # turning on the spot by 20 deg: at neither end nor, 1 deg apart, between them is it a matter of luck
    a, b = (0.0, 0.0, -math.radians(10)), (0.0, 0.0, math.radians(10))
    part = (1.29, 0.0, 0.02, 0.0)
    tip = pallet(1.29 + D / 2 - 0.002, 0.0)
    ends = [op.part_gap([p], part, tip.rectangle) for p in (a, b)]
    assert min(ends) > 0.005 and op.part_gap([a, b], part, tip.rectangle) == 0.0
    away = pallet(1.29 + D / 2 + 0.01, 0.0)
    assert op.part_gap([a, b], part, away.rectangle) > 0.0


def test_the_pose_between_is_on_the_arc():
    def at(s):
        return math.sin(0.5 * s) / 0.5, (1 - math.cos(0.5 * s)) / 0.5, 0.5 * s

    for s in (0.8, -0.8):
        assert op._between(at(0.0), at(s), 0.25) == pytest.approx(at(s / 4))  # noqa: SLF001
        assert op._travel(at(0.0), at(s), 0.0) == pytest.approx(0.8)  # noqa: SLF001


def test_a_corner_between_the_planners_poses_refuses_it(monkeypatch):
    """Codex round 2 P1-2: a body corner meets it on the turn; a way that passes is clear between its poses too."""
    from dataclasses import replace

    monkeypatch.setattr(op, "DETOUR_S", 3.0)
    start = Pose2D(-3.24957184, 0.05438860, -0.2)
    geo = SyntheticMissionGeometry(pallet_depth_m=D, pallet_width_m=W)
    target = PalletSite(0.0, 0.0, 0.0)
    sc = TransportScenario(seed=0, start_rear=start, pickup=target, destination=PalletSite(2.0, 2.0, 0.0), props=(),
                           bounds=Bounds(-6.0, 3.0, -3.0, 3.0))
    other = pallet(-1.6310544, -0.5896066, -0.003333333)
    parts = ((0.944, *PARTS[0][1:]), *PARTS[1:])
    got = ba.plan_approach(sc, replace(make_transport_planner_config(), curvature_limit_inv_m=0.3665), geometry=geo,
                           target_pickup=target, start_rear=start, c_stop_distance_m=0.8, lens_to_fork_tip_m=0.33,
                           others=(other,), truck_parts=parts)
    if got.plan.success:  # another way round is as good
        fine = [op._between(a, b, f / 50) for a, b in zip(got.plan.approach.poses, got.plan.approach.poses[1:])  # noqa: SLF001
                for f in range(51)]
        assert min(op.part_gap([p], q, other.rectangle) for p in fine for q in parts) > 0.0
    else:
        assert got.blocking_pallets == ("B2",)


def test_a_pallet_beside_the_start_does_not_open_the_way_through_another():
    got = plan((pallet(-7.0, 0.6075, name="near"), pallet(-4.6, 0.0, name="block")), start=(-7.5, 0.0, 0.0),
               bounds=(-9.0, 3.0, -4.0, 4.0))
    assert got.plan.success and got.other_gaps["near"] > 0.0 and got.other_gaps["block"] > 0.1


def test_the_searchs_own_margin_decides_what_stands_too_near_its_ends(monkeypatch):
    """Codex round 3 P2-1: 80 mm off along both axes is 113 mm away, and inside the search's 100 mm all the same."""
    monkeypatch.setattr(op, "DETOUR_S", 6.0)
    got = plan((pallet(-2.935, 0.6675, name="near"), pallet(-4.6, 0.0, name="block")), start=(-7.5, 0.0, 0.0),
               bounds=(-9.0, 3.0, -4.0, 4.0))
    assert got.plan.success and min(got.other_gaps.values()) > 0.05


def test_a_straight_is_judged_the_same_however_it_is_cut():
    """Codex round 3 P2-2."""
    path = [(x, 0.0, 0.0) for x in (-2.0, -1.7, -1.2)]
    o = pallet(-1.10, 0.36 + W / 2 + 0.00119)
    assert op.gaps(path, PARTS, [o])["B2"] == pytest.approx(0.00119, abs=1e-9)
    assert op.gaps([path[0], path[-1]], PARTS, [o])["B2"] == pytest.approx(0.00119, abs=1e-9)
    s = math.radians(37)
    turn = [(x * math.cos(s), x * math.sin(s), s) for x in (0.0, 1.0)]
    assert op.part_gap(turn, PARTS[1], pallet(2.0, 1.2).rectangle) == pytest.approx(min(
        op.part_gap([(x * math.cos(s), x * math.sin(s), s)], PARTS[1], pallet(2.0, 1.2).rectangle)
        for x in (i / 500 for i in range(501))), abs=1e-4)


@pytest.mark.parametrize("shift", [0.0, 0.02, 0.1, 0.37])
def test_exactly_touching_is_a_touch_wherever_the_map_starts(shift):
    """Codex round 4 P2-1."""
    path = [(shift, 0.0, 0.0), (shift + 0.5, 0.0, 0.0)]
    assert op.touched(op.gaps(path, PARTS, [pallet(shift + 0.5 + 1.29 + D / 2, 0.0)])) == ("B2",)


def test_a_turn_within_the_error_is_warned_of():
    got = plan((pallet(-0.47, 0.48),))
    assert got.plan.success and got.other_gaps["B2"] > 0.12 and "other_pallet_close" in got.warnings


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


@pytest.mark.parametrize("own_s, first", [(None, "limit"), (5.0, "own"), (500.0, "limit")])
def test_a_way_round_is_told_as_one_whichever_time_ends_first(own_s, first):
    now = time.monotonic()
    limit = op.WayLimit(now + 60.0)
    got = op.sooner(None if own_s is None else now + own_s, limit)
    assert isinstance(got, op.WayLimit)
    assert got.now() == pytest.approx(now + (60.0 if first == "limit" else own_s))
    got.given_s += 1000.0  # time given back never goes past the caller's own
    assert got.now() <= (math.inf if own_s is None else now + own_s) + 1e-6


@pytest.mark.parametrize("plain", ["found", "none", "goal_collision"])
def test_a_way_round_is_joined_with_gear_changes_only_after_the_plain_search(monkeypatch, plain):
    seen = []

    def planned(start, goal, obstacles, footprint, bounds, config, deadline=None, **kw):
        seen.append((config.goal_connection, config.rs_min_segment_m, deadline))
        status = {"none": "timeout"}.get(plain, plain)
        return PlanResult(plain == "found", status, np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)

    monkeypatch.setattr(pm, "plan_hybrid_astar", planned)
    config = make_transport_planner_config()
    args = (Pose2D(0, 0, 0), Pose2D(3, 0, 0), [], SyntheticMissionGeometry().unloaded_footprint, Bounds(-5, 5, -5, 5), config)
    pm._search(*args)
    pm._search(*args, deadline=time.monotonic() + 60.0)
    assert {c for c, _, _ in seen} == {"dubins"}  # no other pallet to go round: as before
    seen.clear()
    now = time.monotonic()
    pm._search(*args, deadline=op.WayLimit(now + 45.0))
    assert [c for c, _, _ in seen] == ["dubins"] + ["reeds_shepp"] * (plain == "none")
    assert seen[0][2] == pytest.approx(now + 15.0, abs=1.0)  # a third of its time, 20 s at most
    if plain == "none":
        assert seen[1][1] == 0.25 and seen[1][2] == pytest.approx(now + 45.0)


def test_a_check_of_one_step_tries_the_gear_changes_too_before_it_says_there_is_no_way(monkeypatch):
    """The map screen's check (``ladder_steps`` 1) ended with the plain look's one step: a place with a way round was
    called blocked as soon as that look had the time to end (lead 2026-12-27, in place of 2026-12-25's)."""
    seen = []

    def planned(start, goal, obstacles, footprint, bounds, config, **kw):
        seen.append(config.goal_connection)
        return PlanResult(False, "no_path", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 5)

    monkeypatch.setattr(pm, "plan_hybrid_astar", planned)
    config = make_transport_planner_config(ladder_steps=1)
    got = pm._search(Pose2D(0, 0, 0), Pose2D(3, 0, 0), [], SyntheticMissionGeometry().unloaded_footprint, Bounds(-5, 5, -5, 5),
                     config, deadline=op.WayLimit(time.monotonic() + 45.0))
    assert got.status == pm.LADDER_STOPPED and seen == ["dubins", "reeds_shepp"]  # one step of each


def test_the_plain_searchs_try_with_steering_room_takes_none_of_the_ways_time(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])

    def rung(start, goal, obstacles, footprint, bounds, config, occupancy, deadline):
        clock[0] += 7.0
        return none, {"adopted": False, "wall_s": 7.0}

    none = PlanResult(False, "no_path", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 5)
    monkeypatch.setattr(pm, "_margin_rung", rung)
    monkeypatch.setattr(pm, "plan_hybrid_astar", lambda *a, **k: none)
    limit = op.WayLimit(time.monotonic() + 45.0)
    pm._search(Pose2D(0, 0, 0), Pose2D(3, 0, 0), [], SyntheticMissionGeometry().unloaded_footprint, Bounds(-5, 5, -5, 5),
               make_transport_planner_config(margin_ratio=0.9), deadline=limit)
    assert limit.given_s == pytest.approx(14.0)  # the plain search's and the second one's
