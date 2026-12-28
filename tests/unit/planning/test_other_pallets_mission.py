"""PR B of docs/plans/2026-12-17-other-pallets-as-obstacles.md: every plan after B's approach -- C's insertion, the
transport, the put-down, the withdraw and the return -- keeps clear of the pallets that are not the target, by what
would really touch, and a refused one names them."""

import math
import time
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


def test_the_load_part_lies_as_far_aside_as_the_forks_went_in():
    """C takes a pallet up to 35 mm and 2.9 degrees off (2026-12-28): carried past or put down by another one, it is where
    it is (Codex 2026-12-29)."""
    front, rear, half, lat = op.load_part(GEO, (GEO.inserted_offset_m, 0.026, 0.0))
    assert lat == pytest.approx(0.026) and half == pytest.approx(0.175) and front + rear == pytest.approx(0.42)
    turned = op.load_part(GEO, (GEO.inserted_offset_m, 0.010, -0.04))  # 7.5 mm from the one beside: not refused for good
    assert turned[2] == pytest.approx(half) and op.part_gap([(0.0, 0.0, 0.0)], turned, pallet(
        GEO.inserted_offset_m, 0.35 + 0.018).rectangle) > 0.0
    neighbour = pallet(GEO.inserted_offset_m, 0.35 + 0.022, error=0.0, deg=0.0)
    others = op.OthersOnRoute((neighbour,), EMPTY, load=(GEO.inserted_offset_m, 0.026, 0.0))
    _, _, loaded = pm._others_of(replace(WORLD, others=others), GEO)  # noqa: SLF001
    assert op.part_gap([(0.0, 0.0, 0.0)], loaded[-1], neighbour.rectangle) == 0.0
    assert op.part_gap([(0.0, 0.0, 0.0)], op.load_part(GEO), neighbour.rectangle) == pytest.approx(0.022)


def test_a_load_turned_on_the_forks_is_put_down_beside_another_pallet():
    """10 mm aside and 2.3 degrees turned, 6 mm clear of the one beside the drop: a box round the turned load met it, and
    the straight in was refused every time it was asked (Codex 2026-12-29)."""
    beside = pallet(DROP.x_m + 0.265, DROP.y_m + 0.364, error=0.0, deg=0.0)
    others = op.OthersOnRoute((beside,), EMPTY, load=(GEO.inserted_offset_m, 0.010, -0.04))
    plan = pm.plan_transport(replace(WORLD, others=others), CFG, geometry=GEO, return_to=HOME)
    assert plan.success, plan.status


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


def stand(x, y, height, role="left", depth=0.6, width=0.5, yaw=0.0, name=None):
    return op.Support(name or f"{role}_support", x, y, yaw, depth, width, height, role)


def standing(*supports, rides=0.15, drop=0.1, pallets=()):
    return replace(WORLD, others=op.OthersOnRoute(tuple(pallets), EMPTY, supports=op.SupportsOnRoute(supports, rides, drop)))


def planned(scenario):
    return pm.plan_transport(scenario, CFG, geometry=GEO, return_to=HOME)


# the front edge in line with the face the forks go in by (pallet 0.42 m deep, support 0.6 m)
UNDER_PICK, UNDER_DROP = stand(3.29, 0.0, 0.08, "pick"), stand(3.29, 2.6, 0.08, "drop")


def test_the_forks_and_the_load_go_in_over_the_jobs_own_supports_and_the_body_does_not():
    plan = planned(standing(UNDER_PICK, UNDER_DROP))
    assert plan.success, plan.status
    legs = ((plan.approach, "approach"), (plan.insert, "insert"), (plan.extract, "extract"), (plan.transport, "transport"),
            (plan.withdraw, "withdraw"), (plan.return_home, "return"))
    for p, leg in legs:
        parts = EMPTY if leg in ("approach", "return") else EMPTY[:1]  # the forks are down there
        assert min(op.gaps(p.poses, parts, standing(UNDER_PICK, UNDER_DROP).others.on("return")).values()) > 0.0, leg
    nearer = planned(standing(UNDER_PICK, stand(3.29, 2.6, 0.08, "drop", depth=0.94)))  # 17 cm out before the face
    assert not nearer.success and nearer.status.startswith("transport") and nearer.blocking_pallets == ("drop_support",)


@pytest.mark.parametrize("rides, goes_over", [(0.146, True), (0.144, False)])
def test_the_load_passes_over_a_support_it_rides_high_enough_for(rides, goes_over):
    """A low support left on the straight to the drop: the truck's body is beside nothing there only when it stands
    past the drop, so what is judged is the load alone."""
    left = stand(3.29, 2.6, 0.08, depth=0.6)
    tail = pm.plan_transport_leg(standing(left, rides=rides), Pose2D(1.5, 2.6, 0.0), CFG, geometry=GEO)
    assert tail.success is goes_over, tail.status
    assert goes_over or tail.other_pallets["blocking"] == ["left_support"]


@pytest.mark.parametrize("role, height, ok", [("drop", 0.10, True), ("left", 0.08, True), ("left", 0.10, False)])
def test_the_withdraw_is_over_its_own_support_and_lower_ones(role, height, ok):
    start, tip = Pose2D(2.0, 0.0, 0.0), 2.0 + TIP
    others = standing(stand(tip + 0.2, 0.0, height, role)).others
    plan, said = pm.withdraw_from_stop(start, 0.55, [], GEO.unloaded_footprint, WORLD.bounds, 0.0, others=others)
    assert plan.success  # it only comes out of what it stands in
    ahead = standing(stand(1.75, 0.18, height, role, depth=0.1, width=0.1)).others  # where only a blade could come
    assert [o.body_only for o in ahead.on("withdraw")] == [ok]


def test_the_pallet_is_put_on_its_own_support_and_on_no_other():
    start = Pose2D(0.0, 0.0, 0.0)
    at = {"pose": (GEO.inserted_offset_m, 0.0, 0.0), "length_m": 0.42, "width_m": 0.35}
    for role, ok in (("drop", True), ("left", False)):
        others = standing(stand(GEO.inserted_offset_m + 0.09, 0.0, 0.1, role)).others
        plan, said = pm.withdraw_from_stop(start, 0.5, [], GEO.unloaded_footprint, WORLD.bounds, 0.1, None, at, others)
        assert plan.success is ok, plan.status
        assert ok or said["blocking_pallets"] == ["left_support"]


def test_a_support_on_the_way_is_gone_round_by_every_leg():
    on_the_way = standing(stand(1.6, 1.3, 0.1, depth=0.4, width=0.4), rides=0.05)
    plan = planned(on_the_way)
    assert plan.success, plan.status
    for p, parts in stages(plan):
        assert op.gaps(p.poses, parts, on_the_way.others.on("return"))["left_support"] > 0.0


def test_a_redrawn_docking_checks_them_too():
    pick = pm.site_poses(PICK, GEO)["prealign"]
    here = Pose2D(pick.x_m + 0.1, pick.y_m, 0.0)
    got, rec = pm.redraw_docking(world(pallet(3.2, -0.45)), here, PICK, CFG, geometry=GEO)
    assert got is not None, rec
    got, rec = pm.redraw_docking(world(pallet(3.45, 0.10)), here, PICK, CFG, geometry=GEO)
    assert got is None and rec["blocking_pallets"] == ["other_1"]


# --- Codex PR B round 1 -----------------------------------------------------------------------------------------------
def test_a_start_overlap_only_lets_the_truck_out():
    """P1-2: standing 10 mm in it, away is free, deeper in or through it is not."""
    behind = pallet(-GEO.unloaded_footprint.rear_m - 0.20, 0.0)  # its face 10 mm inside the body's rear
    line = np.linspace(0.0, 0.55, 12)
    out, deeper = (np.column_stack((s * line, np.zeros(12), np.zeros(12))) for s in (1, -1))
    assert op.judged(out, EMPTY, [behind])["at_start"] == ["other_1"]
    assert op.judged(deeper, EMPTY, [behind]) == {"blocking": ["other_1"]}
    through = np.column_stack((-np.linspace(0.0, 4.0, 81), np.zeros(81), np.zeros(81)))
    assert op.judged(through, EMPTY, [behind]) == {"blocking": ["other_1"]}


def test_another_part_coming_into_it_is_no_way_out():
    beside = pallet(TIP + 0.21 - 0.01, 0.08)  # one blade's tip 10 mm in it, the body far off
    line = np.linspace(0.0, 0.6, 13)
    back = np.column_stack((-line, np.zeros(13), np.zeros(13)))
    assert op.judged(back, EMPTY, [beside])["at_start"] == ["other_1"]
    assert op.judged(-back, EMPTY, [beside]) == {"blocking": ["other_1"]}


def test_the_load_is_not_put_down_on_another_pallet():
    """P1-1: the load's own outline, before the lower."""
    start = Pose2D(0.0, 0.0, 0.0)
    at = {"pose": (GEO.inserted_offset_m, 0.0, 0.0), "length_m": 0.42, "width_m": 0.35}
    for gap, ok in ((-0.01, False), (0.02, True)):
        others = op.OthersOnRoute((pallet(GEO.inserted_offset_m + 0.42 + gap, 0.0),), EMPTY)
        plan, said = pm.withdraw_from_stop(start, 0.5, [], GEO.unloaded_footprint, WORLD.bounds, 0.1, None, at, others)
        assert plan.success is ok
        assert ok or (plan.status, said["blocking_pallets"]) == ("pallet_outline_collision", ["other_1"])


def test_a_straight_costs_the_same_however_many_poses_it_has():
    """P2-4: the withdraw is checked again on the control thread (30 ms a tick)."""
    for n in (2, 15, 400):
        poses = np.column_stack((-np.linspace(0.0, 0.55, n), np.zeros(n), np.full(n, 0.0)))
        assert len(op._pieces(poses)) == 2  # noqa: SLF001
        assert op.part_gap(poses, EMPTY[0], pallet(-1.4, 0.0).rectangle) == pytest.approx(
            1.4 - 0.21 - 0.55 - GEO.unloaded_footprint.rear_m)
    cusp = np.array([(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0), (0.2, 0.0, 0.0), (-0.3, 0.0, 0.0)])
    assert [p[0] for p in op._pieces(cusp)] == [0.0, 1.0, -0.3]  # noqa: SLF001


def test_one_hopeless_search_leaves_the_next_its_time():
    """P2-5: each try gets a part of what is left; the way that only their error touches is there in the end."""
    asked = []

    def search(rects, limit):
        asked.append((len(rects), limit))
        ok = not rects
        return pm.PlanResult(ok, "success" if ok else "timeout", np.array([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]),
                             np.ones(2, dtype=np.int8), np.zeros(2), 1.0, 1)

    beside = pallet(1.0, 0.35 + 0.175 + GEO.unloaded_footprint.half_width_m - 0.35 + 0.05)
    got = op.route(search, [beside], EMPTY, GEO.unloaded_footprint, (Pose2D(-3.0, 0, 0), Pose2D(4.0, 0, 0)), 0.1, 8.0)
    assert got.success and got.other_pallets == {"close": ["other_1"]}
    limits = [t for n, t in asked if n]
    assert asked[0] == (0, None) and len(limits) >= 2 and limits[0] < limits[-1] <= limits[0] + 8.0


def test_a_pallet_in_nobodys_way_changes_nothing():
    a, b = mission(), mission(pallet(-2.0, -2.5))
    for (p, _), (q, _) in zip(stages(a), stages(b)):
        assert np.array_equal(p.poses, q.poses) and q.other_pallets is None


def test_the_neighbour_of_the_taken_pallet_is_kept_off_from_the_loaded_start():
    """P2-6: within the planner's margin of the loaded start, it used to leave the search, which drove over it."""
    start, rect = Pose2D(0.0, 0.0, 0.0), pallet(GEO.inserted_offset_m + 0.42 + 0.05, 0.36).rectangle
    tries = op.search_rectangles([op.OtherPallet("n", rect.x_m, rect.y_m, 0.0, 0.42, 0.35, 0.12, 15.0)],
                                 GEO.loaded_footprint, (start,), 0.1)
    kept = tries[1]
    assert max(k.length_m * k.width_m for k in kept) > 0.5 * 0.42 * 0.35
    from forklift_core.planning.geometry import FootprintCollisionChecker
    assert FootprintCollisionChecker(kept, GEO.loaded_footprint, WORLD.bounds).free((0.0, 0.0, 0.0), 0.1)


def test_a_pallet_at_the_corner_of_the_start_is_gone_round():
    """P2-6, Codex's placement: straight back a little, then round it."""
    home = Pose2D(4.4, 0.0, 0.0)
    got = pm.plan_return_leg(replace(world(pallet(1.47, 0.40)), destination=pm.PalletSite(-2.0, 4.5, 0.0)), HOME, home,
                             pm.make_transport_planner_config(curvature_limit_inv_m=0.3616), geometry=GEO)
    assert got.success, (got.status, got.other_pallets)
    assert min(op.gaps(got.poses, EMPTY, [pallet(1.47, 0.40)]).values()) > 0.0


# --- Codex PR B round 2 -----------------------------------------------------------------------------------------------
def test_a_thin_overlap_does_not_let_the_body_slide_in_along_it():
    """P1-1: 10 mm over the side, the whole pallet deep: little area, all the way in."""
    half = GEO.unloaded_footprint.half_width_m
    beside = op.OtherPallet("S2", -GEO.unloaded_footprint.rear_m - 0.14, half + 0.21 - 0.01, 0.0, 0.30, 0.42)
    line = np.linspace(0.0, 0.55, 15)
    back = np.column_stack((-line, np.zeros(15), np.zeros(15)))
    assert op.judged(back, EMPTY, [beside]) == {"blocking": ["S2"]}
    assert op.judged(-back, EMPTY, [beside])["at_start"] == ["S2"]
    # round 3 P1-1: 1 mm over the side, and a corner of one turned by 45 degrees
    thin = replace(beside, y_m=half + 0.21 - 0.001)
    assert op.judged(back, EMPTY, [thin]) == {"blocking": ["S2"]}
    assert op.judged(-back, EMPTY, [thin])["at_start"] == ["S2"]
    # its lowest corner 22 mm inside the body's side, its edge 1 mm past the body's rear corner
    tip_x, tip_y = -GEO.unloaded_footprint.rear_m - 0.021, half - 0.022
    turned = replace(beside, x_m=tip_x - (0.21 - 0.15) / math.sqrt(2.0), y_m=tip_y + (0.21 + 0.15) / math.sqrt(2.0),
                     yaw_rad=math.pi / 4)
    assert op.part_gap(back[:1], EMPTY[0], turned.rectangle) == 0.0
    assert op.judged(back, EMPTY, [turned]) == {"blocking": ["S2"]}
    assert op.judged(-back, EMPTY, [turned])["at_start"] == ["S2"]


def test_a_return_with_no_way_still_tries_the_backoff_a_pallet_opens():
    """P2-2: without the pallet the start is free and there is no way; with it the return backs off first."""
    from forklift_core.planning.grid_collision import OccupancyGrid

    cells = np.zeros((200, 160), dtype=bool)
    cells[85, 60] = True
    grid = OccupancyGrid(-3.0, -2.539, 0.05, cells)
    beside = pallet(1.53, -0.45)
    got = pm.plan_return_leg(replace(world(beside), destination=pm.PalletSite(-2.0, 4.5, 0.0)), HOME,
                             Pose2D(-1.5, 0.0, 0.0), pm.make_transport_planner_config(curvature_limit_inv_m=0.3616),
                             geometry=GEO, occupancy=grid, return_start_backoff_m=1.2, backoff_straight_clearance_m=0.0)
    assert got.success and got.start_backoff["length_m"] > 0.0, got.status
    assert min(op.gaps(got.poses, EMPTY, [beside]).values()) > 0.1


def test_the_quick_distance_is_the_planners():
    from forklift_core.planning.b_approach import _rect_corners
    from forklift_core.planning.b_approach import polygon_distance as slow

    rnd = np.random.default_rng(4)
    for _ in range(400):
        a, b = (_rect_corners(pallet(*rnd.uniform(-0.6, 0.6, 2), rnd.uniform(-3, 3)).rectangle) for _ in range(2))
        assert op.polygon_distance(a, b) == pytest.approx(slow(a, b), abs=1e-12)


def test_the_loads_close_place_is_told():
    """P3: only the load is within the error of it."""
    at = {"pose": (GEO.inserted_offset_m, 0.0, 0.0), "length_m": 0.42, "width_m": 0.35}
    others = op.OthersOnRoute((pallet(GEO.inserted_offset_m + 0.42 + 0.05, 0.0),), EMPTY)
    plan, _ = pm.withdraw_from_stop(HOME, 0.5, [], GEO.unloaded_footprint, WORLD.bounds, 0.1, None, at, others)
    assert plan.success and plan.other_pallets == {"close": ["other_1"]}


# --- docs/plans/2026-12-17-standing-detour-second-try.md ---------------------------------------------------------------
def _spent(status, sleep_to_limit):
    def search(rects, limit):
        if not rects:
            return pm.PlanResult(True, "success", np.array([(0.0, 0.0, 0.0), (4.0, 0.0, 0.0)]),
                                 np.ones(2, dtype=np.int8), np.zeros(2), 4.0, 1)
        while sleep_to_limit and time.monotonic() <= limit:
            pass
        return pm.PlanResult(False, status, np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 1)
    return op.route(search, [pallet(2.0, 0.0)], EMPTY, GEO.unloaded_footprint,
                    (Pose2D(0.0, 0.0, 0.0), Pose2D(4.0, 0.0, 0.0)), 0.1, 0.2)


def test_a_failure_for_want_of_time_is_told_from_no_way():
    assert _spent("no_path", False).other_pallets == {"blocking": ["other_1"]}
    for got in (_spent("timeout", True), _spent("no_path", True)):  # a ladder cut short may still say "no_path"
        assert got.other_pallets == {"blocking": ["other_1"], "out_of_time": True}
    def search(rects, limit):  # the last way round ends with the caller's deadline, before its own part does
        ok = not rects
        asked.append(rects)
        return pm.PlanResult(ok, "success" if ok else ("no_path", "timeout")[len(asked) > 2],
                             np.array([(0.0, 0.0, 0.0), (4.0, 0.0, 0.0)]), np.ones(2, dtype=np.int8), np.zeros(2), 4.0, 1)
    asked = []
    got = op.route(search, [pallet(2.0, 0.0)], EMPTY, GEO.unloaded_footprint,
                   (Pose2D(0.3, 0.0, 0.0), Pose2D(4.0, 0.0, 0.0)), 0.1, 50.0)
    assert len(asked) > 2 and got.status == "no_path" and got.other_pallets["out_of_time"] is True
    plan = pm._failed("return", _spent("timeout", True))  # noqa: SLF001
    assert plan.blocking_pallets == ("other_1",)


@pytest.mark.parametrize("slower", [1.0, 4.0])
def test_a_return_over_a_pallet_needs_the_longer_time(slower, monkeypatch):
    """The way home lies over the pallet. The short time fails for want of time and says so, the long one finds the way
    round; with every search ``slower`` (a Jetson against this machine) too."""
    plain = pm.plan_hybrid_astar

    def slowed(*a, **kw):  # the search gets the part of its time a slower machine would do in it, and takes it all
        t0, until = time.monotonic(), kw.get("deadline")
        got = plain(*a, **({**kw, "deadline": t0 + (until - t0) / slower} if until is not None else kw))
        time.sleep((slower - 1.0) * (time.monotonic() - t0))
        return got
    monkeypatch.setattr(pm, "plan_hybrid_astar", slowed)
    start = Pose2D(1.4, 2.6, 0.0)
    free = pm.plan_return_leg(WORLD, start, HOME, CFG, geometry=GEO)
    mid = free.poses[len(free.poses) // 2]
    on_way = pallet(float(mid[0]), float(mid[1]))

    def ask(budget_s, limit_s):
        sc = world(on_way)
        return pm.plan_return_leg(replace(sc, others=replace(sc.others, budget_s=budget_s)), start, HOME, CFG,
                                  geometry=GEO, deadline=time.monotonic() + limit_s)
    short = ask(1e-4, 30.0)  # 10 ms are enough since the last piece may change gear: 4.3 m found in 0.3 ms
    assert not short.success and short.other_pallets == {"blocking": ["other_1"], "out_of_time": True}
    got = ask(45.0, 50.0)
    assert got.success and op.gaps(got.poses, EMPTY, [on_way])["other_1"] > 0.0


@pytest.mark.parametrize("second", ["no_path", pm.LADDER_STOPPED])
def test_the_tight_transport_search_keeps_the_first_ones_lack_of_time(second, monkeypatch):
    """The ways round the pallet cut short from the start as it is, then none from it without a clearance: not looked for
    to the end is no "in the way" (Codex, 2026-12-27; ``plan_loaded_delivery`` kept it already)."""
    from forklift_core.planning.grid_collision import rasterize

    real, answers = pm._round, [_spent("invalid_start", False), _spent(second, False)]
    answers[0] = replace(answers[0], other_pallets={"blocking": ["other_1"], "out_of_time": True})
    answers[1] = replace(answers[1], other_pallets={"blocking": ["other_1"]})
    legs = []

    def round_(scenario, search, *a, **k):
        legs.append(1)
        return real(scenario, search, *a, **k) if len(legs) == 1 else answers.pop(0)

    monkeypatch.setattr(pm, "_round", round_)
    got = mission(pallet(3.2, 1.3), occupancy=rasterize([], WORLD.bounds, 0.05))
    assert not answers and got.status == f"transport:{second}"
    assert got.out_of_time and got.blocking_pallets == ("other_1",)
