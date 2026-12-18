"""Whether a pallet or a drop placed on the map can be used, and which way to move it when it cannot
(docs/plans/2026-12-17-map-placement.md 4). Advice for the operator's screen only: nothing here refuses a mission.

Two steps. ``static_reason`` is geometry alone (zone, walls, the room the truck needs in front) and answers at once;
``suggest_move`` looks for the nearest spot that passes it. ``check_route`` runs the mission's own planner from where
the truck stands and takes seconds, so the caller runs it off its control loop.
"""

from __future__ import annotations

import dataclasses
import math

from .geometry import Bounds, Footprint, FootprintCollisionChecker, Pose2D, Rectangle
from .grid_collision import OccupancyGrid, make_checker
from .other_pallets import OtherPallet, OthersOnRoute
from .pallet_mission import (
    PalletSite,
    TransportScenario,
    _straight_plan,
    make_transport_planner_config,
    plan_transport,
    site_poses,
)
from .path_compare import reverse_within_end

ITEMS = ("pallet", "drop")
OUTSIDE, ON_WALL, ON_TRUCK, NO_ROOM = "outside_zone", "on_wall", "on_truck", "no_room_front"
PALLET_IN_WAY = "pallet_in_way"  # one put down earlier: gone is said on the map, else the spots change
PUT_ERROR_M, PUT_ERROR_DEG = 0.12, 15.0  # how far off one may stand: the loop's own (``RealLoop.others_on_route``)
NO_ROUTE = {"approach": "no_route_to_pallet", "insert": "no_route_to_pallet", "extract": "no_route_out",
            "transport": "no_route_to_drop", "delivery": "no_route_to_drop", "withdraw": "no_route_to_drop",
            "return": "no_route_home", "return_home": "no_route_home"}
STEP_M, REACH_M, HEADINGS = 0.05, 1.5, 16
PATH_STEP_M = 0.10  # the preview path's sample spacing
# the ways round the pallets put down and the supports, for the screen's judgement (``judge``): each search of its plan
# (a failed plan searches round them twice or more). A mission gives them other_pallets.DETOUR_S; a spot with no way round them then took minutes to be told (ws1 job 30117: 296 s),
# so this advice answers in seconds (15-30 s on the laptop for the HIL scene) and the mission, which refuses nothing on
# it, still has its own time
JUDGE_DETOUR_S = 5.0


def _outline(geometry) -> Footprint:
    return Footprint(geometry.pallet_depth_m / 2, geometry.pallet_depth_m / 2, geometry.pallet_width_m / 2)


def _rect(pose, geometry) -> Rectangle:
    return Rectangle(pose[0], pose[1], geometry.pallet_depth_m, geometry.pallet_width_m, pose[2])


def _clearances(planner, geometry) -> dict:
    """The clearance ``plan_transport`` keeps on each fixed straight when it plans on a grid, and around the truck."""
    near = min(planner.clearance_m, geometry.approach_gap_m / 2)
    return {"truck": near, "insert": near, "extract": 0.0, "delivery": planner.clearance_m, "withdraw": planner.clearance_m}


def static_reason(item: str, pose, *, geometry, bounds: Bounds, occupancy: OccupancyGrid, truck=None,
                  planner=None) -> str | None:
    """Why ``pose`` (pallet centre, the truck's drive-in heading) cannot be used, or None: only what ``plan_transport``
    with ``planner`` fails on too. ``truck``: the rear-axle pose now. The two items may overlap: it is one pallet,
    before and after."""
    keep = _clearances(planner or make_transport_planner_config(), geometry)
    if item not in ITEMS:
        raise ValueError(f"unknown item {item!r}")
    outline, pose = _outline(geometry), tuple(float(v) for v in pose)
    if not FootprintCollisionChecker([], outline, bounds).free(pose, 0.0):
        return OUTSIDE
    if not make_checker([], outline, bounds, occupancy).free(pose, 0.0):
        return ON_WALL
    if item == "pallet" and truck is not None:
        # the truck may stand at the zone's edge: only the pallet counts here
        wide = Bounds(bounds.x_min_m - 5, bounds.x_max_m + 5, bounds.y_min_m - 5, bounds.y_max_m + 5)
        if not FootprintCollisionChecker([_rect(pose, geometry)], geometry.unloaded_footprint, wide).free(truck, keep["truck"]):
            return ON_TRUCK
    at = site_poses(PalletSite(*pose), geometry)
    runs = ((("prealign", "inserted", 1, geometry.unloaded_footprint, "insert"),
             ("inserted", "extracted", -1, geometry.loaded_footprint, "extract"))
            if item == "pallet" else
            (("predelivery", "delivery", 1, geometry.loaded_footprint, "delivery"),
             ("delivery", "withdrawn", -1, geometry.unloaded_footprint, "withdraw")))
    for a, b, direction, footprint, leg in runs:
        if not _straight_plan(at[a], at[b], direction, [], footprint, bounds, keep[leg], occupancy).success:
            return NO_ROOM
    return None


def suggest_move(item: str, pose, **scene) -> list | None:
    """The nearest (dx, dy) in the map that clears ``static_reason`` with the heading kept, or None within reach."""
    x, y, yaw = (float(v) for v in pose)
    for k in range(1, round(REACH_M / STEP_M) + 1):
        for h in range(HEADINGS):
            a = 2 * math.pi * h / HEADINGS
            dx, dy = k * STEP_M * math.cos(a), k * STEP_M * math.sin(a)
            if static_reason(item, (x + dx, y + dy, yaw), **scene) is None:
                return [round(dx, 3), round(dy, 3)]
    return None


def check_static(item: str, pose, **scene) -> dict:
    reason = static_reason(item, pose, **scene)
    return {"item": item, "state": "ok" if reason is None else "bad", "reason": reason,
            "pose": [float(v) for v in pose],  # what was judged, and what ``move`` starts from
            "move": None if reason is None else suggest_move(item, pose, **scene)}


def check_spots(spots: dict, first: str, *, truck=None, **scene) -> dict:
    """``check_static`` of both placed items, the one just moved (``first``) before the other; the first bad one is the
    answer. ``spots``: item -> pose, or None while it is not placed."""
    other = {"pallet": "drop", "drop": "pallet"}
    got = None
    for item in (first, other[first]):
        if spots.get(item) is None:
            continue
        got = check_static(item, spots[item], truck=truck, **scene)
        if got["state"] == "bad":
            break
    return got


def route_poses(plan) -> list:
    """The plan's stages as one list of [x, y, direction] for the screen, thinned to PATH_STEP_M, gear changes kept."""
    out: list = []
    for leg in (plan.approach, plan.insert, plan.extract, plan.transport):
        if leg is None or not len(leg.poses):
            continue
        last = None
        for i, (p, d) in enumerate(zip(leg.poses, leg.directions, strict=True)):
            turn = i + 1 < len(leg.directions) and leg.directions[i + 1] != d
            far = last is None or math.hypot(p[0] - last[0], p[1] - last[1]) >= PATH_STEP_M
            if far or turn or i == len(leg.poses) - 1:
                last = [round(float(p[0]), 3), round(float(p[1]), 3), int(d)]
                out.append(last)
    return out


def others_of(put, geometry, parts, supports=None, budget_s=None):
    """``put``: (name, (x, y, yaw)) of each pallet put down earlier; ``parts``: the empty truck's outline;
    ``supports``: ``SupportsOnRoute``; ``budget_s``: the ways round them (None: a mission's own, ``DETOUR_S``)."""
    if not put and supports is None:
        return None
    return OthersOnRoute(tuple(OtherPallet(str(name), *(float(v) for v in pose), geometry.pallet_depth_m,
                                           geometry.pallet_width_m, PUT_ERROR_M, PUT_ERROR_DEG) for name, pose in put),
                         tuple(tuple(q) for q in parts), budget_s=budget_s, supports=supports)


def check_route(pallet, drop, truck, home, *, geometry, bounds: Bounds, occupancy, planner=None, deadline=None,
                others=None) -> tuple:
    """(answer, plan): the whole mission planned from where the truck stands. The answer is ``check_static``'s shape
    with the path when it succeeds; a failed plan names the stage it stopped at."""
    start = Pose2D(*(float(v) for v in truck))
    scenario = TransportScenario(0, start, PalletSite(*pallet), PalletSite(*drop), (), bounds, others=others)
    plan = plan_transport(scenario, planner or make_transport_planner_config(), geometry=geometry,
                          return_to=Pose2D(*(float(v) for v in home)), occupancy=occupancy, deadline=deadline)
    if plan.success:
        return {"item": None, "state": "ok", "reason": None, "move": None, "path": route_poses(plan)}, plan
    if plan.blocking_pallets:
        return {"item": None, "state": "bad", "reason": PALLET_IN_WAY, "move": None, "path": [], "status": plan.status,
                "pallets": list(plan.blocking_pallets)}, plan
    stage, _, why = plan.status.partition(":")
    if stage == "approach" and why == "invalid_start":
        item, reason = "pallet", "truck_boxed"
    else:
        reason = NO_ROUTE.get(stage, "no_route")
        item = "drop" if reason == "no_route_to_drop" else "pallet"
    return {"item": item, "state": "bad", "reason": reason, "move": None, "path": [], "status": plan.status}, plan


def judge(*, spots: dict, first: str, truck, home, scene: dict, put=(), supports=None) -> dict:
    """The whole answer for the screen: both spots, then -- both placed and usable, the truck's place known -- the
    mission's route from where it stands, past the pallets ``put`` down earlier (``others_of``). ``too_close``: a usable
    route that backs up within the scene's ``lead_m`` of the pallet's front, which the start without the camera refuses
    (``real_case_a.path_check``) -- unless the one it plans instead, with the straight ``retry_straight_m`` long
    (``plan_worker.lead_retry``), backs up before that: then that one is the answer's path. ``pallets`` beside
    ``too_close``: those put down earlier that take its way back."""
    planner = scene.get("planner")
    parts, lead, longer = scene.get("parts", ()), scene.get("lead_m"), scene.get("retry_straight_m")
    got = {"path": [], **check_spots(spots, first, truck=truck,
                                     **{k: v for k, v in scene.items() if k not in ("parts", "lead_m", "retry_straight_m")})}
    if got["state"] == "ok" and truck is not None and all(spots.get(k) is not None for k in ITEMS):
        def route(geometry):
            return check_route(spots["pallet"], spots["drop"], truck, home, geometry=geometry, bounds=scene["bounds"],
                               occupancy=scene["occupancy"], planner=planner,
                               others=others_of(put, scene["geometry"], parts, supports, JUDGE_DETOUR_S))

        got, plan = route(scene["geometry"])
        if lead is not None and plan.success and reverse_within_end(plan.approach, lead):
            again, second = None, None
            if longer is not None:
                again, second = route(dataclasses.replace(scene["geometry"], alignment_straight_m=float(longer)))
            if second is not None and second.success and not reverse_within_end(second.approach, lead):
                got = again
            else:
                on_ = [] if second is None else list(second.blocking_pallets)
                got = {**got, "too_close": True, **({"pallets": on_} if on_ else {})}
    return got
