"""Whether a pallet or a drop placed on the map can be used, and which way to move it when it cannot
(docs/plans/2026-12-17-map-placement.md 4). Advice for the operator's screen only: nothing here refuses a mission.

Two steps. ``static_reason`` is geometry alone (zone, walls, the room the truck needs in front) and answers at once;
``suggest_move`` looks for the nearest spot that passes it. ``check_route`` runs the mission's own planner from where
the truck stands and takes seconds, so the caller runs it off its control loop.
"""

from __future__ import annotations

import dataclasses
import math
import time

import numpy as np

from .geometry import Bounds, Footprint, FootprintCollisionChecker, Pose2D, Rectangle
from .grid_collision import OccupancyGrid, make_checker
from .other_pallets import OtherPallet, OthersOnRoute
from .pallet_mission import (
    LADDER_STOPPED,
    PalletSite,
    TransportScenario,
    _straight_plan,
    make_transport_planner_config,
    plan_transport,
    plan_transport_leg,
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
NO_WAY_APART_M = 0.2  # ``nearest_drop``: the next place tried this far from one with room but no way to it
# and with this much more room at its last straight in and out than the drive takes: the map's place under the truck moves by a
# few cm on the way there, and a place just inside the edge is refused again from near by (scenario round 2, 2026-12-29)
DROP_ROOM_M = 0.05
PATH_STEP_M = 0.10  # the preview path's sample spacing
# the ways round the pallets put down and the supports, for the screen's judgement (``judge``): each search of its plan
# (a failed plan searches round them twice or more). A mission gives them other_pallets.DETOUR_S; a spot with no way round them then took minutes to be told (ws1 job 30117: 296 s),
# so this advice answers in seconds (15-30 s on the laptop for the HIL scene) and the mission, which refuses nothing on
# it, still has its own time
JUDGE_DETOUR_S = 5.0
# A hard route (docs/plans/2026-12-17-far-growth-replan.md, mock day 30125): the screen's search found the drop only past
# its second ladder step, the live one -- far walls grown for their range -- failed five times there. EASIER_CLEAR_M:
# the order sheet's advice (10a), 1.0 m from the drop's centre to a wall beside it found the way in 4-7 s (1.6 / 1.0 m),
# 0.6 m in 12 s, 0.4 / 0.2 m only past three minutes; EASIER_BEHIND_M: behind the predelivery pose, the turn into the last
# straight; EASIER_S: the move's own check, bounded (the hard one has already taken minutes).
EASIER_CLEAR_M, EASIER_BEHIND_M, EASIER_S = 1.0, 1.5, 20.0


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


def nearest_drop(scenario: TransportScenario, start: Pose2D, config, *, geometry, occupancy, so_far: dict | None = None,
                 slice_s: float = math.inf, way_s: float = math.inf, **kw) -> tuple:
    """(dx, dy) on the map from the drop to the nearest place, its heading kept, that the carry from ``start`` reaches with
    the very call that refused this one (docs/plans/2026-12-29-drop-place-moves.md): the last straight in and the way out
    looked at first, then the whole way planned (each ``way_s`` at most). None: none within ``REACH_M``, neither with
    ``DROP_ROOM_M`` nor, looked for after all of those, with the drive's room alone. Beside it what goes on
    with the search as ``so_far``, or None once it is through: no place is begun on after ``slice_s``."""
    site, until = scenario.destination, time.monotonic() + slice_s
    first, no_way = (0, []) if so_far is None else (int(so_far["next"]), list(so_far["no_way"]))
    places = round(REACH_M / STEP_M) * HEADINGS
    for here in range(first, 2 * places):
        k, h = here % places // HEADINGS + 1, here % HEADINGS
        a = 2 * math.pi * h / HEADINGS
        dx, dy = k * STEP_M * math.cos(a), k * STEP_M * math.sin(a)
        if any(math.hypot(dx - x, dy - y) < NO_WAY_APART_M for x, y in no_way):
            continue
        if here > first and time.monotonic() >= until:
            return None, {"next": here, "no_way": no_way}
        moved = dataclasses.replace(site, x_m=site.x_m + dx, y_m=site.y_m + dy)
        at, room = site_poses(moved, geometry), config.clearance_m + (DROP_ROOM_M if here < places else 0.0)
        if not all(_straight_plan(at[one], at[two], d, [], fp, scenario.bounds, room, occupancy).success
                   for one, two, d, fp in (("predelivery", "delivery", 1, geometry.loaded_footprint),
                                           ("delivery", "withdrawn", -1, geometry.unloaded_footprint))):
            continue
        if plan_transport_leg(dataclasses.replace(scenario, destination=moved), start, config, geometry=geometry,
                              occupancy=occupancy, **{**kw, "deadline": time.monotonic() + way_s}).success:
            return [round(dx, 3), round(dy, 3)], None
        no_way.append((dx, dy))
    return None, None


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


def hard_route(plan) -> bool:
    """Whether the way to the drop needed the search past its first plain ladder step (the margin rung is not in
    ``search_attempts``; a turnaround's search adds its own after the direct one failed)."""
    leg = getattr(plan, "transport", None)
    return leg is not None and len(getattr(leg, "search_attempts", None) or ()) > 1


def _walls(occupancy: OccupancyGrid, bounds: Bounds, yaw: float):
    """(x, y) of each occupied cell's centre and of the zone's edges that run within 45 degrees of ``yaw`` (one beside
    the last straight; one across it behind the truck is no side)."""
    i, j = np.nonzero(occupancy.occupied)
    r = occupancy.resolution_m
    xs, ys = [occupancy.origin_x_m + (i + 0.5) * r], [occupancy.origin_y_m + (j + 0.5) * r]
    along_x = abs(math.cos(yaw)) >= abs(math.sin(yaw))
    if along_x:
        e = np.arange(bounds.x_min_m, bounds.x_max_m + r / 2, r)
        xs += [e, e]
        ys += [np.full(e.shape, bounds.y_min_m), np.full(e.shape, bounds.y_max_m)]
    else:
        e = np.arange(bounds.y_min_m, bounds.y_max_m + r / 2, r)
        xs += [np.full(e.shape, bounds.x_min_m), np.full(e.shape, bounds.x_max_m)]
        ys += [e, e]
    return np.concatenate(xs), np.concatenate(ys)


def easier_move(drop, *, geometry, bounds: Bounds, occupancy: OccupancyGrid) -> list | None:
    """(dx, dy) along the drop's lateral axis, away from the nearest thing beside its last straight (the drop's centre
    to ``EASIER_BEHIND_M`` behind the predelivery pose), that leaves ``EASIER_CLEAR_M`` of the centre line clear on
    that side; None when that side is clear already, or the other side would come nearer than that, or past
    ``REACH_M``."""
    x, y, yaw = (float(v) for v in drop)
    pre = site_poses(PalletSite(x, y, yaw), geometry)["predelivery"]
    back = math.hypot(pre.x_m - x, pre.y_m - y) + EASIER_BEHIND_M
    c, s_ = math.cos(yaw), math.sin(yaw)
    px, py = _walls(occupancy, bounds, yaw)
    along = (px - x) * c + (py - y) * s_
    across = -(px - x) * s_ + (py - y) * c
    beside = (along >= -back) & (along <= geometry.pallet_depth_m / 2)
    left = across[beside & (across >= 0)]
    right = -across[beside & (across < 0)]
    near_l = float(left.min()) if left.size else math.inf
    near_r = float(right.min()) if right.size else math.inf
    if min(near_l, near_r) >= EASIER_CLEAR_M or near_l + near_r < 2 * EASIER_CLEAR_M:
        return None
    shift = math.ceil((EASIER_CLEAR_M - min(near_l, near_r)) / STEP_M - 1e-9) * STEP_M
    if shift > REACH_M or max(near_l, near_r) - shift < EASIER_CLEAR_M:  # the rounded move, checked on the far side too
        return None
    sign = -1.0 if near_l < near_r else 1.0  # away from the nearer side, along the left normal (-sin, cos)
    return [round(sign * shift * -s_, 3), round(sign * shift * c, 3)]


def check_route(pallet, drop, truck, home, *, geometry, bounds: Bounds, occupancy, planner=None, deadline=None,
                others=None, stop_hard: bool = False, legs_of=None) -> tuple:
    """(answer, plan): the whole mission planned from where the truck stands. The answer is ``check_static``'s shape
    with the path when it succeeds; a failed plan names the stage it stopped at. ``stop_hard``: the transport search
    stops where it would go past its second ladder step (``ladder_steps`` 1, the margin rung first) -- answered ok,
    ``hard_route`` and ``unconfirmed``, without a path (lead 2026-12-18: the warning within 30 s, not after minutes).
    ``legs_of``: ``plan_transport``'s."""
    start = Pose2D(*(float(v) for v in truck))
    scenario = TransportScenario(0, start, PalletSite(*pallet), PalletSite(*drop), (), bounds, others=others)
    config = planner or make_transport_planner_config()
    plan = plan_transport(scenario, config, geometry=geometry, return_to=Pose2D(*(float(v) for v in home)),
                          occupancy=occupancy, deadline=deadline, legs_of=legs_of,
                          **({"transport_travel_config": dataclasses.replace(config, ladder_steps=1)} if stop_hard else {}))
    if plan.success:
        return {"item": None, "state": "ok", "reason": None, "move": None, "path": route_poses(plan)}, plan
    if plan.status == f"transport:{LADDER_STOPPED}" and not plan.blocking_pallets:  # a pallet's refusal stands
        return {"item": None, "state": "ok", "reason": None, "move": None, "path": [], "hard_route": True,
                "unconfirmed": True}, plan
    if plan.out_of_time:  # not found yet is not blocked: looked for again, longer (``live.placement_judge``)
        return {"item": None, "state": "bad", "reason": "no_time", "move": None, "path": [], "status": plan.status,
                "late": True}, plan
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


def usable(answer: dict, plan) -> bool:
    """A route the screen judges further (``too_close``): planned whole, or its transport search stopped by
    ``stop_hard`` with the approach planned (Codex PR-1027 round 2 P2-1)."""
    return plan.success or (bool(answer.get("unconfirmed")) and getattr(plan, "approach", None) is not None)


def judge(*, spots: dict, first: str, truck, home, scene: dict, put=(), supports=None,
          detour_s: float = JUDGE_DETOUR_S) -> dict:
    """The whole answer for the screen: both spots, then -- both placed and usable, the truck's place known -- the
    mission's route from where it stands, past the pallets ``put`` down earlier (``others_of``). ``too_close``: a usable
    route that backs up within the scene's ``lead_m`` of the pallet's front, which the start without the camera refuses
    (``real_case_a.path_check``) -- unless the one it plans instead, with the straight ``retry_straight_m`` long
    (``plan_worker.lead_retry``), backs up before that: then that one is the answer's path. ``pallets`` beside
    ``too_close``: those put down earlier that take its way back.
    ``ways``: the approach and the transport of the route answered and its final straight, for the start to begin with.
    ``detour_s``: the time of the ways round those put down earlier. ``late``: it ran out before a way was found or none
    was left -- no answer yet, to be asked again with more."""
    planner = scene.get("planner")
    parts, lead, longer = scene.get("parts", ()), scene.get("lead_m"), scene.get("retry_straight_m")
    got = {"path": [], **check_spots(spots, first, truck=truck,
                                     **{k: v for k, v in scene.items() if k not in ("parts", "lead_m", "retry_straight_m")})}
    if got["state"] == "ok" and truck is not None and all(spots.get(k) is not None for k in ITEMS):
        def route(geometry, legs_of=None):
            return check_route(spots["pallet"], spots["drop"], truck, home, geometry=geometry, bounds=scene["bounds"],
                               occupancy=scene["occupancy"], planner=planner, stop_hard=True,
                               others=others_of(put, scene["geometry"], parts, supports, detour_s),
                               legs_of=legs_of)

        got, plan = route(scene["geometry"])
        straight = float(scene["geometry"].alignment_straight_m)
        if lead is not None and usable(got, plan) and reverse_within_end(plan.approach, lead):
            again, second = None, None
            if longer is not None:
                again, second = route(dataclasses.replace(scene["geometry"], alignment_straight_m=float(longer)), plan)
            if second is not None and usable(again, second) and not reverse_within_end(second.approach, lead):
                got, plan, straight = again, second, float(longer)  # the taken plan judges the route's ease (Codex PR-1027 round 1 P3)
            elif again is not None and again.get("late"):
                return again
            else:
                on_ = [] if second is None else list(second.blocking_pallets)
                got = {**got, "too_close": True, **({"pallets": on_} if on_ else {})}
        if got["state"] == "ok" and (got.get("unconfirmed") or (plan.success and hard_route(plan))):
            got = {**got, "hard_route": True}
            move = easier_move(spots["drop"], geometry=scene["geometry"], bounds=scene["bounds"],
                               occupancy=scene["occupancy"])
            statics = {k: v for k, v in scene.items() if k not in ("parts", "lead_m", "retry_straight_m")}
            if move is not None:
                moved = (spots["drop"][0] + move[0], spots["drop"][1] + move[1], spots["drop"][2])
                if static_reason("drop", moved, truck=truck, **statics) is None:
                    _, third = check_route(spots["pallet"], moved, truck, home, geometry=scene["geometry"],
                                           bounds=scene["bounds"], occupancy=scene["occupancy"], planner=planner,
                                           deadline=time.monotonic() + EASIER_S, stop_hard=True,
                                           others=others_of(put, scene["geometry"], parts, supports, JUDGE_DETOUR_S))
                    if (third.success and not hard_route(third)
                            and not (lead is not None and reverse_within_end(third.approach, lead))):
                        got["easier"] = move  # reached at once, and straight in as the start without the camera goes
        if got["state"] == "ok" and usable(got, plan) and not got.get("too_close"):  # that one a start looks for anew
            got = {**got, "ways": {"approach": getattr(plan, "approach", None), "transport": getattr(plan, "transport", None),
                                     "straight_m": straight}}
    return got
