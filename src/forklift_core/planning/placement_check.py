"""Whether a pallet or a drop placed on the map can be used, and which way to move it when it cannot
(docs/plans/2026-12-17-map-placement.md 4). Advice for the operator's screen only: nothing here refuses a mission.

Two steps. ``static_reason`` is geometry alone (zone, walls, the room the truck needs in front) and answers at once;
``suggest_move`` looks for the nearest spot that passes it. ``check_route`` runs the mission's own planner from where
the truck stands and takes seconds, so the caller runs it off its control loop.
"""

from __future__ import annotations

import math

import numpy as np

from .geometry import Bounds, Footprint, FootprintCollisionChecker, Pose2D, Rectangle, collision_free_path
from .grid_collision import OccupancyGrid, make_checker
from .pallet_mission import PalletSite, TransportScenario, make_transport_planner_config, plan_transport, site_poses

ITEMS = ("pallet", "drop")
OUTSIDE, ON_WALL, ON_TRUCK, OVERLAP, NO_ROOM = "outside_zone", "on_wall", "on_truck", "overlaps_other", "no_room_front"
NO_ROUTE = {"approach": "no_route_to_pallet", "insert": "no_route_to_pallet", "extract": "no_route_out",
            "transport": "no_route_to_drop", "delivery": "no_route_to_drop", "withdraw": "no_route_to_drop",
            "return": "no_route_home", "return_home": "no_route_home"}
STEP_M, REACH_M, HEADINGS = 0.05, 1.5, 16
PATH_STEP_M = 0.10  # the preview path's sample spacing


def _outline(geometry) -> Footprint:
    return Footprint(geometry.pallet_depth_m / 2, geometry.pallet_depth_m / 2, geometry.pallet_width_m / 2)


def _rect(pose, geometry) -> Rectangle:
    return Rectangle(pose[0], pose[1], geometry.pallet_depth_m, geometry.pallet_width_m, pose[2])


def _line(a: Pose2D, b: Pose2D) -> np.ndarray:
    n = max(1, math.ceil(math.hypot(b.x_m - a.x_m, b.y_m - a.y_m) / 0.04))
    f = np.linspace(0.0, 1.0, n + 1)
    return np.column_stack((a.x_m + f * (b.x_m - a.x_m), a.y_m + f * (b.y_m - a.y_m), np.full(n + 1, a.yaw_rad)))


def static_reason(item: str, pose, *, geometry, bounds: Bounds, occupancy: OccupancyGrid, truck=None, other=None,
                  clearance_m: float = 0.05) -> str | None:
    """Why ``pose`` (pallet centre, the truck's drive-in heading) cannot be used, or None. ``truck``: the rear-axle
    pose now; ``other``: the other placed item's pose."""
    if item not in ITEMS:
        raise ValueError(f"unknown item {item!r}")
    outline, pose = _outline(geometry), tuple(float(v) for v in pose)
    if not FootprintCollisionChecker([], outline, bounds).free(pose, 0.0):
        return OUTSIDE
    if not make_checker([], outline, bounds, occupancy).free(pose, 0.0):
        return ON_WALL
    if other is not None and not make_checker([_rect(other, geometry)], outline, bounds, occupancy).free(pose, 0.0):
        return OVERLAP
    if item == "pallet" and truck is not None:
        # the truck may stand at the zone's edge: only the pallet counts here
        wide = Bounds(bounds.x_min_m - 5, bounds.x_max_m + 5, bounds.y_min_m - 5, bounds.y_max_m + 5)
        if not FootprintCollisionChecker([_rect(pose, geometry)], geometry.unloaded_footprint, wide).free(truck, clearance_m):
            return ON_TRUCK
    at = site_poses(PalletSite(*pose), geometry)
    runs = ([("prealign", "inserted", geometry.unloaded_footprint), ("inserted", "extracted", geometry.loaded_footprint)]
            if item == "pallet" else
            [("predelivery", "delivery", geometry.loaded_footprint),
             ("delivery", "withdrawn", geometry.unloaded_footprint)])
    for a, b, footprint in runs:
        if not collision_free_path(_line(at[a], at[b]), [], footprint, bounds, margin_m=clearance_m, max_step_m=0.04,
                                   occupancy=occupancy):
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
            "move": None if reason is None else suggest_move(item, pose, **scene)}


def check_spots(spots: dict, first: str, *, truck=None, **scene) -> dict:
    """``check_static`` of both placed items against each other, the one just moved (``first``) before the other; the
    first bad one is the answer. ``spots``: item -> pose, or None while it is not placed."""
    other = {"pallet": "drop", "drop": "pallet"}
    got = None
    for item in (first, other[first]):
        if spots.get(item) is None:
            continue
        got = check_static(item, spots[item], truck=truck, other=spots.get(other[item]), **scene)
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


def check_route(pallet, drop, truck, home, *, geometry, bounds: Bounds, occupancy, planner=None, deadline=None) -> tuple:
    """(answer, plan): the whole mission planned from where the truck stands. The answer is ``check_static``'s shape
    with the path when it succeeds; a failed plan names the stage it stopped at."""
    start = Pose2D(*(float(v) for v in truck))
    scenario = TransportScenario(0, start, PalletSite(*pallet), PalletSite(*drop), (), bounds)
    plan = plan_transport(scenario, planner or make_transport_planner_config(), geometry=geometry,
                          return_to=Pose2D(*(float(v) for v in home)), occupancy=occupancy, deadline=deadline)
    if plan.success:
        return {"item": None, "state": "ok", "reason": None, "move": None, "path": route_poses(plan)}, plan
    stage, _, why = plan.status.partition(":")
    if stage == "approach" and why == "invalid_start":
        item, reason = "pallet", "truck_boxed"
    else:
        reason = NO_ROUTE.get(stage, "no_route")
        item = "drop" if reason == "no_route_to_drop" else "pallet"
    return {"item": item, "state": "bad", "reason": reason, "move": None, "path": [], "status": plan.status}, plan
