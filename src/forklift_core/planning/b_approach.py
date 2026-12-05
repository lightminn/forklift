"""B's approach-only planning (docs/plans/2026-12-06-recognition-bc-open.md, 10b-2 "Plan the approach only" and
"Range hull").

B drives from the observation stand to the C stop point, ``c_stop_distance_m`` from the lens to the pallet face, and
nothing after it. The approach is ``plan_transport``'s approach search plus its final straight; the straight is
``min(alignment_straight_m, d_now - c_stop - 0.10)`` floored at ``B_MIN_STRAIGHT_M`` (a shorter one is planned at the
floor with ``b_too_close``; a plan that reverses warns ``b_reverse``).

The target obstacle is ``range_rectangle``: a rectangle in the range frame that contains the pallet footprint at
every position of the range's box and every yaw of its interval. Its half extents use the exact maximum of the
rotated footprint's reach over the interval, so it is a superset of the plan's continuous Minkowski hull (1 degree
samples plus the sagitta) and is checked by the planner's rectangle collision as it is.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from forklift_core.planning.geometry import Pose2D, Rectangle
from forklift_core.planning.pallet_mission import (
    MissionPlan,
    PalletSite,
    SyntheticMissionGeometry,
    TransportScenario,
    _append_straight,
    _keepout_of,
    _search,
    _straight_plan,
    make_transport_planner_config,
    scenario_props,
    site_poses,
)

B_MIN_STRAIGHT_M = 0.30
B_STRAIGHT_MARGIN_M = 0.10


def b_straight_m(d_now_m: float, c_stop_m: float, alignment_m: float, floor_m: float = B_MIN_STRAIGHT_M,
                 margin_m: float = B_STRAIGHT_MARGIN_M) -> tuple[float, tuple[str, ...]]:
    """(straight length, warnings) for a start ``d_now_m`` from the lens to the face."""
    room = float(d_now_m) - float(c_stop_m) - float(margin_m)
    straight = min(float(alignment_m), room)
    if straight < floor_m:
        return float(floor_m), ("b_too_close",)
    return straight, ()


def b_geometry(geometry: SyntheticMissionGeometry, *, c_stop_distance_m: float, lens_to_fork_tip_m: float,
               straight_m: float) -> SyntheticMissionGeometry:
    """The mission geometry whose ``approach`` pose is B's stop: the lens ``c_stop_distance_m`` from the face."""
    gap = float(c_stop_distance_m) - float(lens_to_fork_tip_m)
    if not (math.isfinite(gap) and gap > 0.0 and math.isfinite(straight_m) and straight_m > 0.0):
        raise ValueError(f"b_geometry: the stop {c_stop_distance_m} m must lie beyond the fork tip "
                         f"({lens_to_fork_tip_m} m from the lens) and the straight {straight_m} m be positive")
    return replace(geometry, approach_gap_m=gap, alignment_straight_m=float(straight_m))


def lens_face_distance(geometry: SyntheticMissionGeometry, rear: Pose2D, pickup: PalletSite,
                       lens_to_fork_tip_m: float) -> float:
    """The lens-to-face distance along the pallet's axis of a rear-axle pose."""
    along = (pickup.x_m - rear.x_m) * math.cos(pickup.yaw_rad) + (pickup.y_m - rear.y_m) * math.sin(pickup.yaw_rad)
    return float(along - geometry.pallet_depth_m / 2 - geometry.axle_to_fork_tip_m + lens_to_fork_tip_m)


def _reach(a: float, b: float, half_rad: float) -> float:
    """max over |psi| <= half_rad of a*cos(psi) + b*|sin(psi)| (a, b >= 0)."""
    peak = math.atan2(b, a)
    psi = peak if peak <= half_rad else half_rad
    return a * math.cos(psi) + b * math.sin(psi)


def range_rectangle(centre, half_m: float, half_deg: float, depth_m: float, width_m: float, *,
                    grow_m: float = 0.0) -> Rectangle:
    """The conservative target rectangle of a pick range (centre x, y, yaw; position box +-``half_m`` on both
    axes; yaw +-``half_deg``), grown by ``grow_m`` on every side."""
    x, y, yaw = (float(v) for v in centre)
    half = math.radians(float(half_deg))
    if not (0.0 <= half < math.pi / 2 and half_m >= 0.0 and grow_m >= 0.0):
        raise ValueError("range_rectangle: half_deg in [0, 90), half_m and grow_m non-negative")
    along = float(half_m) + _reach(depth_m / 2, width_m / 2, half) + grow_m
    lateral = float(half_m) + _reach(width_m / 2, depth_m / 2, half) + grow_m
    return Rectangle(x, y, 2 * along, 2 * lateral, yaw)


@dataclass(frozen=True)
class BApproach:
    plan: MissionPlan
    straight_m: float
    warnings: tuple
    geometry: SyntheticMissionGeometry
    d_now_m: float


def plan_approach(scenario: TransportScenario, config=None, *, geometry: SyntheticMissionGeometry,
                  target_pickup: PalletSite, start_rear: Pose2D, c_stop_distance_m: float, lens_to_fork_tip_m: float,
                  pickup_bounds=None, occupancy=None, docking_occupancy=None, pickup_obstacle: Rectangle | None = None,
                  deadline=None, trace: list | None = None) -> BApproach:
    """B's approach alone (the ``plan_approach`` worker job): ``plan_transport``'s approach search and straight to
    the C stop point, no stage after it. ``pickup_obstacle``: the range rectangle (the scenario's pickup otherwise)."""
    config = config if config is not None else make_transport_planner_config()
    start = Pose2D(float(start_rear.x_m), float(start_rear.y_m), float(start_rear.yaw_rad))
    probe = b_geometry(geometry, c_stop_distance_m=c_stop_distance_m, lens_to_fork_tip_m=lens_to_fork_tip_m,
                       straight_m=geometry.alignment_straight_m)
    d_now = lens_face_distance(probe, start, target_pickup, lens_to_fork_tip_m)
    straight, warnings = b_straight_m(d_now, c_stop_distance_m, geometry.alignment_straight_m)
    geo = b_geometry(geometry, c_stop_distance_m=c_stop_distance_m, lens_to_fork_tip_m=lens_to_fork_tip_m,
                     straight_m=straight)

    def note(stage, result):
        if trace is not None:
            trace.append({"stage": stage, "status": result.status, "length_m": float(result.length_m),
                          "expansions": int(result.expanded_nodes)})
        return result

    def done(plan):
        warn = tuple(warnings)
        if plan.success and np.any(np.asarray(plan.approach.directions) < 0):
            warn = warn + ("b_reverse",)
        return BApproach(plan, straight, warn, geo, d_now)

    props = scenario_props(scenario)
    search_props = scenario_props(scenario, **_keepout_of(geo))
    pickup = site_poses(target_pickup, geo)
    pallet = pickup_obstacle if pickup_obstacle is not None else Rectangle(
        scenario.pickup.x_m, scenario.pickup.y_m, geo.pallet_depth_m, geo.pallet_width_m, scenario.pickup.yaw_rad)
    bounds = pickup_bounds if pickup_bounds is not None else scenario.bounds
    approach_config = replace(config, clearance_m=min(config.clearance_m, geo.approach_gap_m / 2))
    approach = note("approach_search", _search(start, pickup["prealign"], search_props + [pallet],
                                               geo.unloaded_footprint, bounds, approach_config,
                                               occupancy=occupancy, deadline=deadline))
    if not approach.success:
        return done(MissionPlan(False, f"approach:{approach.status}"))
    tail = note("approach_straight", _straight_plan(pickup["prealign"], pickup["approach"], 1, props + [pallet],
                                                    geo.unloaded_footprint, bounds, approach_config.clearance_m,
                                                    docking_occupancy if docking_occupancy is not None else occupancy))
    if not tail.success:
        return done(MissionPlan(False, f"approach:{tail.status}"))
    return done(MissionPlan(True, "approach_only", approach=_append_straight(approach, tail)))


__all__ = ["B_MIN_STRAIGHT_M", "BApproach", "b_geometry", "b_straight_m", "lens_face_distance", "plan_approach",
           "range_rectangle"]
