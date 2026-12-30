"""Synthetic ground-truth pallet transport geometry and path orchestration.

The sites are pallet centres, while every path pose references the rear axle.
This module neither detects pallets nor validates pocket clearance or physical
load handling. The simulation adapter supplies real asset bounds and executes
the distinct insertion, loading, transport, unloading, and withdrawal stages.
"""

import time
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from math import atan2, ceil, cos, floor, hypot, inf, pi, remainder, sin

import numpy as np

from forklift_core import determinism
from forklift_core._validation import _finite_scalar
from forklift_core.perception.pallet_geometry import (
    CARRIAGE_INSERTION_LIMIT_M,
    INSERTION_RESERVE_M,
    target_insertion_depth_m,
)

from .geometry import (
    Bounds,
    Footprint,
    FootprintCollisionChecker,
    Pose2D,
    Rectangle,
    collision_free_path,
    collision_free_pose,
)
from . import other_pallets as op
from .grid_collision import footprint_cells, make_checker
from .hybrid_astar import (
    PlannerConfig,
    PlanResult,
    _sample_arc,
    _wrap,
    first_step_free,
    obstacle_heuristic_field,
    plan_hybrid_astar,
    reconnect,
)

DEFAULT_TRANSPORT_CLEARANCE_M = 0.10
# Denser analytic-connection intervals tried, in order, when a mission search
# exhausts its expansions or finds no path. The search only reaches its goal
# through an exact analytic connection tried every N-th expansion, so whether a
# connectable node comes up on an N-th turn can flip with millimetres of goal
# change (G5 1020/1029, G2' seed 1, G2a seeds 4/7; 2026-10-02 planner/tracker
# plan). A search that succeeds at its own interval is never repeated.
FALLBACK_ANALYTIC_INTERVALS = (4, 2, 1)
# Tried first, at the original interval: a 0.2 m / 10 deg lattice can close its
# queue from a start it actually drove to while 0.1 m / 5 deg plans in about a
# second (second-evaluation seeds 2007, 2025; dev 1025). Ahead of the denser
# intervals it rescues the most bay and perturbed searches without losing any
# the intervals found (docs/plans/2026-10-02-second-eval-failure-fixes.md, P4).
# (xy_resolution_m, yaw_resolution_rad), or None for no lattice retry.
FALLBACK_FINE_LATTICE = (0.1, pi / 36)
# The extended ladder, tried only after every retry above has run out, so a
# search the earlier ladder solved keeps its path exactly
# (docs/plans/2026-10-03-transport-stage-fixes.md, T2). First the fine
# lattice again at this multiple of the caller's budget -- it has eight times
# the cells, and 30,000 ran out where 56,376 plans fourth-evaluation seed
# 4013's loaded transport; a factor, so a deliberately small budget stays
# small -- then the fine lattice with this primitive length: 0.25 m cannot
# leave seed 4020's start between two props, 0.10 m can at the same 0.10 m
# clearance. None/1 drops a step.
FALLBACK_FINE_BUDGET_FACTOR = 4
FALLBACK_FINE_PRIMITIVE_M = 0.10
# A start free at the clearance but inside the extra margin that encloses each
# primitive's swept footprint rejects every primitive, so the search ends after
# its root (fine-lattice dev seed 1006, 48 mrad off at a prop). Every retry at
# the same collision step is boxed in the same way; the whole ladder runs again
# at this step instead, whose smaller margin still encloses the swept footprint
# (docs/plans/2026-10-02-second-eval-failure-fixes.md, P6).
FALLBACK_BOXED_COLLISION_STEP_M = 0.01


def boxed_fallback_config(config: PlannerConfig) -> PlannerConfig:
    """The config the ladder retries a boxed start at (P6): the collision step FALLBACK_BOXED_COLLISION_STEP_M when that
    is finer than the config's own, else the config as it is."""
    if FALLBACK_BOXED_COLLISION_STEP_M is not None and FALLBACK_BOXED_COLLISION_STEP_M < config.collision_step_m:
        return replace(config, collision_step_m=FALLBACK_BOXED_COLLISION_STEP_M)
    return config


def boxed_start(result: PlanResult) -> bool:
    """A start every search attempt left after its root (docs/plans/2026-11-02-return-start-backoff-boxed.md D2): the
    result no_path, and each attempt exactly no_path with one node -- a tail timeout or late attempt, or any attempt that
    expanded more, is not."""
    attempts = tuple(result.search_attempts or ())
    return (result.status == "no_path" and bool(attempts)
            and all(a[1] == "no_path" and int(a[2]) == 1 for a in attempts))
_RETRIED_STATUSES = ("expansion_limit", "no_path")
# A search stopped by ``PlannerConfig.ladder_steps`` before it found or ruled out a way (the map screen's check)
LADDER_STOPPED = "ladder_stopped"
# The ladder's tail (docs/validation/2026-10-31-invalid-start-diagnosis.md 2(b), lead 2026-10-31): after every attempt
# above ran out, once more on the caller's position lattice with a 5 deg heading lattice and this multiple of the
# budget -- the same footprint, clearance, collision step and primitive. rxi_box15_aisle_rack_s1's prefix end closed
# the 0.2 m / 10 deg queue (353 expansions) and ran the 0.1 m / 5 deg one out at 120,000; 0.2 m / 5 deg planned it in
# 16,080 (10 s on an idle ws1 core, about 27 s at the 2.7x a running Isaac session gave that run's ladder). Only for a
# search without a deadline; its own wall cap bounds what a search that still fails costs, and a failed tail leaves the
# ladder's failure as the result, so a search the earlier ladder solved or failed ends as before apart from the time.
FALLBACK_TAIL_YAW_RAD = pi / 36
FALLBACK_TAIL_BUDGET_FACTOR = 4
FALLBACK_TAIL_WALL_S = 30.0
DEFAULT_TRANSPORT_PRIMITIVE_LENGTH_M = 0.25
# A way round another pallet not found within ``ROUND_PLAIN_S`` (a third of its time at most) is connected to its goal with
# gear changes in the last piece too, none of its legs shorter than this. Beside a pallet just put down the forward-only and
# reverse-only connections found none in the whole time the ways round have, and the truck stood with its load
# (docs/plans/2026-12-25-round-a-pallet-sooner.md). The plain ones first: theirs is the shorter way, with fewer gear changes.
ROUND_CONNECTION = {"goal_connection": "reeds_shepp", "rs_min_segment_m": 0.25}
ROUND_PLAIN_S = 20.0


# The mission ladder's margin rung (docs/plans/2026-12-11-mission-curvature-ladder.md, Codex plan review 1 Q3): under a
# wall budget or a shared deadline, the rung's own deadline is at most this share of what is left and this many seconds
# -- the rest stays for the ladder at the full limit (factory seed 13 needed 9.9 s of its 20 there at 0.2283).
MARGIN_RUNG_SHARE = 0.25
MARGIN_RUNG_WALL_S = 5.0


@dataclass
class SearchBudget:
    """A wall-clock budget for every search ladder on its own (priority-5 plan D7 CPU
    baseline: "재계획 시간 상한 20 s 는 사다리 전체에 적용한다"). Passed where a deadline
    goes, each _search turns it into a deadline from its own start, so one slow leg does
    not eat the next leg's time, and a ladder that ends after it -- even with a goal
    connection found past the last 256-expansion check -- fails as "timeout" (Codex D7
    3rd P2). ``spent_s`` collects every ladder's own wall time, in call order."""

    seconds: float
    spent_s: list = field(default_factory=list)


def _retries(config, extended=True):
    """The configs _search tries, in order, after config itself runs out."""
    fine = None
    if FALLBACK_FINE_LATTICE is not None:
        xy, yaw = FALLBACK_FINE_LATTICE
        fine = replace(
            config,
            xy_resolution_m=min(xy, config.xy_resolution_m),
            yaw_resolution_rad=min(yaw, config.yaw_resolution_rad),
        )
        # Not searched again when the config is already as fine; the extended
        # ladder below still uses it (Codex review, 2026-10-03).
        if fine != config:
            yield fine
    for denser in FALLBACK_ANALYTIC_INTERVALS:
        if denser < config.analytic_expansion_interval:
            yield replace(config, analytic_expansion_interval=denser)
    if not extended or fine is None:
        return
    if FALLBACK_FINE_BUDGET_FACTOR and FALLBACK_FINE_BUDGET_FACTOR > 1:
        fine = replace(
            fine, max_expansions=fine.max_expansions * FALLBACK_FINE_BUDGET_FACTOR
        )
        yield fine
    if (
        FALLBACK_FINE_PRIMITIVE_M is not None
        and FALLBACK_FINE_PRIMITIVE_M < fine.primitive_length_m
    ):
        yield replace(fine, primitive_length_m=FALLBACK_FINE_PRIMITIVE_M)


def _margin_rung(start, goal, obstacles, footprint, bounds, config, occupancy, deadline):
    """One attempt at ``config.margin_ratio`` of the curvature limit (docs/plans/2026-12-11-mission-curvature-ladder.md
    D2): its result and record. Its deadline: under a wall deadline at most MARGIN_RUNG_SHARE of what is left and
    MARGIN_RUNG_WALL_S; deterministic, the caller's deadline or the cap (the rung's switch is then its expansion cap,
    not the clock, and a return past the cap ends the run); none otherwise. A path back after its deadline is not taken."""
    ratio = float(config.margin_ratio)
    rung = replace(config, curvature_limit_inv_m=config.curvature_limit_inv_m * ratio, margin_ratio=None)
    begun = time.monotonic()
    if determinism.enabled():
        own = deadline if deadline is not None else determinism.deadline(MARGIN_RUNG_WALL_S, now=begun)
    elif deadline is not None:
        own = min(deadline, begun + min(max(deadline - begun, 0.0) * MARGIN_RUNG_SHARE, MARGIN_RUNG_WALL_S))
    else:
        own = None
    extra = {} if occupancy is None else {"occupancy": occupancy}
    if own is not None:
        extra["deadline"] = own
    result = plan_hybrid_astar(start, goal, obstacles, footprint, bounds, rung, **extra)
    ended = time.monotonic()
    late = own is not None and ended > own
    if late and determinism.enabled():
        determinism.timed_out("margin_rung")
    adopted = bool(result.success) and not late
    record = {"ratio": ratio, "curvature_inv_m": float(rung.curvature_limit_inv_m),
              "status": f"{result.status}:late" if (late and result.success) else str(result.status),
              "expanded": int(result.expanded_nodes), "wall_s": float(ended - begun), "adopted": adopted}
    return result, record


def margin_record(result) -> dict:
    """A leg record's curvature-ladder fields (docs/plans/2026-12-11-mission-curvature-ladder.md D3): the margin rung's
    record and the final path's source -- "margin", "limit" (the ladder at the full limit), "turnaround" (the return
    turnaround replaced the search's path) or None (no path). Empty when no rung ran, so such a record is as before."""
    margin = getattr(result, "margin_attempt", None)
    if margin is None:
        return {}
    if not getattr(result, "success", False):
        source = None
    elif margin.get("replaced_by"):
        source = str(margin["replaced_by"])
    else:
        source = "margin" if margin.get("adopted") else "limit"
    return {"margin_attempt": margin, "path_source": source}


NARROW_MORE_M = 0.02  # a narrow aisle's way is looked for this much wider first: its clearance is all the drive permission asks for, and
# a truck 1-2 cm aside of a way drawn at it is stopped, and stopped again on the same way planned again (ws1 33862, 25 min)


def _approach_clearance_m(config, geometry) -> float:
    """The clearance the approach is searched at: not over half the stopping gap before the pallet, except in a narrow aisle, whose
    search ends the alignment straight earlier: less than the permission's own had it stopped beside the block opposite."""
    if getattr(config, "spot_turns", False):
        return config.clearance_m
    return min(config.clearance_m, geometry.approach_gap_m / 2)


def _narrow_search(start, goal, obstacles, footprint, bounds, config, occupancy, deadline, share: float = 1.0) -> PlanResult:
    """``config.spot_turns``: a short usual search, then lining up with the goal and turning on the spot. The whole ladder, which
    takes minutes to say no in an aisle hardly longer than the truck, only after these. ``share``: of the time there is."""
    from forklift_core.planning import spot_turn

    now = time.monotonic()
    until = {SearchBudget: lambda: now + float(deadline.seconds), op.WayLimit: lambda: deadline.now(),
             type(None): lambda: inf}.get(type(deadline), lambda: deadline)()
    until = min(until, now + determinism.budget(spot_turn.MISSION_WALL_S))
    until = now + share * (until - now) if until < inf else until
    return spot_turn.search(start, goal, obstacles, footprint, bounds, config, occupancy=occupancy, deadline=until)


def _search(
    start, goal, obstacles, footprint, bounds, config, extended=True, occupancy=None, deadline=None
) -> PlanResult:
    """plan_hybrid_astar, retried on a finer lattice, then at denser analytic
    intervals, then (``extended``) on the fine lattice with more budget and a
    shorter primitive, if it runs out. With ``config.margin_ratio`` set, one
    attempt at that share of the curvature limit first (``_margin_rung``)."""
    if getattr(config, "spot_turns", False):
        began, config = time.monotonic(), replace(config, spot_turns=False)
        for more, share in ((NARROW_MORE_M, 0.5), (0.0, 1.0)):
            got = _narrow_search(start, goal, obstacles, footprint, bounds, replace(config, clearance_m=config.clearance_m + more),
                                 occupancy, deadline, share)
            if got.success:
                break
        if got.success:
            if isinstance(deadline, SearchBudget):
                deadline.spent_s.append(time.monotonic() - began)
            return replace(got, analytic_expansion_interval=config.analytic_expansion_interval, search_attempts=())
        if config.ladder_steps == 0:
            if isinstance(deadline, SearchBudget):
                deadline.spent_s.append(time.monotonic() - began)
            return replace(got, status=LADDER_STOPPED if got.status in (*_RETRIED_STATUSES, "timeout") else got.status, search_attempts=())
        if isinstance(deadline, op.WayLimit):
            deadline.given_s += time.monotonic() - began  # as the margin rung's
    budget = deadline if isinstance(deadline, SearchBudget) else None
    if budget is not None:
        started = time.monotonic()
        deadline = started + float(budget.seconds)
    way = deadline if isinstance(deadline, op.WayLimit) else None
    if way is not None:
        deadline = way.now()
        if not way.plain and config.goal_connection != ROUND_CONNECTION["goal_connection"]:
            now = time.monotonic()
            short = op.WayLimit(now + min(ROUND_PLAIN_S, (deadline - now) / 3))
            short.plain, short.cap = True, way.cap
            plain = _search(start, goal, obstacles, footprint, bounds, config, extended, occupancy, deadline=short)
            if plain.success or plain.status not in (*_RETRIED_STATUSES, "timeout", LADDER_STOPPED):
                way.given_s += short.given_s
                return plain
            way.given_s += time.monotonic() - now  # the second one starts anew: it has the whole time a way has
            deadline = way.now()
            config = replace(config, **ROUND_CONNECTION)
    margin = cap = None
    if getattr(config, "margin_ratio", None) is not None:
        if deadline is None and determinism.enabled():
            # deterministic with no caller deadline (Codex impl review 1 P2): the cap from the search's start bounds the
            # rung and is checked when the ladder returns -- the ladder itself still runs without a deadline, as before
            cap = determinism.deadline(MARGIN_RUNG_WALL_S)
        rung_result, margin = _margin_rung(start, goal, obstacles, footprint, bounds, config, occupancy,
                                           deadline if cap is None else cap)
        if margin["adopted"]:
            if budget is not None:
                budget.spent_s.append(time.monotonic() - started)
            return replace(rung_result, analytic_expansion_interval=config.analytic_expansion_interval,
                           search_attempts=(), margin_attempt=margin)
        if way is not None:
            way.given_s += margin["wall_s"]  # this try's time is not the way's
            deadline = way.now()
        if deadline is not None and time.monotonic() > deadline:
            # no time left for the ladder at the limit (Codex plan review 3 P2: a shared deadline is checked too)
            if budget is not None:
                budget.spent_s.append(time.monotonic() - started)
            determinism.timed_out("search_ladder")
            return replace(_timed_out(rung_result), search_attempts=(), margin_attempt=margin)
    attempts = []
    closed = []  # configs whose queue closed (no_path), budget aside

    attempts_config = []
    # the last search's nodes for the denser intervals after it: (its config, its nodes, its result, the intervals tried)
    kept = None

    def again(attempt_config, extra):
        """The search, or its answer off the kept nodes where only the interval differs (``hybrid_astar.reconnect``)."""
        nonlocal kept
        if kept is not None and kept[1] and replace(
                attempt_config, analytic_expansion_interval=kept[0].analytic_expansion_interval) == kept[0]:
            result = reconnect(kept[1], kept[2], kept[3], goal, obstacles, footprint, bounds, attempt_config, **extra)
            kept[3].append(attempt_config.analytic_expansion_interval)
            return result
        first = kept is None or len(kept[1]) == 1  # 1: a boxed start, searched again at a finer collision step
        trail = [] if first else None
        result = plan_hybrid_astar(start, goal, obstacles, footprint, bounds, attempt_config, **extra,
                                   **({"trail": trail} if first else {}))
        if first and trail and result.status in _RETRIED_STATUSES:
            kept = (attempt_config, trail, result, [attempt_config.analytic_expansion_interval])
        return result

    def attempt(attempt_config, own_deadline=None):
        attempts_config.append(attempt_config)
        # Without a grid the call is exactly the pre-grid one.
        extra = {} if occupancy is None else {"occupancy": occupancy}
        if own_deadline is not None:
            extra["deadline"] = own_deadline
        elif deadline is not None:
            extra["deadline"] = deadline
        result = again(attempt_config, extra)
        attempts.append(
            (
                attempt_config.analytic_expansion_interval,
                result.status,
                int(result.expanded_nodes),
                attempt_config.xy_resolution_m,
                attempt_config.yaw_resolution_rad,
                attempt_config.collision_step_m,
                attempt_config.primitive_length_m,
                attempt_config.max_expansions,
                int(getattr(result, "pruned_children", 0)),
                int(getattr(result, "superseded_pops", 0)),
            )
        )
        return result

    result = attempt(config)
    interval = config.analytic_expansion_interval
    if (
        result.status == "no_path"
        and result.expanded_nodes == 1
        and FALLBACK_BOXED_COLLISION_STEP_M is not None
        and FALLBACK_BOXED_COLLISION_STEP_M < config.collision_step_m
    ):
        config = boxed_fallback_config(config)
        result = attempt(config)
    steps = getattr(config, "ladder_steps", None)
    for retry in _retries(config, extended):
        if result.status == "timeout":
            break
        if steps is not None and len(attempts) >= steps and not result.success and result.status in _RETRIED_STATUSES:
            result = replace(result, status=LADDER_STOPPED)  # the rest of the ladder (and the tail) not searched
            break
        if result.status == "no_path":
            closed.append(replace(attempts_config[-1], max_expansions=1))
        if result.success or result.status not in _RETRIED_STATUSES:
            break
        # A queue that closed closes again with more budget: skip it.
        if replace(retry, max_expansions=1) in closed:
            continue
        result = attempt(retry)
        interval = retry.analytic_expansion_interval
    # The tail only for a search without a deadline (the release replans): a budgeted or shared deadline keeps the ladder
    # it had -- a tail would spend the time the caller's next candidate needs, and tie a deterministic result to the
    # clock (Codex review P2 2-3).
    if steps is not None and len(attempts) >= steps and not result.success and result.status in _RETRIED_STATUSES:
        result = replace(result, status=LADDER_STOPPED)  # the limit met on the ladder's last step: no tail either
    if (extended and deadline is None and FALLBACK_TAIL_YAW_RAD is not None and not result.success
            and result.status in _RETRIED_STATUSES):
        tail = replace(config, yaw_resolution_rad=min(FALLBACK_TAIL_YAW_RAD, config.yaw_resolution_rad),
                       max_expansions=config.max_expansions * FALLBACK_TAIL_BUDGET_FACTOR)
        if tail not in attempts_config:
            ladder_result = result
            tail_deadline = time.monotonic() + determinism.budget(FALLBACK_TAIL_WALL_S)
            tail_result = attempt(tail, own_deadline=tail_deadline)
            if time.monotonic() > tail_deadline:
                # back past its cap (the search checks the clock every 256 expansions): deterministic, the run ends
                # (D6); off, a failed tail (Codex review P2 1)
                determinism.timed_out("search_ladder_tail")
                attempts[-1] = (attempts[-1][0], f"{attempts[-1][1]}:late", *attempts[-1][2:])  # not counted a success
                tail_result = ladder_result
            if tail_result.success:
                result, interval = tail_result, tail.analytic_expansion_interval
            else:
                result = ladder_result
    if budget is not None:
        ended = time.monotonic()
        budget.spent_s.append(ended - started)
        if ended > deadline and result.status != "timeout":
            determinism.timed_out("search_ladder")
            result = _timed_out(result)
    elif margin is not None and deadline is not None and time.monotonic() > deadline and result.status != "timeout":
        # a shared deadline with a rung spent first: a ladder back past it with a kept path is not installed (Codex plan
        # review 3 P2; without the rung the caller's own deadline handling stands as before)
        determinism.timed_out("search_ladder")
        result = _timed_out(result)
    elif cap is not None and time.monotonic() > cap:
        determinism.timed_out("search_ladder")  # past the deterministic cap: the run ends here (it is on)
    if margin is not None:
        result = replace(result, margin_attempt=margin)
    return replace(
        result, analytic_expansion_interval=interval, search_attempts=tuple(attempts)
    )


def _timed_out(result: PlanResult) -> PlanResult:
    """A result that came back after its budget: a timeout, its path dropped."""
    return replace(
        result, success=False, status="timeout", poses=np.empty((0, 3)),
        directions=np.empty(0, dtype=np.int8), curvatures_inv_m=np.empty(0), length_m=0.0,
    )


# Plan D7 CPU judgement (2026-10-08, judge_rerun.json, combination 3): the goal connection
# tries Reeds-Shepp words as well as Dubins, and a connection longer than the straight-line
# distance + 4 m waits for the search instead of being taken at once. Penalties and D7b
# stay at their defaults. Applied by the runner's --d7-planner (Isaac D7 off/on).
D7_PLANNER_OPTIONS = {"goal_connection": "reeds_shepp", "shot_cap_m": 4.0}


def make_transport_planner_config(**overrides: float | int) -> PlannerConfig:
    """Build mission/observation defaults while allowing explicit replay settings.

    Generic PlannerConfig defaults stay independent. Callers may override any
    planner field, including primitive length and expansion budget.
    """
    return replace(
        PlannerConfig(
            primitive_length_m=DEFAULT_TRANSPORT_PRIMITIVE_LENGTH_M,
            clearance_m=DEFAULT_TRANSPORT_CLEARANCE_M,
        ),
        **overrides,
    )


@dataclass(frozen=True)
class AssetSpec:
    """Actual asset URI and adapter-measured axis-aligned nominal dimensions."""

    uri: str
    length_m: float
    width_m: float
    height_m: float

    def __post_init__(self) -> None:
        if not isinstance(self.uri, str) or not self.uri.strip():
            raise ValueError("asset URI must be nonempty")
        for value in (self.length_m, self.width_m, self.height_m):
            if _finite_scalar(value, "asset dimension") <= 0:
                raise ValueError("asset dimensions must be positive")


@dataclass(frozen=True)
class PalletSite:
    """Pallet centre and fork insertion heading in the world frame."""

    x_m: float
    y_m: float
    yaw_rad: float

    def __post_init__(self) -> None:
        for value in (self.x_m, self.y_m, self.yaw_rad):
            _finite_scalar(value, "pallet site")


@dataclass(frozen=True)
class PlacedProp:
    asset: AssetSpec
    rectangle: Rectangle


@dataclass(frozen=True)
class TransportScenario:
    seed: int
    start_rear: Pose2D
    pickup: PalletSite
    destination: PalletSite
    props: tuple[PlacedProp, ...]
    bounds: Bounds
    # the pallets that are not the target, on the real truck (other_pallets.OthersOnRoute); None: planned as before
    others: op.OthersOnRoute | None = field(default=None, metadata={"record_omit_default": True})


# Stage tags on a prop's asset uri (docs/plans/2026-10-22-slot-anchored-neighbours.md 2.4): a session's delivered
# neighbour is two props -- SEARCH_TAG at its estimate for every search and straight, SLOT_TAG at its slot in the goal's
# frame for the two straights inside the slot (the delivery straight and the withdraw). Untagged props are in both.
SEARCH_TAG, SLOT_TAG = "@search", "@slot"


# The LiDAR plane (docs/plans/2026-10-23-planner-permission-clearance.md P1c): the obstacle layer only sees props
# taller than this, and paints each of its hits wider than the prop (the mark radius), so the searches keep those
# props ``SyntheticMissionGeometry.lidar_keepout_m`` wider on each side; the fixed straights keep them at their size.
LIDAR_PLANE_M = 1.05


def scenario_props(scenario: TransportScenario, stage: str = "search", *, keepout_m: float = 0.0,
                   plane_m: float = LIDAR_PLANE_M) -> list[Rectangle]:
    """The obstacle rectangles of ``scenario`` a check at ``stage`` sees: "search" leaves out the slot-stage props,
    "slot" (the delivery straight and the withdraw) the search-stage ones. A scene without tags gives one list.
    ``keepout_m`` > 0 grows every prop taller than ``plane_m`` by that much on each side (the searches, P1c)."""
    if stage not in ("search", "slot"):
        raise ValueError(f"unknown stage {stage!r}")
    drop = SLOT_TAG if stage == "search" else SEARCH_TAG
    kept = [p for p in scenario.props if not p.asset.uri.endswith(drop)]
    if keepout_m <= 0.0:
        return [p.rectangle for p in kept]
    return [Rectangle(p.rectangle.x_m, p.rectangle.y_m, p.rectangle.length_m + 2 * keepout_m,
                      p.rectangle.width_m + 2 * keepout_m, p.rectangle.yaw_rad)
            if p.asset.height_m > plane_m else p.rectangle for p in kept]


def _keepout_of(geometry) -> dict:
    """scenario_props' keepout arguments from a geometry; one without the P1c fields (a stand-in in a test or an older
    caller) plans as before."""
    return {"keepout_m": float(getattr(geometry, "lidar_keepout_m", 0.0)),
            "plane_m": float(getattr(geometry, "lidar_plane_m", LIDAR_PLANE_M))}


def lidar_visible_props(scenario: TransportScenario, stage: str = "search",
                        plane_m: float = LIDAR_PLANE_M) -> list[Rectangle]:
    """The rectangles, at their size, of the props at ``stage`` taller than the LiDAR plane ``plane_m``."""
    drop = SLOT_TAG if stage == "search" else SEARCH_TAG
    return [p.rectangle for p in scenario.props if not p.asset.uri.endswith(drop) and p.asset.height_m > plane_m]


@dataclass(frozen=True)
class SyntheticMissionGeometry:
    """Explicit provisional/synthetic geometry, never measured robot calibration.

    Axle x=-0.34 m and fork tip x=0.95 m in the provisional base frame imply
    unloaded front=1.29 m. Unloaded half-width 0.36 m encloses the steered
    tire corners: 0.255 + 0.135*sin(0.45) + 0.05*cos(0.45) = 0.358743 m.
    The 0.60 m pallet and 0.36 m penetration imply
    inserted axle 1.23 m behind pallet centre and loaded front=1.53 m.
    """

    unloaded_footprint: Footprint = Footprint(1.29, 0.17, 0.36)
    pallet_depth_m: float = 0.60
    pallet_width_m: float = 0.80
    axle_to_fork_tip_m: float = 1.29  # Independent of the unloaded front envelope.
    approach_gap_m: float = 0.10  # Standoff, not planner clearance_m.
    alignment_straight_m: float = 0.80
    delivery_straight_m: float = 0.70
    extraction_m: float = 0.65
    withdrawal_m: float = 0.55
    spawn_clearance_m: float = 0.12
    carriage_limit_m: float = CARRIAGE_INSERTION_LIMIT_M  # Pass the run's model limit.
    insertion_reserve_m: float = INSERTION_RESERVE_M  # Policy; diagnostic sweeps only.
    # P1c (docs/plans/2026-10-23-planner-permission-clearance.md): how much wider the searches keep the props taller
    # than lidar_plane_m. Off (0) by default; a record leaves both out while they hold their defaults.
    lidar_keepout_m: float = field(default=0.0, metadata={"record_omit_default": True})
    lidar_plane_m: float = field(default=LIDAR_PLANE_M, metadata={"record_omit_default": True})
    # the pallet kind's own insertion depth in place of the 0.6 rule (``target_insertion_depth_m``); None: the rule
    kind_insert_m: float | None = field(default=None, metadata={"record_omit_default": True})

    inserted_offset_m: float = field(init=False)
    approach_offset_m: float = field(init=False)
    prealign_offset_m: float = field(init=False)
    predelivery_offset_m: float = field(init=False)
    loaded_footprint: Footprint = field(init=False)

    def __post_init__(self) -> None:
        d = target_insertion_depth_m(
            self.pallet_depth_m, self.carriage_limit_m, self.insertion_reserve_m, self.kind_insert_m
        )
        inserted = self.axle_to_fork_tip_m + self.pallet_depth_m / 2 - d
        approach = (
            self.axle_to_fork_tip_m + self.pallet_depth_m / 2 + self.approach_gap_m
        )
        prealign = approach + self.alignment_straight_m
        predelivery = inserted + self.delivery_straight_m
        loaded = Footprint(
            max(self.unloaded_footprint.front_m, inserted + self.pallet_depth_m / 2),
            self.unloaded_footprint.rear_m,
            max(self.unloaded_footprint.half_width_m, self.pallet_width_m / 2),
        )
        object.__setattr__(self, "inserted_offset_m", inserted)
        object.__setattr__(self, "approach_offset_m", approach)
        object.__setattr__(self, "prealign_offset_m", prealign)
        object.__setattr__(self, "predelivery_offset_m", predelivery)
        object.__setattr__(self, "loaded_footprint", loaded)

        if not (np.isfinite(self.lidar_keepout_m) and self.lidar_keepout_m >= 0.0 and np.isfinite(self.lidar_plane_m)):
            raise ValueError("lidar_keepout_m must be a finite non-negative length and lidar_plane_m finite")
        for value in (
            self.pallet_depth_m,
            self.pallet_width_m,
            self.axle_to_fork_tip_m,
            self.approach_gap_m,
            self.alignment_straight_m,
            self.delivery_straight_m,
            self.inserted_offset_m,
            self.approach_offset_m,
            self.prealign_offset_m,
            self.extraction_m,
            self.predelivery_offset_m,
            self.withdrawal_m,
            self.spawn_clearance_m,
        ):
            if _finite_scalar(value, "mission geometry") <= 0:
                raise ValueError("mission geometry distances must be positive")
        if not self.prealign_offset_m > self.approach_offset_m > self.inserted_offset_m:
            raise ValueError("prealign, approach, inserted offsets must be decreasing")
        if self.predelivery_offset_m <= self.inserted_offset_m:
            raise ValueError("predelivery must precede the inserted delivery pose")


@dataclass(frozen=True)
class MissionPlan:
    """Every runnable path, or no paths if any stage failed -- except a transport search stopped by
    ``PlannerConfig.ladder_steps`` (the map screen's check), which keeps the approach, insert and extract before it.

    Load after insert, unload after transport. Stop at every stage boundary
    and every gear-change cusp. Pocket collision checks are adapter-owned.

    `return_home` is planned only when the caller asks for it, so a mission
    that does not return keeps exactly the five stages it had before.
    """

    success: bool
    status: str
    approach: PlanResult | None = None
    insert: PlanResult | None = None
    extract: PlanResult | None = None
    transport: PlanResult | None = None
    withdraw: PlanResult | None = None
    return_home: PlanResult | None = None
    # a refused plan's pallets in the way (PlanResult.other_pallets["blocking"])
    blocking_pallets: tuple = field(default=(), metadata={"record_omit_default": True})
    # a refused plan's search ended with its time, not with no way: more time may find one
    out_of_time: bool = field(default=False, metadata={"record_omit_default": True})


def _others_of(scenario, geometry) -> tuple:
    """(the other pallets and the supports of a leg, by its name; the empty truck's parts; the loaded truck's)."""
    got = getattr(scenario, "others", None)
    if got is None:
        return (lambda leg: ()), (), ()
    return got.on, tuple(got.parts), (*got.parts, op.load_part(geometry, got.load))


def others_blocking(kind: str, scenario, geometry, way):
    """``op.meets_steps`` for a way of the ``transport`` or ``return`` leg."""
    others, empty, loaded = _others_of(scenario, geometry)
    return op.meets_steps(way, loaded if kind == "transport" else empty, others(kind))


def _round(scenario, search, *a, even_failed: bool = False) -> PlanResult:
    """``op.route`` within the time the scenario gives the ways round the other pallets."""
    got = getattr(scenario, "others", None)
    return op.route(search, *a, budget_s=None if got is None else got.budget_s, even_failed=even_failed)


def _failed(stage: str, result: PlanResult) -> MissionPlan:
    return MissionPlan(False, f"{stage}:{result.status}",
                       blocking_pallets=tuple((result.other_pallets or {}).get("blocking", ())),
                       out_of_time=_ran_out(result))


def _ran_out(result: PlanResult) -> bool:
    return result.status == "timeout" or bool((result.other_pallets or {}).get("out_of_time"))


def _late_too(first: PlanResult, again: PlanResult) -> PlanResult:
    """``again``, tried after ``first`` failed: a way ``first`` did not look for to its end leaves its failure open too."""
    if again.success or not _ran_out(first) or _ran_out(again):
        return again
    return replace(again, other_pallets={**(again.other_pallets or {}), "out_of_time": True})


def site_poses(
    site: PalletSite,
    geometry: SyntheticMissionGeometry | None = None,
) -> dict[str, Pose2D]:
    """Convert a pallet centre into rear-axle poses along its insertion axis."""
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    offsets = {
        "inserted": geometry.inserted_offset_m,
        "approach": geometry.approach_offset_m,
        "prealign": geometry.prealign_offset_m,
        "extracted": geometry.inserted_offset_m + geometry.extraction_m,
        "delivery": geometry.inserted_offset_m,
        "predelivery": geometry.predelivery_offset_m,
        "withdrawn": geometry.inserted_offset_m + geometry.withdrawal_m,
    }
    return {
        name: Pose2D(
            site.x_m - distance * cos(site.yaw_rad),
            site.y_m - distance * sin(site.yaw_rad),
            site.yaw_rad,
        )
        for name, distance in offsets.items()
    }


def _swept_reservation(start: Pose2D, end: Pose2D, footprint: Footprint):
    distance = float(np.hypot(end.x_m - start.x_m, end.y_m - start.y_m))
    centre = Pose2D((start.x_m + end.x_m) / 2, (start.y_m + end.y_m) / 2, start.yaw_rad)
    swept = Footprint(
        footprint.front_m + distance / 2,
        footprint.rear_m + distance / 2,
        footprint.half_width_m,
    )
    return centre, swept


def destination_reservations(
    destination: PalletSite, geometry: SyntheticMissionGeometry | None = None
) -> list[tuple[Pose2D, Footprint]]:
    """Body rectangles swept by the loaded delivery and the unloaded withdrawal.

    Each entry is a centre pose and a footprint around it. Anything placed near
    a destination must leave these free; they do not guarantee a route there.
    """
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    poses = site_poses(destination, geometry)
    return [
        _swept_reservation(
            poses["predelivery"], poses["delivery"], geometry.loaded_footprint
        ),
        _swept_reservation(
            poses["delivery"], poses["withdrawn"], geometry.unloaded_footprint
        ),
    ]


def _reservations(start, pickup, destination, geometry):
    pickup_poses = site_poses(pickup, geometry)
    return [
        (start, geometry.unloaded_footprint),
        _swept_reservation(
            pickup_poses["prealign"],
            pickup_poses["inserted"],
            geometry.unloaded_footprint,
        ),
        _swept_reservation(
            pickup_poses["inserted"],
            pickup_poses["extracted"],
            geometry.loaded_footprint,
        ),
        *destination_reservations(destination, geometry),
    ]


def make_scenario(
    seed: int,
    assets: Sequence[AssetSpec],
    obstacle_count: int = 4,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    max_attempts: int = 2000,
) -> TransportScenario:
    """Seeded placement in the synthetic clear factory bay, with bounded work.

    Props reserve their measured horizontal asset bounds, and the whole swept
    docking/extraction/withdrawal body rectangles are reserved analytically.
    Failed placement raises ValueError without silently replacing the seed.
    Geometric reservations do not guarantee that Hybrid A* finds a route.
    """
    if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0:
        raise ValueError("seed must be a nonnegative integer")
    if (
        isinstance(obstacle_count, bool)
        or not isinstance(obstacle_count, int)
        or obstacle_count < 0
    ):
        raise ValueError("obstacle_count must be a nonnegative integer")
    if (
        isinstance(max_attempts, bool)
        or not isinstance(max_attempts, int)
        or max_attempts <= 0
    ):
        raise ValueError("max_attempts must be a positive integer")
    if obstacle_count and not assets:
        raise ValueError("assets are required to place obstacles")
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    rng = np.random.default_rng(seed)
    bounds = Bounds(-3.0, 4.7, -1.75, 3.05)
    start = Pose2D(-2.34, 0, 0)
    for _ in range(max_attempts):
        pickup = PalletSite(
            float(rng.uniform(2.6, 3.6)),
            float(rng.uniform(-0.2, 1.5)),
            float(rng.uniform(-12, 12) * pi / 180),
        )
        destination = PalletSite(
            float(rng.uniform(-0.2, 0.9)),
            float(rng.uniform(-0.65, 1.9)),
            float(rng.uniform(-10, 10) * pi / 180),
        )
        reservations = _reservations(start, pickup, destination, geometry)
        if all(
            collision_free_pose(
                pose, [], footprint, bounds, margin_m=geometry.spawn_clearance_m
            )
            for pose, footprint in reservations
        ):
            break
    else:
        raise ValueError(f"could not place pallet sites for seed {seed}")
    props = []
    for _ in range(max_attempts):
        if len(props) == obstacle_count:
            return TransportScenario(
                seed, start, pickup, destination, tuple(props), bounds
            )
        asset = assets[int(rng.integers(len(assets)))]
        rectangle = Rectangle(
            float(rng.uniform(-0.8, 3.4)),
            float(rng.uniform(-1.1, 2.4)),
            asset.length_m,
            asset.width_m,
            float(rng.uniform(-pi, pi)),
        )
        prop_pose = Pose2D(rectangle.x_m, rectangle.y_m, rectangle.yaw_rad)
        prop_footprint = Footprint(
            asset.length_m / 2, asset.length_m / 2, asset.width_m / 2
        )
        if not collision_free_pose(
            prop_pose,
            [p.rectangle for p in props],
            prop_footprint,
            bounds,
            margin_m=geometry.spawn_clearance_m,
        ):
            continue
        if any(
            not collision_free_pose(
                pose,
                [rectangle],
                footprint,
                bounds,
                margin_m=geometry.spawn_clearance_m,
            )
            for pose, footprint in reservations
        ):
            continue
        props.append(PlacedProp(asset, rectangle))
    if len(props) == obstacle_count:
        return TransportScenario(seed, start, pickup, destination, tuple(props), bounds)
    raise ValueError(
        f"could not place {obstacle_count} props for seed {seed} after {max_attempts} attempts"
    )


def _straight_path(start, goal, direction, success=True, status="success") -> PlanResult:
    """The straight way itself, nothing checked."""
    distance = float(np.hypot(goal.x_m - start.x_m, goal.y_m - start.y_m))
    count = max(1, ceil(distance / 0.04))
    fractions = np.linspace(0, 1, count + 1)
    poses = np.column_stack(
        (
            start.x_m + fractions * (goal.x_m - start.x_m),
            start.y_m + fractions * (goal.y_m - start.y_m),
            np.full(count + 1, start.yaw_rad),
        )
    )
    return PlanResult(
        success,
        status,
        poses,
        np.full(count + 1, direction, dtype=np.int8),
        np.zeros(count + 1),
        distance,
        0,
    )


def _straight_plan(start, goal, direction, obstacles, footprint, bounds, clearance_m, occupancy=None):
    way = _straight_path(start, goal, direction)
    if not collision_free_path(
        way.poses, obstacles, footprint, bounds, margin_m=clearance_m, max_step_m=0.04,
        occupancy=occupancy,
    ):
        return PlanResult(
            False,
            "straight_collision",
            np.empty((0, 3)),
            np.empty(0, dtype=np.int8),
            np.empty(0),
            0.0,
            0,
        )
    return way


def withdraw_from_stop(start, length_m, obstacles, footprint, bounds, clearance_m, occupancy=None, pallet=None,
                       others=None):
    """The withdraw straight from where the truck stands (transport plan PR-b 1): back along the stop's own heading,
    ``length_m`` long, checked as the mission plan's withdraw (``_straight_plan``: the unloaded footprint, the slot
    props, the planning grid -- the start pose too). Returns the plan and its evidence: on a collision the samples the
    footprint hits, their count and the first of them (the grid keeps no source of a return, so no cause is told --
    ``withdraw_plan_blocked`` records it as unattributed). ``pallet`` (before the lower, Codex PR-b round 4 P1):
    ``{"pose", "length_m", "width_m"}`` where the pallet will be put down -- its outline must be free of the props and
    the grid too (no clearance: it is the load's own outline), else ``pallet_outline_collision``. ``others``
    (other_pallets.OthersOnRoute): the pallets that are not the target, by the truck's real outline. Blocked on a grid
    that carries its ``near`` one, it is checked on that (a far wall grown as from near, plan 2026-12-17-far-growth-replan)
    with the clearance, then without: the truck stands where it was let drive to, and the hits keep their own growth;
    ``near_growth`` in the evidence says so, with the first failure."""
    def on(grid, clear_m):
        return _withdraw_on(start, length_m, obstacles, footprint, bounds, clear_m, grid, pallet, others)

    plan, evidence = on(occupancy, clearance_m)
    if plan.success or getattr(occupancy, "near", None) is None:
        return plan, evidence
    near = occupancy.near_grid()
    for clear_m in (clearance_m, 0.0):
        again, evidence_near = on(near, clear_m)
        if again.success:
            return again, {**evidence_near, "near_growth": plan.status, "near_clearance_m": float(clear_m)}
    return plan, evidence


def _withdraw_on(start, length_m, obstacles, footprint, bounds, clearance_m, occupancy, pallet, others):
    """``withdraw_from_stop`` on one grid at one clearance."""
    if pallet is not None:
        half_ = float(pallet["length_m"]) / 2
        outline_ = Footprint(half_, half_, float(pallet["width_m"]) / 2)
        at_ = np.asarray(pallet["pose"], dtype=float)
        checker_ = (FootprintCollisionChecker(obstacles, outline_, bounds) if occupancy is None
                    else make_checker(obstacles, outline_, bounds, occupancy))
        if not checker_.free(at_, 0.0):
            return (PlanResult(False, "pallet_outline_collision", np.empty((0, 3)), np.empty(0, dtype=np.int8),
                               np.empty(0), 0.0, 0),
                    {"pallet_outline_blocked": True, "pallet_pose": [float(v) for v in at_]})
        put_ = {} if others is None else op.judged([at_], ((half_, half_, float(pallet["width_m"]) / 2, 0.0),),
                                                   others.under_load())
        on_ = put_.get("at_start", [])
        if on_:  # the load would be put down on another pallet
            return (PlanResult(False, "pallet_outline_collision", np.empty((0, 3)), np.empty(0, dtype=np.int8),
                               np.empty(0), 0.0, 0, other_pallets={"blocking": on_}),
                    {"pallet_outline_blocked": True, "pallet_pose": [float(v) for v in at_], "blocking_pallets": on_})
    goal = Pose2D(start.x_m - length_m * cos(start.yaw_rad), start.y_m - length_m * sin(start.yaw_rad), start.yaw_rad)
    plan = _straight_plan(start, goal, -1, obstacles, footprint, bounds, clearance_m, occupancy)
    if plan.success:
        plan = op.straight(plan, *((others.on("withdraw"), others.parts) if others is not None else ((), ())))
        if plan.success and pallet is not None and put_.get("close"):
            plan = op.merged(plan, replace(plan, other_pallets=put_))
        return plan, ({} if plan.success else {"blocking_pallets": list(plan.other_pallets["blocking"])})
    count = max(1, ceil(float(length_m) / 0.04))
    fractions = np.linspace(0, 1, count + 1)
    samples = np.column_stack((start.x_m + fractions * (goal.x_m - start.x_m),
                               start.y_m + fractions * (goal.y_m - start.y_m), np.full(count + 1, start.yaw_rad)))
    checker = (FootprintCollisionChecker(obstacles, footprint, bounds) if occupancy is None
               else make_checker(obstacles, footprint, bounds, occupancy))
    hit = [k for k, pose in enumerate(samples) if not checker.free(pose, clearance_m)]
    return plan, {"blocked_samples": len(hit), "samples": len(samples),
                  "first_blocked": None if not hit else [float(v) for v in samples[hit[0]]],
                  "first_blocked_m": None if not hit else float(fractions[hit[0]] * float(length_m))}


NOT_SEARCHED = "not_searched"


def _unsearched_leg(start, goal) -> PlanResult:
    """The straight line between two places where a leg will be planned (``plan_transport(search_later_legs=False)``):
    nothing checked, its status ``not_searched`` -- the runner plans the leg before it drives it."""
    dx, dy = goal.x_m - start.x_m, goal.y_m - start.y_m
    if hypot(dx, dy) < 0.04:  # the same place: a tracker still needs a path
        dx, dy = 0.04 * cos(start.yaw_rad), 0.04 * sin(start.yaw_rad)
    yaw = atan2(dy, dx)
    way = _straight_path(Pose2D(start.x_m, start.y_m, yaw), Pose2D(start.x_m + dx, start.y_m + dy, yaw), 1,
                         False, NOT_SEARCHED)
    way.poses[-1, 2] = goal.yaw_rad  # its end is the goal itself, not a place near it on another heading
    return way


def _append_straight(first, second):
    poses = np.concatenate((first.poses, second.poses[1:]))
    directions = np.concatenate((first.directions, second.directions[1:]))
    curvatures = np.concatenate((first.curvatures_inv_m, second.curvatures_inv_m[1:]))
    if len(poses) > 1:
        directions[0], curvatures[0] = directions[1], curvatures[1]
    return PlanResult(
        True,
        "success",
        poses,
        directions,
        curvatures,
        first.length_m + second.length_m,
        first.expanded_nodes + second.expanded_nodes,
        analytic_expansion_interval=first.analytic_expansion_interval,
        search_attempts=first.search_attempts,
        pruned_children=first.pruned_children + second.pruned_children,
        superseded_pops=first.superseded_pops + second.superseded_pops,
        cycles_queued=first.cycles_queued + second.cycles_queued,
        cycles_in_path=first.cycles_in_path + second.cycles_in_path,
        shots_capped=first.shots_capped + second.shots_capped,
        shot_fallback=first.shot_fallback or second.shot_fallback,
        root_shot=first.root_shot,
        cycles_generated=first.cycles_generated + second.cycles_generated,
        exit_prefix=first.exit_prefix,  # the transport's exit prefix (ExitPrefix) through its delivery straight
        margin_attempt=first.margin_attempt,  # the search's margin rung, whose path this is (curvature ladder D3)
        other_pallets=op.merged(first, second).other_pallets,
    )


@dataclass(frozen=True)
class ExitPrefix:
    """The straight reverse a loaded transport leg starts with (docs/plans/2026-10-22-riibotics-trailer-exit.md D1):
    until the loaded footprint keeps ``clearance_m`` from every rectangle of ``obstacles`` -- the walls the obstacle
    layer's LiDAR sees, whose band (about 0.2 m) the planner's clearance (0.10 m) does not keep -- in ``step_m`` steps up to
    ``cap_m``. The Riibotics trailer stopped when the transport's first turn swung the pallet, still in the trailer
    mouth, into that band (t1_trailer, 2026-10-21)."""

    obstacles: tuple
    clearance_m: float
    step_m: float = 0.05
    cap_m: float = 1.0

    def __post_init__(self) -> None:
        obstacles = tuple(self.obstacles)
        if not all(isinstance(r, Rectangle) for r in obstacles):
            raise TypeError("exit obstacles must be Rectangles")
        object.__setattr__(self, "obstacles", obstacles)
        for name in ("clearance_m", "step_m", "cap_m"):
            if not np.isfinite(getattr(self, name)):
                raise ValueError(f"exit prefix {name} must be finite")
        if self.clearance_m <= 0 or self.step_m <= 0 or self.cap_m < 0:
            raise ValueError("exit prefix clearance and step must be positive, its cap non-negative")


def _footprint_corners(pose: Pose2D, footprint: Footprint) -> np.ndarray:
    c, s = cos(pose.yaw_rad), sin(pose.yaw_rad)
    local = ((footprint.front_m, footprint.half_width_m), (-footprint.rear_m, footprint.half_width_m),
             (-footprint.rear_m, -footprint.half_width_m), (footprint.front_m, -footprint.half_width_m))
    return np.array([(pose.x_m + c * u - s * v, pose.y_m + s * u + c * v) for u, v in local])


def _rectangle_corners(r: Rectangle) -> np.ndarray:
    c, s = cos(r.yaw_rad), sin(r.yaw_rad)
    hl, hw = r.length_m / 2, r.width_m / 2
    return np.array([(r.x_m + c * u - s * v, r.y_m + s * u + c * v) for u, v in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))])


def _separated(a: np.ndarray, b: np.ndarray) -> bool:
    """Whether two convex quadrilaterals are apart (a separating axis among their edge normals)."""
    for poly in (a, b):
        for i in range(4):
            edge = poly[(i + 1) % 4] - poly[i]
            axis = np.array((-edge[1], edge[0]))
            pa, pb = a @ axis, b @ axis
            if pa.max() < pb.min() or pb.max() < pa.min():
                return True
    return False


def _point_segment(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    t = 0.0 if not ab.any() else float(np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0))
    return float(np.hypot(*(p - (a + t * ab))))


def footprint_clearance_m(pose: Pose2D, footprint: Footprint, rectangles) -> float:
    """The smallest distance between the footprint at ``pose`` and any of ``rectangles`` (0 when one overlaps, inf for
    none)."""
    corners = _footprint_corners(pose, footprint)
    best = inf
    for rect in rectangles:
        other = _rectangle_corners(rect)
        if not _separated(corners, other):
            return 0.0
        for p, q in ((corners, other), (other, corners)):
            for point in p:
                for i in range(4):
                    best = min(best, _point_segment(point, q[i], q[(i + 1) % 4]))
    return best


def _reversed_by(pose: Pose2D, distance_m: float) -> Pose2D:
    return Pose2D(pose.x_m - distance_m * cos(pose.yaw_rad), pose.y_m - distance_m * sin(pose.yaw_rad), pose.yaw_rad)


def exit_prefix_length_m(start: Pose2D, footprint: Footprint, exit_prefix: ExitPrefix) -> float | None:
    """The shortest straight reverse from ``start`` (0, step, 2 step, ... cap) after which ``footprint`` keeps the exit
    clearance from the exit obstacles; None when none within the cap does."""
    steps = int(floor(exit_prefix.cap_m / exit_prefix.step_m + 1e-9))
    for k in range(steps + 1):
        distance = k * exit_prefix.step_m
        if footprint_clearance_m(_reversed_by(start, distance), footprint, exit_prefix.obstacles) >= exit_prefix.clearance_m:
            return distance
    return None


def failed_plan_reason(result: PlanResult) -> str:
    """A failed plan's status, with the unmet exit prefix or return-start backoff that came before it -- the attempt the
    final status may hide (``invalid_start (exit_prefix unmet:search_no_path)``); the status alone otherwise."""
    notes = [f"{name} {record['status']}" for name in ("exit_prefix", "start_backoff")
             for record in [getattr(result, name, None)]
             if isinstance(record, dict) and str(record.get("status", "")).startswith("unmet")]
    return result.status if not notes else f"{result.status} ({', '.join(notes)})"


def _join_prefix(prefix: PlanResult, search: PlanResult, record: dict, field_: str = "exit_prefix") -> PlanResult:
    """The straight reverse then the search from its end, the search's own records kept; ``record`` goes in
    ``field_`` (exit_prefix, or start_backoff for the return-start backoff)."""
    poses = np.concatenate((prefix.poses, search.poses[1:]))
    directions = np.concatenate((prefix.directions, search.directions[1:]))
    curvatures = np.concatenate((prefix.curvatures_inv_m, search.curvatures_inv_m[1:]))
    directions[0], curvatures[0] = directions[1], curvatures[1]
    return replace(search, poses=poses, directions=directions, curvatures_inv_m=curvatures,
                   length_m=prefix.length_m + search.length_m, **{field_: record})


def _transport_search(start, goal, props, footprint, bounds, config, *, occupancy=None, deadline=None,
                      exit_prefix: ExitPrefix | None = None, straight_props=None) -> PlanResult:
    """The loaded transport search; with ``exit_prefix`` it starts with the straight reverse ExitPrefix asks for, checked
    against the props, bounds and grid at the search's clearance. Without a clear pose within the cap, a straight the
    props refuse, or no search from the prefix's end, the plain search from ``start``, its record saying why."""
    def plain() -> PlanResult:
        return _search(start, goal, props, footprint, bounds, config, occupancy=occupancy, deadline=deadline)

    if exit_prefix is None:
        return plain()
    record = {"start": [float(start.x_m), float(start.y_m), float(start.yaw_rad)], "clearance_m": exit_prefix.clearance_m,
              "step_m": exit_prefix.step_m, "cap_m": exit_prefix.cap_m, "length_m": 0.0}
    distance = exit_prefix_length_m(start, footprint, exit_prefix)
    if distance is None:
        return replace(plain(), exit_prefix={**record, "status": "unmet:clearance"})
    if distance == 0:
        return replace(plain(), exit_prefix={**record, "status": "clear",
                                             "min_clearance_m": footprint_clearance_m(start, footprint, exit_prefix.obstacles)})
    end = _reversed_by(start, distance)
    # the prefix is a fixed straight: the props at their size when the search sees them grown (P1c)
    straight = _straight_plan(start, end, -1, props if straight_props is None else straight_props, footprint, bounds,
                              config.clearance_m, occupancy)
    if not straight.success:
        return replace(plain(), exit_prefix={**record, "status": "unmet:straight_collision"})
    search = _search(end, goal, props, footprint, bounds, config, occupancy=occupancy, deadline=deadline)
    if not search.success:
        # the plain search's status is the result's (an in-slot start says invalid_start); the prefix end's own search
        # -- the failure that sent it there -- is kept beside it (docs/validation/2026-10-31-invalid-start-diagnosis.md)
        end_search = {"status": search.status, "attempts": [list(a) for a in search.search_attempts]}
        return replace(plain(), exit_prefix={**record, "status": f"unmet:search_{search.status}",
                                             "end_search": end_search})
    return _join_prefix(straight, search, {**record, "status": "prefix", "length_m": distance,
                                            "min_clearance_m": footprint_clearance_m(end, footprint, exit_prefix.obstacles)})


# Return-start backoff (docs/plans/2026-10-27-return-start-withdraw-extension.md R3): the step the distances are tried
# at, how far past the first clear one the truck goes, and the cap the runner's switch passes when on. Policy values.
RETURN_START_BACKOFF_STEP_M = 0.01
RETURN_START_BACKOFF_PAD_M = 0.03
RETURN_START_BACKOFF_CAP_M = 0.30
# a limit past this one (the real blocked return's 1.20 m, 2026-12-17) is taken only where this one gives no return
# (_backed_off): a return that worked under it stays the same plan
RETURN_START_BACKOFF_NEAR_M = 0.60


def return_start_backoff(start: Pose2D, obstacles, footprint: Footprint, bounds: Bounds, clearance_m: float,
                         slot_props, straight_clearance_m: float, limit_m: float, *, occupancy=None,
                         step_m: float = RETURN_START_BACKOFF_STEP_M, pad_m: float = RETURN_START_BACKOFF_PAD_M,
                         first_step_config: PlannerConfig | None = None) -> dict:
    """R3: straight back from ``start`` along its heading, ``step_m`` at a time up to ``limit_m``. A distance d is clear
    when (a) the pose d back passes the return's own start check (``obstacles``, bounds and grid at ``clearance_m``) and
    (b) the straight from ``start`` to it keeps ``straight_clearance_m`` from ``slot_props``, the bounds and the grid --
    the props in the start's own frame, so a start already inside a grown estimate can still back away (agy review 5).
    The advice is the first clear d, ``last_m`` the end of the run of clear distances from it; the backoff is
    min(advice + pad, last, limit), taken only when it reaches advice + one step ("prefix"), else "unmet:clipped";
    no clear d within the limit is "unmet:no_advice".

    ``first_step_config`` (F2'', docs/plans/2026-11-02-return-start-backoff-boxed.md D3): (a) is also that the search
    can take a first step from the pose -- first_step_free on the ladder's boxed-start config of the search's own
    travel config -- and the record says so ("check")."""
    checker = make_checker(obstacles, footprint, bounds, occupancy)
    record = {"start": [float(start.x_m), float(start.y_m), float(start.yaw_rad)], "limit_m": float(limit_m),
              "step_m": float(step_m), "pad_m": float(pad_m), "advice_m": None, "last_m": None, "length_m": 0.0}
    step_config = None if first_step_config is None else boxed_fallback_config(first_step_config)
    if step_config is not None:
        record["check"] = "first_step"
    advice = last = None
    for k in range(1, int(floor(limit_m / step_m + 1e-9)) + 1):
        d = round(k * step_m, 6)
        end = _reversed_by(start, d)
        clear = checker.free((end.x_m, end.y_m, end.yaw_rad), clearance_m) and (
            step_config is None or first_step_free((end.x_m, end.y_m, end.yaw_rad), checker, step_config)) and _straight_plan(
            start, end, -1, slot_props, footprint, bounds, straight_clearance_m, occupancy).success
        if clear:
            advice = d if advice is None else advice
            last = d
        elif advice is not None:
            break
    if advice is None:
        return {**record, "status": "unmet:no_advice"}
    length = round(min(advice + pad_m, last, limit_m), 6)
    record.update(advice_m=advice, last_m=last)
    if length < advice + step_m - 1e-9:
        return {**record, "status": "unmet:clipped"}
    return {**record, "status": "prefix", "length_m": length}


def backoff_blockers(start: Pose2D, footprint: Footprint, bounds: Bounds, clearance_m: float, slot_props,
                     straight_clearance_m: float, limit_m: float, occupancy, step_m: float = RETURN_START_BACKOFF_STEP_M) -> dict:
    """Why no distance back within ``limit_m`` was clear, for the operator: ``here`` -- the truck's outline meets
    something where it stands (it may be ahead) -- ``behind`` -- it meets something new ``at_m`` back -- or ``near`` -- it meets nothing to the limit, and the pose there is still within
    ``clearance_m``; with the occupied cells met there (``cells_xy``, at most 20; none: a prop, the bounds, or not
    known). Judged pose by pose: a short straight's own check grows the outline between its samples, so its failure is
    no place (Codex 2026-12-17)."""
    checker = make_checker(slot_props, footprint, bounds, occupancy)
    at, kind, margin = round(floor(limit_m / step_m + 1e-9) * step_m, 6), "near", clearance_m
    for k in range(int(floor(limit_m / step_m + 1e-9)) + 1):
        d = round(k * step_m, 6)
        back = _reversed_by(start, d)
        if not checker.free((back.x_m, back.y_m, back.yaw_rad), straight_clearance_m):
            at, kind, margin = d, "here" if k == 0 else "behind", straight_clearance_m
            break
    end = _reversed_by(start, at)
    grid = getattr(occupancy, "body", occupancy)
    cells = [] if grid is None else footprint_cells(grid, footprint, (end.x_m, end.y_m, end.yaw_rad), margin)
    return {"kind": kind, "at_m": at, "cells_xy": [list(c) for c in cells[:20]]}


def _return_search(start, goal, props, footprint, bounds, config, *, occupancy=None, deadline=None, slot_props=(),
                   straight_clearance_m: float = 0.0, backoff_m: float = 0.0, backoff_boxed: bool = False) -> PlanResult:
    """The mission plan's return_home search from the withdrawal end; with ``backoff_m`` > 0 an invalid start backs
    straight off first (_backed_off, R2 1), and with ``backoff_boxed`` a boxed one too (F2''). With 0 it is the plain
    search."""
    def plan_from(start_: Pose2D) -> PlanResult:
        return _search(start_, goal, props, footprint, bounds, config, occupancy=occupancy, deadline=deadline)

    return _backed_off(start, plan_from(start), plan_from, props, footprint, bounds, config.clearance_m,
                       list(slot_props), straight_clearance_m, backoff_m, occupancy,
                       boxed_config=config if backoff_boxed else None)


def _backed_off(start: Pose2D, direct: PlanResult, plan_from, obstacles, footprint, bounds, clearance_m, slot_props,
                straight_clearance_m, limit_m, occupancy, *, boxed_config: PlannerConfig | None = None) -> PlanResult:
    """R4: ``direct`` (the return planned from ``start``) when it is not an invalid start or no backoff is asked for;
    else the straight reverse R3 gives, then ``plan_from(end)`` joined after it. A backoff not found keeps ``direct``,
    and a failed return from its end gives that failure; both carry the record in ``start_backoff``.

    ``boxed_config`` (F2'', docs/plans/2026-11-02-return-start-backoff-boxed.md, the search's own travel config): a
    boxed start (boxed_start) backs off too (D2); either trigger's distances must let the search take a first step
    (D3); the record says which trigger; and a failed return from the end keeps ``direct``, with the end search's
    attempts in the record, so a caller's own fallback on an invalid start still runs (D6)."""
    boxed = boxed_config is not None and boxed_start(direct)
    if limit_m <= 0.0 or (direct.status != "invalid_start" and not boxed):
        return direct
    if limit_m > RETURN_START_BACKOFF_NEAR_M:
        near = _backed_off(start, direct, plan_from, obstacles, footprint, bounds, clearance_m, slot_props,
                           straight_clearance_m, RETURN_START_BACKOFF_NEAR_M, occupancy, boxed_config=boxed_config)
        if near.success:
            return near
    record = return_start_backoff(start, obstacles, footprint, bounds, clearance_m, slot_props, straight_clearance_m,
                                  limit_m, occupancy=occupancy, first_step_config=boxed_config)
    if boxed_config is not None:
        record["trigger"] = "boxed" if boxed else "invalid_start"
    if record["status"] != "prefix":
        if limit_m > RETURN_START_BACKOFF_NEAR_M and record["status"] == "unmet:no_advice":  # the real blocked return's
            record["blocked_by"] = backoff_blockers(start, footprint, bounds, clearance_m, slot_props,
                                                    straight_clearance_m, limit_m, occupancy)
        return replace(direct, start_backoff=record)
    end = _reversed_by(start, record["length_m"])
    straight = _straight_plan(start, end, -1, slot_props, footprint, bounds, straight_clearance_m, occupancy)
    rest = plan_from(end)
    if not rest.success:
        failed = {**record, "status": f"unmet:search_{rest.status}", "length_m": 0.0}
        if boxed_config is not None:
            return replace(direct, start_backoff={**failed, "end_search_attempts": [list(a) for a in rest.search_attempts]})
        return replace(rest, start_backoff=failed)
    return _join_prefix(straight, rest, record, "start_backoff")


def keepout_exit_prefix(scenario: TransportScenario, geometry: SyntheticMissionGeometry, clearance_m: float,
                        exit_prefix: ExitPrefix | None = None) -> ExitPrefix | None:
    """The loaded transport's exit prefix under P1c: ``exit_prefix`` when one is given; with a keepout, a straight
    reverse until the loaded footprint is 1.5 (G + clearance) + 0.01 m clear of the LiDAR-visible props at their size
    -- the search then starts outside the band it keeps (the prefix measures a Euclidean gap, the search inflates
    along the body's axes, up to sqrt 2 apart at a corner); otherwise None."""
    keep = _keepout_of(geometry)
    if exit_prefix is not None or keep["keepout_m"] <= 0.0:
        return exit_prefix
    visible = lidar_visible_props(scenario, plane_m=keep["plane_m"])
    if not visible:
        return None
    return ExitPrefix(tuple(visible), 1.5 * (keep["keepout_m"] + clearance_m) + 0.01)


def plan_observation_leg(
    scenario: TransportScenario,
    waypoint: Pose2D,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    start_rear: Pose2D | None = None,
    pickup_bounds: Bounds | None = None,
    extended: bool = True,
    occupancy=None,
    pickup_obstacle: Rectangle | None = None,
    deadline=None,
) -> PlanResult:
    """Plan a separate leg to the observation waypoint at full clearance.

    occupancy / pickup_obstacle (priority-5 plan): a LiDAR occupancy grid and
    the rectangle that stands for the unrecognised pallet (the pickup zone
    prior) instead of scenario.pickup; pass a scenario without props then.

    Like plan_transport's target/obstacle split, scenario.pickup is an obstacle,
    not the goal of this leg.
    start_rear optionally replaces scenario.start_rear with the measured rear pose.
    pickup_bounds optionally confines the leg as in plan_transport.
    extended=False keeps the search to the earlier ladder: the runner tries
    every candidate that way first, so a candidate that only the extended
    ladder reaches never jumps ahead of one the earlier ladder planned.
    """
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    obstacles, footprint, bounds = leg_obstacles(
        "observe", scenario, geometry, pickup_obstacle=pickup_obstacle, pickup_bounds=pickup_bounds
    )
    return _search(
        start_rear if start_rear is not None else scenario.start_rear,
        waypoint,
        obstacles,
        footprint,
        bounds,
        config,
        extended,
        occupancy,
        deadline,
    )


def observation_start_checker(
    scenario: TransportScenario,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    pickup_bounds: Bounds | None = None,
    occupancy=None,
    pickup_obstacle: Rectangle | None = None,
    **_unused,
):
    """The start check plan_observation_leg's search makes (hybrid_astar's ``invalid_start``), from the same inputs
    and the same construction: ``(free, clearance_m)`` with ``free(pose, clearance_m) -> bool`` (persistent console
    plan D13 item 6). Extra keyword arguments (the leg's ``deadline``) are accepted and ignored."""
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    obstacles, footprint, bounds = leg_obstacles(
        "observe", scenario, geometry, pickup_obstacle=pickup_obstacle, pickup_bounds=pickup_bounds
    )
    checker = make_checker(obstacles, footprint, bounds, occupancy)
    return checker.free, float(config.clearance_m)


def backoff_advice(free, clearance_m: float, start: Pose2D, *, step_m: float = 0.05, limit_m: float = 1.0,
                   deadline: float | None = None, clock=time.monotonic) -> dict:
    """How far straight back from ``start`` the start check passes (persistent console plan D13 item 6).

    The poses at ``step_m`` steps up to ``limit_m``: before the first one the start check passes, each must be free
    at clearance 0 (the body passes there -- a wall behind blocks the way); then ``backoff_m`` is that first
    distance and ``backoff_max_m`` the last one passing without a break (a distance not checked is never advised).
    Nothing within the limit: ``backoff_m`` None with ``within_m``; the way blocked first: ``blocked_at_m``. A
    ``deadline`` (``clock`` time) checked before and at every pose: spent, ``{"skipped": "deadline"}`` -- never a
    partial search reported as nothing found."""
    if deadline is not None and clock() >= deadline:
        determinism.timed_out("backoff_advice")
        return {"skipped": "deadline"}
    bx, by = -cos(start.yaw_rad), -sin(start.yaw_rad)
    first = last = None
    for k in range(1, int(round(limit_m / step_m)) + 1):
        if deadline is not None and clock() >= deadline:
            determinism.timed_out("backoff_advice")
            return {"skipped": "deadline"}
        d = round(k * step_m, 6)
        pose = (start.x_m + d * bx, start.y_m + d * by, start.yaw_rad)
        if free(pose, clearance_m):
            if first is None:
                first = d
            last = d
            continue
        if first is not None:
            break
        if not free(pose, 0.0):
            return {"backoff_m": None, "blocked_at_m": d, "from_rear": [start.x_m, start.y_m, start.yaw_rad]}
    if first is None:
        return {"backoff_m": None, "within_m": float(limit_m), "from_rear": [start.x_m, start.y_m, start.yaw_rad]}
    return {"backoff_m": first, "backoff_max_m": last, "from_rear": [start.x_m, start.y_m, start.yaw_rad]}


def straight_start_advice(free, clearance_m: float, start: Pose2D, direction: int, *, step_m: float = 0.01,
                          limit_m: float = 0.30) -> dict:
    """backoff_advice along the start's heading in ``direction`` (-1 back, +1 forward): the first distance at which
    the start check passes, every pose before it free at clearance 0 (docs/plans/2026-10-26-observe-start-backoff.md
    B3; backoff_advice itself stays the console's)."""
    d_ = -1.0 if direction < 0 else 1.0
    bx, by = d_ * cos(start.yaw_rad), d_ * sin(start.yaw_rad)
    first = last = None
    for k in range(1, int(round(limit_m / step_m)) + 1):
        d = round(k * step_m, 6)
        pose = (start.x_m + d * bx, start.y_m + d * by, start.yaw_rad)
        if free(pose, clearance_m):
            if first is None:
                first = d
            last = d
            continue
        if first is not None:
            break
        if not free(pose, 0.0):
            return {"backoff_m": None, "blocked_at_m": d, "direction": int(d_)}
    if first is None:
        return {"backoff_m": None, "within_m": float(limit_m), "direction": int(d_)}
    return {"backoff_m": first, "backoff_max_m": last, "direction": int(d_)}


def final_straight_prefix(path: PlanResult, keep_m: float) -> PlanResult | None:
    """The approach up to where its final forward straight still has keep_m left.

    Online SLAM plan v3.6: the truck stops there to see the pallet again
    before docking, so only that last straight runs on odometry. The final
    straight is found by walking back over forward, zero-curvature segments
    (so a 0.7999999 m straight still counts -- Codex v3.6 P1); the cut is at
    its start, or further along when it is longer than keep_m. None when the
    path does not end in such a straight at least keep_m long.
    """
    poses = np.asarray(path.poses, dtype=float)
    directions = np.asarray(path.directions)
    curvatures = np.asarray(path.curvatures_inv_m)
    if len(poses) < 3:
        return None
    steps = np.hypot(*np.diff(poses[:, :2], axis=0).T)
    start = len(poses) - 1
    while start > 0 and directions[start] > 0 and abs(curvatures[start]) < 1e-9:
        start -= 1
    remaining = np.concatenate((np.cumsum(steps[::-1])[::-1], [0.0]))
    tolerance = 1e-6
    if remaining[start] < keep_m - tolerance:
        return None
    cut = start
    while cut + 1 < len(poses) and remaining[cut + 1] >= keep_m - tolerance:
        cut += 1
    if cut < 1:
        # A path that is all one forward straight still needs somewhere to
        # drive before the capture (Codex v3.6 re-review P2); none here.
        return None
    return replace(
        path,
        poses=poses[: cut + 1],
        directions=directions[: cut + 1],
        curvatures_inv_m=curvatures[: cut + 1],
        length_m=float(steps[:cut].sum()),
    )


def straight_from_pose(
    current: Pose2D,
    line_start: Pose2D,
    line_end: Pose2D,
    *,
    max_lateral_m: float,
    max_yaw_rad: float,
    min_length_m: float,
    step_m: float = 0.04,
) -> tuple[PlanResult | None, dict]:
    """The final straight re-drawn from where the truck stands (plan v3.6).

    After the near capture the new pallet estimate moves the straight by a few
    centimetres; a Hybrid A* search from an offset start makes a manoeuvre
    with gear changes (Codex v3.6 P2), which would then run held. Instead the
    truck's pose is projected on the new line and the path is the rest of
    that line; the tracker takes out the offset. None (with the measured
    offsets) when the truck is too far off the line, turned too far, or has
    less than min_length_m of it left.
    """
    heading = np.array([cos(line_start.yaw_rad), sin(line_start.yaw_rad)])
    normal = np.array([-heading[1], heading[0]])
    offset = np.array([current.x_m - line_start.x_m, current.y_m - line_start.y_m])
    along = float(offset @ heading)
    lateral = float(offset @ normal)
    yaw = float(np.arctan2(np.sin(current.yaw_rad - line_start.yaw_rad), np.cos(current.yaw_rad - line_start.yaw_rad)))
    total = float(np.hypot(line_end.x_m - line_start.x_m, line_end.y_m - line_start.y_m))
    # Behind the line start the straight begins at the truck's own projection,
    # not at the start: cutting a negative along to 0 began the path ahead of
    # the truck (plan v10 D7c, Codex v10 2nd P1-4).
    left = total - along
    record = {"along_m": along, "lateral_m": lateral, "yaw_rad": yaw, "length_left_m": left}
    if abs(lateral) > max_lateral_m or abs(yaw) > max_yaw_rad or left < min_length_m:
        return None, record
    begin = np.array([line_start.x_m, line_start.y_m]) + along * heading
    count = max(1, ceil(left / step_m))
    fractions = np.linspace(0.0, 1.0, count + 1)
    xy = begin + fractions[:, None] * (np.array([line_end.x_m, line_end.y_m]) - begin)
    poses = np.column_stack((xy, np.full(count + 1, line_start.yaw_rad)))
    return (
        PlanResult(
            True,
            "success",
            poses,
            np.ones(count + 1, dtype=np.int8),
            np.zeros(count + 1),
            left,
            0,
        ),
        record,
    )


def correction_point_offsets(
    trajectory,
    line_start: Pose2D,
    *,
    face_distance,
    points_m: Sequence[float],
) -> list[dict]:
    """Where a rolled-out approach crosses the near-field correction points (plan D8 S4c-3).

    face_distance(pose) is the estimated fork tip to pallet face at a trajectory pose (rear
    axle x, y, yaw) as the runner's correction trigger measures it. For each point d, the
    first pose whose distance is within d, the pose before it (None when the first pose
    already is) and the offsets of the crossing pose to the line from line_start (along,
    lateral, heading -- as straight_from_pose records them); pose and offsets are None when
    the trajectory never comes that close.
    """
    heading = np.array([cos(line_start.yaw_rad), sin(line_start.yaw_rad)])
    normal = np.array([-heading[1], heading[0]])
    origin = np.array([line_start.x_m, line_start.y_m])
    poses = np.asarray(trajectory, dtype=float).reshape(-1, 3)
    distances = [float(face_distance(pose)) for pose in poses]
    out = []
    for point in points_m:
        entry = {"point_m": float(point), "pose": None, "offsets": None}
        for i, (pose, distance) in enumerate(zip(poses, distances, strict=True)):
            if distance <= point + 1e-12:
                offset = pose[:2] - origin
                entry.update(
                    pose=[float(v) for v in pose],
                    face_distance_m=distance,
                    previous_pose=[float(v) for v in poses[i - 1]] if i else None,
                    previous_face_distance_m=distances[i - 1] if i else None,
                    offsets={
                        "along_m": float(offset @ heading),
                        "lateral_m": float(offset @ normal),
                        "yaw_rad": float(np.arctan2(np.sin(pose[2] - line_start.yaw_rad), np.cos(pose[2] - line_start.yaw_rad))),
                    },
                )
                break
        out.append(entry)
    return out


def leg_obstacles(
    kind: str,
    scenario: TransportScenario,
    geometry: SyntheticMissionGeometry | None = None,
    *,
    pickup_obstacle: Rectangle | None = None,
    pickup_bounds: Bounds | None = None,
) -> tuple[list[Rectangle], Footprint, Bounds]:
    """(rectangles, footprint, bounds) the transport, return or observation leg's search checks
    besides its grid: the props, plus the delivered pallet on the return and the pallet (or the
    rectangle standing for it) on the observation leg; the loaded outline in transport. One source
    for plan_transport_leg, plan_return_leg, plan_observation_leg and the recoveries that check a
    sweep against them (plan 2026-10-04-lidar-obstacle-map, obstacle recovery v4 E2 ①, cusp
    position stall v7)."""
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    props = scenario_props(scenario, **_keepout_of(geometry))
    if kind == "observe":
        pallet = pickup_obstacle if pickup_obstacle is not None else Rectangle(
            scenario.pickup.x_m,
            scenario.pickup.y_m,
            geometry.pallet_depth_m,
            geometry.pallet_width_m,
            scenario.pickup.yaw_rad,
        )
        return props + [pallet], geometry.unloaded_footprint, (
            pickup_bounds if pickup_bounds is not None else scenario.bounds
        )
    if kind == "transport":
        return props, geometry.loaded_footprint, scenario.bounds
    if kind == "return":
        delivered = Rectangle(
            scenario.destination.x_m,
            scenario.destination.y_m,
            geometry.pallet_depth_m,
            geometry.pallet_width_m,
            scenario.destination.yaw_rad,
        )
        return props + [delivered], geometry.unloaded_footprint, scenario.bounds
    raise ValueError(f"unknown leg {kind!r}")


def plan_transport_leg(
    scenario: TransportScenario,
    start_rear: Pose2D,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    travel_config: PlannerConfig | None = None,
    occupancy=None,
    deadline=None,
    exit_prefix: ExitPrefix | None = None,
) -> PlanResult:
    """The loaded transport leg alone, from ``start_rear`` to the delivery pose (with ``exit_prefix``, starting with
    its straight reverse -- ExitPrefix).

    The same search and final straight as plan_transport's transport stage, for
    replanning from the measured pose when a gear cusp stops out of heading
    (docs/plans/2026-10-03-transport-stage-fixes.md). The carried pallet is
    part of the loaded footprint; the props and bounds stay obstacles.
    """
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    travel_config = travel_config if travel_config is not None else config
    props, footprint, bounds = leg_obstacles("transport", scenario, geometry)
    destination = site_poses(scenario.destination, geometry)
    others, _, loaded = _others_of(scenario, geometry)
    search = _round(scenario, lambda also, limit: _transport_search(
        start_rear,
        destination["predelivery"],
        props + also,
        footprint,
        bounds,
        travel_config,
        occupancy=occupancy,
        deadline=op.sooner(deadline, limit),
        exit_prefix=keepout_exit_prefix(scenario, geometry, travel_config.clearance_m, exit_prefix),
        straight_props=scenario_props(scenario),
    ), others("transport"), loaded, footprint, (start_rear, destination["predelivery"]), travel_config.clearance_m)
    if not search.success:
        return search
    tail = op.straight(_straight_plan(
        destination["predelivery"],
        destination["delivery"],
        1,
        scenario_props(scenario, "slot"),
        geometry.loaded_footprint,
        scenario.bounds,
        config.clearance_m,
        occupancy,
    ), others("delivery"), loaded)
    if not tail.success:
        return tail
    return _append_straight(search, tail)


def leg_dropped_by(way: PlanResult, scenario: TransportScenario, start_rear: Pose2D, config: PlannerConfig, *,
                   geometry: SyntheticMissionGeometry, travel_config: PlannerConfig | None = None,
                   occupancy=None, **_) -> str | None:
    """What keeps ``plan_transport_leg`` with these arguments from answering with ``way``, planned a while ago, driven from
    ``start_rear`` (None: nothing; "goal": it ends elsewhere, "marks": the grid, the props or the bounds, "pallet": another
    one; docs/plans/2026-12-24-carry-ahead.md): its search and its final straight each judged as there --
    the props, the bounds and the grid at the clearance asked for, the other pallets by the truck's real outline from
    where it stands."""
    destination = site_poses(scenario.destination, geometry)
    tail = _straight_path(destination["predelivery"], destination["delivery"], 1)
    cut = len(way.poses) - len(tail.poses) + 1
    if cut < 1 or np.abs(np.asarray(way.poses)[-1] - tail.poses[-1]).max() > 1e-6:
        return "goal"
    here = np.array([[start_rear.x_m, start_rear.y_m, start_rear.yaw_rad]])
    props, footprint, bounds = leg_obstacles("transport", scenario, geometry)
    others, _, loaded = _others_of(scenario, geometry)
    travel = travel_config if travel_config is not None else config
    for poses, rects, clearance, leg in (
            (np.vstack((here, way.poses[:cut])), props, travel.clearance_m, "transport"),
            (tail.poses, scenario_props(scenario, "slot"), config.clearance_m, "delivery")):
        if not collision_free_path(poses, rects, footprint, bounds, margin_m=clearance, max_step_m=0.04, occupancy=occupancy):
            return "marks"
        if "blocking" in op.judged(poses, loaded, others(leg)):
            return "pallet"
    return None


FOUND_START_M, FOUND_START_RAD = 0.02, pi / 180.0  # a way found before is driven from no farther off its beginning
FOUND_BLOCKED = "found_blocked"


def _found_search(way: PlanResult | None, start: Pose2D, joint: Pose2D, end: Pose2D, props, footprint, bounds, margin_m,
                  occupancy, parts, others) -> PlanResult | None:
    """The searched part of ``way``, planned a while ago with the straight ``joint`` to ``end`` behind it, where it can be
    driven from ``start`` on what is known now, at the search's clearance (``leg_dropped_by``'s check); else None."""
    if way is None or not way.success or not len(way.poses):
        return None
    tail = _straight_path(joint, end, 1).poses
    poses = np.asarray(way.poses, float)
    cut = len(poses) - len(tail) + 1
    here = np.array([[start.x_m, start.y_m, start.yaw_rad]])
    if (cut < 1 or np.abs(poses[cut - 1:] - tail).max() > 1e-6
            or np.hypot(*(poses[0, :2] - here[0, :2])) > FOUND_START_M
            or abs(remainder(poses[0, 2] - here[0, 2], 2.0 * pi)) > FOUND_START_RAD):
        return None
    whole = np.vstack((here, poses[:cut]))
    if not collision_free_path(whole, props, footprint, bounds, margin_m=margin_m, max_step_m=0.04, occupancy=occupancy):
        return None
    now = op.judged(whole, parts, others)
    # near no other pallet it was not found beside: round one that has come nearer a way is searched first
    if "blocking" in now or not {n for names in now.values() for n in names} <= _beside(way):
        return None
    return replace(way, poses=poses[:cut], directions=np.asarray(way.directions)[:cut],
                   curvatures_inv_m=np.asarray(way.curvatures_inv_m)[:cut],
                   length_m=float(np.hypot(*np.diff(poses[:cut, :2], axis=0).T).sum()))


def _beside(way: PlanResult) -> set:
    """The other pallets and platforms ``way`` was found near to."""
    note = way.other_pallets or {}
    return {n for k in ("close", "at_start") for n in note.get(k, ())}


def return_dropped_by(way: PlanResult, scenario: TransportScenario, start_rear: Pose2D, return_to: Pose2D,
                      config: PlannerConfig, *, geometry: SyntheticMissionGeometry,
                      travel_config: PlannerConfig | None = None, occupancy=None, **_) -> str | None:
    """``leg_dropped_by`` for ``plan_return_leg`` (docs/plans/2026-12-25-return-ahead.md)."""
    end = np.asarray(way.poses)[-1] - (return_to.x_m, return_to.y_m, return_to.yaw_rad)
    if max(abs(end[0]), abs(end[1]), abs(remainder(end[2], 2.0 * pi))) > 1e-3:
        return "goal"
    props, footprint, bounds = leg_obstacles("return", scenario, geometry)
    others, empty, _ = _others_of(scenario, geometry)
    poses = np.vstack(([[start_rear.x_m, start_rear.y_m, start_rear.yaw_rad]], way.poses))
    margin = (travel_config if travel_config is not None else config).clearance_m
    if not collision_free_path(poses, props, footprint, bounds, margin_m=margin, max_step_m=0.04, occupancy=occupancy):
        return "marks"
    # near no other pallet it was not found beside: round one that has come nearer a way is searched first
    judged = op.judged(poses, empty, others("return"))
    if "blocking" in judged:
        return "pallet"
    near = {n for names in judged.values() for n in names}
    return None if near <= _beside(way) else "pallet"


def plan_approach_leg(
    scenario: TransportScenario,
    start_rear: Pose2D,
    line_start: Pose2D,
    line_end: Pose2D,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    pickup_obstacle: Rectangle,
    pickup_bounds: Bounds | None = None,
    occupancy=None,
    docking_occupancy=None,
    deadline=None,
    travel_config: PlannerConfig | None = None,
) -> PlanResult:
    """The approach alone from ``start_rear``: plan_transport's own approach -- the search to ``line_start`` (the
    installed approach's final-straight start) on the unloaded footprint at its approach clearance, the target pallet
    ``pickup_obstacle`` an obstacle, then the straight to ``line_end`` checked as plan_transport checks it -- for the real
    truck's stop replan in the approach (docs/plans/2026-12-18-approach-stop-replan.md). ``travel_config`` is taken for
    the leg job's common arguments and not used: plan_transport's approach searches on ``config``."""
    del travel_config
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    props = scenario_props(scenario)
    search_props = scenario_props(scenario, **_keepout_of(geometry))
    near_bounds = pickup_bounds if pickup_bounds is not None else scenario.bounds
    approach_config = replace(config, clearance_m=min(config.clearance_m, geometry.approach_gap_m / 2))
    searched_m = _approach_clearance_m(config, geometry)
    others, empty, _ = _others_of(scenario, geometry)
    search = _round(scenario, lambda also, limit: _search(
        start_rear,
        line_start,
        search_props + [pickup_obstacle, *also],
        geometry.unloaded_footprint,
        near_bounds,
        replace(config, clearance_m=searched_m),
        occupancy=occupancy,
        deadline=op.sooner(deadline, limit),
    ), others("approach"), empty, geometry.unloaded_footprint, (start_rear, line_start), searched_m)
    if not search.success:
        return search
    tail = op.straight(_straight_plan(
        line_start,
        line_end,
        1,
        props + [pickup_obstacle],
        geometry.unloaded_footprint,
        near_bounds,
        approach_config.clearance_m,
        docking_occupancy if docking_occupancy is not None else occupancy,
    ), others("approach"), empty)
    if not tail.success:
        return tail
    return _append_straight(search, tail)


def plan_docking_reapproach(
    scenario: TransportScenario,
    start_rear: Pose2D,
    line_start: Pose2D,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    keep_m: float,
    occupancy=None,
    deadline=None,
    behind_m: float = 4.0,
    lateral_m: float = 1.5,
    ahead_margin_m: float = 0.2,
    max_length_m: float = 6.0,
) -> tuple[PlanResult | None, dict]:
    """Back to the docking line's start from where the truck stands (plan D7c ③).

    A loaded search to ``line_start``, accepted only when every rear-axle pose
    stays in the line-start frame box -- along [-behind_m, keep_m + ahead_margin_m]
    (the docking goal is keep_m ahead; the margin is for a start at the goal),
    lateral within +-lateral_m -- and the path is at most max_length_m. None with
    the reason in the record ("no_path", "leaves_box", "too_long") otherwise.
    """
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    props = scenario_props(scenario, **_keepout_of(geometry))
    result = _search(
        start_rear,
        line_start,
        props,
        geometry.loaded_footprint,
        scenario.bounds,
        config,
        occupancy=occupancy,
        deadline=deadline,
    )
    directions = np.asarray(result.directions)
    record = {"status": result.status, "refused": None, "length_m": None, "along_min_m": None,
              "along_max_m": None, "lateral_max_m": None, "expansions": int(result.expanded_nodes),
              "search_attempts": [list(a) for a in (result.search_attempts or ())],
              "gear_changes": int((directions[1:] != directions[:-1]).sum()) if len(directions) > 1 else 0}
    if not result.success:
        record["refused"] = "no_path"
        return None, record
    heading = np.array([cos(line_start.yaw_rad), sin(line_start.yaw_rad)])
    offsets = np.asarray(result.poses, dtype=float)[:, :2] - np.array([line_start.x_m, line_start.y_m])
    along = offsets @ heading
    lateral = offsets @ np.array([-heading[1], heading[0]])
    record.update(length_m=float(result.length_m), along_min_m=float(along.min()), along_max_m=float(along.max()),
                  lateral_max_m=float(np.abs(lateral).max()))
    if along.min() < -behind_m or along.max() > keep_m + ahead_margin_m or np.abs(lateral).max() > lateral_m:
        record["refused"] = "leaves_box"
    elif result.length_m > max_length_m:
        record["refused"] = "too_long"
    return (None if record["refused"] else result), record


def redraw_docking(
    scenario: TransportScenario,
    current_rear: Pose2D,
    target_pickup: PalletSite,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    pickup_bounds: Bounds | None = None,
    occupancy=None,
    pickup_obstacle: Rectangle | None = None,
    docking_occupancy=None,
    dry_runs: Sequence = (),
    max_lateral_m: float = 0.05,
    max_yaw_rad: float = 0.05,
    min_length_m: float = 0.3,
    dry_ahead_m: float = 0.006,
    dry_lateral_m: float = 0.006,
    dry_yaw_rad: float = 0.015,
) -> tuple[dict | None, dict]:
    """The docking straights re-drawn for a new pallet estimate from where the truck
    stands (plan D8 S4b, a correction point).

    The approach is the rest of the new prealign-approach line (straight_from_pose,
    the near capture's box); the insertion and the extraction are plan_transport's,
    with its checks: the approach straight against the props and the perceived pallet
    at the approach clearance, the insertion and extraction straights against the props
    -- on docking_occupancy when given, else occupancy. Each of dry_runs (callables
    taking the approach straight and returning a RolloutResult) must arrive with its
    last pose within dry_ahead_m past the goal, dry_lateral_m across the new line and
    dry_yaw_rad of its heading (the tracker's own stop leaves it up to its position
    tolerance short, which "arrived" bounds), and its trajectory must pass the
    approach straight's check. Returns ({"approach", "insert", "extract"}, record) or
    (None, record) with the first refusal in record["refused"].
    """
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    props = scenario_props(scenario)
    pickup = site_poses(target_pickup, geometry)
    pallet = (
        pickup_obstacle
        if pickup_obstacle is not None
        else Rectangle(
            target_pickup.x_m,
            target_pickup.y_m,
            geometry.pallet_depth_m,
            geometry.pallet_width_m,
            target_pickup.yaw_rad,
        )
    )
    near_bounds = pickup_bounds if pickup_bounds is not None else scenario.bounds
    approach_clearance = min(config.clearance_m, geometry.approach_gap_m / 2)
    docking_clearance = (
        approach_clearance if occupancy is not None else config.clearance_m
    )
    grid = docking_occupancy if docking_occupancy is not None else occupancy
    straight, offsets = straight_from_pose(
        current_rear,
        pickup["prealign"],
        pickup["approach"],
        max_lateral_m=max_lateral_m,
        max_yaw_rad=max_yaw_rad,
        min_length_m=min_length_m,
    )
    record = {
        "offsets": offsets,
        "refused": None,
        "dry_runs": [],
        "target": [target_pickup.x_m, target_pickup.y_m, target_pickup.yaw_rad],
    }

    def approach_clear(poses) -> bool:
        return collision_free_path(
            poses,
            props + [pallet],
            geometry.unloaded_footprint,
            near_bounds,
            margin_m=approach_clearance,
            max_step_m=0.04,
            occupancy=grid,
        )

    others, empty, loaded = _others_of(scenario, geometry)

    def refused(stage, result):
        record["refused"] = f"{stage}:{result.status}"
        if result.other_pallets:
            record["blocking_pallets"] = list(result.other_pallets["blocking"])
        return None, record

    if straight is None:
        record["refused"] = "box"
        return None, record
    if not approach_clear(straight.poses):
        record["refused"] = "approach_collision"
        return None, record
    straight = op.straight(straight, others("approach"), empty)
    if not straight.success:
        return refused("approach", straight)
    end = pickup["approach"]
    heading = np.array([cos(end.yaw_rad), sin(end.yaw_rad)])
    for dry_run in dry_runs:
        dry = dry_run(straight)
        last = np.asarray(
            dry.trajectory[-1] if dry.trajectory else (np.nan,) * 3, dtype=float
        )
        offset = last[:2] - np.array([end.x_m, end.y_m])
        entry = {
            "status": dry.status,
            "position_error_m": float(dry.position_error_m),
            "yaw_error_rad": float(dry.yaw_error_rad),
            "time_s": float(dry.time_s),
            "end_ahead_m": float(offset @ heading),
            "end_lateral_m": float(offset @ np.array([-heading[1], heading[0]])),
            "end_yaw_rad": float(
                np.arctan2(np.sin(last[2] - end.yaw_rad), np.cos(last[2] - end.yaw_rad))
            ),
            "trajectory_samples": len(dry.trajectory),
        }
        record["dry_runs"].append(entry)
        if not (
            dry.status == "arrived"
            and entry["end_ahead_m"] <= dry_ahead_m
            and abs(entry["end_lateral_m"]) <= dry_lateral_m
            and abs(entry["end_yaw_rad"]) <= dry_yaw_rad
        ):
            record["refused"] = "dry_run"
            return None, record
        entry["swept_clear"] = approach_clear(np.asarray(dry.trajectory, dtype=float))
        if not entry["swept_clear"]:
            record["refused"] = "dry_run_collision"
            return None, record
    insert = op.straight(_straight_plan(
        pickup["approach"],
        pickup["inserted"],
        1,
        props,
        geometry.unloaded_footprint,
        near_bounds,
        docking_clearance,
        grid,
    ), others("insert"), empty)
    if not insert.success:
        return refused("insert", insert)
    extract = op.straight(_straight_plan(
        pickup["inserted"],
        pickup["extracted"],
        -1,
        props,
        geometry.loaded_footprint,
        near_bounds,
        0.0 if occupancy is not None else config.clearance_m,
        grid,
    ), others("extract"), loaded)
    if not extract.success:
        return refused("extract", extract)
    return {"approach": straight, "insert": insert, "extract": extract}, record


def plan_return_leg(
    scenario: TransportScenario,
    start_rear: Pose2D,
    return_to: Pose2D,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    travel_config: PlannerConfig | None = None,
    occupancy=None,
    deadline=None,
    forward_turnaround: bool = False,
    turnaround_check=None,
    return_start_backoff_m: float = 0.0,
    backoff_slot_props=None,
    return_start_backoff_boxed: bool = False,
    backoff_straight_clearance_m: float | None = None,
    known_more_m: float = 0.0,
) -> PlanResult:
    """The unloaded return leg alone, as plan_transport's return_home stage.

    For replanning from the measured pose after a SLAM correction is applied
    at the destination (docs/plans/2026-10-04-online-slam-closed-loop.md); the
    delivered pallet is an obstacle, as in plan_transport.

    forward_turnaround (docs/plans/2026-10-12-return-forward-turnaround.md): the plan
    the truck sets off home with, from the withdrawal end, also weighs turning round
    first -- see _return_turnaround. turnaround_check, given poses (N, 3) of a
    turnaround arc from start_rear, returns None when the arc may be driven now or the
    reason it may not (the runner: the drive permission's snapshot). Off, the result is
    the direct plan exactly as before.

    return_start_backoff_m > 0 (docs/plans/2026-10-27-return-start-withdraw-extension.md R2-R4, only for a return
    from the withdrawal end): an invalid start backs straight off first, up to that far -- return_start_backoff,
    the straight checked against ``backoff_slot_props`` (the scenario's slot-stage props when None) -- and the
    return, turnaround included, is planned from the backoff's end. ``return_start_backoff_boxed`` (F2'',
    docs/plans/2026-11-02-return-start-backoff-boxed.md): a boxed start backs off as well, the distances checked for a
    first step on ``travel_config``. ``backoff_straight_clearance_m`` (docs/plans/2026-12-11-real-blocked-escape.md D3):
    the clearance the backoff straight keeps (``config.clearance_m`` when None, as before); the real 8.1 blocked replan
    gives 0 -- the straight only must not touch, checked against the leg's obstacles (the delivered pallet with them) as
    well as the slot props -- while its end and everything after keep the planner's own.

    ``known_more_m`` (docs/plans/2026-12-30-home-by-a-wall.md): so much more than ``travel_config``'s clearance beside what is known
    by its place, not by the grid (the pallet put down, the other pallets, the drawn stands): a lower clearance is for the grid's marks.
    """
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    travel_config = travel_config if travel_config is not None else config
    leg, footprint, bounds = leg_obstacles("return", scenario, geometry)
    others, empty, _ = _others_of(scenario, geometry)

    def home(also, limit) -> PlanResult:
        until = op.sooner(deadline, limit)
        obstacles = [*leg, *also]
        if known_more_m > 0.0:
            obstacles = [replace(r, length_m=r.length_m + 2 * known_more_m, width_m=r.width_m + 2 * known_more_m) for r in obstacles]

        def plan_from(start: Pose2D) -> PlanResult:
            started = time.monotonic()
            direct = _search(
                start,
                return_to,
                obstacles,
                footprint,
                bounds,
                travel_config,
                occupancy=occupancy,
                deadline=until,
            )
            if not forward_turnaround:
                return direct
            return _return_turnaround(
                start, return_to, obstacles, footprint, bounds, travel_config, direct,
                occupancy=occupancy, deadline=until, check=turnaround_check, started=started,
            )

        slot_props = scenario_props(scenario, "slot") if backoff_slot_props is None else list(backoff_slot_props)
        if backoff_straight_clearance_m is not None:
            slot_props = list(leg) + slot_props  # D3: a contact-checked straight is also kept off every leg obstacle
        return _backed_off(start_rear, plan_from(start_rear), plan_from, obstacles, footprint, bounds,
                           travel_config.clearance_m, slot_props,
                           config.clearance_m if backoff_straight_clearance_m is None else float(backoff_straight_clearance_m),
                           return_start_backoff_m, occupancy,
                           boxed_config=travel_config if return_start_backoff_boxed else None)

    return _round(scenario, home, others("return"), empty, footprint, (start_rear, return_to), travel_config.clearance_m + known_more_m,
                  even_failed=return_start_backoff_m > 0.0)



# Return-leg forward preference (2026-10-12, user: prefer driving forward; plan
# docs/plans/2026-10-12-return-forward-turnaround.md). The unloaded return starts at the
# withdrawal end facing the delivered pallet, home usually behind the truck, and the search's
# root goal shot is taken whenever it is collision-free and within the length cap: seed 5 of
# the recorded mission reversed all 22.8 m home. Raising reverse_penalty does not reach it (the
# root shot is taken before any comparison) and a capped root shot leaves the search to turn
# round on a heuristic that ignores heading -- 41,536 expansions and 28 s at reverse weight 2.0,
# a timeout within the runner's 20 s. Instead the plan the truck sets off with compares the
# direct plan with full-lock reverse arcs to either side, each followed by one search home.
RETURN_TURNAROUND_TRIGGER_M = 3.0  # direct plans reversing at most this are kept as they are
# Policy value, not a measurement: reverse length counts this many times forward length when
# whole return paths are compared (the search itself keeps the travel config's own weights). With 2.0
# the live-grid run of the recorded seed 5 (Isaac v6) kept the direct, all-reverse return (best
# turnaround 47.9 against 47.3); after seeing that, 3.0 was adopted provisionally to weigh the user's
# preference for driving forward more strongly. It was tuned on that seed's result and does not
# guarantee a forward return; whether it generalises is checked on independent runs.
RETURN_TURNAROUND_REVERSE_WEIGHT = 3.0
# Each side: 5 arcs, 10 candidates. 15-degree steps from 45 (20 candidates) chose 60-150 degrees on the
# 45 recorded and planned starts of tools/return_turnaround_check.py, neighbours within about one cost
# unit, and needed up to 14 s on ws1 (2026-10-12, artifacts/20261012_return_forward/check.json).
RETURN_TURNAROUND_ANGLES_DEG = (60, 90, 120, 150, 180)
# Provisional tuning value, not a measurement or a stability guarantee: the turnaround's own moves (the
# reverse arc and the search home after it) plan at this curvature, below the travel config's 0.29 1/m, to
# ease the tracker's load (its 0.36 1/m limit minus the plan's curvature: 0.07 -> 0.11 1/m, a difference of
# limits, not a measured error budget). Tried after Isaac v4 of the recorded seed 5 (ws1
# artifacts/20261012_return_forward/seed_5_fwd4): it chose the turnaround, but on the 92-degree full-lock turn
# into the parking cusp near home the command sat at the tracker's 0.36 limit for about 6 s and the truck
# stopped 0.115 m off the cusp (cusp_position_stall), while the ideal bicycle rollout of the same path
# arrived within 2.5 mm. Whether the steering response or SLAM pose changes made that demand is not
# separated (45a0259 found the 0.29 / 0.36 margin not short by itself), and the lower curvature also changes
# the chosen path's shape. The direct plan is unchanged; min() keeps a gentler caller curvature.
RETURN_TURNAROUND_CURVATURE_INV_M = 0.25
RETURN_TURNAROUND_EXPANSIONS = 8000  # one candidate's search (a single attempt, no ladder)
RETURN_TURNAROUND_TOTAL_EXPANSIONS = 60000  # every candidate's search together
# Time safety only: the candidates stop at the first of the caller's deadline (an absolute time,
# or a SearchBudget counted from the call's start, so the direct plan and the candidates share
# it) and this many seconds after the direct plan; a candidate finished after that is dropped.
# The record says so. Results are deterministic as long as it does not fire.
# 18 s: the runner gives the live return plan 20 s; the simulator waits for it (Isaac v5 ran out of 10 s).
RETURN_TURNAROUND_MAX_S = 18.0


def path_terms(path: PlanResult, config: PlannerConfig, reverse_weight: float) -> dict:
    """A whole path's forward and reverse length, gear changes and cost for comparing whole
    return paths -- its own objective, built from the planner's terms: length, reverse length
    weighted reverse_weight, gear changes, steering and steering change (from straight at the
    start) at config's penalties. The search itself does not charge steering on its analytic
    shots, so this is not the search's cost. Lengths are summed over the path samples."""
    poses = np.asarray(path.poses, dtype=float)
    if len(poses) < 2:
        return {"forward_m": 0.0, "reverse_m": 0.0, "gear_changes": 0, "cost": 0.0}
    seg = np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1]))
    gear = np.asarray(path.directions, dtype=int)[1:]
    steer = np.asarray(path.curvatures_inv_m, dtype=float)[1:] / config.curvature_limit_inv_m
    forward = float(seg[gear > 0].sum())
    reverse = float(seg[gear < 0].sum())
    changes = int(np.count_nonzero(np.diff(gear)))
    cost = (
        forward
        + reverse_weight * reverse
        + config.gear_change_penalty_m * changes
        + config.steering_penalty * float((seg * np.abs(steer)).sum())
        + config.steering_change_penalty_m * (abs(float(steer[0])) + float(np.abs(np.diff(steer)).sum()))
    )
    return {"forward_m": forward, "reverse_m": reverse, "gear_changes": changes, "cost": float(cost)}


def _join_turnaround(start_pose, arc, curvature, arc_m: float, sub: PlanResult, sub_config: PlannerConfig,
                     direct: PlanResult) -> PlanResult:
    """The reverse arc (start_pose + its samples) followed by the search from its end, one
    PlanResult in the array contract: sample zero and the arc samples carry the arc's
    controls, the search's first pose (the arc end) is not repeated."""
    arc_poses = np.asarray([start_pose, *arc], dtype=float)
    attempt = (
        sub_config.analytic_expansion_interval, sub.status, int(sub.expanded_nodes),
        sub_config.xy_resolution_m, sub_config.yaw_resolution_rad, sub_config.collision_step_m,
        sub_config.primitive_length_m, sub_config.max_expansions,
        int(sub.pruned_children), int(sub.superseded_pops),
    )
    return replace(
        sub,
        poses=np.vstack([arc_poses, sub.poses[1:]]),
        directions=np.concatenate([np.full(len(arc_poses), -1, dtype=np.int8), sub.directions[1:]]),
        curvatures_inv_m=np.concatenate([np.full(len(arc_poses), float(curvature)), sub.curvatures_inv_m[1:]]),
        length_m=float(arc_m) + float(sub.length_m),  # both continuous lengths
        analytic_expansion_interval=sub_config.analytic_expansion_interval,
        search_attempts=tuple(direct.search_attempts) + (attempt,),
        # the direct search's margin rung, its path replaced (curvature ladder D3)
        margin_attempt=None if direct.margin_attempt is None else
        {**direct.margin_attempt, "replaced_by": "turnaround"},
    )


def _return_turnaround(start_rear, return_to, obstacles, footprint, bounds, config, direct, *,
                       occupancy=None, deadline=None, check=None, started=None) -> PlanResult:
    """The direct return plan, or a turnaround home when that is cheaper.

    When the direct plan reverses more than RETURN_TURNAROUND_TRIGGER_M, each candidate is a
    full-lock reverse arc from the start (left and right, RETURN_TURNAROUND_ANGLES_DEG, at
    RETURN_TURNAROUND_CURVATURE_INV_M), swept against the same rectangles and grid at the search's
    clearance and passed by ``check`` when given, followed by one Hybrid A* search (no retry
    ladder) from the arc end home; the searches run cheapest lower bound first and are skipped
    when the bound cannot beat the best so far. Every successful candidate and the direct plan are compared on path_terms at
    RETURN_TURNAROUND_REVERSE_WEIGHT; the cheapest is kept, the direct plan on a tie. This is
    the cheapest of what was evaluated, not an optimum of the weighted cost. The result's
    ``turnaround`` records the comparison."""
    weight = RETURN_TURNAROUND_REVERSE_WEIGHT
    record = {
        "trigger_m": RETURN_TURNAROUND_TRIGGER_M,
        "reverse_weight": weight,
        # The candidates' arc and search curvature, and the one path_terms normalises steering by.
        "candidate_curvature_inv_m": min(config.curvature_limit_inv_m, RETURN_TURNAROUND_CURVATURE_INV_M),
        "cost_curvature_inv_m": config.curvature_limit_inv_m,
        "direct": {"status": direct.status},
        "chosen": "direct",
        "evaluated": False,
        "candidates": [],
        "expansions": 0,
        "timed_out": False,
    }
    if not direct.success:
        return replace(direct, turnaround=record)
    record["direct"].update(path_terms(direct, config, weight))
    if record["direct"]["reverse_m"] <= RETURN_TURNAROUND_TRIGGER_M:
        return replace(direct, turnaround=record)
    record["evaluated"] = True
    limit = time.monotonic() + determinism.budget(RETURN_TURNAROUND_MAX_S)  # the cap in a deterministic run
    if isinstance(deadline, SearchBudget):
        limit = min(limit, (started if started is not None else time.monotonic()) + float(deadline.seconds))
    elif deadline is not None:
        limit = min(limit, float(deadline))
    checker = make_checker(obstacles, footprint, bounds, occupancy)
    field = None  # the candidates' searches share one obstacle heuristic (same goal and grid)
    move_config = replace(
        config, curvature_limit_inv_m=min(config.curvature_limit_inv_m, RETURN_TURNAROUND_CURVATURE_INV_M)
    )
    k = move_config.curvature_limit_inv_m
    start_pose = (start_rear.x_m, start_rear.y_m, _wrap(start_rear.yaw_rad))
    best_cost, best, best_name = record["direct"]["cost"], direct, "direct"
    spent = 0
    # 1. Every arc, in the fixed order: swept against the rectangles and grid, then the check.
    ready = []
    for side in (1, -1):
        for degrees in RETURN_TURNAROUND_ANGLES_DEG:
            entry = {"name": f"reverse_arc:{side:+d}:{degrees}"}
            record["candidates"].append(entry)
            if time.monotonic() > limit:  # the arcs' own checks share the limit too
                entry["status"] = "skipped_time"
                record["timed_out"] = True
                determinism.timed_out("return_turnaround")
                continue
            curvature = side * k
            arc_m = degrees * pi / 180 / k
            arc = _sample_arc(start_pose, arc_m, -1, curvature, checker, move_config)
            if arc is None:
                entry["status"] = "arc_blocked"
                continue
            if check is not None:
                why = check(np.asarray([start_pose, *arc], dtype=float))
                if why is not None:
                    entry["status"] = f"arc_not_permitted:{why}"
                    continue
            # A lower bound on the candidate's whole path_terms cost: the arc's own terms over its samples
            # (path_terms sums chords, not the analytic length -- Codex 2026-10-12 6th P2) plus the
            # straight-line distance from its end home (the search home costs at least its length;
            # the cusp's gear change and any further steering change cost at least 0).
            arc_xy = np.asarray([start_pose, *arc], dtype=float)[:, :2]
            chord_m = float(np.hypot(*np.diff(arc_xy, axis=0).T).sum())
            steer = abs(curvature) / config.curvature_limit_inv_m
            bound = (weight + config.steering_penalty * steer) * chord_m + config.steering_change_penalty_m * steer
            bound += float(np.hypot(arc[-1][0] - return_to.x_m, arc[-1][1] - return_to.y_m))
            entry["lower_bound"] = bound
            ready.append((bound, len(ready), entry, curvature, arc_m, arc))
    # 2. Searches cheapest bound first (Isaac v5: under the simulator's load the fixed order spent the
    # time safety on the far side's arcs before reaching the near side's), none whose bound cannot
    # beat the best so far.
    for bound, _, entry, curvature, arc_m, arc in sorted(ready, key=lambda item: item[:2]):
        if time.monotonic() > limit:
            entry["status"] = "skipped_time"
            record["timed_out"] = True
            determinism.timed_out("return_turnaround")
            continue
        if bound >= best_cost - 1e-9:
            entry["status"] = "pruned"
            continue
        if spent >= RETURN_TURNAROUND_TOTAL_EXPANSIONS:
            entry["status"] = "skipped_budget"
            continue
        sub_config = replace(
            move_config,
            max_expansions=min(RETURN_TURNAROUND_EXPANSIONS, RETURN_TURNAROUND_TOTAL_EXPANSIONS - spent),
        )
        if field is None:
            field = obstacle_heuristic_field(return_to, obstacles, footprint, bounds, config, occupancy)
        sub = plan_hybrid_astar(
            Pose2D(*arc[-1]), return_to, obstacles, footprint, bounds, sub_config,
            occupancy=occupancy, deadline=limit, obstacle_field=field,
        )
        spent += int(sub.expanded_nodes)
        entry.update(status=sub.status, expansions=int(sub.expanded_nodes))
        if sub.status == "timeout" or time.monotonic() > limit:
            record["timed_out"] = True
            determinism.timed_out("return_turnaround")
            if sub.success:
                entry["status"] = "late"  # finished after the limit: not compared
            continue
        if not sub.success:
            continue
        joined = _join_turnaround(start_pose, arc, curvature, arc_m, sub, sub_config, direct)
        terms = path_terms(joined, config, weight)
        entry.update(terms)
        if terms["cost"] < best_cost - 1e-9:
            best_cost, best, best_name = terms["cost"], joined, entry["name"]
    record.update(chosen=best_name, expansions=spent)
    return replace(best, turnaround=record)


def plan_loaded_delivery(
    scenario: TransportScenario,
    start_rear: Pose2D,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    return_to: Pose2D | None = None,
    travel_config: PlannerConfig | None = None,
    trace: list | None = None,
    occupancy=None,
    docking_occupancy=None,
    deadline=None,
    exit_prefix: ExitPrefix | None = None,
    return_start_backoff_m: float = 0.0,
    return_start_backoff_boxed: bool = False,
    transport_travel_config: PlannerConfig | None = None,
) -> MissionPlan:
    """The delivery of a pallet already on the forks (persistent console plan D5 6c): from ``start_rear`` the same
    steps plan_transport takes from its extracted pose on -- the transport search with the loaded footprint (on a
    grid, once more with no clearance when the start is invalid), the delivery straight, the withdraw straight and,
    with ``return_to``, the return with the delivered pallet as an obstacle. plan_transport is left as it is; the
    tests hold the two equal from the extracted pose. approach, insert and extract are None. transport_travel_config
    replaces travel_config for the transport search alone, as in plan_transport (the loaded curvature rule)."""
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    travel_config = travel_config if travel_config is not None else config

    def note(stage: str, result: PlanResult) -> PlanResult:
        if trace is not None:
            directions = np.asarray(result.directions)
            trace.append({"stage": stage, "status": result.status, "length_m": float(result.length_m),
                          "expansions": int(result.expanded_nodes),
                          "analytic_expansion_interval": result.analytic_expansion_interval,
                          "search_attempts": [list(entry) for entry in result.search_attempts],
                          "gear_changes": int(np.count_nonzero(np.diff(directions))) if directions.size else 0,
                          **({} if result.start_backoff is None else {"start_backoff": result.start_backoff}),
                          **margin_record(result)})
        return result

    props = scenario_props(scenario)
    search_props = scenario_props(scenario, **_keepout_of(geometry))
    slot_props = scenario_props(scenario, "slot")  # the delivery straight and the withdraw (plan 2026-10-22 2.4)
    destination = site_poses(scenario.destination, geometry)
    grid = docking_occupancy if docking_occupancy is not None else occupancy
    loaded_travel = transport_travel_config if transport_travel_config is not None else travel_config
    exit_ = keepout_exit_prefix(scenario, geometry, loaded_travel.clearance_m, exit_prefix)
    others, empty, loaded = _others_of(scenario, geometry)

    def transport_from(cfg) -> PlanResult:
        return _round(scenario, lambda also, limit: _transport_search(
            start_rear, destination["predelivery"], search_props + also, geometry.loaded_footprint, scenario.bounds, cfg,
            occupancy=grid, deadline=op.sooner(deadline, limit), exit_prefix=exit_, straight_props=props),
            others("transport"), loaded, geometry.loaded_footprint, (start_rear, destination["predelivery"]), cfg.clearance_m)

    transport = note("transport_search", transport_from(loaded_travel))
    if transport.status == "invalid_start" and occupancy is not None:
        transport = _late_too(transport, note("transport_search_tight",
                                              transport_from(replace(loaded_travel, clearance_m=0.0))))
    if not transport.success:
        return _failed("transport", transport)
    tail = note("transport_straight", op.straight(
        _straight_plan(destination["predelivery"], destination["delivery"], 1, slot_props, geometry.loaded_footprint,
                       scenario.bounds, config.clearance_m, grid), others("delivery"), loaded))
    if not tail.success:
        return _failed("transport", tail)
    transport = _append_straight(transport, tail)
    withdraw = note("withdraw", op.straight(
        _straight_plan(destination["delivery"], destination["withdrawn"], -1, slot_props, geometry.unloaded_footprint,
                       scenario.bounds, config.clearance_m, grid), others("withdraw"), empty))
    if not withdraw.success:
        return _failed("withdraw", withdraw)
    if return_to is None:
        return MissionPlan(True, "success", None, None, None, transport, withdraw)
    delivered = Rectangle(scenario.destination.x_m, scenario.destination.y_m, geometry.pallet_depth_m,
                          geometry.pallet_width_m, scenario.destination.yaw_rad)
    return_home = note("return_home", _round(scenario, lambda also, limit: _return_search(
        destination["withdrawn"], return_to, search_props + [delivered, *also], geometry.unloaded_footprint,
        scenario.bounds, travel_config, occupancy=grid, deadline=op.sooner(deadline, limit), slot_props=slot_props,
        straight_clearance_m=config.clearance_m, backoff_m=return_start_backoff_m,
        backoff_boxed=return_start_backoff_boxed),
        others("return"), empty, geometry.unloaded_footprint, (destination["withdrawn"], return_to), travel_config.clearance_m,
        even_failed=return_start_backoff_m > 0.0))
    if not return_home.success:
        return _failed("return_home", return_home)
    return MissionPlan(True, "success", None, None, None, transport, withdraw, return_home)


# plan_transport's stage groups that ``stage_occupancy`` may give their own grid (10b-3b)
STAGE_GRID_KEYS = ("approach", "approach_straight", "insert", "extract", "later")


def plan_transport(
    scenario: TransportScenario,
    config: PlannerConfig | None = None,
    *,
    geometry: SyntheticMissionGeometry | None = None,
    target_pickup: PalletSite | None = None,
    start_rear: Pose2D | None = None,
    return_to: Pose2D | None = None,
    pickup_bounds: Bounds | None = None,
    travel_config: PlannerConfig | None = None,
    trace: list | None = None,
    occupancy=None,
    pickup_obstacle: Rectangle | None = None,
    docking_occupancy=None,
    deadline=None,
    exit_prefix: ExitPrefix | None = None,
    return_start_backoff_m: float = 0.0,
    return_start_backoff_boxed: bool = False,
    transport_travel_config: PlannerConfig | None = None,
    stage_occupancy: dict | None = None,
    legs_of: MissionPlan | None = None,
    search_later_legs: bool = True,
    search_return: bool = True,
    permit_clearance_m: float = 0.0,
    stop_clearance_m: float = 0.0,
    found: dict | None = None,
) -> MissionPlan:
    """Plan all stages with exact final straight approaches and loaded geometry.

    The initial pallet is an obstacle only for approach. During insertion and
    withdrawal, pocket geometry/contact must be checked by the adapter; other
    props and world bounds always remain obstacles. Approach clearance is
    capped at half of geometry.approach_gap_m, the fork-to-pallet stopping gap
    (0.05 m for the default 0.10 m gap).
    Other stages use the supplied clearance (default 0.10 m).
    target_pickup optionally supplies an estimated goal while the pallet
    obstacle stays at scenario.pickup (ground truth). start_rear optionally
    replaces scenario.start_rear with the rear-axle pose after observation.
    return_to optionally adds a final unloaded leg from the withdrawn pose
    back to that rear-axle pose; pass scenario.start_rear to return to where
    the mission began. The delivered pallet becomes an obstacle for that leg,
    because the forks are clear of it once withdrawal has finished.
    pickup_bounds optionally confines approach, insertion and extraction to a
    smaller region than scenario.bounds, which the remaining stages keep. On a
    large floor this keeps the pickup search as tight as in the original bay.
    travel_config optionally replaces config for the two long Hybrid A* legs,
    transport and return_home, e.g. to add the obstacle heuristic there only.
    transport_travel_config optionally replaces it for the loaded transport search alone (its tight retry too):
    docs/plans/2026-11-14-loaded-curvature-rule.md, the loaded curvature rule; None leaves every stage as before.
    trace optionally receives one dict per planning step, in order and up to
    the step that failed -- search and appended straight parts separately --
    because a failed MissionPlan keeps no paths. Anything with ``append``
    works; the plan returned is the same with or without it.
    occupancy / pickup_obstacle (priority-5 plan): a LiDAR occupancy grid
    checked with every stage, and the perceived pallet rectangle in place of
    scenario.pickup as the approach obstacle. docking_occupancy, when given,
    replaces occupancy from the approach straight on -- typically a
    grid_collision.SplitOccupancy: the body on the full grid, the forks (or
    the carried pallet) on the grid with the perceived pallet's band cleared,
    since the forks must enter what the LiDAR sees as the pallet (plan D5).
    The runner replans the travel legs on the live grid when they start.
    stage_occupancy optionally gives a stage group its own grid in place of the
    one above (10b-3b, the real C mission: the approach on the raw raster, the
    insert with the frozen region cleared, the extract and later stages with the
    lifted target's returns only): keys from STAGE_GRID_KEYS -- "approach" (the
    search), "approach_straight", "insert", "extract", "later" (transport,
    withdraw, return). None, or a missing key, keeps that stage's grid as above.
    legs_of: a plan of the same call but for geometry.alignment_straight_m, whose
    legs after the approach are taken as they are: that straight ends where the
    approach does and enters none of them, so only the approach is planned.
    search_later_legs False (docs/plans/2026-12-24-c-start-without-carry.md): the legs after the extract are not
    searched or checked, their status ``not_searched`` -- the transport and the return are straight lines, the
    withdraw the drop's own straight -- for a runner that plans each of them again before it drives it.
    search_return False (docs/plans/2026-12-25-return-ahead.md): the return alone is left unsearched, as above.
    permit_clearance_m > 0 (docs/plans/2026-12-25-return-in-narrow.md 5): a leg other than the extract with no way at its
    clearance is tried once more at this smaller one, what the drive permission asks on the same marks -- the pallet kept
    as far from as before. stop_clearance_m over it: what the approach's last straight and the insertion keep before the truck
    all the same, so that it is not stood short of its stop (docs/plans/2026-12-29-leaves-a-wall.md).
    found (docs/plans/2026-12-25-start-with-found-way.md): ways of the same mission found a while ago, "approach" and
    "transport", each taken in place of its search where it is still clear from here on the grids of this call. An
    approach that is not ends the plan ``approach:found_blocked`` (the caller plans without it); a transport is searched.
    """
    geometry = geometry if geometry is not None else SyntheticMissionGeometry()
    config = config if config is not None else make_transport_planner_config()
    travel_config = travel_config if travel_config is not None else config
    stage_grids = dict(stage_occupancy or {})
    unknown_ = set(stage_grids) - set(STAGE_GRID_KEYS)
    if unknown_:
        raise ValueError(f"stage_occupancy: unknown stage group(s) {sorted(unknown_)}")
    docking_grid = docking_occupancy if docking_occupancy is not None else occupancy

    def grid_of(group: str, default):
        return stage_grids[group] if group in stage_grids else default

    def note(stage: str, result: PlanResult) -> PlanResult:
        if trace is not None:
            directions = np.asarray(result.directions)
            trace.append(
                {
                    "stage": stage,
                    "status": result.status,
                    "length_m": float(result.length_m),
                    "expansions": int(result.expanded_nodes),
                    "analytic_expansion_interval": result.analytic_expansion_interval,
                    # Every search behind this stage; "expansions" is the last one's.
                    "search_attempts": [
                        list(entry) for entry in result.search_attempts
                    ],
                    "gear_changes": int(np.count_nonzero(np.diff(directions)))
                    if directions.size
                    else 0,
                    **({} if result.start_backoff is None else {"start_backoff": result.start_backoff}),
                    **margin_record(result),
                }
            )
        return result

    props = scenario_props(scenario)
    # the searches see the LiDAR-visible props grown by the keepout, the fixed straights at their size (P1c)
    search_props = scenario_props(scenario, **_keepout_of(geometry))
    slot_props = scenario_props(scenario, "slot")  # the delivery straight and the withdraw (plan 2026-10-22 2.4)
    pickup = site_poses(
        target_pickup if target_pickup is not None else scenario.pickup, geometry
    )
    destination = site_poses(scenario.destination, geometry)
    pallet = pickup_obstacle if pickup_obstacle is not None else Rectangle(
        scenario.pickup.x_m,
        scenario.pickup.y_m,
        geometry.pallet_depth_m,
        geometry.pallet_width_m,
        scenario.pickup.yaw_rad,
    )
    near_bounds = pickup_bounds if pickup_bounds is not None else scenario.bounds
    approach_config = replace(
        config, clearance_m=min(config.clearance_m, geometry.approach_gap_m / 2)
    )
    def at_clearance(cfg, clearance_m: float):
        return cfg if clearance_m == cfg.clearance_m else replace(cfg, clearance_m=clearance_m)

    def kept(stage: str, plan, clearance_m: float) -> PlanResult:
        """``plan(clearance)``, once more at the permission's own when the first ended with no way (not with its time)."""
        got = note(stage, plan(clearance_m))
        if trace:
            trace[-1]["clearance_m"] = float(clearance_m)
        if got.success or _ran_out(got) or got.status == LADDER_STOPPED or not 0.0 < permit_clearance_m < clearance_m:
            return got
        closer = note(f"{stage}_permit", plan(permit_clearance_m))
        if trace:
            trace[-1]["clearance_m"] = float(permit_clearance_m)
        return closer if closer.success or _ran_out(closer) else got

    def pallet_at(clearance_m: float) -> Rectangle:
        """What a smaller clearance gives up is not given up to the pallet itself: its rectangle grows by it."""
        more = 2 * (approach_config.clearance_m - clearance_m)
        return pallet if more <= 0.0 else replace(pallet, length_m=pallet.length_m + more, width_m=pallet.width_m + more)

    def to_its_stop(plan, start, goal, clearance_m: float, grid) -> PlanResult:
        if not plan.success or stop_clearance_m <= clearance_m:
            return plan
        hull = replace(geometry.unloaded_footprint, front_m=geometry.unloaded_footprint.front_m + stop_clearance_m - clearance_m)
        ahead = _straight_plan(start, goal, 1, props, hull, near_bounds, clearance_m, grid)
        return plan if ahead.success else ahead

    others, empty, loaded = _others_of(scenario, geometry)
    from_ = start_rear if start_rear is not None else scenario.start_rear
    found = found or {}
    known = None if found.get("approach") is None else _found_search(
        found["approach"], from_, pickup["prealign"], pickup["approach"], search_props + [pallet],
        geometry.unloaded_footprint, near_bounds, approach_config.clearance_m, grid_of("approach", occupancy), empty,
        others("approach"))
    if known is None and found.get("approach") is not None:
        return MissionPlan(False, f"approach:{FOUND_BLOCKED}")
    approach = kept(
        "approach_search",
        lambda clearance_m: known if known is not None else _round(scenario, lambda also, limit: _search(
            from_,
            pickup["prealign"],
            search_props + [pallet_at(clearance_m), *also],
            geometry.unloaded_footprint,
            near_bounds,
            at_clearance(approach_config, clearance_m),
            occupancy=grid_of("approach", occupancy),
            deadline=op.sooner(deadline, limit),
        ), others("approach"), empty, geometry.unloaded_footprint, (from_, pickup["prealign"]), clearance_m),
        _approach_clearance_m(config, geometry),
    )
    if not approach.success:
        return _failed("approach", approach)
    approach_tail = kept(
        "approach_straight",
        lambda clearance_m: op.straight(to_its_stop(_straight_plan(
            pickup["prealign"],
            pickup["approach"],
            1,
            props + [pallet_at(clearance_m)],
            geometry.unloaded_footprint,
            near_bounds,
            clearance_m,
            grid_of("approach_straight", docking_grid),
        ), pickup["prealign"], pickup["approach"], clearance_m, grid_of("approach_straight", docking_grid)),
            others("approach"), empty),
        approach_config.clearance_m,
    )
    if not approach_tail.success:
        return _failed("approach", approach_tail)
    approach = _append_straight(approach, approach_tail)
    if legs_of is not None:
        return replace(legs_of, approach=approach)
    # On a grid (priority-5 D3) the marks are already swollen by the placement
    # error, so the docking straights keep the approach's clearance instead of
    # adding the full one on top (L3c seed 4: a prop 0.5 m beside the insert
    # line failed only at 0.10 m). Without a grid, as before.
    docking_clearance = approach_config.clearance_m if occupancy is not None else config.clearance_m
    insert = kept(
        "insert",
        lambda clearance_m: op.straight(to_its_stop(_straight_plan(
            pickup["approach"],
            pickup["inserted"],
            1,
            props,
            geometry.unloaded_footprint,
            near_bounds,
            clearance_m,
            grid_of("insert", docking_grid),
        ), pickup["approach"], pickup["inserted"], clearance_m, grid_of("insert", docking_grid)), others("insert"), empty),
        docking_clearance,
    )
    if not insert.success:
        return _failed("insert", insert)
    extract = note(
        "extract",
        op.straight(_straight_plan(
            pickup["inserted"],
            pickup["extracted"],
            -1,
            props,
            geometry.loaded_footprint,
            near_bounds,
            # The lifted pallet backs out along the footprint it stood on, so its
            # gap to a neighbour exists by construction; on a grid no clearance
            # is added to the swelling (L3c seed 4: a prop beside the pallet).
            0.0 if occupancy is not None else config.clearance_m,
            grid_of("extract", docking_grid),
        ), others("extract"), loaded),
    )
    if not extract.success:
        return _failed("extract", extract)
    if not search_later_legs:
        return MissionPlan(
            True, "success", approach, insert, extract,
            _unsearched_leg(pickup["extracted"], destination["delivery"]),
            _straight_path(destination["delivery"], destination["withdrawn"], -1, False, NOT_SEARCHED),
            None if return_to is None else _unsearched_leg(destination["withdrawn"], return_to),
        )
    loaded_travel = transport_travel_config if transport_travel_config is not None else travel_config
    exit_ = keepout_exit_prefix(scenario, geometry, loaded_travel.clearance_m, exit_prefix)

    def transport_from(cfg) -> PlanResult:
        return _round(scenario, lambda also, limit: _transport_search(
            pickup["extracted"],
            destination["predelivery"],
            search_props + also,
            geometry.loaded_footprint,
            scenario.bounds,
            cfg,
            occupancy=grid_of("later", docking_grid),
            deadline=op.sooner(deadline, limit),
            exit_prefix=exit_,
            straight_props=props,
        ), others("transport"), loaded, geometry.loaded_footprint, (pickup["extracted"], destination["predelivery"]), cfg.clearance_m)

    known = None if exit_ is not None else _found_search(
        found.get("transport"), pickup["extracted"], destination["predelivery"], destination["delivery"], search_props,
        geometry.loaded_footprint, scenario.bounds, loaded_travel.clearance_m, grid_of("later", docking_grid), loaded,
        others("transport"))
    transport = kept("transport_search", lambda c: known if known is not None else transport_from(
        at_clearance(loaded_travel, c)), loaded_travel.clearance_m)
    if transport.status == "invalid_start" and occupancy is not None:
        # The extracted pose sits where the pallet was: within the travel
        # clearance of a grid mark beside it (L3c seed 4). As the runner's
        # replans do, once more with no clearance -- the swelling holds the
        # placement error and the permission guards every tick.
        transport = _late_too(transport, note("transport_search_tight",
                                              transport_from(replace(loaded_travel, clearance_m=0.0))))
    if transport.status == LADDER_STOPPED:
        # the map screen's check (``ladder_steps``): its approach is judged too (too_close), so the legs before stay
        return replace(_failed("transport", transport), approach=approach, insert=insert, extract=extract)
    if not transport.success:
        return _failed("transport", transport)
    transport_tail = kept(
        "transport_straight",
        lambda clearance_m: op.straight(_straight_plan(
            destination["predelivery"],
            destination["delivery"],
            1,
            slot_props,
            geometry.loaded_footprint,
            scenario.bounds,
            clearance_m,
            grid_of("later", docking_grid),
        ), others("delivery"), loaded),
        config.clearance_m,
    )
    if not transport_tail.success:
        return _failed("transport", transport_tail)
    transport = _append_straight(transport, transport_tail)
    withdraw = kept(
        "withdraw",
        lambda clearance_m: op.straight(_straight_plan(
            destination["delivery"],
            destination["withdrawn"],
            -1,
            slot_props,
            geometry.unloaded_footprint,
            scenario.bounds,
            clearance_m,
            grid_of("later", docking_grid),
        ), others("withdraw"), empty),
        config.clearance_m,
    )
    if not withdraw.success:
        return _failed("withdraw", withdraw)
    if return_to is None:
        return MissionPlan(
            True, "success", approach, insert, extract, transport, withdraw
        )
    if not search_return:
        return MissionPlan(True, "success", approach, insert, extract, transport, withdraw,
                           _unsearched_leg(destination["withdrawn"], return_to))
    delivered = Rectangle(
        scenario.destination.x_m,
        scenario.destination.y_m,
        geometry.pallet_depth_m,
        geometry.pallet_width_m,
        scenario.destination.yaw_rad,
    )
    return_home = kept(
        "return_home",
        lambda clearance_m: _round(scenario, lambda also, limit: _return_search(
            destination["withdrawn"],
            return_to,
            search_props + [delivered, *also],
            geometry.unloaded_footprint,
            scenario.bounds,
            at_clearance(travel_config, clearance_m),
            occupancy=grid_of("later", docking_grid),
            deadline=op.sooner(deadline, limit),
            slot_props=slot_props,
            straight_clearance_m=(config.clearance_m if clearance_m == travel_config.clearance_m
                                  else min(config.clearance_m, clearance_m)),
            backoff_m=return_start_backoff_m,
            backoff_boxed=return_start_backoff_boxed,
        ), others("return"), empty, geometry.unloaded_footprint, (destination["withdrawn"], return_to), clearance_m,
            even_failed=return_start_backoff_m > 0.0),
        travel_config.clearance_m,
    )
    if not return_home.success:
        return _failed("return_home", return_home)
    return MissionPlan(
        True,
        "success",
        approach,
        insert,
        extract,
        transport,
        withdraw,
        return_home,
    )
