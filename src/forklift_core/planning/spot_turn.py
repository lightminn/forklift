"""Turning where the truck stands, for an aisle too narrow for the search's own motions.

``plan_hybrid_astar`` moves by whole primitives (0.15-0.5 m). In the company's aisle at the truck's scale (1.98 m) a stroke has
17-40 cm, so none of them starts. Here the truck goes forward one way and back the other, each stroke as far as there is room:
out of the start, out of the goal (driven the other way round), and the search joins the two. The curvature is the search's own.
Plan and tables: docs/plans/2026-12-27-scaled-aisle-trailer.md.
"""
from __future__ import annotations

import time
from dataclasses import replace
from math import hypot, pi

import numpy as np

from forklift_core.planning import hybrid_astar as ha
from forklift_core.planning.geometry import Pose2D

STROKE_MOST_M = 0.60  # a longer one the search has itself
STROKE_LEAST_M = 0.06
STROKES_MOST = 60
STEP_M = 0.02  # between two samples of a stroke
TURN_RAD = pi / 2  # as far as a bay lies across its aisle
SHARES = (1.0, 0.75, 0.5, 0.25, 0.0)  # how many of an end's strokes are driven before the search takes over
JOIN = {"xy_resolution_m": 0.10, "yaw_resolution_rad": pi / 36, "primitive_length_m": 0.25, "goal_connection": "reeds_shepp"}
JOIN_EXPANSIONS = 6000  # one join's
FIRST_EXPANSIONS = 200  # every join first with so many: one that is there takes 0.01-0.5 s, one that is not 1 s to its limit, and 60 of those stood before
# the first that is there on a map the truck had made itself (2026-12-27)
SHOT = {**JOIN, "max_expansions": 1, "analytic_expansion_interval": 1, "obstacle_heuristic_resolution_m": None}  # every join first by one curve: ms each
MISSION_WALL_S = 30.0  # a mission leg's, where its search has no deadline of its own
ENOUGH_CHANGES = 2  # gear changes a way may have with no better one looked for
LINED_MOST_M, LINED_LEAST_M = 3.0, 0.5  # a goal's own straight way in, as between a trailer's walls: so long at most, and at least to count
ROOM_RAD = 0.15
ALONG_M, ALONG_OFF_M, ALONG_RAD = 3.0, 0.06, 3.5 * pi / 180  # on a straight way in or out: so far along it, beside it and turned at most
ROOM_ON_M = (0.10, 0.40, 0.80)  # a trailer's straight ends so far past where the truck first has room to turn
EVEN_K, EVEN_RAD = (0.1, -0.1, 0.2, -0.2, 0.3, -0.3), tuple(a * pi / 180 for a in (1.0, 2.0, 3.0))  # and is evened out so on its way out
LINED = (1.0, 0.75, 0.5, 0.25)  # how much of it is driven straight after the search's way
SHORT_SHARE = 0.1  # of the time given: the usual search's before the others, and each of ``lined_up``'s
FEW_CHANGES = 6  # gear changes with which turning on the spot is taken without looking whether lining up has fewer
BESIDE_MOST_M, ON_RAD = 0.02, pi / 60  # ``straight_on``: beside the goal at most, as a pallet lands beside its place anyway; and headed as it but for this
LOOK_ON, LOOK_ON_S = 6, 6.0  # joins searched after the best way so far, and for how long: 0.3-3 s each where they fail


def strokes(pose, turn: int, gear: int, checker, config, *, barred=(), driven: int = 1, deadline=None) -> list:
    """``[(poses, gear, curvature), ...]``: the first pose of each is where it starts. ``turn``: 1 left, -1 right; ``gear``:
    the first stroke's. Empty when there is room neither way. ``driven``: -1 for a goal's, which the truck drives the other way
    round: the gear a ``barred`` way is held against. ``deadline``: no stroke is begun after it."""
    k = config.curvature_limit_inv_m
    margin = ha.sweep_margin_m(config.clearance_m, STEP_M, checker.radius_m, k)
    got, at, left, stuck = [], tuple(float(v) for v in pose), TURN_RAD, 0
    while len(got) < STROKES_MOST and left > 1e-6 and stuck < 2 and (deadline is None or time.monotonic() <= deadline):
        curvature, way, turned = gear * turn * k, [at], 0.0
        while len(way) * STEP_M <= STROKE_MOST_M + 1e-9 and turned < left - 1e-6:
            if not checker.free(ha._advance(way[-1], gear * STEP_M / 2, curvature), margin):
                break
            on = ha._advance(way[-1], gear * STEP_M, curvature)
            if barred and any(ha._through_bar(q, driven * gear, barred) for q in (way[-1], on)) or not checker.free(on, margin):  # as the next stroke's first step asks: ended nearer it could not start
                break
            way.append(on)
            turned += STEP_M * k
        if (len(way) - 1) * STEP_M >= STROKE_LEAST_M - 1e-9:
            got.append((way, gear, curvature))
            at, left, stuck = way[-1], left - turned, 0
        else:
            stuck += 1  # no room that way: the other gear, and with none there either it is over
        gear = -gear
    return got


def _pieces(way: ha.PlanResult):
    return way.poses[1:].tolist(), way.directions[1:].tolist(), way.curvatures_inv_m[1:].tolist()


def joined(start, out, between: ha.PlanResult, into) -> ha.PlanResult:
    """The strokes out of the start, the search's way, and the goal's strokes driven back into it, as one plan."""
    poses, gears, bends = [list(start)], [], []
    for way, gear, curvature in out:
        poses += [list(p) for p in way[1:]]
        gears += [gear] * (len(way) - 1)
        bends += [curvature] * (len(way) - 1)
    p, g, c = _pieces(between)
    poses, gears, bends = poses + p, gears + g, bends + c
    for way, gear, curvature in reversed(into):
        poses += [list(q) for q in way[-2::-1]]
        gears += [-gear] * (len(way) - 1)
        bends += [curvature] * (len(way) - 1)  # both the travel and the turn change sign: the wheels stand the same
    length = between.length_m + STEP_M * sum(len(way) - 1 for way, _, _ in (*out, *into))
    return replace(between, poses=np.asarray(poses, dtype=float), directions=np.asarray(gears[:1] + gears, dtype=np.int8),
                   curvatures_inv_m=np.asarray(bends[:1] + bends, dtype=float), length_m=float(length))


def gear_changes(plan: ha.PlanResult) -> int:
    return int(np.count_nonzero(np.diff(plan.directions.astype(int))))


def plan(start: Pose2D, goal: Pose2D, obstacles, footprint, bounds, config, *, occupancy=None, deadline=None, barred=(), shots=False) -> ha.PlanResult:
    """The way with the fewest gear changes among those found by ``deadline`` (None: among all tried); the search's own failure
    when there is none. ``shots``: only those joined by one curve, a second or two; None: all but those. For after ``plan_hybrid_astar`` failed: its own way, where it has one, is the smoother."""
    checker = ha.make_checker(obstacles, footprint, bounds, occupancy)
    ends = [(p.x_m, p.y_m, ha._wrap(p.yaw_rad)) for p in (start, goal)]
    for end, name in zip(ends, ("start", "goal"), strict=True):
        if not checker.free(end, config.clearance_m):
            return ha._failure(f"invalid_{name}")
    outs, intos = ([strokes(end, turn, gear, checker, config, barred=barred, driven=driven, deadline=deadline)
                    for turn in (1, -1) for gear in (1, -1)] for end, driven in zip(ends, (1, -1), strict=True))
    tries = {}  # the nearest ends first: the turn left between them, as the way it takes, and what lies between
    for a in SHARES if deadline is None or time.monotonic() <= deadline else ():
        for b in SHARES:
            for out in outs:
                for into in intos:
                    n, m = round(a * len(out)), round(b * len(into))
                    p, q = out[n - 1][0][-1] if n else ends[0], into[m - 1][0][-1] if m else ends[1]
                    if n + m or ends[0] == ends[1]:
                        apart = abs(ha._wrap(p[2] - q[2])) / config.curvature_limit_inv_m + hypot(p[0] - q[0], p[1] - q[1])
                        tries.setdefault((*np.round(p, 3), *np.round(q, 3)), (apart, n + m, out[:n], into[:m]))
    least = max(config.rs_min_segment_m, 0.15)
    best, failed, late, since = None, ha._failure("no_path"), deadline is not None and time.monotonic() > deadline, 0
    extra = {"barred": barred} if barred else {}
    ordered = sorted(tries.values(), key=lambda t: t[:2])
    joins = [replace(config, **SHOT, rs_min_segment_m=least),
             *(replace(config, **JOIN, max_expansions=n, rs_min_segment_m=least) for n in (FIRST_EXPANSIONS, JOIN_EXPANSIONS))]
    for join in joins[:1] if shots else joins[1:] if shots is None else joins:
        searched, on_until = join.max_expansions > 1, time.monotonic() + LOOK_ON_S
        for _, _, out, into in ordered:
            if late := deadline is not None and time.monotonic() > deadline:
                break
            if best is not None and (gear_changes(best) <= ENOUGH_CHANGES or len(out) + len(into) - 1 >= gear_changes(best)
                                     or searched and (since >= LOOK_ON or time.monotonic() > on_until)):
                continue
            a, b = (Pose2D(*way[-1][0][-1]) if way else end for way, end in ((out, start), (into, goal)))
            got = ha.plan_hybrid_astar(a, b, obstacles, footprint, bounds, join, occupancy=occupancy, deadline=deadline, **extra)
            since += searched
            if got.success:
                whole = joined(ends[0], out, got, into)
                if best is None or gear_changes(whole) < gear_changes(best):
                    best, since, on_until = whole, 0, time.monotonic() + LOOK_ON_S
    if best is not None:
        return best
    return replace(failed, status="timeout") if late else failed


def straight_in(goal, checker, config, *, barred=(), gear: int = -1, driven: int = 1) -> list:
    """The poses from ``goal`` straight back (``gear`` 1: ahead), as far as there is room. ``driven``: the gear the truck drives it in."""
    margin = ha.sweep_margin_m(config.clearance_m, STEP_M, checker.radius_m, 0.0)
    way = [tuple(float(v) for v in goal)]
    while (len(way) - 1) * STEP_M < LINED_MOST_M - 1e-9:
        on = ha._advance(way[-1], gear * STEP_M, 0.0)
        if barred and any(ha._through_bar(q, driven, barred) for q in (way[-1], on)) or not checker.free(on, margin):
            break
        way.append(on)
    return way


def lined_up(start: Pose2D, goal: Pose2D, obstacles, footprint, bounds, config, *, occupancy=None, deadline=None, barred=(), each_s=None, shots=False):
    """The way to a place before the goal, by one curve (``shots``) or searched, and straight in from there; None where there is no such way. Between two walls hardly wider
    than the truck the search's own motions seldom end on the one line that leads in."""
    checker = ha.make_checker(obstacles, footprint, bounds, occupancy)
    way = straight_in((goal.x_m, goal.y_m, ha._wrap(goal.yaw_rad)), checker, config, barred=barred)
    if (len(way) - 1) * STEP_M < LINED_LEAST_M - 1e-9:
        return None
    extra = {"barred": barred} if barred else {}
    if shots:
        config = replace(config, **SHOT, rs_min_segment_m=max(config.rs_min_segment_m, 0.15))
    for share in LINED:
        now = time.monotonic()
        if deadline is not None and now > deadline:
            return None
        ends = [v for v in (deadline, None if each_s is None else now + each_s) if v is not None]
        into = way[:1 + round(share * (len(way) - 1))]
        got = ha.plan_hybrid_astar(start, Pose2D(*into[-1]), obstacles, footprint, bounds, config, occupancy=occupancy,
                                   deadline=min(ends) if ends else None, **extra)
        if got.success:
            return joined((start.x_m, start.y_m, ha._wrap(start.yaw_rad)), [], got, [(into, -1, 0.0)])
    return None


def along(pose, line, out: bool = False) -> bool:
    """Whether ``pose`` is on the straight way that leads to the pose ``line`` (``out``: from it, evened out on the way): where the truck
    goes along a trailer's wall it is let nearer to it, by the plan and the permission alike, and nowhere else."""
    dx, dy, c, s = pose[0] - line[0], pose[1] - line[1], np.cos(line[2]), np.sin(line[2])
    on = abs(dx * c + dy * s)
    return bool(on <= ALONG_M and abs(dy * c - dx * s) <= ALONG_OFF_M + (on * ALONG_RAD if out else 0.0) and abs(ha._wrap(pose[2] - line[2])) <= ALONG_RAD)


def kept(plan, start: Pose2D, goal: Pose2D, checker, clearance_m: float) -> bool:
    """Whether every pose of ``plan`` is ``along`` the way out or in, or has the room the usual ``checker`` asks for."""
    a, b = ((p.x_m, p.y_m, p.yaw_rad) for p in (start, goal))
    return all(along(p, a, True) or along(p, b) or checker.free(tuple(p), clearance_m) for p in plan.poses)


def straight_on(start: Pose2D, goal: Pose2D, obstacles, footprint, bounds, config, *, occupancy=None, deadline=None, barred=(), ok=None):
    """One curve on, or back, without a gear change, to the goal or to the nearest place up to ``BESIDE_MOST_M`` beside it, the heading the goal's; None
    where there is none. Between two walls a truck a centimetre off its line has no room to come back to it in the last metre, and else
    drives out and in again for that centimetre. ``ok``: asked of a way found."""
    ahead, across = np.cos(goal.yaw_rad), np.sin(goal.yaw_rad)
    if abs(ha._wrap(start.yaw_rad - goal.yaw_rad)) > ON_RAD:
        return None
    gear = 1 if (goal.x_m - start.x_m) * ahead + (goal.y_m - start.y_m) * across > 0.0 else -1
    one = replace(config, **{**SHOT, "collision_step_m": STEP_M}, rs_min_segment_m=max(config.rs_min_segment_m, 0.15))
    extra = {"barred": barred} if barred else {}
    for off in (0.0, *(s * n * 0.01 for n in range(1, round(BESIDE_MOST_M * 100) + 1) for s in (1, -1))):
        if deadline is not None and time.monotonic() > deadline:
            return None
        got = ha.plan_hybrid_astar(start, Pose2D(goal.x_m - off * across, goal.y_m + off * ahead, goal.yaw_rad), obstacles, footprint, bounds, one,
                                   occupancy=occupancy, deadline=deadline, **extra)
        if got.success and (got.directions * gear).min() > 0 and (ok is None or ok(got)):
            return got
    return None


def by_straights(start: Pose2D, goal: Pose2D, obstacles, footprints, bounds, configs, *, occupancy=None, deadline=None, barred=()) -> ha.PlanResult:
    """Straight out of where the truck stands and straight into its place by the first of ``footprints`` and ``configs``, as between a
    trailer's walls, and between the two as ever by the second. A third is the truck's own width, for the way out where the first has none: a map
    draws a wall up to a cell nearer than it is, and the truck stands beside one where it does; out it comes to the drawn one by no more."""
    tight, usual, *own = (ha.make_checker(obstacles, f, bounds, occupancy) for f in footprints)
    margin = ha.sweep_margin_m(configs[1].clearance_m, STEP_M, usual.radius_m, configs[1].curvature_limit_inv_m)

    def room(p):
        """Whether the truck may turn there to either side: not so between walls it fits in only along them."""
        return all(usual.free((p[0], p[1], p[2] + a), margin) for a in (0.0, ROOM_RAD, -ROOM_RAD))

    def ways(pose, gears, out, tight=tight):
        """[(the straight, its gear, a bend it begins with, its steps), ...]: to where there is room to turn; none needed: an empty one."""
        at = (pose.x_m, pose.y_m, ha._wrap(pose.yaw_rad))
        if room(at):
            return [([at], 0, 0.0, 0)]
        got = []
        for gear, bend, turn in [(gear, 0.0, 0.0) for gear in gears] + [(gears[0], k, a) for a in EVEN_RAD for k in EVEN_K if out]:
            if bend and any(w[1] == gear for w in got):
                break  # straightened on its way only where it cannot go straight
            way = [at]
            while (len(way) - 1) * STEP_M * abs(bend) < turn - 1e-9:
                on = ha._advance(way[-1], gear * STEP_M, bend)
                if barred and ha._through_bar(on, gear, barred) or not tight.free(on, ha.sweep_margin_m(configs[0].clearance_m, STEP_M, tight.radius_m, bend)):
                    break
                way.append(on)
            if (len(way) - 1) * STEP_M * abs(bend) < turn - 1e-9:
                continue
            bent = len(way) - 1
            way = way[:-1] + straight_in(way[-1], tight, configs[0], barred=barred, gear=gear, driven=gear if out else -gear)
            free = next((n for n, p in enumerate(way) if room(p)), None)
            if free is not None:
                got += [(way[:n + 1], gear, bend, bent) for n in sorted({min(free + round(m / STEP_M), len(way) - 1) for m in ROOM_ON_M}) if room(way[n])]
        return got + [([at], 0, 0.0, 0)] * usual.free(at, margin)  # last: searched for from there as it is

    stands, ends = (lambda ck, p=p: ck.free((p.x_m, p.y_m, p.yaw_rad), configs[0].clearance_m) for p in (start, goal))
    if not any(map(stands, (tight, *own))):
        return ha._failure("invalid_start")
    if not ends(tight):
        return ha._failure("invalid_goal")
    outs, intos = ways(start, (-1, 1), True) if stands(tight) else [], ways(goal, (-1,), False)
    if own and not outs:
        outs = ways(start, (-1, 1), True, own[0]) if stands(own[0]) else []
    pairs = sorted(((o, i) for o in outs for i in intos), key=lambda p: (sum(not room(way[0][-1]) for way in p), len(p[0][0]) + len(p[1][0])))
    for n, ((out, gear, bend, bent), (into, back, _, _)) in enumerate(pairs):
        now = time.monotonic()
        if deadline is not None and now > deadline:
            return ha._failure("timeout")
        got = search(Pose2D(*out[-1]), Pose2D(*into[-1]), obstacles, footprints[1], bounds, configs[1], occupancy=occupancy, barred=barred,
                     deadline=None if deadline is None else now + (deadline - now) * max(0.3, 1 / (len(pairs) - n)))
        if got.success:
            whole = joined(out[0], [part for part in ((out[:bent + 1], gear, bend), (out[bent:], gear, 0.0)) if len(part[0]) > 1], got, [(into, back, 0.0)] if back else [])
            if kept(whole, start, goal, usual, configs[1].clearance_m):
                return whole
    return ha._failure("no_path")


OUT_ON_M, OUT_ROOM_M, OUT_SHARE = (0.0, 0.10, 0.25), 0.01, 0.7  # so far past where the truck is clear of them first, by so much more than the clearance; of the time


def out_and_in(between, clear):
    """``between`` (``plan_hybrid_astar``'s form) for a truck that stands, or is to stand, with what it carries close between others of the kind:
    straight back out first and straight in last, as far as it is nearer to them than it need be elsewhere (``clear``, ``occupancy`` with all
    the room round each), and the way between on ``clear``. Where the truck is not so near, or there is no such way: as ever, by ``occupancy``."""
    def plan(start, goal, obstacles, footprint, bounds, config, *, occupancy=None, deadline=None, barred=(), **kw):
        kw = {**kw, "barred": barred} if barred else kw
        near, free = (ha.make_checker(obstacles, footprint, bounds, g) for g in (occupancy, clear))

        def ways(pose, driven):
            at = (pose.x_m, pose.y_m, ha._wrap(pose.yaw_rad))
            if free.free(at, config.clearance_m):
                return [[at]]
            line = straight_in(at, near, config, barred=barred, driven=driven)
            ok = [free.free(p, config.clearance_m + OUT_ROOM_M) for p in line]
            ends = {min(ok.index(True) + round(m / STEP_M), len(line) - 1) for m in OUT_ON_M} if any(ok) else ()
            return [line[:n + 1] for n in sorted(ends) if ok[n]]

        outs, intos = ways(start, -1), ways(goal, 1)
        pairs = sorted(((o, i) for o in outs for i in intos), key=lambda p: len(p[0]) + len(p[1]))
        for n, (out, into) in enumerate(pairs):
            now = time.monotonic()
            until = None if deadline is None else now + OUT_SHARE * (deadline - now) * max(0.4, 1 / (len(pairs) - n))
            got = between(Pose2D(*out[-1]), Pose2D(*into[-1]), obstacles, footprint, bounds, config, occupancy=clear, deadline=until, **kw)
            if got.success:
                first, last = ([(way, -1, 0.0)] if len(way) > 1 else [] for way in (out, into))
                return joined(out[0], first, got, last) if first or last else got
        return between(start, goal, obstacles, footprint, bounds, config, occupancy=occupancy, deadline=deadline, **kw)

    return plan


def search(start: Pose2D, goal: Pose2D, obstacles, footprint, bounds, config, *, occupancy=None, deadline=None, barred=(), more=None) -> ha.PlanResult:
    """``plan_hybrid_astar``, and where it finds nothing in a short time ``lined_up`` and ``plan``; then the usual search again, in the
    rest. ``more``: (share of the time, s at most) the usual search has once more where the joins by one curve have none, before the longer joins."""
    began, extra = time.monotonic(), {"barred": barred} if barred else {}
    short_s = None if deadline is None else SHORT_SHARE * max(deadline - began, 0.0)
    around, rest = (obstacles, footprint, bounds, config), dict(occupancy=occupancy, deadline=deadline, barred=barred)

    def usual(until):
        return ha.plan_hybrid_astar(start, goal, *around, occupancy=occupancy, deadline=until, **extra)

    got = usual(None if deadline is None else began + short_s)
    if got.success or got.status in ("invalid_start", "invalid_goal"):
        return got
    lined = lined_up(start, goal, *around, **rest, shots=True)
    if lined is not None:
        return lined
    turned = plan(start, goal, *around, **rest, shots=True)
    if turned.success and gear_changes(turned) <= FEW_CHANGES:
        return turned
    if more is not None and not turned.success and got.status == "timeout" and (now := time.monotonic()) < deadline:
        got = usual(now + min(more[0] * (deadline - now), more[1]))
        if got.success:
            return got
    lined = lined_up(start, goal, *around, **rest, each_s=short_s)
    if lined is not None and (not turned.success or gear_changes(lined) < gear_changes(turned)):
        return lined
    again = plan(start, goal, *around, **rest, shots=False if turned.success else None)  # those in vain are not tried twice
    if again.success and (not turned.success or gear_changes(again) < gear_changes(turned)):
        return again
    if turned.success:
        return turned
    if got.status == "timeout" and time.monotonic() < deadline:
        got = usual(deadline)
    return again if got.status == "no_path" and again.status == "timeout" else got  # out of time is not a no
