"""The pallets that are not the mission's target on the real truck's paths (docs/plans/2026-12-17-other-pallets-as-
obstacles.md): the LiDAR passes over them, so the plan alone keeps clear of the ones that were seen.

A search keeps the observation's own error away from each (``grown``), and the path it gives is then judged by what
would really touch: the truck's parts (the body and the two fork blades, not the planner's one wide box) against the
pallets at their observed size (``touched``)."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace
from types import SimpleNamespace

import numpy as np

from forklift_core.planning.geometry import Rectangle
from forklift_core.survey.platform_scan import kept_off

TOUCH_M = 0.001              # on a turn, a gap not shown to be more than this is a touch
ROUNDING_M = 1e-9            # a distance this small is none
DEEPER_M = 0.02              # a start overlap that grows longer or wider by more than this comes deeper in ...
DEEPER_M2 = 1e-6             # ... unless its area does not grow: a corner's line along a side (Codex PR B round 3 P1-1)
FIRST_STEP_M = 0.04          # beside a cut pallet: what the search's first step grows the outline by between its poses
DETOUR_S = 60.0              # the time a standing truck's plan gives the ways round the other pallets, all together
PAST_S = 2.0                 # and, a way found, one that keeps off what may go on past a platform's unseen side too (docs/plans/2026-12-30-operating-unseen-side.md)


@dataclass(frozen=True)
class OtherPallet:
    """One pallet in the planner's frame: its centre, its size, and how far off the observation may be."""
    name: str
    x_m: float
    y_m: float
    yaw_rad: float
    depth_m: float
    width_m: float
    error_m: float = 0.0
    error_deg: float = 0.0
    body_only: bool = False  # a support the blades (and the load) are above: only the first part is judged against it
    # a platform's sides nobody saw ("front", "back", "left", "right"): it may go on past them (platform_scan.kept_off)
    unseen: tuple = field(default=(), metadata={"record_omit_default": True})

    def meets(self, parts) -> tuple:
        return tuple(parts)[:1] if self.body_only else tuple(parts)

    @property
    def rectangle(self) -> Rectangle:
        return Rectangle(self.x_m, self.y_m, self.depth_m, self.width_m, self.yaw_rad)

    @property
    def grown(self) -> Rectangle:
        from forklift_core.planning.b_approach import range_rectangle

        return range_rectangle((self.x_m, self.y_m, self.yaw_rad), self.error_m, self.error_deg, self.depth_m,
                               self.width_m)


def _between(a, b, f: float) -> np.ndarray:
    """The pose a share ``f`` of the way from ``a`` to ``b`` on the arc through both (a straight without a turn)."""
    dyaw = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
    dx, dy = b[0] - a[0], b[1] - a[1]
    if abs(dyaw) < 1e-9:
        return np.array([a[0] + f * dx, a[1] + f * dy, a[2] + f * dyaw])
    k, turn = math.sin(f * dyaw / 2) / math.sin(dyaw / 2), -(1.0 - f) * dyaw / 2
    c, s = math.cos(turn), math.sin(turn)
    return np.array([a[0] + k * (c * dx - s * dy), a[1] + k * (s * dx + c * dy), a[2] + f * dyaw])


def _travel(a, b, reach: float) -> float:
    """At least as far as any point within ``reach`` of the axle moves from ``a`` to ``b``."""
    dyaw = abs(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))
    chord = math.hypot(b[0] - a[0], b[1] - a[1])
    return chord * (1.0 if dyaw < 1e-9 else (dyaw / 2) / math.sin(dyaw / 2)) + reach * dyaw


def _box(pose, part) -> np.ndarray:
    front, rear, half, lat = part
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([(pose[0] + c * u - s * v, pose[1] + s * u + c * v)
                     for u, v in ((front, lat + half), (front, lat - half), (-rear, lat - half), (-rear, lat + half))])


def _swept(a, b) -> np.ndarray:
    """The outline of a box moved straight from corners ``a`` to ``b``: the convex hull of both."""
    pts = sorted({(float(x), float(y)) for x, y in np.vstack([a, b])})

    def half(seq):
        out: list = []
        for q in seq:
            while len(out) > 1 and ((out[-1][0] - out[-2][0]) * (q[1] - out[-2][1])
                                    - (out[-1][1] - out[-2][1]) * (q[0] - out[-2][0])) <= 0.0:
                out.pop()
            out.append(q)
        return out[:-1]

    return np.array(half(pts) + half(pts[::-1]))


def polygon_distance(pa, pb) -> float:
    """``b_approach.polygon_distance`` on plain numbers: the withdraw's recheck runs on the control thread (Codex PR B
    round 2 P2-5)."""
    pa, pb = [(float(x), float(y)) for x, y in pa], [(float(x), float(y)) for x, y in pb]
    apart = False
    for p in (pa, pb):
        for i, (x0, y0) in enumerate(p):
            x1, y1 = p[(i + 1) % len(p)]
            nx, ny = y0 - y1, x1 - x0
            a, b = [x * nx + y * ny for x, y in pa], [x * nx + y * ny for x, y in pb]
            if max(a) < min(b) or max(b) < min(a):
                apart = True
                break
        if apart:
            break
    if not apart:
        return 0.0
    best = math.inf
    for p, q in ((pa, pb), (pb, pa)):
        for i, (x0, y0) in enumerate(q):
            x1, y1 = q[(i + 1) % len(q)]
            dx, dy = x1 - x0, y1 - y0
            n = dx * dx + dy * dy
            for x, y in p:
                f = 0.0 if n == 0.0 else min(1.0, max(0.0, ((x - x0) * dx + (y - y0) * dy) / n))
                d = (x - x0 - f * dx) ** 2 + (y - y0 - f * dy) ** 2
                if d < best:
                    best = d
    return math.sqrt(best)


def _pieces(poses) -> np.ndarray:
    """The path without the poses inside its straight runs (same heading, same way along one line)."""
    path = np.asarray(poses, float)
    if len(path) < 3:
        return path
    step = np.diff(path, axis=0)
    n = np.hypot(step[:, 0], step[:, 1])
    a, b = step[:-1], step[1:]
    inside = (np.abs(step[:, 2]) < 1e-9)[:-1] & (np.abs(step[:, 2]) < 1e-9)[1:] \
        & (np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) <= 1e-9) & (a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1] >= 0.0) \
        & (n[:-1] > 1e-6) & (n[1:] > 1e-6)
    return path[np.concatenate(([True], ~inside, [True]))]


def part_gap(poses, part, rectangle: Rectangle) -> float:
    """The smallest distance from ``part`` to ``rectangle`` anywhere on the path, between its poses too (0: they touch,
    or a turn cannot be shown to stay ``TOUCH_M`` apart). A straight piece is its swept outline. On a turn no point comes
    nearer between two poses than what their distances leave of its travel, and a piece this does not clear is
    halved."""
    from forklift_core.planning.b_approach import _rect_corners

    path, rect = _pieces(poses), _rect_corners(rectangle)
    front, rear, half, lat = part
    reach = math.hypot(max(front, rear), abs(lat) + half)
    c, s = np.cos(path[:, 2]), np.sin(path[:, 2])
    mid = (front - rear) / 2
    # a distance no larger than the true one, cheap: only the poses it cannot clear are measured
    low = np.hypot(path[:, 0] + c * mid - s * lat - rectangle.x_m, path[:, 1] + s * mid + c * lat - rectangle.y_m) \
        - math.hypot((front + rear) / 2, half) - math.hypot(rectangle.length_m, rectangle.width_m) / 2
    known: dict = {}

    def at(i):
        if i not in known:
            known[i] = polygon_distance(_box(path[i], part), rect)
        return known[i]

    best = at(int(np.argmin(low)))
    for i in range(len(path)):
        if low[i] < best:
            best = min(best, at(i))
    for i in range(len(path) - 1):
        move = _travel(path[i], path[i + 1], reach)
        if best <= 0.0 or (low[i] + low[i + 1] - move) / 2 >= best:
            continue
        if abs(math.remainder(path[i + 1, 2] - path[i, 2], math.tau)) < 1e-9:
            best = min(best, polygon_distance(_swept(_box(path[i], part), _box(path[i + 1], part)), rect))
            continue
        todo = [(path[i], at(i), path[i + 1], at(i + 1), move)]
        while todo and best > 0.0:
            a, da, b, db, move = todo.pop()
            best = min(best, da, db)
            if da + db - move > 2 * TOUCH_M:  # nowhere between them nearer than that
                continue
            if move < TOUCH_M / 2:
                best = 0.0
                break
            m = _between(a, b, 0.5)
            dm, half_move = polygon_distance(_box(m, part), rect), _travel(a, m, reach)
            todo += [(a, da, m, dm, half_move), (m, dm, b, db, half_move)]
    return float(best) if best > ROUNDING_M else 0.0


def gaps(poses, parts, others) -> dict:
    """name -> the smallest distance between the truck and that pallet over the path (0: they touch). ``parts``:
    (front, rear, half width, lateral offset) from the rear axle, one per part of the truck."""
    return {o.name: min(part_gap(poses, q, o.rectangle) for q in o.meets(parts)) for o in others}


def touched(clear: dict) -> tuple:
    return tuple(n for n, g in clear.items() if g <= 0.0)


def near(poses, parts, others) -> tuple:
    """The pallets the path would touch if they stood off and turned by their observation's error: worth a word, not a
    refusal."""
    path = np.asarray(poses, float)
    grown = {o.name: (o.grown, o.meets(parts)) for o in others}
    return tuple(n for n, (r, qs) in grown.items()
                 if any(not _far(path, q, r) and part_gap(path, q, r) <= 0.0 for q in qs))


@dataclass(frozen=True)
class Support:
    """What a pallet stands on, as the operator put it on the map (docs/plans/2026-12-17-raised-drop.md 2): a rectangle
    of ``height_m``. ``role``: ``pick`` / ``drop`` under this job's pallet and drop (``pick+drop``: one under both),
    ``left`` what an earlier job used."""
    name: str
    x_m: float
    y_m: float
    yaw_rad: float
    depth_m: float
    width_m: float
    height_m: float
    role: str = "left"
    ahead_m: float = 0.0  # what of its front edge is before the pallet's face: the straights of the pick leave it out
    # ``OtherPallet.unseen``: for the ways that are looked for, not the straights to and from a pallet
    unseen: tuple = field(default=(), metadata={"record_omit_default": True})

    def seen(self, leg: str, body_only: bool) -> OtherPallet:
        cut = self.ahead_m if leg in ("insert", "extract") else 0.0
        return OtherPallet(self.name, self.x_m + cut / 2 * math.cos(self.yaw_rad), self.y_m + cut / 2 * math.sin(self.yaw_rad),
                           self.yaw_rad, self.depth_m - cut, self.width_m, body_only=body_only,
                           unseen=self.unseen if leg in ("approach", "transport", "return") else ())


OVER_SUPPORT_M = 0.065  # the carried pallet's underside this far above a support passes over it (``LiftPlan``'s rise)


@dataclass(frozen=True)
class SupportsOnRoute:
    """The supports, how high the carried pallet's underside rides, and the height it is put down at."""
    supports: tuple
    rides_m: float = 0.0
    drop_m: float = 0.0

    def on(self, leg: str) -> tuple:
        """The supports as ``leg``'s plan sees them (raised drop 5). The body is never above one; the blades and the
        load are where they go in over it or ride high enough."""
        out = []
        for s in self.supports:
            if leg in ("approach", "return"):
                over = False
            elif leg == "insert":
                over = "pick" in s.role
            elif leg == "withdraw":
                over = "drop" in s.role or self.drop_m > s.height_m
            else:  # extract, transport, delivery: a straight out of or in over the job's own support is not gone round
                over = {"extract": "pick", "delivery": "drop"}.get(leg, "-") in s.role \
                    or self.rides_m - s.height_m >= OVER_SUPPORT_M - 1e-9
            out.append(s.seen(leg, over))
        return tuple(out)


@dataclass(frozen=True)
class OthersOnRoute:
    """What a mission's plans carry beside the scenario: the pallets, and the empty truck's parts."""
    pallets: tuple
    parts: tuple
    budget_s: float | None = None  # for the ways round them, each search of the plan (None: ``DETOUR_S``)
    supports: SupportsOnRoute | None = None
    load: tuple | None = None  # the carried pallet's centre from the axle (x, y, yaw), as the forks went in; None: straight

    def on(self, leg: str) -> tuple:
        """The pallets and the supports as ``leg``'s plan judges them."""
        return self.pallets if self.supports is None else (*self.pallets, *self.supports.on(leg))

    def under_load(self) -> tuple:
        """What the pallet must not be put down on: all but the support it is put on."""
        return (*self.pallets, *(() if self.supports is None else (
            o for s, o in zip(self.supports.supports, self.supports.on("return"), strict=True) if "drop" not in s.role)))


def load_part(geometry, load=None) -> tuple:
    """The carried pallet as one more part of the truck, as far aside on the forks as ``load`` has it. Its turn there, 2.9
    degrees at most, is left out: 7 mm at a corner, less than any pallet's place is known to, and a box drawn round the
    turned one refused a drop beside another pallet for good (Codex 2026-12-29)."""
    at, half = float(geometry.inserted_offset_m), float(geometry.pallet_depth_m) / 2
    return (at + half, half - at, float(geometry.pallet_width_m) / 2, 0.0 if load is None else float(load[1]))


def _shared(poly, rectangle) -> tuple:
    """(length, width, area) of what a convex polygon covers of the rectangle, along the rectangle's own sides."""
    c, s = math.cos(rectangle.yaw_rad), math.sin(rectangle.yaw_rad)
    out = [((x - rectangle.x_m) * c + (y - rectangle.y_m) * s, -(x - rectangle.x_m) * s + (y - rectangle.y_m) * c)
           for x, y in poly]
    for axis, half in ((0, rectangle.length_m / 2), (1, rectangle.width_m / 2)):
        for sign in (1, -1):
            kept = []
            for m, v in enumerate(out):
                w = out[m - 1]
                d, e = half - sign * v[axis], half - sign * w[axis]
                if (d >= 0.0) != (e >= 0.0):
                    f = e / (e - d)
                    kept.append((w[0] + f * (v[0] - w[0]), w[1] + f * (v[1] - w[1])))
                if d >= 0.0:
                    kept.append(v)
            out = kept
            if len(out) < 3:
                return 0.0, 0.0, 0.0
    xs, ys = [p[0] for p in out], [p[1] for p in out]
    area = abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(out, out[1:] + out[:1]))) / 2
    return max(xs) - min(xs), max(ys) - min(ys), area


def _far(path, part, rectangle) -> bool:
    """Cheaply: nowhere on the path, between its poses too, can the part reach the rectangle."""
    front, rear, half, lat = part
    c, s, mid = np.cos(path[:, 2]), np.sin(path[:, 2]), (front - rear) / 2
    low = np.hypot(path[:, 0] + c * mid - s * lat - rectangle.x_m, path[:, 1] + s * mid + c * lat - rectangle.y_m) \
        - math.hypot((front + rear) / 2, half) - math.hypot(rectangle.length_m, rectangle.width_m) / 2
    reach = math.hypot(max(front, rear), abs(lat) + half)
    move = max((_travel(a, b, reach) for a, b in zip(path, path[1:])), default=0.0)
    return float(low.min()) - move / 2 > TOUCH_M


def _meets(path, part, rectangle) -> str | None:
    """None: the part stays clear of it. ``start``: it stands in it and only comes out. ``blocking``: it comes into it,
    goes deeper, or comes back."""
    from forklift_core.planning.b_approach import _rect_corners

    if _far(path, part, rectangle) or part_gap(path, part, rectangle) > 0.0:
        return None
    if part_gap(path[:1], part, rectangle) > 0.0:
        return "blocking"
    rect, had = _rect_corners(rectangle), _shared(_box(path[0], part), rectangle)
    for k in range(1, len(path)):
        box = _box(path[k], part)
        now = _shared(box, rectangle)
        if now[2] <= 0.0 and polygon_distance(box, rect) > ROUNDING_M:
            return "blocking" if part_gap(path[k:], part, rectangle) <= 0.0 else "start"
        if max(now[0] - had[0], now[1] - had[1]) > DEEPER_M and now[2] - had[2] > DEEPER_M2:
            return "blocking"
    return "start"


def meets_steps(poses, parts, others):
    """The name of the first pallet a sampled way comes to, or None: a generator, one pose a step, for a control loop
    to spread (``judged`` halves its pieces as long as it needs, over 100 ms once). It comes to one where a part is
    nearer than half its travel between two samples, at the start too: rather a refusal too many."""
    path = np.asarray(poses, float)
    pairs = [(o, q, math.hypot(max(q[0], q[1]), abs(q[3]) + q[2])) for o in others for q in o.meets(parts)]
    move = {reach: max((_travel(a, b, reach) for a, b in zip(path, path[1:])), default=0.0) for _, _, reach in pairs}
    corners = {o.name: _corners(o.rectangle) for o in others}
    for pose in path:
        for o, part, reach in pairs:
            r, near_ = o.rectangle, move[reach] / 2 + TOUCH_M
            if math.hypot(r.x_m - pose[0], r.y_m - pose[1]) - reach - math.hypot(r.length_m, r.width_m) / 2 > near_:
                continue
            if polygon_distance(_box(pose, part), corners[o.name]) <= near_:
                return o.name
        yield
    return None


def _corners(rectangle):
    from forklift_core.planning.b_approach import _rect_corners

    return _rect_corners(rectangle)


def judged(poses, parts, others) -> dict:
    """``blocking``, ``close`` and ``at_start`` of a path (PlanResult.other_pallets). A part of the truck that already
    meets a pallet at the first pose stands there, so its estimate is what is off: the way out of it is not refused; a
    way deeper in or back into it is, and so is another part coming into it."""
    path = np.asarray(poses, float)
    blocking, start = [], []
    for o in others:
        met = {_meets(path, q, o.rectangle) for q in o.meets(parts)}
        if "blocking" in met:
            blocking.append(o.name)
        elif "start" in met:
            start.append(o.name)
    close = [n for n in near(path, parts, others) if n not in blocking and n not in start]
    return {k: v for k, v in (("blocking", blocking), ("close", close), ("at_start", start)) if v}


def _refused(status: str, note: dict):
    from forklift_core.planning.hybrid_astar import PlanResult

    return PlanResult(False, status, np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0,
                      other_pallets={k: note[k] for k in ("blocking", "out_of_time") if k in note})


def merged(plan, *more):
    """``plan`` with the notes of the pieces it was joined from."""
    notes = [n for n in (plan.other_pallets, *(m.other_pallets for m in more)) if n]
    if not notes:
        return plan
    return replace(plan, other_pallets={k: sorted({x for n in notes for x in n.get(k, ())})
                                        for k in ("blocking", "close", "at_start", "past") if any(n.get(k) for n in notes)})


def straight(plan, others, parts):
    """A fixed straight the other checks passed, judged by the truck's real outline."""
    if not others or not plan.success:
        return plan
    note = judged(plan.poses, parts, others)
    return _refused("straight_collision", note) if "blocking" in note else replace(plan, other_pallets=note or None)


class WayLimit(float):
    """The end of one way's part of the time of ``ways``. What a try with steering room, or the first short look, took of it
    and found nothing (``pallet_mission._search``, which adds it to ``given_s``) is given back, so the search at the limit
    has the time it had without that try -- never past the caller's own deadline (``cap``, from ``sooner``)."""
    given_s = 0.0
    cap = math.inf
    plain = False  # the first, short look for a way, by the plain connections alone

    def now(self) -> float:
        return min(float(self) + self.given_s, self.cap)


def may_go_on(others, start, footprint) -> dict:
    """What may go on past the sides nobody saw, by the platform's name: a map drive's rule, less where the truck stands at ``start``."""
    out = {}
    for o in others:
        if o.unseen:
            seen = o.rectangle
            part = SimpleNamespace(x=seen.x_m, y=seen.y_m, yaw=seen.yaw_rad, depth=seen.length_m, width=seen.width_m, unseen=o.unseen)
            x, y, yaw, depth, width = kept_off([part], (start.x_m, start.y_m, start.yaw_rad),
                                               (footprint.front_m, footprint.rear_m, footprint.half_width_m))[0]
            out[o.name] = Rectangle(x, y, depth, width, yaw)
    return out


def over_past(poses, parts, others, rooms: dict) -> list:
    """The platforms of ``rooms`` (``may_go_on``) the way passes within what may be there."""
    path = np.asarray(poses, float)
    return [o.name for o in others if (room := rooms.get(o.name)) is not None
            and any(part_gap(path, q, room) <= 0.0 for q in o.meets(parts) if not _far(path, q, room))]


def ways(search, ok, judge, others, footprint, ends, clearance_m: float, budget_s: float | None = None,
         even_failed: bool = False, *, poses=None, parts=()) -> tuple:
    """``_ways``, and then, where the way it took (``poses``: of a way) passes where a platform may go on past a side nobody
    saw, one that keeps off that too: looked for ``PAST_S`` at most, the way at hand taken otherwise, with ``past`` in its note."""
    got, note, first = _ways(search, ok, judge, others, footprint, ends, clearance_m, budget_s, even_failed)
    rooms = may_go_on(others, ends[0], footprint) if poses is not None and got is not None and ok(got) else {}
    names = over_past(poses(got), parts, others, rooms) if rooms else []
    if not names:
        return got, note, first
    limit = WayLimit(time.monotonic() + PAST_S)
    limit.cap = float(limit)  # nothing is given back to it: the truck stands meanwhile, with a way at hand
    wide = search(_kept_off(others, rooms, footprint, ends, clearance_m), limit)
    if ok(wide):
        around = judge(wide)
        if "blocking" not in around and len(left := over_past(poses(wide), parts, others, rooms)) < len(names):
            return wide, {**around, **({"past": left} if left else {})}, None
    return got, {**note, "past": names}, first


def _kept_off(others, rooms, footprint, ends, clearance_m: float) -> list:
    """What that search keeps clear of: each platform with what may be past its unseen sides, each pallet with its error. Where the
    way begins or ends too near to one, the most of it the search can still start beside, or what was seen of it."""
    from forklift_core.planning.geometry import Bounds, FootprintCollisionChecker

    far, out = Bounds(-1e6, 1e6, -1e6, 1e6), []

    def free(rect, more_m=0.0):
        check = FootprintCollisionChecker([rect], footprint, far)
        return all(check.free((e.x_m, e.y_m, e.yaw_rad), clearance_m + more_m) for e in ends)

    for o in others:
        for rect in (rooms.get(o.name, o.grown), o.rectangle):
            got = [rect] if free(rect) else cut(rect, lambda q: free(q, FIRST_STEP_M))
            if got:
                out += got
                break
    return out


def _ways(search, ok, judge, others, footprint, ends, clearance_m: float, budget_s: float | None = None,
          even_failed: bool = False) -> tuple:
    """(the way taken or None, its note, the first try round them) of ``search(extra rectangles, time limit)``.

    First the way there would be without them: one that ``judge`` has nothing against even with their error is taken, so
    a pallet that is in nobody's way costs nothing and changes nothing. Otherwise the ways round them share
    ``budget_s``, each a part of what is left, so one hopeless search never takes the next one's time (Codex PR B
    round 1 P2-5). None found: the first way if only their error touches it, else no way, the note naming them.
    ``even_failed``: the ways round are tried after a failed first one too -- a return that backs off first only where
    its start is not free (Codex PR B round 2 P2-2). ``out_of_time`` in a note: a way round them was still being looked
    for when its time ended (docs/plans/2026-12-17-standing-detour-second-try.md)"""
    base = search([], None)
    if not ok(base) and not even_failed:
        return base, {}, None  # no way even without them: they are not the reason
    note = judge(base) if ok(base) else {}
    if ok(base) and not note:
        return base, note, None
    first, end = None, time.monotonic() + (DETOUR_S if budget_s is None else budget_s)
    tries = search_rectangles(others, footprint, ends, clearance_m)
    short = False
    for k, rects in enumerate(tries):
        now = time.monotonic()
        if now >= end:
            short = True
            break
        own = WayLimit(now + (end - now) / (len(tries) - k))
        got = search(rects, own)
        end += own.given_s
        # its own part spent, or the caller's deadline before it
        short = short or not ok(got) and (time.monotonic() >= own.now() or str(
            getattr(getattr(got, "plan", got), "status", "")).endswith("timeout"))
        first = first or got
        if ok(got):
            around = judge(got)
            if "blocking" not in around:
                return got, around, None
    if short:
        note = {**note, "out_of_time": True}
    return (None if "blocking" in note else base), note, first


def route(search, others, parts, footprint, ends, clearance_m: float, budget_s: float | None = None,
          even_failed: bool = False):
    """The planner's ``search(extra rectangles, time limit)`` round the other pallets (``ways``), judged by the truck's
    real outline; with no such way its failure names the pallets in it (``other_pallets``)."""
    if not others:
        return search([], None)
    got, note, first = ways(search, lambda r: r.success, lambda r: judged(r.poses, parts, others), others, footprint,
                            ends, clearance_m, budget_s, even_failed, poses=lambda r: r.poses, parts=parts)
    late = {"out_of_time": True} if note.pop("out_of_time", False) else {}
    if got is not None:
        if got.success:
            return replace(got, other_pallets=note or None)
        return replace(got, other_pallets={"blocking": [], **late}) if late else got
    return _refused("path_collision", {**note, **late}) if first is None or first.success else replace(
        first, other_pallets={"blocking": note["blocking"], **late})


def sooner(deadline, limit):
    """A search's deadline under a ``ways`` time limit: the caller's own (none, a time, or a budget from now) or it."""
    if limit is None or deadline is None:
        return deadline if limit is None else limit
    own = time.monotonic() + deadline.seconds if hasattr(deadline, "seconds") else float(deadline)
    if isinstance(limit, WayLimit):  # still told to be a way round them, also where the caller's own comes first
        cap, limit = min(own, limit.cap), limit if own > limit else WayLimit(own)
        limit.cap = cap
        return limit
    return min(own, limit)


def cut(rect: Rectangle, free, step_m: float = 0.005) -> list:
    """``rect`` less what keeps it from being ``free``: for each side the largest part left by the thinnest strip off
    it that does. Together they leave out only the corner they all lose."""
    out = []
    c, s = math.cos(rect.yaw_rad), math.sin(rect.yaw_rad)
    for along, sign in ((True, 1), (True, -1), (False, 1), (False, -1)):
        size = rect.length_m if along else rect.width_m

        def less(k):
            d = sign * k * step_m / 2
            u, v = (d, 0.0) if along else (0.0, d)
            return Rectangle(rect.x_m + c * u - s * v, rect.y_m + s * u + c * v,
                             rect.length_m - k * step_m * along, rect.width_m - k * step_m * (not along), rect.yaw_rad)

        low, high = 0, int((size - 1e-9) / step_m)  # strips: ``low`` is not free
        if high < 1 or not free(less(high)):
            continue
        while high - low > 1:
            mid = (low + high) // 2
            low, high = (low, mid) if free(less(mid)) else (mid, high)
        out.append(less(high))
    return out


def search_rectangles(others, footprint, ends, clearance_m: float) -> tuple:
    """What a search keeps clear of, one list per try: each pallet with its error; then, for a pallet that one of the
    search's ``ends`` already stands too near to, as observed -- or the most of it the search can still start beside
    (``cut``; the real outline is judged on the path); then without that pallet, for a start the planner's one wide box
    cannot leave beside it; then every pallet as observed. The others keep theirs, so a
    pallet beside the start never opens the way through another one (Codex round 2 P2-1), nor through itself: a
    neighbour of the pallet just taken is within the planner's clearance of the loaded start."""
    from forklift_core.planning.geometry import Bounds, FootprintCollisionChecker

    far = Bounds(-1e6, 1e6, -1e6, 1e6)

    def free(rect, more_m=0.0):  # the search's own check of its ends (Codex round 3 P2-1)
        check = FootprintCollisionChecker([rect], footprint, far)
        return all(check.free((e.x_m, e.y_m, e.yaw_rad), clearance_m + more_m) for e in ends)

    seen = {o.name: [o.rectangle] if free(o.rectangle) else cut(o.rectangle, lambda q: free(q, FIRST_STEP_M))
            for o in others}
    grown = {o.name: [o.grown] if free(o.grown) else None for o in others}
    tries = [[o.grown for o in others], [r for o in others for r in grown[o.name] or seen[o.name]],
             [r for o in others for r in grown[o.name] or ()], [r for o in others for r in seen[o.name]]]
    out: list = []
    for t in tries:
        if t and t not in out:
            out.append(t)
    return tuple(out)


__all__ = ["OVER_SUPPORT_M", "OtherPallet", "OthersOnRoute", "Support", "SupportsOnRoute", "gaps", "judged", "load_part", "merged", "near", "part_gap", "route",
           "search_rectangles", "sooner", "straight", "touched", "ways"]
