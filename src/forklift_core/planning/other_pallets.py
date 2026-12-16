"""The pallets that are not the mission's target on the real truck's paths (docs/plans/2026-12-17-other-pallets-as-
obstacles.md): the LiDAR passes over them, so the plan alone keeps clear of the ones that were seen.

A search keeps the observation's own error away from each (``grown``), and the path it gives is then judged by what
would really touch: the truck's parts (the body and the two fork blades, not the planner's one wide box) against the
pallets at their observed size (``touched``)."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from forklift_core.planning.geometry import Rectangle

TOUCH_M = 0.001              # on a turn, a gap not shown to be more than this is a touch
ROUNDING_M = 1e-9            # a distance this small is none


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


def part_gap(poses, part, rectangle: Rectangle) -> float:
    """The smallest distance from ``part`` to ``rectangle`` anywhere on the path, between its poses too (0: they touch,
    or a turn cannot be shown to stay ``TOUCH_M`` apart). A straight piece is its swept outline. On a turn no point comes
    nearer between two poses than what their distances leave of its travel, and a piece this does not clear is
    halved."""
    from forklift_core.planning.b_approach import _rect_corners, polygon_distance

    path, rect = np.asarray(poses, float), _rect_corners(rectangle)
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
    return {o.name: min(part_gap(poses, q, o.rectangle) for q in parts) for o in others}


def touched(clear: dict) -> tuple:
    return tuple(n for n, g in clear.items() if g <= 0.0)


def near(poses, parts, others) -> tuple:
    """The pallets the path would touch if they stood off and turned by their observation's error: worth a word, not a
    refusal."""
    return tuple(o.name for o in others if any(part_gap(poses, q, o.grown) <= 0.0 for q in parts))


def search_rectangles(others, footprint, ends, clearance_m: float) -> tuple:
    """What a search keeps clear of, one list per try: each pallet with its error; then, for a pallet that one of the
    search's ``ends`` already stands too near to, as observed -- or not at all when the planner's one wide box still
    meets it there (the real outline is judged on the path); then every pallet as observed. The others keep theirs, so
    a pallet beside the start never opens the way through another one (Codex round 2 P2-1)."""
    from forklift_core.planning.geometry import Bounds, FootprintCollisionChecker

    far = Bounds(-1e6, 1e6, -1e6, 1e6)

    def free(rect):  # the search's own check of its ends (Codex round 3 P2-1)
        check = FootprintCollisionChecker([rect], footprint, far)
        return all(check.free((e.x_m, e.y_m, e.yaw_rad), clearance_m) for e in ends)

    seen = {o.name: o.rectangle if free(o.rectangle) else None for o in others}
    tries = [[o.grown for o in others], [o.grown if free(o.grown) else seen[o.name] for o in others],
             [seen[o.name] for o in others]]
    out: list = []
    for t in tries:
        t = [r for r in t if r is not None]
        if t not in out:
            out.append(t)
    return tuple(out)


__all__ = ["OtherPallet", "gaps", "near", "part_gap", "search_rectangles", "touched"]
