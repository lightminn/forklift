"""Where the truck stands to see a low platform from all sides, and what it keeps off meanwhile: the LiDAR passes over the platform,
so until a side is seen the way is planned round more than what is known (docs/plans/2026-12-30-platform-scan.md). Poses (x, y, rad)
on the map, the truck's of its rear axle."""
from __future__ import annotations

import math

FIRST_M = 1.2  # a side of the square kept free round the point touched before anything is seen: the truck day's board was 0.8 by 1.25
UNSEEN_M = 0.8  # and past a side nobody has seen: a board of 1.7 m seen from 2 m off goes on for 0.7
BODY_M = 0.05  # the truck stands there, so nothing kept off reaches nearer to it
UNSEEN_LENS_M = 1.3  # before one that may lie so much nearer: the tips are 0.33 past the lens
LENS_M = (1.0, 1.6)  # the lens before the side it looks at: the floor beside both corners in the picture (0.82 to each side at 1 m)
SPOT_M = 1.3  # and before the point touched
SAME_M, SAME_RAD = 0.15, math.radians(10)  # as good as the same stand
FAR_M = 2.2  # an end this far from the lens is still seen
NAMES = ("front", "right", "back", "left")  # by the way one looks at it: along the yaw, to its left, against it, to its right
AWAY_COST, TURN_COST = 1.0, 0.5  # m of way one more side seen is worth; m a radian of turning costs


def _turned(x, y, w):
    c, s = math.cos(w), math.sin(w)
    return x * c - y * s, x * s + y * c


def _corners(x, y, w, front, rear, half):
    return [(x + u, y + v) for u, v in (_turned(a, b, w) for a in (-rear, front) for b in (-half, half))]


def apart(box, truck, body) -> float:
    """m between a box (x, y, rad, depth, width) and the truck's outline ``body`` (front, rear, half width) at ``truck``, below 0 where they
    meet: along the best of their sides, so rather too small than too large."""
    p, q = _corners(*box[:3], box[3] / 2, box[3] / 2, box[4] / 2), _corners(*truck, *body)
    best = -math.inf
    for w in (box[2], box[2] + math.pi / 2, truck[2], truck[2] + math.pi / 2):
        a, b = ([x * math.cos(w) + y * math.sin(w) for x, y in r] for r in (p, q))
        best = max(best, min(b) - max(a), min(a) - max(b))
    return best


def first_box(at, truck, body):
    """What is kept off before anything is seen: square to the truck, smaller where the truck itself stands so near."""
    side = FIRST_M
    while side > 0.2 and apart((*at, truck[2], side, side), truck, body) < BODY_M:
        side -= 0.05
    return (float(at[0]), float(at[1]), float(truck[2]), side, side)


def kept_off(parts, truck, body):
    """The boxes of ``parts`` (platform_map.Part), each longer past a side nobody has seen."""
    got = []
    for p in parts:
        def longer(more, p=p):
            f, b, r, le = (more.get(k, 0.0) for k in ("front", "back", "right", "left"))
            dx, dy = _turned((b - f) / 2, (le - r) / 2, p.yaw)
            return p.x + dx, p.y + dy, p.yaw, p.depth + f + b, p.width + r + le

        there = min(BODY_M, apart((p.x, p.y, p.yaw, p.depth, p.width), truck, body)) - 1e-9  # the truck as near to what was seen is no reason

        def shorter(more, there=there):  # where the truck itself stands there is none
            while any(more.values()) and apart(longer(more), truck, body) < there:
                more = {k: max(0.0, v - 0.05) for k, v in more.items()}
            return more
        got.append(longer(shorter({k: v for q in p.unseen for k, v in shorter({q: UNSEEN_M}).items()})))
    return got


def _round(parts):
    """The rectangle round them all along the first one's yaw, and which of its sides are not seen."""
    w = parts[0].yaw
    u, v = [], []
    for p in parts:
        for x, y in _corners(p.x, p.y, p.yaw, p.depth / 2, p.depth / 2, p.width / 2):
            a, b = _turned(x, y, -w)
            u.append(a), v.append(b)
    x, y = _turned((min(u) + max(u)) / 2, (min(v) + max(v)) / 2, w)
    return (x, y, w, max(u) - min(u), max(v) - min(v)), {k for p in parts for k in p.unseen}


def _stand(x, y, heading, back_m, lens_m):
    return x - (back_m + lens_m) * math.cos(heading), y - (back_m + lens_m) * math.sin(heading), math.remainder(heading, 2 * math.pi)


def _done(kind, heading, tried):
    return any(k == kind and abs(math.remainder(heading - w, 2 * math.pi)) < math.radians(20.0 if kind == "spot" else 44.0) for k, w in tried)


def stands(parts, at, truck, lens_m, tried=(), first=None, looked=()):
    """[(key, the truck's pose)] still worth going to, the best first; [] when all is seen or nothing is left to try. ``lens_m``: the
    lens before the rear axle; ``tried``: keys, (kind, the way it looks); ``first``: the way the point is looked at first; ``looked``: the
    poses it was looked from: one more look from there shows nothing new."""
    if not parts:
        to = math.atan2(at[1] - truck[1], at[0] - truck[0]) if first is None else first
        ways = [to + k * math.pi / 4 for k in (0, 1, -1, 2, -2, 3, -3, 4)]
        return [(("spot", w), _stand(at[0], at[1], w, SPOT_M, lens_m)) for w in ways if not _done("spot", w, tried)]
    (x, y, w, depth, width), unseen = _round(parts)
    got = []
    for k in range(4):
        along, across = (width, depth) if k % 2 else (depth, width)
        lens = min(max(UNSEEN_LENS_M if NAMES[k] in unseen else LENS_M[0], (across / 2 + 0.12) / 0.8), LENS_M[1])
        sees = {NAMES[k], NAMES[(k + 1) % 4], NAMES[(k + 3) % 4]}
        if lens + along < FAR_M:
            sees.add(NAMES[(k + 2) % 4])
        n, key = len(sees & unseen), ("side", math.remainder(w + k * math.pi / 2, 2 * math.pi))
        if n and not _done(*key, tried):
            to = _stand(x, y, w + k * math.pi / 2, along / 2 + lens, lens_m)
            if any(math.dist(to[:2], q[:2]) < SAME_M and abs(math.remainder(to[2] - q[2], 2 * math.pi)) < SAME_RAD for q in looked):
                continue
            got.append((math.dist(to[:2], truck[:2]) + TURN_COST * abs(math.remainder(to[2] - truck[2], 2 * math.pi)) - AWAY_COST * n, key, to))
    return [(key, to) for _, key, to in sorted(got)]


__all__ = ["apart", "first_box", "kept_off", "stands"]
