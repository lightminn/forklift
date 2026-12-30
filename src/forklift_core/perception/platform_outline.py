"""Where a low platform's front edge and sides are, from the depth picture: a board of 3 cm the LiDAR passes over.

Two layers level with each other, the floor and the platform's top. The rectangle is the one by which the most points are on the
right layer, inside or out, so that no single edge pixel decides: from the truck's own pictures of 2026-12-29 (the front 0.8 to 1.0 m
before the lens) the same stand reads within 3 mm and 0.2 deg, six stands put it within 3 cm and 1.2 deg on the map, most of that the
truck's own place there. A pallet on the forks, or one standing on the platform, is over both layers and is left out.
No scipy: the truck's computer has none."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

CELL_M = 0.02
FAR_M, HALF_Y_M = 2.3, 1.0  # ahead of the lens, to each side
USED_M = 0.6  # of the platform from its front edge on: farther a pixel row is centimetres, and a board of two parts has a step there
NEAR_M, NEAR_LEAST = 0.35, 0.15  # round a point touched on the map by hand, and the share of what is seen there one level surface has
LEAST_M, MOST_M = 0.014, 0.25  # the platform's top over the floor
LAYER_M = 0.006
LEVEL_DEG = 5.0  # the mount's own tilt, and the truck's
EDGE_SEEN = 100  # points of the floor right before an edge (6 cm) that make it one: else it is where the picture ends
EDGE_SHARE, EDGE_LEAST = 0.25, 20  # farther off, where a strip holds fewer: this share of what the same strip inside the edge holds, no fewer
BLUR_M = 1.3  # from the lens to the front edge: farther, the edges blur with the distance, and so much more misfit says the same
SMALLEST_M2 = 0.05
STEP_M = 0.10  # one half of the far end so much farther than the other
NARROW_M = 0.10  # no search goes narrower: by HIDDEN alone a side past the other one is the better the farther it goes, without end
HIDDEN = 0.1  # per metre of width: an eighth of what the points on a strip of it count


@dataclass(frozen=True)
class Outline:
    front: tuple  # the front edge's middle, m, in the frame of the points (x ahead, y left)
    yaw: float  # the way into the platform, rad
    width_m: float
    surface_m: float
    edges: tuple  # seen, of ("front", "left", "right"): the floor lies before it
    misfit: float  # of the points about the edges, the share on the wrong layer; past BLUR_M as it would be there
    parts: tuple = ()  # rectangles it is made of, one or two: (middle x, middle y, yaw, depth, width); none where its far end is not seen


def _plane(p, up, seed=0):
    """(normal, distance along it, share) the most points lie level by."""
    rng = np.random.default_rng(seed)
    q = p[rng.integers(0, len(p), 6000)] if len(p) > 6000 else p
    t = q[rng.integers(0, len(q), (300, 3))]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    size = np.linalg.norm(n, axis=1)
    n, t = n[size > 1e-6] / size[size > 1e-6, None], t[size > 1e-6]
    n = n * np.where(n @ up > 0, 1.0, -1.0)[:, None]
    level = n @ up > math.cos(math.radians(LEVEL_DEG))
    n, t = n[level], t[level]
    if not len(n):
        return None
    d = (n * t[:, 0]).sum(1)
    i = int((np.abs(q @ n.T - d) < LAYER_M).sum(0).argmax())
    a, b = n[i], float(d[i])
    for _ in range(4):
        near = q[np.abs(q @ a - b) < LAYER_M]
        if len(near) < 3:
            return None
        mid = near.mean(0)
        a = np.linalg.svd(near - mid, full_matrices=False)[2][2]
        a = a if a @ up > 0 else -a
        b = float(a @ mid)
    return a, b, float((np.abs(q @ a - b) < LAYER_M).mean())


def _together(m):
    """The largest patch of ``m`` whose cells touch."""
    best, left = np.zeros_like(m), m.copy()
    while left.any():
        f = np.zeros_like(m)
        f[np.unravel_index(int(np.argmax(left)), m.shape)] = True
        while True:
            g = f.copy()
            g[1:] |= f[:-1]
            g[:-1] |= f[1:]
            g[:, 1:] |= f[:, :-1]
            g[:, :-1] |= f[:, 1:]
            g &= m
            if (g == f).all():
                break
            f = g
        left &= ~f
        best = f if f.sum() > best.sum() else best
    return best


def _ends(along, across, on, front, right, left, hides):
    """How deep it is, from the front edge, for each strip across: where its top ends, the first floor behind it no farther off than
    the platform ``hides`` of it (a share of the way there); nan: not seen, a pallet stands on it."""
    n = max(3, round((left - right) / 0.04))
    i, k = np.floor((across - right) / (left - right) * n).astype(int), ((along - front) / 0.02).astype(int)
    ok = (i >= 0) & (i < n) & (along > front) & (k < 120)
    size = n * 120
    count, high = (np.bincount(i[ok] * 120 + k[ok], w, size).reshape(n, 120) for w in (None, on[ok]))
    deep = np.full(n, np.nan)
    for j in range(n):
        rows = np.flatnonzero(count[j] >= 3)
        floor = high[j][rows] < 0.5 * count[j][rows]
        for m in range(1, len(rows) - 2):
            if floor[m:m + 3].all():
                if floor[:m].all():
                    break  # none of its top here: a box against its front stands out, the floor beside that is not its far end
                end, floor_at = (rows[m - 1] + 1) * 0.02, rows[m] * 0.02
                deep[j] = end if floor_at - end < (front + end) * hides + 0.06 else np.nan
                break
    return deep


def _split(deep):
    """[(first strip, last + 1, from, to)] of one or two rectangles: a board with a step at its far end is two."""
    at, seen = np.arange(len(deep)), np.isfinite(deep)
    known = np.interp(at, at[seen], deep[seen])
    whole = float(np.abs(known - np.median(known)).sum())
    n, best = len(known), (whole, None)
    for c in range(2, n - 1):
        got = float(sum(np.abs(q - np.median(q)).sum() for q in (known[:c], known[c:])))
        best = min(best, (got, c), key=lambda q: q[0])
    if best[1] is None or abs((a := float(np.median(known[:best[1]]))) - (b := float(np.median(known[best[1]:])))) < STEP_M:
        return [(0, n, 0.0, float(np.median(known)))]
    return [(0, n, 0.0, min(a, b)), (0, best[1], b, a) if a > b else (best[1], n, a, b)]


def _level(points, lens, surface_m, near=None):
    """(x, y from the lens, the share of the way from the floor to the top, the top's height, the lens') of the points on the floor
    and on the platform; the top None where no platform is among them, and None where there is no floor either."""
    up = np.array([0.0, 0.0, 1.0])
    p = np.asarray(points, float) - lens
    p = p[(p[:, 0] > 0.0) & (p[:, 0] < FAR_M) & (np.abs(p[:, 1]) < HALF_Y_M) & (p[:, 2] < 0.0)]
    if len(p) < 2000 or (got := _plane(p, up)) is None:
        return None
    a, b, _ = got
    low = p @ a - b < -2 * LAYER_M
    if low.mean() > 0.05 and (under := _plane(p[low], a)) is not None and under[2] > 0.4:
        a, b, _ = under  # it was the platform that filled the picture
    h = p @ a - b
    here = np.ones(len(p), bool) if near is None else np.hypot(p[:, 0] + lens[0] - near[0], p[:, 1] + lens[1] - near[1]) < NEAR_M
    n, e = np.histogram(h[here], np.arange(LEAST_M, MOST_M, 0.002))
    layer = np.convolve(n, np.ones(3), "same")
    if near is not None:  # the lowest there: a pallet standing on it is higher
        level = np.flatnonzero(layer >= max(1.0, NEAR_LEAST * here.sum()))
        layer = np.where(np.abs(np.arange(len(layer)) - level[0] - 2) <= 2, layer, 0.0) if len(level) else 0.0 * layer
    if surface_m is not None:
        layer = np.where(np.abs(e[:-1] + 0.001 - surface_m) < max(0.012, 0.3 * surface_m), layer, 0.0)
    i = int(layer.argmax())
    top = float(np.median(h[np.abs(h - e[i] - 0.001) < 0.005])) if layer[i] >= 300 else None
    fwd = np.array([1.0, 0.0, 0.0]) - a[0] * a
    fwd /= np.linalg.norm(fwd)
    keep = (h > -0.02) & (h < top + 0.015) if top is not None else np.abs(h) < 2 * LAYER_M
    on = np.clip(h[keep] / top, 0.0, 1.0) if top is not None else np.zeros(int(keep.sum()))
    return p[keep] @ fwd, p[keep] @ np.cross(a, fwd), on, top, -b


def cells(points, lens, *, surface_m: float | None = None, near=None):
    """((n, 3) of the CELL_M cells seen from here: x, y of each in the points' frame and the share of its points that lie on the
    platform's top, the top's height or None, how high the lens is): what platform_map.py puts together from several places. ``near``
    (x, y): a height not known yet is that of what lies there, however little of its edges is in the picture."""
    lens = np.asarray(lens, float)
    if (got := _level(points, lens, surface_m, near)) is None:
        return np.zeros((0, 3)), None, None
    x, y, on, top, lens_high = got
    ix, iy = np.floor(x / CELL_M).astype(int), np.floor((y + HALF_Y_M) / CELL_M).astype(int)
    wide = round(2 * HALF_Y_M / CELL_M) + 1
    count, high = (np.bincount(ix * wide + iy, w) for w in (None, on))
    at = np.flatnonzero(count >= 2)
    return np.column_stack(((at // wide + 0.5) * CELL_M + lens[0], (at % wide + 0.5) * CELL_M - HALF_Y_M + lens[1], high[at] / count[at])), top, float(lens_high)


def outline(points, lens, *, surface_m: float | None = None) -> Outline | None:
    """``points`` (n, 3) in the truck's frame (x ahead, z up, any origin), ``lens`` in it; ``surface_m``: as drawn, where it is.
    None: no platform with the floor round it is seen."""
    lens = np.asarray(lens, float)
    if (got := _level(points, lens, surface_m)) is None or got[3] is None:
        return None
    x, y, on, top, lens_high = got
    x0 = x.min()
    ix, iy = ((x - x0) / CELL_M).astype(int), ((y + HALF_Y_M + 0.1) / CELL_M).astype(int)
    shape = ix.max() + 1, iy.max() + 1
    count, high = (np.bincount(ix * shape[1] + iy, w, shape[0] * shape[1]).reshape(shape) for w in (None, on))
    m = high > 0.5 * count
    m[1:-1] |= (count[1:-1] == 0) & m[:-2] & m[2:]  # between two pixel rows, far off
    m = _together(m)
    columns = np.flatnonzero(m.sum(0) >= 5)
    if m.sum() * CELL_M**2 < SMALLEST_M2 or len(columns) < 8:
        return None
    first = np.argmax(m[:, columns], axis=0) * CELL_M
    i, j = np.triu_indices(len(columns), 5)
    yaw = -math.atan(float(np.median((first[j] - first[i]) / ((columns[j] - columns[i]) * CELL_M))))
    gx, gy = np.nonzero(m)
    gx, gy = (gx + 0.5) * CELL_M + x0, (gy + 0.5) * CELL_M - HALF_Y_M - 0.1

    def turned(w, x, y):
        c, s = math.cos(w), math.sin(w)
        return x * c + y * s, y * c - x * s

    def wrong(v):
        if v[3] - v[2] < NARROW_M:
            return math.inf
        along, across = turned(v[0], x, y)
        about = (along > v[1] - 0.25) & (along < v[1] + USED_M) & (across > v[2] - 0.2) & (across < v[3] + 0.2)
        inside = (along > v[1]) & (across > v[2]) & (across < v[3])
        # the platform hides the floor right beside it: where nothing is seen the side is where its top ends
        return float(np.abs(on - inside)[about].sum() / max(1, about.sum())) + HIDDEN * (v[3] - v[2])

    along, across = turned(yaw, gx, gy)
    front = float(np.percentile(along, 1)) - CELL_M / 2
    v = np.array([yaw, front, *np.percentile(across[along < front + USED_M], [1, 99])])
    least, step = wrong(v), np.array([math.radians(1.0), 0.01, 0.01, 0.01])
    while step[1] > 4e-4:
        better = False
        for k in range(4):
            for sign in (1.0, -1.0):
                new = v.copy()
                new[k] += sign * step[k]
                if k == 0:  # about the front's middle
                    mid = (v[2] + v[3]) / 2
                    f, s = turned(new[0], *turned(-v[0], v[1], mid))
                    new[1:] = f, v[2] + s - mid, v[3] + s - mid
                if (c := wrong(new)) < least - 1e-9:
                    v, least, better = new, c, True
        if not better:
            step /= 2
    if not math.isfinite(least):
        return None
    yaw, front, right, left = (float(q) for q in v)
    along, across = turned(yaw, x, y)
    floor, beside, before = on < 0.3, (along > front) & (along < front + USED_M), (across > right) & (across < left)
    strips = {"front": (before, front - along), "left": (beside, across - left), "right": (beside, right - across)}  # how far out of each edge
    seen = {}
    for k, (there, out) in strips.items():
        inside = int((there & (out < 0) & (out > -0.06)).sum())
        seen[k] = int((there & floor & (out > 0) & (out < 0.06)).sum()) >= min(EDGE_SEEN, max(EDGE_LEAST, EDGE_SHARE * inside))
    at = lambda ahead, aside: tuple(float(q + o) for q, o in zip(turned(-yaw, ahead, aside), lens, strict=False))  # noqa: E731
    deep, parts = _ends(along, across, on, front, right, left, top / lens_high), []
    if np.isfinite(deep).sum() * 3 > len(deep):
        strip = (left - right) / len(deep)
        parts = [(*at(front + (m0 + m1) / 2, right + (c0 + c1) / 2 * strip), yaw, m1 - m0, (c1 - c0) * strip) for c0, c1, m0, m1 in _split(deep)]
    return Outline(at(front, (left + right) / 2), yaw, left - right, top,
                   tuple(k for k, w in seen.items() if w), float((least - HIDDEN * (left - right)) / max(1.0, front / BLUR_M)), tuple(parts))


__all__ = ["Outline", "cells", "outline"]
