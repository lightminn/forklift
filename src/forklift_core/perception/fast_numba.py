"""The steps most of a pallet's read went to, compiled; the same reads as by numpy
(docs/plans/2026-12-30-pallet-read-time.md). Imported by ``fast.warm_up`` alone.

``off``: ``whole_pallet``'s drawing of the pallet along the rays, bit for bit. ``counts``: the points on each line drawn by
``instance_fit.fit_faces``, with those too near the edge to say (``ransac_gpu``'s band), whose lines numpy counts again."""
from __future__ import annotations

import numpy as np
from numba import njit
from numba.core.dispatcher import Dispatcher


EDGE_M = 1e-9  # two ways of one product of metres differ by 1e-15


@njit(cache=True, fastmath=False, error_model="numpy")
def off(d, up, floor, z, lo, hi, ox, oy, oz, c, s, cap, out):
    """Into ``out``: how far (m, ``cap`` at most) each ray's depth ``z`` is off the first of the boxes ``lo`` / ``hi`` it meets, else
    off ``floor``. The first box holds all the others and is not drawn: a ray past it is past them all."""
    for i in range(d.shape[0]):
        ix, iy, iz, t = 1.0 / (c * d[i, 0] + s * d[i, 1]), 1.0 / (-s * d[i, 0] + c * d[i, 1]), up[i], floor[i]
        for b in range(lo.shape[0]):
            p, q = (lo[b, 0] - ox) * ix, (hi[b, 0] - ox) * ix
            enter, leave = (p, q) if p < q else (q, p)
            p, q = (lo[b, 1] - oy) * iy, (hi[b, 1] - oy) * iy
            if p > q:
                p, q = q, p
            enter, leave = max(enter, p), min(leave, q)
            p, q = (lo[b, 2] - oz) * iz, (hi[b, 2] - oz) * iz
            if p > q:
                p, q = q, p
            enter, leave = max(enter, p), min(leave, q)
            if b == 0:
                if enter > leave:
                    break
            elif enter <= leave and 0.0 < enter < t:
                t = enter
        out[i] = min(abs(z[i] - t), cap)


@njit(cache=True, fastmath=False)
def counts(pts, cen, nor, valid, tol, band_k, band_abs, inside, band):
    """Of each valid line (point ``cen``, unit normal ``nor``): the points nearer than ``tol``, and those whose side of it another order
    of rounding could change."""
    for k in range(cen.shape[0]):
        if not valid[k]:
            continue
        cx, cy, nx, ny, a, b = cen[k, 0], cen[k, 1], nor[k, 0], nor[k, 1], 0, 0
        for i in range(pts.shape[0]):
            px, py = (pts[i, 0] - cx) * nx, (pts[i, 1] - cy) * ny
            r = abs(px + py)
            a += r < tol
            b += not abs(r - tol) > band_k * (abs(px) + abs(py)) + band_abs
        inside[k], band[k] = a, b


@njit(cache=True, fastmath=False)
def cells(pts, size):
    """The points sorted by square cells of ``size`` m: (them, the middle of each cell with any, where each one's points begin), none where a
    point is not finite, or they are spread too wide for it or so far off that a cell's middle is rounded by more than ``EDGE_M`` allows."""
    n, out, mid, begin = pts.shape[0], np.empty_like(pts), np.empty((0, 2)), np.zeros(1, np.int64)
    x0, y0, x1, y1 = np.inf, np.inf, -np.inf, -np.inf
    for i in range(n):
        x, y = pts[i, 0], pts[i, 1]
        if not (np.isfinite(x) and np.isfinite(y)):
            return out, mid, begin
        x0, y0, x1, y1 = min(x0, x), min(y0, y), max(x1, x), max(y1, y)
    if max(-x0, -y0, x1, y1) > 1e4 or (x1 - x0) / size > 1e6 or (y1 - y0) / size > 1e6 or (x1 - x0) / size * ((y1 - y0) / size) >= 4e6:
        return out, mid, begin
    across = int((y1 - y0) / size) + 1
    of, have = np.empty(n, np.int64), np.zeros((int((x1 - x0) / size) + 1) * across + 1, np.int64)
    for i in range(n):
        of[i] = int((pts[i, 0] - x0) / size) * across + int((pts[i, 1] - y0) / size)
        have[of[i]] += 1
    m = 0
    for c in range(have.shape[0]):
        m += have[c] > 0
    mid, begin, at, m = np.empty((m, 2)), np.empty(m + 1, np.int64), 0, 0
    for c in range(have.shape[0]):
        if have[c]:
            mid[m, 0], mid[m, 1], begin[m] = x0 + (c // across + 0.5) * size, y0 + (c % across + 0.5) * size, at
            at, have[c], m = at + have[c], at, m + 1
    begin[m] = n
    for i in range(n):
        out[have[of[i]]] = pts[i]
        have[of[i]] += 1
    return out, mid, begin


@njit(cache=True, fastmath=False)
def counts_by_cells(pts, mid, begin, size, cen, nor, valid, tol, band_k, band_abs, inside, band):
    """``counts`` of ``cells``' points: a cell wholly on one side of the line's band is counted as one, its points far more than the rounding
    from the edge; the others point by point."""
    for k in range(cen.shape[0]):
        if not valid[k]:
            continue
        cx, cy, nx, ny, a, b = cen[k, 0], cen[k, 1], nor[k, 0], nor[k, 1], 0, 0
        half = (abs(nx) + abs(ny)) * size / 2 + EDGE_M
        for c in range(mid.shape[0]):
            r = abs((mid[c, 0] - cx) * nx + (mid[c, 1] - cy) * ny)
            if r > tol + half:
                continue
            if r < tol - half:
                a += begin[c + 1] - begin[c]
                continue
            for i in range(begin[c], begin[c + 1]):
                px, py = (pts[i, 0] - cx) * nx, (pts[i, 1] - cy) * ny
                r = abs(px + py)
                a += r < tol
                b += not abs(r - tol) > band_k * (abs(px) + abs(py)) + band_abs
        inside[k], band[k] = a, b


@njit(cache=True, fastmath=False)
def components(keep, depth, c, k):
    """``geometric_proposals._components``: each kept pixel's component by its first pixel's index, -1 elsewhere."""
    h, w = keep.shape
    parent = np.full(h * w, -1, np.int64)
    for v in range(h):
        for u in range(w):
            if not keep[v, u]:
                continue
            at, z = v * w + u, depth[v, u]
            parent[at] = at
            reach = c + k * z
            for dv, du in ((0, -1), (-1, 0), (-1, -1), (-1, 1)):
                q, p = v + dv, u + du
                if q < 0 or p < 0 or p >= w or not keep[q, p] or not abs(depth[q, p] - z) <= min(c + k * depth[q, p], reach):
                    continue
                a, b = at, q * w + p
                while parent[a] != a:
                    parent[a] = parent[parent[a]]
                    a = parent[a]
                while parent[b] != b:
                    parent[b] = parent[parent[b]]
                    b = parent[b]
                if a < b:
                    parent[b] = a
                else:
                    parent[a] = b
    for at in range(h * w):  # a pixel's parent comes before it: one pass
        if parent[at] >= 0:
            parent[at] = parent[parent[at]]
    return parent.reshape(h, w)


@njit(cache=True, fastmath=False)
def zone(depth, fx, fy, cx, cy, rot, t, x0, x1, half_y, z0, z1):
    """(the measured points, camera's axes, in the picture's order, from ``x0`` to ``x1`` ahead of the lens, within ``half_y`` beside
    it and between ``z0`` and ``z1`` high in base_link; whether every one of the picture is clear of those edges by more than numpy's
    product and this one's may differ)."""
    out, n, clear = np.empty((depth.size, 3)), 0, True
    for v in range(depth.shape[0]):
        for u in range(depth.shape[1]):
            z = depth[v, u]
            if not (z > 0 and z < np.inf):
                continue
            a, b = (u - cx) / fx * z, (v - cy) / fy * z
            h = rot[2, 0] * a + rot[2, 1] * b + rot[2, 2] * z + t[2]
            if h < z0 - EDGE_M or h > z1 + EDGE_M:
                continue
            x = rot[0, 0] * a + rot[0, 1] * b + rot[0, 2] * z + t[0]
            y = rot[1, 0] * a + rot[1, 1] * b + rot[1, 2] * z + t[1]
            ahead = x - t[0]
            inside = min(h - z0, z1 - h, ahead - x0, x1 - ahead, half_y - abs(y - t[1]))
            if abs(inside) <= EDGE_M:
                clear = False
            if inside > 0:
                out[n] = a, b, z
                n += 1
    return out[:n].copy(), clear


@njit(cache=True, fastmath=False, error_model="numpy")
def slab(d, o, half):
    """``bundled_recognition._slab`` in the box's own axes: (where each ray first enters it, inf past it; whether by its -x face)."""
    n = d.shape[0]
    at, front = np.empty(n), np.empty(n, np.bool_)
    lo = np.empty(3)
    for i in range(n):
        leave = np.inf
        for j in range(3):
            if abs(d[i, j]) < 1e-12:
                inside = abs(o[j]) <= half[j]
                p, q = (-np.inf, np.inf) if inside else (np.inf, -np.inf)
            else:
                p, q = (-half[j] - o[j]) / d[i, j], (half[j] - o[j]) / d[i, j]
                if p > q:
                    p, q = q, p
            lo[j], leave = p, min(leave, q)
        enter = max(lo[0], lo[1], lo[2])
        at[i] = enter if enter <= leave and enter > 0 else np.inf
        front[i] = lo[0] >= lo[1] and lo[0] >= lo[2] and d[i, 0] > 0
    return at, front


def compiled() -> bool:
    """False with numba's JIT off (NUMBA_DISABLE_JIT): the plain loop is slower than numpy."""
    return all(isinstance(f, Dispatcher) for f in (off, counts, cells, counts_by_cells, components, zone, slab))


def warm_up() -> None:
    """Compiled, or loaded from the cache on the disk, now."""
    one, box = np.ones((1, 3)), np.zeros((2, 3))
    off(one, np.ones(1), np.ones(1), np.ones(1), box, box + 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, np.empty(1))
    n = np.zeros(1, np.int64)
    counts(np.ones((1, 2)), np.ones((1, 2)), np.ones((1, 2)), np.ones(1, bool), 1.0, 1.0, 1.0, n, n.copy())
    p, mid, begin = cells(np.ones((1, 2)), 1.0)
    counts_by_cells(p, mid, begin, 1.0, np.ones((1, 2)), np.ones((1, 2)), np.ones(1, bool), 1.0, 1.0, 1.0, n, n.copy())
    components(np.ones((2, 2), bool), np.ones((2, 2)), 0.1, 0.1)
    zone(np.ones((2, 2)), 1.0, 1.0, 0.0, 0.0, np.eye(3), np.zeros(3), 0.0, 1.0, 1.0, 0.0, 1.0)
    slab(np.ones((1, 3)), np.zeros(3), np.ones(3))
