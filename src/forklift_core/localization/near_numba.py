"""Nearest reference points for ``scan_match`` over one fixed reference, compiled (truck day 2026-12-22).

The Jetson has numba and no scipy: there every solve compared each scan point with each of the drive map's ~3,300 wall
points, and one standing look took over 30 s. The reference is binned once in squares of ``reach`` a side; a query reads
the 3 x 3 squares round it, so what lies within ``reach`` is found exactly and anything farther reads as inf -- the
matcher takes no pair past its ``max_correspondence_m`` anyway. ``far=True`` finds those too, by reading every
reference point for them alone (the insert-depth check asks which point each one belongs to, however far). Of points
equally near the first in the reference is taken, as ``scan_match._nearest`` does (scipy's tree takes either).
"""

from __future__ import annotations

import numpy as np
from numba import njit
from numba.core.dispatcher import Dispatcher


@njit(cache=True, fastmath=False)
def _query(q, ref, order, start, nx, ny, x0, y0, reach, far, dist, index):
    for k in range(q.shape[0]):
        x, y = q[k, 0], q[k, 1]
        best, at = np.inf, 0
        if np.isfinite(x) and np.isfinite(y):
            fx, fy = np.floor((x - x0) / reach), np.floor((y - y0) / reach)
            if -1 <= fx <= nx and -1 <= fy <= ny:
                cx, cy = int(fx), int(fy)
                for i in range(max(0, cx - 1), min(nx, cx + 2)):
                    for j in range(max(0, cy - 1), min(ny, cy + 2)):
                        c = i * ny + j
                        for p in range(start[c], start[c + 1]):
                            r = order[p]
                            d = (x - ref[r, 0]) ** 2 + (y - ref[r, 1]) ** 2
                            if d < best or (d == best and r < at):
                                best, at = d, r
        d = np.sqrt(best)
        if not d <= reach and far and np.isfinite(x) and np.isfinite(y):
            for r in range(ref.shape[0]):
                e = (x - ref[r, 0]) ** 2 + (y - ref[r, 1]) ** 2
                if e < best or (e == best and r < at):
                    best, at = e, r
            d = np.sqrt(best)
        dist[k] = d if d <= reach or far else np.inf
        index[k] = at


@njit(cache=True, fastmath=False)
def _knn(ref, k, out, dist):
    """The ``k`` nearest reference points of each reference point (itself among them), nearest first, and their squared
    distances."""
    for a in range(ref.shape[0]):
        best = np.full(k, np.inf)
        for b in range(ref.shape[0]):
            d = (ref[a, 0] - ref[b, 0]) ** 2 + (ref[a, 1] - ref[b, 1]) ** 2
            if d < best[k - 1]:
                i = k - 1
                while i > 0 and best[i - 1] > d:
                    best[i], out[a, i] = best[i - 1], out[a, i - 1]
                    i -= 1
                best[i], out[a, i] = d, b
        dist[a] = best


def compiled() -> bool:
    """The kernels are compiled ones: with numba's JIT off (NUMBA_DISABLE_JIT) ``njit`` gives the plain Python loops
    back, slower than the brute force."""
    return isinstance(_query, Dispatcher) and isinstance(_knn, Dispatcher)


def nearest(reference, reach: float, *, far: bool = False):
    """``query(points) -> (distances, indices)`` as ``cKDTree.query``; a point with nothing within ``reach`` is inf,
    or with ``far`` its nearest however far."""
    ref = np.ascontiguousarray(reference, dtype=np.float64)
    reach = float(reach)
    x0, y0 = ref.min(0)
    cell = np.floor((ref - (x0, y0)) / reach).astype(np.int64)
    nx, ny = (int(v) + 1 for v in cell.max(0))
    flat = cell[:, 0] * ny + cell[:, 1]
    order = np.argsort(flat, kind="stable").astype(np.int64)
    start = np.concatenate(([0], np.cumsum(np.bincount(flat, minlength=nx * ny)))).astype(np.int64)

    def query(points):
        q = np.ascontiguousarray(points, dtype=np.float64)
        dist, index = np.empty(len(q)), np.empty(len(q), dtype=np.int64)
        _query(q, ref, order, start, nx, ny, x0, y0, reach, far, dist, index)
        return dist, index

    return query


def neighbours(reference, k: int):
    """``(distances, indices)`` of each reference point's ``k`` nearest, as ``cKDTree.query(reference, k=k)``."""
    ref = np.ascontiguousarray(reference, dtype=np.float64)
    ids, dist = np.zeros((len(ref), k), dtype=np.int64), np.empty((len(ref), k))
    _knn(ref, k, ids, dist)
    return np.sqrt(dist), ids


def normals(reference, k: int = 6) -> np.ndarray:
    """``scan_match._normals`` with the neighbours found by the compiled search."""
    ref = np.ascontiguousarray(reference, dtype=np.float64)
    ids = neighbours(ref, k)[1]
    q = ref[ids] - ref[ids].mean(1, keepdims=True)
    return np.linalg.eigh(q.transpose(0, 2, 1) @ q)[1][:, :, 0]


def warm_up() -> None:
    """Compile (or load from the on-disk cache) both kernels now, on a few points: a caller with a truck standing does
    it before the first look."""
    pts = np.arange(16.0).reshape(8, 2)
    normals(pts)
    nearest(pts, 1.0)(pts)
