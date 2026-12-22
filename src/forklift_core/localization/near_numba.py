"""Nearest reference points for ``scan_match`` over one fixed reference, compiled (truck day 2026-12-22).

The Jetson has numba and no scipy: there every solve compared each scan point with each of the drive map's ~3,300 wall
points, and one standing look took over 30 s. The reference is binned once in squares of ``reach`` a side; a query reads
the 3 x 3 squares round it, so what lies within ``reach`` is found exactly and anything farther reads as inf -- the
matcher takes no pair past its ``max_correspondence_m`` anyway.
"""

from __future__ import annotations

import numpy as np
from numba import njit


@njit(cache=True, fastmath=False)
def _query(q, ref, order, start, nx, ny, x0, y0, reach, dist, index):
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
                            if d < best:
                                best, at = d, r
        d = np.sqrt(best)
        dist[k] = d if d <= reach else np.inf
        index[k] = at


@njit(cache=True, fastmath=False)
def _knn(ref, k, out):
    """The ``k`` nearest reference points of each reference point (itself among them), nearest first."""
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


def nearest(reference, reach: float):
    """``query(points) -> (distances, indices)`` as ``cKDTree.query``; a point with nothing within ``reach`` is inf."""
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
        _query(q, ref, order, start, nx, ny, x0, y0, reach, dist, index)
        return dist, index

    return query


def normals(reference, k: int = 6) -> np.ndarray:
    """``scan_match._normals`` with the neighbours found by the compiled search."""
    ref = np.ascontiguousarray(reference, dtype=np.float64)
    ids = np.zeros((len(ref), k), dtype=np.int64)
    _knn(ref, k, ids)
    q = ref[ids] - ref[ids].mean(1, keepdims=True)
    return np.linalg.eigh(q.transpose(0, 2, 1) @ q)[1][:, :, 0]
