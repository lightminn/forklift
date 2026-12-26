"""The grid near the truck with what the LiDAR sees marked where its points are, not grown by the layer's error bounds.

Beside a wall the layer draws the wall 20 cm out (cells of 5 cm, the pose and range bounds of its table), which closes a
way between two walls that leaves the truck 7 cm on a side. Over 268 wall faces of the real truck's scans (2026-12-22)
the points stand at most 1.8 cm out of the wall, the cells of 2.5 cm that hold them at most 4.9 cm
(docs/plans/2026-12-27-scaled-aisle-trailer.md). For a narrow goal alone (``live.goto_session.Goal.narrow``)."""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, GridSnapshot

FINER = 2  # cells of the layer's per side: 5 cm -> 2.5 cm
AROUND_M = 4.0  # of the truck: past the longest way the permit walks and the loaded front
GROWN_M = 0.30  # how far out of a point the layer's marks reach (0.26 m at the most on the real scans)
KEEP_S = 1.0  # the scans whose points are marked: ten turns, so a beam that drops out for a few is still there


def point_marks(snap: GridSnapshot, points_xy, pose) -> GridSnapshot:
    """``snap`` round ``pose`` in finer cells: an OCCUPIED cell within ``GROWN_M`` of a point gives way to the cells the
    points themselves are in; one with no point near it (remembered, or the survey map's) stays as it is."""
    res = snap.resolution_m
    n = int(round(AROUND_M / res))
    at = [int(np.floor((p - o) / res)) for p, o in zip(pose[:2], (snap.origin_x_m, snap.origin_y_m), strict=True)]
    lo = [max(0, a - n) for a in at]
    cut = tuple(slice(a, max(a, min(size, c + n + 1))) for a, c, size in zip(lo, at, snap.state.shape, strict=True))
    state, stamp = snap.state[cut].copy(), snap.free_stamp[cut].copy()
    origin = np.array([snap.origin_x_m + lo[0] * res, snap.origin_y_m + lo[1] * res])
    pts = np.asarray(points_xy, dtype=float).reshape(-1, 2) - origin
    shape = np.array(state.shape)
    reach = int(np.ceil(GROWN_M / res))
    cells = np.unique(np.floor(pts / res).astype(np.int64), axis=0)
    cells = cells[((cells >= -reach) & (cells < shape + reach)).all(axis=1)]
    near = np.zeros(shape + 4 * reach, dtype=bool)  # padded: a point just outside reaches in
    d = np.arange(-reach, reach + 1)
    di, dj = (v.ravel() for v in np.meshgrid(d, d, indexing="ij"))
    disk = np.hypot(di, dj) * res <= GROWN_M
    i, j = (cells + 2 * reach).T
    near[(i[:, None] + di[disk]).ravel(), (j[:, None] + dj[disk]).ravel()] = True
    given = (state == OCCUPIED) & near[2 * reach:-2 * reach, 2 * reach:-2 * reach]
    state[given], stamp[given] = FREE, np.inf
    state, stamp = (np.repeat(np.repeat(v, FINER, axis=0), FINER, axis=1) for v in (state, stamp))
    fine = np.floor(pts / (res / FINER)).astype(np.int64)
    fine = fine[((fine >= 0) & (fine < np.array(state.shape))).all(axis=1)]
    state[fine[:, 0], fine[:, 1]] = OCCUPIED
    stamp[fine[:, 0], fine[:, 1]] = np.nan
    return replace(snap, state=state, free_stamp=stamp, origin_x_m=float(origin[0]), origin_y_m=float(origin[1]),
                   resolution_m=res / FINER)
