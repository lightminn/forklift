"""The grid near the truck with what the LiDAR saw marked where its points are, not grown by the layer's error bounds.

Beside a wall the layer draws the wall 20 cm out, 44 cm where a turn was driven (cells of 5 cm, the pose and range bounds of
its table), which closes a way between two walls that leaves the truck 7 cm on a side. Over 268 wall faces of the real truck's
scans (2026-12-22) the points stand at most 1.8 cm out of the wall, the cells of 2.5 cm that hold them at most 4.9 cm
(docs/plans/2026-12-27-scaled-aisle-trailer.md). For a narrow goal alone (``live.goto_session.Goal.narrow``)."""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, UNKNOWN, GridSnapshot
from forklift_core.perception.seen_obstacles import LOOK_GAP_S, QUIET_S, _looks, _sensor

FINER = 2  # cells of the layer's per side: 5 cm -> 2.5 cm
AROUND_M = 4.0  # of the truck: past the longest way the permit walks and the loaded front
BETWEEN_M = 0.03  # beams further apart where a cell is say nothing of it, a pole may stand between them: at 1 degree, past 1.7 m
AFAR_M, AFAR_RAD = 1.7, 0.03  # ``afar``: past that distance beams so far apart (1 degree and less) say it too, the truck comes nearer first
GROWN_M = 0.50  # how far out of a point the layer's marks reach
MAP_M = 0.15  # a wall of the map this near a point is the one the LiDAR sees, a little aside by the place's error


class SeenPoints:
    """The cells the LiDAR's points fell in, kept in the odometry's frame as ``SeenObstacles`` keeps the grid's: one it has looked
    through for ``QUIET_S`` on end goes. A return beside a cell does not keep it: these are not drawn wider than what they mark."""

    def __init__(self, res: float) -> None:
        self.res, self._epoch = float(res), None
        self._cells = np.empty((0, 2), dtype=np.int64)
        self._since, self._last = np.empty(0), np.empty(0)  # looked through, on end; nan: not
        self._hit = np.empty(0)  # the last return from it

    def look(self, epoch, scan, range_min_m: float, range_max_m: float) -> None:
        """One scan, in its order. ``epoch``: the odometry's run; another one is another frame."""
        if epoch != self._epoch:
            self.__init__(self.res)
            self._epoch = epoch
        if len(self._cells):
            through, cut = _looks(scan, self._cells, self.res)
            fresh = ~(scan.stamp_s - self._last <= LOOK_GAP_S)
            self._since = np.where(through, np.where(fresh, scan.stamp_s, self._since), self._since)
            self._last = np.where(through, scan.stamp_s, self._last)
            self._since[cut] = self._last[cut] = np.nan
            held = ~(self._last - self._since >= QUIET_S)
            self._keep(held)
        r = np.asarray(scan.ranges_m, dtype=float)
        hit = np.isfinite(r) & ~np.asarray(scan.self_hit) & (r >= range_min_m) & (r <= range_max_m)
        if scan.limit_m is not None:
            hit &= r <= scan.limit_m
        x, y, yaw = _sensor(scan)
        a = np.asarray(scan.angles_rad)[hit] + yaw
        new = np.floor(np.column_stack((x + r[hit] * np.cos(a), y + r[hit] * np.sin(a))) / self.res).astype(np.int64)
        # the newest first: a cell hit again begins its count anew
        cells = np.concatenate((new, self._cells))
        _, at = np.unique(cells[:, 0] * (1 << 32) + cells[:, 1], return_index=True)
        none = np.full(len(new), np.nan)
        self._cells = cells[at]
        self._since, self._last = np.concatenate((none, self._since))[at], np.concatenate((none, self._last))[at]
        self._hit = np.concatenate((np.full(len(new), scan.stamp_s), self._hit))[at]

    def _keep(self, held) -> None:
        self._cells, self._since, self._last, self._hit = (v[held] for v in (self._cells, self._since, self._last, self._hit))

    def forget(self, xy, before_s: float) -> None:
        """The cells round ``xy`` that nothing came back from since ``before_s`` go."""
        self._keep((np.hypot(*(self.points() - np.asarray(xy, dtype=float)).T) > GROWN_M) | (self._hit >= before_s))

    def points(self) -> np.ndarray:
        """The middles of the cells kept, (n, 2) m."""
        return (self._cells + 0.5) * self.res


def _within(mask, n: int) -> np.ndarray:
    """The cells no more than ``n`` rows and columns from one of ``mask``."""
    for axis in (0, 1):
        total = np.cumsum(np.pad(mask, [(n + 1, n) if k == axis else (0, 0) for k in (0, 1)]).astype(np.int32), axis=axis)
        size = mask.shape[axis]
        mask = np.take(total, np.arange(2 * n + 1, 2 * n + 1 + size), axis=axis) > np.take(total, np.arange(size), axis=axis)
    return mask


def point_marks(snap: GridSnapshot, points_xy, pose, walls=None, gone=()) -> GridSnapshot:
    """``snap`` round ``pose`` in finer cells: an OCCUPIED cell within ``GROWN_M`` of a point gives way to the cells the points
    themselves are in; one with no point near it stays as it is. ``walls``: the survey map's walls on ``snap``'s cells, each kept
    where no point is within ``MAP_M`` of it. ``gone``: places whose marks give way with no point near them too."""
    res = snap.resolution_m
    n = int(round(AROUND_M / res))
    at = [int(np.floor((p - o) / res)) for p, o in zip(pose[:2], (snap.origin_x_m, snap.origin_y_m), strict=True)]
    lo = [max(0, a - n) for a in at]
    cut = tuple(slice(a, max(a, min(size, c + n + 1))) for a, c, size in zip(lo, at, snap.state.shape, strict=True))
    state, stamp = snap.state[cut].copy(), snap.free_stamp[cut].copy()
    origin = np.array([snap.origin_x_m + lo[0] * res, snap.origin_y_m + lo[1] * res])
    fine = np.floor((np.asarray(points_xy, dtype=float).reshape(-1, 2) - origin) / (res / FINER) + 1e-6).astype(np.int64)
    fine = fine[((fine >= 0) & (fine < np.array(state.shape) * FINER)).all(axis=1)]
    hit = np.zeros(state.shape, dtype=bool)
    hit[fine[:, 0] // FINER, fine[:, 1] // FINER] = True
    near = _within(hit, round(GROWN_M / res))
    for x, y in gone:
        i, j = np.ogrid[:state.shape[0], :state.shape[1]]
        near = near | (np.hypot(origin[0] + (i + 0.5) * res - x, origin[1] + (j + 0.5) * res - y) <= GROWN_M)
    given = (state == OCCUPIED) & near
    state[given], stamp[given] = FREE, np.inf
    if walls is not None:
        kept = walls[cut] & ~_within(hit, round(MAP_M / res))
        state[kept], stamp[kept] = OCCUPIED, np.nan
    state, stamp = (np.repeat(np.repeat(v, FINER, axis=0), FINER, axis=1) for v in (state, stamp))
    state[fine[:, 0], fine[:, 1]] = OCCUPIED
    stamp[fine[:, 0], fine[:, 1]] = np.nan
    return replace(snap, state=state, free_stamp=stamp, origin_x_m=float(origin[0]), origin_y_m=float(origin[1]),
                   resolution_m=res / FINER)


def scan_points(scans, now_s: float, correction, max_age_s: float, range_min_m: float, range_max_m: float) -> tuple:
    """Where the points of ``scans`` not older than ``max_age_s`` are in the map, (n, 2) m, and each scan's look (``looked_past``): its
    stamp, the LiDAR's place, the bearings of the beams that came back and how far each went, the ones past ``range_max_m`` too."""
    from forklift_core.perception.obstacle_grid import compose

    out, looks = [np.empty((0, 2))], []
    for scan in scans:
        r = np.asarray(scan.ranges_m, dtype=float)
        back = np.isfinite(r) & ~np.asarray(scan.self_hit) & (r >= range_min_m)
        if not -1e-9 <= now_s - scan.stamp_s <= max_age_s or not back.any():
            continue
        x, y, yaw = compose(compose(correction, scan.odom_rear), scan.laser_in_rear)
        a, r = np.asarray(scan.angles_rad)[back] + yaw, r[back]
        looks.append((scan.stamp_s, (x, y), a, r))
        hit = r <= range_max_m
        out.append(np.column_stack((x + r[hit] * np.cos(a[hit]), y + r[hit] * np.sin(a[hit]))))
    return np.concatenate(out), looks


def looked_past(snap: GridSnapshot, points_xy, looks, afar: bool = False) -> GridSnapshot:
    """``snap`` with the UNKNOWN cells within ``GROWN_M`` of a point FREE where a look went past them: the beam on either side of the
    cell's middle came back from beyond it, no more than ``BETWEEN_M`` apart there. What the layer marks stays as wide as it is. The layer frees the ground its error away from
    all it does not know, its own marks among it, so it leaves a row UNKNOWN along a face and round a corner, and a permit for a way
    beside them ends there while the truck stands. Asked of the cell, not along each beam: 1 degree apart they leave cells between them.
    ``afar``: farther than ``AFAR_M`` from the LiDAR beams up to ``AFAR_RAD`` apart are enough. And from beyond the middle at all: 3/4 of a cell more left the row
    before a wall's own cells UNKNOWN (ws1 33865)."""
    res, shape = snap.resolution_m, snap.state.shape
    at = np.floor((np.asarray(points_xy, dtype=float).reshape(-1, 2) - (snap.origin_x_m, snap.origin_y_m)) / res + 1e-6).astype(np.int64)
    at = at[((at >= 0) & (at < np.array(shape))).all(axis=1)]
    hit = np.zeros(shape, dtype=bool)
    hit[at[:, 0], at[:, 1]] = True
    ci, cj = np.nonzero(_within(hit, round(GROWN_M / res)) & (snap.state == UNKNOWN))
    seen = np.full(len(ci), -np.inf)  # when last
    for stamp_s, (ex, ey), bearings, ranges in looks:
        a = np.asarray(bearings, dtype=float) % (2 * np.pi)
        order = np.argsort(a)
        a, r = a[order], np.asarray(ranges, dtype=float)[order]
        x, y = snap.origin_x_m + (ci + 0.5) * res - ex, snap.origin_y_m + (cj + 0.5) * res - ey
        k = np.searchsorted(a, np.arctan2(y, x) % (2 * np.pi))
        one, two = (k - 1) % len(a), k % len(a)
        far, apart = np.hypot(x, y), (a[two] - a[one]) % (2 * np.pi) if len(a) > 1 else 2 * np.pi
        close = far * apart <= BETWEEN_M
        if afar:
            close |= (far > AFAR_M) & (apart <= AFAR_RAD)
        past = close & (np.minimum(r[one], r[two]) > far + (0.0 if afar else 0.75 * res))
        seen[past] = np.maximum(seen[past], stamp_s)
    on = np.isfinite(seen)
    state, stamp = snap.state.copy(), snap.free_stamp.copy()
    state[ci[on], cj[on]], stamp[ci[on], cj[on]] = FREE, seen[on]
    return replace(snap, state=state, free_stamp=stamp)


def on_points(occupied: np.ndarray, origin, res: float, points_xy) -> np.ndarray:
    """``occupied`` in its own cells with what lies within ``GROWN_M`` of a point given way to the points' own cells."""
    at = np.floor((np.asarray(points_xy, dtype=float).reshape(-1, 2) - np.asarray(origin)) / res + 1e-6).astype(np.int64)
    at = at[((at >= 0) & (at < np.array(occupied.shape))).all(axis=1)]
    hit = np.zeros(occupied.shape, dtype=bool)
    hit[at[:, 0], at[:, 1]] = True
    return occupied & ~_within(hit, round(GROWN_M / res)) | hit


def snapshot_on_points(snap: GridSnapshot, points_xy, looks) -> GridSnapshot:
    """The whole of ``snap`` so, in its own cells. What gives way is FREE only where a look went past it (``looked_past``), else
    UNKNOWN: it may be what an earlier scan saw and the last ones got nothing back from."""
    was = snap.state == OCCUPIED
    now = on_points(was, (snap.origin_x_m, snap.origin_y_m), snap.resolution_m, points_xy)
    snap = replace(snap, state=np.where(now, OCCUPIED, np.where(was, UNKNOWN, snap.state)).astype(snap.state.dtype),
                   free_stamp=np.where(now | was, np.nan, snap.free_stamp))
    return looked_past(snap, points_xy, looks, afar=True)


__all__ = ["FINER", "SeenPoints", "looked_past", "on_points", "point_marks", "scan_points", "snapshot_on_points"]
