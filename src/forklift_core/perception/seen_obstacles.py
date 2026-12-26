"""The obstacles an autonomous survey's LiDAR saw, kept past the grid's own memory (lead 2026-12-22).

While the explorer drives, floor the LiDAR has not seen does not hold the truck, and the grid forgets a cell 0.35 s
after its last beam: an obstacle whose returns drop out would become unseen floor. The cells seen occupied are kept
here, in the odometry's frame (the grid's window moves with the truck), until

- their floor is seen free, or
- the LiDAR has looked through them for ``QUIET_S`` on end and nothing came back from there nor from anything before
  them: judged on every scan; a look cut short, a return within ``MARK_M`` of the cell (the obstacle it marks is
  still seen: the grid draws one that much wider), or no look for ``LOOK_GAP_S``, begins the count again. In
  the room the rule was made for the far walls return nothing, so the floor a person walked over beside the truck is
  never seen free: without this their trail would hold the truck for good.

The layer's worker owns it (one thread), so every scan's cells reach it in order, whichever layer they were in."""

from __future__ import annotations

import math

import numpy as np

from forklift_core.perception.obstacle_grid import FREE, OCCUPIED

QUIET_S = 3.0
MARK_M = 0.40  # past the grid's widest mark round a return (about 0.3 m)
LOOK_GAP_S = 0.35  # a sparse scan's beams miss a small cell now and then


class SeenObstacles:
    def __init__(self) -> None:
        self._epoch = None
        self._cells = np.empty((0, 2), dtype=np.int64)  # odometry-frame cells (i, j)
        # when each was first and last looked through, on end; nan: not since it was last seen occupied or cut off
        self._since, self._last = np.empty(0), np.empty(0)
        self._res = None

    def look(self, epoch, scan) -> None:
        """One scan, in its order: which kept cells it looked through. ``epoch``: the odometry's run; another one is
        another frame, and nothing kept holds in it."""
        if epoch != self._epoch:
            self.__init__()
            self._epoch = epoch
        if not len(self._cells):
            return
        through, cut = _looks(scan, self._cells, self._res)
        fresh = ~(scan.stamp_s - self._last <= LOOK_GAP_S)  # nan: fresh
        self._since = np.where(through, np.where(fresh, scan.stamp_s, self._since), self._since)
        self._last = np.where(through, scan.stamp_s, self._last)
        begin = cut | _near_a_return(scan, self._cells, self._res)
        self._since[begin] = self._last[begin] = np.nan
        # given back here, not at the grid: what the next scan of the same batch sees must not change it
        held = ~(self._last - self._since >= QUIET_S)  # nan: held
        self._cells, self._since, self._last = self._cells[held], self._since[held], self._last[held]

    def forget(self, xy, within_m: float) -> None:
        """The cells round ``xy`` (the odometry's frame) go, whatever was seen of them."""
        if len(self._cells):
            held = np.hypot(*((self._cells + 0.5) * self._res - np.asarray(xy, dtype=float)).T) > within_m
            self._cells, self._since, self._last = self._cells[held], self._since[held], self._last[held]

    def take(self, epoch, snap) -> np.ndarray:
        """The grid made of the scans looked at so far: the mask, on it, of the cells kept occupied."""
        if epoch != self._epoch:
            self.__init__()
            self._epoch = epoch
        self._res = snap.resolution_m
        origin = np.array([round(snap.origin_x_m / self._res), round(snap.origin_y_m / self._res)], dtype=np.int64)
        at = self._cells - origin
        inside = ((at >= 0) & (at < snap.state.shape)).all(axis=1)
        kept = np.zeros(snap.state.shape, dtype=bool)
        since, last = np.full(snap.state.shape, np.nan), np.full(snap.state.shape, np.nan)
        i, j = at[inside].T
        kept[i, j] = True
        since[i, j], last[i, j] = self._since[inside], self._last[inside]
        # an occupied cell's count goes on: the grid holds it 0.35 s past its last beam, and how often the worker makes
        # a grid must not move the count (``look`` alone does)
        kept = kept & (snap.state != FREE) | (snap.state == OCCUPIED)
        i, j = np.nonzero(kept)
        out = np.full(int((~inside).sum()), np.nan)
        self._cells = np.concatenate((self._cells[~inside], np.column_stack((i, j)) + origin))
        self._since = np.concatenate((out, since[i, j]))
        self._last = np.concatenate((out, last[i, j]))
        return kept


def _sensor(scan) -> tuple:
    x, y, yaw = scan.odom_rear
    mx, my, myaw = scan.laser_in_rear
    return x + mx * math.cos(yaw) - my * math.sin(yaw), y + mx * math.sin(yaw) + my * math.cos(yaw), yaw + myaw


def _near_a_return(scan, cells, res) -> np.ndarray:
    """Per cell: whether something other than the truck came back from within ``MARK_M`` of it."""
    x, y, yaw = _sensor(scan)
    r = np.asarray(scan.ranges_m, dtype=float)
    hit = np.isfinite(r) & ~np.asarray(scan.self_hit)
    if not hit.any():
        return np.zeros(len(cells), dtype=bool)
    a = np.asarray(scan.angles_rad)[hit] + yaw
    at = np.unique(np.floor(np.column_stack((x + r[hit] * np.cos(a), y + r[hit] * np.sin(a))) / res).astype(int), axis=0)
    n = int(math.ceil(MARK_M / res))
    disc = np.argwhere(np.hypot(*np.mgrid[-n:n + 1, -n:n + 1]) * res <= MARK_M + 1e-9) - n
    corner = at.min(axis=0) - n
    drawn = np.zeros(at.max(axis=0) + n + 1 - corner, dtype=bool)
    i, j = (at[:, None] + disc - corner).reshape(-1, 2).T
    drawn[i, j] = True
    i, j = (cells - corner).T
    inside = (i >= 0) & (j >= 0) & (i < drawn.shape[0]) & (j < drawn.shape[1])
    near = np.zeros(len(cells), dtype=bool)
    near[inside] = drawn[i[inside], j[inside]]
    return near


def _looks(scan, cells, res) -> tuple:
    """Per odometry-frame cell, on the beams of ``scan`` that cross its inscribed circle: whether there is one and all
    went on past the cell within their reach with nothing coming back before its far side; and whether one was the
    truck's own or came back before that."""
    x, y, yaw = _sensor(scan)
    dx, dy = (cells[:, 0] + 0.5) * res - x, (cells[:, 1] + 0.5) * res - y
    far = np.hypot(dx, dy)
    beams = np.mod(scan.angles_rad, 2 * math.pi)
    if not len(beams):
        none = np.zeros(len(cells), dtype=bool)
        return none, none.copy()
    order = np.argsort(beams)
    ranges = np.asarray(scan.ranges_m, dtype=float)
    ends = np.where(np.asarray(scan.self_hit), 0.0, np.where(np.isfinite(ranges), ranges, np.inf))
    reach = np.full(len(beams), np.inf) if scan.limit_m is None else np.asarray(scan.limit_m, dtype=float)
    turn = 2 * math.pi
    circle = np.concatenate((beams[order] - turn, beams[order], beams[order] + turn))
    half = np.arcsin(np.minimum(1.0, res / 2 / np.maximum(far, 1e-9)))
    want = np.mod(np.arctan2(dy, dx) - yaw, turn)
    lo, hi = np.searchsorted(circle, want - half), np.searchsorted(circle, want + half, side="right")
    crossed = hi > lo
    beyond = far + res / 2
    cut = crossed & (_least(np.tile(ends[order], 3), lo, hi) < beyond)
    return crossed & ~cut & (_least(np.tile(reach[order], 3), lo, hi) >= beyond), cut


def _least(values, lo, hi) -> np.ndarray:
    """The least of ``values[lo:hi]`` per pair (inf where empty), from the least of every power-of-two run."""
    n = np.maximum(hi - lo, 1)
    level = np.floor(np.log2(n)).astype(int)
    runs = [values]
    for k in range(int(level.max(initial=0))):
        last = runs[-1]
        runs.append(np.minimum(last, np.concatenate((last[2 ** k:], np.full(2 ** k, np.inf)))))
    table = np.stack(runs)
    lo_ = np.minimum(lo, len(values) - 1)
    out = np.minimum(table[level, lo_], table[level, np.maximum(lo_, hi - 2 ** level)])
    return np.where(hi > lo, out, np.inf)


__all__ = ["LOOK_GAP_S", "QUIET_S", "SeenObstacles"]
