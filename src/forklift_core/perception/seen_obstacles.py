"""The obstacles an autonomous survey's LiDAR saw, kept past the grid's own memory (lead 2026-12-22).

While the explorer drives, floor the LiDAR has not seen does not hold the truck, and the grid forgets a cell 0.35 s
after its last beam: an obstacle whose returns drop out would become unseen floor. The cells seen occupied are kept
here, in the odometry's frame (the grid's window moves with the truck), until

- their floor is seen free, or
- the LiDAR has looked through them for ``QUIET_S`` on end and nothing came back from there nor from anything before
  them: judged on every scan; a look cut short, or none for ``LOOK_GAP_S``, begins the count again. In
  the room the rule was made for the far walls return nothing, so the floor a person walked over beside the truck is
  never seen free: without this their trail would hold the truck for good.

The layer's worker owns it (one thread), so every scan's cells reach it in order, whichever layer they were in."""

from __future__ import annotations

import math

import numpy as np

from forklift_core.perception.obstacle_grid import FREE, OCCUPIED

QUIET_S = 3.0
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
        self._since[cut] = self._last[cut] = np.nan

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
        kept[i, j] = ~(self._last[inside] - self._since[inside] >= QUIET_S)  # nan: kept
        since[i, j], last[i, j] = self._since[inside], self._last[inside]
        occupied = snap.state == OCCUPIED
        kept = kept & (snap.state != FREE) | occupied
        since[occupied] = np.nan
        i, j = np.nonzero(kept)
        out = np.full(int((~inside).sum()), np.nan)
        self._cells = np.concatenate((self._cells[~inside], np.column_stack((i, j)) + origin))
        self._since = np.concatenate((out, since[i, j]))
        self._last = np.concatenate((out, np.where(np.isnan(since[i, j]), np.nan, last[i, j])))
        return kept


def _looks(scan, cells, res) -> tuple:
    """Per odometry-frame cell: whether one of ``scan``'s beams went through it (across its inscribed circle, within
    the beam's reach) with nothing coming back up to its far side; and whether the beam there was the truck's own or
    came back before that."""
    x, y, yaw = scan.odom_rear
    mx, my, myaw = scan.laser_in_rear
    dx = (cells[:, 0] + 0.5) * res - (x + mx * math.cos(yaw) - my * math.sin(yaw))
    dy = (cells[:, 1] + 0.5) * res - (y + mx * math.sin(yaw) + my * math.cos(yaw))
    far = np.hypot(dx, dy)
    beams = np.mod(scan.angles_rad, 2 * math.pi)
    if not len(beams):
        none = np.zeros(len(cells), dtype=bool)
        return none, none.copy()
    order = np.argsort(beams)
    beams = beams[order]
    want = np.mod(np.arctan2(dy, dx) - yaw - myaw, 2 * math.pi)
    k = np.searchsorted(beams, want)
    sides = np.stack(((k - 1) % len(beams), k % len(beams)))
    off = np.abs(np.mod(beams[sides] - want + math.pi, 2 * math.pi) - math.pi)
    n = order[np.where(off[0] <= off[1], sides[0], sides[1])]
    off = off.min(axis=0)
    crosses = (off < math.pi / 2) & (np.sin(off) * far <= res / 2)
    limit = np.inf if scan.limit_m is None else np.asarray(scan.limit_m)[n]
    r = np.asarray(scan.ranges_m)[n]
    cut = np.asarray(scan.self_hit)[n] | (np.isfinite(r) & (r < far + res / 2))
    return crosses & ~cut & (far + res / 2 <= limit), crosses & cut


__all__ = ["LOOK_GAP_S", "QUIET_S", "SeenObstacles"]
