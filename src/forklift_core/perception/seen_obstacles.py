"""The obstacles an autonomous survey's LiDAR saw, kept past the grid's own memory (lead 2026-12-22).

While the explorer drives, floor the LiDAR has not seen does not hold the truck, and the grid forgets a cell 0.35 s
after its last beam: an obstacle whose returns drop out would become unseen floor. The cells seen occupied are kept
here, in the odometry's frame (the grid's window moves with the truck), until

- their floor is seen free, or
- the LiDAR has looked through them for ``QUIET_S`` and nothing came back from there nor from anything before them. In
  the room the rule was made for the far walls return nothing, so the floor a person walked over beside the truck is
  never seen free: without this their trail would hold the truck for good.

The layer's worker owns it (one thread), so every scan's cells reach it in order, whichever layer they were in."""

from __future__ import annotations

import math

import numpy as np

from forklift_core.perception.obstacle_grid import FREE, OCCUPIED

QUIET_S = 3.0


class SeenObstacles:
    def __init__(self) -> None:
        self._epoch = None
        self._cells = np.empty((0, 2), dtype=np.int64)  # odometry-frame cells (i, j)
        self._quiet_s = np.empty(0)  # the scan each has been looked through since; nan: the last look saw it or was cut

    def take(self, epoch, snap, scan) -> np.ndarray:
        """``snap``'s cells and its newest ``scan`` taken in: the mask, on ``snap``'s grid, of the cells kept occupied.
        ``epoch``: the odometry's run; another one is another frame, and nothing kept holds in it."""
        if epoch != self._epoch:
            self.__init__()
            self._epoch = epoch
        origin = np.array([round(snap.origin_x_m / snap.resolution_m), round(snap.origin_y_m / snap.resolution_m)],
                          dtype=np.int64)
        at = self._cells - origin
        inside = ((at >= 0) & (at < snap.state.shape)).all(axis=1)
        kept = np.zeros(snap.state.shape, dtype=bool)
        quiet = np.full(snap.state.shape, np.nan)
        i, j = at[inside].T
        kept[i, j], quiet[i, j] = True, self._quiet_s[inside]
        kept &= (snap.state != FREE) & (snap.state != OCCUPIED)
        i, j = np.nonzero(kept)
        if len(i):
            through = _looked_through(scan, snap, i, j)
            since = np.where(through, np.where(np.isnan(quiet[i, j]), scan.stamp_s, quiet[i, j]), np.nan)
            quiet[i, j] = since
            kept[i, j] = ~(scan.stamp_s - since >= QUIET_S)  # nan: kept
        occupied = snap.state == OCCUPIED
        quiet[occupied] = np.nan
        kept |= occupied
        i, j = np.nonzero(kept)
        self._cells = np.concatenate((self._cells[~inside], np.column_stack((i, j)) + origin))
        self._quiet_s = np.concatenate((self._quiet_s[~inside], quiet[i, j]))
        return kept


def _looked_through(scan, snap, i, j) -> np.ndarray:
    """Whether ``scan``'s beam towards each cell came to it: a beam within reach there, not the truck's own, with no
    return nearer than the cell."""
    x, y, yaw = scan.odom_rear
    mx, my, myaw = scan.laser_in_rear
    ox = x + mx * math.cos(yaw) - my * math.sin(yaw)
    oy = y + mx * math.sin(yaw) + my * math.cos(yaw)
    dx = snap.origin_x_m + (i + 0.5) * snap.resolution_m - ox
    dy = snap.origin_y_m + (j + 0.5) * snap.resolution_m - oy
    far = np.hypot(dx, dy)
    bearing = np.arctan2(dy, dx) - yaw - myaw
    order = np.argsort(np.mod(scan.angles_rad, 2 * math.pi))
    angles = np.mod(scan.angles_rad, 2 * math.pi)[order]
    if not len(angles):
        return np.zeros(len(i), dtype=bool)
    want = np.mod(bearing, 2 * math.pi)
    k = np.searchsorted(angles, want)
    sides = np.stack(((k - 1) % len(angles), k % len(angles)))
    off = np.abs(np.mod(angles[sides] - want + math.pi, 2 * math.pi) - math.pi)
    n = order[np.where(off[0] <= off[1], sides[0], sides[1])]
    near = off.min(axis=0) * far <= snap.resolution_m  # a beam passes the cell itself
    limit = np.inf if scan.limit_m is None else np.asarray(scan.limit_m)[n]
    r = np.asarray(scan.ranges_m)[n]
    cut = np.isfinite(r) & (r < far)
    return near & ~cut & ~np.asarray(scan.self_hit)[n] & (far <= limit)


__all__ = ["QUIET_S", "SeenObstacles"]
