"""What the registered map says the LiDAR should get back, by direction (docs/plans/2026-12-24-far-empty-front.md).

A beam without a value is not told apart by the scan alone: a hand or a cloth over the sensor, or nothing there within
the LiDAR's reach. The truck's A2M12 gives most beams of an empty direction no value at all (NaN), in runs of up to 8
degrees, and only some a no-return (+inf). The map tells: where a ray meets nothing mapped within the reach, nothing is
there to send the beam back, and the beam may be cleared the short way a no-return is. Where the map has something a beam
may still not come back (a glass front, a wall seen along its face, a mark of the survey's): the truck of 2026-12-28 got
nothing from two sectors for a whole run, with nothing in 12 m there in any scan of the day, and stood before them. So the
map's own thing closes such a beam only within the length it would clear; a LiDAR is covered when nothing at all comes back
from the whole way the truck looks into, ``COVERED_SECTORS`` side by side."""

from __future__ import annotations

import math

import numpy as np

RAYS = 360  # one a degree; the A2M12's beams are 0.9 degree apart
STEP_M = 0.1  # along a ray; what is mapped is grown by a cell first, so no cell is stepped over
# mapped things must fill this much of a sector before a scan without any return there is odd: about three beams (each
# misses one time in nine, bench_lidar.MISS_SHARE; a thin post or a wall seen along its face may send none back)
EXPECT_DEG = 3.0
# a closed sector this near the way driven holds the truck: the cells it leaves unknown reach past its own edges (the free
# space is shrunk; a loaded truck with 20 degrees either side covered was held by cells 21-31 degrees off)
TOWARD_DEG = 40.0
# how far from a return of the same scan a mapped cell may lie and still be that thing (docs/plans/2026-12-30-wall-end-beams.md):
# a cell and its growth, 0.10 m, and how far off the truck's place in the map is taken to be, 0.075 m
END_M = 0.20
COVERED_SECTORS = 4  # the sectors one way driven looks into (``toward``), 80 degrees


class MapView:
    """``occupancy`` (cells x by y, ``planning.grid_collision.OccupancyGrid``; a cell never surveyed holds nothing to be
    seen), the run's no-return policy (the LiDAR's place and the sectors, vehicle bearings) and the LiDAR's reach."""

    def __init__(self, occupancy, policy, reach_m: float):
        occ = np.asarray(occupancy.occupied, dtype=bool)
        grown = np.pad(occ, 1)
        grown = grown[:-2] | grown[1:-1] | grown[2:]
        self._occ = np.pad(grown[:, :-2] | grown[:, 1:-1] | grown[:, 2:], 1)  # a free rim: where a ray off the map reads
        self._res = float(occupancy.resolution_m)
        self._origin = float(occupancy.origin_x_m), float(occupancy.origin_y_m)
        self.reach_m, self.mount_xy = float(reach_m), tuple(float(v) for v in policy.mount_xy_yaw[:2])
        self.width, self.base = math.radians(policy.sector_deg), math.radians(policy.sector_base_deg)
        self._bearing = (np.arange(RAYS) + 0.5) * 2 * math.pi / RAYS
        self._along = np.arange(1, int(self.reach_m / STEP_M) + 1) * STEP_M
        self._last = None

    def sensor(self, rear) -> tuple[float, float]:
        x, y, yaw = (float(v) for v in rear)
        mx, my = self.mount_xy
        return x + mx * math.cos(yaw) - my * math.sin(yaw), y + mx * math.sin(yaw) + my * math.cos(yaw)

    def mapped(self, rear) -> np.ndarray:
        """Per degree of vehicle bearing (from 0, left): whether the ray meets something mapped within the reach."""
        return np.isfinite(self.mapped_m(rear))

    def mapped_m(self, rear) -> np.ndarray:
        """... and how far off the LiDAR it is (inf: nothing within the reach)."""
        rear = tuple(float(v) for v in rear)
        if self._last is not None:
            was, out = self._last
            if math.hypot(rear[0] - was[0], rear[1] - was[1]) < 0.02 and abs(rear[2] - was[2]) < 0.005:
                return out
        sx, sy = self.sensor(rear)
        a = rear[2] + self._bearing[:, None]
        nx, ny = self._occ.shape
        i = np.floor((sx - self._origin[0] + np.cos(a) * self._along) / self._res).astype(int) + 1
        j = np.floor((sy - self._origin[1] + np.sin(a) * self._along) / self._res).astype(int) + 1
        hit = self._occ[np.clip(i, 0, nx - 1), np.clip(j, 0, ny - 1)]
        out = np.where(hit.any(axis=1), self._along[hit.argmax(axis=1)], np.inf)
        self._last = rear, out
        return out

    def empty(self, rear, bearings) -> np.ndarray:
        """Per vehicle bearing (rad): nothing mapped within the reach that way."""
        return ~self.mapped(rear)[self._ray(bearings)]

    def clear(self, rear, bearings, within_m: float) -> np.ndarray:
        """Per vehicle bearing (rad): nothing mapped nearer than ``within_m`` that way."""
        return self.mapped_m(rear)[self._ray(bearings)] > float(within_m)

    def beside_seen(self, rear, bearings, returns, within_m: float) -> np.ndarray:
        """Per vehicle bearing (rad): how far (m) is free where all that is mapped nearer than ``within_m`` that way lies
        within ``END_M`` of one of ``returns`` ((vehicle bearing, range) of the scan's beams that came back) -- the beam went
        past the edge of a thing in sight, which the map draws a little larger than it is; 0 where some does not, or where
        nothing is mapped. No farther
        than the mapped thing: one that sends nothing back may stand right there."""
        bearings, (at, far) = np.asarray(bearings, dtype=float), (np.asarray(v, dtype=float) for v in returns)
        sx, sy = self.sensor(rear)
        a, along = float(rear[2]) + bearings[:, None], self._along[self._along <= float(within_m) + 1e-9]
        x, y = sx + np.cos(a) * along, sy + np.sin(a) * along
        nx, ny = self._occ.shape
        i = np.floor((x - self._origin[0]) / self._res).astype(int) + 1
        j = np.floor((y - self._origin[1]) / self._res).astype(int) + 1
        k, m = np.nonzero(self._occ[np.clip(i, 0, nx - 1), np.clip(j, 0, ny - 1)])
        out = np.zeros(len(bearings))  # a beam that itself meets nothing mapped stays as its whole degree is (``clear``)
        if len(k):
            out[k] = float(within_m)
            np.minimum.at(out, k, along[m] - STEP_M)
            near = far < float(within_m) + END_M
            px, py = sx + far[near] * np.cos(float(rear[2]) + at[near]), sy + far[near] * np.sin(float(rear[2]) + at[near])
            seen = ((x[k, m][:, None] - px) ** 2 + (y[k, m][:, None] - py) ** 2 <= END_M ** 2).any(axis=1)
            out[k[~seen]] = 0.0
        return out

    @staticmethod
    def _ray(bearings) -> np.ndarray:
        return np.floor(np.mod(np.asarray(bearings, dtype=float), 2 * math.pi) * RAYS / (2 * math.pi)).astype(int) % RAYS

    def of(self, bearings, sectors) -> np.ndarray:
        """Per vehicle bearing (rad): whether it lies in one of ``sectors``."""
        k = np.floor(np.mod(np.asarray(bearings, dtype=float) - self.base, 2 * math.pi) / self.width).astype(int)
        return np.isin(k, sorted(sectors))

    def covered(self, sectors) -> frozenset:
        """Those of ``sectors`` (``expected`` ones) that lie ``COVERED_SECTORS`` or more side by side."""
        n, own, out = int(round(2 * math.pi / self.width)), set(sectors), set()
        for k in own:
            run = [(k + i) % n for i in range(COVERED_SECTORS)]
            if own.issuperset(run):
                out.update(run)
        return frozenset(out)

    def expected(self, rear, sectors) -> frozenset:
        """Those of ``sectors`` the map has something in, wide enough that a scan without any return there is odd."""
        own = np.floor(np.mod(self._bearing - self.base, 2 * math.pi) / self.width).astype(int)
        hit = self.mapped(rear)
        return frozenset(int(k) for k in sectors if hit[own == int(k)].sum() * 360.0 / RAYS >= EXPECT_DEG)

    def toward(self, sectors, direction: int) -> tuple:
        """Those of ``sectors`` the truck looks into when it goes forward (``direction`` 1) or back (-1)."""
        way = 0.0 if direction >= 0 else math.pi
        mid = self.base + (np.asarray(sorted(sectors), dtype=float) + 0.5) * self.width
        off = np.abs(np.mod(mid - way + math.pi, 2 * math.pi) - math.pi)
        return tuple(int(k) for k, o in zip(sorted(sectors), off) if o < math.radians(TOWARD_DEG) + self.width / 2 - 1e-9)
