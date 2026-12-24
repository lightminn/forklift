"""What the registered map says the LiDAR should get back, by direction (docs/plans/2026-12-24-far-empty-front.md).

A beam without a value is not told apart by the scan alone: a hand or a cloth over the sensor, or nothing there within
the LiDAR's reach. The truck's A2M12 gives most beams of an empty direction no value at all (NaN), in runs of up to 8
degrees, and only some a no-return (+inf). The map tells: where a ray meets nothing mapped within the reach, nothing is
there to send the beam back, and the beam may be cleared the short way a no-return is; where the map has something, a
whole sector without a return means the LiDAR is covered."""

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
        out = self._occ[np.clip(i, 0, nx - 1), np.clip(j, 0, ny - 1)].any(axis=1)
        self._last = rear, out
        return out

    def empty(self, rear, bearings) -> np.ndarray:
        """Per vehicle bearing (rad): nothing mapped within the reach that way."""
        k = np.floor(np.mod(np.asarray(bearings, dtype=float), 2 * math.pi) * RAYS / (2 * math.pi)).astype(int) % RAYS
        return ~self.mapped(rear)[k]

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
