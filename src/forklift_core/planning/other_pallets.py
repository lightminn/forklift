"""The pallets that are not the mission's target on the real truck's paths (docs/plans/2026-12-17-other-pallets-as-
obstacles.md): the LiDAR passes over them, so the plan alone keeps clear of the ones that were seen.

A search keeps the observation's own error away from each (``grown``), and the path it gives is then judged by what
would really touch: the truck's parts (the body and the two fork blades, not the planner's one wide box) against the
pallets at their observed size (``touched``)."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from forklift_core.planning.geometry import Rectangle

STEP_M = 0.02                # poses between two of the path's, so a corner is not stepped over
STEP_RAD = math.radians(1.0)


@dataclass(frozen=True)
class OtherPallet:
    """One pallet in the planner's frame: its centre, its size, and how far off the observation may be."""
    name: str
    x_m: float
    y_m: float
    yaw_rad: float
    depth_m: float
    width_m: float
    error_m: float = 0.0
    error_deg: float = 0.0

    @property
    def rectangle(self) -> Rectangle:
        return Rectangle(self.x_m, self.y_m, self.depth_m, self.width_m, self.yaw_rad)

    @property
    def grown(self) -> Rectangle:
        from forklift_core.planning.b_approach import range_rectangle

        return range_rectangle((self.x_m, self.y_m, self.yaw_rad), self.error_m, self.error_deg, self.depth_m,
                               self.width_m)


def _dense(poses) -> np.ndarray:
    p = np.asarray(poses, float)
    out = [p[:1]]
    for a, b in zip(p[:-1], p[1:]):
        dyaw = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
        n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / STEP_M), math.ceil(abs(dyaw) / STEP_RAD))
        f = np.arange(1, n + 1)[:, None] / n
        out.append(np.hstack([a[:2] + f * (b[:2] - a[:2]), a[2] + f * dyaw]))
    return np.vstack(out)


def gaps(poses, parts, others) -> dict:
    """name -> the smallest distance between the truck and that pallet over the path (0: they touch). ``parts``:
    (front, rear, half width, lateral offset) from the rear axle, one per part of the truck."""
    from forklift_core.planning.b_approach import _rect_corners, polygon_distance

    path, out = _dense(poses), {}
    c, s = np.cos(path[:, 2]), np.sin(path[:, 2])
    for o in others:
        rect, best = _rect_corners(o.rectangle), math.inf
        half_diag = math.hypot(o.depth_m, o.width_m) / 2
        for front, rear, half, lat in parts:
            # only the poses whose part could come nearer than the best so far
            mid, reach = (front - rear) / 2, math.hypot((front + rear) / 2, half) + half_diag
            cx, cy = path[:, 0] + c * mid - s * lat, path[:, 1] + s * mid + c * lat
            low = np.hypot(cx - o.x_m, cy - o.y_m) - reach
            for i in np.argsort(low):
                if low[i] >= best or best == 0.0:
                    break
                box = np.array([(path[i, 0] + c[i] * u - s[i] * v, path[i, 1] + s[i] * u + c[i] * v)
                                for u, v in ((front, lat + half), (front, lat - half), (-rear, lat - half),
                                             (-rear, lat + half))])
                best = min(best, polygon_distance(box, rect))
        out[o.name] = float(best)
    return out


def touched(clear: dict) -> tuple:
    return tuple(n for n, g in clear.items() if g <= 0.0)


def near(clear: dict, others) -> tuple:
    """The pallets the path passes nearer than their own observation's error: worth a word, not a refusal."""
    return tuple(o.name for o in others if 0.0 < clear.get(o.name, math.inf) < o.error_m)


__all__ = ["OtherPallet", "gaps", "near", "touched"]
