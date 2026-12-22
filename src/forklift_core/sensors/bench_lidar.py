"""The one LiDAR the truck's test benches cast with: a planar scan of axis-aligned boxes from where the truck has its
A2M12, hidden where the truck hides it -- both read from config/real/lidar.yaml by the loader the truck uses.

The real scanner sees all round (2026-12-21 survey, 2,453 scans: 65 % of the beams behind the truck and 78 % of those
ahead gave a range; the file's 180 deg is how it is mounted, not a field of view). ``blank_deg`` leaves out more
directions, as seen from the truck: ``GAPS_2026_12_21`` are the ones that seldom gave a range that day. They moved with
the place (the rear filled in once its wall came into range), so they stand for a place that gives no return there, not
for a part of the truck, and they do not belong in the config's self mask."""

from __future__ import annotations

import math
import os

import numpy as np

from .lidar_cfg import LidarConfig, load_lidar_config, self_hit_mask

__all__ = ["GAPS_2026_12_21", "blank", "cast", "place_gaps", "scan"]

# degrees from the truck's front, left positive, each from its first to its second value going left (over +-180 too)
GAPS_2026_12_21 = ((30.0, 65.0), (155.0, -150.0))



def place_gaps() -> tuple:
    """The directions this run of a bench leaves out: none, or the truck day's with ``BENCH_LIDAR_GAPS=2026-12-21``
    in the environment (the same cases run again in a place that gives no return there)."""
    name = os.environ.get("BENCH_LIDAR_GAPS", "")
    if name not in ("", "2026-12-21"):
        raise ValueError(f"BENCH_LIDAR_GAPS: {name!r} is not a known set of gaps (2026-12-21)")
    return GAPS_2026_12_21 if name else ()


def cast(ox, oy, heading, boxes, rmax: float) -> np.ndarray:
    """Each beam's range from its origin along its heading to the nearest ``(x0, x1, y0, y1)`` box; inf past ``rmax``.
    ``ox`` and ``oy`` are one value for all beams or one each (a scan taken while the truck moves)."""
    heading = np.asarray(heading, dtype=float)
    ox, oy = np.broadcast_to(ox, heading.shape)[:, None], np.broadcast_to(oy, heading.shape)[:, None]
    dx, dy = np.cos(heading)[:, None], np.sin(heading)[:, None]
    b = np.asarray(boxes, dtype=float).reshape(-1, 4)
    with np.errstate(divide="ignore", invalid="ignore"):
        tx0, tx1 = (b[:, 0] - ox) / dx, (b[:, 1] - ox) / dx
        ty0, ty1 = (b[:, 2] - oy) / dy, (b[:, 3] - oy) / dy
    near = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
    far = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
    best = np.where((far >= near) & (near > 0), near, np.inf).min(axis=1, initial=np.inf)
    return np.where(best <= rmax, best, np.inf)


def blank(angles, ranges, lidar: LidarConfig | None = None, blank_deg=()) -> np.ndarray:
    """``ranges`` with no reading (NaN: unknown, never free) where the truck hides the beam (the config's self mask,
    sensor frame) and in ``blank_deg`` (from the truck's front)."""
    lidar = load_lidar_config() if lidar is None else lidar
    angles = np.asarray(angles, dtype=float)
    out = self_hit_mask(angles, lidar.mask_rad)
    for lo, hi in blank_deg:
        out |= np.remainder(np.degrees(angles + lidar.mount[3]) - lo, 360.0) <= (hi - lo) % 360.0
    return np.where(out, np.nan, ranges)


def scan(rear, boxes, lidar: LidarConfig | None = None, *, beams: int = 720, rmax: float = 12.0,
         blank_deg=()) -> tuple[np.ndarray, np.ndarray]:
    """``(angles, ranges)`` in the sensor's frame with the truck's rear axle at ``rear`` (x, y, yaw), all beams at one
    instant; no box within ``rmax`` is no reading (NaN)."""
    lidar = load_lidar_config() if lidar is None else lidar
    x, y, yaw = rear
    mx, my, _mz, myaw = lidar.mount
    angles = -math.pi + np.arange(beams) * (2 * math.pi / beams)
    r = cast(x + mx * math.cos(yaw) - my * math.sin(yaw), y + mx * math.sin(yaw) + my * math.cos(yaw),
             yaw + myaw + angles, boxes, rmax)
    return angles, blank(angles, np.where(np.isfinite(r), r, np.nan), lidar, blank_deg)
