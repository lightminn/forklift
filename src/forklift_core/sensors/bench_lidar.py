"""The one LiDAR the truck's test benches cast with: a planar scan of axis-aligned boxes from where the truck has its
A2M12, hidden where the truck hides it -- both read from config/real/lidar.yaml by the loader the truck uses.

It sees all round (the file's 180 deg is how it is mounted, not a field of view). What a bench may add, by name:

``measured``: beams without a value as the truck's were on 2026-12-21 (the survey of that day against its own map: 19
standing scans for the share by range, 2,453 for the form). A wall up to 13.6 m gave a value on 89 % of the beams of a
standing scan; past that, and where nothing stood, almost none did. A beam without a value is mostly a slot with no
sample (NaN: unknown to the obstacle layer and the survey's map) and, where nothing stood, one time in three marked as
no return (+inf: what lidar.yaml's no_return clears a short way along).

``fixed-gaps``: a stress case, not the truck. The two sectors that were empty that day are left out as if they were
fixed to the truck. They were not: the rear one filled in once its wall came into range and the left one moved with
the place as the truck drove."""

from __future__ import annotations

import math
import os

import numpy as np

from .lidar_cfg import LidarConfig, load_lidar_config, self_hit_mask

__all__ = ["FIXED_GAPS_DEG", "SEEN_TO_M", "VIEWS", "bench_view", "cast", "scan", "seen"]

VIEWS = ("", "measured", "fixed-gaps")
SEEN_TO_M, MISS_SHARE, OPEN_NO_RETURN = 13.6, 0.11, 1 / 3
# degrees from the truck's front, left positive, each from its first to its second value going left (over +-180 too)
FIXED_GAPS_DEG = ((30.0, 65.0), (155.0, -150.0))


def bench_view() -> str:
    """What this run of a bench adds: ``BENCH_LIDAR_VIEW`` in the environment, one of ``VIEWS`` (none by default)."""
    name = os.environ.get("BENCH_LIDAR_VIEW", "")
    if name not in VIEWS:
        raise ValueError(f"BENCH_LIDAR_VIEW: {name!r} is not one of {', '.join(VIEWS[1:])}")
    return name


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


def seen(angles, ranges, lidar: LidarConfig | None = None, view: str = "", rng=None) -> np.ndarray:
    """``ranges`` (sensor frame, inf: nothing there) as the bench's LiDAR gives them: no reading (NaN: unknown, never
    free) where the config's self mask hides the beam, and what ``view`` adds. ``rng`` draws the measured misses."""
    if view not in VIEWS:
        raise ValueError(f"view: {view!r}")
    lidar = load_lidar_config() if lidar is None else lidar
    angles, out = np.asarray(angles, dtype=float), np.array(ranges, dtype=float)
    if view == "measured":
        far = out > SEEN_TO_M
        draw = rng.random(out.shape)
        out[far] = np.where(draw[far] < OPEN_NO_RETURN, np.inf, np.nan)
        out[~far & (draw < MISS_SHARE)] = np.nan
    hidden = self_hit_mask(angles, lidar.mask_rad)
    if view == "fixed-gaps":
        for lo, hi in FIXED_GAPS_DEG:
            hidden |= np.remainder(np.degrees(angles + lidar.mount[3]) - lo, 360.0) <= (hi - lo) % 360.0
    out[hidden] = np.nan
    return out


def scan(rear, boxes, lidar: LidarConfig | None = None, *, beams: int = 720, rmax: float = 12.0,
         view: str = "", rng=None) -> tuple[np.ndarray, np.ndarray]:
    """``(angles, ranges)`` in the sensor's frame with the truck's rear axle at ``rear`` (x, y, yaw), all beams at one
    instant; no box within ``rmax`` (with ``measured``: within the LiDAR's own reach) is no reading (NaN)."""
    lidar = load_lidar_config() if lidar is None else lidar
    x, y, yaw = rear
    mx, my, _mz, myaw = lidar.mount
    angles = -math.pi + np.arange(beams) * (2 * math.pi / beams)
    r = cast(x + mx * math.cos(yaw) - my * math.sin(yaw), y + mx * math.sin(yaw) + my * math.cos(yaw),
             yaw + myaw + angles, boxes, SEEN_TO_M if view == "measured" else rmax)
    r = seen(angles, r, lidar, view, rng)
    return angles, r if view == "measured" else np.where(np.isfinite(r), r, np.nan)
