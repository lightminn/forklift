"""Compiled check of one motion's swept footprint (docs/plans/2026-12-25-route-search-compiled.md): ``hybrid_astar._sample_arc``'s
poses through ``CompositeChecker.free``, every expression as those write it, so the answer is theirs. Imported only when the
``numba`` kernels are chosen (``forklift_core.kernels``); compiled on first use and cached on disk."""

from __future__ import annotations

import math

import numpy as np
from numba import njit


@njit(cache=True, nogil=True)
def _advance(x, y, yaw, distance, curvature):
    turn = distance * curvature
    if abs(curvature) < 1e-12:
        return x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw
    return (x + (math.sin(yaw + turn) - math.sin(yaw)) / curvature, y + (math.cos(yaw) - math.cos(yaw + turn)) / curvature,
            (yaw + turn + math.pi) % (2 * math.pi) - math.pi)


@njit(cache=True, nogil=True)
def pose_free(x, y, yaw, margin, front, rear, half_width, bounds, boxes, occupied, clear, empty, ox, oy, r):
    """``CompositeChecker.free`` at a finite pose and margin."""
    c, s = math.cos(yaw), math.sin(yaw)
    offset = (front - rear) / 2
    cx, cy = x + offset * c, y + offset * s
    hl, hw = (front + rear) / 2 + margin, half_width + margin
    ex, ey = abs(c) * hl + abs(s) * hw, abs(s) * hl + abs(c) * hw
    if cx - ex < bounds[0] or cx + ex > bounds[1] or cy - ey < bounds[2] or cy + ey > bounds[3]:
        return False
    for k in range(boxes.shape[0]):
        ol, ow, oc, os = boxes[k, 2], boxes[k, 3], boxes[k, 4], boxes[k, 5]
        dx, dy = boxes[k, 0] - cx, boxes[k, 1] - cy
        rc, rs = abs(c * oc + s * os), abs(s * oc - c * os)
        if not (abs(dx) > ex + abs(oc) * ol + abs(os) * ow or abs(dy) > ey + abs(os) * ol + abs(oc) * ow
                or abs(dx * c + dy * s) > hl + ol * rc + ow * rs or abs(-dx * s + dy * c) > hw + ol * rs + ow * rc
                or abs(dx * oc + dy * os) > ol + hl * rc + hw * rs or abs(-dx * os + dy * oc) > ow + hl * rs + hw * rc):
            return False
    if empty:
        return True
    nx, ny = occupied.shape
    i, j = int(math.floor((x - ox) / r)), int(math.floor((y - oy) / r))
    if 0 <= i < nx and 0 <= j < ny:
        near = float(clear[i, j] + 1) * r
    else:
        near = math.hypot(max(ox - x, 0.0, x - (ox + nx * r)), max(oy - y, 0.0, y - (oy + ny * r)))
    if near > math.hypot(max(front, rear) + margin, half_width + margin) + 2 * (r * math.sqrt(2) / 2):
        return True
    half = r / 2
    proj = half * (abs(c) + abs(s))
    for i in range(max(int(math.floor((cx - ex - ox) / r)) - 1, 0), min(int(math.ceil((cx + ex - ox) / r)) + 1, nx)):
        for j in range(max(int(math.floor((cy - ey - oy) / r)) - 1, 0), min(int(math.ceil((cy + ey - oy) / r)) + 1, ny)):
            if occupied[i, j]:
                dx, dy = ox + (i + 0.5) * r - cx, oy + (j + 0.5) * r - cy
                if (abs(dx) <= ex + half and abs(dy) <= ey + half and abs(dx * c + dy * s) <= hl + proj
                        and abs(-dx * s + dy * c) <= hw + proj):
                    return False
    return True


@njit(cache=True, nogil=True)
def arc_free(x, y, yaw, count, ds, direction, curvature, sweep, clearance, front, rear, half_width, bounds, boxes, occupied,
             clear, empty, ox, oy, r):
    """The ``count`` midpoints at the sweep margin and the end at the clearance, as ``_sample_arc`` asks them."""
    for k in range(count):
        px, py, pyaw = _advance(x, y, yaw, direction * ds * (k + 0.5), curvature)
        if not pose_free(px, py, pyaw, sweep, front, rear, half_width, bounds, boxes, occupied, clear, empty, ox, oy, r):
            return False
    px, py, pyaw = _advance(x, y, yaw, direction * ds * count, curvature)
    return pose_free(px, py, pyaw, clearance, front, rear, half_width, bounds, boxes, occupied, clear, empty, ox, oy, r)


ready = False  # compiled in this process: a search is never the one that waits for it


def warm() -> None:
    """Compiled for the types a search hands it: the arrays as ``CompiledChecker`` lays them. With numba's JIT off the search keeps the
    Python check, faster than this one interpreted."""
    global ready
    ready = False
    if not hasattr(arc_free, "py_func"):
        return
    occupied, clear = np.zeros((2, 2), dtype=bool), np.zeros((2, 2), dtype=np.int64)
    occupied.setflags(write=False), clear.setflags(write=False)
    arc_free(0.0, 0.0, 0.0, 1, 0.1, 1, 0.0, 0.1, 0.1, 1.0, 0.1, 0.3, np.array([-9.0, 9.0, -9.0, 9.0]), np.empty((0, 6)),
             occupied, clear, False, 0.0, 0.0, 0.05)
    ready = True


__all__ = ["arc_free", "pose_free", "ready", "warm"]
