"""A synthetic room for the explorer's CPU tests (plan A-v6 6.6): truth walls on a fine grid, a 2D ray-cast LiDAR with
a self-hit sector and no-return beams, and a truck that follows a planned path exactly."""

from __future__ import annotations

import math

import numpy as np

from forklift_core.planning.geometry import Footprint

FOOTPRINT = Footprint(1.29, 0.17, 0.36)  # pallet_mission's unloaded footprint (forks included)
LIDAR_X_M = 0.22  # the scan origin ahead of the rear axle (config/real/lidar.yaml mount, provisional)
MAST_X_M = 0.85  # an assumed self-hit target (the mast) in front of the LiDAR, inside the outline


class Room:
    def __init__(self, x_min, x_max, y_min, y_max, boxes=(), res=0.02):
        self.res, self.x0, self.y0 = res, x_min, y_min
        nx, ny = int(round((x_max - x_min) / res)), int(round((y_max - y_min) / res))
        self.occ = np.zeros((nx, ny), bool)
        self.occ[:2, :] = True
        self.occ[-2:, :] = True
        self.occ[:, :2] = self.occ[:, -2:] = True
        for bx0, bx1, by0, by1 in boxes:
            self.occ[int((bx0 - x_min) / res):int(math.ceil((bx1 - x_min) / res)),
                     int((by0 - y_min) / res):int(math.ceil((by1 - y_min) / res))] = True

    def blocked(self, x, y):
        ix = np.floor((np.asarray(x) - self.x0) / self.res).astype(int)
        iy = np.floor((np.asarray(y) - self.y0) / self.res).astype(int)
        out = (ix < 0) | (iy < 0) | (ix >= self.occ.shape[0]) | (iy >= self.occ.shape[1])
        ok = ~out
        res = out.copy()
        res[ok] = self.occ[ix[ok], iy[ok]]
        return res

    def scan(self, rear, beams=400, range_max=12.0, nan_every=37, mast_deg=0.0):
        x, y, yaw = rear
        lx, ly = x + LIDAR_X_M * math.cos(yaw), y + LIDAR_X_M * math.sin(yaw)
        a = -math.pi + 2 * math.pi * np.arange(beams) / beams
        t = np.arange(1, int(range_max / 0.01)) * 0.01
        px = lx + np.cos(yaw + a)[:, None] * t[None, :]
        py = ly + np.sin(yaw + a)[:, None] * t[None, :]
        hit = self.blocked(px, py)
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        r = np.where(first >= 0, t[np.maximum(first, 0)], np.inf)
        if mast_deg > 0:  # an assumed self-hit band in front of the LiDAR (the real self_mask_deg is empty)
            mast = np.abs(a) < math.radians(mast_deg)
            r[mast] = (MAST_X_M - LIDAR_X_M) / np.cos(a[mast])
        r[::nan_every] = np.nan
        return (lx, ly, yaw), r, -math.pi, 2 * math.pi / beams

    def overlaps(self, poses, fp=FOOTPRINT):
        """Whether any sampled footprint along the poses touches a truth wall."""
        lx = np.linspace(-fp.rear_m, fp.front_m, 15)
        ly = np.linspace(-fp.half_width_m, fp.half_width_m, 7)
        gx, gy = np.meshgrid(lx, ly)
        for x, y, yaw in poses:
            c, s = math.cos(yaw), math.sin(yaw)
            if self.blocked(x + c * gx - s * gy, y + s * gx + c * gy).any():
                return True
        return False


def run(room, zone, start, explorer_factory, home=None, max_steps=60, heading_bias_per_m=0.0, mast_deg=0.0):
    """Drive the explorer to its end in ``room``; returns (explorer, driven path poses, believed-vs-true drift)."""
    ex = explorer_factory(zone, start, home)
    true = tuple(start)
    believed = tuple(start)
    driven, path, legs = 0.0, [true], 0

    def look():
        for _ in range(3):
            _, r, a0, da = room.scan(true, mast_deg=mast_deg)
            # the ranges are the true ones; the explorer places them at its believed (odometry) pose
            bx, by, byaw = believed
            lidar = (bx + LIDAR_X_M * math.cos(byaw), by + LIDAR_X_M * math.sin(byaw), byaw)
            ex.observe(lidar, r, a0, da, believed)

    look()
    for step in range(max_steps):
        d = ex.decide(believed, now_s=step * 30.0, driven_m=driven)
        if d.kind == "done":
            break
        if d.kind == "wait":
            look()
            continue
        poses = np.asarray(d.plan.poses)
        seg = np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])).sum()
        # the truck drives the plan in its believed frame; a heading bias turns the true path by bias x length
        bias = heading_bias_per_m * seg
        if bias:
            ox, oy = believed[0], believed[1]
            c, s = math.cos(bias), math.sin(bias)
            rel = poses[:, :2] - [ox, oy]
            tp = np.column_stack([true[0] + c * rel[:, 0] - s * rel[:, 1], true[1] + s * rel[:, 0] + c * rel[:, 1],
                                  poses[:, 2] + (true[2] - believed[2]) + bias])
        else:
            tp = poses + (np.asarray(true) - np.asarray(believed))
        path.extend(map(tuple, tp))
        driven += float(seg)
        believed = tuple(poses[-1])
        true = tuple(tp[-1])
        look()
        legs += 1
        ex.report("arrived")
    return ex, path, legs


def coverage(room, ex, wall_gap_m=0.15):
    """Known-free share of the truth-free zone cells connected to the start (the reachable denominator, 6.6)."""
    m = ex.map
    free_truth = ~room.blocked(m.cx, m.cy)
    for dx in (-wall_gap_m, 0.0, wall_gap_m):
        for dy in (-wall_gap_m, 0.0, wall_gap_m):
            free_truth &= ~room.blocked(m.cx + dx, m.cy + dy)
    free_truth &= m.in_zone
    si, sj = (int(v) for v in m.cell(ex.start[0], ex.start[1]))
    reach = np.zeros_like(free_truth)
    stack = [(si, sj)]
    while stack:
        i, j = stack.pop()
        if 0 <= i < reach.shape[0] and 0 <= j < reach.shape[1] and free_truth[i, j] and not reach[i, j]:
            reach[i, j] = True
            stack += [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)]
    known = ex.map.states() == 1
    return float((known & reach).sum() / max(1, reach.sum()))
