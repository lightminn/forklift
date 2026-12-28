"""A synthetic room for the explorer's CPU tests (plan A-v6 6.6): truth walls on a fine grid, a 2D ray-cast LiDAR with
a self-hit sector and no-return beams, and a truck that follows a planned path exactly."""

from __future__ import annotations

import math

import numpy as np

from forklift_core.planning.geometry import Bounds, Footprint
from forklift_core.planning.grid_collision import OccupancyGrid, make_checker
from forklift_core.sensors import bench_lidar
from forklift_core.sensors.lidar_cfg import load_lidar_config

FOOTPRINT = Footprint(1.29, 0.17, 0.36)  # pallet_mission's unloaded footprint (forks included)
LIDAR = load_lidar_config()  # the truck's own: where it stands, how it is turned and what the body hides
TRUCK_MOUNT = (LIDAR.mount[0], LIDAR.mount[1], LIDAR.mount[3])  # x, y, yaw from the rear axle
# the rooms' figures -- which corner is left, how long the way -- are of one turned 180 degrees: they scatter by a metre or
# several for every half degree either way, the ground covered (94-96 %) does not (177-183 degrees, 2026-12-29)
MOUNT = (*TRUCK_MOUNT[:2], math.pi)
LIDAR_X_M = MOUNT[0]
ISAAC_MOUNT = (0.22, 0.0, 0.0)  # the Isaac runner's LiDAR, for the rooms and drift rates that are its own
MAST_X_M = 0.85  # an assumed self-hit target (the mast) in front of the LiDAR, inside the outline



def laser_pose(rear, mount=None):
    """The scan's origin and heading with the rear axle at ``rear``: ``MOUNT``, or ``mount`` (x, y, yaw)."""
    mx, my, myaw = MOUNT if mount is None else mount
    c, s = math.cos(rear[2]), math.sin(rear[2])
    return rear[0] + mx * c - my * s, rear[1] + mx * s + my * c, rear[2] + myaw


class Room:
    def __init__(self, x_min, x_max, y_min, y_max, boxes=(), res=0.02):
        self.res, self.x0, self.y0 = res, x_min, y_min
        self.rng = np.random.default_rng(1)  # the measured view's misses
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

    def scan(self, rear, beams=400, range_max=12.0, nan_every=37, mast_deg=0.0, mount=None):
        lx, ly, yaw = laser_pose(rear, mount)
        view = bench_lidar.bench_view()
        if view == "measured":
            range_max = bench_lidar.SEEN_TO_M + 0.02
        a = -math.pi + 2 * math.pi * np.arange(beams) / beams
        t = np.arange(1, int(range_max / 0.01)) * 0.01
        px = lx + np.cos(yaw + a)[:, None] * t[None, :]
        py = ly + np.sin(yaw + a)[:, None] * t[None, :]
        hit = self.blocked(px, py)
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        r = np.where(first >= 0, t[np.maximum(first, 0)], np.inf)
        if mast_deg > 0:  # an assumed self-hit band in front of the LiDAR (the real self_mask_deg is empty)
            turned = (MOUNT if mount is None else mount)[2]
            ahead = np.remainder(a + turned + math.pi, 2 * math.pi) - math.pi  # as seen from the truck
            mast = np.abs(ahead) < math.radians(mast_deg)
            r[mast] = (MAST_X_M - LIDAR_X_M) / np.cos(ahead[mast])
        r[::nan_every] = np.nan
        r = bench_lidar.seen(a, r, LIDAR, view, self.rng)
        return (lx, ly, yaw), r, -math.pi, 2 * math.pi / beams

    def checker(self, bounds=None, fp=FOOTPRINT):
        """The planner's exact rectangle-against-cells test on the truth cells; ``bounds`` default: the room + 5 m."""
        if bounds is None:
            nx, ny = self.occ.shape
            bounds = Bounds(self.x0 - 5.0, self.x0 + nx * self.res + 5.0, self.y0 - 5.0, self.y0 + ny * self.res + 5.0)
        return make_checker((), fp, bounds, OccupancyGrid(self.x0, self.y0, self.res, self.occ))

    def overlaps(self, poses, step_m=0.02):
        """Whether the footprint touches a truth wall anywhere along the poses: every densified sample is checked
        with a margin of the largest footprint-point displacement to its neighbour, so nothing between two samples
        is missed (a point between them lies within that distance of one of them)."""
        ck = self.checker()
        reach = math.hypot(max(FOOTPRINT.front_m, FOOTPRINT.rear_m), FOOTPRINT.half_width_m)
        poses = np.asarray(poses, float)
        for p0, p1 in zip(poses[:-1], poses[1:], strict=True):
            n = max(1, int(math.ceil(math.hypot(*(p1[:2] - p0[:2])) / step_m)),
                    int(math.ceil(abs(math.remainder(p1[2] - p0[2], 2 * math.pi)) / 0.01)))
            dyaw = math.remainder(p1[2] - p0[2], 2 * math.pi)
            margin = (math.hypot(*(p1[:2] - p0[:2])) + abs(dyaw) * reach) / n
            for k in range(n + 1):
                f = k / n
                if not ck.free((p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1]), p0[2] + f * dyaw), margin):
                    return True
        return len(poses) == 1 and not ck.free(tuple(poses[0]), 0.0)


def run(room, zone, start, explorer_factory, home=None, max_steps=60, heading_bias_per_m=0.0, mast_deg=0.0,
        matcher=None, looks=None, look_every_m=None, return_look_every_m=None,
        mount=None):
    """Drive the explorer to its end in ``room``; returns (explorer, driven path poses, believed-vs-true drift).

    ``matcher`` (a ``standing_match.StandingMatcher``, PR-4c): each look's scans are matched first and the believed
    pose moves to the matched one when the match is taken; ``looks`` (a list) collects each look's (true, believed
    before, believed after, status); ``look_every_m`` cuts a leg longer than it by more than a metre at that length
    to look again (reported ``look``), as the probe's match mode does; ``return_look_every_m`` the same on the way home
    (none: as on the way out). ``mount``: another LiDAR place than the truck's own (``ISAAC_MOUNT``)."""
    ex = explorer_factory(zone, start, home)
    true = tuple(start)
    believed = tuple(start)
    driven, path, legs = 0.0, [true], 0

    def look():
        nonlocal believed
        scans = [room.scan(true, mast_deg=mast_deg, mount=mount)[1:] for _ in range(3)]
        before, status = believed, None
        if matcher is not None:
            m = matcher.look(believed, scans, driven)
            believed, status = m.rear, m.status
            if matcher.lost(driven):
                if ex.mode == "explore":
                    ex.go_home("match_lost", driven_m=driven)
                elif status == "refused":
                    ex.end = "match_lost"  # on the way home: the probe stops here and the operator takes the truck
        if looks is not None:
            looks.append((true, before, believed, status))
        for r, a0, da in scans:
            # the ranges are the true ones; the explorer places them at its believed pose
            ex.observe(laser_pose(believed, mount), r, a0, da, believed, free=status != "refused")

    look()
    for step in range(max_steps):
        if matcher is not None and ex.end is None and matcher.lost(driven):
            look()  # the probe looks again before it decides: sent home lost, it drives nothing on a second refusal
        if ex.end == "match_lost":
            break
        d = ex.decide(believed, now_s=step * 30.0, driven_m=driven)
        if d.kind == "done":
            break
        if d.kind == "wait":
            look()
            continue
        poses = np.asarray(d.plan.poses)
        cum = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])))))
        cut = False
        every = look_every_m if d.kind == "goto" or return_look_every_m is None else return_look_every_m
        if every is not None and cum[-1] > every + 1.0:
            room_ok = ex.room_checker(believed)
            for i in range(int(np.searchsorted(cum, every)), len(poses)):
                if cum[-1] - cum[i] <= 1.0:
                    break
                # a stop with room about it, past twice the spacing with the plan's own clearance, as the probe takes
                if room_ok(poses[i], 0.10 if cum[i] < 2 * every else 0.0):
                    poses, cut = poses[:i + 1], True
                    break
        if matcher is not None:  # ten metres without an accepted match: stop there and look, wherever it stands
            left = matcher.driven_at_accept + matcher.cfg.lost_m - driven
            i = max(1, int(np.searchsorted(cum, left)))
            if i < len(poses) - 1:
                poses, cut = poses[:i + 1], True
        # the truck drives the plan's increments in its own body frame; a heading bias adds bias x |ds| to the true
        # heading at every increment, so the error accumulates over legs (the believed pose follows the plan)
        tp = [true]
        for q0, q1 in zip(poses[:-1], poses[1:], strict=True):
            c0, s0 = math.cos(q0[2]), math.sin(q0[2])
            bx = c0 * (q1[0] - q0[0]) + s0 * (q1[1] - q0[1])
            by = -s0 * (q1[0] - q0[0]) + c0 * (q1[1] - q0[1])
            dyaw = math.remainder(q1[2] - q0[2], 2 * math.pi)
            x, y, yaw = tp[-1]
            c, s_ = math.cos(yaw), math.sin(yaw)
            ds = math.hypot(bx, by)
            tp.append((x + c * bx - s_ * by, y + s_ * bx + c * by, yaw + dyaw + heading_bias_per_m * ds))
        for i, q in enumerate(poses):
            ex.drove(q, max(0, i - 1))  # the plan's point it left last
        seg = float(np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])).sum())
        path.extend(tp[1:])
        driven += seg
        believed = tuple(poses[-1])
        true = tp[-1]
        look()
        legs += 1 if seg > 0 else 0
        ex.report("look" if cut else "arrived", seg)
    return ex, path, legs


def coverage(room, ex, view_m=6.0, sample_m=0.25, headings=8, mast_deg=0.0):
    """Known-free share of the cells a reachable sensor pose sees (plan 6.6's denominator, computed from truth).

    Reachable: rear-axle positions on a ``sample_m`` lattice inside the planner's bounds where the footprint fits the
    truth at one of ``headings`` headings (planner clearance), 8-connected to the start. Seen: truth-free in-zone
    explorer cells a ray cast from such a pose's LiDAR reaches within ``view_m`` before a truth wall."""
    ck = room.checker(bounds=ex.bounds)  # the whole footprint inside the planner's bounds, as a plan needs
    clr = ex.planner.clearance_m
    b = ex.bounds
    xs = np.arange(b.x_min_m, b.x_max_m + 1e-9, sample_m)
    ys = np.arange(b.y_min_m, b.y_max_m + 1e-9, sample_m)
    yaws = [2 * math.pi * k / headings for k in range(headings)]
    fit_yaws = {}
    fits = np.zeros((xs.size, ys.size), bool)
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            fit_yaws[i, j] = [w for w in yaws if ck.free((x, y, w), clr)]
            fits[i, j] = bool(fit_yaws[i, j])
    # seeds: every fitting lattice position within 0.5 m of the real start (which may fall between lattice points)
    gi, gj = np.meshgrid(np.arange(xs.size), np.arange(ys.size), indexing="ij")
    near = np.hypot(xs[gi] - ex.start[0], ys[gj] - ex.start[1]) <= 0.5
    reach = np.zeros_like(fits)
    stack = list(zip(*np.nonzero(near & fits), strict=True))
    while stack:
        i, j = stack.pop()
        if 0 <= i < xs.size and 0 <= j < ys.size and fits[i, j] and not reach[i, j]:
            reach[i, j] = True
            stack += [(i + di, j + dj) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
    m = ex.map
    seen = np.zeros((m.nx, m.ny), bool)
    t = np.arange(1, int(view_m / 0.02)) * 0.02
    a = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    rays = a[np.abs(a) >= math.radians(mast_deg)] if mast_deg > 0 else a  # the test LiDAR's own blind band
    gaps = "fixed-gaps" if bench_lidar.bench_view() == "fixed-gaps" else ""
    rays = rays[np.isfinite(bench_lidar.seen(rays - MOUNT[2], np.ones(rays.size), LIDAR, gaps))]
    poses = [(xs[i], ys[j], w) for i, j in zip(*np.nonzero(reach), strict=True) for w in fit_yaws[i, j]]
    poses.append(tuple(ex.start))  # the real start pose itself
    for x, y, w in poses:  # from the LiDAR of each pose that fits, as Room.scan casts
        _see(room, m, seen, *laser_pose((x, y, w))[:2], w + rays, t)
    truth_free = ~room.blocked(m.cx, m.cy)
    denom = seen & truth_free & m.in_zone
    known = ex.map.states() == 1
    return float((known & denom).sum() / max(1, denom.sum()))


def _see(room, m, seen, lx, ly, angles, t):
    """Mark the explorer cells the rays from (lx, ly) reach before a truth wall."""
    px = lx + np.cos(angles)[:, None] * t[None, :]
    py = ly + np.sin(angles)[:, None] * t[None, :]
    clear = np.cumsum(room.blocked(px, py), axis=1) == 0
    ix, iy = m.cell(px[clear], py[clear])
    ok = (ix >= 0) & (ix < m.nx) & (iy >= 0) & (iy < m.ny)
    seen[ix[ok], iy[ok]] = True
