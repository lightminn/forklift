"""A short arc out of a place where the way is held and none leads round what holds it: shared by driving to a spot on the
map (``survey.goto``) and the operating run's carry and way back (``plan_worker``)."""

from __future__ import annotations

import math

import numpy as np

from forklift_core.planning.geometry import Rectangle
from forklift_core.planning.grid_collision import make_checker
from forklift_core.planning.hybrid_astar import PlanResult

PLATFORM_PAD_M = 0.05  # m a platform drawn on the map is planned larger by: drawn on the plan itself, beside the walls
GENTLE = 0.3  # of the full bend: a move away from what is seen beside the way, where the full one has the nose in the other wall
SHORT_M = (0.4, 0.2)  # the short moves out of a place a way was held at, the longer first: less than a plan's own step
FAR_M = (1.2, 0.8)  # held again and again between walls: so far straight away from there, room for a way that comes some cm aside before them


def short_move(rear, held, tried, grid, footprint, bounds, curvature_inv_m: float, *, clearance_m: float = 0.0, platforms=(),
               clear=None, seen=None, far=False):
    """A short arc from ``rear`` the outline has room for on the map, none of ``tried`` ((gear, turn, length)): what is
    left where the ways planned are all held and there is none round them. ``held``: (gear, turn) of the way held. The
    same gear straight and turned the other way first (what held it was beside, where the nose swings out), then the
    other gear, then the shorter ones. ``(plan, move)`` or None. The map alone says where: the permit judges it on the live scans, as any. It
    ends where a plan can begin (``clearance_m`` round the outline), and touches none of ``platforms`` ([x, y, yaw, depth,
    width, ...]): lower than the LiDAR, and ``round_platforms`` leaves them out beside the truck. ``clear``: more to ask of its
    poses. ``seen``: what held it between walls, (ahead, to the left) of the rear axle: a little bent away from that first, then as
    without. ``far``: none of these, but straight in ``held``'s gear by ``FAR_M``."""
    gear0, turn0 = held
    turns = (0, -turn0, turn0) if turn0 else (0, 1, -1)
    off = None if seen is None else GENTLE * (-1 if seen[0] * seen[1] > 0 else 1)  # going ahead; the other way round going back
    low = [Rectangle(float(p[0]), float(p[1]), float(p[3]) + 2 * PLATFORM_PAD_M, float(p[4]) + 2 * PLATFORM_PAD_M, float(p[2]))
           for p in platforms]
    checker = make_checker(low, footprint, bounds, grid)
    x, y, yaw = (float(v) for v in rear)
    for length in FAR_M if far else SHORT_M:
        for gear in (gear0,) if far else (gear0, -gear0):
            for turn in (0,) if far else turns if off is None else (gear * off, 0, -gear * off, *turns[1:]):
                if (gear, turn, length) in tried:
                    continue
                k, n = turn * float(curvature_inv_m), max(1, math.ceil(length / 0.04))
                along = gear * np.linspace(0.0, length, n + 1)
                mid = k * along / 2
                chord = along * np.sinc(mid / math.pi)
                poses = np.column_stack((x + chord * np.cos(yaw + mid), y + chord * np.sin(yaw + mid), yaw + 2 * mid))
                if (all(checker.free(tuple(q), 0.0) for q in poses[1:]) and checker.free(tuple(poses[-1]), clearance_m)
                        and (clear is None or clear(poses))):
                    return (PlanResult(True, "short_move", poses, np.full(n + 1, gear, np.int8), np.full(n + 1, k), length, 0),
                            (gear, turn, length))
    return None
