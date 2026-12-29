"""Lining up with a pallet by short strokes, forward and back in turn, where there is no room for a planned way: across an aisle
hardly longer than the truck, or between a trailer's walls. The fewest strokes after which the straight way in has its room.
Plan: docs/plans/2026-12-27-scaled-aisle-trailer.md §5."""
from __future__ import annotations

import math
import time

import numpy as np

LEAST_M, MOST_M, STEP_M = 0.08, 0.60, 0.04  # a stroke's length: from, to, by
AHEAD_M = 0.06  # the tips keep off the face meanwhile
ENDS_M = (0.15, 0.40)  # the tips before the face at the end: read well from there, and the way in begins there
ENOUGH_M = 0.032  # beside the blades straight in, of the 45 mm of a pallet met in its middle: the next look has its own error
BETTER_M = 0.010  # a way that does not get so far is taken all the same if it leaves this much more than now
STROKES = 12
KEPT = 60000  # poses carried on to the next stroke at most
CELL = (0.02, 0.003, math.radians(0.3))  # two poses in one are one
SAMPLE_M = 0.02
AISLE, BESIDE = {"half_m": 0.36, "clear_m": 0.04}, {"half_m": 0.33, "clear_m": 0.02}  # turning in an aisle; along a wall the wheels stay
# near straight: the body's own 0.63 m, not the tyres turned to their end


def _on(p, d, k):
    """Poses ``p`` (n, 3) after ``d`` m (signed) along the curvature ``k``."""
    turn = p[:, 2] + k * d
    mid = p[:, 2] + k * d / 2
    s = np.sinc(k * d / 2 / np.pi)  # the chord of the arc
    return np.column_stack((p[:, 0] + d * s * np.cos(mid), p[:, 1] + d * s * np.sin(mid), turn))


def _gap(p, shape):
    off = p[:, 1] - p[:, 0] * np.tan(p[:, 2])
    return shape.side_room - np.abs(off) - np.tan(np.abs(p[:, 2])) * shape.insert


def _past(q, corners, sides, clear_m):
    """How far the worst corner of the poses ``q`` is past ``clear_m`` before a wall beside it; at most 0: there is room."""
    c, s = np.cos(q[:, 2]), np.sin(q[:, 2])
    out = np.full(len(q), -np.inf)
    for u, v in corners:
        y = q[:, 1] + s * u + c * v
        out = np.maximum(out, np.maximum(y - (sides[0] - clear_m), -y - (sides[1] - clear_m)))
    return out


def _corners(shape, half_m, rear_m):
    return [(shape.axle_tip, half_m), (shape.axle_tip, -half_m), (-rear_m, half_m), (-rear_m, -half_m)]


def keeps_between(way, shape, *, sides, half_m: float = 0.36, rear_m: float = 0.17, clear_m: float = 0.04) -> bool:
    """Whether the poses ``way`` stay off the walls beside it as ``line_up`` does, or come no nearer than the first of them is."""
    past = _past(np.asarray(way, float), _corners(shape, half_m, rear_m), sides, clear_m)
    return bool(np.all(past <= max(0.0, float(past[0])) + 1e-9))


def line_up(p, k: float, shape, *, back_m: float, sides=(1.5, 1.5), half_m: float = 0.36, rear_m: float = 0.17, clear_m: float = 0.04,
            plan_s: float = 6.0):
    """(poses, directions, curvatures) as ``pallet_align.plan_to_stand``'s from the pose ``p`` of the pallet's frame, or "no_path:strokes".
    ``back_m``: from the face to what stands behind the truck; ``sides``: from the pallet's middle line to a wall, left and right."""
    corners = _corners(shape, half_m, rear_m)

    def over(q):
        """How far the worst corner is past what it keeps to; at most 0: there is room."""
        c, s = np.cos(q[:, 2]), np.sin(q[:, 2])
        out = _past(q, corners, sides, clear_m)
        for u, v in corners:
            x = q[:, 0] + c * u - s * v
            out = np.maximum(out, np.maximum(x + AHEAD_M, -x - (back_m - clear_m)))
        return out

    until, start = time.monotonic() + plan_s, np.array([p], dtype=float)
    allowed = max(0.0, float(over(start)[0]))  # it stands nearer already: no nearer than that
    lengths = np.arange(LEAST_M, MOST_M + 1e-9, STEP_M)
    now_gap = float(_gap(start, shape)[0])
    layers, best = [], (now_gap + BETTER_M, None)  # (poses, gear, parent, length, curvature)
    at, gear, seen = np.vstack((start, start)), np.array([1, -1]), np.empty(0, dtype=np.int64)
    for n in range(STROKES):
        new = []
        for k_ in (0.0, k, -k, k / 2, -k / 2):
            free = np.ones(len(at), dtype=bool)
            for m in lengths:
                for part in (m - STEP_M / 2, m) if m > LEAST_M else (m / 2, m):
                    q = _on(at, gear * part, k_)
                    free &= over(q) <= allowed + 1e-9
                if not free.any():
                    break
                i = np.flatnonzero(free)
                new.append((q[i], -gear[i], i, np.full(len(i), m), np.full(len(i), k_)))
        if not new:
            break
        poses, gears, parent, length, bend = (np.concatenate(v) for v in zip(*new, strict=True))
        tip, gap = -(poses[:, 0] + shape.axle_tip * np.cos(poses[:, 2])), _gap(poses, shape)
        layers.append((parent, length, bend, -gears))
        ends = np.flatnonzero((tip >= ENDS_M[0]) & (tip <= ENDS_M[1]))
        if len(ends):
            i = ends[np.argmax(gap[ends])]
            if gap[i] > best[0] + (0.002 * n if best[1] is not None else 0.0) or best[1] is None and gap[i] >= ENOUGH_M:  # in line, but the tips too far or near
                best = (float(gap[i]), (n, i))
            if gap[i] >= ENOUGH_M or time.monotonic() > until:
                break
        if time.monotonic() > until:
            break
        keys = np.floor(poses / CELL).astype(np.int64) + 4096
        keys = ((keys[:, 0] << 26 | keys[:, 1] << 13 | keys[:, 2]) << 1) | (gears > 0)
        _, one = np.unique(keys, return_index=True)
        one = one[~np.isin(keys[one], seen)]
        if len(one) > KEPT:
            one = one[np.argsort(-gap[one], kind="stable")[:KEPT]]
        if not len(one):
            break
        seen = np.concatenate((seen, keys[one]))
        layers.append(one)
        at, gear = poses[one], gears[one]
    if best[1] is None:
        return "no_path:strokes"
    n, i = best[1]
    strokes = []
    while True:
        parent, length, bend, went = layers[2 * n]
        strokes.append((float(length[i]) * int(went[i]), float(bend[i])))
        i = parent[i]
        if n == 0:
            break
        n -= 1
        i = layers[2 * n + 1][i]
    poses, gears, bends = [tuple(float(v) for v in p)], [], []
    for d, k_ in reversed(strokes):
        from_, m = np.array([poses[-1]]), max(1, int(round(abs(d) / SAMPLE_M)))
        poses += [tuple(_on(from_, d * j / m, k_)[0]) for j in range(1, m + 1)]
        gears += [1 if d > 0 else -1] * m
        bends += [k_] * m
    return np.array(poses), np.array(gears[:1] + gears, dtype=np.int8), np.array(bends[:1] + bends)


__all__ = ["AISLE", "BESIDE", "line_up"]
