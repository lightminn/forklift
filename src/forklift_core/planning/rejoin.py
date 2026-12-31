"""What is left of a way, joined again from beside it (docs/plans/2026-12-31-rejoin-the-way.md).

In a narrow aisle the truck misses the place where it changes gear by a few cm, and a whole new search from there takes a minute or
more, where the rest of the way it had is still good. One Reeds-Shepp curve brings it back on that way, and the rest is driven.
Nothing here is nearer to anything than the clearance asked for.
"""
from __future__ import annotations

import time

import numpy as np

from forklift_core.planning import hybrid_astar as ha
from forklift_core.planning.reeds_shepp import reeds_shepp_words

STEP_M = 0.02
STROKE_LEAST_M = 0.10  # a shorter one the truck does not drive well: its wheels turn from 5 cm/s on and stand a few mm short
AHEAD_M = 3.0  # the way is met so far ahead at most
APART_M = 0.10  # between two places tried
LONGER_M = 1.5  # the curve may be so much longer than the piece of the way it stands for
CHANGE_M = 0.5  # what a gear change counts for, in metres driven: it stands there and turns the wheels
SOFT = 0.6  # of the curvature: tried too, where there is room for it the steering jumps less
MOST_S = 2.0


def strokes_m(poses, directions) -> list[float]:
    """How long the way goes in one gear, each time."""
    steps, out, gear = np.hypot(*np.diff(np.asarray(poses, float)[:, :2], axis=0).T), [], 0
    for d, m in zip(np.asarray(directions)[1:], steps):
        if d != gear:
            out.append(0.0)
            gear = d
        out[-1] += float(m)
    return out


def _drawn(start, word, curvature: float):
    """The word's samples after the start: poses, directions, curvatures."""
    at, poses, directions, curvatures = start, [], [], []
    for turn, gear, length in word:
        if length < 1e-9:
            continue
        n, k = max(1, int(np.ceil(length / STEP_M - 1e-9))), turn * curvature
        for i in range(n):
            poses.append(ha._advance(at, gear * length * (i + 1) / n, k))  # noqa: SLF001
        directions += [gear] * n
        curvatures += [k] * n
        at = poses[-1]
    return poses, directions, curvatures


def join(start, way, free, straight_m: float, clearance_m: float, curvature_inv_m: float, *, radius_m: float = 1.34, until=None):
    """The way from ``start`` back on ``way`` (what is left of it: poses, directions, curvatures) and on along it to its end; None:
    there is none. ``free(pose, margin_m)`` for all but its last ``straight_m``, which the asker judges and which is not met half way."""
    until = min(time.monotonic() + MOST_S, np.inf if until is None else until)
    poses, directions, curvatures = (np.asarray(v) for v in way)
    n = len(poses)
    if n < 2:
        return None
    at = (float(start.x_m), float(start.y_m), float(start.yaw_rad))
    steps = np.hypot(*np.diff(poses[:, :2], axis=0).T)
    along = np.r_[0.0, np.cumsum(steps)]
    last = int(np.searchsorted(along, along[-1] - straight_m - 1e-6))  # where the straight at the end begins
    if last < 1 or np.any(directions[last + 1:] < 0) or np.any(np.abs(curvatures[last + 1:]) > 1e-6):
        return None  # in it already, or not the straight that was judged

    def margin(ds: float, k: float) -> float:
        return ha.sweep_margin_m(clearance_m, ds, radius_m, k)
    first = last  # the way is free from here on
    while first > 0:
        a, d, k, ds = tuple(map(float, poses[first - 1])), int(directions[first]), float(curvatures[first]), float(steps[first - 1])
        if not free(ha._advance(a, d * ds / 2, k), margin(ds, k)):  # noqa: SLF001
            break
        first -= 1
    tries, met = [], -np.inf
    for j in range(max(first, 1), last + 1):  # a gear change is a place of its own
        turns = j < n - 1 and directions[j + 1] != directions[j]
        if along[j] > AHEAD_M or time.monotonic() >= until:
            break
        if along[j] - met < APART_M - 1e-6 and not turns:
            continue
        met = along[j]
        goal = tuple(map(float, poses[j]))
        rest = float(along[-1] - along[j]) + CHANGE_M * float(np.sum(directions[j + 1:-1] != directions[j + 2:]))
        for soft in (1.0, SOFT):
            k = curvature_inv_m * soft
            for word in reeds_shepp_words(at, goal, k):
                word = tuple(s for s in word if s[2] > 1e-6)
                length = sum(s[2] for s in word)
                if length > along[j] + LONGER_M:
                    break
                gears = [s[1] for s in word] + ([int(directions[j + 1])] if j < n - 1 else [])
                cost = length + rest + CHANGE_M * sum(a != b for a, b in zip(gears, gears[1:]))
                tries.append((cost, len(tries), j, k, word))
    tries.sort()
    for _, _, j, k, word in tries:
        if time.monotonic() >= until:
            return None
        new, gear, bent = _drawn(at, word, k)
        if new:
            if np.hypot(new[-1][0] - poses[j][0], new[-1][1] - poses[j][1]) > 1e-6 or abs(ha._wrap(new[-1][2] - float(poses[j][2]))) > 1e-6:  # noqa: SLF001
                continue
            new[-1] = tuple(map(float, poses[j]))
        whole = (np.array([at, *new, *map(tuple, poses[j + 1:])], float),
                 np.array([0, *gear, *directions[j + 1:]], np.int8), np.array([0.0, *bent, *curvatures[j + 1:]], float))
        if len(whole[0]) < 2:
            continue
        runs, of_new = strokes_m(whole[0], whole[1]), 1 + sum(a != b for a, b in zip(gear, gear[1:])) if gear else 0
        if gear and j < n - 1 and directions[j + 1] != gear[-1] and directions[j + 1] == directions[j]:
            of_new += 1  # what is left of the stroke it is met in, cut short here (Codex q115)
        if any(m < STROKE_LEAST_M for m in runs[:of_new]):
            continue
        went, clear = at, True
        for p, g, b in zip(new, gear, bent):
            ds = float(np.hypot(p[0] - went[0], p[1] - went[1]))
            if not free(ha._advance(went, g * ds / 2, b), margin(ds, b)):  # noqa: SLF001
                clear = False
                break
            went = p
        if not clear:
            continue
        whole[1][0], whole[2][0] = whole[1][1], whole[2][1]
        length = float(np.hypot(*np.diff(whole[0][:, :2], axis=0).T).sum())
        return ha.PlanResult(True, "rejoined", *whole, length, 0)
    return None
