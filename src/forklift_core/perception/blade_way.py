"""What stands where the two fork blades will pass: the points of the blades' own height along the adopted path.

In place of C's "four blocked returns in 2 x 2 cm of the opening" (plan docs/plans/2026-12-21-recognition-start-over-refusal.md
2.2): that rule counted the scattered returns at the legs' edges and refused empty pockets. The way is swept along the
path the truck will drive, not straight ahead from where it stood, so an attempt to line up is not refused for the leg
it is about to turn away from. A thing lower than ``LOW_Z_M`` or hidden behind the deck (its parts above the ray past the
deck's lower edge) is not seen, nor one within ``OWN_M`` of the tips where the truck stands."""
from __future__ import annotations

import math

import numpy as np

# over the frame's own floor: the blades' height (their nominal bottom 2.75 cm: a lower thing passes under them). A plate
# deep in the pocket shows only its lowest centimetres past the deck, and from the truck-day lens height (0.34 m) not
# even those: it is not seen here, nor was it by the dense rule this replaces (Codex round 4, the pairs at 0.34 m)
LOW_Z_M = (0.025, 0.055)
AHEAD_M, HALF_Y_M = 1.60, 0.60  # kept: this far ahead of the lens and to each side of it
POINTS = 16                  # this many in a 2 x 2 cm block stand in the way (empty: 0 in 376 frames)
FRAMES = 3                   # ... in this many of the frames
BLADE_M = 0.35               # a blade's length behind its tip
# where the truck stands, the blades' own returns: this much beside and ahead of them (the mount's 2 mm along error
# moves the tips' returns forward; a thing a centimetre ahead or beside, which a turn sweeps, is counted -- Codex)
OWN_M = 0.005
STEP_M, CELL_M = 0.01, 0.01


def low_points(scene) -> np.ndarray:
    """(N, 2) base_link x, y of the returns at the blades' height."""
    k, tf = scene.intrinsics, scene.base_from_optical
    r, t = np.asarray(tf.rotation, float), np.asarray(tf.translation_m, float)
    depth = np.asarray(scene.depth_m, float)
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0))
    z = depth[v, u]
    p = np.column_stack(((u - k.cx) / k.fx * z, (v - k.cy) / k.fy * z, z))
    h = p @ r[2] + t[2]
    p = p[(h > LOW_Z_M[0]) & (h < LOW_Z_M[1])]
    x, y = p @ r[0] + t[0], p @ r[1] + t[1]
    on = (x > t[0]) & (x < t[0] + AHEAD_M) & (np.abs(y - t[1]) < HALF_Y_M)
    return np.column_stack((x[on], y[on])).astype(np.float32)


def moved(points, pose) -> np.ndarray:
    """``points`` in the frame where ``pose`` is their frame's origin."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    p = np.asarray(points, float)
    return np.column_stack((pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1]))


def _fine(poses) -> np.ndarray:
    """The path at most ``STEP_M`` apart at the tips (a turn moves them more than the axle)."""
    q = np.asarray(poses, float).reshape(-1, 3)
    if len(q) < 2:
        return q
    yaw = np.unwrap(q[:, 2])
    move = np.hypot(*np.diff(q[:, :2], axis=0).T) + 1.5 * np.abs(np.diff(yaw))
    at = np.concatenate(([0.0], np.cumsum(move)))
    s = np.linspace(0.0, at[-1], max(2, int(math.ceil(at[-1] / STEP_M)) + 1))
    return np.column_stack((np.interp(s, at, q[:, 0]), np.interp(s, at, q[:, 1]), np.interp(s, at, yaw)))


def in_the_way(frames, rears, *, blades, tip_m: float) -> list:
    """For each of ``frames`` (its low points): the most of them in one 2 x 2 cm block of what the blades sweep while
    the rear axle goes along ``rears`` ((x, y, yaw), the points' frame). ``blades``: ((y, width), ...) in the truck,
    ``tip_m``: rear axle to tips. What lies at the blades where the path begins is the blades themselves."""
    frames = [np.asarray(f, float).reshape(-1, 2) for f in frames]
    out, path = [0] * len(frames), _fine(rears)
    if not frames or not len(path):
        return out
    p = np.concatenate(frames)
    of = np.repeat(np.arange(len(frames)), [len(f) for f in frames])
    tips = path[:, :2] + tip_m * np.column_stack((np.cos(path[:, 2]), np.sin(path[:, 2])))
    reach = BLADE_M + max(abs(at) + width for at, width in blades)
    near = np.all((p > tips.min(axis=0) - reach) & (p < tips.max(axis=0) + reach), axis=1)
    p, of = p[near], of[near]

    def truck(pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = p[:, 0] - pose[0], p[:, 1] - pose[1]
        return c * dx + s * dy, -s * dx + c * dy

    x, y = truck(path[0])
    own = np.zeros(len(p), bool)
    for at, width in blades:
        own |= (x < tip_m + OWN_M) & (np.abs(y - at) < width / 2 + OWN_M)
    p, of = p[~own], of[~own]
    hit = np.zeros(len(p), bool)
    for pose in path[1:]:
        x, y = truck(pose)
        under = (x > tip_m - BLADE_M) & (x < tip_m)
        for at, width in blades:
            hit |= under & (np.abs(y - at) < width / 2)
    p, of = p[hit], of[hit]
    c, s = math.cos(path[-1][2]), math.sin(path[-1][2])
    for k in np.unique(of):
        q = p[of == k] - path[-1][:2]
        cell = np.floor(np.column_stack((c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1])) / CELL_M).astype(int)
        cell -= cell.min(axis=0)
        grid = np.zeros(cell.max(axis=0) + 2, int)
        np.add.at(grid, (cell[:, 0], cell[:, 1]), 1)
        out[k] = int((grid[:-1, :-1] + grid[1:, :-1] + grid[:-1, 1:] + grid[1:, 1:]).max())
    return out


def judge(counts, *, seen: int, frames: int = FRAMES) -> dict:
    """``counts``: ``in_the_way`` of each frame; ``seen``: the frames that saw into the pockets. ``why``:
    ``blade_way_blocked`` when ``frames`` of them have ``POINTS``; ``warning``: ``blade_way_unseen`` when too few
    saw the way to call it clear."""
    over = sum(1 for n in counts if n >= POINTS)
    blocked = over >= frames
    return {"points": [int(n) for n in counts], "over": over, "seen": int(seen),
            "why": "blade_way_blocked" if blocked else None,
            "warning": "blade_way_unseen" if not blocked and seen < frames else None}


__all__ = ["FRAMES", "LOW_Z_M", "POINTS", "in_the_way", "judge", "low_points", "moved"]
