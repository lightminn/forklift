"""What stands where the two fork blades will pass: the points of the blades' own height along the adopted path.

In place of C's "four blocked returns in 2 x 2 cm of the opening" (plan docs/plans/2026-12-21-recognition-start-over-refusal.md
2.2): that rule counted the scattered returns at the legs' edges and refused empty pockets. The way is swept along the
path the truck will drive, not straight ahead from where it stood, so an attempt to line up is not refused for the leg
it is about to turn away from. A thing lower than ``LOW_Z_M`` or hidden behind the deck (its parts above the ray past the
deck's lower edge) is not seen, nor one within ``OWN_M`` of the tips where the truck stands."""
from __future__ import annotations

import math

import numpy as np

from forklift_core.perception import fast

# over the frame's own floor: the blades' height (their nominal bottom 2.75 cm: a lower thing passes under them). A plate
# deep in the pocket shows only its lowest centimetres past the deck, and from the truck-day lens height (0.34 m) not
# even those: it is not seen here, nor was it by the dense rule this replaces (Codex round 4, the pairs at 0.34 m)
LOW_Z_M = (0.025, 0.055)
AHEAD_M, HALF_Y_M = 1.60, 0.60  # kept: this far ahead of the lens and to each side of it
POINTS = 16                  # this many in a 2 x 2 cm block stand in the way (empty: 0 in 376 frames)
SAW_POINTS = 100  # the pallet's own legs at the blades' height: a frame with fewer returns there did not see the way
FRAMES = 3                   # ... at one place in this many of the frames at least, and in half of them (``needed``)
BLADE_M = 0.35               # a blade's length behind its tip
# where the truck stands, the blades' own returns: this much beside and ahead of them (the mount's 2 mm along error
# moves the tips' returns forward; a thing a centimetre ahead or beside, which a turn sweeps, is counted -- Codex)
OWN_M = 0.005
STEP_M, CELL_M = 0.01, 0.01
# the nearest surface ahead, a pallet or not (docs/plans/2026-12-23-c-near-read.md 3): over the floor, a pallet's height
TALL_Z_M = (LOW_Z_M[0], 0.15)
AHEAD_X, AHEAD_Y, AHEAD_Y_M = 240, 36, 0.02  # its cells in base_link: 1 cm along from 0, 2 cm across, the axis in the middle
SEEN_SHARE, SEEN_X, SEEN_Y = 0.5, 10, 4  # of the pixels toward the floor must carry a depth, in every 10 x 8 cm of the lane


def low_points(scene) -> np.ndarray:
    """(N, 2) base_link x, y of the returns at the blades' height."""
    k, tf = scene.intrinsics, scene.base_from_optical
    r, t = np.asarray(tf.rotation, float), np.asarray(tf.translation_m, float)
    depth = np.asarray(scene.depth_m, float)
    if (fast_ := fast.kernels()) is not None:
        p = fast_.zone(np.ascontiguousarray(depth), k.fx, k.fy, k.cx, k.cy, np.ascontiguousarray(r), t, 0.0, AHEAD_M, HALF_Y_M, *LOW_Z_M)
    else:
        v, u = np.nonzero(np.isfinite(depth) & (depth > 0))
        z = depth[v, u]
        p = np.column_stack(((u - k.cx) / k.fx * z, (v - k.cy) / k.fy * z, z))
        h = p @ r[2] + t[2]
        p = p[(h > LOW_Z_M[0]) & (h < LOW_Z_M[1])]
    x, y = p @ r[0] + t[0], p @ r[1] + t[1]
    on = (x > t[0]) & (x < t[0] + AHEAD_M) & (np.abs(y - t[1]) < HALF_Y_M)
    return np.column_stack((x[on], y[on])).astype(np.float32)


def ahead_cells(scene) -> np.ndarray:
    """(3, AHEAD_X, AHEAD_Y) counts of the frame's pixels: the returns ``TALL_Z_M`` over the floor by where they are, and
    by where each pixel's ray meets the floor, all of them and those with a depth."""
    k, tf = scene.intrinsics, scene.base_from_optical
    r, t = np.asarray(tf.rotation, np.float32), np.asarray(tf.translation_m, np.float32)
    depth = np.asarray(scene.depth_m, np.float32)
    rows, cols = depth.shape
    a = ((np.arange(cols, dtype=np.float32) - k.cx) / k.fx)[None, :]
    b = ((np.arange(rows, dtype=np.float32) - k.cy) / k.fy)[:, None]
    dx, dy, dz = (r[i, 0] * a + r[i, 1] * b + r[i, 2] for i in range(3))
    has = np.isfinite(depth) & (depth > 0)

    def count(on, reach):
        x, y = t[0] + reach * dx[on], t[1] + reach * dy[on] + AHEAD_Y * AHEAD_Y_M / 2
        at = (x >= 0) & (x < AHEAD_X * CELL_M) & (y >= 0) & (y < AHEAD_Y * AHEAD_Y_M)
        cell = (x[at] / CELL_M).astype(int) * AHEAD_Y + (y[at] / AHEAD_Y_M).astype(int)
        return np.bincount(cell, minlength=AHEAD_X * AHEAD_Y)[:AHEAD_X * AHEAD_Y]

    z = depth[has]
    h = t[2] + z * dz[has]
    tall = has.copy()
    tall[has] = (h > TALL_Z_M[0]) & (h < TALL_Z_M[1])
    down = dz < -1e-3
    both = down & has
    out = np.stack((count(tall, depth[tall]), count(down, -t[2] / dz[down]), count(both, -t[2] / dz[both])))
    return np.minimum(out, 65535).astype(np.uint16).reshape(3, AHEAD_X, AHEAD_Y)


def nearest_ahead(cells, *, tip_x_m: float, to_x_m: float, half_y_m: float) -> tuple:
    """(base_link x of the nearest surface past the tips within ``half_y_m`` of the truck's axis or None, the frames that
    saw the floor or a thing on it everywhere from the tips to ``to_x_m``). ``cells``: each frame's
    ``ahead_cells`` or None. A surface is ``POINTS`` returns in 2 cm along, in ``FRAMES`` frames; fewer than ``FRAMES``
    frames say nothing."""
    first = int(math.ceil((float(tip_x_m) + OWN_M) / CELL_M))
    last = min(AHEAD_X, int(math.ceil(float(to_x_m) / CELL_M)))
    side = min(AHEAD_Y // 2, max(2, int(math.ceil(float(half_y_m) / AHEAD_Y_M - 1e-9))))
    near, saw = [], 0
    for c in cells:
        if c is None:
            continue
        lane = np.asarray(c, int)[:, :, AHEAD_Y // 2 - side:AHEAD_Y // 2 + side]
        if not _seen(lane[1:, first:last]):
            continue
        saw += 1
        tall = lane[0, first:].sum(axis=1)
        thick = np.nonzero(tall[:-1] + tall[1:] >= POINTS)[0]
        if len(thick):
            near.append((first + int(thick[0])) * CELL_M)
    return (sorted(near)[FRAMES - 1] if len(near) >= FRAMES else None), saw


def _seen(rays) -> bool:
    """``rays``: (all, with a depth) of the lane's cells; ``SEEN_X`` x ``SEEN_Y`` of them wherever laid are seen, from where
    the floor comes into the picture: just past the tips it is below its edge, and only what stands some 6 cm high shows
    there. The edge's own rows, thin of depth on the truck, count with the floor behind them."""
    floor = np.nonzero(rays[0].all(axis=1))[0]
    if not len(floor) or rays.shape[1] - floor[0] < SEEN_X:
        return False
    a = np.pad(rays[:, floor[0]:].cumsum(axis=1).cumsum(axis=2), ((0, 0), (1, 0), (1, 0)))
    n, w = SEEN_X, min(SEEN_Y, rays.shape[2])
    every, valid = a[:, n:, w:] - a[:, :-n, w:] - a[:, n:, :-w] + a[:, :-n, :-w]
    return bool(np.all(valid >= SEEN_SHARE * every))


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


def looked(frames) -> int:
    """The frames the camera read the pallet's bottom in at all: the others say nothing of the way."""
    return sum(1 for f in frames if len(f) >= SAW_POINTS)


def needed(looked: int, least: int = FRAMES) -> int:
    """The frames of ``looked`` that must show a thing at one place. A thing lies where it lies in every frame. In the light of
    an evening the camera scattered returns over the empty pockets, 17 to 19 of them in one block of some frames and never
    the same block: at one place 6 in the middle frame, 16 needed (the truck, 2026-12-28 19:06 and 19:20)."""
    return max(int(least), (int(looked) + 1) // 2)


def in_the_way(frames, rears, *, blades, tip_m: float, least: int = FRAMES) -> list:
    """For each of ``frames`` (its low points): how many of them lie in the one 2 x 2 cm block, of what the blades sweep while
    the rear axle goes along ``rears`` ((x, y, yaw), the points' frame), that ``needed`` of the frames fill the most.
    ``blades``: ((y, width), ...) in the truck, ``tip_m``: rear axle to tips. What lies at the blades where the path
    begins is the blades themselves."""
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
    if not len(p):
        return out
    c, s = math.cos(path[-1][2]), math.sin(path[-1][2])
    q = p - path[-1][:2]
    cell = np.floor(np.column_stack((c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1])) / CELL_M).astype(int)
    cell -= cell.min(axis=0) - 1  # the blocks over the first cells' edge too
    grid = np.zeros((len(frames), *(cell.max(axis=0) + 2)), int)
    np.add.at(grid, (of, cell[:, 0], cell[:, 1]), 1)
    block = (grid[:, :-1, :-1] + grid[:, 1:, :-1] + grid[:, :-1, 1:] + grid[:, 1:, 1:]).reshape(len(frames), -1)
    most = np.sort(block, axis=0)[-min(len(frames), needed(looked(frames), least))]
    at = int(np.argmax(most * (int(block.sum(axis=0).max()) + 1) + block.sum(axis=0)))  # where equal: the fuller one
    return [int(n) for n in block[:, at]]


def fullest(frames, rears, *, blades, tip_m: float) -> int:
    """The returns in the fullest block of any one frame: what asks for another look."""
    return max((in_the_way([f], rears, blades=blades, tip_m=tip_m)[0] for f in frames), default=0)


def judge(counts, *, seen: int, looked: int | None = None, frames: int = FRAMES) -> dict:
    """``counts``: ``in_the_way`` of each frame; ``seen``: the frames that saw into the pockets; ``looked``: that of the
    frames (all of them, if not given). ``why``: ``blade_way_blocked`` when ``needed`` of the ``looked`` have ``POINTS``
    (``frames`` at least); ``warning``:
    ``blade_way_unseen`` when too few saw the way to call it clear."""
    over = sum(1 for n in counts if n >= POINTS)
    blocked = over >= needed(len(counts) if looked is None else looked, frames)
    return {"points": [int(n) for n in counts], "over": over, "seen": int(seen),
            "why": "blade_way_blocked" if blocked else None,
            "warning": "blade_way_unseen" if not blocked and seen < frames else None}


__all__ = ["FRAMES", "LOW_Z_M", "POINTS", "SAW_POINTS", "ahead_cells", "fullest", "in_the_way", "judge", "looked", "low_points", "moved",
           "nearest_ahead", "needed"]
