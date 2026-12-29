"""The depth of a pallet on a platform, seen with the forks raised to the platform's surface, as if it stood on the floor.

The camera rises with the forks, so with them at the surface the pallet lies in the picture as one on the floor does with
them down. What differs is the ground before and beside the platform: it lies lower, and the readers want a floor there
(``fit:no_local_floor``; from 1 m away they took the room's own floor for the pallet's). Here every ray that ends lower than
the surface ends on the surface instead. Real frames of the pallet with the ground round it lowered by 4 to 18 cm read as
the frames themselves do, down to a platform that ends at the pallet's face, with the level up to 8 mm off (2026-12-25)."""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass

import numpy as np

from forklift_core.perception.floor_refit import TILT_MAX_DEG

LOWER_M = 0.004  # so far under the surface a point is not the surface's any more: an edge left standing is no floor either
ZONE_X_M, ZONE_HALF_Y_M = (0.15, 2.2), 0.8  # ahead of the lens, to each side
NEAR_M, NEAR_SHARE, NEAR_MOST_M = 0.012, 0.15, 0.04  # how far off the surface the forks may stand, driven there by time: and so much of the way up
# the platform's height as drawn, off by this. With its top and the floor both seen the step is any over STEP_LEAST_M: the floor's own
# unevenness, 5 to 6.5 mm, was a 3 cm board and the room under it with the forks down before it (2026-12-29; none lower than 2 cm is
# drawn). With one layer alone nothing tells which of the two it is but the height: off by no more than ROOM_SHARE of it
ROOM_OFF_M, STEP_LEAST_M, ROOM_SHARE = 0.025, 0.012, 0.3
BIN_M, FEW, TRIALS, SAMPLE = 0.002, 0.02, 300, 8000  # FEW: of the points looked at, on a layer that is one
SHARP = 2.0  # the surface's layer holds so many times what the layers just over it do: a pallet's upright faces fill all alike
UNDER_M, UNDER_SHARE = 0.012, 0.03  # nothing lies under the room's floor


@dataclass(frozen=True)
class Level:
    lens_m: float  # the lens over the surface
    surface: bool  # seen; else from the room's floor (``room``) or as it was to be
    room: bool
    room_m: float | None = None  # the lens over the room's floor


def _layers(under, lens, on_m, near):
    """(the two layers' counts together, surface m or None, room m or None) of the distances under the lens along one normal."""
    lo = lens - near - 8 * BIN_M
    bins = math.ceil((on_m + ROOM_OFF_M + 2 * near + 16 * BIN_M) / BIN_M)
    n = np.bincount(np.clip(((under - lo) / BIN_M).astype(int), -1, bins) + 1, minlength=bins + 2)
    beyond, n = int(n[-1]), n[1:-1]
    layer = np.convolve(n, np.ones(3), mode="same")
    total, few = len(under), FEW * len(under)
    below = beyond + np.concatenate((np.cumsum(n[::-1])[::-1], [0]))  # at this bin and under it
    at = lambda m: int(round((m - lo) / BIN_M))  # noqa: E731
    s0, s1 = at(lens - near), at(lens + near)
    real = np.array([layer[b] >= few and layer[b] >= SHARP * layer[b - 6:b - 3].mean() for b in range(s0, s1)])
    best = (0.0, None, None)
    for b in [None, *(s0 + np.flatnonzero(real))]:
        first = lens - near if b is None else lo + b * BIN_M
        last = lens + near if b is None else first
        off = min(ROOM_OFF_M, ROOM_SHARE * on_m) if b is None else ROOM_OFF_M
        r0, r1 = max(at(first + on_m - off), 0 if b is None else b + round(STEP_LEAST_M / BIN_M)), min(at(last + on_m + off), bins)
        room, c = None, 0.0
        if r1 > r0:
            r = r0 + int(np.argmax(layer[r0:r1]))
            if layer[r] >= few and below[min(r + round(UNDER_M / BIN_M), bins)] < UNDER_SHARE * total:
                room, c = lo + (r + 0.5) * BIN_M, float(layer[r])
        c += 0.0 if b is None else float(layer[b])
        if c > best[0]:
            best = c, None if b is None else lo + (b + 0.5) * BIN_M, room
    return best


def _level(q, up, lens, on_m):
    """(normal, surface m, room m) the most of ``q`` lies level by; None: neither is seen."""
    rng = np.random.default_rng(0)
    q = q[rng.choice(len(q), SAMPLE, replace=False)] if len(q) > SAMPLE else q
    near = min(NEAR_MOST_M, NEAR_M + NEAR_SHARE * on_m)
    tri = q[rng.integers(0, len(q), (TRIALS, 3))]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    size = np.linalg.norm(n, axis=1)
    n = n[size > 1e-6] / size[size > 1e-6, None]
    n *= np.where(n @ up > 0, 1.0, -1.0)[:, None]
    best = 0.0, None, None
    for a in (up, *n[n @ up > math.cos(math.radians(TILT_MAX_DEG))]):
        got = _layers(-(q @ a), lens, on_m, near)
        if got[0] > best[0]:
            best, keep = got, a
    if best[0] == 0.0:
        return None
    for _ in range(3):  # both layers fitted with one normal
        under = -(q @ keep)
        parts = [q[np.abs(under - m) < 2 * BIN_M] for m in best[1:] if m is not None]
        d = np.concatenate([x - x.mean(axis=0) for x in parts])
        a = np.linalg.eigh(d.T @ d)[1][:, 0]
        a = a if a @ up > 0 else -a
        got = _layers(-(q @ a), lens, on_m, near)
        if got[0] <= best[0]:
            break
        best, keep = got, a
    under = -(q @ keep)
    surface, room = (None if m is None else float(np.median(under[np.abs(under - m) < 2 * BIN_M])) for m in best[1:])
    return keep, surface, None if surface is not None and room is not None and room - surface < STEP_LEAST_M else room


def raised(scene, on_m: float, lens_m: float) -> tuple:
    """(``scene`` with a floor at the platform's surface, Level). ``on_m``: the surface over the room's floor; ``lens_m``: the
    lens over the surface with the forks right on it. Deterministic."""
    tf, k = scene.base_from_optical, scene.intrinsics
    rot, t = np.asarray(tf.rotation, float), np.asarray(tf.translation_m, float)
    depth = np.asarray(scene.depth_m, float)
    rows, cols = depth.shape
    v, u = np.mgrid[:rows, :cols]
    ray = np.stack(((u - k.cx) / k.fx, (v - k.cy) / k.fy, np.ones_like(depth)), axis=-1)
    good = np.isfinite(depth) & (depth > 0)
    p = ray[good] * depth[good][:, None]
    b = p @ rot.T
    p = p[(b[:, 0] > ZONE_X_M[0]) & (b[:, 0] < ZONE_X_M[1]) & (np.abs(b[:, 1]) < ZONE_HALF_Y_M)]
    up, height, surface, room = rot[2], lens_m, None, None
    if len(p) >= 400 and (got := _level(p, up, lens_m, on_m)) is not None:
        up, surface, room = got
        height = surface if surface is not None else room - on_m
    fall = ray @ up  # the way down along each ray is negative
    with np.errstate(divide="ignore", invalid="ignore"):
        on = np.where(fall < 0, -height / fall, np.nan)
        lower = good & (fall * depth + height < -LOWER_M) & (on > 0) & (on < depth)
    fwd = rot[0] - (rot[0] @ up) * up  # the heading kept
    fwd /= np.linalg.norm(fwd)
    new = dataclasses.replace(tf, rotation=np.stack((fwd, np.cross(up, fwd), up)), translation_m=np.array([t[0], t[1], height]))
    return (dataclasses.replace(scene, depth_m=np.where(lower, on, depth), base_from_optical=new),
            Level(height, surface is not None, room is not None, room))


__all__ = ["Level", "raised"]
