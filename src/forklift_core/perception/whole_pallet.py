"""The bundled pallet found by its whole shape: the pose whose drawn picture lies best on one depth frame.

``bundled_recognition.fit_layered_front`` reads the front by its 2 cm deck edge and three legs, each by its own depth. On
the truck that edge waves by 6 mm and its left end stands 5-8 mm near (2026-12-28), so the heading swung with every frame
and past 0.9 m next to no frame read at all. Here every ray over the pallet counts at once: the deck's top and outline, the
legs, and what is seen through the openings and past the sides. Meant for the median of a few frames of a standing look
(``fused``); it says where the pallet would stand, and ``bundled_evidence`` whether one stands there."""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from forklift_core.perception import fast
from forklift_core.perception.bundled_pallet import BundledPalletSpec, bundled_boxes

AROUND_M = 0.08      # the rays over the pallet's footprint, larger by this all round
CAP_M = 0.03         # a ray further off the drawing than this says only that it is off
COARSE_M, COARSE_DEG, COARSE_CAP_M = 0.06, 8.0, 0.08
COARSE_RAYS, RAYS, SEEDS = 700, 5000, 3
OTHER, CLEAR_M = 1.3, 0.20  # another place: so much further off at most, its middle so far from the best one's
FAR_M = 9.0


def fused(depths) -> np.ndarray:
    """Frames of one standing look as one (metres, NaN where nothing): each pixel's median over the frames that measured
    it, at least half of them."""
    z = np.stack([np.asarray(d, np.float32) for d in depths])
    if len(z) == 1:
        return z[0]
    z = np.where(np.isfinite(z) & (z > 0), z, np.inf)
    n = np.isfinite(z).sum(axis=0)
    if len(z) == 3:
        a, b = np.minimum(z[0], z[1]), np.maximum(z[0], z[1])
        c = np.minimum(b, z[2])
        z = np.stack((np.minimum(a, c), np.maximum(a, c), np.maximum(b, z[2])))
    else:
        z.sort(axis=0)  # the unmeasured last
    lo, hi = np.maximum(n - 1, 0) // 2, n // 2
    hi = np.minimum(hi, np.maximum(n - 1, 0))
    mid = (np.take_along_axis(z, lo[None], 0)[0] + np.take_along_axis(z, hi[None], 0)[0]) / 2.0
    return np.where(2 * n >= len(z), mid, np.nan)


def one_scene(scenes):
    """The last of a standing look's scenes with all their depths in it (``fused``)."""
    return replace(scenes[-1], depth_m=fused([s.depth_m for s in scenes]))


class _Drawing:
    """The pallet on a level floor drawn along given rays: how far off the depth is, by the pose of its middle."""

    def __init__(self, spec: BundledPalletSpec, origin, rays, depth):
        self.o, self.d, self.z = np.asarray(origin, float), rays, depth
        boxes = [(np.asarray(b.centre_m, float), np.asarray(b.size_m, float) / 2) for b in bundled_boxes(spec)]
        self.lo, self.hi = [c - h for c, h in boxes], [c + h for c, h in boxes]
        with np.errstate(divide="ignore"):
            floor = np.where(rays[:, 2] < 0, -self.o[2] / rays[:, 2], FAR_M)
            self.up = 1.0 / rays[:, 2]
        self.floor = np.minimum(floor, FAR_M)
        self.fast = None
        self.kernels = fast.kernels()
        if self.kernels is not None:
            self.fast = (*(np.ascontiguousarray(v, float) for v in (self.d, self.up, self.floor, self.z)),
                         np.array([np.min(self.lo, axis=0), *self.lo]), np.array([np.max(self.hi, axis=0), *self.hi]))
            self.out = np.empty(len(self.z))

    def off(self, pose, cap: float) -> float:
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy = c * (self.o[0] - x) + s * (self.o[1] - y), -s * (self.o[0] - x) + c * (self.o[1] - y)
        if self.fast is not None:
            self.kernels.off(*self.fast, ox, oy, self.o[2], c, s, cap, self.out)
            return float(self.out.mean() / cap)
        with np.errstate(divide="ignore", invalid="ignore"):
            ix, iy = 1.0 / (c * self.d[:, 0] + s * self.d[:, 1]), 1.0 / (-s * self.d[:, 0] + c * self.d[:, 1])
        t = self.floor
        for lo, hi in zip(self.lo, self.hi):
            a, b = (lo[0] - ox) * ix, (hi[0] - ox) * ix
            enter, leave = np.minimum(a, b), np.maximum(a, b)
            for q0, q1, inv in (((lo[1] - oy), (hi[1] - oy), iy), ((lo[2] - self.o[2]), (hi[2] - self.o[2]), self.up)):
                a, b = q0 * inv, q1 * inv
                enter, leave = np.maximum(enter, np.minimum(a, b)), np.minimum(leave, np.maximum(a, b))
            t = np.where((enter <= leave) & (enter > 0) & (enter < t), enter, t)
        return float(np.minimum(np.abs(self.z - t), cap).mean() / cap)


def _descend(cost, pose, steps, limit: int = 60):
    """Nelder and Mead's downhill simplex over (x, y, yaw), until it is a third of a millimetre and 0.03 deg small."""
    at = [np.asarray(pose, float)] + [np.asarray(pose, float) + np.eye(3)[i] * steps[i] for i in range(3)]
    val, n = [cost(p) for p in at], 4
    while n < limit:
        order = np.argsort(val, kind="stable")
        at, val = [at[i] for i in order], [val[i] for i in order]
        if max(np.abs((at[3] - at[0]) / (3e-4, 3e-4, 5e-4))) < 1.0:
            break
        mid = (at[0] + at[1] + at[2]) / 3
        p = 2 * mid - at[3]
        v, n = cost(p), n + 1
        if v < val[0]:
            q = 3 * mid - 2 * at[3]
            w, n = cost(q), n + 1
            at[3], val[3] = (q, w) if w < v else (p, v)
        elif v < val[2]:
            at[3], val[3] = p, v
        else:
            q = (mid + (p if v < val[3] else at[3])) / 2
            w, n = cost(q), n + 1
            if w < min(v, val[3]):
                at[3], val[3] = q, w
            else:
                for i in (1, 2, 3):
                    at[i] = (at[0] + at[i]) / 2
                    val[i] = cost(at[i])
                n += 3
    best = int(np.argmin(val))
    return at[best], val[best]


def _rays(scene, over, spec, half_m: float, turned: float, most: int):
    """(rays, depths) of about ``most`` measured pixels passing over the ground within ``half_m`` of the pallet at ``over``,
    ``turned`` either way."""
    k, tf = scene.intrinsics, scene.base_from_optical
    rot, t = np.asarray(tf.rotation, float), np.asarray(tf.translation_m, float)
    x, y, yaw = over
    a, b = spec.deck_depth_m / 2, spec.deck_width_m / 2
    s = math.sin(min(turned, math.pi / 2))
    a, b = a + b * s + half_m, b + a * s + half_m
    c, s = math.cos(yaw), math.sin(yaw)
    pic = []
    for u_ in np.linspace(-a, a, 5):
        for v_ in np.linspace(-b, b, 5):
            for h in (0.0, spec.overall_height_m):
                p = (np.array([x + c * u_ - s * v_, y + s * u_ + c * v_, h]) - t) @ rot
                if p[2] > 0.05:
                    pic.append((k.fx * p[0] / p[2] + k.cx, k.fy * p[1] / p[2] + k.cy))
    rows, cols = np.shape(scene.depth_m)
    if not pic:
        return np.zeros((0, 3)), np.zeros(0)
    (u0, v0), (u1, v1) = np.min(pic, axis=0), np.max(pic, axis=0)
    u0, v0, u1, v1 = max(0, int(u0)), max(0, int(v0)), min(cols, int(u1) + 2), min(rows, int(v1) + 2)
    if u1 <= u0 or v1 <= v0:
        return np.zeros((0, 3)), np.zeros(0)  # out of the picture
    step = max(1, int(math.sqrt((u1 - u0) * (v1 - v0) / most)))
    v, u = np.mgrid[v0:v1:step, u0:u1:step]
    z = np.asarray(scene.depth_m, float)[v, u].ravel()
    d = np.column_stack(((u.ravel() - k.cx) / k.fx, (v.ravel() - k.cy) / k.fy, np.ones(z.size))) @ rot.T
    on = np.zeros(z.size, bool)
    for h in (0.0, spec.overall_height_m / 2, spec.overall_height_m):
        with np.errstate(divide="ignore", invalid="ignore"):
            far = (h - t[2]) / d[:, 2]
            dx, dy = t[0] + d[:, 0] * far - x, t[1] + d[:, 1] * far - y
        on |= (far > 0) & (np.abs(c * dx + s * dy) < a) & (np.abs(-s * dx + c * dy) < b)
    on &= np.isfinite(z) & (z > 0)
    return d[on], z[on]


def grouped(items, n: int) -> list:
    """``items`` in runs of ``n``, what is over with the last."""
    items = list(items)
    cut = max(1, len(items) // n)
    return [items[i * n:(i + 1) * n if i < cut - 1 else None] for i in range(cut)]


def locate(scene, spec: BundledPalletSpec, look_at) -> list:
    """[((x, y, yaw) of the face toward the camera in base_link, how far off its picture is: 0 on it, 1 nowhere near)],
    the best first, with it any other place nearly as good that stands clear of it. ``scene``: over its own floor
    (``floor_refit``). ``look_at``: (x, y, yaw, half_m, half_deg), the face looked for and how far from it. Empty where next
    to nothing is measured there."""
    x, y, yaw, half_m, half_deg = (float(v) for v in look_at)
    half_deck, turn = spec.deck_depth_m / 2, math.radians(half_deg)
    origin = np.asarray(scene.base_from_optical.translation_m, float)
    mid = (x + math.cos(yaw) * half_deck, y + math.sin(yaw) * half_deck, yaw)
    d, z = _rays(scene, mid, spec, half_m, turn, COARSE_RAYS * max(1.0, (half_m / 0.1)))
    if len(z) < 200:
        return []
    draw = _Drawing(spec, origin, d, z)
    n, m = max(1, round(half_m / COARSE_M)), max(1, round(half_deg / COARSE_DEG))
    c, s = math.cos(yaw), math.sin(yaw)
    tried = []
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            a, b = i * half_m / n, j * half_m / n
            for q in range(-m, m + 1):
                w = yaw + q * turn / m
                fx, fy = x + c * a - s * b, y + s * a + c * b
                p = (fx + math.cos(w) * half_deck, fy + math.sin(w) * half_deck, w)
                tried.append((draw.off(p, COARSE_CAP_M), p))
    tried.sort(key=lambda v: v[0])
    seeds: list = []
    for v, p in tried:
        if all(math.dist(p[:2], q[:2]) > COARSE_M * 1.5 for q in seeds):
            seeds.append(p)
        if len(seeds) == SEEDS:
            break
    ends = sorted((_descend(lambda p: draw.off(p, COARSE_CAP_M), p, (0.03, 0.03, math.radians(4.0)), 40) for p in seeds),
                  key=lambda v: v[1])
    out: list = []
    for at, off in ends:
        if out and (off > OTHER * ends[0][1] or any(math.dist(at[:2], q[:2]) < CLEAR_M for q, _ in out)):
            continue
        for steps in ((0.012, 0.012, math.radians(2.0)), (-0.006, 0.006, math.radians(-1.0))):
            d, z = _rays(scene, at, spec, AROUND_M, 0.0, RAYS)
            if len(z) < 200:
                break
            fine = _Drawing(spec, origin, d, z)
            at, off = _descend(lambda p, f=fine: f.off(p, CAP_M), at, steps)
        else:
            out.append((at, off))
    return [((float(x - math.cos(w) * half_deck), float(y - math.sin(w) * half_deck), float(w)), off) for (x, y, w), off in out]


__all__ = ["fused", "grouped", "locate", "one_scene"]
