"""TEST ONLY: the D435i's depth of a bundled pallet, the floor and what stands round them, drawn, and spoiled as the truck's own is
(docs/plans/2027-01-01-mock-camera.md): the run's own reader then reads it, or does not.

The camera measures disparity, not depth: 19.4 px at 1 m, 9.7 at 2 m. The truck's 119 looks of 2026-12-21 to 12-29, each beside its
own drawing (tools/depth_errors.py), are off by much the same in pixels wherever the pallet stands, so in millimetres it grows with the
distance squared by itself:

- it matches a window of pixels: what is nearer is seen ``fat_px`` wider all round (down, across), and every step of depth is laid over
  ``smear_px``. The pallet's openings and its deck's edge, 2 cm high, are the fewer pixels the farther it stands;
- ``fixed_px``: an error that stays while the truck stands, alike over ``fixed_wide_px`` (down, across);
- ``time_px``: one that is another in every frame, alike over ``time_wide_px``, and grows with the distance (so much at 1 m); on
  the pallet's legs and its deck's edge ``front_px`` more for each of so many times a metre's disparity over half of it;
- ``top_px``: the deck's top, seen almost along it, reads nearer than it is, from a few rows behind its edge on;
- where only one of its two lenses sees there is no depth: beside what stands before something, and at the picture's left edge."""

from __future__ import annotations

import dataclasses
import math
import multiprocessing
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_erosion, gaussian_filter, maximum_filter

sys.path.append(str(Path(__file__).resolve().parents[2]))  # the run's own process has the source alone
from tools.made_looks import THINGS, Camera, boxes_of, drawn, shadowed  # noqa: E402

FB = 388.812 * 0.05  # px m: the focal length and the two lenses' distance
NEAR_M = 1.2         # within this a foot or a thing before the pallet is drawn
WALL_M = 2.4         # a wall's height; a person's and a box's too, where none is said
INTRINSICS = {"width": 640, "height": 480, "fx": 388.81207, "fy": 388.81207, "ppx": 318.65396, "ppy": 238.55815, "coeffs": [0.0] * 5}


@dataclasses.dataclass(frozen=True)
class Errors:
    fat_px: tuple = (1, 3)
    smear_px: tuple = (1.5, 2.5)
    fixed_px: float = 0.095
    fixed_wide_px: tuple = (5.0, 10.0)
    time_px: float = 0.05
    time_wide_px: tuple = (4.0, 5.5)
    front_px: float = 0.3
    top_px: float = 0.35


ERRORS = Errors()


def _field(rng, shape, wide_px):
    """A field of spread 1 alike over so many pixels down and across."""
    e = gaussian_filter(rng.standard_normal(shape, np.float32), wide_px, mode="wrap")
    return e / max(float(e.std()), 1e-9)


def camera(xy, lift_m=0.0) -> Camera:
    """The camera as it stands on the truck, not as the reader first takes it to (0.27 m and 5.7 deg): over the floor its looks of 2026-12-28
    and 29 find, 0.336 m high, 2.5 deg down and 0.65 deg over to one side. The reader has to find that floor here too. ``xy``: where on the truck the reader has it, which is taken as true."""
    down, over = math.radians(2.45), math.radians(0.65)
    ahead = np.array([math.cos(down), 0.0, -math.sin(down)])
    right = np.array([0.0, -math.cos(over), math.sin(over)])
    right -= ahead * (right @ ahead)
    right /= np.linalg.norm(right)
    i = INTRINSICS
    return Camera(np.column_stack((right, np.cross(ahead, right), ahead)), np.array([float(xy[0]), float(xy[1]), 0.336 + lift_m]),
                  (i["fx"], i["fy"], i["ppx"], i["ppy"]), (i["height"], i["width"]))


def block(x, y, half_long, half_wide, yaw, z0=0.0, z1=WALL_M):
    """A box as the scenes have them, as (boxes, pose)."""
    return [(np.array([-half_long, -half_wide, z0]), np.array([half_long, half_wide, z1]))], (x, y, yaw)


def standing(spec, middle, on_m=0.0):
    """The pallet with its middle at (x, y, yaw), on a surface so high."""
    return [(lo + (0.0, 0.0, on_m), hi + (0.0, 0.0, on_m)) for lo, hi in boxes_of(spec)], middle


def before(name, spec, middle):
    """One of tools/made_looks.py's THINGS before the pallet's face or in its opening."""
    half = spec.deck_depth_m / 2
    return [(lo - (half, 0, 0), hi - (half, 0, 0)) for lo, hi in THINGS[name][1]], middle


def picture(cam: Camera, things):
    """(disparity px, 0 where there is nothing; where one lens alone sees; the things' upright faces and their tops, under 20 cm) of ``things`` [(boxes, pose)] on the level floor, base_link."""
    rays = cam.rays()
    t, kind = np.full(len(rays), np.inf), np.full(len(rays), -1)
    for i, (boxes, pose) in enumerate(things or [([], (0.0, 0.0, 0.0))]):
        a, k = drawn(cam, rays, boxes, pose)
        near = a < t
        t, kind = np.where(near, a, t), np.where(near, np.where(k >= 0, i, -1), kind)
    points, dark = cam.at + rays * t[:, None], np.zeros(len(rays), bool)
    for boxes, pose in things:
        dark |= shadowed(cam, points, boxes, pose)
    d = np.where(t < 9.0, FB / t, 0.0)
    low = (kind >= 0) & (points[:, 2] < 0.2)
    top = np.zeros(len(rays), bool)
    for i, (boxes, _) in enumerate(things):
        top |= (kind == i) & (np.abs(points[:, 2:3] - [hi[2] for _, hi in boxes]).min(axis=1, initial=1.0) < 0.002)
    return d.reshape(cam.size), dark.reshape(cam.size), (low & ~top).reshape(cam.size), (low & top).reshape(cam.size)


def frames(cam: Camera, things, n: int, *, stand=(0,), seed=(0,), errors: Errors = ERRORS, lift_m=0.0) -> list:
    """``n`` frames of one stand (``stand``: what its lasting error is drawn by; ``seed``: what each frame's own is)."""
    d, dark, front, top = picture(cam, things)
    lasting, own, e = np.random.default_rng(stand), np.random.default_rng(seed), errors
    down, across = (2 * v + 1 for v in e.fat_px)
    d = gaussian_filter(maximum_filter(d, (down, across)), e.smear_px)
    hole = binary_erosion(dark, np.ones((1, 3), bool)) | (d < FB / 6.0) | (np.arange(cam.size[1]) < d)
    behind = np.zeros(d.shape, np.float32)
    behind[:-8] = top[:-8] & top[8:]
    d = d + e.top_px * gaussian_filter(behind, 2.0) + e.fixed_px * _field(lasting, d.shape, e.fixed_wide_px)
    each = e.time_px * FB / np.maximum(d, 1.0) + e.front_px * np.maximum(d / FB - 0.5, 0.0) * gaussian_filter(front.astype(np.float32), e.smear_px)
    out = []
    for _ in range(n):
        z = FB / np.maximum(d + each * _field(own, d.shape, e.time_wide_px), 1e-3)
        out.append({"z16": np.where(hole, 0, np.clip(np.rint(1000.0 * z), 0, 65535)).astype(np.uint16), "depth_scale": 0.001,
                    "intrinsics": INTRINSICS, "lift_m": lift_m})
    return out


# --- a look read by the run's own reader, on processes of its own: the loop's process only waits for it --------------------------
def look(task: dict):
    """``task``: the reader's own ``mount``, ``spec``, ``stage``, ``params``, ``through``, the ``things`` in base_link, ``stand`` and
    ``seed`` of the errors, and how many frames ``n``. Its reads, as ``real_recognition_feed.make_read`` gives them."""
    from forklift_core.live import real_recognition_feed as feed

    got = frames(camera(task["mount"].transform[:2, 3]), task["things"], task["n"], stand=task["stand"], seed=task["seed"])
    return feed.make_read(task["mount"])(got, task["spec"], task["stage"], task["params"], task["through"])


def ready():
    """The reader's compiled steps, once a process: the first look does not wait for them."""
    from forklift_core.perception import fast

    fast.warm_up()


class Looker:
    """Looks drawn and read on ``workers`` processes: B's frames shared among them, a C is one call."""

    def __init__(self, workers: int = 3):
        self.workers = workers
        self.pool = ProcessPoolExecutor(workers, mp_context=multiprocessing.get_context("spawn"), initializer=ready)
        self.warm = [self.pool.submit(math.sqrt, 1.0) for _ in range(workers)]  # begun before the first look

    def read(self, task: dict):
        k = self.workers if task["stage"] == "B" else 1
        shares = [task["n"] // k + (i < task["n"] % k) for i in range(k)]
        jobs = [self.pool.submit(look, {**task, "n": n, "seed": (*task["seed"], i)}) for i, n in enumerate(shares) if n]
        first, *more = [j.result() for j in jobs]
        for m in more:
            first.extend(m)
        return first


_READERS = None


def readers():
    """Processes for the round tool's own reader (pallet_cam.py's), kept for the looks after."""
    global _READERS
    if _READERS is None:
        _READERS = ProcessPoolExecutor(3, mp_context=multiprocessing.get_context("spawn"), initializer=ready)
    return _READERS
