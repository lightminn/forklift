"""TEST ONLY: the D435i's depth of a bundled pallet, the floor and what stands round them, drawn, and spoiled as the truck's own is
(docs/plans/2027-01-01-mock-camera.md): the run's own reader then reads it, or does not.

The camera measures disparity, not depth: 19.4 px at 1 m, 9.7 at 2 m. The truck's 119 looks of 2026-12-21 to 12-29, each beside its
own drawing (tools/depth_errors.py), are off by much the same in pixels wherever the pallet stands, so in millimetres it grows with the
distance squared by itself:

- it matches a window of pixels: what is nearer is seen ``fat_px`` wider all round (down, across), and a small step of depth is laid
  over ``smear_px`` -- the legs before the ground under the deck -- where one much over ``step_px`` stays a step -- the deck's sides. The pallet's openings and its deck's edge, 2 cm high, are the fewer pixels the farther it stands;
- ``fixed_px``: an error that stays while the truck stands, alike over ``fixed_wide_px`` (down, across);
- ``time_px``: one that is another in every frame, alike over ``time_wide_px``, and grows with the distance (so much at 1 m); on
  the pallet's legs and its deck's edge ``front_px`` more, and ``front_fixed_px`` that stays, for each of so many times a metre's disparity over half of it;
- ``top_px``: the deck's top, seen almost along it, reads nearer than it is, from a few rows behind its edge on;
- where only one of its two lenses sees there is no depth: beside what stands before something, if that is ``shadow_px`` wide, and at
  the picture's left edge."""

from __future__ import annotations

import dataclasses
import functools
import math
import multiprocessing
import os
import sys
import threading
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import binary_opening, gaussian_filter, maximum_filter

sys.path.append(str(Path(__file__).resolve().parents[2]))  # the run's own process has the source alone
from tools.made_looks import THINGS, Camera, boxes_of, drawn, shadowed  # noqa: E402

FB = 388.812 * 0.05  # px m: the focal length and the two lenses' distance
NEAR_M = 1.2         # within this a foot or a thing before the pallet is drawn
WALL_M = 2.4         # a wall's height; a person's and a box's too, where none is said
INTRINSICS = {"width": 640, "height": 480, "fx": 388.81207, "fy": 388.81207, "ppx": 318.65396, "ppy": 238.55815, "coeffs": [0.0] * 5}


@dataclasses.dataclass(frozen=True)
class Errors:
    fat_px: tuple = (1, 2)
    smear_px: tuple = (3.0, 3.0)
    step_px: float = 3.5
    shadow_px: int = 3
    fixed_px: float = 0.095
    fixed_wide_px: tuple = (5.0, 10.0)
    time_px: float = 0.05
    time_wide_px: tuple = (4.0, 5.5)
    front_px: float = 0.2
    front_fixed_px: float = 0.3
    front_wide_px: tuple = (10.0, 10.0)
    top_px: float = 0.45


ERRORS = Errors()


def _field(rng, shape, wide_px):
    """A field of spread 1 alike over so many pixels down and across."""
    e = gaussian_filter(rng.standard_normal(shape, np.float32), wide_px, mode="wrap")
    return e / max(float(e.std()), 1e-9)


def _smeared(d, wide_px, step_px):
    """``d`` laid over its neighbours down and then across, those off by much more than ``step_px`` left out: a small step runs out
    over some pixels, a great one stays a step."""
    for axis, wide in enumerate(wide_px):
        if wide <= 0.0:
            continue
        reach = math.ceil(2.5 * wide)
        padded = np.pad(d, [(reach, reach) if a == axis else (0, 0) for a in (0, 1)], mode="edge")
        total, weight = np.zeros_like(d), np.zeros_like(d)
        for k in range(-reach, reach + 1):
            other = padded[reach + k: reach + k + d.shape[0]] if axis == 0 else padded[:, reach + k: reach + k + d.shape[1]]
            w = math.exp(-0.5 * (k / wide) ** 2) * np.exp(-(((other - d) / step_px) ** 4))
            total, weight = total + w * other, weight + w
        d = total / weight
    return d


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
    """(disparity px, 0 where there is nothing; where one lens alone sees; the pallet's upright faces and its deck's top) of ``things`` [(boxes, pose)] on the level floor, base_link."""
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
    low = np.array([len(boxes) > 1 for boxes, _ in things] + [False])[kind]  # the pallet's own: a platform is seen as the floor is
    top = np.zeros(len(rays), bool)
    for i, (boxes, _) in enumerate(things):
        top |= (kind == i) & (np.abs(points[:, 2:3] - [hi[2] for _, hi in boxes]).min(axis=1, initial=1.0) < 0.002)
    return d.reshape(cam.size), dark.reshape(cam.size), (low & ~top).reshape(cam.size), (low & top).reshape(cam.size)


def frames(cam: Camera, things, n: int, *, stand=(0,), seed=(0,), errors: Errors = ERRORS, lift_m=0.0) -> list:
    """``n`` frames of one stand (``stand``: what its lasting error is drawn by; ``seed``: what each frame's own is)."""
    d, dark, front, top = picture(cam, things)
    lasting, own, e = np.random.default_rng(stand), np.random.default_rng(seed), errors
    down, across = (2 * v + 1 for v in e.fat_px)
    d = _smeared(maximum_filter(d, (down, across)).astype(np.float32), e.smear_px, e.step_px)
    hole = binary_opening(dark, np.ones((1, e.shadow_px), bool)) | (d < FB / 6.0) | (np.arange(cam.size[1]) < d)
    behind = np.zeros(d.shape, np.float32)
    behind[:-4] = top[:-4] & top[4:]
    d = d + e.top_px * gaussian_filter(behind, 2.0) + e.fixed_px * _field(lasting, d.shape, e.fixed_wide_px)
    each = e.time_px * FB / np.maximum(d, 1.0)
    more = np.maximum(d / FB - 0.5, 0.0) * gaussian_filter(front.astype(np.float32), e.smear_px)
    d, more = d + e.front_fixed_px * more * _field(lasting, d.shape, e.fixed_wide_px), e.front_px * more
    out = []
    for _ in range(n):
        z = FB / np.maximum(d + each * _field(own, d.shape, e.time_wide_px) + more * _field(own, d.shape, e.front_wide_px), 1e-3)
        out.append({"z16": np.where(hole, 0, np.clip(np.rint(1000.0 * z), 0, 65535)).astype(np.uint16), "depth_scale": 0.001,
                    "intrinsics": INTRINSICS, "lift_m": lift_m})
    return out


def taped() -> tuple:
    """(forward m, left m) the truck's camera stands from where the recognition first takes it to (config/real/depth.yaml, 2026-12-21)."""
    import yaml

    path = Path(__file__).resolve().parents[2] / "config/real/depth.yaml"
    return tuple(yaml.safe_load(path.read_text(encoding="utf-8"))["mount"]["taped"]["move"][:2])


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


def pool_of(workers: int) -> ProcessPoolExecutor:
    """The processes that draw and read, started now and with little of the machine's time from their first line on: the
    truck's camera draws nothing, and three of them starting up made the run's loop late right as it set out (2027-01-01)."""
    made = []

    def begin():
        os.nice(15)  # this thread's alone, and of what it starts
        pool = ProcessPoolExecutor(workers, mp_context=multiprocessing.get_context("spawn"), initializer=ready)
        for _ in range(workers):
            pool.submit(math.sqrt, 1.0)
        made.append(pool)

    t = threading.Thread(target=begin)
    t.start()
    t.join()
    return made[0]


class Looker:
    """Looks drawn and read on ``workers`` processes: B's frames shared among them, a C is one call."""

    def __init__(self, workers: int = 3):
        self.workers = workers
        self.begin()

    def begin(self):
        self.pool = pool_of(self.workers)

    def read(self, task: dict):
        try:
            return self._read(task)
        except BrokenProcessPool:  # one of them was killed: begun anew, as the truck's own are
            self.begin()
            return self._read(task)

    def _read(self, task: dict):
        k = self.workers if task["stage"] == "B" else 1
        shares = [task["n"] // k + (i < task["n"] % k) for i in range(k)]
        jobs = [self.pool.submit(look, {**task, "n": n, "seed": (*task["seed"], i)}) for i, n in enumerate(shares) if n]
        first, *more = [j.result() for j in jobs]
        for m in more:
            first.extend(m)
        return first


_READERS = None


def readers():
    """Processes for the round tool's own reader (pallet_cam.py's), kept for the looks after; new ones once one of them died."""
    global _READERS
    try:
        _READERS.submit(math.sqrt, 1.0)
    except (AttributeError, BrokenProcessPool):
        _READERS = pool_of(3)
    return _READERS


@functools.lru_cache(maxsize=None)
def setup(repo):
    """pallet_look.py's, read once a process as the truck's camera does."""
    import pallet_look as pl

    return pl.setup(repo)


def asked(repo, out, me: dict, cam: Camera, things, began: float, *, stand, seed) -> None:
    """A look of the round tool answered by pallet_cam.py's own code on drawn frames, its files in ``out``."""
    import pallet_cam as pc

    seen = readers().submit(frames, cam, things, me.get("n") or 8, stand=stand, seed=seed).result()
    dev = {"depth_scale_m": seen[0]["depth_scale"], "intrinsics": seen[0]["intrinsics"]}
    pc.judge_asked(SimpleNamespace(out=out, repo=repo, setup=setup(repo)), me, [(f["z16"], None) for f in seen], began, None, dev, readers())


def begun(repo) -> None:
    """What the first look would else wait for."""
    setup(repo)
    readers()


_APART, _APART_LOCK = None, threading.Lock()


def apart(fn, *args, **kw):
    """``fn``'s answer from a process of its own: on the truck pallet_cam.py is one, and nothing of a look is in the console's."""
    global _APART
    for again in (True, False):
        with _APART_LOCK:
            pool = _APART = _APART or pool_of(1)
        try:
            return pool.submit(fn, *args, **kw).result()
        except BrokenProcessPool:  # it was killed: begun anew, once
            with _APART_LOCK:
                _APART = None if _APART is pool else _APART
            if not again:
                raise
