"""TEST ONLY: the depth picture of the camera on the forks in an operating HIL run, drawn from the model board's own fork height and where
its wheels brought the truck: the floor, one stand and one pallet, which the forks take along. The reading of it, its child process and all
that is done with it are the run's own (``fork_look.ForkLook``). ``noise``: as the D435i's, and the floor a few mm higher or lower
from place to place (truck 2026-12-29: -13 to +9 mm)."""
from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import truck_errors
from forklift_core.perception.fork_height import load_settings

LENS_X, TIP_X = 0.916, 1.29  # ahead of the rear axle
ROWS, COLS, F = 240, 424, 210.0
ROOM_M, PALLET_HIGH_M = 0.0125, 0.10  # the pallet is taken up once the blades are so far over what it stands on


class Truth(truck_errors.Truth):
    """The forks' own height beside the place."""

    high = 0.0
    low = None

    def read(self):
        super().read()
        try:
            with open(self.path, "rb") as f:
                f.seek(max(0, f.seek(0, 2) - 400))
                q = f.read().split(b"\n")[-2].split()
        except (FileNotFoundError, IndexError):
            return
        self.low = float(q[3]) if self.low is None else self.low
        self.high = float(q[3]) - self.low


def box(o, rays, at, size, z0, z1):
    """How far along each ray (its z in the camera's axis is 1) an upright box is met; inf: not."""
    c, s = math.cos(at[2]), math.sin(at[2])
    turn = np.array(((c, s, 0.0), (-s, c, 0.0), (0.0, 0.0, 1.0)))
    p, d = turn @ (o - (at[0], at[1], 0.0)), rays @ turn.T
    lo, hi = np.array((-size[0] / 2, -size[1] / 2, z0)), np.array((size[0] / 2, size[1] / 2, z1))
    with np.errstate(divide="ignore", invalid="ignore"):
        a, b = (lo - p) / d, (hi - p) / d
    near, far = np.nanmax(np.minimum(a, b), axis=-1), np.nanmin(np.maximum(a, b), axis=-1)
    return np.where((near > 0.0) & (near < far), near, np.inf)


class Adapter:
    def __init__(self, cfg):
        self.cfg, self.truth, self.rng = cfg, Truth(cfg["axis_log"]).follow(0.05), np.random.default_rng(0)
        self.pallet, self.z, self.rel = [float(v) for v in cfg["pallet"]], 0.0, None
        s = load_settings()
        up = np.asarray(s.up) / np.linalg.norm(s.up)
        fwd = np.array((0.0, 0.0, 1.0)) - up[2] * up
        fwd /= np.linalg.norm(fwd)
        self.base, self.down = np.stack((fwd, np.cross(up, fwd), up)), s.lens_down_m  # base <- camera
        v, u = np.mgrid[:ROWS, :COLS]
        self.rays = np.stack(((u - COLS / 2) / F, (v - ROWS / 2) / F, np.ones((ROWS, COLS))), axis=-1) @ self.base.T

    def under(self, at):
        x, y = at[0] - self.cfg["stand"][0], at[1] - self.cfg["stand"][1]
        return self.cfg["stand_m"] if abs(x) < self.cfg["size"][0] / 2 and abs(y) < self.cfg["size"][1] / 2 else 0.0

    def moved(self, pose, high):
        """The pallet, by where the forks are now."""
        x, y, yaw = pose
        if self.rel is None:
            c, s = math.cos(self.pallet[2]), math.sin(self.pallet[2])
            dx, dy = x + TIP_X * math.cos(yaw) - self.pallet[0], y + TIP_X * math.sin(yaw) - self.pallet[1]
            if c * dx + s * dy > 0.0 and abs(-s * dx + c * dy) < 0.1 and high - ROOM_M > self.under(self.pallet):
                dx, dy = self.pallet[0] - x, self.pallet[1] - y
                self.rel = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, self.pallet[2] - yaw
        if self.rel is not None:
            a, b, turn = self.rel
            self.pallet = [x + a * math.cos(yaw) - b * math.sin(yaw), y + a * math.sin(yaw) + b * math.cos(yaw), yaw + turn]
            if high - ROOM_M <= self.under(self.pallet):
                self.rel = None
        self.z = max(self.under(self.pallet), high - ROOM_M if self.rel is not None else 0.0)

    def window(self, t0_ns, t1_ns, n):
        pose = self.truth.at(t1_ns)
        high, cfg = self.truth.high, self.cfg
        self.moved(pose, high)
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        rays = self.rays @ np.array(((c, s, 0.0), (-s, c, 0.0), (0.0, 0.0, 1.0)))
        o = np.array((x + LENS_X * c, y + LENS_X * s, self.down + high))
        floor = 0.005 * math.sin(3.0 * x) + 0.004 * math.cos(2.0 * y + 1.0) - 0.004 * math.cos(1.0)
        with np.errstate(divide="ignore"):
            z = np.where(rays[..., 2] < 0.0, (floor - o[2]) / rays[..., 2], np.inf)
        z = np.minimum(z, box(o, rays, cfg["stand"], cfg["size"], floor, cfg["stand_m"]))
        z = np.minimum(z, box(o, rays, self.pallet, cfg["pallet_size"], self.z, self.z + PALLET_HIGH_M))
        z = np.where((z > 0.17) & (z < 4.0), z, 0.0)
        z = z + self.rng.normal(0.0, 0.002, z.shape) * z**2
        i = {"fx": F, "fy": F, "ppx": COLS / 2, "ppy": ROWS / 2, "coeffs": [0.0] * 5}
        return SimpleNamespace(frames=({"z16": np.rint(z * 1000).astype(np.uint16), "depth_scale": 0.001, "intrinsics": i, "t1_ns": int(t1_ns)},),
                               t_last_ns=int(t1_ns))


def install(cfg):
    from forklift_core.live import read_pool, real_loop
    from forklift_core.live.fork_look import ForkLook

    made = real_loop.RealLoop.__init__
    mount = SimpleNamespace(transform=np.eye(4), base_z_m=0.0, rides_lift=False, lift_ref_m=None, lift_ref=None)

    def init(self, *a, **k):
        made(self, *a, **k)
        self.fork_look = ForkLook(Adapter(cfg), mount, read_pool.ReadPool(workers=1).start(),
                                  off_file=Path(__file__) if cfg.get("off") else None)

    real_loop.RealLoop.__init__ = init
