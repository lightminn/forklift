"""How long one reading of the forks' height takes on this computer (docs/plans/2026-12-30-fork-height-used.md): made-up 640 x 480 depth, no
camera, no board, about 10 s. Run it on the Jetson:  cd <repo> && PYTHONPATH=src python3 tools/fork_height_time.py"""
from __future__ import annotations

import time

import numpy as np

from forklift_core.geometry import RigidTransform
from forklift_core.perception.fork_height import load_settings, read_forks
from forklift_core.perception.scene_dataset import SceneInput
from forklift_core.sensors.rgbd import PinholeIntrinsics

F, ROWS, COLS, HIGH, TOP = 388.8, 480, 640, 0.12, 0.10


def main() -> None:
    s = load_settings()
    v, u = np.mgrid[:ROWS, :COLS]
    ray = np.stack(((u - COLS / 2) / F, (v - ROWS / 2) / F, np.ones((ROWS, COLS))), axis=-1)
    fall = -(ray @ (np.asarray(s.up) / np.linalg.norm(s.up)))
    with np.errstate(divide="ignore", invalid="ignore"):
        z = np.where(fall > 0, (s.lens_down_m + HIGH) / fall, 0.0)
        top = np.where(fall > 0, (s.lens_down_m + HIGH - TOP) / fall, 0.0)
    z = np.where((top > 0.7) & (top < 1.3) & (np.abs(ray[..., 0] * top) < 0.3), top, z)  # a platform ahead, the floor round it
    z = np.where((z > 0.17) & (z < 4.0), z, np.nan)
    z = z + np.random.default_rng(0).normal(0.0, 0.002, z.shape) * z**2
    scene = SceneInput(np.zeros((ROWS, COLS, 3), np.uint8), z, PinholeIntrinsics(COLS, ROWS, F, F, COLS / 2, ROWS / 2, "camera_optical_frame"),
                       RigidTransform("camera_optical_frame", "base_link", np.eye(3), np.zeros(3)), 0, "device", "replay")
    for name, on_m in (("the floor (every reading)", 0.0), ("the floor and a platform (as it is put down)", TOP)):
        took = []
        for _ in range(30):
            t = time.perf_counter()
            got = read_forks(scene, on_m, s.lens_down_m, s.up)
            took.append(1e3 * (time.perf_counter() - t))
        say = "none" if got.lens_m is None else f"{1000 * (got.lens_m - s.lens_down_m):.0f} mm"
        over = "" if got.over_m is None else f", {1000 * got.over_m:.0f} mm over it"
        print(f"{name}: median {np.median(took):.0f} ms, most {max(took):.0f} ms (forks at {say}, {1000 * HIGH:.0f} drawn{over})")


if __name__ == "__main__":
    main()
