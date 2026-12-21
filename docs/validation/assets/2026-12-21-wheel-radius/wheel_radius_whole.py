"""0-S8 by hand (truck, 2026-12-21): each taped run from its first stand to its last, the 0 deg roll-in included.
From the repository root: PYTHONPATH=src python docs/validation/assets/2026-12-21-wheel-radius/wheel_radius_whole.py
The taped point's way is dead-reckoned from the counts and the gyro's heading; the tape reads the straight line between
its ends. radius = tape / (2 pi turns) x way / straight. Read-only."""
import gzip
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE, ROOT = Path(__file__).resolve().parent, Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT / "src")]
from forklift_core.plant import steer_yaw as sy  # noqa: E402
from forklift_core.sensors import gyro_yaw  # noqa: E402

COUNTS, TRACK_M, NOMINAL_M = 409600, 0.53, 0.125  # config/real/vehicle.yaml and the chassis model, 2026-12-21
RUNS = (("run1", 1842.5, 1906.0, "right", 3.545), ("noon", 1318.0, 1352.0, "axle", 2.41))  # stands (host s), taped at


def run(name, t0_s, t1_s, at, tape_m, tmp):
    paths = []
    for kind in ("state", "imu"):
        p = Path(tmp) / f"{name}_{kind}.jsonl"
        p.write_bytes(gzip.decompress((HERE / f"{p.name}.gz").read_bytes()))
        paths.append(p)
    st, imu = sy.load_state(paths[0]), sy.load_imu(paths[1])
    bias, up = sy.bias_and_up(imu, sy.still_windows(st, sy.left_speed(st, 2 * math.pi * NOMINAL_M / COUNTS)))
    rows = [json.loads(line) for line in paths[0].read_text().splitlines() if '"t": "state"' in line]
    t = np.array([r["host_ns"] for r in rows], np.int64)
    grid = np.arange(int(t0_s * 1e9), int(t1_s * 1e9), 100_000_000)
    n = [np.interp(grid, t, np.unwrap(np.array([r[f"wheel_count_{s}"] for r in rows], float), period=2**32)) / COUNTS
         for s in ("left", "right")]
    psi = np.array([0.0] + [gyro_yaw.yaw_change(imu.gyro_t_ns, imu.gyro, bias, up, int(grid[0]), int(x), gap_s=0.1)
                            for x in grid[1:]])
    turns = {"left": n[0], "right": n[1], "axle": (n[0] + n[1]) / 2}
    ds, mid = np.diff(turns[at]) * 2 * math.pi * NOMINAL_M, (psi[1:] + psi[:-1]) / 2
    way, straight = ds.sum(), math.hypot((ds * np.cos(mid)).sum(), (ds * np.sin(mid)).sum())
    turned = {k: v[-1] - v[0] for k, v in turns.items()}
    at_point = tape_m * way / straight / (2 * math.pi * turned[at])
    axle_m = tape_m * way / straight + {"left": 1, "right": -1, "axle": 0}[at] * TRACK_M * psi[-1] / 2
    axle = axle_m / (2 * math.pi * turned["axle"])
    print(f"{name}: tape {tape_m:.3f} m ({at}), turns left {turned['left']:.4f} right {turned['right']:.4f}, heading "
          f"{math.degrees(psi[-1]):+.2f} deg, straight/way {(straight / way - 1) * 100:+.3f} %, radius by the taped point "
          f"{at_point:.5f} m, at the axle's middle {axle:.5f} m")
    return at_point, axle


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        r = np.array([run(*x, tmp) for x in RUNS])
    print(f"means: by the taped points {r[:, 0].mean():.5f} m (apart {abs(np.diff(r[:, 0]))[0] / r[:, 0].mean() * 100:.2f} %), "
          f"at the axle's middle {r[:, 1].mean():.5f} m (apart {abs(np.diff(r[:, 1]))[0] / r[:, 1].mean() * 100:.2f} %)")
