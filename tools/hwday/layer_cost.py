#!/usr/bin/env python3
"""How long the operating run's obstacle map takes on this computer (docs/validation/2026-12-24-layer-budget-020.md).

Scans made up in memory, the truck's own files, the run's own computation: no port is opened, no wheel turns, nothing else
has to run or to stop. On the truck computer, under a minute (the first line waits for the kernels to compile):

    ~/forklift/.venv/bin/python ~/forklift/tools/hwday/layer_cost.py

For each room: a map's computation (ms), and with the rest of the way from a scan's last beam to its first use (51 ms on
the server and on the Jetson, 2026-12-22 and 24) how many of them pass the budget of config/real/obstacle_layer.yaml.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault("FORKLIFT_KERNELS", "numba")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src")]

import numpy as np  # noqa: E402
import yaml  # noqa: E402

REST_MS = 51.0  # from a scan's last beam to its map's first use, the computation aside
REACH_M = 12.0
ROOMS = (("walls 12 m apart ahead and behind", 13.5, 12.0), ("20 m, nothing answers past 12 m", 20.5, 12.0),
         ("20 m, nothing answers past 8 m", 20.5, 8.0))


def files():
    from forklift_core.perception.obstacle_grid import AgeErrorTable
    from forklift_core.sensors import lidar_cfg as lc

    text = lambda p: (ROOT / p).read_text(encoding="utf-8")  # noqa: E731
    layer = yaml.safe_load(text("config/real/obstacle_layer_real.yaml"))
    lidar = lc.run_no_return_policy(lc.load_lidar_config(ROOT / "config/real/lidar.yaml"), layer_cfg=layer,
                                    chassis=yaml.safe_load(text("sim/models/dls08_measured/parameters.yaml")))
    age = json.loads(text(layer["odometry_age"]))
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    budget = yaml.safe_load(text("config/real/obstacle_layer.yaml"))
    return layer, lidar, table, float(budget["latency_budget"]["seconds"])


def scan(first_s: float, reach_m: float, clear_m: float):
    """One revolution between walls 3 m to either side: no value at all from past ``reach_m``."""
    from forklift_core.live.real_layer import RealScan

    n = 720
    angles = -math.pi + np.arange(n) * 2 * math.pi / n
    bearing = np.remainder(angles + 2 * math.pi, 2 * math.pi) - math.pi  # the LiDAR sits turned round
    r = np.minimum(3.0 / np.maximum(1e-3, np.abs(np.sin(bearing))), 40.0)
    off = r > reach_m
    made = RealScan("lidar", first_s, first_s + 0.1, angles, np.where(off, np.inf, r), ~off, np.zeros(n, bool),
                    np.full(n, np.inf))
    return replace(made, no_return=np.zeros(n, bool), silent_rad=np.where(off, bearing, np.nan), no_return_limit_m=clear_m)


def measure(length_m: float, reach_m: float, scans: int) -> tuple:
    """(the computations' ms, the handing over's ms on the control thread) of a loaded truck in the middle of a room."""
    from forklift_core.live import real_layer as rl
    from forklift_core.live.map_view import MapView
    from forklift_core.planning.geometry import Footprint
    from forklift_core.planning.grid_collision import OccupancyGrid

    layer, lidar, table, budget_s = files()
    hall = SimpleNamespace(x_min_m=-1.5, x_max_m=length_m, y_min_m=-3.5, y_max_m=3.5)
    grid, perm = rl.real_layer_configs(layer, error_table=table, budget_s=budget_s, scan_period_s=0.1, state_delay_s=0.045,
                                       v_scan_mps=0.3, kappa_max_inv_m=0.3616, hall=hall)
    x0 = 5.0
    lay = rl.RealLayer(replace(grid, rho_bands_m=rl.LINKED_RHO_BANDS_M), perm,
                       sensors={"lidar": (lidar.no_return.mount_xy_yaw, True, {"measured": False})},
                       unloaded=Footprint(1.29, 0.17, 0.36), loaded=Footprint(1.56, 0.17, 0.40),
                       body=Footprint(0.94, 0.17, 0.36), placer=lambda a, b: (x0, 0.0, 0.0), budget_s=budget_s,
                       overdue_end_s=10.0, scan_period_s=0.1, scan_max_age_s=0.35, worker=rl.ManualWorker())
    empty = OccupancyGrid(-60.0, -60.0, 0.5, np.zeros((240, 240), bool))
    lay.map_view = MapView(empty, lidar.no_return, REACH_M)
    lay.planning_pallet = ((9.0, 0.0, 0.0, 0.3, 0.3), "bench")
    way = np.array([[x, 0.0, 0.0] for x in np.arange(x0, x0 + 3.01, 0.05)])
    took, handed = [], []
    for k in range(scans):
        s = scan(1.0 + 0.1 * k, reach_m, lidar.no_return.clear_m)
        a = time.perf_counter()
        lay.add_scan(s, s.last_s + 0.01)
        lay.refresh(s.last_s + 0.02, (0.0, 0.0, 0.0), 1, current_pose=(x0, 0.0, 0.0), path_ahead=way, loaded=True, direction=1)
        b = time.perf_counter()
        lay.worker.step()
        took.append(1e3 * (time.perf_counter() - b))
        handed.append(1e3 * (b - a))
        lay.install_ready(s.last_s + 0.03)
    return took, handed, budget_s


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scans", type=int, default=60, help="maps drawn for each room")
    args = ap.parse_args()
    if os.cpu_count() == 6:
        os.sched_setaffinity(0, {1, 2})  # the operating run's own cores (forklift_core.own_cores)
    from forklift_core import kernels

    print(f"kernels {kernels.mode()}, cores {sorted(os.sched_getaffinity(0))}, {time.strftime('%Y-%m-%d %H:%M')}")
    measure(*ROOMS[0][1:], 8)
    for name, length, reach in ROOMS:
        took, handed, budget_s = measure(length, reach, args.scans)
        took, handed = sorted(took[5:]), sorted(handed[5:])
        late = sum(v + REST_MS > 1e3 * budget_s for v in took)
        at = lambda v, q: v[min(len(v) - 1, int(q * len(v)))]  # noqa: E731
        print(f"{name}: a map p50 {at(took, 0.5):.1f} p90 {at(took, 0.9):.1f} max {took[-1]:.1f} ms; first use about "
              f"{at(took, 0.5) + REST_MS:.0f} ms (budget {1e3 * budget_s:.0f}), late {late} of {len(took)}; "
              f"handing over p50 {at(handed, 0.5):.1f} ms")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
