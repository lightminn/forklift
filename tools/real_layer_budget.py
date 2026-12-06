"""Bundle 5b plan budget check: how long the real layer's worker takes (``real_layer._compute``) on the operating grid
(the S10-A field and its 1 m margin) with A2M12-sized scans, with and without promoted no-return beams -- the flicker
guard's baseline snapshot and ``keep_occupied`` merge against the single snapshot before 5b -- and the control
thread's job copy (``_submit``'s grid deepcopy). The budget B (0.10 s) runs from a scan's last beam to the first tick
that uses its result, so the worker's time is a part of it, not all of it: the scan's batching, the worker queue and
the install wait are not in these figures. Each pair runs on the same synthetic scans (the same no-return beams: no
readings before 5b, promoted after), so the difference is the promotion path's own cost on this load.

    python tools/real_layer_budget.py --beams 1800 --repeat 30
"""

import argparse
import copy
import json
import math
import statistics
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from forklift_core.live.real_layer import ManualWorker, RealLayer, RealScan, _compute, real_layer_configs
from forklift_core.perception.obstacle_grid import AgeErrorTable
from forklift_core.planning.geometry import Footprint

REPO = Path(__file__).resolve().parents[1]


def scene_ranges(angles, pose, bounds, posts):
    """Ranges from ``pose`` to the field's walls and round posts (x, y, r)."""
    x, y, yaw = pose
    c, s = np.cos(angles + yaw), np.sin(angles + yaw)
    x0, x1, y0, y1 = bounds
    with np.errstate(divide="ignore", invalid="ignore"):
        tx = np.where(c > 0, (x1 - x) / c, np.where(c < 0, (x0 - x) / c, np.inf))
        ty = np.where(s > 0, (y1 - y) / s, np.where(s < 0, (y0 - y) / s, np.inf))
    r = np.minimum(tx, ty)
    for px, py, pr in posts:
        dx, dy = px - x, py - y
        b = dx * c + dy * s
        d2 = dx * dx + dy * dy - b * b
        hit = (b > 0) & (d2 < pr * pr)
        r = np.where(hit, np.minimum(r, b - np.sqrt(np.maximum(pr * pr - d2, 0.0))), r)
    return r


def build(beams, no_return_share, scans, seed, pallet=False, promote=True):
    layer_cfg = yaml.safe_load((REPO / "config/real/obstacle_layer_real.yaml").read_text())
    age = json.loads((REPO / layer_cfg["odometry_age"]).read_text())
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    field = tuple(float(v) for v in yaml.safe_load((REPO / "config/real/s10a.yaml").read_text())["bounds"])
    hall = SimpleNamespace(x_min_m=field[0] - 1.0, x_max_m=field[1] + 1.0, y_min_m=field[2] - 1.0,
                           y_max_m=field[3] + 1.0)
    period = float(layer_cfg["bridge"]["scan_period_s"])
    grid_cfg, perm_cfg = real_layer_configs(layer_cfg, error_table=table, budget_s=0.10, scan_period_s=period,
                                            state_delay_s=0.04, v_scan_mps=0.225, kappa_max_inv_m=1.0, hall=hall)
    body = Footprint(0.70, 0.20, 0.30)
    pose = [0.0, 0.0, 0.0]
    lay = RealLayer(grid_cfg, perm_cfg, sensors={"lidar": ((0.22, 0.0, 0.0), True, {"measured": False})},
                    unloaded=body, loaded=body, body=body, placer=lambda a, b: tuple(pose), budget_s=0.10,
                    overdue_end_s=1.0, scan_period_s=period, scan_max_age_s=0.35, worker=ManualWorker())
    if pallet:  # planning toward a pallet: the planning snapshot is computed too (one more snapshot)
        lay.planning_pallet = ((3.0, 1.0, 0.0, 0.3, 0.8), ("P1", 0))
    rng = np.random.default_rng(seed)
    angles = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    posts = [(3.0, 1.0, 0.15), (4.0, -1.2, 0.2), (2.0, -0.8, 0.1)]
    t = 1.0
    for k in range(scans):
        pose[0] = 0.015 * k
        r = scene_ranges(angles, (pose[0] + 0.22, 0.0, 0.0), field, posts)
        nr = None
        if no_return_share > 0:
            nr = rng.random(beams) < no_return_share  # scattered no-returns (a dark or open surround)
            r = np.where(nr, np.inf, r)
        limit = np.full(beams, np.inf)
        valid = np.ones(beams, bool)
        if nr is not None and promote:
            limit[nr] = 1.5
        elif nr is not None:  # the same beams as before 5b took them: no reading (Codex 5b impl r2 P2-1)
            valid, nr = ~nr, None
        scan = RealScan("lidar", t, t + period, angles, r, valid, np.zeros(beams, bool), limit,
                        origin="real", no_return=nr)
        lay.add_scan(scan, t + period + 0.01)
        t += period
    lay.refresh(t, (0.0, 0.0, 0.0), 0, current_pose=tuple(pose),
                path_ahead=np.array([pose, [pose[0] + 1.0, 0.0, 0.0]]), loaded=False)
    lay.flush(t)
    job, _ = lay.worker.pending
    return lay, job


def fresh(job):
    """The job with its own grid copy, as ``_submit`` gives each job one: a snapshot prunes the copy it runs on."""
    return {**job, "grid": copy.deepcopy(job["grid"])}


def timed(fn, repeat):
    out = []
    for _ in range(repeat):
        t0 = time.perf_counter()
        fn()
        out.append(time.perf_counter() - t0)
    return out


def summary(xs):
    xs = sorted(xs)
    return {"median_ms": round(1e3 * statistics.median(xs), 2), "p90_ms": round(1e3 * xs[int(0.9 * (len(xs) - 1))], 2),
            "max_ms": round(1e3 * xs[-1], 2)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--beams", type=int, default=1800)
    ap.add_argument("--scans", type=int, default=6, help="scans fed (the grid keeps those inside its age window)")
    ap.add_argument("--no-return-share", type=float, default=0.3)
    ap.add_argument("--repeat", type=int, default=30)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(argv)
    rows = {}
    # the same scans (the same seed: the same no-return beams) each way -- before 5b those beams are no readings
    for name, pallet, promote in (("before_5b", False, False), ("promoted", False, True),
                                  ("before_5b_planning", True, False), ("promoted_planning", True, True)):
        lay, job = build(a.beams, a.no_return_share, a.scans, a.seed, pallet, promote)
        masks = job.get("promoted") or []
        rows[name] = {"grid_scans": len(job["grid"].scans), "promoted_scans": sum(m is not None for m in masks),
                      "cells": list(_compute(fresh(job))["snapshot"].state.shape),
                      "compute": summary(timed(lambda: _compute(fresh(job)), a.repeat)),
                      "job_copy": summary(timed(lambda: copy.deepcopy(lay.grid), a.repeat))}
    print(json.dumps({"beams": a.beams, "no_return_share": a.no_return_share, "repeat": a.repeat, **rows}, indent=1))
    return 0 if rows["promoted"]["promoted_scans"] > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
