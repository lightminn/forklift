#!/usr/bin/env python3
"""The teleop scan permit's bundle install time on this machine (plan docs/plans/2026-12-11-teleop-permit-cycle.md 4).

A new scan layer makes ``BundlePermit`` install a direction's arcs again; while the speed's sign is not trusted both
directions are installed in the same cycle. This times that install, both directions, on the real bridge's permit
(``tools/bridge_scan.ScanPermit`` with ``config/real/obstacle_layer_real.yaml`` and ``config/real/vehicle.yaml``) and
the kernels the operating bridge takes (``teleop_bridge.start_kernels``: numba when installed, warmed up first). The
scene is synthetic and fixed (walls and a box ahead, 1 s of scans at 10 Hz while standing), so a laptop and the Jetson
time the same work. Bundles: straight, straight to half the steering table, straight to one end, end to end (the
vehicle's curvature range, the teleop margin) -- the arc counts are printed with the times.

    PYTHONPATH=src python tools/hwday/permit_install_bench.py [--repeats 20] [--json out.json]

A measurement only: no pass or fail.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import statistics
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

MS = 1_000_000
MOUNT = (0.9, 0.0, 1.05, 0.0)  # rear-axle frame x, y, z, yaw: the unit tests' stand-in mount
WALLS = [(-6.0, 7.0, 5.0, 5.4), (-6.0, 7.0, -5.4, -5.0), (6.6, 7.0, -5.0, 5.0), (-6.4, -6.0, -5.0, 5.0)]
BOX_AHEAD = (1.55, 1.85, -0.2, 0.2)
N_BEAMS = 720


def _bridge_scan():
    mod = sys.modules.get("bridge_scan")
    if mod is None:
        spec = importlib.util.spec_from_file_location("bridge_scan", REPO / "tools" / "bridge_scan.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules["bridge_scan"] = mod
        spec.loader.exec_module(mod)
    return mod


def cast(pose, boxes, n=N_BEAMS, rmax=12.0):
    x, y, th = pose
    mx, my, _mz, myaw = MOUNT
    ox, oy = x + mx * math.cos(th) - my * math.sin(th), y + mx * math.sin(th) + my * math.cos(th)
    angles = -math.pi + np.arange(n) * (2 * math.pi / n)
    world = th + myaw + angles
    dx, dy = np.cos(world), np.sin(world)
    best = np.full(n, np.inf)
    for x0, x1, y0, y1 in boxes:
        with np.errstate(divide="ignore", invalid="ignore"):
            tx0, tx1 = (x0 - ox) / dx, (x1 - ox) / dx
            ty0, ty1 = (y0 - oy) / dy, (y1 - oy) / dy
        tmin = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
        tmax = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
        hit = (tmax >= np.maximum(tmin, 0.0)) & (tmin > 0)
        best = np.where(hit & (tmin < best), tmin, best)
    return angles, np.where(best <= rmax, best, np.nan)


class _Feed:
    def __init__(self):
        self.queue = []

    def poll(self):
        out, self.queue = self.queue, []
        return out


def build_permit():
    """The real bridge's permit on the fixed scene, its layer published."""
    from forklift_core.mcu_link.messages import FaultFlag, McuState, Mode, RejectReason, StateFlag
    from forklift_core.plant.bringup import Sample
    from forklift_core.plant.real_vehicle import load_real_vehicle
    from forklift_core.sensors import scan_feed as sf

    bs = _bridge_scan()
    veh = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    feed = _Feed()
    permit = bs.ScanPermit(feed, mount=MOUNT, config_path=REPO / "config" / "real" / "obstacle_layer_real.yaml",
                           vehicle=veh, v_max_mps=veh.teleop_speed_limit_mps, worker=bs.InlineLayer())
    host, t_us, k = 10_000 * MS, 1_000_000, 0
    for i in range(50):  # 1 s: STATE every 20 ms, a scan every 100 ms, standing
        host += 20 * MS
        t_us += 20_000
        st = McuState(t_us, 1, 1, 0, Mode.ARMED, RejectReason.NONE, FaultFlag(0), 0, 0, 0.0, 0.0, 0.0, 0.0,
                      (0,) * 4, (0,) * 4, (0xC0,) * 4, 0, 0, StateFlag.DRIVERS_READY)
        permit.on_state(Sample(host, st), delay_s=0.03)
        if i % 5 == 4:
            angles, ranges = cast((0.0, 0.0, 0.0), WALLS + [BOX_AHEAD])
            stamp = host - 20 * MS
            feed.queue.append(sf.RealScan(k, stamp, host, host - stamp, angles, ranges, None,
                                          {"frame_id": "laser", "scan_time": 0.1, "time_increment": 0.1 / N_BEAMS,
                                           "range_min": 0.2, "range_max": 12.0, "sys_minus_mono_ns": 0}))
            k += 1
        permit.poll(host)
    if permit.snapshot is None:
        raise RuntimeError(f"the fixed scene published no layer: {permit.health()}")
    return permit, veh


def bundles(veh, margin):
    from forklift_core.safety.teleop_drive import bundle

    kmax = max(abs(float(c)) for c in veh.steering.curvature_range)
    return {"straight": bundle(0.0, 0.0, margin), "half": bundle(0.0, kmax / 2, margin),
            "one_end": bundle(0.0, kmax, margin), "end_to_end": bundle(-kmax, kmax, margin)}


def bench(repeats: int, margin: float, check_mps: float) -> dict:
    sys.path.insert(0, str(REPO / "tools"))
    import teleop_bridge

    from forklift_core.safety.teleop_drive import BundlePermit

    kernels = teleop_bridge.start_kernels()
    permit, veh = build_permit()
    out = {"kernels": kernels, "margin_inv_m": margin, "check_mps": check_mps, "repeats": repeats, "bundles": {}}
    for name, curvs in bundles(veh, margin).items():
        permit.bundle = BundlePermit(permit.layer.permission.config)
        permit(curvs, 1, check_mps)  # first use after the scene: not timed
        wall, cpu, why = [], [], set()
        for _ in range(repeats):
            permit.bundle = BundlePermit(permit.layer.permission.config)  # a new layer: every arc installed again
            t0, c0 = time.perf_counter(), time.thread_time()
            for d in (1, -1):
                why.add(permit(curvs, d, check_mps)[1])
            wall.append((time.perf_counter() - t0) * 1e3)
            cpu.append((time.thread_time() - c0) * 1e3)
        wall.sort()
        out["bundles"][name] = {
            "arcs": len(curvs), "wall_ms_median": round(statistics.median(wall), 2),
            "wall_ms_p90": round(wall[min(len(wall) - 1, int(0.9 * len(wall)))], 2),
            "wall_ms_max": round(wall[-1], 2), "cpu_ms_median": round(statistics.median(cpu), 2),
            "reasons": sorted(why)}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--repeats", type=int, default=20)
    ap.add_argument("--margin", type=float, default=None,
                    help="the bundle's curvature margin (default: TeleopLimits().curvature_margin_inv_m)")
    ap.add_argument("--check-mps", type=float, default=0.3)
    ap.add_argument("--json")
    args = ap.parse_args(argv)
    if args.margin is None:
        from forklift_core.safety.teleop_drive import TeleopLimits

        args.margin = TeleopLimits().curvature_margin_inv_m
    out = bench(args.repeats, args.margin, args.check_mps)
    print(f"kernels {out['kernels'].get('mode')} (warm-up {out['kernels'].get('warm_up_s')} s)")
    for name, b in out["bundles"].items():
        print(f"{name:11s} arcs {b['arcs']:3d}  both directions: median {b['wall_ms_median']:7.2f} ms  "
              f"p90 {b['wall_ms_p90']:7.2f}  max {b['wall_ms_max']:7.2f}  cpu {b['cpu_ms_median']:7.2f}")
    if args.json:
        Path(args.json).write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
