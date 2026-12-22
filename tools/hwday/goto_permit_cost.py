#!/usr/bin/env python3
"""What the goto's floor permit costs a cycle on this machine, the survey fallback on against off (plan
docs/plans/2026-12-22-goto-permit-survey-fallback.md 6). Under a minute; no port, no console, no motor.

    PYTHONPATH=src python tools/hwday/goto_permit_cost.py [--cycles 300]

The real bridge's permit (``tools/bridge_scan.ScanPermit``, the operating kernels) drives 0.13 m/s through a fixed
synthetic room and is asked both ways every cycle, as when the last speed and the asked one differ. ``on``: the LiDAR
where ``config/real/lidar.yaml`` puts it with only the front half round given (the real one looks all round: more is
left to the survey here than there), the settings of ``config/real/goto_permit_fallback.yaml``, the memory of seen
obstacles full.
``off``: the fallback disabled and the whole surroundings seen, so its arcs are walked as far. Each line is the time of
one cycle's STATE and scan step, substitution and answers together, begun every 20 ms as the loop does (without the rest
between, a processor kept busy looks faster than it is), the layer refreshed by its own worker thread beside it.

Run it again after any change of the permit's rules, not of its code alone: on 2026-12-22 the Jetson was timed at 12:43,
unseen cells stopped holding a goto at 15:49 (every arc then walked to its end, 0.4 to 1.6 ms), and the truck stopped by
``loop_slow`` at 17:46.

The loop stops the truck (``loop_slow``) at three cycles over 40 ms within a second. The last line says OVER when the
third longest ``on`` cycle of any second passes 25 ms: the other 15 ms are an estimate for the rest of the loop, not
measured here. Then set ``enabled: false`` in ``config/real/goto_permit_fallback.yaml`` and start the console again:
the goto goes on, stopping short of some spots.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
for p in (REPO / "tools" / "hwday", REPO / "tools", REPO / "src"):
    sys.path.insert(0, str(p))

CYCLE_S = 0.02
BUDGET_MS, SECOND = 25.0, 50  # a second is 50 cycles
SPEED = 0.13
ARCS = {"narrow": [-0.05, 0.0, 0.05], "wide": [round(-0.45 + 0.05 * k, 2) for k in range(11)],
        "widest": [round(-0.45 + 0.05 * k, 2) for k in range(19)]}  # the most one answer took on the truck, 2026-12-22


def run(kind: str, cycles: int) -> dict:
    import permit_install_bench as room

    from forklift_core.live import real_teleop as rt
    from forklift_core.mcu_link.messages import (
        FaultFlag,
        McuState,
        Mode,
        RejectReason,
        StateFlag,
    )
    from forklift_core.plant.bringup import Sample
    from forklift_core.plant.real_vehicle import load_real_vehicle
    from forklift_core.sensors import scan_feed as sf
    from forklift_core.survey import permit_fallback as pf
    from forklift_core.survey.goto import DriveMap

    bs = room._bridge_scan()
    veh = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    feed = room._Feed()
    lidar = yaml.safe_load((REPO / "config" / "real" / "lidar.yaml").read_text(encoding="utf-8"))["mount"]
    mount = (*map(float, lidar["xyz"]), 0.0)  # its yaw only names the beams: 0 here
    permit = bs.ScanPermit(feed, mount=mount, config_path=REPO / "config" / "real" / "obstacle_layer_real.yaml",
                           vehicle=veh, v_max_mps=rt.vehicle_max_axle_mps(veh),
                           mask_deg=[(-180.0, -90.0), (90.0, 180.0)] if kind == "on" else None)
    data = np.zeros((280, 300), dtype=np.int8)  # the room, free: x -7..8, y -7..7
    cfg = pf.load_config(REPO / "config" / "real" / "goto_permit_fallback.yaml", real=True)
    permit.set_fallback(dataclasses.replace(cfg, enabled=kind == "on"),
                        DriveMap(data, (-7.0, -7.0, 0.0), 0.05, (-6.9, 7.9, -6.9, 6.9), "cost"))
    host, t_us, k, x, counts, due = 10_000 * room.MS, 1_000_000, 0, 0.0, [0.0, 0.0], 0.0

    def cycle(speed):
        nonlocal host, t_us, k, x, due
        host, t_us, x = host + 20 * room.MS, t_us + 20_000, x + speed * 0.02
        for i in (0, 1):
            counts[i] += speed * 0.02 / veh.wheel_radius_m[i] * veh.counts_per_wheel_rev[i] / (2 * math.pi)
        st = McuState(t_us, 1, 1, 0, Mode.ARMED, RejectReason.NONE, FaultFlag(0), round(counts[0]), round(counts[1]),
                      0.0, 0.0, 0.0, 0.0, (0,) * 4, (0,) * 4, (0xC0,) * 4, 0, 0, StateFlag.DRIVERS_READY)
        due = max(due + CYCLE_S, time.perf_counter())
        time.sleep(max(0.0, due - time.perf_counter()))
        t0 = time.perf_counter()
        permit.on_state(Sample(host, st), delay_s=0.03)
        if t_us % 100_000 == 0:
            angles, ranges = room.cast((x + mount[0] - room.MOUNT[0], 0.0, 0.0), room.WALLS)
            stamp = host - 20 * room.MS
            feed.queue.append(sf.RealScan(k, stamp, host, host - stamp, angles, ranges, None,
                                          {"frame_id": "laser", "scan_time": 0.1, "time_increment": 0.1 / room.N_BEAMS,
                                           "range_min": 0.2, "range_max": 12.0, "sys_minus_mono_ns": 0}))
            k += 1
        permit.poll(host)
        return t0

    for _ in range(10):
        cycle(0.0)
    permit.set_strict(True)
    for _ in range(50):
        cycle(0.0)

    def look():
        w = permit.wheel_pose.view()
        permit.put_fix({"look_id": f"k{k}", "status": "accepted", "corr": [0.0, 0.0, 0.0], "restarts": w["restarts"],
                        "driven_m": w["driven_m"], "stamp_s": w["stamp_s"], "ambiguous": False})

    look()
    if kind == "on":  # the whole memory in use but where the truck drives
        m = permit.fb_seen
        c = m.occ_s.shape[0] // 2
        far = np.ones_like(m.occ_s, dtype=bool)
        far[c - 160:c + 160, c - 160:c + 160] = False
        m.occ_s[far], m.occ_path[far] = 1.0, permit.driven_m
    out = {}
    for name, curvs in ARCS.items():
        ms, on_map, walked, limits, per_arc = [], [], [], [], []
        for n in range(cycles):
            if n % 50 == 49:
                look()
            t0 = cycle(SPEED if n % 2 == 0 else -SPEED)
            answers = [permit(curvs, d, SPEED) for d in (1, -1)]
            ms.append((time.perf_counter() - t0) * 1e3)
            limits.append(min(a[0] for a in answers))
            made = permit.bundle.take_installs()
            if made is not None:
                per_arc.append(made["cpu_ms"] / sum(made["arcs"]))
            view = permit.fallback_view()
            on_map.append(permit.unseen_shown and view is not None and view["off"] is None)
            walked += [perm.path_check.verified_m for e in permit.bundle._cache.values() for _, perm in e["perms"]]
        out[name] = {"arcs": len(curvs), "p50": float(np.percentile(ms, 50)), "p99": float(np.percentile(ms, 99)),
                     "max": max(ms), "third": max(sorted(ms[k:k + SECOND])[-3] for k in range(max(1, len(ms) - SECOND))),
                     "arc_ms": float(np.median(per_arc)), "on_map": float(np.mean(on_map)), "walked_m": float(np.median(walked)), "open": float(np.mean(np.array(limits) > 0.0))}
    permit.close()
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cycles", type=int, default=300)
    args = ap.parse_args(argv)
    import teleop_bridge

    kernels = teleop_bridge.start_kernels()
    print(f"kernels {kernels.get('mode')} (warm-up {kernels.get('warm_up_s')} s)")
    import permit_install_bench  # noqa: F401  -- before the freeze, as the bridge has its modules by then

    teleop_bridge.freeze_startup()  # without it a full collection falls inside a cycle here, not in the bridge
    worst = 0.0
    for kind in ("off", "on"):
        for name, r in run(kind, args.cycles).items():
            print(f"{kind:3s} {name:6s} arcs {r['arcs']:2d}  p50 {r['p50']:6.2f} ms  p99 {r['p99']:6.2f}  max "
                  f"{r['max']:6.2f}  an arc {r['arc_ms']:.2f}  walked {r['walked_m']:.2f} m  on the map {100 * r['on_map']:.0f} %  let go {100 * r['open']:.0f} %")
            if kind == "on":
                worst = max(worst, r["third"])
    print(f"GOTO_PERMIT_COST {'OVER' if worst > BUDGET_MS else 'OK'}: third longest cycle of the worst second "
          f"{worst:.1f} ms, limit {BUDGET_MS:.0f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
