#!/usr/bin/env python3
"""The steering's straight-ahead angle q0, rolling backlash and a proposed curvature table from a teleop bridge record
and a D435i IMU record taken together (steering plan 2026-12-09 section 3; forklift_core.plant.steer_yaw).

    steer_yaw_fit.py --teleop teleop.jsonl --imu imu.jsonl [--out fit.json] [--vehicle config/real/vehicle.yaml]
                     [--distance-scale K]

It only proposes: the table goes into config/real/vehicle.yaml by hand after reading the report. ``--distance-scale``
multiplies the left wheel's distance (tape metres / the report's straight-run ds_left_m) when the tape check says the
encoder's distance is off. Exit 0 with a usable q0 and table, 1 with the problems listed, 2 for a refused input.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

from forklift_core.plant import steer_yaw as sy
from forklift_core.plant.real_vehicle import load_real_vehicle

ROOT = Path(__file__).resolve().parents[1]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--teleop", required=True, type=Path)
    ap.add_argument("--imu", required=True, type=Path)
    ap.add_argument("--vehicle", type=Path, default=ROOT / "config/real/vehicle.yaml")
    ap.add_argument("--distance-scale", type=float, default=1.0)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    if not (a.distance_scale > 0 and math.isfinite(a.distance_scale)):
        print("--distance-scale must be a positive number", file=sys.stderr)
        return 2
    veh = load_real_vehicle(a.vehicle)
    m_per_count = 2 * math.pi * veh.wheel_radius_m[0] / veh.counts_per_wheel_rev[0]
    try:
        st, imu = sy.load_state(a.teleop), sy.load_imu(a.imu)
        v = sy.left_speed(st, m_per_count)
        windows = sy.still_windows(st, v)
        biases, up = sy.bias_and_up(imu, windows)
    except ValueError as e:
        print(f"REFUSED: {e}", file=sys.stderr)
        return 2
    rows = sy.segment_rows(st, imu, biases, up, metres_per_count=m_per_count, track_m=veh.track_m,
                           distance_scale=a.distance_scale)
    res = sy.fit(rows, end_q=(veh.steering.angles_rad[0], veh.steering.angles_rad[-1]))
    report = {"teleop": str(a.teleop), "imu": str(a.imu), "vehicle": str(a.vehicle),
              "calibration_id": veh.calibration_id, "distance_scale": a.distance_scale,
              "metres_per_count_left": m_per_count, "track_m": veh.track_m, "up_axis": up.tolist(),
              "still_windows": [{"t_ns": b["t_ns"], "bias_rad_s": b["bias"].tolist()} for b in biases],
              "segments": rows, **{k: v for k, v in res.items()}}
    print(f"still windows {len(biases)}, up axis {[round(x, 3) for x in up]}")
    print(f"{'t0 s':>8} {'dur':>5} {'q':>8} {'from':>7} {'ds_L m':>7} {'v m/s':>6} {'dpsi':>8} {'kappa':>8}")
    t_first = int(st.t_ns[0])
    for r in rows:
        print(f"{(r['t0_ns'] - t_first) / 1e9:8.1f} {r['duration_s']:5.1f} {r['q_rad']:+8.4f} {r['approach']:>7} "
              f"{r['ds_left_m']:7.3f} {r['speed_mps']:6.3f} {r['dpsi_rad']:+8.4f} {r['kappa_inv_m']:+8.4f}")
    q0 = res["q0_rad"]
    print(f"q0 {q0 if q0 is None else round(q0, 4)} rad (above {res['q0_by_approach_rad']['above']}, below "
          f"{res['q0_by_approach_rad']['below']}), rolling backlash {res['b_roll_rad']}")
    for r in res["kappa_residual"]:
        print(f"  q {r['q_rad']:+.3f}: half difference of the two approaches {r['half_difference_inv_m']:.4f} 1/m")
    if res["table"] is not None:
        print("proposed steering_map (kind: table): " + sy.table_yaml(res["table"]))
    for p in res["problems"]:
        print(f"PROBLEM: {p}")
    if a.out is not None:
        a.out.write_text(json.dumps(report, indent=1, default=float) + "\n", encoding="utf-8")
    return 0 if q0 is not None and res["table"] is not None and not res["problems"] else 1


if __name__ == "__main__":
    sys.exit(main())
