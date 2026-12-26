"""How tight the truck really turned at each motor angle: the map's turn over the way rolled, from one drive's record.

    python tools/hwday/turn_radius.py ~/teleop_runs/teleop_<time>        (its teleop.jsonl and goto_drive.json)

A roll is one way, 0.3 m and more, with the motor angle within 2 degrees of where the roll began; its first 6 cm (the link's
play) are left out. The turn is the straight line through the places the scans gave (0.6 m apart and more); a roll without
them is not printed. The +- is what the places' headings being 1 degree out together makes of it: the longer the roll, the surer. Driven by hand it works once the truck knows its place on the map (goto_drive's ``by_hand``).
The planner's limit is 0.300 1/m; config/real/steer_link.yaml is measured to 16 degrees only.
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

import numpy as np

COUNTS_PER_REV = 4096 * 100.0  # config/real/vehicle.yaml wheel_counts
RADIUS_M = 0.127
STATE = re.compile(rb'"wheel_count_left": (-?\d+), "wheel_count_right": (-?\d+).*?"steering_rad": (-?[\d.eE+-]+)')
HOST = re.compile(rb'"host_ns": (\d+)')
SAME_DEG, SKIP_M, ROLL_M, APART_M, INLIERS, YAW_RAD = 2.0, 0.06, 0.30, 0.60, 0.7, math.radians(1.0)


def states(lines) -> np.ndarray:
    """[[s, way rolled m, motor deg], ...] of a teleop record's STATE rows."""
    rows = []
    for line in lines:
        m = STATE.search(line)
        h = HOST.search(line) if m else None
        if h:
            rows.append((int(h[1]) * 1e-9, (int(m[1]) + int(m[2])) / 2, math.degrees(float(m[3]))))
    s = np.array(rows, float).reshape(-1, 3)
    s = s[np.argsort(s[:, 0], kind="stable")]
    s[:, 1] = (s[:, 1] - (s[0, 1] if len(s) else 0.0)) * 2 * math.pi * RADIUS_M / COUNTS_PER_REV
    return s


def rolls(s: np.ndarray, looks: list) -> list:
    """[{t_s, motor_deg, way_m, curvature_inv_m, looks}, ...]; ``looks``: goto_drive.json's ``goto.live``."""
    good = [x for x in looks if x.get("taken") == "yes" and x.get("inlier_fraction", 0.0) >= INLIERS]
    at, yaw = np.array([x["stamp_s"] for x in good]), np.array([x["rear"][2] for x in good])
    t, way, q = s[:, 0], s[:, 1], s[:, 2]
    got, i = [], 0
    while i < len(s) - 1:
        j, gone = i, 0.0
        while j + 1 < len(s) and abs(q[j + 1] - q[i]) < SAME_DEG and t[j + 1] - t[j] < 0.5:
            step = way[j + 1] - way[j]
            if step * gone < 0.0:
                break
            gone += step
            j += 1
        if abs(gone) >= ROLL_M:
            k = i + int(np.argmax(np.abs(way[i:j + 1] - way[i]) >= SKIP_M))
            on = np.flatnonzero((at >= t[k]) & (at <= t[j]))
            w = np.interp(at[on], t, way)
            if len(on) >= 2 and abs(w[-1] - w[0]) >= APART_M:
                got.append({"t_s": float(at[on[0]]), "motor_deg": float(np.mean(q[k:j + 1])), "way_m": float(w[-1] - w[0]),
                            "curvature_inv_m": float(np.polyfit(w, np.unwrap(yaw[on]), 1)[0]),
                            "pm_inv_m": YAW_RAD / abs(float(w[-1] - w[0])), "looks": len(on)})
        i = max(j, i + 1)
    return got


def main(argv) -> int:
    folder = Path(argv[0])
    with open(folder / "teleop.jsonl", "rb") as f:
        s = states(f)
    looks = (json.loads((folder / "goto_drive.json").read_text()).get("goto") or {}).get("live") or []
    got = rolls(s, looks)
    print("모터각(도)   간 거리(m)   곡률(1/m)     ±     반경(m)   지도 자리")
    for r in sorted(got, key=lambda r: r["motor_deg"]):
        k = r["curvature_inv_m"]
        print(f"{r['motor_deg']:+9.1f} {r['way_m']:+11.2f} {k:+11.3f} {r['pm_inv_m']:7.3f} {1 / abs(k) if k else math.inf:9.2f} {r['looks']:8d}")
    if not got:
        print("지도 자리가 0.6 m 넘게 이어진 구간이 없습니다. 지도에서 자리를 찾은 뒤에, 양 끝에서 1초씩 서면서 다시 돌아 주세요.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
