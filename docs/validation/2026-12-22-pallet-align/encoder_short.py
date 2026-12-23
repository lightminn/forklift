"""How far the rear counts' turn is off the gyro's over a short roll, from where the truck stood (the 2026-12-21 rolls,
data/jetson_check/2026-12-21/steer_yaw-main{b,c}: teleop_cut.jsonl + imu.jsonl): what the way in is held on, and what a
straight motor angle would be learned from (docs/plans/2026-12-22-pallet-align-insert.md; Codex plan review r1 P1-2).

    python encoder_short.py FOLDER ... [--json out.json]

Per roll and per window [from, to] m of the mean travel since standing: the counts' turn and the gyro's, deg, and the
difference in proportion taken out (counts = GAIN x gyro + rest)."""
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src"))
from forklift_core.plant import steer_yaw as sy  # noqa: E402
from forklift_core.sensors import gyro_yaw as g  # noqa: E402

M, TRACK = 2 * math.pi * 0.127 / (4096 * 100.0), 0.53  # config/real/vehicle.yaml
WINDOWS = ((0.0, 0.15), (0.0, 0.40), (0.15, 0.55), (0.0, 0.8), (0.6, 0.75), (0.6, 1.0), (0.6, 1.4))


def rolls(folder: Path):
    src = next(p for p in (folder / "teleop_cut.jsonl", folder / "teleop.jsonl") if p.exists())
    st, imu = sy.load_state(src), sy.load_imu(folder / "imu.jsonl")
    v = sy.left_speed(st, M)
    windows = []
    for w in sy.still_windows(st, v):  # someone at the truck while its wheels stood: that window is no bias
        try:
            sy.bias_and_up(imu, [w])
        except ValueError:
            continue
        windows.append(w)
    bias, up = sy.bias_and_up(imu, windows)
    right = {}
    for line in open(src):
        if '"wheel_count_right"' in line:
            r = json.loads(line)
            right[r["mcu_time_us"]] = (r.get("host_ns"), r["wheel_count_right"])
    pairs = sorted((h, c) for h, c in right.values() if h)
    t_r, c_r = np.array([p[0] for p in pairs]), np.array([p[1] for p in pairs], float)
    for i0, i1 in sy._runs(np.abs(v) > 0.0):
        a, b = max(i0 - 1, 0), min(i1, len(v) - 1)
        if abs(st.count_l[b] - st.count_l[a]) * M < 1.0:
            continue
        t = st.t_ns[a:b + 1]
        left = (st.count_l[a:b + 1] - st.count_l[a]) * M
        rr = np.interp(t, t_r, c_r)
        rr = (rr - rr[0]) * M
        s = np.abs(left + rr) / 2
        for lo, hi in WINDOWS:
            i, j = int(np.searchsorted(s, lo)), int(np.searchsorted(s, hi))
            if j >= len(s) or j <= i:
                continue
            y = g.yaw_change(imu.gyro_t_ns, imu.gyro, bias, up, t[i], t[j], gap_s=0.1)
            if y is None:
                continue
            enc = ((rr[j] - rr[i]) - (left[j] - left[i])) / TRACK
            q = st.q[a + i:a + j + 1]
            yield {"roll_s": round(t[0] / 1e9, 1), "dir": "fwd" if left[-1] > 0 else "rev", "window": [lo, hi],
                   "motor_deg": round(math.degrees(float(np.median(q))), 2), "motor_moved_deg": round(math.degrees(float(np.ptp(q))), 2),
                   "gyro_deg": round(math.degrees(y), 3), "enc_deg": round(math.degrees(enc), 3)}


def main(argv):
    out = argv[argv.index("--json") + 1] if "--json" in argv else None
    folders = [a for k, a in enumerate(argv) if a != "--json" and (k == 0 or argv[k - 1] != "--json")]
    rows = [{"record": Path(f).name, **r} for f in folders for r in rolls(Path(f))]
    print("window [m]    all: rolls  gain  rest sd (deg)   | near straight (motor within 4 deg): rolls  off median  sd  worst (deg)")
    for w in WINDOWS:
        mine = [r for r in rows if r["window"] == list(w)]
        gy, en = (np.array([r[k] for r in mine]) for k in ("gyro_deg", "enc_deg"))
        k = float(gy @ en / (gy @ gy))
        d = np.array([r["enc_deg"] - r["gyro_deg"] for r in mine if abs(r["motor_deg"]) < 4.0])
        print(f"{w[0]:.2f}-{w[1]:.2f}  {len(mine):3d}  {k:.3f}  {np.std(en - k * gy):.3f}   | {len(d):2d}  {np.median(d):+.3f}  "
              f"{np.std(d):.3f}  {max(d, key=abs):+.3f}")
    if out:
        Path(out).write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
