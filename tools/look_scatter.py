"""The goto's standing-look repeatability on a real survey record (plan 2026-12-22 goto-permit-survey-fallback, 5).

For every stand of the record (wheel counts unchanged for ``--stand-s``), the stand's scans are cut into looks of
``--per-look`` consecutive scans; each look is matched against the survey map's walls (the goto client's own
``StandingMatcher`` preset as it presets it) from the last survey node before the stand's end carried by the rear
encoders, as the client carries its belief. The spread of the
accepted looks of one stand about their mean is the matcher's repeatability where the truck really stood still. A
spread cannot see a bias (the map built from the same scans, the mount's error): the fallback's real bounds add a
margin on top (config/real/goto_permit_fallback.yaml says by how much).

    python tools/look_scatter.py <survey folder with survey.jsonl, map.npz, nodes.csv, fit.json> [--json out]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))
sys.path.insert(0, str(REPO / "tools"))


def stands(states, stand_s):
    """[(t0_ns, t1_ns)] where both wheel counts stood unchanged for at least ``stand_s``."""
    out, start, last = [], None, None
    for t, c in states:
        if last is None or c != last:
            if start is not None and t - start >= stand_s * 1e9:
                out.append((start, t))
            start, last = t, c
    if start is not None and states and states[-1][0] - start >= stand_s * 1e9:
        out.append((start, states[-1][0]))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("folder", type=Path)
    ap.add_argument("--stand-s", type=float, default=3.0)
    ap.add_argument("--per-look", type=int, default=3)
    ap.add_argument("--max-looks", type=int, default=12, help="looks per stand, spread evenly over it")
    ap.add_argument("--footprint", type=float, nargs=3, default=(1.29, 0.17, 0.36))
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)

    from forklift_core.live.survey_scans import walk
    from forklift_core.planning.geometry import Footprint
    from forklift_core.plant.real_vehicle import load_real_vehicle
    from forklift_core.sensors.scan_feed import ScanFeed
    from forklift_core.survey.goto import DriveMap, WheelCountPose
    from forklift_core.survey.permit_fallback import compose, invert
    from forklift_core.survey.standing_match import StandingMatcher

    fit = json.loads((a.folder / "fit.json").read_text())
    lx, ly, _lz, lyaw = fit["settings"]["laser_xyz_yaw"]
    z = np.load(a.folder / "map.npz")
    dmap = DriveMap(z["data"], tuple(float(v) for v in z["origin"]), float(z["resolution_m"]), (-1e9, 1e9, -1e9, 1e9))
    nodes = [(float(r["stamp_s"]), (float(r["x"]), float(r["y"]), float(r["yaw"])))
             for r in csv.DictReader((a.folder / "nodes.csv").read_text(encoding="utf-8").splitlines())]

    veh = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    odo, track = WheelCountPose(float(veh.track_m), tuple(veh.wheel_radius_m), tuple(veh.counts_per_wheel_rev)), []
    states, scans = [], []
    for _n, row, recv, scan in walk([a.folder / "survey.jsonl"], ScanFeed()):
        if row.get("t") == "state" and row.get("wheel_count_left") not in (None, "None"):
            c = (int(row["wheel_count_left"]), int(row["wheel_count_right"]))
            t = int(row["host_ns"])
            states.append((t, c))
            odo.update(boot_id=int(row["boot_id"]), mcu_time_us=int(row["mcu_time_us"]), count_left=c[0],
                       count_right=c[1], both_ok=True, stamp_s=t / 1e9)
            v = odo.view()
            if v is not None and v.get("x_m") is not None:
                track.append((t / 1e9, (v["x_m"], v["y_m"], v["yaw_rad"]), v["restarts"]))
        elif scan is not None and len(scan.angles) > 1:
            ang = np.asarray(scan.angles, float)
            scans.append((int(recv), (np.asarray(scan.ranges, float), float(ang[0]),
                                      float((ang[-1] - ang[0]) / (len(ang) - 1)))))
    times = np.asarray([t for t, *_ in track])

    def wheel_at(t_s):
        k = int(np.searchsorted(times, t_s, side="right")) - 1
        return track[max(k, 0)]

    m = StandingMatcher(Footprint(*a.footprint), (lx, ly, lyaw))
    m.preset(dmap.wall_points())  # never committed to: every look meets the same reference
    rows = []
    pool = ProcessPoolExecutor(a.jobs)
    for t0, t1 in stands(states, a.stand_s):
        before = [(s, p) for s, p in nodes if s * 1e9 <= t1]
        if not before:
            continue
        (_, wn, rn), (_, ws, rs) = wheel_at(before[-1][0]), wheel_at(t0 / 1e9 + 0.3)
        if rn != rs:
            continue
        seed = compose(before[-1][1], compose(invert(wn), ws))
        inside = [sc for t, sc in scans if t0 + 0.3e9 <= t <= t1]  # the first 0.3 s: the truck may still settle
        looks = [inside[k:k + a.per_look] for k in range(0, len(inside) - a.per_look + 1, a.per_look)]
        if len(looks) > a.max_looks:
            looks = [looks[int(k)] for k in np.linspace(0, len(looks) - 1, a.max_looks)]
        got, why = [], {}
        # 1 m of path: the client's look spacing, its bound
        for res in pool.map(partial(m.look, seed, driven_m=1.0, commit=False), looks):
            if res.status == "accepted":
                got.append(res.rear)
            else:
                why[res.reason] = why.get(res.reason, 0) + 1
        if len(got) < 2:
            rows.append({"t0_s": t0 / 1e9, "dur_s": (t1 - t0) / 1e9, "looks": len(looks), "accepted": len(got),
                         "refused": why})
            continue
        p = np.asarray(got)
        mx, my = p[:, 0].mean(), p[:, 1].mean()
        myaw = math.atan2(np.sin(p[:, 2]).mean(), np.cos(p[:, 2]).mean())
        d = np.hypot(p[:, 0] - mx, p[:, 1] - my)
        dy = np.abs(np.remainder(p[:, 2] - myaw + math.pi, 2 * math.pi) - math.pi)
        rows.append({"t0_s": round(t0 / 1e9, 2), "dur_s": round((t1 - t0) / 1e9, 2), "looks": len(looks),
                     "accepted": len(got), "pos_max_m": round(float(d.max()), 4), "pos_rms_m": round(float(np.sqrt((d ** 2).mean())), 4),
                     "yaw_max_deg": round(math.degrees(float(dy.max())), 3),
                     "seed_to_mean_m": round(math.hypot(mx - seed[0], my - seed[1]), 3),
                     "seed_to_mean_deg": round(math.degrees(abs(math.remainder(myaw - seed[2], 2 * math.pi))), 2),
                     "refused": why})
    pool.shutdown()
    used = [r for r in rows if "pos_max_m" in r]
    summary = {"stands": len(rows), "stands_with_2_accepted": len(used),
               "looks_accepted": sum(r["accepted"] for r in rows), "looks": sum(r["looks"] for r in rows),
               "pos_max_m": max((r["pos_max_m"] for r in used), default=None),
               "pos_p90_of_stand_max_m": (float(np.percentile([r["pos_max_m"] for r in used], 90)) if used else None),
               "yaw_max_deg": max((r["yaw_max_deg"] for r in used), default=None),
               "yaw_p90_of_stand_max_deg": (float(np.percentile([r["yaw_max_deg"] for r in used], 90)) if used else None)}
    out = {"folder": str(a.folder), "settings": {"stand_s": a.stand_s, "per_look": a.per_look,
                                                 "laser_xyz_yaw": fit["settings"]["laser_xyz_yaw"]},
           "summary": summary, "stands": rows}
    print(json.dumps(summary, indent=1))
    if a.json:
        a.json.write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
