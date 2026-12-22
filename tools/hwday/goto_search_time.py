"""How long the goto client's look at the whole map takes on this machine, and what fewer scans or a wider heading step
would find instead (config/real/goto_look.yaml), on the looks of an earlier drive session. Reads files only.

    python tools/hwday/goto_search_time.py <drive_map.json of that session> <its goto_drive.json[.gz]> [--looks 6]
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "src"), str(REPO / "tools")]

SETTINGS = [(3, 1.0), (1, 1.0), (3, 2.0), (1, 2.0), (3, 3.0)]  # scans, step deg


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("drive_map", type=Path)
    ap.add_argument("record", type=Path)
    ap.add_argument("--looks", type=int, default=6, help="as many of the record's, evenly spread")
    ap.add_argument("--mount", type=float, nargs=3, default=(0.21, 0.0, 180.0), metavar=("X", "Y", "YAW_DEG"),
                    help="the LiDAR from the rear axle (config/real/lidar.yaml)")
    args = ap.parse_args(argv)
    import goto_drive as gd
    import teleop_site_map

    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey import goto as G
    from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher

    meta = json.loads(args.drive_map.read_text())
    map_id, data, origin, res = teleop_site_map.read_bundle(args.drive_map.resolve().parent / meta["bundle"], meta["map_id"])
    dmap = G.DriveMap(data, tuple(origin), float(res), tuple(meta["zone"]), map_id)
    mount = (args.mount[0], args.mount[1], math.radians(args.mount[2]))
    m = StandingMatcher(Footprint(1.29, 0.17, 0.36), mount,
                        StandingMatchConfig(range_max_m=gd.LOOK_RANGE_M, agree_m=gd.LOOK_AGREE_M, max_iterations=80))
    m.preset(dmap.wall_points())
    t = time.monotonic()
    m.fit()
    print(f"map fit {time.monotonic() - t:.1f} s, grid {data.shape}")
    with (gzip.open if args.record.suffix == ".gz" else open)(args.record, "rt") as f:
        looks = [q for q in json.load(f)["goto"]["looks"] if q.get("scans_mm")]
    looks = [looks[i] for i in sorted({round(k) for k in np.linspace(0, len(looks) - 1, min(args.looks, len(looks)))})]
    first: dict = {}
    for n, step in SETTINGS:
        search, took, said = G.MapSearch(dmap, mount, math.radians(step)), [], []
        for q in looks:
            scans = [(np.array([v / 1e3 if v else np.nan for v in r]), a0, da, (0.0, 0.0, 0.0)) for r, a0, da in q["scans_mm"][:n]]
            t = time.monotonic()
            got, _status = G.localize_map(m, search, [], scans=scans, driven_m=0.0)
            took.append(time.monotonic() - t)
            at = None if got.result is None else got.result.rear
            ref = first.setdefault(q["look_id"], at)
            said.append("none" if at is None else "several" if got.rivals else
                        "same" if ref is not None and G.same_place(at, ref) else "found" if ref is None else "ELSEWHERE")
        print(f"scans {n} step {step:.0f} deg: median {sorted(took)[len(took) // 2]:.1f} s, longest {max(took):.1f} s; "
              + ", ".join(f"{said.count(k)} {k}" for k in dict.fromkeys(said)))
    # every other look: about the place driven by and about the encoders' (here 0.2 m aside), no whole map
    for n in (3, 1):
        took, said = [], []
        for q in looks:
            at = first.get(q["look_id"])
            if at is None:
                continue
            scans = [(np.array([v / 1e3 if v else np.nan for v in r]), a0, da, (0.0, 0.0, 0.0)) for r, a0, da in q["scans_mm"][:n]]
            t = time.monotonic()
            said.append(m.look(at, scans, 2.5, commit=False, also=(at[0], at[1] + 0.2, at[2])).status)
            took.append(time.monotonic() - t)
        if took:
            print(f"scans {n}, about the two places: median {sorted(took)[len(took) // 2]:.1f} s, longest {max(took):.1f} s; "
                  f"{said.count('accepted')} of {len(said)} accepted")
    return 0


if __name__ == "__main__":
    sys.exit(main())
