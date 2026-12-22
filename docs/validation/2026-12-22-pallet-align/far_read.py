"""How far off the bundled pallet is read on the 2026-10-16 D435i captures (42 cm face, hand-placed square before the
lens, no measured truth) with today's reader, by distance: per frame and per look (8 frames, as tools/hwday/pallet_look).
Reads as pallet_look counts them: within the window of the nominal place, confirmed or stopped only by SOFT reasons.
The offsets are against the nominal place (distance taped, sideways 0, square), so a constant part may be the placing.

    python docs/validation/2026-12-22-pallet-align/far_read.py CAPTURES --out rows.jsonl --jobs 24"""
import argparse
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO), str(REPO / "src"), str(REPO / "tools"),
                str(REPO / "docs/validation/2026-11-07-e4-toy-pallet-diagnosis")]
SOFT = {"opening_blocked", "opening_unobserved", "lane_unobserved", "exterior_unobserved"}
WINDOW, LOOK = (0.60, 0.60, 30.0), 8


def one(task):
    path, meta, stage = task
    import near_refit_compare as N
    import yaml
    from PIL import Image

    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception.bundled_recognition import load_recognition_config
    from tools.bundled_spec import DEFAULT_MEASUREMENTS, build

    spec = build(yaml.safe_load(Path(DEFAULT_MEASUREMENTS).read_text()))
    spec = spec[0] if isinstance(spec, tuple) else spec
    params = load_recognition_config(REPO / "config/real/recognition_bundled.yaml")["params"]
    scene = N.toy_input(meta, np.asarray(Image.open(path)))[0]
    t = np.asarray(scene.base_from_optical.translation_m, float)
    read = bd.read_frame(scene, spec, stage=stage, params=params, b_openings_through=True)
    d = float(meta["setup"]["distance_m"])
    got = []
    for e in read.entries:
        off = (e.x - t[0] - d, e.y - t[1], math.degrees(e.yaw))
        if e.evidence_only or any(abs(v) > w for v, w in zip(off, WINDOW, strict=True)):
            continue
        got.append({"off": [round(v, 4) for v in off], "identity": e.identity, "reasons": list(e.reasons),
                    "sure": e.identity.startswith("confirmed") or bool(e.reasons) and set(e.reasons) <= SOFT})
    return {"capture": Path(path).parent.name, "frame": Path(path).name, "stage": stage, "distance_m": d, "reads": got,
            "counts": {str(k): int(v) for k, v in dict(read.counts).items()}}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=1)
    a = ap.parse_args()
    work = []
    for cap in sorted(a.data.glob("toy_*")):
        meta = json.loads((cap / "capture.json").read_text())
        work += [(str(p), meta, st) for st in ("B", "C") for p in sorted(cap.glob("z16_*.png"))]
    with ProcessPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(one, work, chunksize=2))
    a.out.write_text("".join(json.dumps(r) + "\n" for r in rows))
    for key in sorted({(r["capture"], r["stage"]) for r in rows}):
        mine = [r for r in rows if (r["capture"], r["stage"]) == key]
        for name, pick in (("sure", lambda x: x["sure"]), ("any", lambda x: True)):
            one_each = [[x["off"] for x in r["reads"] if pick(x)] for r in mine]
            offs = [o[0] if len(o) == 1 else None for o in one_each]
            looks = [[o for o in offs[i:i + LOOK] if o] for i in range(0, len(offs) - LOOK + 1, LOOK)]
            med = [np.median(np.array(k), 0).round(3).tolist() for k in looks if len(k) >= 2]
            print(f"{key[0]:14s} {key[1]} {name:4s} frames {sum(o is not None for o in offs)}/{len(offs)} looks "
                  f"{len(med)}/{len(looks)} medians {med}", flush=True)
        why = {}
        for r in mine:
            for x in r["reads"]:
                for q in x["reasons"]:
                    why[q] = why.get(q, 0) + 1
            for k, v in r["counts"].items():
                why[k] = why.get(k, 0) + v
        print("   ", dict(sorted(why.items(), key=lambda kv: -kv[1])[:7]), flush=True)


if __name__ == "__main__":
    main()
