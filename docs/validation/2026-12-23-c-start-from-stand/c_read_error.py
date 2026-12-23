#!/usr/bin/env python3
"""How far off is C's registered face, by the lens's distance and the face's yaw? CPU scenes of the 2026-12-17 range study
(its seed band, from 1,460,000), read and decided as the operating C does (``read_frame`` stage C, ``c_decide``), B's face
the true one. Renderer noise only: it shows what the yaw adds, not the camera's own bias (README).

  PYTHONPATH=src python c_read_error.py --out OUT.json --jobs N [--scenes K]
"""
import os

for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "NUMBA_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import argparse
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[2]), str(HERE.parents[2] / "src"), str(HERE.parent / "2026-12-17-pallet-pick-range")]
import pick_range as PR  # noqa: E402

SEED = 1_460_000
LENS_M, YAW_DEG = (0.6, 0.8, 1.0, 1.1), (0.0, 10.0, 20.0, 30.0)


def one(task):
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import bundled_recognition as br
    from tools import bundled_scenes as S
    from tools import scene_rig as R

    lens, yaw_deg, k = task
    spec, cfg = PR._spec(), PR._cfg()["decision"]
    params = br.load_recognition_config(PR.REPO / "config/real/recognition_bundled.yaml")["params"]
    seed = SEED + int(lens * 100) * 100 + int(yaw_deg) + 5000 * k
    rng = np.random.default_rng(seed)
    yaw = math.radians(yaw_deg) * (1 if k % 2 else -1)
    side = float(rng.uniform(-0.05, 0.05))
    # the face's centre ``lens`` before the lens along the way in, ``side`` off it
    fx, fy = lens * math.cos(yaw) - side * math.sin(yaw), lens * math.sin(yaw) + side * math.cos(yaw)
    d = spec.deck_depth_m / 2
    boxes = PR._place(S._pallet_local(spec, face="a"), fx + d * math.cos(yaw), fy + d * math.sin(yaw), yaw)
    reads = [bd.read_frame(R.render(boxes, camera=S.CAMERA, noise_k=S.NOISE_K, noise_seed=seed * 100 + i,
                                    min_range_m=S.MIN_RANGE_M, intrinsics=S.INTRINSICS_848), spec, stage="C",
                           params=params, b_openings_through=True) for i in range(int(cfg["n_c_frames"]))]
    got = bd.c_decide(reads, (fx, fy, yaw), (cfg["c_search_half_m"], cfg["c_search_half_deg"]), cfg,
                      deck_depth_m=spec.deck_depth_m)
    out = {"lens_m": lens, "yaw_deg": yaw_deg, "k": k, "status": got.status, "votes": got.votes,
           "confidence": got.confidence, "flags": list(got.flags), "err": None}
    if got.face is not None:
        x, y, w = got.face
        dx, dy = x - fx, y - fy
        out["err"] = [-math.sin(yaw) * dx + math.cos(yaw) * dy, math.cos(yaw) * dx + math.sin(yaw) * dy,
                      math.degrees(math.remainder(w - yaw, math.tau))]  # aside, farther, deg
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--scenes", type=int, default=10)
    a = ap.parse_args()
    work = [(d, w, k) for d in LENS_M for w in YAW_DEG for k in range(a.scenes)]
    with ProcessPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(one, work, chunksize=1))
    a.out.write_text(json.dumps(rows))
    for d in LENS_M:
        for w in YAW_DEG:
            mine = [r for r in rows if (r["lens_m"], r["yaw_deg"]) == (d, w)]
            e = np.abs(np.array([r["err"] for r in mine if r["err"]] or [[math.nan] * 3]))
            print(f"{d:.1f} m {w:4.0f} deg: read {sum(r['err'] is not None for r in mine)}/{len(mine)} "
                  f"(high {sum(r['confidence'] == 'high' and r['err'] is not None for r in mine)}); most aside {e[:, 0].max() * 1000:.0f} mm, "
                  f"along {e[:, 1].max() * 1000:.0f} mm, {e[:, 2].max():.1f} deg", flush=True)


if __name__ == "__main__":
    main()
