#!/usr/bin/env python3
"""Read-speed plan (docs/plans/2026-12-07-read-frame-speed.md 5) on the Jetson: the window reads before and after.

Run from the root of the tree being measured (``PYTHONPATH=src:.``); the same script serves the old tree (before
the change, ``serial`` only) and the new one (``serial`` and ``pool``):

  serial   every frame read one after another in this process, as the worker thread did (per-frame and window time)
  pool     the same windows through ``forklift_core.live.read_pool.ReadPool`` (new tree only; start time included)
  compare  two output folders: the same reads, read by read, pickle byte for byte

Windows: the B captures' first ``--b-frames`` frames read at stage B, the C captures' first ``--c-frames`` at stage C
(``b_openings_through=False``, the handoff these captures give), as the real feed's B 10 and C 15 windows.

  PYTHONPATH=src:. python jetson_bench.py serial --cap CAP --out OUT/old
  PYTHONPATH=src:. python jetson_bench.py pool   --cap CAP --out OUT/pool
  PYTHONPATH=src:. python jetson_bench.py compare OUT/old OUT/new   # from the new tree: unpickling imports it
"""
import argparse
import json
import os
import pickle
import statistics
import sys
import time
from pathlib import Path


def _windows(cap: Path, b_frames: int, c_frames: int):
    import yaml

    from forklift_core.perception.bundled_recognition import load_recognition_config
    from tools import bundled_pallet_model as model
    from tools import recognition_rejudge as R
    from tools.bundled_spec import build

    spec = build(yaml.safe_load(model.DEFAULT_MEASUREMENTS.read_text()))
    params = load_recognition_config(R.REPO / "config/real/recognition_bundled.yaml")["params"]
    out = []
    for d in sorted(p.parent for p in cap.glob("*/capture.json")):
        meta = R.without_truth(json.loads((d / "capture.json").read_text()))
        stage = "C" if "_C_" in d.name else "B"
        n = c_frames if stage == "C" else b_frames
        scenes = R._scenes(d, meta, None)[:n]  # noqa: SLF001
        out.append((d.name, stage, False if stage == "C" else None, scenes))
    return spec, params, out


def _env():
    import numpy as np

    return {"cpus": os.cpu_count(), "numpy": np.__version__, "python": sys.version.split()[0],
            "blas_env": {k: os.environ.get(k) for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS")}}


def serial(a) -> dict:
    from forklift_core.perception import bundled_decision as bd

    spec, params, windows = _windows(a.cap, a.b_frames, a.c_frames)
    rows, reads = [], {}
    for name, stage, through, scenes in windows:
        bd.read_frame(scenes[0], spec, stage=stage, params=params, b_openings_through=through)  # warm-up
        ts = []
        t0 = time.perf_counter()
        for i, s in enumerate(scenes):
            t = time.perf_counter()
            reads[(name, i)] = bd.read_frame(s, spec, stage=stage, params=params, b_openings_through=through)
            ts.append(time.perf_counter() - t)
        rows.append({"capture": name, "stage": stage, "frames": len(scenes), "window_s": time.perf_counter() - t0,
                     "frame_median_s": statistics.median(ts), "frame_max_s": max(ts)})
    return {"mode": "serial", "env": _env(), "windows": rows}, reads


def pool(a) -> dict:
    from forklift_core.live import read_pool as rp

    spec, params, windows = _windows(a.cap, a.b_frames, a.c_frames)
    t0 = time.perf_counter()
    p = rp.ReadPool(workers=a.workers).start()
    while p.state == "starting":
        time.sleep(0.05)
    start_s = time.perf_counter() - t0
    if p.state != "ready":
        raise SystemExit(f"pool {p.state}: {p.reason}")
    rows, reads = [], {}
    try:
        for name, stage, through, scenes in windows:
            t = time.perf_counter()
            got = p.read(scenes, spec, stage, params, through)
            rows.append({"capture": name, "stage": stage, "frames": len(scenes),
                         "window_s": time.perf_counter() - t})
            for i, r in enumerate(got):
                reads[(name, i)] = r
    finally:
        p.close()
    return {"mode": "pool", "env": _env(), "start_s": start_s, "reports": p.reports, "windows": rows}, reads


def compare(a) -> int:
    x = pickle.loads((a.a / "reads.pkl").read_bytes())
    y = pickle.loads((a.b / "reads.pkl").read_bytes())
    if x.keys() != y.keys():
        print(f"different frames: {sorted(x.keys() ^ y.keys())[:5]}")
        return 1
    diff = [k for k in x if pickle.dumps(x[k]) != pickle.dumps(y[k])]  # read by read: no sharing across reads
    print(f"{a.a} vs {a.b}: {len(x)} reads, {len(diff)} differ {diff[:5]}")
    return 1 if diff else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for cmd in ("serial", "pool"):
        s = sub.add_parser(cmd)
        s.add_argument("--cap", type=Path, required=True, help="a capture folder: <name>/capture.json + frames")
        s.add_argument("--out", type=Path, required=True)
        s.add_argument("--b-frames", type=int, default=10)
        s.add_argument("--c-frames", type=int, default=15)
        if cmd == "pool":
            s.add_argument("--workers", type=int, default=3)
    c = sub.add_parser("compare")
    c.add_argument("a", type=Path)
    c.add_argument("b", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "compare":
        return compare(a)
    result, reads = (serial if a.cmd == "serial" else pool)(a)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "reads.pkl").write_bytes(pickle.dumps(reads))
    (a.out / "bench.json").write_text(json.dumps(result, indent=1, default=str))
    for r in result["windows"]:
        extra = f" frame median {r['frame_median_s']:.2f} s" if "frame_median_s" in r else ""
        print(f"{a.cmd:6} {r['capture']:<22} {r['stage']} {r['frames']:>2} frames: window {r['window_s']:.1f} s{extra}")
    if a.cmd == "pool":
        print(f"pool start {result['start_s']:.1f} s, children {[(r['pid'], r['nice']) for r in result['reports']]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
