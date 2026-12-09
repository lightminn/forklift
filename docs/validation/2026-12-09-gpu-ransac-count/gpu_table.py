#!/usr/bin/env python3
"""Plan docs/plans/2026-12-09-gpu-ransac-count.md 5: the RANSAC counts on the CPU (``off``) or the GPU (``on``,
``BundledParams.ransac_count_gpu``), read by read, on a recorded run's captures.

Modes:
- ``operate DATA --variant off|on [--verify-counts]``: ``recognition_rejudge.operate`` in this process (equal_table's
  2026-12-08 path). Each read logs its input (sha256 of the depth image, stage, width, ``b_openings_through``), the
  sha256 of its ``FrameRead`` and of its candidates, its time and the GPU counter's totals of that read.
  ``--verify-counts`` (``on`` only, slow) also counts every GPU call's candidates with the CPU loop's expression and
  logs the calls whose whole count vector differs (Codex plan round 1 P2-3: a loser's wrong count does not change
  the winner, so the read hash alone would not show it).
- ``pool DATA --variant on``: the windows of every capture (B 10 frames, open; C 15, openings through) read by a
  real ``read_pool.ReadPool`` (3 children, BLAS 1, nice 10, the real stall limit), then the same windows read here
  on the CPU; per window the wall time, the pool's state and the frames' hashes on both sides; the children's own
  per-read GPU totals by PID (``gpu_pool_child.py``); the lowest MemAvailable seen while the pool read (Codex plan
  round 1 P2-2: the first window meets every child's first CUDA start under the real time limit).
- ``compare A.json B.json``: two ``operate`` runs, paired by key and order, each pair required to have the same input;
  exit 0 only when every pair's frame and candidate hashes are equal.
- ``times A.json B.json``: read time per stage-width group and the ratio B/A.

``on`` exits 3 (after the JSON is written) when the GPU was not used on every call (status not ready, no call, or a
call counted on the CPU), when a verified count vector differed, or (pool) when the pool did not read every window or
a frame differed: a silent CPU fallback must not pass as equal.

  PYTHONPATH=<tree>/src:<tree> TREE_REV=<rev> python gpu_table.py operate DATA --variant off|on --json OUT.json
  PYTHONPATH=<tree>/src:<tree> TREE_REV=<rev> python gpu_table.py pool DATA --json OUT.json
  python gpu_table.py compare A.json B.json
  python gpu_table.py times A.json B.json
"""
import dataclasses
import hashlib
import json
import os
import pickle
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))  # the pool's children take this sys.path: gpu_pool_child is importable there


def _sha(obj) -> str:
    return hashlib.sha256(pickle.dumps(obj)).hexdigest()


def _input(scene, stage, through) -> dict:
    return {"depth": hashlib.sha256(memoryview(scene.depth_m.tobytes())).hexdigest(), "stage": stage,
            "width": int(scene.intrinsics.width), "through": through}


def _gpu_summary(rg) -> dict:
    out = dict(rg.STATS, status=rg.status())
    try:
        import cupy as cp

        out.update(cupy=cp.__version__, gpu=cp.cuda.runtime.getDeviceProperties(0)["name"].decode())
    except Exception as exc:  # noqa: BLE001 -- recorded; the verdict is the counters'
        out["cupy"] = f"{type(exc).__name__}: {exc}"
    return out


def install(variant, log, verify):
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import ransac_gpu as rg
    from forklift_core.perception.bundled_recognition import BundledParams

    real_read, real_cands = bd.read_frame, bd.bundled_candidates
    last = {"mismatch": 0, "verified": 0}

    if verify:
        gpu = rg._gpu_counts  # noqa: SLF001

        def checked(counted, cen, nor, valid, tol):
            got = gpu(counted, cen, nor, valid, tol)
            want = rg.cpu_counts(counted, cen, nor, valid, tol)
            last["verified"] += 1
            last["mismatch"] += int(not (got == want).all())
            return got

        rg._gpu_counts = checked  # noqa: SLF001 -- counter() returns it by name

    def cands(*a, **k):
        out = real_cands(*a, **k)
        last["c"] = _sha(out)
        return out

    def read_frame(scene, *a, **k):
        k = dict(k, params=dataclasses.replace(k.get("params") or BundledParams(), ransac_count_gpu=variant == "on"))
        before = dict(rg.STATS)
        m0, v0 = last["mismatch"], last["verified"]
        t = time.perf_counter()
        r = real_read(scene, *a, **k)
        s = time.perf_counter() - t
        log.append({"input": _input(scene, k.get("stage"), k.get("b_openings_through")), "s": s, "frame": _sha(r),
                    "cands": last.pop("c"), "gpu_on": bool(k["params"].ransac_count_gpu),
                    "gpu": {key: rg.STATS[key] - before[key] for key in rg.STATS}, "gpu_status": rg.status(),
                    "verified": last["verified"] - v0, "mismatch": last["mismatch"] - m0})
        return r

    bd.read_frame, bd.bundled_candidates = read_frame, cands


def _header(mode, data, variant) -> dict:
    return {"mode": mode, "data": str(data), "variant": variant, "tree": os.environ["TREE_REV"],
            "blas": {v: os.environ.get(v) for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")}}


def operate(data: Path, variant: str, verify: bool) -> tuple[dict, int]:
    from forklift_core.perception import ransac_gpu as rg
    from tools import recognition_rejudge as R

    log = []
    install(variant, log, verify)
    with tempfile.TemporaryDirectory() as tmp:
        R.operate(Path(data), Path(tmp) / "out")
    summary = _gpu_summary(rg)
    bad = []
    if variant == "on":
        if summary["status"] != "ready" or summary["calls"] == 0 or summary["cpu_calls"]:
            bad.append("GPU NOT USED ON EVERY CALL")
        if verify and (sum(x["mismatch"] for x in log) or not sum(x["verified"] for x in log)):
            bad.append("COUNT VECTORS DIFFER (or none verified)")
    out = dict(_header("operate", data, variant), verify=verify, gpu_summary=summary,
               results=[{"key": str(data), "reads": log}], problems=bad)
    return out, 3 if bad else 0


def _windows(data: Path):
    from tools import recognition_rejudge as R

    for name, meta in sorted(R._capture_dirs(data).items()):  # noqa: SLF001
        try:
            scenes = R._scenes(data / name, R.without_truth(meta), None)  # noqa: SLF001
        except ValueError as exc:
            yield name, None, None, None, str(exc)
            continue
        for stage, through, n in (("B", None, 10), ("C", True, 15)):
            for i in range(0, len(scenes) - n + 1, n):
                yield name, stage, through, scenes[i:i + n], None


def pool(data: Path) -> tuple[dict, int]:
    from forklift_core.live import read_pool as rp
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception.bundled_recognition import load_recognition_config
    from tools import bundled_pallet_model as model
    from tools.bundled_spec import build
    import yaml

    spec = build(yaml.safe_load(model.DEFAULT_MEASUREMENTS.read_bytes().decode()))
    cfg = REPO / "config/real/recognition_bundled.yaml"
    off = load_recognition_config(cfg, data=cfg.read_bytes())["params"]
    on = dataclasses.replace(off, ransac_count_gpu=True)
    stats = Path(tempfile.mkdtemp(prefix="gpu_table_"))
    os.environ["GPU_TABLE_STATS"] = str(stats)  # the children inherit the environment
    low = {"mib": None}
    done = threading.Event()

    def watch():
        while not done.is_set():
            for line in Path("/proc/meminfo").read_text().splitlines():
                if line.startswith("MemAvailable:"):
                    mib = int(line.split()[1]) / 1024
                    low["mib"] = mib if low["mib"] is None else min(low["mib"], mib)
            done.wait(0.2)

    p = rp.ReadPool(read_target="gpu_pool_child:read").start()
    end = time.monotonic() + rp.READY_S + 5
    while p.state == "starting" and time.monotonic() < end:
        time.sleep(0.05)
    rows, skipped, bad = [], [], []
    threading.Thread(target=watch, daemon=True).start()
    try:
        if p.state != "ready":
            bad.append(f"POOL NOT READY: {p.state} {p.reason}")
        for name, stage, through, scenes, why in _windows(data):
            if scenes is None:
                skipped.append([name, why])
                continue
            row = {"capture": name, "stage": stage, "frames": len(scenes)}
            t = time.monotonic()
            try:
                got = p.read(scenes, spec, stage, on, through)
                row["pool"] = [_sha(r) for r in got]
            except (rp.PoolUnavailable, rp.ChildFailed) as exc:
                row["pool"], row["pool_error"] = None, f"{type(exc).__name__}: {exc}"
                bad.append(f"POOL DID NOT READ {name} {stage}: {row['pool_error']}")
            row["wall_s"] = time.monotonic() - t
            row["pool_state"] = p.state
            rows.append(row)
    finally:
        done.set()
        reports, state, reason = p.reports, p.state, p.reason
        p.close()
    for row, (name, stage, through, scenes, _) in zip(rows, [w for w in _windows(data) if w[3] is not None]):
        row["cpu"] = [_sha(bd.read_frame(s, spec, stage=stage, b_openings_through=through, params=off)) for s in scenes]
        if row["pool"] is not None and row["pool"] != row["cpu"]:
            bad.append(f"FRAMES DIFFER {name} {stage}")
    children: dict = {}
    for f in sorted(stats.glob("*.jsonl")):
        lines = [json.loads(x) for x in f.read_text().splitlines()]
        g = children.setdefault(f.stem, {"reads": len(lines), "s": round(sum(x["s"] for x in lines), 2),
                                         "status": lines[-1]["status"] if lines else None})
        for key in ("calls", "candidates", "band_candidates", "band_points", "cpu_calls"):
            g[key] = sum(x["gpu"][key] for x in lines)
    if not children or any(c["status"] != "ready" or c["cpu_calls"] or not c["calls"] for c in children.values()):
        bad.append("GPU NOT USED ON EVERY CALL IN EVERY CHILD")
    out = dict(_header("pool", data, "on"), pool={"reports": reports, "state": state, "reason": reason},
               children=children, mem_available_low_mib=low["mib"], windows=rows, skipped=skipped, problems=bad)
    return out, 3 if bad else 0


def compare(a_path, b_path) -> int:
    a, b = (json.loads(Path(p).read_text()) for p in (a_path, b_path))
    print("A", a["tree"], a["variant"], a["blas"], "| B", b["tree"], b["variant"], b["blas"])
    if a["blas"] != b["blas"] or a["variant"] == b["variant"]:
        print("NOT AN OFF / ON PAIR UNDER ONE BLAS SETTING")
        return 1
    ra = {r["key"]: r["reads"] for r in a["results"]}
    rb = {r["key"]: r["reads"] for r in b["results"]}
    if ra.keys() != rb.keys():
        print("DIFFERENT KEYS")
        return 1
    n = diff = 0
    for k in sorted(ra):
        if len(ra[k]) != len(rb[k]):
            print("DIFFERENT READ COUNT", k, len(ra[k]), len(rb[k]))
            return 1
        for i, (x, y) in enumerate(zip(ra[k], rb[k])):
            if x["input"] != y["input"]:
                print("DIFFERENT INPUT AT", k, i)
                return 1
            n += 1
            if (x["frame"], x["cands"]) != (y["frame"], y["cands"]):
                diff += 1
                print("DIFF", k, i, x["input"]["stage"], x["input"]["width"])
    print(json.dumps({"reads": n, "different": diff}))
    return 1 if diff or not n else 0


def times(a_path, b_path) -> int:
    a, b = (json.loads(Path(p).read_text()) for p in (a_path, b_path))
    out = {}
    for side, run in (("a", a), ("b", b)):
        for r in run["results"]:
            for x in r["reads"]:
                g = out.setdefault(f'{x["input"]["stage"]}{x["input"]["width"]}',
                                   {"n_a": 0, "n_b": 0, "s_a": 0.0, "s_b": 0.0})
                g[f"n_{side}"] += 1
                g[f"s_{side}"] += x["s"]
    for g in out.values():
        g["ratio"] = round(g["s_b"] / g["s_a"], 3) if g["s_a"] else None
        g["s_a"], g["s_b"] = round(g["s_a"], 2), round(g["s_b"], 2)
    print(json.dumps({"a": [a["variant"], a["tree"]], "b": [b["variant"], b["tree"]], "groups": out,
                      "gpu_b": b.get("gpu_summary")}))
    return 0


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] in ("compare", "times"):
        return (compare if argv[0] == "compare" else times)(argv[1], argv[2])
    import argparse

    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("mode", choices=("operate", "pool"))
    ap.add_argument("data", type=Path)
    ap.add_argument("--variant", choices=("off", "on"), default="on")
    ap.add_argument("--verify-counts", action="store_true")
    ap.add_argument("--json", type=Path, required=True)
    a = ap.parse_args(argv)
    if not os.environ.get("TREE_REV"):
        raise SystemExit("set TREE_REV (the tree's revision) so the tables can tell runs apart")
    if a.mode == "pool" and a.variant != "on":
        raise SystemExit("pool reads with the GPU on; its CPU side is read in the same run")
    if a.verify_counts and a.variant != "on":
        raise SystemExit("--verify-counts checks the GPU's counts: --variant on")
    out, rc = operate(a.data, a.variant, a.verify_counts) if a.mode == "operate" else pool(a.data)
    a.json.write_text(json.dumps(out))
    print(a.mode, a.variant, json.dumps({k: out[k] for k in ("gpu_summary", "children", "mem_available_low_mib",
                                                            "problems") if k in out}))
    return rc


if __name__ == "__main__":
    sys.exit(main())
