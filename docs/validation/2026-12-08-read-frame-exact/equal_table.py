#!/usr/bin/env python3
"""Plan docs/plans/2026-12-08-read-frame-exact-speedups.md 4: every read_frame of a frozen tool, hashed, so two trees
(or the evidence ray subset off / on) can be compared read by read.

Each read logs the sha256 of ``pickle.dumps(FrameRead)``, of ``pickle.dumps`` of its candidates (fits and evidence
dicts), the switch it ran with and its time. ``off`` sets ``BundledParams.evidence_ray_subset`` false on every read
(a tree without the field runs as it is), ``on`` true (refused by a tree without the field). The output records the
tree (``TREE_REV`` from the environment), the variant and the BLAS thread variables; ``compare`` refuses two runs of
the same tree and variant, a key read zero times on either side and a capture ``run_capture`` skipped.

Modes: ``offline DATA`` (``decision_offline.run_capture``, levelled 2026-10-16 captures), ``operate DATA``
(``recognition_rejudge operate``), ``synthetic`` (the synthetic DEV band of ``tools/bundled_scenes``, every case,
read with the site config's params; the eval band is never read here).

  PYTHONPATH=<tree>/src:<tree> python equal_table.py {offline DATA,operate DATA,synthetic} --variant off|on
      --json OUT.json [--jobs N]
  python equal_table.py compare A.json B.json
"""
import argparse
import dataclasses
import hashlib
import json
import multiprocessing
import pickle
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "docs/validation/2026-12-07-real-d435i-bundled-offline"))


def _sha(obj) -> str:
    return hashlib.sha256(pickle.dumps(obj)).hexdigest()


def install(variant, log):
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception.bundled_recognition import BundledParams

    has = "evidence_ray_subset" in {f.name for f in dataclasses.fields(BundledParams)}
    if variant == "on" and not has:
        raise SystemExit("this tree has no evidence_ray_subset")
    real_read, real_cands = bd.read_frame, bd.bundled_candidates
    last = {}

    def cands(*a, **k):
        out = real_cands(*a, **k)
        last["c"] = _sha(out)
        return out

    def read_frame(scene, *a, **k):
        if has:
            k = dict(k, params=dataclasses.replace(k.get("params") or BundledParams(),
                                                   evidence_ray_subset=variant == "on"))
        t = time.perf_counter()
        r = real_read(scene, *a, **k)
        log.append({"stage": k.get("stage"), "width": int(scene.intrinsics.width), "s": time.perf_counter() - t,
                    "frame": _sha(r), "cands": last.pop("c"),
                    "subset": bool(k["params"].evidence_ray_subset) if has else None})
        return r

    bd.read_frame, bd.bundled_candidates = read_frame, cands


def offline_task(task):
    import decision_offline as DO

    root, name, meas, variant = task
    log = []
    install(variant, log)
    out = DO.run_capture((root, name, meas))
    return {"key": name, "reads": log, "skipped": out.get("skipped")}


def operate_task(task):
    from tools import recognition_rejudge as R

    data, variant = task
    log = []
    install(variant, log)
    with tempfile.TemporaryDirectory() as tmp:
        R.operate(Path(data), Path(tmp) / "out")
    return {"key": str(data), "reads": log}


def synthetic_task(task):
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import bundled_recognition as br
    from tools import bundled_scenes as S

    case, rank, variant = task
    log = []
    install(variant, log)
    spec = S.synthetic_spec()
    params = br.load_recognition_config(S.CONFIG)["params"]
    sc = S.recipe(case, rank, "dev")
    assert sc.split == "dev"
    bd.read_frame(S.render(sc, spec), spec, stage=sc.stage, params=params, b_openings_through=True)
    return {"key": f"{case}:{rank}", "reads": log}


def compare(a_path, b_path) -> int:
    a, b = (json.loads(Path(p).read_text()) for p in (a_path, b_path))
    print("A", a.get("tree"), a.get("variant"), a.get("blas"), "| B", b.get("tree"), b.get("variant"), b.get("blas"))
    if (a.get("tree"), a.get("variant")) == (b.get("tree"), b.get("variant")):
        print("SAME RUN TWICE")
        return 1
    bad = [(side, r["key"]) for side, run in (("A", a), ("B", b)) for r in run["results"]
           if not r["reads"] or r.get("skipped")]
    if bad:
        print("EMPTY OR SKIPPED", bad)
        return 1
    for side, run in (("A", a), ("B", b)):
        want = {"on": True, "off": False}[run["variant"]]
        if any(x["subset"] not in (want, None) for r in run["results"] for x in r["reads"]):
            print("SWITCH NOT AS ASKED", side)
            return 1
    ra = {r["key"]: r["reads"] for r in a["results"]}
    rb = {r["key"]: r["reads"] for r in b["results"]}
    if ra.keys() != rb.keys():
        print("DIFFERENT KEYS", sorted(set(ra) ^ set(rb)))
        return 1
    n = diff = 0
    for k in sorted(ra):
        if len(ra[k]) != len(rb[k]):
            print("DIFFERENT READ COUNT", k, len(ra[k]), len(rb[k]))
            diff += 1
            continue
        for i, (x, y) in enumerate(zip(ra[k], rb[k])):
            n += 1
            if (x["frame"], x["cands"]) != (y["frame"], y["cands"]):
                diff += 1
                print("DIFF", k, i, x["stage"], x["width"], x["frame"] == y["frame"], x["cands"] == y["cands"])
    ta = sum(r["s"] for v in ra.values() for r in v)
    tb = sum(r["s"] for v in rb.values() for r in v)
    print(json.dumps({"reads": n, "different": diff, "time_a_s": round(ta, 1), "time_b_s": round(tb, 1),
                      "ratio": round(tb / ta, 3) if ta else None}))
    if not n:
        print("NO READS")
    return 1 if diff or not n else 0


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "compare":
        return compare(*argv[1:3])
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("mode", choices=("offline", "operate", "synthetic"))
    ap.add_argument("data", type=Path, nargs="?")
    ap.add_argument("--variant", choices=("off", "on"), required=True)
    ap.add_argument("--json", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=1)
    a = ap.parse_args(argv)
    if a.mode == "offline":
        from tools.bundled_spec import DEFAULT_MEASUREMENTS

        names = sorted(p.name for p in a.data.iterdir() if p.is_dir() and (p / "capture.json").exists())
        tasks = [(str(a.data), n, str(Path(DEFAULT_MEASUREMENTS).resolve()), a.variant) for n in names]
        fn = offline_task
    elif a.mode == "operate":
        tasks, fn = [(str(a.data), a.variant)], operate_task
    else:
        from tools import bundled_scenes as S

        tasks = [(c, k, a.variant) for c in ("BP", "BN", "BX", "BH") for k in range(S.COUNTS[c])]
        fn = synthetic_task
    with multiprocessing.Pool(a.jobs) as pool:
        got = pool.map(fn, tasks, chunksize=1)
    import os

    a.json.write_text(json.dumps({"mode": a.mode, "data": str(a.data), "variant": a.variant,
                                  "tree": os.environ.get("TREE_REV", str(Path.cwd())),
                                  "blas": {v: os.environ.get(v) for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")},
                                  "results": got}))
    print(a.mode, a.variant, sum(len(g["reads"]) for g in got), "reads")
    return 0


if __name__ == "__main__":
    sys.exit(main())
