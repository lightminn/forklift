#!/usr/bin/env python3
"""#46 4: the proposer's crop (``geometric_proposals.ProposalCrop``) against no crop, on saved D435i frames.

Every ``bundled_decision.read_frame`` call of a frozen tool is wrapped to pass the variant's crop, time the read and
count its oversize objects; ``range_stage`` is wrapped to keep each B window's ``oversize_in_range`` count (Codex
crop round 1 P2: a window with no cluster drops it); nothing else changes.

* ``offline DATA``: ``2026-12-07-real-d435i-bundled-offline/decision_offline.py``'s ``run_capture`` per capture
  (levelled floor, B windows and independent C windows against the capture's median front; wall / toy30 negatives).
* ``operate DATA``: ``tools/recognition_rejudge.py operate`` (the operating path on the body mount: B range stage,
  C on the B handoff, singles).

  PYTHONPATH=<repo>/src:<repo> python crop_table.py {offline,operate} DATA --json OUT.json
      [--variants base,r35,z,rz] [--jobs N]
"""

import argparse
import json
import multiprocessing
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "docs/validation/2026-12-07-real-d435i-bundled-offline"))

CAP = dict(z_max_m=0.235, z_max_per_m=0.0524)  # deck top 0.085 + 0.15; tan(3 deg) per metre of range
VARIANTS = {"base": None, "r35": dict(range_max_m=3.5), "z": dict(CAP), "rz": dict(CAP, range_max_m=3.5)}


def _wrapped(variant):
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import geometric_proposals as G

    crop = None if VARIANTS[variant] is None else G.ProposalCrop(**VARIANTS[variant])
    real = bd.read_frame
    log = []

    def read_frame(*a, **k):
        t = time.perf_counter()
        r = real(*a, crop=crop, **k)
        log.append({"stage": k.get("stage"), "s": time.perf_counter() - t, "oversize": len(r.oversize),
                    "entries": sum(1 for e in r.entries if not e.evidence_only),
                    "confirmed": sum(1 for e in r.entries if e.identity == "confirmed_shape")})
        return r

    return bd, real, read_frame, log


def offline_task(task):
    import decision_offline as DO

    root, name, meas, variant = task
    bd, real, wrapped, log = _wrapped(variant)
    real_stage, stages = bd.range_stage, []

    def range_stage(*a, **k):
        d = real_stage(*a, **k)
        stages.append({"status": d.status, "oversize_in_range": int(d.counts.get("oversize_in_range", 0))})
        return d

    bd.read_frame, bd.range_stage = wrapped, range_stage
    try:
        out = DO.run_capture((root, name, meas))
    finally:
        bd.read_frame, bd.range_stage = real, real_stage
    for w, st in zip(out.get("b", []), stages):
        w.update(st)
    out.update(variant=variant, reads=log)
    return out


def operate_task(task):
    from tools import recognition_rejudge as R

    data, variant = task
    bd, real, wrapped, log = _wrapped(variant)
    bd.read_frame = wrapped
    try:
        with tempfile.TemporaryDirectory() as tmp:
            out = R.operate(Path(data), Path(tmp))
    finally:
        bd.read_frame = real
    return {"variant": variant, "operate": out, "reads": log}


def _times(reads):
    out = {}
    for stage in ("B", "C"):
        s = sorted(r["s"] for r in reads if r["stage"] == stage)
        if s:
            out[stage] = {"n": len(s), "mean_s": sum(s) / len(s), "median_s": s[len(s) // 2], "max_s": s[-1]}
    return out


def offline_summary(caps):
    rows = {}
    for c in caps:
        if "skipped" in c:
            continue
        v = rows.setdefault(c["variant"], {"b_pass": 0, "b_pass_strict": 0, "b_windows": 0, "b_false": 0,
                                           "b_false_negatives": 0, "c_insert": 0, "c_windows": 0, "c_false": 0,
                                           "b_oversize_in_range": 0, "oversize_reads": 0, "b_status": {},
                                           "reads": []})
        v["b_pass"] += sum(w["pass"] for w in c["b"]) if c["kind"] == "toy" else 0
        v["b_pass_strict"] += sum(1 for w in c["b"] if w["pass"] and w["status"] in ("candidate", "several"))
        if c["kind"] != "toy":  # wall / toy30: every registrable cluster is a false one
            v["b_false_negatives"] += sum(w["false"] for w in c["b"])
        for w in c["b"]:
            v["b_status"][w["status"]] = v["b_status"].get(w["status"], 0) + 1
        v["b_windows"] += len(c["b"]) if c["kind"] == "toy" else 0
        v["b_false"] += sum(w["false"] for w in c["b"])
        ins = [w for w in c["c"] if w.get("inserts")]
        good = sum(1 for w in ins if c["kind"] == "toy" and w.get("near_ref"))
        v["c_insert"] += good
        v["c_windows"] += len(c["c"]) if c["kind"] == "toy" else 0
        v["c_false"] += len(ins) - good
        v["b_oversize_in_range"] += sum(1 for w in c["b"] if w["oversize_in_range"])
        v["oversize_reads"] += sum(1 for r in c["reads"] if r["oversize"])
        v["reads"] += c["reads"]
    for v in rows.values():
        v["time"] = _times(v.pop("reads"))
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("mode", choices=("offline", "operate"))
    ap.add_argument("data", type=Path)
    ap.add_argument("--json", type=Path, required=True)
    ap.add_argument("--variants", default=",".join(VARIANTS))
    ap.add_argument("--jobs", type=int, default=1)
    a = ap.parse_args(argv)
    variants = a.variants.split(",")
    if a.mode == "offline":
        from tools.bundled_spec import DEFAULT_MEASUREMENTS

        names = sorted(p.name for p in a.data.iterdir() if p.is_dir() and (p / "capture.json").exists())
        tasks = [(str(a.data), n, str(Path(DEFAULT_MEASUREMENTS).resolve()), v) for v in variants for n in names]
        fn = offline_task
    else:
        tasks = [(str(a.data), v) for v in variants]
        fn = operate_task
    with multiprocessing.Pool(a.jobs) as pool:
        got = pool.map(fn, tasks, chunksize=1)
    result = {"mode": a.mode, "data": str(a.data), "variants": {v: VARIANTS[v] for v in variants}, "results": got}
    if a.mode == "offline":
        result["summary"] = offline_summary(got)
    else:
        result["summary"] = {g["variant"]: {"time": _times(g["reads"]),
                                            "oversize_reads": sum(1 for r in g["reads"] if r["oversize"])}
                             for g in got}
    a.json.write_text(json.dumps(result, indent=1, default=str))
    print(json.dumps(result["summary"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
