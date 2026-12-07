#!/usr/bin/env python3
"""#46 1-3: input reductions against none, on saved D435i frames (plan 2026-12-07 read-frame speed section 11).

Every ``bundled_decision.read_frame`` call of a frozen tool is wrapped; nothing else changes.

* 1 ``ds2``: the scene decimated 2 x 2 (the even rows and columns, ``fx``, ``fy``, ``cx``, ``cy`` halved: every kept
  pixel's ray is the same as before) -- depth, RGB and intrinsics; the read runs on that scene. ``ds2s``: the same with
  every point / pixel count threshold divided by 4, rounded up (``SCALED``; the blocking counts included, so a judgement
  that holds still needs its own review before use).
* 2 ``rsK``: ``FitParams.ransac_count_stride = K`` in the proposer's ``fit_faces`` (candidates' inliers counted on
  every K-th point, the chosen line and everything after on all points).
* 3 ``fNBxNC``: B windows of NB frames and C windows of NC frames instead of the config's 10 / 15.

Modes: ``offline DATA`` (``decision_offline.run_capture``, levelled 2026-10-16 captures), ``operate DATA``
(``recognition_rejudge operate``, body mount). Each read's stage, width, time, oversize and entries are logged; each B
window's ``range_stage`` status and ``oversize_in_range`` count too.

  PYTHONPATH=<repo>/src:<repo> python reduce_table.py {offline,operate} DATA --json OUT.json --variants base,ds2,...
      [--jobs N]
"""

import argparse
import dataclasses
import json
import multiprocessing
import re
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "docs/validation/2026-12-07-real-d435i-bundled-offline"))


SCALED = {"bundled": ("deck_min_points", "leg_min_points", "floor_min_points", "opening_min_pixels",
                      "opening_verify_min_pixels", "lane_bin_min_px", "lane_blocked_cluster", "lane_through_min_px",
                      "exterior_min_pixels"),
          "geometric": ("min_pixels", "hole_radius_px"), "fit": ("min_points",)}


def _quarter(obj, names):
    return dataclasses.replace(obj, **{n: max(1, -(-int(getattr(obj, n)) // 4)) for n in names})


def spec_of(name):
    """base | ds2 | ds2s | rsK | ds2rsK | ds2srsK | fNBxNC"""
    m = re.fullmatch(r"(ds2(s)?)?(?:rs(\d+))?|f(\d+)x(\d+)", name)
    if name == "base" or not m or not name:
        if name != "base":
            raise SystemExit(f"unknown variant {name}")
        return {"ds": False, "scaled": False, "stride": 1, "frames": None}
    if m.group(4):
        return {"ds": False, "scaled": False, "stride": 1, "frames": (int(m.group(4)), int(m.group(5)))}
    return {"ds": bool(m.group(1)), "scaled": bool(m.group(2)), "stride": int(m.group(3) or 1), "frames": None}


def decimate(scene):
    k = scene.intrinsics
    depth = scene.depth_m[::2, ::2]
    h, w = depth.shape
    ki = dataclasses.replace(k, width=w, height=h, fx=k.fx / 2, fy=k.fy / 2, cx=k.cx / 2, cy=k.cy / 2)
    return dataclasses.replace(scene, depth_m=depth, rgb=scene.rgb[::2, ::2], intrinsics=ki)


class Patched:
    def __init__(self, variant):
        self.v = spec_of(variant)
        self.log, self.stages = [], []

    def __enter__(self):
        from forklift_core.perception import bundled_decision as bd
        from forklift_core.perception import geometric_proposals as G

        self.bd, self.G = bd, G
        self.saved = (bd.read_frame, bd.range_stage, G.fit_faces, G.propose)
        real_read, real_stage, real_fit, real_propose = self.saved
        v, log, stages = self.v, self.log, self.stages

        def read_frame(scene, *a, **k):
            width = int(scene.intrinsics.width)
            t = time.perf_counter()
            if v["scaled"]:
                from forklift_core.perception.bundled_recognition import BundledParams

                k = dict(k, params=_quarter(k.get("params") or BundledParams(), SCALED["bundled"]))
            r = real_read(decimate(scene) if v["ds"] else scene, *a, **k)
            log.append({"stage": k.get("stage"), "width": width, "s": time.perf_counter() - t,
                        "oversize": len(r.oversize), "entries": sum(1 for e in r.entries if not e.evidence_only)})
            return r

        def range_stage(*a, **k):
            d = real_stage(*a, **k)
            stages.append({"status": d.status, "oversize_in_range": int(d.counts.get("oversize_in_range", 0))})
            return d

        def fit_faces(pts, cam, params, rng):
            params = dataclasses.replace(params, ransac_count_stride=v["stride"])
            return real_fit(pts, cam, _quarter(params, SCALED["fit"]) if v["scaled"] else params, rng)

        def propose(scene, params=None, **k):
            return real_propose(scene, _quarter(params or G.GeometricParams(), SCALED["geometric"]), **k)

        bd.read_frame, bd.range_stage = read_frame, range_stage
        if v["stride"] != 1 or v["scaled"]:
            G.fit_faces = fit_faces
        if v["scaled"]:
            G.propose = propose
        return self

    def __exit__(self, *exc):
        self.bd.read_frame, self.bd.range_stage, self.G.fit_faces, self.G.propose = self.saved


def offline_task(task):
    import decision_offline as DO

    root, name, meas, variant = task
    frames = spec_of(variant)["frames"]
    real_dec = DO._decision
    if frames:
        DO._decision = lambda: dict(real_dec(), n_b_frames=frames[0], n_c_frames=frames[1])
    try:
        with Patched(variant) as p:
            out = DO.run_capture((root, name, meas))
    finally:
        DO._decision = real_dec
    for w, st in zip(out.get("b", []), p.stages):
        w.update(st)
    out.update(variant=variant, reads=p.log)
    return out


def operate_task(task):
    import yaml

    from tools import recognition_rejudge as R

    data, variant = task
    frames = spec_of(variant)["frames"]
    with tempfile.TemporaryDirectory() as tmp:
        config = None
        if frames:
            raw = yaml.safe_load((REPO / "config/real/recognition_bundled.yaml").read_text())
            raw["decision"].update(n_b_frames=frames[0], n_c_frames=frames[1])
            config = Path(tmp) / "recognition_bundled.yaml"
            config.write_text(yaml.safe_dump(raw))
        with Patched(variant) as p:
            out = R.operate(Path(data), Path(tmp) / "out", config=config)
    return {"variant": variant, "operate": out, "reads": p.log}


def _times(reads):
    out = {}
    for stage in ("B", "C"):
        for width in sorted({r["width"] for r in reads}):
            s = sorted(r["s"] for r in reads if r["stage"] == stage and r["width"] == width)
            if s:
                out[f"{stage}{width}"] = {"n": len(s), "mean_s": sum(s) / len(s), "median_s": s[len(s) // 2]}
    return out


def _windows(c):
    """Per window: B pass / registrable false / oversize_in_range, C insert / false."""
    b = [(w["window"][0], bool(w["pass"]), int(w["false"]), bool(w["oversize_in_range"]), w["status"]) for w in c["b"]]
    cc = [(w["window"][0], bool(w.get("inserts") and c["kind"] == "toy" and w.get("near_ref")),
           bool(w.get("inserts")) and not (c["kind"] == "toy" and w.get("near_ref")), w["status"]) for w in c["c"]]
    return b, cc


def offline_summary(caps):
    rows, by = {}, {}
    for c in caps:
        if "skipped" in c:
            continue
        by[(c["variant"], c["capture"])] = c
        v = rows.setdefault(c["variant"], {"b_pass": 0, "b_pass_strict": 0, "b_windows": 0, "b_false_negatives": 0,
                                           "toy_b_pose_miss": 0, "c_insert": 0, "c_windows": 0, "c_false": 0,
                                           "b_oversize_in_range": 0, "reads": []})
        toy = c["kind"] == "toy"
        v["b_pass"] += sum(w["pass"] for w in c["b"]) if toy else 0
        v["b_pass_strict"] += sum(1 for w in c["b"] if w["pass"] and w["status"] in ("candidate", "several"))
        v["b_windows"] += len(c["b"]) if toy else 0
        v["b_false_negatives" if not toy else "toy_b_pose_miss"] += sum(w["false"] for w in c["b"])
        ins = [w for w in c["c"] if w.get("inserts")]
        good = sum(1 for w in ins if toy and w.get("near_ref"))
        v["c_insert"] += good
        v["c_windows"] += len(c["c"]) if toy else 0
        v["c_false"] += len(ins) - good
        v["b_oversize_in_range"] += sum(1 for w in c["b"] if w["oversize_in_range"])
        v["reads"] += c["reads"]
    for v in rows.values():
        v["time"] = _times(v.pop("reads"))
    changed = {}
    for (variant, cap), c in by.items():
        base = by.get(("base", cap))
        if variant == "base" or base is None or spec_of(variant)["frames"]:
            continue
        (bb, bc), (vb, vc) = _windows(base), _windows(c)
        diff = [{"capture": cap, "stage": "B", "window": x[0], "base": x[1:], "variant": y[1:]}
                for x, y in zip(bb, vb) if x[1:4] != y[1:4]]
        diff += [{"capture": cap, "stage": "C", "window": x[0], "base": x[1:], "variant": y[1:]}
                 for x, y in zip(bc, vc) if x[1:3] != y[1:3]]
        changed.setdefault(variant, []).extend(diff)
    return {"rows": rows, "changed_windows": changed}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("mode", choices=("offline", "operate"))
    ap.add_argument("data", type=Path)
    ap.add_argument("--json", type=Path, required=True)
    ap.add_argument("--variants", required=True)
    ap.add_argument("--jobs", type=int, default=1)
    a = ap.parse_args(argv)
    variants = a.variants.split(",")
    for v in variants:
        spec_of(v)
    if a.mode == "offline":
        from tools.bundled_spec import DEFAULT_MEASUREMENTS

        names = sorted(p.name for p in a.data.iterdir() if p.is_dir() and (p / "capture.json").exists())
        tasks = [(str(a.data), n, str(Path(DEFAULT_MEASUREMENTS).resolve()), v) for n in names for v in variants]
        fn = offline_task
    else:
        tasks = [(str(a.data), v) for v in variants]
        fn = operate_task
    with multiprocessing.Pool(a.jobs) as pool:
        got = pool.map(fn, tasks, chunksize=1)
    result = {"mode": a.mode, "data": str(a.data), "variants": {v: spec_of(v) for v in variants}, "results": got}
    if a.mode == "offline":
        result["summary"] = offline_summary(got)
    else:
        result["summary"] = {g["variant"]: {"time": _times(g["reads"])} for g in got}
    a.json.write_text(json.dumps(result, indent=1, default=str))
    s = result["summary"]
    print(json.dumps({k: v for k, v in s.items() if k != "changed_windows"} if a.mode == "operate" else s["rows"],
                     indent=1))
    if a.mode == "offline":
        for v, rows in s["changed_windows"].items():
            print(f"CHANGED {v}: {len(rows)} windows")
            for r in rows[:40]:
                print("  ", json.dumps(r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
