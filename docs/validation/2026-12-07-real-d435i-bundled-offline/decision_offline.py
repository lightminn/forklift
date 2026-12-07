#!/usr/bin/env python3
"""The real B / C decision path (plan 2026-12-07 B openings unverified, section 3 (a)(b)) on the saved D435i frames
(ws1 data/d435i_noise/2026-10-16): the runtime's geometric proposer and ``read_frame`` per frame under the level mount
(the floor fitted per capture, as ``bundled_offline.py``), then

* B: ``range_stage`` on every window of ``n_b_frames`` consecutive frames (config/real/recognition_bundled.yaml; 30
  frames give 21) with the fixed range the plan names -- centre at the tape distance + deck depth / 2, on the axis, +-0.15 m / +-15 deg. A window
  passes when it has a registrable cluster (``recognition_worker.b_gate`` is the range check alone now) whose face is
  within 6 cm / 15 deg of the capture's reference front and whose C window (``c_search_half_*``) covers that front.
* C (an independent C observation: these captures hold no B, so its window is centred on the reference front --
  or on the tape distance where there is none): ``c_decide`` on every window of ``n_c_frames`` consecutive frames
  (16 of 30), read with ``b_openings_through=False`` (the handoff B gives on these frames), the range as above. A
  window inserts when it is ``c_result``, the face in range and no blocked member (``c_gate``).

Only ``toy`` captures (the 42 cm face, the one the spec registers) are positives. Wall and ``toy30`` (the 30 cm face)
captures are negatives: every registrable B cluster and every inserting C window there is a false one (Codex impl
round 4 P2-3). The spec is built from ``--measurements`` (default the repository's file); its values, provisional
fields and the file's sha256 are written into the result (round 4 P2-2). This reports, it does not tune.

  PYTHONPATH=<repo>/src python decision_offline.py DATA_DIR --json OUT.json [--measurements YAML] [--only NAME ...]
      [--jobs N]
"""

import argparse
import json
import math
import multiprocessing
import sys
import warnings
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bundled_offline as BO  # noqa: E402  (sets sys.path for the repo, tools and E4)


def _decision():
    import yaml

    return dict(yaml.safe_load((BO.REPO / "config/real/recognition_bundled.yaml").read_text())["decision"])


def _spec_params(measurements):
    import yaml

    from forklift_core.perception.bundled_recognition import load_recognition_config
    from tools.bundled_spec import build

    spec = build(yaml.safe_load(Path(measurements).read_text()))
    return spec, load_recognition_config(BO.REPO / "config/real/recognition_bundled.yaml")["params"]


def _near(face, ref):
    return (abs(face[0] - ref[0]) <= BO.FACE_M and abs(face[1] - ref[1]) <= BO.FACE_M
            and abs(math.degrees(face[2])) <= BO.YAW_DEG)


def _covers(face, ref, dec):
    return (math.hypot(face[0] - ref[0], face[1] - ref[1]) <= float(dec["c_search_half_m"])
            and abs(math.degrees(face[2])) <= float(dec["c_search_half_deg"]))


def run_capture(task):
    import e4_diagnose as E
    import near_refit_compare as N
    from PIL import Image

    from forklift_core.perception import bundled_decision as bd

    root, name, measurements = task
    spec, params = _spec_params(measurements)
    dec = _decision()
    capture = Path(root) / name
    meta = json.loads((capture / "capture.json").read_text())
    kind = name.split("_")[0]
    distance = float(meta["setup"]["distance_m"])
    roi = meta["setup"].get("roi")
    frames = [np.asarray(Image.open(p)) for p in sorted(capture.glob("z16_*.png"))]
    scenes = [N.toy_input(meta, f)[0] for f in frames]
    out = {"capture": name, "kind": kind, "distance_m": distance, "width": int(frames[0].shape[1]),
           "frames": len(frames)}
    if any(s is None for s in scenes):
        out["skipped"] = N.toy_input(meta, frames[0])[1]
        return out
    fits = []
    for scene in scenes[:: max(1, len(scenes) // 6)]:
        grid = E.base_grid(scene).copy()
        if roi:
            x0, y0, x1, y1 = roi
            grid[y0:y1, x0:x1] = np.nan
        p = grid.reshape(-1, 3)
        fits.append(E.floor_fit(p[np.isfinite(p).all(axis=1)]))
    floor = tuple(float(np.mean([f[i] for f in fits])) for i in range(3))
    out["floor"] = {"pitch_deg": float(np.degrees(np.arctan(floor[0]))),
                    "roll_deg": float(np.degrees(np.arctan(floor[1]))), "offset_mm": floor[2] * 1e3}
    levelled = [E.levelled(s, floor) for s in scenes]
    ref = None
    if kind != "wall" and roi:
        stacked = np.stack(frames).astype(float)
        stacked[stacked == 0] = np.nan
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            median = N.toy_input(meta, np.nan_to_num(np.nanmedian(stacked, axis=0)).astype(np.uint16))[0]
        ref = tuple(float(v) for v in E.front_of(E.levelled(median, floor), roi, distance))
    out["reference"] = None if ref is None else list(ref)
    rng = bd.Range(distance + spec.deck_depth_m / 2, 0.0, 0.0, float(dec["range_half_m"]),
                   float(dec["range_half_deg"]))
    b_reads = [bd.read_frame(s, spec, stage="B", params=params) for s in levelled]
    nb = int(dec["n_b_frames"])
    out["b"] = []
    for k in range(len(b_reads) - nb + 1):
        d = bd.range_stage(b_reads[k:k + nb], rng, dec, deck_depth_m=spec.deck_depth_m)
        rows = []
        for c in d.clusters:
            face = (c.x, c.y, c.yaw)
            rows.append({"face": list(face), "registrable": bool(c.registrable), "confidence": c.confidence,
                         "flags": list(c.flags), "votes": c.votes, "blocked": c.blocked,
                         "openings_through": bool(c.openings_through), "suggested": bool(c.suggested),
                         "near_ref": None if ref is None else _near(face, ref),
                         "c_window_covers": None if ref is None else _covers(face, ref, dec)})
        ok = [r for r in rows if r["registrable"]]
        out["b"].append({"window": [k, k + nb], "status": d.status, "clusters": rows,
                         "pass": bool(kind == "toy" and ref is not None
                                      and any(r["near_ref"] and r["c_window_covers"] for r in ok)),
                         "false": len(ok) if kind != "toy" else sum(1 for r in ok if not r["near_ref"])})
    out["c"] = []
    face0 = (ref[0], ref[1], 0.0) if ref is not None else (distance, 0.0, 0.0)
    window = (float(dec["c_search_half_m"]), float(dec["c_search_half_deg"]))
    c_reads = [bd.read_frame(s, spec, stage="C", params=params, b_openings_through=False) for s in levelled]
    nc = int(dec["n_c_frames"])
    for k in range(len(c_reads) - nc + 1):
        d = bd.c_decide(c_reads[k:k + nc], face0, window, dec, rng=rng, deck_depth_m=spec.deck_depth_m)
        row = {"window": [k, k + nc], "status": d.status}
        if d.status == "c_result":
            why = bd.range_check_c(d.face, rng, deck_depth_m=spec.deck_depth_m)
            row.update(face=list(d.face), confidence=d.confidence, flags=list(d.flags), blocked=d.blocked,
                       range_why=why, inserts=bool(why is None and not d.blocked),
                       near_ref=None if ref is None else _near(d.face, ref))
        out["c"].append(row)
    return out


def print_table(captures):
    print(f"{'capture':<20} {'pitch':>6} {'B pass':>7} {'B false':>7} {'C ins':>6} {'C false':>7}  notes")
    for c in captures:
        if "skipped" in c:
            print(f"{c['capture']:<20} skipped {c['skipped']}")
            continue
        bp = sum(w["pass"] for w in c["b"])
        bf = sum(w["false"] for w in c["b"])
        ins = [w for w in c["c"] if w.get("inserts")]
        good = sum(1 for w in ins if c["kind"] == "toy" and w.get("near_ref"))
        cf = len(ins) - good
        conf = sorted({w.get("confidence") for w in ins})
        flags = sorted({f for w in c["b"] for r in w["clusters"] if r["registrable"] for f in r["flags"]})
        print(f"{c['capture']:<20} {c['floor']['pitch_deg']:>6.2f} {bp:>3}/{len(c['b']):<3} {bf:>7} "
              f"{good:>2}/{len(c['c']):<3} {cf:>7}  B flags {flags} C conf {conf} "
              f"C status {[w['status'] for w in c['c']]}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data", type=Path)
    ap.add_argument("--json", type=Path, required=True)
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--measurements", type=Path, default=None, help="default config/real/bundled_pallet_measurements.yaml")
    ap.add_argument("--jobs", type=int, default=1)
    a = ap.parse_args(argv)
    names = sorted(p.name for p in a.data.iterdir() if p.is_dir() and (p / "capture.json").exists())
    if a.only:
        names = [n for n in names if n in a.only]
    import dataclasses
    import hashlib

    from tools.bundled_spec import DEFAULT_MEASUREMENTS

    meas = Path(a.measurements or DEFAULT_MEASUREMENTS).resolve()
    tasks = [(str(a.data), n, str(meas)) for n in names]
    if a.jobs > 1:
        with multiprocessing.Pool(a.jobs) as pool:
            captures = pool.map(run_capture, tasks)
    else:
        captures = [run_capture(t) for t in tasks]
    spec, params = _spec_params(meas)
    meta = {"measurements": str(meas), "measurements_sha256": hashlib.sha256(meas.read_bytes()).hexdigest(),
            "spec": {k: (list(v) if isinstance(v, tuple) else v) for k, v in dataclasses.asdict(spec).items()},
            "spec_provisional": list(spec.provisional), "params": dataclasses.asdict(params)}
    print(f"spec: deck {spec.deck_width_m:.3f} x {spec.deck_depth_m:.3f} m, provisional {list(spec.provisional)}")
    a.json.write_text(json.dumps({"data": str(a.data), "decision": _decision(), "meta": meta, "captures": captures},
                                 indent=1, default=str))
    print_table(captures)
    return 0


if __name__ == "__main__":
    sys.exit(main())
