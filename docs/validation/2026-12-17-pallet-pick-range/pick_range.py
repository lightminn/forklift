#!/usr/bin/env python3
"""How wide may B's search range be around a roughly picked pallet (plan docs/plans/2026-12-17-pallet-pick-range.md)?

``synthetic``: CPU scenes in their own seed band (1,400,000-1,499,999; not ``bundled_scenes``' dev or eval band). The
truck stands where the pick puts it -- the lens 1.75 m before the picked face, square to it -- and the pallet stands
off the pick by an error drawn from +-0.6 m / +-50 deg. ``single`` (none / wall / box), ``pair`` (a second pallet
beside it, 5-40 cm gap), ``other`` (look-alikes and the 30 cm face, no pallet). Ten noisy frames each, read once by
the runtime's ``read_frame``; every range is then judged on the same reads by ``range_stage``.
``real``: the saved 2026-10-16 D435i captures (no truth but the tape distance), frames 0-9, 10-19, 20-29, read the same
way, with picks drawn off the tape place.
``report``: the tables from the saved reads.

  PYTHONPATH=src python pick_range.py synthetic --json OUT --jobs N [--limit K]
  PYTHONPATH=src python pick_range.py real DATA_DIR --json OUT --jobs N
  PYTHONPATH=src python pick_range.py report --synthetic A --real B
"""

from __future__ import annotations

import os

for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "NUMBA_NUM_THREADS"):
    os.environ.setdefault(_k, "1")  # one thread per process: the pool is the parallelism

import argparse
import dataclasses
import json
import lzma
import math
import multiprocessing
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path[:0] = [str(REPO), str(REPO / "src"), str(HERE.parent / "2026-12-07-real-d435i-bundled-offline")]

SEED = 1_400_000
COUNTS = {"single": 180, "pair": 60, "other": 66}
ERR_M, ERR_DEG, OBSERVE_M, FRAMES = 0.6, 50.0, 1.75, 10
OTHER = ("flat", "legs_ahead", "four_legs", "two_legs", "wide", "plate_030", "plate_060", "plate_120", "plate_170",
         "face30", "face30")
RANGES = ((0.15, 15.0), (0.30, 30.0), (0.50, 30.0), (0.50, 45.0), (0.60, 45.0))


def _cfg():
    import yaml

    return yaml.safe_load((REPO / "config/real/recognition_bundled.yaml").read_text())


def _spec():
    from tools.bundled_scenes import synthetic_spec

    s = synthetic_spec()  # the scene is built from the spec, so its values are exact here
    return dataclasses.replace(s, provenance={k: "measured" for k in s.provenance})


def recipe(kind: str, rank: int) -> dict:
    seed = SEED + {"single": 0, "pair": 20_000, "other": 40_000}[kind] + rank
    rng = np.random.default_rng(seed)
    out = {"kind": kind, "seed": seed, "dx": float(rng.uniform(-ERR_M, ERR_M)), "dy": float(rng.uniform(-ERR_M, ERR_M)),
           "yaw_deg": float(rng.uniform(-ERR_DEG, ERR_DEG)), "face": "ab"[rank % 2]}
    if kind == "single":
        out.update(background=("none", "wall", "box_beside")[rank % 3], behind=float(rng.uniform(0.3, 1.0)))
    elif kind == "pair":
        out.update(gap=float(rng.uniform(0.05, 0.4)), side=float(rng.choice((-1.0, 1.0))))
    else:
        out.update(other=OTHER[rank % len(OTHER)])
    return out


def _place(local, x, y, yaw):
    from tools import scene_rig as R

    return R.place(local, x_m=float(x), y_m=float(y), yaw_rad=float(yaw))


def scene_boxes(s: dict, spec) -> list:
    """The scene in the lens's frame: the picked pallet centre at (observe + depth / 2, 0), yaw 0."""
    from tools import bundled_scenes as S
    from tools import scene_rig as R
    from forklift_core.perception import bundled_pallet as bp

    yaw = math.radians(s["yaw_deg"])
    n, left = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
    c = np.array([OBSERVE_M + spec.deck_depth_m / 2 + s["dx"], s["dy"]])
    if s["kind"] == "other":
        k = s["other"]
        if k == "face30":
            local = [R.Box((-b.centre_m[1], b.centre_m[0], b.centre_m[2]), (b.size_m[1], b.size_m[0], b.size_m[2]))
                     for b in bp.bundled_boxes(spec)]
            return _place(local, *c, yaw)
        kw = {"flat": dict(setback=0.0), "legs_ahead": dict(setback=-0.0125),
              "four_legs": dict(legs=(-0.19, -0.065, 0.065, 0.19)), "two_legs": dict(legs=(-0.19, 0.19)),
              "wide": dict(width=0.60)}.get(k) or dict(plate=int(k[-3:]) / 1000.0)
        return _place(S._stand_local(**kw), *c, yaw)
    out = _place(S._pallet_local(spec, face=s["face"]), *c, yaw)
    if s["kind"] == "pair":
        c2 = c + left * s["side"] * (spec.deck_width_m + s["gap"])
        out = out + _place(S._pallet_local(spec, face="a"), *c2, yaw)
        return out
    if s["background"] == "wall":
        w = c + n * (spec.deck_depth_m / 2 + s["behind"])
        out.append(R.Box((float(w[0]), float(w[1]), 0.5), (0.05, 3.0, 1.0), yaw))
    elif s["background"] == "box_beside":
        w = c + n * 0.05 + left * 0.47
        out.append(R.Box((float(w[0]), float(w[1]), 0.25), (0.4, 0.3, 0.5), yaw))
    return out


def _dump(reads) -> list:
    return [{"e": [[e.x, e.y, e.yaw, e.identity, list(e.reasons), e.openings_through, e.lens_to_face_m, e.blocked,
                    e.evidence_only] for e in r.entries],
             "o": [[o.x, o.y, o.extent_m, [list(c) for c in o.cells]] for o in r.oversize], "c": r.counts}
            for r in reads]


def _load(rows) -> list:
    from forklift_core.perception import bundled_decision as bd

    return [bd.FrameRead(tuple(bd.Entry(e[0], e[1], e[2], e[3], tuple(e[4]), e[5], e[6], blocked=e[7],
                                        evidence_only=e[8]) for e in r["e"]),
                         tuple(bd.Oversize(o[0], o[1], o[2], tuple(tuple(c) for c in o[3])) for o in r["o"]), r["c"])
            for r in rows]


def _synthetic(s: dict) -> dict:
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import bundled_recognition as br
    from tools import bundled_scenes as S
    from tools import scene_rig as R

    spec = _spec()
    params = br.load_recognition_config(REPO / "config/real/recognition_bundled.yaml")["params"]
    boxes = scene_boxes(s, spec)
    reads = [bd.read_frame(R.render(boxes, camera=S.CAMERA, noise_k=S.NOISE_K, noise_seed=s["seed"] * 100 + k,
                                    min_range_m=S.MIN_RANGE_M, intrinsics=S.INTRINSICS_848), spec, stage="B",
                           params=params) for k in range(FRAMES)]
    return {**s, "depth_m": spec.deck_depth_m, "width_m": spec.deck_width_m, "reads": _dump(reads)}


def _real(task) -> dict | None:
    import bundled_offline  # noqa: F401  (its import sets the paths of the E4 and near-refit helpers)
    import decision_offline as DO
    import e4_diagnose as E
    import near_refit_compare as N
    from PIL import Image

    from forklift_core.perception import bundled_decision as bd
    from tools.bundled_spec import DEFAULT_MEASUREMENTS

    root, name = task
    spec, params = DO._spec_params(DEFAULT_MEASUREMENTS)
    capture = Path(root) / name
    meta = json.loads((capture / "capture.json").read_text())
    scenes = [N.toy_input(meta, np.asarray(Image.open(p)))[0] for p in sorted(capture.glob("z16_*.png"))]
    if any(s is None for s in scenes):
        return None
    roi = meta["setup"].get("roi")
    fits = []
    for scene in scenes[:: max(1, len(scenes) // 6)]:
        grid = E.base_grid(scene).copy()
        if roi:
            x0, y0, x1, y1 = roi
            grid[y0:y1, x0:x1] = np.nan
        p = grid.reshape(-1, 3)
        fits.append(E.floor_fit(p[np.isfinite(p).all(axis=1)]))
    floor = tuple(float(np.mean([f[i] for f in fits])) for i in range(3))
    reads = [bd.read_frame(E.levelled(s, floor), spec, stage="B", params=params) for s in scenes]
    return {"capture": name, "kind": name.split("_")[0], "distance_m": float(meta["setup"]["distance_m"]),
            "depth_m": spec.deck_depth_m, "reads": _dump(reads)}


def judge(rows, pick, half, *, depth, centres) -> dict:
    """One range's decision: the registrable rows near a true pallet centre (10 cm / 15 deg), the others, the status."""
    from forklift_core.perception import bundled_decision as bd

    dec = _cfg()["decision"]
    d = bd.range_stage(_load(rows), bd.Range(*pick, half[0], half[1], picked=True), dec, deck_depth_m=depth)
    true, false, err = set(), 0, []
    for c in d.clusters:
        if not c.registrable:
            continue
        px, py, pyaw = bd.pallet_centre((c.x, c.y, c.yaw), depth)
        for i, (tx, ty, tyaw) in enumerate(centres):
            dy = math.degrees(math.remainder(pyaw - tyaw, math.tau))
            a = (px - tx) * math.cos(tyaw) + (py - ty) * math.sin(tyaw)
            b = -(px - tx) * math.sin(tyaw) + (py - ty) * math.cos(tyaw)
            if math.hypot(a, b) <= 0.10 and abs(dy) <= 15.0:
                true.add(i)
                err.append([a, b, dy])
                break
        else:
            false += 1
    return {"status": d.status, "true": sorted(true), "false": false, "err": err,
            "registrable": sum(c.registrable for c in d.clusters), "clusters": len(d.clusters),
            "flags": sorted({f for c in d.clusters if c.registrable for f in c.flags})}


def _read(p: Path):
    return json.loads(lzma.open(p).read() if p.suffix == ".xz" else p.read_bytes())


def report(synthetic: Path | None, real: Path | None) -> dict:
    out: dict = {}
    if synthetic:
        rows = []
        for s in _read(synthetic):
            c = (OBSERVE_M + s["depth_m"] / 2, 0.0)
            yaw = math.radians(s["yaw_deg"])
            p = (c[0] + s["dx"], c[1] + s["dy"], yaw)
            centres = [] if s["kind"] == "other" else [p]
            if s["kind"] == "pair":
                g = s["side"] * (s["width_m"] + s["gap"])
                centres.append((p[0] - math.sin(yaw) * g, p[1] + math.cos(yaw) * g, yaw))
            for h in RANGES:
                r = judge(s["reads"], (*c, 0.0), h, depth=s["depth_m"], centres=centres)
                lens = (p[0] - math.cos(yaw) * s["depth_m"] / 2) * math.cos(yaw) + (
                    p[1] - math.sin(yaw) * s["depth_m"] / 2) * math.sin(yaw)
                rows.append({k: v for k, v in s.items() if k != "reads"} | {"half": list(h), "lens_face_m": lens} | r)
        out["synthetic"] = rows
    if real:
        rng = np.random.default_rng(SEED + 90_000)
        picks = [(float(rng.uniform(-0.5, 0.5)), float(rng.uniform(-0.5, 0.5)), float(rng.uniform(-30, 30)))
                 for _ in range(40)]
        rows = []
        for c in _read(real):
            x = c["distance_m"] + c["depth_m"] / 2
            for w in range(0, len(c["reads"]) - FRAMES + 1, FRAMES):
                for j, (dx, dy, dq) in enumerate([(0.0, 0.0, 0.0), *picks]):
                    for h in RANGES:
                        r = judge(c["reads"][w:w + FRAMES], (x + dx, dy, math.radians(dq)), h, depth=c["depth_m"],
                                  centres=[(x, 0.0, 0.0)] if c["kind"] == "toy" else [])
                        rows.append({"capture": c["capture"], "kind": c["kind"], "distance_m": c["distance_m"],
                                     "window": w, "pick": j, "half": list(h)} | r)
        out["real"] = rows
    return out


def summary(rep: dict) -> list:
    """The tables of the validation record, as lines."""
    out, share = [], (lambda rows, f: f"{sum(map(f, rows))}/{len(rows)}")
    for h in RANGES:
        at = [r for r in rep.get("synthetic", ()) if tuple(r["half"]) == tuple(h)]
        for kind in COUNTS:
            rows = [r for r in at if r["kind"] == kind]
            box = [r for r in rows if max(abs(r["dx"]), abs(r["dy"])) <= h[0] and abs(r["yaw_deg"]) <= h[1]]
            out.append(f"synthetic {kind:6s} {h}: found {share(rows, lambda r: 0 in r['true'])} (inside the range "
                       f"{share(box, lambda r: 0 in r['true'])}) | neighbour only "
                       f"{share(rows, lambda r: r['true'] == [1])} | a false row {share(rows, lambda r: r['false'] > 0)}"
                       f" | false alone {share(rows, lambda r: r['false'] > 0 and not r['true'])} | several rows "
                       f"{share(rows, lambda r: r['registrable'] > 1)}")
        at = [r for r in rep.get("real", ()) if tuple(r["half"]) == tuple(h)]
        for key in sorted({(r["kind"], r["distance_m"]) for r in at}):
            for tag, rows in (("centred", [r for r in at if r["pick"] == 0]), ("picked", [r for r in at if r["pick"]])):
                rows = [r for r in rows if (r["kind"], r["distance_m"]) == key]
                out.append(f"real {key[0]} {key[1]} m {h} {tag}: found {share(rows, lambda r: bool(r['true']))} | a false row "
                           f"{share(rows, lambda r: r['false'] > 0)} | several {share(rows, lambda r: r['registrable'] > 1)}")
    def oblique(r):
        """The face's turn from the view as ``pick_guide`` judges it: off the line from the lens to the face centre."""
        yaw = math.radians(r["yaw_deg"])
        x = OBSERVE_M + r["depth_m"] / 2 + r["dx"] - math.cos(yaw) * r["depth_m"] / 2
        y = r["dy"] - math.sin(yaw) * r["depth_m"] / 2
        return abs(math.degrees(math.remainder(yaw - math.atan2(y, x), math.tau)))

    last = [r for r in rep.get("synthetic", ()) if tuple(r["half"]) == tuple(RANGES[-1]) and r["kind"] == "single"
            and max(abs(r["dx"]), abs(r["dy"])) <= RANGES[-1][0] and abs(r["yaw_deg"]) <= RANGES[-1][1]]
    for near, far in ((0.0, 1.3), (1.3, 1.5), (1.5, 2.0), (2.0, 9.0)):
        for lo, hi in ((0, 20), (20, 30), (30, 45), (45, 90)):
            rows = [r for r in last if near <= r["lens_face_m"] < far and lo <= oblique(r) < hi]
            if rows:
                out.append(f"synthetic single {RANGES[-1]} lens-face {near}-{far} m, face {lo}-{hi} deg off the view: "
                           f"found {share(rows, lambda r: 0 in r['true'])}")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("cmd", choices=("synthetic", "real", "report"))
    ap.add_argument("data", type=Path, nargs="?")
    ap.add_argument("--json", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--limit", type=int)
    ap.add_argument("--synthetic", type=Path)
    ap.add_argument("--real", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "report":
        rep = report(a.synthetic, a.real)
        a.json.write_text(json.dumps(rep))
        print("\n".join(summary(rep)))
        return 0
    if a.cmd == "synthetic":
        fn, tasks = _synthetic, [recipe(k, i) for k, n in COUNTS.items() for i in range(min(n, a.limit or n))]
    else:
        fn, tasks = _real, [(str(a.data), p.name) for p in sorted(a.data.iterdir()) if (p / "capture.json").exists()]
    with multiprocessing.Pool(a.jobs) as pool:
        rows = [r for r in pool.imap(fn, tasks) if r is not None]
    a.json.write_text(json.dumps(rows))
    print(f"{a.cmd}: {len(rows)} rows")
    return 0


if __name__ == "__main__":
    sys.exit(main())
