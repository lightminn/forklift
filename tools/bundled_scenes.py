#!/usr/bin/env python3
"""CPU synthetic scenes for the bundled toy pallet (design docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md 4).

Three cases, each scene with its expected outcome, in their own seed band (1,200,000-1,299,999: dev from 1,200,000,
eval from 1,250,000), apart from ``tools/recognition_scenes`` (whose catalogues and digests this does not touch):

- ``BP`` positives: the pallet's 42 cm face (a or b) at 0.5 / 0.8 / 1.0 m (judged as C) or 1.5 / 2.0 m (as B), yaw
  +-10 deg, lateral +-0.1 m, a wall behind or a box beside; the middle and back rows moved / thickened from the
  judge's model (their places are not measured). Expected: the pallet confirmed.
- ``BN`` negatives: look-alikes at the pallet's scale (flat front, legs ahead, four legs, two legs, a wider deck,
  plates closing the openings 30 / 60 / 120 / 170 mm in) and the pallet turned to show its 30 cm face. Expected:
  nothing registrable. C-range kinds are judged without B evidence and counted on ``shape_reasons`` (Codex round 4
  P2-5); the flat front is a C kind only (B cannot see a 12 mm setback through its noise, design 3.3).
- ``BH`` the blade-height bar: the pallet-like stand with a 55 x 10 mm bar across one blade's place, 27.5-52.5 mm
  up and 50-180 mm in, at B 1.5 and 2.0 m (tallied apart). Expected: nothing registrable. Part of that volume is out
  of every B ray's reach (the deck hides it), so this case measures the residual risk; it is not part of BN's zero.
- ``BX`` mixed: the pallet and a flat-front stand side by side (expected: the pallet confirmed, the stand not), or
  the pallet half hidden behind a box (expected: undetermined -- nothing confirmed).

The judge never sees the placement: ``judge`` gets the rendered frame and the spec only; ``score`` reads the
placement afterwards. A recognition field that is not measured blocks registration (``spec_provisional``); scoring
reads the reasons without it, since the synthetic pallet is the spec by construction.

  python tools/bundled_scenes.py run --split dev [--cases BP BN BX BH] [--limit N] --out-dir DIR
  python tools/bundled_scenes.py run --split eval --out-dir DIR      # whole band, once; the ledger
      docs/validation/bundled_scenes_eval_reads.jsonl refuses a second read (commit it with the result)
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from forklift_core.perception import bundled_pallet as bp
from forklift_core.perception import bundled_recognition as br
from forklift_core.sensors.rgbd import PinholeIntrinsics
from tools import scene_rig as R

SPLITS = {"dev": 1_200_000, "eval": 1_250_000}
BAND_END = 1_300_000
COUNTS = {"BP": 40, "BN": 40, "BX": 10, "BH": 20}  # per split
CAMERA = R.Camera(xyz_m=(0.0, 0.0, 0.27), tilt_rad=0.10)  # provisional mount until row 0 (measured camera-mount)
NOISE_K = 0.0060  # team D435i 848 (config/depth_noise_d435i_team.yaml)
MIN_RANGE_M = 0.28
BP_DISTANCES = (0.5, 0.8, 1.0, 1.5, 2.0)
C_MAX_M = 1.0
BN_KINDS = ("flat", "legs_ahead", "four_legs", "two_legs", "wide_b", "wide_c", "plate_030", "plate_060",
            "plate_120", "plate_170", "face30")
BX_KINDS = ("beside_stand", "half_hidden")
# BH: the blade-height bar (Codex round 7 P2-2) -- the blades' band (fork_fit: centre 40 mm, 25 mm thick) and the
# insertion depth (min(0.30 x 0.6, carriage - 16 mm) = 180 mm); each bar at 1.5 and at 2.0 m, tallied apart
BH_DISTANCES = (1.5, 2.0)
BH_HEIGHT_M = (0.0325, 0.0475)  # the bar's centre (10 mm tall): inside 27.5-52.5 mm
BH_DEPTH_M = (0.05, 0.18)       # behind the deck's front edge
REPO = Path(__file__).resolve().parents[1]
CONFIG = REPO / "config/real/recognition_bundled.yaml"
# the eval band's reads, tracked with the code (Codex round 6 P2-3): one line per read, a second read is refused
EVAL_LEDGER = REPO / "docs/validation/bundled_scenes_eval_reads.jsonl"
# the operating depth grid: team D435i 848 x 480 (2026-10-16 capture toy_0p50m_848, device intrinsics)
INTRINSICS_848 = PinholeIntrinsics(width=848, height=480, fx=429.3133544921875, fy=429.3133544921875,
                                   cx=422.51373291015625, cy=238.45211791992188, frame_id="camera_depth_optical_frame")
# a candidate matches the pallet within C's accuracy; a B candidate within half of the C search window (B only
# brings the truck to C, the other half is left for following and stopping: row 12b)
MATCH_M, MATCH_DEG = 0.03, 3.0


def synthetic_spec() -> bp.BundledPalletSpec:
    """The shape the scenes are built from and judged with: today's estimates and the 2026-10-16 setback reading
    (12-16 mm), labelled ``estimate`` (so ``spec_provisional`` stands; scoring reads around it)."""
    names = ("deck_width_m", "deck_depth_m", "deck_thickness_m", "entry_height_m", "column_spacing_m",
             "column_width_top_m", "column_width_bottom_m", "row_spacing_m", "row_width_top_m", "row_width_bottom_m",
             "setback_a_m", "setback_b_m")
    return bp.BundledPalletSpec(
        deck_width_m=0.42, deck_depth_m=0.30, deck_thickness_m=0.02, entry_height_m=0.065, column_spacing_m=0.19,
        column_width_top_m=0.045, column_width_bottom_m=0.040, row_spacing_m=0.12, row_width_top_m=0.035,
        row_width_bottom_m=0.030, setback_a_m=(0.014, 0.012, 0.016), setback_b_m=(0.013, 0.015, 0.011),
        provenance={k: "estimate" for k in names})


@dataclass(frozen=True)
class Scene:
    case: str
    kind: str
    seed: int
    split: str
    stage: str              # B or C: the rules it is judged under
    face_x: float           # the front deck edge's centre (the thing shown), base_link
    y: float
    yaw_deg: float          # the insertion direction
    face: str               # a / b (the pallet), '-' otherwise
    background: str         # none / wall / box_beside
    expected: str           # pallet / none / undetermined
    pallet_xy: tuple | None  # the pallet's front deck edge centre when one stands in the scene (scoring only)
    pallet_yaw_deg: float | None
    extra: tuple = ()       # kind-specific numbers (interior moves, plate depth, ...)


def recipe(case: str, rank: int, split: str) -> Scene:
    seed = SPLITS[split] + {"BP": 0, "BN": 20_000, "BX": 40_000, "BH": 45_000}[case] + rank
    assert seed < BAND_END
    # BH comes in pairs: ranks 2k and 2k+1 draw the same bar, pose and noise and differ in distance only
    # (Codex round 8 P2-2), so 1.5 and 2.0 m compare the same object
    rng = np.random.default_rng(seed - rank % 2 if case == "BH" else seed)
    y = float(rng.uniform(-0.1, 0.1))
    yaw = float(rng.uniform(-10.0, 10.0))
    if case == "BP":
        d = BP_DISTANCES[rank % len(BP_DISTANCES)]
        face = "ab"[(rank // len(BP_DISTANCES)) % 2]
        bg = ("none", "wall", "box_beside")[rank % 3]
        extra = (float(rng.uniform(-0.02, 0.02)), float(rng.uniform(0.0, 0.015)), float(rng.uniform(0.3, 1.0)))
        return Scene(case, "pallet", seed, split, "C" if d <= C_MAX_M else "B", d, y, yaw, face, bg, "pallet",
                     (d, y), yaw, extra)
    if case == "BN":
        kind = BN_KINDS[rank % len(BN_KINDS)]
        b_kind = kind.startswith("plate") or kind == "wide_b"
        d = float(rng.choice((1.5, 2.0))) if b_kind else float(rng.choice((0.5, 0.8, 1.0)))
        if kind == "face30":
            yaw = float(rng.choice((-20.0, 0.0, 20.0)))
        return Scene(case, kind, seed, split, "B" if b_kind else "C", d, y, yaw, "-", "none", "none", None, None,
                     (int(kind[-3:]) / 1000.0,) if kind.startswith("plate") else ())
    if case == "BH":
        d = BH_DISTANCES[rank % len(BH_DISTANCES)]
        extra = (float(rng.uniform(*BH_HEIGHT_M)), float(rng.uniform(*BH_DEPTH_M)), float(rng.choice((-1.0, 1.0))),
                 float(rng.uniform(-0.01, 0.01)))
        return Scene(case, "bar", seed - rank % 2, split, "B", d, y, yaw, "-", "none", "none", None, None, extra)
    kind = BX_KINDS[rank % len(BX_KINDS)]
    d = float(rng.choice((0.8, 1.0)))
    y = float(rng.uniform(-0.05, 0.05))
    yaw = float(rng.uniform(-5.0, 5.0))
    side = float(rng.choice((-1.0, 1.0)))
    return Scene(case, kind, seed, split, "C", d, y, yaw, "a", "none",
                 "pallet" if kind == "beside_stand" else "undetermined", (d, y), yaw, (side,))


def catalogue(split: str, cases=("BP", "BN", "BX")) -> list[Scene]:
    return [recipe(c, k, split) for c in cases for k in range(COUNTS[c])]


def _pallet_local(spec, *, face, interior=(0.0, 0.0)) -> list[R.Box]:
    """The pallet centred on the origin with ``face`` toward -x; interior = (middle row shift, back row extra)."""
    out = []
    flip = -1.0 if face == "b" else 1.0  # face b toward -x: the model turned by pi
    for b in bp.bundled_boxes(spec):
        (cx, cy, cz), (sx, sy, sz) = b.centre_m, b.size_m
        if b.name.startswith("leg_x1"):
            cx += interior[0]
        far = "leg_x0" if face == "b" else "leg_x2"  # the row away from the camera
        if b.name.startswith(far):  # thicker toward the pallet's middle
            sx += interior[1]
            cx += -interior[1] / 2 if far == "leg_x2" else interior[1] / 2
        out.append(R.Box((flip * cx, flip * cy, cz), (sx, sy, sz)))
    return out


def _stand_local(*, width=0.42, legs=(-0.19, 0.0, 0.19), setback=0.0125, plate=None) -> list[R.Box]:
    """A stand at the pallet's scale centred on the origin, its front toward -x. ``setback`` < 0: legs ahead."""
    boxes = [R.Box((0.0, 0.0, 0.075), (0.30, width, 0.02))]
    for yy in legs:
        for row in (-0.15 + setback + 0.02, 0.0, 0.15 - setback - 0.02):
            boxes.append(R.Box((row, yy, 0.0325), (0.04, 0.0425, 0.065)))
    if plate is not None:
        boxes.append(R.Box((-0.15 + plate + 0.005, 0.0, 0.0325), (0.01, width - 0.01, 0.065)))
    return boxes


def _place_front(boxes, face_x, y, yaw_deg, depth=0.30):
    yaw = math.radians(yaw_deg)
    centre = np.array([face_x, y]) + depth / 2 * np.array([math.cos(yaw), math.sin(yaw)])
    return R.place(boxes, x_m=float(centre[0]), y_m=float(centre[1]), yaw_rad=yaw)


def boxes(scene: Scene, spec) -> list[R.Box]:
    s = scene
    if s.case == "BP":
        out = _place_front(_pallet_local(spec, face=s.face, interior=s.extra[:2]), s.face_x, s.y, s.yaw_deg)
        yaw = math.radians(s.yaw_deg)
        n, left = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
        if s.background == "wall":
            c = np.array([s.face_x, s.y]) + n * (spec.deck_depth_m + s.extra[2])
            out.append(R.Box((float(c[0]), float(c[1]), 0.5), (0.05, 2.0, 1.0), yaw))
        elif s.background == "box_beside":
            c = np.array([s.face_x, s.y]) + n * 0.2 + left * 0.45
            out.append(R.Box((float(c[0]), float(c[1]), 0.25), (0.4, 0.3, 0.5), yaw))
        return out
    if s.case == "BN":
        k = s.kind
        if k == "face30":  # the pallet turned a quarter: its 30 cm face toward the camera
            local = [R.Box((-b.centre_m[1], b.centre_m[0], b.centre_m[2]), (b.size_m[1], b.size_m[0], b.size_m[2]))
                     for b in bp.bundled_boxes(spec)]
            return _place_front(local, s.face_x, s.y, s.yaw_deg, depth=spec.deck_width_m)
        local = {"flat": dict(setback=0.0), "legs_ahead": dict(setback=-0.0125),
                 "four_legs": dict(legs=(-0.19, -0.065, 0.065, 0.19)), "two_legs": dict(legs=(-0.19, 0.19)),
                 "wide_b": dict(width=0.60), "wide_c": dict(width=0.60)}.get(k)
        if local is None:
            local = dict(plate=s.extra[0])
        return _place_front(_stand_local(**local), s.face_x, s.y, s.yaw_deg)
    if s.case == "BH":  # the pallet-like stand with a 55 mm x 10 mm bar across one blade's place
        h, depth, side, du = s.extra
        local = _stand_local() + [R.Box((-0.15 + depth + 0.005, side * 0.095 + du, h), (0.01, 0.055, 0.010))]
        return _place_front(local, s.face_x, s.y, s.yaw_deg)
    out = _place_front(_pallet_local(spec, face="a"), s.face_x, s.y, s.yaw_deg)
    yaw = math.radians(s.yaw_deg)
    n, left = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
    side = s.extra[0]
    if s.kind == "beside_stand":
        c = np.array([s.face_x, s.y]) + left * side * 0.60
        out += _place_front(_stand_local(setback=0.0), float(c[0]), float(c[1]), s.yaw_deg)
    else:  # a box 15 cm ahead of the face covering one half of it
        c = np.array([s.face_x, s.y]) - n * 0.25 + left * side * 0.12
        out.append(R.Box((float(c[0]), float(c[1]), 0.15), (0.10, 0.25, 0.30), yaw))
    return out


def render(scene: Scene, spec):
    return R.render(boxes(scene, spec), camera=CAMERA, noise_k=NOISE_K, noise_seed=scene.seed, min_range_m=MIN_RANGE_M,
                    intrinsics=INTRINSICS_848)


def judge(frame, spec, stage: str, params: br.BundledParams) -> list[br.BundledCandidate]:
    """What the operating path would see: the frame, the spec and the site's params, no placement."""
    if params.floor_refit:  # as ``bundled_decision.read_frame``
        from forklift_core.perception.floor_refit import refit

        frame, _ = refit(frame)
    return br.bundled_candidates(frame, spec, stage=stage, params=params)


def conditions(config: Path = CONFIG) -> dict:
    """Everything the verdict depends on, with a hash (Codex round 6 P2-2): spec, params, the C search window B is
    scored against (round 8 P2-3), grid, noise, mount."""
    loaded = br.load_recognition_config(config)
    doc = {"spec": synthetic_spec().to_json(), "params": dataclasses.asdict(loaded["params"]),
           "search": [loaded["decision"]["c_search_half_m"], loaded["decision"]["c_search_half_deg"]],
           "intrinsics": dataclasses.asdict(INTRINSICS_848), "noise_k": NOISE_K, "min_range_m": MIN_RANGE_M,
           "camera": {"xyz_m": list(CAMERA.xyz_m), "tilt_rad": CAMERA.tilt_rad}, "counts": COUNTS}
    doc["hash"] = hashlib.sha256(json.dumps(doc, sort_keys=True).encode()).hexdigest()
    return doc


def _passes(c: br.BundledCandidate) -> bool:
    """Registrable but for the synthetic spec's provenance; C without B evidence is read on its shape."""
    if c.stage == "C":
        return c.shape_reasons == ()
    return tuple(r for r in c.reasons if r != "spec_provisional") == ()


def score(scene: Scene, cands, search=(0.10, 10.0)) -> dict:
    passed = [c for c in cands if _passes(c)]
    true, false, err = [], [], None
    for c in passed:
        if scene.pallet_xy is not None:
            d = np.asarray(c.face_centre_xy) - np.asarray(scene.pallet_xy)
            dyaw = (math.degrees(c.yaw_rad) - scene.pallet_yaw_deg + 180.0) % 360.0 - 180.0
            tol_m, tol_deg = (search[0] / 2, search[1] / 2) if scene.stage == "B" else (MATCH_M, MATCH_DEG)
            if np.hypot(*d) <= tol_m and abs(dyaw) <= tol_deg:
                yaw = math.radians(scene.pallet_yaw_deg)
                n = np.array([math.cos(yaw), math.sin(yaw)])
                err = {"along_m": float(d @ n), "lateral_m": float(d @ np.array([-n[1], n[0]])), "yaw_deg": dyaw}
                true.append(c)
                continue
        false.append(c)
    if scene.expected == "pallet":
        ok = len(true) == 1 and not false
    else:  # none / undetermined: nothing may pass, not even the pallet (Codex round 6 P2-1)
        ok = not false and not true
    return {"case": scene.case, "kind": scene.kind, "seed": scene.seed, "stage": scene.stage,
            "face_x": scene.face_x, "expected": scene.expected, "ok": bool(ok), "n_true": len(true),
            "n_false": len(false), "error": err,
            "candidates": [{"id": c.proposal_id, "reasons": list(c.reasons), "shape_reasons": list(c.shape_reasons),
                            "face_centre_xy": list(c.face_centre_xy), "yaw_deg": math.degrees(c.yaw_rad)}
                           for c in cands]}


def run(split: str, cases, limit: int | None, out_dir: Path, *, ledger: Path = EVAL_LEDGER,
        config: Path = CONFIG) -> dict:
    cond = conditions(config)
    if split == "eval":
        # the whole band, every case, once per band -- whatever the output folder (Codex round 6 P2-3)
        if limit is not None or tuple(cases) != tuple(COUNTS):
            raise SystemExit("the eval band is read whole (every case, no limit), once")
        band = f"bundled_scenes:eval:{SPLITS['eval']}"
        reads = [json.loads(x) for x in ledger.read_text().splitlines() if x.strip()] if ledger.exists() else []
        if any(r["band"] == band for r in reads):
            raise SystemExit(f"{ledger}: {band} was read already (design 4: read once)")
        ledger.parent.mkdir(parents=True, exist_ok=True)
        with ledger.open("a") as fh:
            fh.write(json.dumps({"band": band, "conditions": cond["hash"],
                                 "read_at": time.strftime("%Y-%m-%dT%H:%M:%S%z")}) + "\n")
    out_dir.mkdir(parents=True, exist_ok=True)
    spec = synthetic_spec()
    params = br.BundledParams(**cond["params"])  # the one reading the hash covers
    search = tuple(cond["search"])
    rows = []
    for c in cases:
        for scene in catalogue(split, (c,))[:limit]:
            rows.append(score(scene, judge(render(scene, spec), spec, scene.stage, params), search=search))
    summary = {}
    for c in cases:
        sel = [r for r in rows if r["case"] == c]
        summary[c] = {"scenes": len(sel), "ok": sum(r["ok"] for r in sel),
                      "false_candidates": sum(r["n_false"] for r in sel),
                      "failed": [(r["kind"], r["seed"], r["face_x"]) for r in sel if not r["ok"]]}
        errs = [r["error"] for r in sel if r["error"]]
        for d in sorted({r["face_x"] for r in sel}) if c == "BH" else ():  # 1.5 and 2.0 m apart (Codex r7 P2-2)
            at = [r for r in sel if r["face_x"] == d]
            summary[c][f"at_{d:.1f}m"] = {"scenes": len(at), "ok": sum(r["ok"] for r in at)}
        if errs:
            summary[c]["max_abs"] = {k: max(abs(e[k]) for e in errs) for k in ("along_m", "lateral_m", "yaw_deg")}
    doc = {"split": split, "conditions": cond, "summary": summary, "scenes": rows}
    (out_dir / f"bundled_scenes_{split}.json").write_text(json.dumps(doc, indent=1) + "\n")
    return summary


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--split", choices=tuple(SPLITS), required=True)
    r.add_argument("--cases", nargs="+", choices=tuple(COUNTS), default=list(COUNTS))
    r.add_argument("--limit", type=int)
    r.add_argument("--out-dir", type=Path, required=True)
    a = ap.parse_args(argv)
    print(json.dumps(run(a.split, a.cases, a.limit, a.out_dir), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())

