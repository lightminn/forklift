#!/usr/bin/env python3
"""The bundled toy pallet's recognition (P8b / 9, ``bundled_recognition``) run offline on the team's saved D435i frames
(ws1 data/d435i_noise/2026-10-16: Z16 depth only, 30 frames per capture, a level camera on a stand, lens 0.27 m).
The 2026-11-18 run (docs/validation/2026-11-18-real-d435i-offline-recognition.md) read these frames with the EPAL / T11
far fit; this one reads them with the path the real truck's B / C stages use (``geometric_proposals.propose`` with the
bundled spec, then ``bundled_candidates`` under stage B and stage C). Nothing in the recognition is changed: the spec
is the one the real run builds (``tools.bundled_spec.build`` on ``config/real/bundled_pallet_measurements.yaml``) and
the parameters are ``config/real/recognition_bundled.yaml``'s. This reports, it does not tune.

Proposers: ``geometric`` -- the runtime's depth-only proposer with the bundled fallback (what B / C read). ``roi`` --
one oracle proposal per frame, the capture's hand-drawn ROI cut to points above the floor and before the front + 0.5 m:
a stand-in for a perfect segmentation, to separate the proposer from the fit (no runtime has the ROI). Per frame the
toy's connected component (the proposer's labelling, the one holding most of the ROI's points) is also diagnosed: its
size and horizontal width, whether ``fit_faces`` finds a vertical face, and the bundled two-layer fallback's reason.

Mounts: ``nominal`` -- base_link on the floor under the lens, level (E4's toy_input). ``level`` -- the floor fitted per
capture (E4's floor_fit, the pallet ROI left out) moved onto z = 0: a floor alignment, not an extrinsic calibration.

Identity is read on ``shape_reasons`` -- the stage's rules without ``spec_provisional`` (the spec still carries
estimates, so every runtime identity is ``unconfirmed`` today) and without C's inherited ``b_openings_unverified``.
A shape-confirmed candidate is ``on_toy`` when its face centre is within 6 cm of the capture's reference front (E4
front_of on the 30-frame median: the near edge of the ROI's points above the floor and the middle of that layer) along
x and across and its yaw within 15 deg (the pallet was set square by hand, not measured); any other shape-confirmed
candidate is ``off_toy`` (a misreading). Wall captures have no pallet: every shape-confirmed candidate there is a
misreading. The toy30 captures show the 30 cm face, which the bundled spec does not register (its faces a / b are the
42 cm ones): a shape-confirmed candidate on it is reported apart as ``on_toy`` of the wrong face.

  PYTHONPATH=<repo>/src python bundled_offline.py DATA_DIR --json OUT.json [--jobs N]
  python bundled_offline.py --report OUT.json            # the table again from a saved result
"""

import argparse
import json
import math
import multiprocessing
import sys
import time
import warnings
from collections import Counter
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO), str(REPO / "tools"), str(REPO / "docs/validation/2026-11-07-e4-toy-pallet-diagnosis")]

FACE_M, YAW_DEG = 0.06, 15.0
TOY_COVER = 0.3  # a proposal is the toy's when its mask holds this share of the ROI's points above the floor
STAGES = ("B", "C")
MOUNTS = ("nominal", "level")
PROPOSERS = ("geometric", "roi")


def _setup():
    import yaml

    from forklift_core.perception.bundled_recognition import load_recognition_config
    from tools.bundled_spec import DEFAULT_MEASUREMENTS, build

    spec = build(yaml.safe_load(Path(DEFAULT_MEASUREMENTS).read_text()))
    cfg = load_recognition_config(REPO / "config/real/recognition_bundled.yaml")
    return spec, cfg["params"]


def _roi_mask(scene, roi, front_x):
    import e4_diagnose as E

    x0, y0, x1, y1 = roi
    grid = E.base_grid(scene)
    mask = np.zeros(scene.depth_m.shape, bool)
    p = grid[y0:y1, x0:x1]
    ok = np.isfinite(p).all(axis=2) & (p[..., 2] > 0.006) & (p[..., 0] < front_x + 0.5)
    mask[y0:y1, x0:x1] = ok
    return mask


def toy_component(scene, roi_mask, spec, params) -> dict:
    """The proposer's own labelling (read only) and the component holding most of the ROI's points: why it was kept
    or dropped (``propose`` drops a component with no face silently)."""
    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception.instance_fit import FitParams, camera_xyz, fit_faces, pixel_rays

    gp = G.GeometricParams()
    depth = np.asarray(scene.depth_m, float)
    valid = np.isfinite(depth) & (depth > 0)
    rays = pixel_rays(scene)
    cam = camera_xyz(scene)
    points = cam + np.where(valid, depth, 0.0)[..., None] * rays
    r = np.hypot(points[..., 0] - cam[0], points[..., 1] - cam[1])
    keep = valid & (r <= gp.range_max_m) & (points[..., 2] > gp.floor_a_m + gp.floor_b_per_m * r * r)
    labels = G._components(keep, depth, gp)  # noqa: SLF001
    n_roi = int(roi_mask.sum())
    out = {"roi_px": n_roi, "roi_kept_px": int((roi_mask & keep).sum())}
    hit = labels[roi_mask & (labels >= 0)]
    if not n_roi or hit.size == 0:
        out["component"] = None
        return out
    labs, counts = np.unique(hit, return_counts=True)
    lab = int(labs[np.argmax(counts)])
    comp = labels == lab
    pts = points[comp]
    xy = pts[:, :2]
    centre = np.median(xy, axis=0)
    bearing = np.arctan2(xy[:, 1] - cam[1], xy[:, 0] - cam[0])
    width = float(np.median(np.hypot(xy[:, 0] - cam[0], xy[:, 1] - cam[1])) * (bearing.max() - bearing.min()))
    faces = fit_faces(pts, cam, FitParams(), np.random.default_rng(0))
    from forklift_core.perception.bundled_recognition import fit_layered_front

    lay = fit_layered_front(pts, points[valid], cam, spec, params, stage="B") if not faces else None
    out["component"] = {"px": int(comp.sum()), "roi_share": float(counts.max() / n_roi),
                        "share_in_roi": float(counts.max() / comp.sum()), "centre_xy": [float(v) for v in centre],
                        "width_m": width, "z_range_m": [float(pts[:, 2].min()), float(pts[:, 2].max())],
                        "small": bool(comp.sum() < gp.min_pixels), "faces": len(faces),
                        "layered": None if lay is None else {"ok": bool(lay.ok), "reason": lay.reason,
                                                             "deck_scale_m": float(lay.deck_scale_m),
                                                             "counts": lay.counts}}
    return out


def _cand(c, ref, params):
    f = c.fit
    fx, fy = (float(v) for v in f.face_centre_xy)
    yaw = math.degrees(f.yaw_rad) if math.isfinite(f.yaw_rad) else math.nan
    row = {"id": c.proposal_id, "fit_ok": bool(f.ok), "fit_reason": f.reason, "face_xy": [fx, fy], "yaw_deg": yaw,
           "reach_m": float(f.reach_m), "deck_scale_m": float(f.deck_scale_m), "deck_span_m": float(f.deck_span_m),
           "leg_scale_m": (f.counts or {}).get("leg_scale_m"), "setback_err_m": float(f.setback_err_m),
           "face": f.face, "shape_reasons": list(c.shape_reasons), "reasons": list(c.reasons),
           "shape_ok": not c.shape_reasons}
    if ref is not None:
        # the fit's face-scale cap at the reference front's range (the fit keeps no reach when it stops early; the
        # camera is over base_link's origin in these captures, so the range is the front's horizontal distance)
        reach = math.hypot(ref[0], ref[1])
        row["cap_ref_m"] = max(params.max_face_scale_m, 0.5 * params.ray_margin_k * reach * reach)
    if ref is not None and math.isfinite(fx) and math.isfinite(yaw):
        row["d_front_m"] = fx - ref[0]
        row["d_across_m"] = fy - ref[1]
        row["near_ref"] = bool(abs(fx - ref[0]) <= FACE_M and abs(fy - ref[1]) <= FACE_M and abs(yaw) <= YAW_DEG)
    else:
        row["near_ref"] = False
    return row


def run_capture(task: tuple) -> dict:
    import e4_diagnose as E
    import near_refit_compare as N
    from PIL import Image

    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception.bundled_recognition import bundled_candidates
    from forklift_core.perception.instance_proposals import InstanceProposal

    root, name = task
    spec, params = _setup()
    capture = Path(root) / name
    meta = json.loads((capture / "capture.json").read_text())
    kind = name.split("_")[0]
    distance = float(meta["setup"]["distance_m"])
    roi = meta["setup"].get("roi")
    frames = [np.asarray(Image.open(p)) for p in sorted(capture.glob("z16_*.png"))]
    scenes = [N.toy_input(meta, f)[0] for f in frames]
    out = {"capture": name, "kind": kind, "distance_m": distance, "width": int(frames[0].shape[1]),
           "frames": len(frames), "arms": {}}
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
    stacked = np.stack(frames).astype(float)
    stacked[stacked == 0] = np.nan
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        median = N.toy_input(meta, np.nan_to_num(np.nanmedian(stacked, axis=0)).astype(np.uint16))[0]
    for mount in MOUNTS:
        m_scene = E.levelled(median, floor) if mount == "level" else median
        ref = None
        if kind != "wall" and roi:
            ref = E.front_of(m_scene, roi, distance)
        rows = {(p, st): [] for p in PROPOSERS for st in STAGES}
        for scene in scenes:
            s = E.levelled(scene, floor) if mount == "level" else scene
            t0 = time.perf_counter()
            found = G.propose(s, bundled=spec, bundled_params=params)
            prop_ms = 1e3 * (time.perf_counter() - t0)
            toy_ids, roi_mask, diag = [], None, None
            if ref is not None:
                roi_mask = _roi_mask(s, roi, ref[0])
                diag = toy_component(s, roi_mask, spec, params)
                n_roi = int(roi_mask.sum())
                for prop in found.proposals:
                    if n_roi and (np.asarray(prop.mask, bool) & roi_mask).sum() >= TOY_COVER * n_roi:
                        toy_ids.append(prop.proposal_id)
            over = [o for o in found.failures if o.reason == "oversize" and o.centre_xy is not None]
            over_near = ref is not None and any(
                math.hypot(o.centre_xy[0] - ref[0], o.centre_xy[1] - ref[1]) <= 0.5 for o in over)
            fails = Counter(o.reason for o in found.failures)
            for p in PROPOSERS:
                if p == "roi" and roi_mask is None:
                    continue
                props = found.proposals if p == "geometric" else [InstanceProposal("roi", roi_mask, 1.0, "oracle")]
                ids = toy_ids if p == "geometric" else ["roi"]
                for st in STAGES:
                    t1 = time.perf_counter()
                    cands = bundled_candidates(s, spec, stage=st, b_openings_through=True, params=params,
                                               proposals=props)
                    row = {"proposals": len(props), "toy_proposals": ids,
                           "proposer_failures": dict(fails), "oversize": len(over), "oversize_near": over_near,
                           "proposer_ms": prop_ms if p == "geometric" else 0.0,
                           "read_ms": 1e3 * (time.perf_counter() - t1),
                           "candidates": [dict(_cand(c, ref, params), toy=c.proposal_id in ids) for c in cands]}
                    if p == "geometric" and diag is not None:
                        row["toy_component"] = diag
                    rows[(p, st)].append(row)
        for (p, st), got in rows.items():
            if got:
                out["arms"][f"{p}/{mount}/{st}"] = {"reference": None if ref is None else list(ref), "frames": got}
    return out


def _correct(c, kind):
    """A shape-confirmed reading of the 42 cm face where it stands: on the toy's proposal, at the reference pose."""
    return bool(kind == "toy" and c["shape_ok"] and c["toy"] and c["near_ref"])


def summarise(doc: dict) -> list[dict]:
    """One row per capture and arm: frames with a toy proposal, a toy fit, a shape-confirmed toy (on / off the
    reference), any shape-confirmed misreading, the toy candidate's first failing reasons."""
    table = []
    for cap in doc["captures"]:
        for arm, got in cap.get("arms", {}).items():
            fr = got["frames"]
            n = len(fr)
            kind = cap["kind"]
            toy_prop = sum(1 for f in fr if f["toy_proposals"])
            toy_fit = sum(1 for f in fr if any(c["toy"] and c["fit_ok"] for c in f["candidates"]))
            hits = [any(_correct(c, kind) for c in f["candidates"]) for f in fr]
            on_toy = sum(hits)
            # the best window of n_c_frames consecutive frames (C votes over 15; 10 make the high-confidence share)
            win = 15
            best_win = max((sum(hits[i:i + win]) for i in range(max(1, len(hits) - win + 1))), default=0)
            # every other shape-confirmed candidate is a misreading: off the toy, off its pose, or the 30 cm face
            # (Codex review P2: a candidate overlapping the ROI at a wrong pose is one too)
            toy_shape_off = sum(1 for f in fr if any(c["shape_ok"] and c["toy"] and not _correct(c, kind)
                                                     for c in f["candidates"]))
            false = sum(1 for f in fr if any(c["shape_ok"] and not _correct(c, kind) for c in f["candidates"]))
            n_false = sum(sum(1 for c in f["candidates"] if c["shape_ok"] and not _correct(c, kind)) for f in fr)
            why = Counter()
            for f in fr:
                toys = [c for c in f["candidates"] if c["toy"]]
                if not f["toy_proposals"]:
                    comp = (f.get("toy_component") or {}).get("component")
                    if comp is None:
                        why["no_toy_component"] += 1
                    elif comp["small"]:
                        why["toy_component_small"] += 1
                    elif comp["faces"]:
                        why["toy_component_oversize_or_cut"] += 1
                    else:
                        why[f"no_face:{(comp['layered'] or {}).get('reason')}"] += 1
                elif not any(_correct(c, kind) for c in toys):
                    for r in {r for c in toys for r in (c["shape_reasons"] or ["pose_off_ref"])}:
                        why[r] += 1  # every reason of every toy candidate, once per frame
            table.append({"capture": cap["capture"], "kind": cap["kind"], "distance_m": cap["distance_m"],
                          "width": cap["width"], "arm": arm, "frames": n, "toy_proposal": toy_prop, "toy_fit": toy_fit,
                          "on_toy": on_toy, "best_window_15": best_win, "toy_shape_off_ref": toy_shape_off, "false_frames": false,
                          "false_candidates": n_false, "oversize_near": sum(1 for f in fr if f["oversize_near"]),
                          "candidates_per_frame": sum(len(f["candidates"]) for f in fr) / max(n, 1),
                          "toy_fail": dict(why.most_common(4)),
                          "read_ms_p50": float(np.median([f["proposer_ms"] + f["read_ms"] for f in fr])) if fr else 0})
    return table


def print_table(table: list[dict]) -> None:
    print("capture           arm                   toyP toyFit onToy win15 toyOff falseF falseN ovNear cand/f  toy_fail")
    for r in table:
        print(f"{r['capture']:<17} {r['arm']:<21} {r['toy_proposal']:>4} {r['toy_fit']:>6} {r['on_toy']:>5} "
              f"{r['best_window_15']:>5} "
              f"{r['toy_shape_off_ref']:>6} {r['false_frames']:>6} {r['false_candidates']:>6} {r['oversize_near']:>6} "
              f"{r['candidates_per_frame']:>6.1f}  {r['toy_fail']}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data", type=Path, nargs="?")
    ap.add_argument("--json", type=Path)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--only", nargs="*", help="capture names (default all)")
    ap.add_argument("--report", type=Path, help="print the table from a saved result and stop")
    a = ap.parse_args(argv)
    if a.report:
        import lzma

        raw = lzma.open(a.report).read() if a.report.suffix == ".xz" else a.report.read_bytes()
        doc = json.loads(raw)
        print_table(summarise(doc))
        return 0
    if a.data is None or a.json is None:
        ap.error("DATA_DIR and --json are required")
    names = sorted(p.name for p in a.data.iterdir() if p.is_dir() and (p / "capture.json").exists())
    if a.only:
        names = [n for n in names if n in a.only]
    tasks = [(str(a.data), n) for n in names]
    t0 = time.time()
    if a.jobs > 1:
        with multiprocessing.Pool(a.jobs) as pool:
            captures = pool.map(run_capture, tasks)
    else:
        captures = [run_capture(t) for t in tasks]
    spec, params = _setup()
    import dataclasses

    meta = {"data": str(a.data), "face_m": FACE_M, "yaw_deg": YAW_DEG, "toy_cover": TOY_COVER,
            "spec": {k: (list(v) if isinstance(v, tuple) else v) for k, v in dataclasses.asdict(spec).items()},
            "spec_provisional": list(spec.provisional), "params": dataclasses.asdict(params),
            "wall_s": time.time() - t0}
    doc = {"meta": meta, "captures": captures}
    a.json.write_text(json.dumps(doc, indent=1, default=str))
    print_table(summarise(doc))
    return 0


if __name__ == "__main__":
    sys.exit(main())
