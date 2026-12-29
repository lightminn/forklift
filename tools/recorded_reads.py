#!/usr/bin/env python3
"""The truck's recorded looks at the pallet, read again by this checkout: one JSON line a look.

``recorded_reads.py read OUT.jsonl SOURCE [...] [--jobs N]``: a source is an ``obs_*_C.pkl`` of an operating run
(``live/recognition_record.py``), a run folder holding them, or an ``.npz`` of depth stacks (frames x 480 x 640, one key a
look; ``--device`` gives its camera's ``device.json``, ``--like`` an ``obs`` file for the mount and the pallet). Every line holds the look's answer (``c_decide`` by the record's own
window and hand-over, this checkout's ``config/real/recognition_bundled.yaml``) and each frame's reads with why each was no vote, so what stands in the way is counted and not
guessed. A depth stack has no hand-over: its window is put about the median of what its frames read.

``recorded_reads.py table OUT.jsonl``: the looks as a table, and the reads of one stand compared among themselves.

Nothing here knows where the pallet really stood: nobody taped it. What can be said is how far reads of one standing pallet
lie from each other."""
from __future__ import annotations

import argparse
import dataclasses
import glob
import json
import math
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [p for p in (str(HERE), str(HERE / "src")) if p not in sys.path]
SAME_STAND_M, SAME_STAND_DEG = 0.004, 0.3


def rules(whole: int | None = None) -> tuple:
    """(``BundledParams``, the decision's values) of this checkout; ``whole``: its ``whole_frames`` in place of the file's."""
    from forklift_core.perception.bundled_recognition import load_recognition_config

    got = load_recognition_config(HERE / "config/real/recognition_bundled.yaml")
    params = got["params"] if whole is None else dataclasses.replace(got["params"], whole_frames=whole)
    return params, got["decision"]


def _entry(e) -> dict:
    return {"x": e.x, "y": e.y, "yaw": math.degrees(e.yaw), "sure": e.identity == "confirmed_shape", "why": list(e.reasons),
            "evidence_only": e.evidence_only, "lens": e.lens_to_face_m, "blocked": e.blocked, "span": e.deck_span_m}


def _fit(c) -> dict:
    f, ev = c.fit, c.evidence
    out = {"fit": f.reason or "ok", "reach": f.reach_m, "span": f.deck_span_m, "deck_scale_mm": 1000 * f.deck_scale_m,
           "setbacks_mm": [round(1000 * v, 1) for v in f.setbacks_seen_m], "setback_err_mm": 1000 * f.setback_err_m,
           "leg_n": list((f.counts or {}).get("legs", ())), "deck_n": (f.counts or {}).get("deck")}
    if ev is not None:
        out |= {"fill": ev["material_fill"], "through": ev["seen_through"], "ext": [e["share"] for e in ev["exterior"]],
                "ops": [[o["observed"], o["blocked"], o["blocked_cluster"]] for o in ev["openings"]],
                "floor": [ev["floor_height_m"], ev["floor_tilt_deg"]]}
    return out


def _reads(frames, mount, spec, params, through):
    """(the reads of a look as the truck makes them, ``real_recognition_feed.make_read``, a row for each): the reader's own
    candidates looked at as they pass."""
    from forklift_core.live import real_recognition_feed as rf
    from forklift_core.perception import bundled_decision as bd

    kept: list = []
    plain, whole = bd.bundled_candidates, bd.read_frame

    def watch(*a, **kw):
        kept.append(plain(*a, **kw))
        return kept[-1]

    def timed(*a, **kw):
        t0 = time.process_time()
        kept.append(())
        got = whole(*a, **kw)
        reads = got if isinstance(got, tuple) else (got,)
        took = (time.process_time() - t0) / len(reads)
        for read in reads:
            rows.append({"s": round(took, 3), "floor": None if read.floor is None else [read.floor.found, read.floor.height_m, read.floor.tilt_deg],
                         "entries": [_entry(e) for e in read.entries], "fits": [_fit(c) for c in kept[-1]], "counts": dict(read.counts)})
        return got

    bd.bundled_candidates, bd.read_frame, rows = watch, timed, []
    try:
        return rf.make_read(mount)(frames, spec, "C", params, through), rows
    finally:
        bd.bundled_candidates, bd.read_frame = plain, whole


def _decision(d) -> dict:
    out = {"status": d.status, "votes": d.votes, "flags": list(d.flags), "confidence": d.confidence, "blocked": d.blocked,
           "ambiguous": d.ambiguous}
    if d.spread is not None:
        out["spread"] = [1000 * d.spread[0], 1000 * d.spread[1], d.spread[2]]
    return out


def one_obs(job) -> dict:
    from forklift_core.live import recognition_record as rec
    from forklift_core.live import recognition_worker as rw
    from tools.gate_replay import mount_of

    path, whole, shift = job
    q = rec.load(path)
    params, decision = rules(whole)
    fz, mount, then = dataclasses.replace(q["frozen"], params=params, decision=decision), mount_of(q["mount"]), q["result"]
    if fz.relook_window is not None and fz.relook_window[0] >= rw.MAP_WINDOW[0]:
        fz = dataclasses.replace(fz, relook_window=rw.MAP_WINDOW)
    if shift is not None:  # the place looked for, wrong by so much
        h = fz.handoff
        fz = dataclasses.replace(fz, handoff=dataclasses.replace(h, b_face_odom=rw.compose(tuple(h.b_face_odom), shift)))
    rows: list = []

    def read(frames, spec, stage, params, through):
        got, more = _reads(frames, mount, spec, params, through)
        rows.extend(more)
        return got

    res = rw.compute(fz, read=read)
    p = Path(path)
    out = {"run": p.parents[1].name, "look": int(p.stem.split("_")[1]), "rear": list(fz.odom_rear), "stage": fz.stage,
           "t_s": fz.t_last_ns / 1e9, "base": list(rw.base_pose(fz.odom_rear, fz.rear_offset_m)), "status": res.status,
           "then": {"status": then["status"], "face": None, "votes": None}, "frames": rows}
    if then["candidates"]:
        c = then["candidates"][0]
        out["then"] |= {"face": c.get("face_odom"), "votes": c.get("votes"), "flags": c.get("flags")}
    if res.candidates:
        c = res.candidates[0]
        out |= {"face": list(c.face_odom), "votes": c.votes, "flags": list(c.flags), "spread": c.spread, "blocked": c.blocked,
                "look_for": res.look_for}
    return out


def one_stack(job) -> dict:
    """A depth stack, read by the run's own rules (``config/real``) about the median of its reads; by the whole shape about
    where a search of all the ground ahead puts it, wrong by ``--shift``."""
    from forklift_core.live import recognition_record as rec
    from forklift_core.live import recognition_worker as rw
    from forklift_core.live.real_recognition_feed import scene_from_frame
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import floor_refit, whole_pallet
    from tools.gate_replay import mount_of

    path, key, device, like, whole, shift = job
    dev = json.loads(Path(device).read_text())
    i = dev["intrinsics"] | {"coeffs": [0.0] * 5}
    q, (params, decision) = rec.load(like), rules(whole)
    mount, spec = mount_of(q["mount"]), q["frozen"].spec
    frames = [{"z16": z, "depth_scale": dev["depth_scale_m"], "intrinsics": i, "lift_m": 0.0} for z in np.load(path)[key]]
    out = {"run": Path(path).stem, "look": key, "rear": None, "base": [0.0, 0.0, 0.0], "stage": "C", "status": "c_unresolved",
           "then": None}
    at = None
    if params.whole_frames:
        scene, _ = floor_refit.refit(scene_from_frame(frames[0], mount)[0])
        found = whole_pallet.locate(scene, spec, (1.6, 0.0, 0.0, 0.7, 30.0))
        if not found:
            return out | {"frames": []}
        at = rw.compose(found[0][0], shift or (0.0, 0.0, 0.0))
        params = dataclasses.replace(params, look_at=(*at, 0.3, 20.0))
    reads, out["frames"] = _reads(frames, mount, spec, params, False)
    es = [e for r in reads for e in r.entries if 0.2 < e.lens_to_face_m < 2.0 and abs(e.y) < 0.5 and abs(e.yaw) < math.radians(40)]
    if es:
        at = at or tuple(float(np.median([getattr(e, k) for e in es])) for k in ("x", "y", "yaw"))
        d = bd.c_decide(reads, at, (0.3, 20.0), decision | {"n_c_frames": len(reads)},
                        centre_depth_m=spec.deck_depth_m, openings_apart=True)
        out |= _decision(d) | {"face": None if d.face is None else list(d.face)}
    return out


def sources(names, device, like):
    obs, stacks = [], []
    for n in names:
        p = Path(n)
        if p.is_dir():
            obs += sorted(glob.glob(str(p / "recognition" / "obs_*_C.pkl")) or glob.glob(str(p / "obs_*_C.pkl")))
        elif p.suffix == ".npz":
            stacks += [(str(p), k, str(device), str(like)) for k in np.load(p).files]
        else:
            obs.append(str(p))
    return obs, stacks


def read_all(out: Path, names, jobs: int, device, like, whole=None, shift=None) -> None:
    obs, stacks = sources(names, device, like)
    with ProcessPoolExecutor(jobs) as pool, open(out, "w") as f:
        for got in (pool.map(one_obs, [(p, whole, shift) for p in obs]), pool.map(one_stack, [(*j, whole, shift) for j in stacks])):
            for row in got:
                f.write(json.dumps(row, default=float) + "\n")
                f.flush()


# --- the table -----------------------------------------------------------------------------------------------------
def rel(row):
    """The face from the look's own lens: (ahead, left, heading deg) in base_link, or None."""
    if not row.get("face"):
        return None
    bx, by, bw = row["base"]
    x, y, w = row["face"]
    c, s = math.cos(bw), math.sin(bw)
    return c * (x - bx) + s * (y - by), -s * (x - bx) + c * (y - by), math.degrees(math.remainder(w - bw, math.tau))


def lens(row) -> float:
    v = [e["lens"] for f in row["frames"] for e in f["entries"] if 0.2 < e["lens"] < 1.8]
    return float(np.median(v)) if v else math.nan


def stands(rows) -> list:
    """The looks from one stand of the truck, in order."""
    out: list = []
    for r in rows:
        if r["rear"] is None:
            continue
        a = out[-1][-1] if out else None
        if (a and a["run"] == r["run"] and math.dist(a["rear"][:2], r["rear"][:2]) < SAME_STAND_M
                and abs(math.degrees(a["rear"][2] - r["rear"][2])) < SAME_STAND_DEG):
            out[-1].append(r)
        else:
            out.append([r])
    return out


def table(path: Path) -> None:
    rows = [json.loads(x) for x in Path(path).read_text().splitlines()]
    print("| run | look | lens m | then votes | votes | ahead mm | left mm | heading deg | spread mm mm deg | warnings | why no vote (frames) | s a frame |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        at, why = rel(r), Counter()
        for f in r["frames"]:
            why.update({w for e in f["entries"] for w in e["why"] if w != "b_openings_unverified"} if f["entries"] else
                       (set(f["counts"]) or {"nothing"}))
        sp = r.get("spread")
        k = 1000 if r["then"] is not None else 1
        print(f"| {r['run'][-11:]} | {r['look']} | {lens(r):.2f} | {'-' if not r['then'] else r['then']['votes'] or 0} | {r.get('votes') or 0} | "
              + ("- | - | - | " if at is None else f"{1000 * at[0]:.0f} | {1000 * at[1]:.0f} | {at[2]:.2f} | ")
              + ("- | " if not sp else f"{k * sp[0]:.1f} {k * sp[1]:.1f} {sp[2]:.2f} | ")
              + " ".join(r.get("flags") or [r["status"]]) + " | " + " ".join(f"{a}:{b}" for a, b in why.most_common(5))
              + f" | {np.median([f['s'] for f in r['frames']] or [math.nan]):.2f} |")
    pairs = [(a, b) for s in stands(rows) for a, b in zip(s, s[1:]) if a.get("face") and b.get("face")]
    if pairs:
        d = np.array([np.subtract(rel(b), rel(a)) for a, b in pairs])
        print(f"\nTwo looks from one stand, {len(pairs)} pairs, rms: ahead {1000 * np.sqrt((d[:, 0] ** 2).mean()):.1f} mm, "
              f"left {1000 * np.sqrt((d[:, 1] ** 2).mean()):.1f} mm, heading {np.sqrt((d[:, 2] ** 2).mean()):.2f} deg")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    a = sub.add_parser("read")
    a.add_argument("out", type=Path)
    a.add_argument("source", nargs="+")
    a.add_argument("--jobs", type=int, default=1)
    a.add_argument("--device", type=Path)
    a.add_argument("--like", type=Path)
    a.add_argument("--whole", type=int, help="whole_frames in place of the config's (0: the front edge, frame by frame)")
    a.add_argument("--shift", type=float, nargs=3, metavar=("AHEAD_M", "LEFT_M", "DEG"), help="the place looked for, wrong by so much")
    b = sub.add_parser("table")
    b.add_argument("out", type=Path)
    o = ap.parse_args(argv)
    if o.do == "read":
        shift = None if o.shift is None else (o.shift[0], o.shift[1], math.radians(o.shift[2]))
        read_all(o.out, o.source, o.jobs, o.device, o.like, o.whole, shift)
    else:
        table(o.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
