#!/usr/bin/env python3
"""Offline replay of the real recognition gates (plan ``docs/plans/2026-12-08-gate-replay-tool.md``, PR-1).

Reads an operating run's ``recognition/obs_*.pkl`` (``real_autonomy --record-recognition``) with its ``run.jsonl``,
recomputes every observation through the real worker (``recognition_worker.compute`` on
``real_recognition_feed.make_read(mount)``), checks the baseline against what the truck computed, and runs output-
changing variants (``ransac_count_stride`` first) over the recorded window and every shorter run inside it.

What it proves (plan 2.3): a window whose **gate-read fields** (``gate_inputs``) are bit-identical to the baseline's
gives the same gate results after it under the same request and apply events. Operating timing is not checked by
this tool. A window whose gate-read fields differ is reported as changed, with the recognition-layer gates (G1
registrable, G2 ``c_gate``, G3 ``b_gate`` / ``recheck`` under the recovered corrections, G3b the suggested row, G3c the
C warnings) of both sides as a diagnostic; it is never counted as unchanged.

  python tools/gate_replay.py RUN_DIR [RUN_DIR ...] --variants stride2,stride4 --short --json OUT
  python tools/gate_replay.py --captures CAP_DIR --variants stride4 --json OUT   # dev data: B-C pairs (plan 5.6)
  python tools/gate_replay.py RUN_DIR ... --truth-tape ~/hwday/truth_tape.txt --json OUT     # + the truth arm (5.5)
"""
from __future__ import annotations

import argparse
import contextlib
import dataclasses
import hashlib
import json
import math
import re
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

SCHEMA = "gate_replay/1"
EXECUTION_WARNINGS = frozenset({"read_pool"})  # how the run read, not what it read (plan 2.3)
RECORD_ONLY = ("counts", "dropped", "proposals_odom")  # no gate reads them (plan 2.3; Codex round 3)
FROZEN_GATE_FIELDS = ("handoff", "range_map", "decision", "deck_depth_m", "start_ref_odom", "correction",
                      "odom_rear", "rear_offset_m")


# --- variants ---------------------------------------------------------------------------------------------------
def _stride(k: int):
    @contextlib.contextmanager
    def ctx():
        from forklift_core.perception import geometric_proposals as gp

        real = gp.FitParams
        gp.FitParams = lambda: dataclasses.replace(real(), ransac_count_stride=k)  # the one fit_faces caller
        try:
            yield
        finally:
            gp.FitParams = real
    return ctx


def variant(name: str):
    """``base`` or ``stride<k>``: a context manager that puts the variant in place for the reads inside it."""
    if name == "base":
        return contextlib.nullcontext
    if name.startswith("stride") and name[6:].isdigit() and int(name[6:]) >= 1:
        return _stride(int(name[6:]))
    raise ValueError(f"unknown variant {name!r} (base, stride<k>)")


# --- canonical forms ----------------------------------------------------------------------------------------------
def canon(v):
    """A JSON-able form that keeps every bit: floats as ``float.hex``, arrays by their bytes' sha256."""
    if dataclasses.is_dataclass(v) and not isinstance(v, type):
        return {f.name: canon(getattr(v, f.name)) for f in dataclasses.fields(v)}
    if isinstance(v, (bool, type(None), str, int)):
        return v
    if isinstance(v, (float, np.floating)):
        return float(v).hex()
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.ndarray):
        return {"ndarray": hashlib.sha256(np.ascontiguousarray(v).tobytes()).hexdigest(), "dtype": str(v.dtype),
                "shape": list(v.shape)}
    if isinstance(v, dict) or hasattr(v, "items"):
        return {str(k): canon(x) for k, x in sorted(dict(v).items(), key=lambda kv: str(kv[0]))}
    if isinstance(v, (list, tuple)):
        return [canon(x) for x in v]
    return repr(v)


def gate_inputs(res) -> dict:
    """The fields the gates after the worker read (plan 2.3): status, every candidate field but its global-counter
    ID (normalised to its order), the warnings without the execution ones, the frames, and the frozen inputs the
    gates read again."""
    cands = []
    for c in res.candidates:
        d = canon(c)
        d.pop("candidate_id", None)
        cands.append(d)
    warn = {k: v for k, v in dict(res.warnings).items() if k not in EXECUTION_WARNINGS}
    fz = res.frozen
    return {"status": res.status, "candidates": cands, "warnings": canon(warn), "frames": canon(res.frames),
            "frozen": {k: canon(getattr(fz, k)) for k in FROZEN_GATE_FIELDS}}


def record_only(res) -> dict:
    return {"counts": canon(res.counts), "dropped": canon(res.dropped), "proposals_odom": canon(res.proposals_odom)}


def digest(obj) -> str:
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


# --- reads: one per (frame, stage, through, params, variant), merged as make_read merges -------------------------
def _merge(warn: dict, w: dict) -> None:
    for key, val in w.items():  # real_recognition_feed.make_read's merge
        warn[key] = max(warn.get(key, val), val) if isinstance(val, (int, float)) else val


def frame_key(f) -> str:
    """A ring frame's (or a capture scene's) content key."""
    if isinstance(f, dict):
        h = hashlib.sha256(np.ascontiguousarray(f["z16"]).tobytes())
        h.update(json.dumps(canon({k: v for k, v in f.items() if k != "z16"}), sort_keys=True).encode())
        return h.hexdigest()
    return digest(canon(f))


class CachedRead:
    """``read(frames, spec, stage, params, through)`` as ``make_read(mount)`` without a pool, each frame read once
    per (stage, through, params, variant) and reused by every window that holds it (plan 5.7). ``scene`` makes the
    frame's scene and its warnings (the feed's ``scene_from_frame`` with the mount; a capture's scenes are already
    made)."""

    def __init__(self, scene, variant_name: str = "base"):
        self._scene, self.variant_name, self._memo, self._spec_keys = scene, variant_name, {}, {}
        self.reads = self.hits = 0

    def __call__(self, frames, spec, stage, params, through):
        from forklift_core.live.real_recognition_feed import Reads
        from forklift_core.perception import bundled_decision as bd

        kw = {} if params is None else {"params": params}
        warn, out = {}, []
        skey = self._spec_keys.get(id(spec))
        if skey is None or skey[0] is not spec:
            skey = self._spec_keys[id(spec)] = (spec, digest(canon(spec)))
        for f in frames:
            key = (frame_key(f), skey[1], stage, through, repr(params), self.variant_name)
            got = self._memo.get(key)
            if got is None:
                scene, w = self._scene(f)
                with variant(self.variant_name)():
                    got = (bd.read_frame(scene, spec, stage=stage, b_openings_through=through, **kw), dict(w))
                self._memo[key] = got
                self.reads += 1
            else:
                self.hits += 1
            _merge(warn, got[1])
            out.append(got[0])
        from forklift_core.live.real_recognition_feed import floor_warnings

        r = Reads(out)
        r.warnings = {**warn, **floor_warnings(out)}
        return r


def ring_scene(mount):
    from forklift_core.live.real_recognition_feed import scene_from_frame

    return lambda f: scene_from_frame(f, mount)


def mount_of(record_mount):
    """The feed's ``Mount`` from what the recorder kept (``Feed`` passes its ``Mount``; a dict is rebuilt)."""
    from forklift_core.live.real_recognition_feed import Mount

    if isinstance(record_mount, Mount):
        return record_mount
    if isinstance(record_mount, dict):
        return Mount(**record_mount)
    raise ValueError(f"no mount in the record ({type(record_mount).__name__})")


# --- windows (plan 5.7) -------------------------------------------------------------------------------------------
def windows(fz, short: bool):
    """(label, Frozen): the recorded window, and with ``short`` every contiguous run of 1 .. len-1 of its frames
    with ``frames_wanted`` the decision's N (the deadline's shortened window)."""
    yield ("full", 0, len(fz.frames)), fz
    if not short:
        return
    n_want = int(fz.decision["n_b_frames" if fz.stage == "B" else "n_c_frames"])
    for length in range(1, len(fz.frames)):
        for s in range(0, len(fz.frames) - length + 1):
            yield ("short", s, length), dataclasses.replace(fz, frames=tuple(fz.frames[s:s + length]),
                                                            frames_wanted=n_want)


# --- run records (plan 5.1, 5.2) ----------------------------------------------------------------------------------
def read_rows(path: Path) -> list:
    rows = []
    if path.exists():
        for line in path.read_text().splitlines():
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return rows


def _corr_from(face_map, face_odom) -> tuple:
    from forklift_core.live import recognition_worker as rw

    return tuple(float(v) for v in rw.compose(tuple(face_map), rw.inverse(tuple(face_odom))))


def _plain_json(v):
    return json.loads(json.dumps(v, default=str))


def link(summary: dict | None, rows: list, fz) -> dict:
    """The run.jsonl facts of one observation (plan 5.1). A committed result by its candidates' IDs; otherwise
    ``fits``, the ``recognition_observed`` rows of the same stage and pallet whose recorded fields fit it (clusters'
    ``face_map`` under the frozen correction, or with no candidates its frames, counts and dropped -- not the status,
    which is the apply's end: ``camera_changed``, ``relocalized``, ...). ``replay_run`` takes a fit only when it is
    the observation's one fit and no other observation fits that row too. Corrections: the commit one from a committed cluster's
    ``face_map``; a B registration's from ``recognition_registered.pose`` (the pallet centre of the face under it);
    a C registration's as the loop froze it (``c_region.correction``), else from its pose."""
    from forklift_core.live import recognition_worker as rw

    cands = list((summary or {}).get("candidates", []))
    ids = {c["candidate_id"]: c for c in cands if c.get("candidate_id")}
    out: dict = {"observe_id": None, "linked_by": None, "commit_correction": None, "commit_clusters": None,
                 "registered": [], "fits": []}
    observed = [r for r in rows if r.get("t") == "recognition_observed"]
    for r in observed:
        for cl in r.get("clusters", []):
            c = ids.get(cl.get("candidate_id"))
            if c is not None and out["commit_correction"] is None:
                out["observe_id"], out["linked_by"] = r.get("observe_id"), "candidate_id"
                out["commit_correction"] = _corr_from(cl["face_map"], c["face_odom"])
                out["commit_clusters"] = r.get("clusters", [])
    if out["observe_id"] is None and summary is not None:
        fits = []
        for r in observed:
            if r.get("stage") != fz.stage or r.get("pallet_id") != fz.pallet_id \
                    or r.get("range_revision") != int(fz.range_revision):
                continue
            cls = r.get("clusters", [])
            if any(cl.get("candidate_id") for cl in cls) or len(cls) != len(cands):
                continue
            if cands:
                ok = all(max(abs(a - b) for a, b in zip(cl["face_map"], rw.compose(tuple(fz.correction),
                                                                                    tuple(c["face_odom"])))) < 1e-9
                         for cl, c in zip(cls, cands))
            else:
                ok = all(_plain_json(r.get(k) or empty) == _plain_json(summary.get(k) or empty)
                         for k, empty in (("frames", []), ("counts", {}), ("dropped", {})))  # None: none recorded
            if ok:
                fits.append(r.get("observe_id"))
        out["fits"] = fits
    for r in rows:
        if r.get("t") == "recognition_registered" and r.get("candidate_id") in ids:
            c = ids[r["candidate_id"]]
            region = r.get("c_region") or {}
            if fz.stage == "C" and region.get("correction") is not None:
                corr, how = tuple(float(v) for v in region["correction"]), "recorded"
            else:
                x, y, yaw = (float(v) for v in r["pose"])
                face = (x - math.cos(yaw) * fz.deck_depth_m / 2, y - math.sin(yaw) * fz.deck_depth_m / 2, yaw)
                corr, how = _corr_from(face, c["face_odom"]), "from_pose"
            out["registered"].append({"candidate_index": list(ids).index(r["candidate_id"]),
                                      "register_serial": r.get("register_serial"), "correction": corr, "how": how,
                                      "rank": r.get("rank")})
    return out


def check_corrections(res, facts: dict) -> list:
    """Recovered corrections whose recorded verdict the baseline does not give again under them (a boundary the
    recovery's rounding crossed): B commit -- each committed cluster's recorded ``why`` against ``b_gate``; B
    registration -- the registered candidate passed ``b_gate``; B commit's recorded rank and suggestion against
    ``b_ranked``; C commit -- a committed C passed ``recheck`` (``commit_check``). Their keys are dropped from the
    diagnostics."""
    from forklift_core.live import recognition_worker as rw

    bad = []
    corr = facts.get("commit_correction")
    if res.frozen.stage == "C":
        if corr is not None and any(rw.recheck(c, res, corr) is not None for c in res.candidates):
            bad.append("commit")
        return bad
    if corr is not None:
        ranks = rw.b_ranked(res, corr) if res.candidates else {}
        for c, cl in zip(res.candidates, facts.get("commit_clusters") or []):
            rank, sug = ranks.get(c.candidate_id, (c.rank, False))
            if rw.b_gate(c, res, corr) != cl.get("why") or ("rank" in cl and int(rank) != cl["rank"]) \
                    or ("suggested" in cl and bool(sug) != bool(cl["suggested"])):
                bad.append("commit")
                break
    for reg in facts["registered"]:
        c = res.candidates[reg["candidate_index"]] if reg["candidate_index"] < len(res.candidates) else None
        rank = None if c is None else rw.b_ranked(res, reg["correction"]).get(c.candidate_id, (c.rank,))[0]
        if c is None or rw.b_gate(c, res, reg["correction"]) is not None \
                or (reg.get("rank") is not None and int(rank) != int(reg["rank"])):
            bad.append(f"register_{reg['register_serial']}")
    return bad


# --- the recognition-layer gates (plan 2.1) -----------------------------------------------------------------------
def gates(res, correction) -> dict:
    from forklift_core.live import real_recognition as rr
    from forklift_core.live import recognition_worker as rw

    stage = res.frozen.stage
    out = {"G1_registrable": res.status in rr._REGISTRABLE[stage], "candidates": []}  # noqa: SLF001
    ranks = rw.b_ranked(res, correction) if stage == "B" and res.candidates else {}
    for i, c in enumerate(res.candidates):
        row = {"index": i}
        if stage == "B":
            row["G3_b_gate"] = rw.b_gate(c, res, correction)
            row["G3b_rank"], row["G3b_suggested"] = ranks.get(c.candidate_id, (None, False))
        else:
            row["G2_c_gate"] = rw.c_gate(c)
            row["G3_recheck"] = rw.recheck(c, res, correction)
        out["candidates"].append(row)
    warn = rw.c_warnings(res, correction) if stage == "C" else []
    if res.candidates:
        warn = warn + rw.drift_warnings(res, correction)
    out["G3c_warnings"] = warn
    return out


# --- baseline against the record (plan 4.1) -----------------------------------------------------------------------
def baseline_check(res, summary: dict | None) -> str | None:
    """None when the recomputed result's summary fields equal the record's bit for bit, else what differs. The
    record keeps the summary fields only (#844): spread and rivals are compared recomputed against recomputed."""
    from forklift_core.live import recognition_record as rec

    if summary is None:
        return "no_result_in_record"
    mine = rec.result_summary(res)
    if mine["status"] != summary["status"]:
        return f"status:{summary['status']}->{mine['status']}"
    if len(mine["candidates"]) != len(summary["candidates"]):
        return "candidate_count"
    for a, b in zip(mine["candidates"], summary["candidates"]):
        if a["face_odom"] != b["face_odom"]:
            far = max(abs(x - y) for x, y in zip(a["face_odom"], b["face_odom"]))
            return f"face:{'numeric' if far < 1e-6 else 'differs'}:{far:.3g}"
        for k in ("votes", "blocked", "flags"):
            if a[k] != b[k]:
                return f"{k}"
    if mine["frames"] != summary["frames"]:
        return "frames"
    if mine["counts"] != summary["counts"]:
        return "counts"
    if sorted(set(mine["warnings"]) - EXECUTION_WARNINGS) != sorted(set(summary["warnings"]) - EXECUTION_WARNINGS):
        return "warnings"
    # the rest, and every float by its bits (-0.0 is not 0.0): the whole summary but the IDs and execution warnings
    def norm(d):
        d = dict(d)
        d["candidates"] = [{k: v for k, v in c.items() if k != "candidate_id"} for c in d.get("candidates", [])]
        d["warnings"] = sorted(set(d.get("warnings", [])) - EXECUTION_WARNINGS)
        return canon(d)
    a, b = norm(mine), norm(summary)
    if a != b:
        return "summary:" + ",".join(sorted(k for k in set(a) | set(b) if a.get(k) != b.get(k)))
    return None


# --- one observation ----------------------------------------------------------------------------------------------
def compute(fz, read):
    """``recognition_worker.compute`` as the worker thread runs it: an exception is an ``error:<type>`` result."""
    from forklift_core.live import recognition_worker as rw

    try:
        return rw.compute(fz, read=read)
    except Exception as exc:  # noqa: BLE001 -- the worker's own handling (recognition_worker.Worker._run)
        return rw.Result(fz, f"error:{type(exc).__name__}", (), ())


def replay_obs(fz, reads: dict, names: list, short: bool, corrections: dict, truth: dict | None = None) -> list:
    """Every window of ``fz`` under every variant: rows with the gate-input digest, unchanged against ``base``, and
    the recognition-layer gates under each recovered correction. ``truth`` (``truth_context``): every variant's
    faces against the tape's face too (the truth arm, plan 5.5)."""
    rows = []
    for label, wfz in windows(fz, short):
        per = {}
        for name in names:
            res = compute(wfz, reads[name])
            gi = gate_inputs(res)
            per[name] = {"status": res.status, "gate_digest": digest(gi), "record_digest": digest(record_only(res)),
                         "gates": {k: gates(res, c) for k, c in corrections.items() if c is not None},
                         "faces": [[float(v) for v in c.face_odom] for c in res.candidates]}
        base = per["base"]
        row = {"window": {"kind": label[0], "start": label[1], "length": label[2]}, "stage": fz.stage,
               "variants": {}}
        for name in names:
            p = per[name]
            same = p["gate_digest"] == base["gate_digest"]
            v = {"status": p["status"], "unchanged": same,
                 "record_only_same": p["record_digest"] == base["record_digest"]}
            if truth is not None:
                v["truth"] = truth_row(p["faces"], truth)
            if not same or name == "base":
                v["gates"] = p["gates"]
                v["faces"] = p["faces"]
            if not same:
                v["face_delta"] = face_delta(base["faces"], p["faces"])
            row["variants"][name] = v
        rows.append(row)
    return rows


def face_delta(a: list, b: list):
    """Per baseline face, the nearest variant face's |d along|, |d lateral| (in the baseline face's axes), |d yaw|."""
    out = []
    for fa in a:
        best = None
        for fb in b:
            c, s = math.cos(fa[2]), math.sin(fa[2])
            dx, dy = fb[0] - fa[0], fb[1] - fa[1]
            d = (abs(c * dx + s * dy), abs(-s * dx + c * dy),
                 abs(math.atan2(math.sin(fb[2] - fa[2]), math.cos(fb[2] - fa[2]))))
            if best is None or math.hypot(d[0], d[1]) < math.hypot(best[0], best[1]):
                best = d
        out.append(None if best is None else [float(v) for v in best])
    return out


# --- the truth arm (plan 5.5; the field's truth line, docs/plans/2026-12-08-real-hwday-operating-lines.md #849) ----
START_REAR_ODOM = (0.0, 0.0, 0.0)  # the operating odometry's start in a record without a ``start_place`` row
ODOM_MAX_GAP_S = 0.2  # real_run's RealOdometry(max_gap_s=0.2): a longer STATE gap drops the motion across it
TRUTH_KEYS = ("앞", "좌", "각")  # ahead cm, left cm (+ left of the truck's centre line), yaw deg (+ CCW from above)
_NUMBER = re.compile(r"^[+-]?(\d+(\.\d*)?|\.\d+)$")


@dataclasses.dataclass(frozen=True)
class TapeTruth:
    """One ``truth_tape.txt`` line: the pallet's face centre from the middle of the two fork tips, with the truck
    parked where the run starts (before it moves), and the face's turn from square."""
    run: str
    ahead_m: float
    left_m: float
    yaw_rad: float
    label: str | None
    line: int


def parse_truth_tape(text: str) -> tuple:
    """({run: TapeTruth}, warnings). One line per run: ``run_143005 앞 182 좌 +3 각 -2 toy`` (the label optional,
    last). A line it cannot read is skipped with a warning, never a refusal (lead 2026-12-08); ``#`` starts a
    comment; a run's second line is skipped (the field does not measure twice)."""
    out: dict = {}
    warnings: list = []
    for no, raw in enumerate(text.lstrip("\ufeff").splitlines(), start=1):  # a BOM is not the first run's name
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        tok = line.split()
        run, vals, label, why = tok[0], {}, None, None
        if run in TRUTH_KEYS or _NUMBER.match(run):
            why = "no run name first"
        i = 1
        while why is None and i < len(tok):
            t = tok[i]
            if t in TRUTH_KEYS:
                if t in vals:
                    why = f"{t} twice"
                elif i + 1 >= len(tok) or not _NUMBER.match(tok[i + 1]):
                    why = f"{t} without a number"
                else:
                    vals[t] = float(tok[i + 1])
                    i += 2
                    continue
            elif i == len(tok) - 1 and len(vals) == len(TRUTH_KEYS):
                label = t
                i += 1
                continue
            else:
                why = f"unexpected {t!r}"
        if why is None and len(vals) != len(TRUTH_KEYS):
            why = "missing " + " ".join(k for k in TRUTH_KEYS if k not in vals)
        if why is None and not vals["앞"] > 0:
            why = "앞 must be ahead of the fork tips (> 0)"
        if why is None and not abs(vals["각"]) < 90:
            why = "각 must be within +-90"
        if why is None and run in out:
            why = f"{run} already on line {out[run].line}"
        if why is not None:
            warnings.append(f"line {no} skipped ({why}): {raw.strip()}")
            continue
        out[run] = TapeTruth(run, vals["앞"] / 100.0, vals["좌"] / 100.0, math.radians(vals["각"]), label, no)
    return out, warnings


def truth_face_odom(truth: TapeTruth, start_rear_odom, axle_to_fork_tip_m: float) -> tuple:
    """The tape's face in odom: from the rear axle where the truck stood to the middle of the fork tips, then the
    tape's ahead / left / turn. Its yaw points into the pallet (the faces' convention)."""
    from forklift_core.live import recognition_worker as rw

    tip = rw.compose(tuple(start_rear_odom), (float(axle_to_fork_tip_m), 0.0, 0.0))
    return tuple(float(v) for v in rw.compose(tip, (truth.ahead_m, truth.left_m, truth.yaw_rad)))


def truth_context(face_odom, spec, axle_to_fork_tip_m: float, stand=None) -> dict:
    from forklift_core.live.real_recognition_feed import nominal_fork_fit

    fit, _ = nominal_fork_fit(spec)  # the fit the operating C judges with while no fork trial is taken
    return {"face": tuple(face_odom), "fit": fit, "axle_to_fork_tip_m": float(axle_to_fork_tip_m),
            "stand": None if stand is None else tuple(stand)}


def odom_breaks(rows: list) -> list:
    """Where the run's odometry lost motion, as its ``state`` rows show it, one per STATE in ``RealOdometry.update``'s
    order: a new boot, an encoder cut flag (but the run's own ``stood``: told over a stand, nothing lost), the steering sensor's invalid flag (the firmware sends NaN steering with
    it), then a same-boot gap past ``ODOM_MAX_GAP_S`` from the last referenced sample. A steering read outside the
    steering model without the flag and a same-boot device loss are not in the rows."""
    from forklift_core.live.odom_history import ENCODER_CUT
    from forklift_core.mcu_link.messages import FaultFlag

    out, boot0, last_us, ref_us = [], None, None, None
    for r in rows:
        if r.get("t") != "state" or r.get("boot") is None or r.get("mcu_us") is None:
            continue
        boot, us, faults = int(r["boot"]), int(r["mcu_us"]), int(r.get("faults") or 0) & ~int(r.get("stood") or 0)
        cut, steer_bad = bool(faults & int(ENCODER_CUT)), bool(faults & int(FaultFlag.STEER_SENSOR_INVALID))
        if boot != boot0:
            first, boot0, last_us = boot0 is None, boot, us
            ref_us = None if cut or steer_bad else us
            if not first:
                out.append({"why": "reboot", "boot": boot, "mcu_us": us})
            elif cut or steer_bad:
                out.append({"why": "encoder_cut" if cut else "steering_invalid", "boot": boot, "mcu_us": us})
            continue
        if us <= last_us:
            continue  # a duplicate or older sample: no step
        last_us = us
        if cut or steer_bad:
            ref_us = None
            out.append({"why": "encoder_cut" if cut else "steering_invalid", "boot": boot, "mcu_us": us})
            continue
        if ref_us is None:
            ref_us = us  # a re-reference: the motion since the cut is already counted lost there
            continue
        gap, ref_us = us - ref_us, us
        if gap > ODOM_MAX_GAP_S * 1e6:
            out.append({"why": "gap", "boot": boot, "mcu_us": us, "gap_s": gap / 1e6})
    return out


def recorded_stands(rows: list) -> dict:
    """{register_serial: (along, lateral, yaw)}: a C mission's transition stand relative to its registered face
    (``state["c_mission"]["transition"]["fit"]``, carried on the mission's result in the ``end`` row), by the
    ``c_mission`` row's mission ID and serial; a hold retry's serial (``c_retry_registered``, the same candidate
    registered again) is kept under its root serial too, the latest retry's stand winning. The first per serial."""
    serial_of = {r.get("mission_id"): r.get("register_serial") for r in rows if r.get("t") == "c_mission"}
    root_of = {r.get("register_serial"): r.get("root_serial") for r in rows if r.get("t") == "c_retry_registered"}
    out: dict = {}

    def walk(o):
        if isinstance(o, dict):
            cm = o.get("c_mission")
            if isinstance(cm, dict) and "mission_id" in o:
                fit = (cm.get("transition") or {}).get("fit")
                serial = serial_of.get(o["mission_id"])
                if isinstance(fit, dict) and serial is not None \
                        and all(isinstance(fit.get(k), (int, float)) for k in ("along_m", "offset_m", "yaw_rad")):
                    out.setdefault(serial, tuple(float(fit[k]) for k in ("along_m", "offset_m", "yaw_rad")))
            for v in o.values():
                walk(v)
        elif isinstance(o, list):
            for v in o:
                walk(v)

    for r in rows:
        walk(r)
    for serial in sorted((k for k in out if k in root_of), key=lambda k: (k is None, k)):
        out[root_of[serial]] = out[serial]  # the retry the truck stood at, under the observation's own serial
    return out


def truth_row(faces: list, truth: dict) -> dict:
    """The face nearest the tape's (|d along|, |d lateral| in the tape face's axes, |d yaw|), and the truth arm: the
    truck stood on that face as it stood on the baseline's (``truth["stand"]``: the recorded C transition's rear
    relative to its registered face, ``c_region.relative_pose``; without one, square on the face with the fork tips
    at its plane), judged by ``c_region.fit_check`` against the tape's face with no recognition or envelope term
    (plan 5.5)."""
    from forklift_core.live import c_region as cr
    from forklift_core.live import recognition_worker as rw

    t = truth["face"]
    best = None
    for k, f in enumerate(faces):
        d = face_delta([list(t)], [f])[0]
        if best is None or math.hypot(d[0], d[1]) < math.hypot(best[1][0], best[1][1]):
            best = (k, d)
    if best is None:
        return {"face": None}
    k, d = best
    stand = truth.get("stand") or (-truth["axle_to_fork_tip_m"], 0.0, 0.0)
    rear = rw.compose(tuple(faces[k]), tuple(stand))
    fit = truth["fit"]
    chk = cr.fit_check(fit, rear=rear, face=t, recog=(0.0, 0.0, 0.0))
    margin = None
    if fit is not None and fit.m_eff_m is not None and "offset_at_face_m" in chk:
        margin = float(fit.m_eff_m - (abs(chk["offset_at_face_m"]) + math.tan(abs(chk["yaw_rad"])) * fit.depth_line_m))
    return {"face": k, "error": d, "stand": "recorded" if truth.get("stand") else "square",
            "fit_why": chk["why"], "offset_at_face_m": chk.get("offset_at_face_m"), "yaw_rad": float(chk["yaw_rad"]),
            "margin_m": margin}


def truth_summary(sources: list, names: list) -> dict:
    """Per variant (the baseline too), over the full windows with a tape line: the face error's max and p95 (along,
    lateral, yaw) and the truth arm's fit verdicts (plan 7.1 "참값 오차")."""
    out = {}
    for name in names:
        errs, verdicts, margins, none = [], Counter(), [], 0
        for src in sources:
            for ob in src["observations"]:
                for w in ob.get("windows", []):
                    tr = w["variants"].get(name, {}).get("truth")
                    if w["window"]["kind"] != "full" or tr is None:
                        continue
                    if tr["face"] is None:
                        none += 1
                        continue
                    errs.append(tr["error"])
                    verdicts[tr["fit_why"] or "fits"] += 1
                    if tr["margin_m"] is not None:
                        margins.append(tr["margin_m"])
        if not errs and not none:
            continue
        e = np.asarray(errs, dtype=float).reshape(-1, 3)
        out[name] = {"rows": len(errs), "no_face": none,
                     "max": None if not len(e) else [float(v) for v in e.max(axis=0)],
                     "p95": None if not len(e) else [float(v) for v in np.percentile(e, 95, axis=0)],
                     "arm": dict(verdicts), "margin_min_m": min(margins) if margins else None}
    return out


def default_axle_to_fork_tip_m(vehicle: Path) -> float:
    """The operating run's: the chassis model ``vehicle.yaml`` names, its URDF beside it (``real_run``)."""
    from forklift_core.live.real_run import chassis_reference
    from forklift_core.plant.real_vehicle import chassis_model_path

    return chassis_reference(chassis_model_path(vehicle).parent / "forklift.urdf")[0]


def replay_run(run_dir: Path, names: list, short: bool, tape: dict | None = None,
               axle_to_fork_tip_m: float | None = None) -> dict:
    from forklift_core.live import recognition_record as rec

    folder = run_dir / "recognition"
    rows = read_rows(run_dir / "run.jsonl")
    out = {"run": str(run_dir), "observations": [], "excluded": Counter()}
    cache: dict = {}
    # first pass: every observation's fitting rows, so a row two observations fit links neither (plan 5.1)
    fit_of, claims = {}, Counter()
    for path in sorted(folder.glob("obs_*.pkl")):
        try:  # only records the second pass reads take part (Codex PR-1 round 3)
            payload = rec.load(path)
            if payload.get("schema") != rec.SCHEMA:
                continue
            mount_of(payload["mount"])
            facts = link(payload.get("result"), rows, payload["frozen"])
        except Exception:  # noqa: BLE001 -- counted in the second pass
            continue
        fit_of[path.name] = facts["fits"]
        claims.update(facts["fits"])
    tape_truth = None if tape is None else tape.get(run_dir.name)
    if tape is not None:
        breaks = odom_breaks(rows)
        if tape_truth is None:
            out["truth"] = {"why": "no_tape_line"}
        elif breaks:  # the motion across a break is not in the odom pose: the tape no longer stands in odom
            out["truth"] = {"why": "odom_break", "line": tape_truth.line, "breaks": len(breaks), "first": breaks[0]}
        else:
            # the tape was taken with the truck parked where the run starts, and the run's odometry starts there (at the
            # place found on the map since 2026-12-25): the truth stands in odom while the odometry is continuous
            start = next((tuple(r["start_rear"]) for r in rows if r.get("t") == "start_place"), START_REAR_ODOM)
            face = truth_face_odom(tape_truth, start, axle_to_fork_tip_m)
            out["truth"] = {"line": tape_truth.line, "label": tape_truth.label, "start_rear_odom": list(start),
                            "axle_to_fork_tip_m": axle_to_fork_tip_m, "face_odom": list(face),
                            "assumes": "odometry continuous from the run start (state rows show no reboot, gap or "
                                       "encoder cut; an invalid steering read or a device loss is not in them)"}
    stands = recorded_stands(rows) if out.get("truth", {}).get("face_odom") is not None else {}
    for path in sorted(folder.glob("obs_*.pkl")):
        try:
            payload = rec.load(path)
            if payload.get("schema") != rec.SCHEMA:
                raise ValueError(f"schema {payload.get('schema')!r}, this tree reads {rec.SCHEMA!r}")
            mount = mount_of(payload["mount"])
        except Exception as exc:  # noqa: BLE001 -- counted, the run goes on
            out["excluded"][f"load:{'schema' if 'schema' in str(exc) else type(exc).__name__}"] += 1
            continue
        fz, summary = payload["frozen"], payload.get("result")
        facts = link(summary, rows, fz)
        fits = fit_of.get(path.name, [])
        if facts["observe_id"] is None and len(fits) == 1 and claims[fits[0]] == 1:
            facts["observe_id"], facts["linked_by"] = fits[0], "fingerprint"
        entry = {"file": path.name, "seq": payload.get("seq"), "stage": fz.stage, "pallet_id": fz.pallet_id,
                 "stop_id": canon(fz.stop_id), "frames": len(fz.frames), "frames_wanted": fz.frames_wanted,
                 "observe_id": facts["observe_id"], "linked_by": facts["linked_by"]}
        if facts["observe_id"] is None:  # plan 5.1 step 3
            out["excluded"]["link:unmatched"] += 1
            out["observations"].append(entry)
            continue
        mkey = digest(canon(mount))
        reads = cache.setdefault(mkey, {n: CachedRead(ring_scene(mount), n) for n in names})
        base_res = compute(fz, reads["base"])
        why = baseline_check(base_res, summary)
        if why is None and base_res.status.startswith("error:"):
            why = "error_result"  # reproduced, but nothing reaches a gate
        entry["baseline"] = why or "reproduced"
        if why is not None:
            out["excluded"][f"baseline:{why.split(':')[0]}"] += 1
            out["observations"].append(entry)
            continue
        corrections = {"frozen": tuple(fz.correction), "commit": facts["commit_correction"]}
        for reg in facts["registered"]:
            corrections[f"register_{reg['register_serial']}"] = reg["correction"]
        entry["corrections"] = {k: (None if v is None else list(v)) for k, v in corrections.items()}
        entry["correction_how"] = {f"register_{r['register_serial']}": r["how"] for r in facts["registered"]}
        entry["correction_mismatch"] = check_corrections(base_res, facts)
        for k in entry["correction_mismatch"]:
            corrections[k] = None  # no diagnostic under a correction the recorded verdict refutes
        truth = None
        if (out.get("truth") or {}).get("face_odom") is not None:
            serials = [r["register_serial"] for r in facts["registered"]] if fz.stage == "C" else []
            stand = next((stands[k] for k in serials if k in stands), None)
            truth = truth_context(out["truth"]["face_odom"], fz.spec, axle_to_fork_tip_m, stand)
        entry["windows"] = replay_obs(fz, reads, names, short, corrections, truth)
        out["observations"].append(entry)
    out["excluded"] = dict(out["excluded"])
    out["reads"] = {n: {"computed": r.reads, "reused": r.hits} for n, r in
                    (cache[next(iter(cache))].items() if cache else [])}
    return out


# --- captures (dev data, plan 5.6) --------------------------------------------------------------------------------
def capture_observations(data: Path):
    """(scene key, Frozen list) per B-C pair of a capture folder: B at the B base, every B cluster's C branch with
    the taped ``T_B<-C``. The read takes the captures' scenes (``recognition_rejudge._scenes``)."""
    import yaml

    from forklift_core.live import recognition_worker as rw
    from forklift_core.perception.bundled_recognition import load_recognition_config
    from tools import bundled_pallet_model as model
    from tools import recognition_rejudge as rj
    from tools.bundled_spec import build

    spec = build(yaml.safe_load(model.DEFAULT_MEASUREMENTS.read_bytes().decode()))
    cfg_path = rj.REPO / "config/real/recognition_bundled.yaml"
    cfg = load_recognition_config(cfg_path, data=cfg_path.read_bytes())
    dec, params = cfg["decision"], cfg["params"]
    caps = rj._capture_dirs(data)  # noqa: SLF001
    off = 0.3

    def frozen(stage, scenes, rear, rng, handoff=None):
        return rw.Frozen(stage=stage, pallet_id="P", stop_id=("capture", stage), frames=tuple(scenes), t_first_ns=0,
                         t_last_ns=1, token=(1, 1), odom_rear=rear, rear_offset_m=off, correction=(0.0, 0.0, 0.0),
                         reloc_key=("r",), mount_record="m", spec=spec, spec_hash="s", config_hash="c",
                         range_map=rng, range_revision=1, decision=dict(dec), params=params, handoff=handoff,
                         deck_depth_m=spec.deck_depth_m, start_ref_odom=(0.0, 0.0, 0.0))

    for name, meta in caps.items():
        pair = meta["setup"].get("pair")
        if pair is None or pair.get("role") != "C" or pair.get("t_b_from_c") is None:
            continue
        b_name = f"{pair['b_label']}_{name.rsplit('_', 1)[-1]}"
        if b_name not in caps:
            continue
        b_meta = rj.without_truth(caps[b_name])
        c_meta = rj.without_truth(meta)
        try:
            b_sc = rj._scenes(data / b_name, b_meta, int(dec["n_b_frames"]))  # noqa: SLF001
            c_sc = rj._scenes(data / name, c_meta, int(dec["n_c_frames"]))  # noqa: SLF001
            rng = rj.lens_forward_range(b_meta["setup"], spec.deck_depth_m)
        except ValueError as exc:
            yield name, None, str(exc)
            continue
        rel = pair["t_b_from_c"]
        t = (float(rel["x_m"]), float(rel["y_m"]), math.radians(float(rel["yaw_deg"])))
        c_rear = (t[0] - off * math.cos(t[2]), t[1] - off * math.sin(t[2]), t[2])
        yield name, (frozen("B", b_sc, (-off, 0.0, 0.0), rng),
                     lambda cand: frozen("C", c_sc, c_rear, rng,
                                         rw.Handoff(b_face_base=tuple(cand.face_odom),
                                                    b_openings_through=bool(cand.openings_through), parent_serial=1,
                                                    b_face_odom=tuple(cand.face_odom)))), None


def replay_captures(data: Path, names: list, short: bool) -> dict:
    reads = {n: CachedRead(lambda s: (s, {}), n) for n in names}
    out = {"captures": str(data), "observations": [], "excluded": Counter()}
    for name, made, why in capture_observations(data):
        if made is None:
            out["excluded"][f"capture:{why.split(':')[0]}"] += 1
            continue
        b_fz, c_of = made
        corr = {"frozen": (0.0, 0.0, 0.0)}
        out["observations"].append({"capture": name, "stage": "B", "windows": replay_obs(b_fz, reads, names, short,
                                                                                          corr)})
        # C on the baseline's B clusters (the recorded-handoff arm); a variant whose B differs is already changed
        for i, cand in enumerate(compute(b_fz, reads["base"]).candidates):
            out["observations"].append({"capture": name, "stage": "C", "b_cluster": i,
                                        "windows": replay_obs(c_of(cand), reads, names, short, corr)})
    out["excluded"] = dict(out["excluded"])
    return out


# --- summary (plan 7.1, 7.2) --------------------------------------------------------------------------------------
def summarise(sources: list, names: list) -> dict:
    """Per variant: windows and scenes whose gate-read fields equal the baseline's, by window kind and length. A
    scene is a (source, pallet, stop) for a run, a capture pair for captures; it is unchanged when all its windows
    are."""
    out = {}
    for name in names:
        if name == "base":
            continue
        by = defaultdict(lambda: [0, 0])
        scenes: dict = {}
        changed = []
        for src in sources:
            for ob in src["observations"]:
                scene = (src.get("run") or src.get("captures"), ob.get("pallet_id") or ob.get("capture"),
                         json.dumps(ob.get("stop_id")))
                for w in ob.get("windows", []):
                    v = w["variants"][name]
                    key = "full" if w["window"]["kind"] == "full" else f"short_{w['window']['length']}"
                    by[key][0] += 1
                    by[key][1] += int(v["unchanged"])
                    scenes[scene] = scenes.get(scene, True) and v["unchanged"]
                    if not v["unchanged"]:
                        changed.append({"source": scene[0], "obs": ob.get("file") or ob.get("capture"),
                                        "stage": w["stage"], "window": w["window"],
                                        "status": [w["variants"]["base"]["status"], v["status"]],
                                        "face_delta": v.get("face_delta")})
        n = len(scenes)
        k = sum(1 for s in scenes.values() if s)
        out[name] = {"windows": {key: {"total": t, "unchanged": u} for key, (t, u) in sorted(by.items())},
                     "scenes": {"total": n, "unchanged": k, "cp95_upper_changed": cp_upper(n - k, n)},
                     "changed": changed,
                     "verdict": ("unchanged" if n and k == n else "changed" if n else "no_data")}
    return out


def cp_upper(x: int, n: int, conf: float = 0.95):
    """The one-sided Clopper-Pearson upper bound of a rate seen ``x`` of ``n`` times."""
    from forklift_core.perception.recognition_stats import cp_upper as upper  # no scipy (project dependency)

    return upper(x, n, conf)


def tree_rev() -> str | None:
    try:
        return subprocess.run(["git", "rev-parse", "HEAD"], cwd=Path(__file__).resolve().parents[1],
                              capture_output=True, text=True, check=True).stdout.strip()
    except Exception:  # noqa: BLE001
        return None


def _strip(obj):
    if isinstance(obj, dict):
        return {k: _strip(v) for k, v in obj.items() if not k.startswith("_")}
    if isinstance(obj, list):
        return [_strip(v) for v in obj]
    return obj


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="*", type=Path, help="operating run folders (run.jsonl + recognition/)")
    ap.add_argument("--captures", type=Path, action="append", default=[], help="capture folders (dev data)")
    ap.add_argument("--variants", default="stride2,stride4", help="comma list (base is always run)")
    ap.add_argument("--short", action="store_true", help="also every shorter run of frames inside each window")
    ap.add_argument("--truth-tape", type=Path, help="the field's truth lines (~/hwday/truth_tape.txt, #849)")
    ap.add_argument("--vehicle", type=Path, default=Path(__file__).resolve().parents[1] / "config/real/vehicle.yaml",
                    help="vehicle.yaml whose chassis model gives the rear axle to fork tip distance")
    ap.add_argument("--json", type=Path, required=True)
    a = ap.parse_args(argv)
    names = ["base"] + [v for v in a.variants.split(",") if v and v != "base"]
    for n in names:
        variant(n)
    tape, tape_info = None, None
    if a.truth_tape is not None:
        try:
            tape, warns = parse_truth_tape(a.truth_tape.read_text(encoding="utf-8-sig"))
        except (OSError, UnicodeDecodeError) as exc:  # a tape it cannot read: the replay goes on without truth
            tape, warns = None, [f"not read: {type(exc).__name__}: {exc}"]
        tape_info = {"path": str(a.truth_tape), "runs": sorted(tape or {}), "warnings": warns}
        for w in warns:
            print(f"truth tape: {w}", file=sys.stderr)
    axle = default_axle_to_fork_tip_m(a.vehicle) if tape else None
    sources = [replay_run(r, names, a.short, tape, axle) for r in a.runs]
    sources += [replay_captures(c, names, a.short) for c in a.captures]
    report = {"schema": SCHEMA, "tree": tree_rev(), "variants": names, "short": a.short,
              "claim": "gate inputs identical under the same request and apply events; operating timing unchecked",
              "summary": summarise(sources, names), "sources": sources}
    if tape_info is not None:
        report["truth_tape"] = tape_info
        report["truth"] = truth_summary(sources, names)
    a.json.write_text(json.dumps(_strip(report), indent=1))
    for name, s in report["summary"].items():
        print(f"{name}: {s['verdict']} scenes {s['scenes']['unchanged']}/{s['scenes']['total']} "
              f"windows {json.dumps(s['windows'])}")
    for name, t in (report.get("truth") or {}).items():
        print(f"truth {name}: rows {t['rows']} max along/lateral/yaw {t['max']} arm {t['arm']}")
    for src in sources:
        if src["excluded"]:
            print(f"excluded {src.get('run') or src.get('captures')}: {src['excluded']}")
    return 0


if __name__ == "__main__":
    _repo = Path(__file__).resolve().parents[1]
    for _p in (_repo / "src", _repo):  # run as a script: ``tools`` is the repository's folder, not a package
        if str(_p) not in sys.path:
            sys.path.insert(0, str(_p))
    sys.exit(main())
