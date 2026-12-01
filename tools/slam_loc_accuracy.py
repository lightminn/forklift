#!/usr/bin/env python3
"""SLAM localization accuracy by condition (docs/plans/2026-11-30-slam-localization-accuracy.md 3-5), from live
epochs' run folders (``tools/slam_live_compare.load``: the spooled ``slam.records`` / ``slam.control``, the live log's
mission ends, ``result.json``'s failure).

Per session (``session``):
- the applied pose (``slam.control`` rows [t, est rear x, y, yaw, truth rear x, y, yaw], what control used each tick)
  against the same tick's truth, unaligned -- the map is the world by construction: mean, RMSE (the ATE), median, p90,
  max of position; median, p90, max of heading; beside it the RMSE after a least-squares SE(2) alignment (no scale);
- the response pose (each processed keyframe's map <- odom composed with its odometry, base_link, at the scan's stamp)
  and the odometry alone (``odom_base``, which starts at the world start) against ``truth_base``;
- the RPE on 1 m and 5 m segments of the truth's path length (end = the first tick reaching the length, no
  interpolation, the last short segment dropped): the relative motion in the start's frame, estimate against truth,
  position (m and % of the segment) and heading; the correction jumps beside it;
- the same applied statistics per motion class (the truth over a centred 0.5 s window: stationary, forward straight,
  forward curve by curvature, reverse, other), loaded (phases lift / extract / transport / lower) or empty, per
  mission (``started_s``-``ended_s``), and the prefix p90 up to the end of each leading done mission (reading 4.2);
- drift: medians in 60 s sim bins and 5 m path bins, and the least-squares slope (m/min) of the applied and the
  odometry-only position error; the applied error in 0.5 m cells (``cells``, pooled by ``summary`` for the map plot);
- docking moments: the applied error at each mission's transition into ``lift`` (insertion done) and into ``lower``
  (at the drop), from ``result.json``'s ``transitions``, the delivery error beside it (not joined causally).

Readings (``summary``): 4.1 within the V5 operating bounds; 4.2 the change arm O against the base N on the common
leading missions of each (scene, seed) pair. ``exposure``: the change arm's box hits per scan (plan 5.1).

    python tools/slam_loc_accuracy.py session RUN_DIR [--json OUT]
    python tools/slam_loc_accuracy.py summary SPEC.json [--json OUT] [--markdown OUT]
      SPEC: {"sessions": [{"arm": "N"|"O", "scene": .., "seed": .., "run": <epoch run folder>,
                           "boxes": <O only: its boxes file>, "invalid": <true for a pre-localization
                           infrastructure failure>, "status": <the bundle's>}, ...]}
    python tools/slam_loc_accuracy.py exposure RUN_DIR BOXES.json [--until-s T] [--json OUT]
    python tools/slam_loc_accuracy.py reloc JUDGED.json [--sessions S_ROOT] [--json OUT]   # the start arm, plan 4.3
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from tools import slam_live_compare as cmp  # noqa: E402

POSITION_MAX_M, YAW_MAX_RAD = cmp.POSITION_MAX_M, cmp.YAW_MAX_RAD  # V5 (PR #62)
BAD_ENDS = cmp.BAD_ENDS  # slam_not_localized covers a bridge that refuses to start localizing
LOADED_PHASES = ("lift", "extract", "transport", "lower")  # run_transport's loaded phases
MOTION_WINDOW_S = 0.5
STATIONARY_V, STATIONARY_W, MOVING_V, CURVE_K = 0.02, 0.02, 0.02, 0.3
MOTIONS = ("stationary", "forward_straight", "forward_curve", "reverse", "other")
RPE_SEGMENTS_M = (1.0, 5.0)
TIME_BIN_S, PATH_BIN_M, CELL_M = 60.0, 5.0, 0.5
CHANGE_DELTA_FLOOR_M = 0.01  # reading 4.2
CHANGE_MIN_PAIRS = 6
# tools/isaac_bundle.py's own "not started" set (its summary's not_started count) and "missing" (no result line):
# not run yet -- planned, resubmitted, and the reading waits for them (Codex rounds 4-5). Read only for a session
# that left no record of its own (``ran``): a status never hides a session that did run (Codex round 6)
NOT_RUN = ("not_started", "start_failed", "aborted", "time_left", "time_left_retry", "gpu_full", "missing")
PREFIX_GAP_S = 1.0  # the last applied tick at most this far before a prefix's mission end
EXPOSURE_MIN = 0.30  # plan 5.1: moving scans with >= EXPOSURE_BEAMS box beams
EXPOSURE_BEAMS, EXPOSURE_MARGIN_M = 10, 0.05
BOOTSTRAP_SCANS = 7
MOVING_STEP_M, MOVING_TURN_RAD = 0.002, 0.002  # per 10 Hz scan: 0.02 m/s, 0.02 rad/s
ANG0, DANG, RMIN, RMAX = -math.pi, 2 * math.pi / 1600, 0.2, 12.0  # config/isaac_slam_lidar.yaml


def _wrap(a):
    return np.angle(np.exp(1j * np.asarray(a, float)))


def _pos_stats(position, yaw=None) -> dict:
    p = np.asarray(position, float)
    if not len(p):
        return {"n": 0}
    out = {"n": int(len(p)), "position_mean_m": float(p.mean()), "position_rmse_m": float(np.sqrt((p ** 2).mean())),
           "position_median_m": float(np.median(p)), "position_p90_m": float(np.percentile(p, 90)),
           "position_max_m": float(p.max())}
    if yaw is not None:
        y = np.asarray(yaw, float)
        out.update(yaw_median_rad=float(np.median(y)), yaw_p90_rad=float(np.percentile(y, 90)),
                   yaw_max_rad=float(y.max()))
    return out


def aligned_rmse(est_xy, truth_xy) -> float:
    """RMSE after the least-squares rotation + translation (Umeyama, no scale) of the estimate onto the truth."""
    e, t = np.asarray(est_xy, float), np.asarray(truth_xy, float)
    me, mt = e.mean(axis=0), t.mean(axis=0)
    u, _, vt = np.linalg.svd((e - me).T @ (t - mt))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, d]) @ u.T
    moved = (e - me) @ r.T + mt
    return float(np.sqrt((np.sum((moved - t) ** 2, axis=1)).mean()))


def _relative(a, b):
    """Pose b in pose a's frame, for arrays of (x, y, yaw)."""
    dx, dy = b[..., 0] - a[..., 0], b[..., 1] - a[..., 1]
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([c * dx + s * dy, -s * dx + c * dy, _wrap(b[..., 2] - a[..., 2])], axis=-1)


def path_length(truth_xy) -> np.ndarray:
    xy = np.asarray(truth_xy, float)
    step = np.hypot(*np.diff(xy, axis=0).T) if len(xy) > 1 else np.zeros(0)
    return np.concatenate([[0.0], np.cumsum(step)])


def rpe(rows, segment_m: float) -> dict:
    rows = np.asarray(rows, float).reshape(-1, 7)
    s = path_length(rows[:, 4:6])
    pos, yaw, i = [], [], 0
    while len(s):
        j = int(np.searchsorted(s, s[i] + segment_m - 1e-9))
        if j >= len(s):
            break
        d = _relative(rows[i, 4:7], rows[j, 4:7])
        e = _relative(rows[i, 1:4], rows[j, 1:4])
        pos.append(math.hypot(e[0] - d[0], e[1] - d[1]))
        yaw.append(abs(float(_wrap(e[2] - d[2]))))
        i = j
    out = {"segment_m": segment_m, **_pos_stats(pos, yaw)}
    if pos:
        out["position_median_pct"] = 100.0 * out["position_median_m"] / segment_m
        out["position_p90_pct"] = 100.0 * out["position_p90_m"] / segment_m
    return out


def motion_classes(truth) -> list:
    """Per sample of the truth [t, x, y, yaw]: the class from the forward speed, the turn rate and the curvature over a
    centred ``MOTION_WINDOW_S`` window (its two ends' poses)."""
    tr = np.asarray(truth, float).reshape(-1, 4)
    t = tr[:, 0]
    half = MOTION_WINDOW_S / 2
    lo = np.searchsorted(t, t - half, side="left")
    hi = np.minimum(np.searchsorted(t, t + half, side="right") - 1, len(t) - 1)
    out = []
    for k in range(len(t)):
        a, b = lo[k], hi[k]
        dt = t[b] - t[a]
        if dt <= 0:
            out.append("other")
            continue
        mid = tr[k, 3]
        v = ((tr[b, 1] - tr[a, 1]) * math.cos(mid) + (tr[b, 2] - tr[a, 2]) * math.sin(mid)) / dt
        w = float(_wrap(tr[b, 3] - tr[a, 3])) / dt
        if abs(v) < STATIONARY_V and abs(w) < STATIONARY_W:
            out.append("stationary")
        elif v <= -MOVING_V:
            out.append("reverse")
        elif v >= MOVING_V:
            out.append("forward_curve" if abs(w) >= CURVE_K * v else "forward_straight")
        else:
            out.append("other")
    return out


def time_bins(t, err, width: float) -> list:
    t, err = np.asarray(t, float), np.asarray(err, float)
    if not len(t):
        return []
    k = np.floor((t - t[0]) / width).astype(int)
    return [{"start_s": float(b * width), "n": int((k == b).sum()), "median_m": float(np.median(err[k == b]))}
            for b in range(int(k.max()) + 1) if (k == b).any()]


def distance_bins(s, err, width: float) -> list:
    s, err = np.asarray(s, float), np.asarray(err, float)
    if not len(s):
        return []
    k = np.floor(s / width).astype(int)
    return [{"start_m": float(b * width), "n": int((k == b).sum()), "median_m": float(np.median(err[k == b]))}
            for b in range(int(k.max()) + 1) if (k == b).any()]


def slope_per_min(t, err) -> float | None:
    t, err = np.asarray(t, float), np.asarray(err, float)
    if len(t) < 2 or np.ptp(t) <= 0:
        return None
    return float(np.polyfit(t, err, 1)[0] * 60.0)


def loaded_mask(t, records) -> np.ndarray:
    """Whether each tick falls in a loaded phase: the phase of the last keyframe record at or before it (empty before
    the first)."""
    rec = sorted((float(r["stamp_s"]), r.get("phase")) for r in records if r.get("stamp_s") is not None)
    stamps = np.array([s for s, _ in rec], float)
    phases = [p for _, p in rec]
    idx = np.searchsorted(stamps, np.asarray(t, float), side="right") - 1
    return np.array([i >= 0 and phases[i] in LOADED_PHASES for i in idx], bool)


def _at(t, values, when):
    """The value at the last tick at or before ``when`` (None before the first)."""
    i = int(np.searchsorted(t, when, side="right")) - 1
    return None if i < 0 else float(values[i])


def _cells(x, y, err) -> dict:
    keys = np.stack([np.floor(np.asarray(x) / CELL_M), np.floor(np.asarray(y) / CELL_M)], axis=1).astype(int)
    out = {}
    for (cx, cy), e in zip(map(tuple, keys), err):
        out.setdefault(f"{cx},{cy}", []).append(float(e))
    return out


def session_metrics(run, transitions=()) -> dict:
    """``transitions``: the run's ``result.json`` phase transitions [{"from", "to", "time_s"}] (the docking moments)."""
    rows = np.asarray(run.control, float).reshape(-1, 7)
    if not len(rows):
        return {"failure": run.failure, "ticks": 0, "applied": {"n": 0}, "missions": [], "docking": [], "prefix": [],
                "within": False, "empty_record": True}
    rows = rows[np.argsort(rows[:, 0], kind="stable")]
    t = rows[:, 0]
    pos = np.hypot(rows[:, 1] - rows[:, 4], rows[:, 2] - rows[:, 5])
    yaw = np.abs(_wrap(rows[:, 3] - rows[:, 6]))
    applied = _pos_stats(pos, yaw)
    out = {"failure": run.failure, "ticks": int(len(t)), "applied": applied}
    if len(t) > 1:
        dt = np.diff(t)
        out["tick_s"] = {"median": float(np.median(dt)), "p99": float(np.percentile(dt, 99)), "max": float(dt.max())}
    out["ate_rmse_m"] = applied.get("position_rmse_m")
    out["ate_aligned_rmse_m"] = aligned_rmse(rows[:, 1:3], rows[:, 4:6]) if len(rows) >= 3 else None
    s = path_length(rows[:, 4:6])
    out["path_m"] = float(s[-1]) if len(s) else 0.0
    out["rpe"] = {f"{seg:g}m": rpe(rows, seg) for seg in RPE_SEGMENTS_M}
    labels = np.array(motion_classes(rows[:, [0, 4, 5, 6]])) if len(rows) else np.array([])
    out["motion"] = {c: _pos_stats(pos[labels == c], yaw[labels == c]) for c in MOTIONS}
    processed = [r for r in run.records if r.get("status") == "processed" and r.get("stamp_s") is not None]
    out["correction_jumps"] = cmp.correction_jumps(processed)
    loaded = loaded_mask(t, run.records) if run.records else np.zeros(len(t), bool)
    out["loaded"] = _pos_stats(pos[loaded], yaw[loaded])
    out["empty"] = _pos_stats(pos[~loaded], yaw[~loaded])
    out["drift"] = {"time_bins": time_bins(t, pos, TIME_BIN_S), "path_bins": distance_bins(s, pos, PATH_BIN_M),
                    "applied_slope_m_per_min": slope_per_min(t, pos)}
    out["cells"] = _cells(rows[:, 4], rows[:, 5], pos)
    rp, ry, op, oy, rt = [], [], [], [], []
    for r in processed:
        if r.get("truth_base") is None or r.get("odom_base") is None:
            continue
        truth = r["truth_base"]
        if r.get("map_from_odom") is not None:
            est = cmp._compose(r["map_from_odom"], r["odom_base"])
            rp.append(math.hypot(est[0] - truth[0], est[1] - truth[1]))
            ry.append(cmp._yaw_err(est[2], truth[2]))
        o = r["odom_base"]
        op.append(math.hypot(o[0] - truth[0], o[1] - truth[1]))
        oy.append(cmp._yaw_err(o[2], truth[2]))
        rt.append(float(r["stamp_s"]))
    out["response"] = _pos_stats(rp, ry)
    out["odometry"] = _pos_stats(op, oy)
    out["drift"]["odometry_slope_m_per_min"] = slope_per_min(rt, op)
    missions, stops, prefix, previous, leading = [], [], [], -math.inf, True
    for m in sorted(run.missions, key=lambda m: m["ended_s"]):
        end = float(m["ended_s"])
        start = float(m["started_s"]) if m.get("started_s") is not None else previous
        inside = (t > start) & (t <= end)
        missions.append({"mission_id": m.get("mission_id"), "outcome": m.get("outcome"),
                         **_pos_stats(pos[inside], yaw[inside])})
        # the docking moments: the runner's own transition into lift / lower inside the mission (a stationary phase
        # may have no processed keyframe at all -- the live gate wants motion first)
        moves = [tr for tr in transitions if tr.get("time_s") is not None and start < float(tr["time_s"]) <= end]
        lift = [float(tr["time_s"]) for tr in moves if tr.get("to") == "lift"]
        lower = [float(tr["time_s"]) for tr in moves if tr.get("to") == "lower"]
        stops.append({"mission_id": m.get("mission_id"), "outcome": m.get("outcome"),
                      "insert_position_m": _at(t, pos, lift[0]) if lift else None,
                      "insert_yaw_rad": _at(t, yaw, lift[0]) if lift else None,
                      "unload_position_m": _at(t, pos, lower[0]) if lower else None,
                      "unload_yaw_rad": _at(t, yaw, lower[0]) if lower else None,
                      "delivery_error_m": m.get("delivery_error_m")})
        leading = leading and m.get("outcome") == "done"
        if leading:
            # a prefix counts only when the record runs up to its end (a tick within PREFIX_GAP_S of it)
            upto = t <= end
            covered = upto.any() and end - float(t[upto][-1]) <= PREFIX_GAP_S
            prefix.append({"end_s": end, "position_p90_m": float(np.percentile(pos[upto], 90)) if covered else None})
        previous = end
    out["missions"], out["docking"], out["prefix"] = missions, stops, prefix
    # the observation capture overwrites a tick's estimate with the capture's own pose (run_transport, Codex round 2):
    # the same statistics without the observe phase's ticks, beside the whole (plan 4.1)
    observe = phase_mask(t, transitions, "observe")
    out["applied_no_observe"] = _pos_stats(pos[~observe], yaw[~observe])
    out["observe_ticks"] = int(observe.sum())
    out["within"] = within_operating(out)
    out["within_no_observe"] = within_operating({**out, "applied": out["applied_no_observe"]})
    return out


def phase_mask(t, transitions, phase: str) -> np.ndarray:
    """Ticks inside ``phase``: from a transition into it to the next transition."""
    moves = sorted((float(tr["time_s"]), tr.get("to")) for tr in transitions if tr.get("time_s") is not None)
    out = np.zeros(len(t), bool)
    for i, (start, to) in enumerate(moves):
        if to == phase:
            end = moves[i + 1][0] if i + 1 < len(moves) else math.inf
            out |= (t >= start) & (t < end)
    return out


def localization_ended(m: dict) -> bool:
    return bool(m.get("failure")) and any(str(m["failure"]).startswith(b) for b in BAD_ENDS)


def within_operating(m: dict) -> bool:
    """Reading 4.1: the applied pose within V5 and no SLAM end; an empty or missing record is never within."""
    if m.get("load_error") or localization_ended(m):
        return False
    a = m.get("applied") or {}
    return bool(a.get("n")) and a["position_max_m"] <= POSITION_MAX_M and a["yaw_max_rad"] <= YAW_MAX_RAD


def common_k(n: dict, o: dict) -> int:
    return min(len(n.get("prefix") or []), len(o.get("prefix") or []))


def _finite(v) -> bool:
    return v is not None and isinstance(v, (int, float)) and math.isfinite(v)


def pair_delta(n: dict, o: dict, exposure) -> dict:
    """One (scene, seed) pair of reading 4.2: comparable or why not, and the delta on the common leading missions.
    ``exposure``: O's exposure over that same span (the fraction of its moving scans up to the k-th mission end)."""
    why = None
    k = common_k(n, o)
    if n.get("load_error") or o.get("load_error") or n.get("empty_record") or o.get("empty_record"):
        why = "record_missing"
    elif localization_ended(o):
        why = "o_localization_ended"
    elif k == 0:
        why = "no_common_mission"
    elif not _finite(exposure) or exposure < EXPOSURE_MIN:
        why = "o_exposure_low" if _finite(exposure) else "o_exposure_unknown"
    elif not (_finite(n["prefix"][k - 1]["position_p90_m"]) and _finite(o["prefix"][k - 1]["position_p90_m"])):
        why = "span_not_recorded"
    if why is not None:
        return {"comparable": False, "why": why, "k": k}
    pn, po = n["prefix"][k - 1]["position_p90_m"], o["prefix"][k - 1]["position_p90_m"]
    return {"comparable": True, "k": k, "p90_n_m": pn, "p90_o_m": po, "delta_m": po - pn, "exposure": exposure}


def change_reading(pairs: list, n_by_scene: dict, o_sessions=None, pending: int = 0) -> dict:
    """Reading 4.2 over the pairs [{"scene", "seed", "n", "o", "exposure"}]; ``n_by_scene``: the N sessions' metrics
    of each scene (the threshold floor: their whole-session p90 range); ``o_sessions``: every O session's metrics,
    paired or not (the 'all within' condition is over all valid O, Codex round 3); ``pending``: runs not yet run
    (``time_left``) -- no reading until they are."""
    delta = {}
    for scene, ms in n_by_scene.items():
        p90 = [m["applied"]["position_p90_m"] for m in ms if (m.get("applied") or {}).get("n")]
        delta[scene] = max(CHANGE_DELTA_FLOOR_M, (max(p90) - min(p90)) if p90 else 0.0)
    rows = []
    for p in pairs:
        if p.get("invalid_pair"):
            rows.append({"scene": p["scene"], "seed": p["seed"], "comparable": False, "why": "invalid_session", "k": 0})
            continue
        d = pair_delta(p["n"], p["o"], p.get("exposure"))
        if d["comparable"]:
            d["threshold_m"] = delta[p["scene"]]
            d["over"] = d["delta_m"] > d["threshold_m"] + 1e-12
        rows.append({"scene": p["scene"], "seed": p["seed"], **d})
    comparable = [r for r in rows if r["comparable"]]
    c, over = len(comparable), sum(r["over"] for r in comparable)
    # every valid O session (invalid = an infrastructure failure before localization started, plan 4.4): a record
    # that did not load counts as outside (its end may be a SLAM end), never as within
    every_o = o_sessions if o_sessions is not None else [p["o"] for p in pairs]
    o_within = all(m.get("within") for m in every_o if not m.get("invalid"))
    if pending:
        reading = "pending_runs"
    elif c < CHANGE_MIN_PAIRS:
        reading = "undecidable"
    elif over >= math.ceil(0.75 * c):
        reading = "seen"
    elif over <= math.floor(0.25 * c) and o_within:
        reading = "not_seen"
    else:
        reading = "split"
    return {"pairs": rows, "comparable": c, "over": int(over), "o_all_within": o_within, "thresholds_m": delta,
            "pending": int(pending), "reading": reading}


def _result(run: Path) -> dict | None:
    """The run's result.json as a dict, or None when it is missing or not a JSON object (its end is unknown)."""
    path = Path(run) / "result.json"
    try:
        result = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    # the runner writes a boolean "success" into every final result; without it the end is unknown (Codex round 4)
    return result if isinstance(result, dict) and isinstance(result.get("success"), bool) else None


def load_session(run: Path, loader=cmp.load) -> dict:
    """The session's metrics, or its end and the loading error when the record does not load (never a pass); a run
    whose end record is missing or malformed is missing too (Codex round 3)."""
    result = _result(run)
    if result is None:
        return {"failure": None, "load_error": "result.json missing, not an object or without its success: the session's end is unknown",
                "within": False}
    try:
        return session_metrics(loader(run), transitions=result.get("transitions") or ())
    except Exception as exc:  # noqa: BLE001 -- recorded, not swallowed: the reading counts it as missing
        return {"failure": result.get("failure_reason"), "load_error": f"{type(exc).__name__}: {exc}", "within": False}


def _load_log(run: Path):
    from forklift_core.live.spool import load_slam_log  # noqa: PLC0415

    return load_slam_log(run)


def _live_started(run: Path) -> bool:
    """The live runtime's start (after the SLAM warm-up, before the first control tick): ``{"event": "start"}`` in the
    run's live log, or the launcher's port file (``<out>/live_port.json``, deploy/console/isaac_live.sbatch) that is
    ``running`` or keeps the start's ``started`` after the end (ended, stop_failed: sim/isaac/live_runtime.py) -- read
    as this run's only when ``<out>`` holds this one epoch folder: the port file names no epoch number (its
    ``session_epoch`` is the console's random id, Codex round 10), and every session of this test has one epoch."""
    for log in sorted(run.glob("live_log.jsonl*")):
        try:
            with log.open(errors="replace") as f:
                for line in f:
                    if '"event": "start"' in line or '"event":"start"' in line:
                        return True
        except OSError:
            continue
    out = run.parent.parent
    only_epoch = run.parent.name.startswith("epoch_") and [p.name for p in out.glob("epoch_*")] == [run.parent.name]
    if not only_epoch:
        return False
    try:
        info = json.loads((out / "live_port.json").read_text())
    except (OSError, ValueError):
        return False
    return isinstance(info, dict) and (info.get("state") == "running" or info.get("started") is not None)


def ran(run: Path) -> bool:
    """Whether the session left a record of its own: its end record, any spooled SLAM reply (written as it goes) or
    the live runtime's start record (Codex round 8)."""
    run = Path(run)
    return ((run / "result.json").exists() or any((run / "spool" / "slam.records").glob("*.jsonl"))
            or _live_started(run))


def classify(s: dict) -> str:
    """Plan 4.4, conservative (Codex round 7): ``invalid`` only for a result still at the runner's ``phase``
    "startup" (its own mark of an environment failure: Isaac never built the scene) that is not a SLAM end; ``ran``
    for any other session with a record of its own (judged, whatever the bundle's status); ``not_run`` for a
    recordless session the bundle counts as not started (resubmitted); any other recordless session is judged too --
    as missing, outside the operating bounds -- since nothing shows it ended before localizing."""
    run = Path(s["run"])
    result = _result(run)
    if result is not None and result.get("phase") == "startup" and not localization_ended(
            {"failure": result.get("failure_reason")}):
        return "invalid"
    if ran(run):
        return "ran"
    return "not_run" if s.get("status") in NOT_RUN or s.get("status") is None else "ran"


def summary(spec: dict, loader=cmp.load, log_loader=_load_log) -> dict:
    """SPEC sessions: arm, scene, seed, run (the epoch's run folder), ``status`` (the bundle's result for the run, if
    any); an O session's ``boxes`` (its boxes file), whose exposure is counted over the pair's common span."""
    sessions = []
    for s in spec["sessions"]:
        kind = classify(s)
        if kind != "ran":
            m = {"invalid": kind == "invalid", "not_run": kind == "not_run", "status": s.get("status"), "within": False}
        else:
            m = load_session(Path(s["run"]), loader)
        sessions.append({**{k: s[k] for k in ("arm", "scene", "seed")}, "run": str(s["run"]),
                         "status": s.get("status"), "boxes": s.get("boxes"), "metrics": m})
    arms = {}
    for s in sessions:
        a = arms.setdefault(s["arm"], {"planned": 0, "valid": 0, "within": 0, "missing": 0})
        a["planned"] += 1
        if s["metrics"].get("invalid") or s["metrics"].get("not_run"):
            continue  # time_left: not run yet -- planned, resubmitted, never valid-and-missing
        a["valid"] += 1
        a["within"] += bool(s["metrics"]["within"])
        a["missing"] += bool(s["metrics"].get("load_error") or s["metrics"].get("empty_record"))
    index = {(s["arm"], s["scene"], s["seed"]): s for s in sessions}
    pairs = []
    for (arm, sc, sd), s in sorted(index.items(), key=lambda kv: (str(kv[0][1]), str(kv[0][2]))):
        if arm != "O" or ("N", sc, sd) not in index:
            continue
        n, o = index[("N", sc, sd)]["metrics"], s["metrics"]
        if n.get("invalid") or o.get("invalid"):
            pairs.append({"scene": sc, "seed": sd, "n": n, "o": o, "o_invalid": bool(o.get("invalid")),
                          "exposure": None, "invalid_pair": True})
            continue
        exp = None
        k = common_k(n, o)
        if s.get("boxes") and k and not o.get("load_error"):
            try:
                boxes = json.loads(Path(s["boxes"]).read_text())["boxes"]
                exp = exposure(log_loader(Path(s["run"])), boxes, until_s=o["prefix"][k - 1]["end_s"])
            except Exception as exc:  # noqa: BLE001 -- an unreadable scan log is an unknown exposure
                exp = {"error": f"{type(exc).__name__}: {exc}"}
        s["exposure_common"] = exp
        pairs.append({"scene": sc, "seed": sd, "n": n, "o": o,
                      "exposure": None if exp is None else exp.get("moving_fraction")})
    out = {"sessions": sessions, "arms": arms}
    pending = sum(bool(s["metrics"].get("not_run")) for s in sessions)
    o_sessions = [s["metrics"] for s in sessions if s["arm"] == "O"]
    if pairs or o_sessions:
        n_by_scene = {}
        for s in sessions:
            m = s["metrics"]
            if s["arm"] == "N" and not (m.get("invalid") or m.get("load_error") or m.get("empty_record")):
                n_by_scene.setdefault(s["scene"], []).append(m)
        for p in pairs:
            n_by_scene.setdefault(p["scene"], [])
        out["change"] = change_reading(pairs, n_by_scene, o_sessions=o_sessions, pending=pending)
    return out


def exposure(log: dict, boxes: list, until_s: float | None = None) -> dict:
    """Plan 5.1: per scan, the beams whose clean range endpoint (from the scan's true laser pose) falls within
    ``EXPOSURE_MARGIN_M`` of a box; the fraction of moving scans (the laser moved more than ``MOVING_STEP_M`` or turned
    more than ``MOVING_TURN_RAD`` since the previous scan: 0.02 m/s or rad/s at 10 Hz, the motion classes' floor) with at
    least ``EXPOSURE_BEAMS`` such beams, the bootstrap scans (the first ``BOOTSTRAP_SCANS``) counted apart. ``until_s``:
    only the scans stamped up to it (reading 4.2's common span)."""
    ranges = np.asarray(log["scan_ranges_m"], float)
    poses = np.asarray(log["laser_pose_world"], float).reshape(-1, 3)
    if until_s is not None:
        keep = np.asarray(log["scan_stamps_s"], float) <= until_s
        ranges, poses = ranges[keep], poses[keep]
    hits = []
    for r, (lx, ly, lyaw) in zip(ranges, poses):
        ok = np.isfinite(r) & (r >= RMIN) & (r < RMAX)
        a = lyaw + ANG0 + DANG * np.arange(len(r))
        x, y = lx + r * np.cos(a), ly + r * np.sin(a)
        on = np.zeros(len(r), bool)
        for b in boxes:
            hx, hy = b["length_m"] / 2 + EXPOSURE_MARGIN_M, b["width_m"] / 2 + EXPOSURE_MARGIN_M
            on |= ok & (np.abs(x - b["x_m"]) <= hx) & (np.abs(y - b["y_m"]) <= hy)
        hits.append(int(on.sum()))
    hits = np.asarray(hits)
    step = np.r_[np.inf, np.hypot(*np.diff(poses[:, :2], axis=0).T)] if len(poses) else np.zeros(0)
    turn = np.r_[np.inf, np.abs(_wrap(np.diff(poses[:, 2])))] if len(poses) else np.zeros(0)
    moving = (step > MOVING_STEP_M) | (turn > MOVING_TURN_RAD)
    moving[:BOOTSTRAP_SCANS] = False
    boot = hits[:BOOTSTRAP_SCANS]
    seen = hits[moving] >= EXPOSURE_BEAMS
    return {"scans": int(len(hits)), "moving_scans": int(moving.sum()),
            "until_s": until_s, "moving_fraction": float(seen.mean()) if seen.size else 0.0,
            "moving_hits_median": float(np.median(hits[moving])) if moving.any() else 0.0,
            "bootstrap_hits": boot.tolist(), "passes": bool(seen.size and seen.mean() >= EXPOSURE_MIN)}


def _binom_cdf(k: int, n: int, p: float) -> float:
    return sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(k + 1))


def _bisect(f, lo=0.0, hi=1.0) -> float:
    for _ in range(80):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if f(mid) else (lo, mid)
    return (lo + hi) / 2


def cp_interval(k: int, n: int, confidence: float = 0.95) -> tuple:
    """Two-sided Clopper-Pearson interval for k of n (plan 4.3); (None, None) for n = 0."""
    if n == 0:
        return None, None
    a = (1 - confidence) / 2
    lower = 0.0 if k == 0 else _bisect(lambda p: 1 - _binom_cdf(k - 1, n, p) < a)
    upper = 1.0 if k == n else _bisect(lambda p: _binom_cdf(k, n, p) > a)
    return lower, upper


def cp_upper_one_sided(k: int, n: int, confidence: float = 0.95):
    """One-sided Clopper-Pearson upper bound (0 of 12: 1 - 0.05^(1/12) = 22.1 %)."""
    if n == 0:
        return None
    return 1.0 if k == n else _bisect(lambda p: _binom_cdf(k, n, p) > 1 - confidence)


def _estimate_error(session: Path):
    """The matcher's chosen estimate against the truth at the running tick (or at the bridge's start check when the
    session never ran): plan 3.2, the matcher's own error beside the scored SLAM pose."""
    result = _result(session / "epoch_1" / "run") or {}
    rec = result.get("start_reloc") or {}
    est = rec.get("estimate")
    truth = (rec.get("verdict") or {}).get("truth_base") or (rec.get("bootstrap_check") or {}).get("truth_base")
    if est is None or truth is None:
        return None
    return {"position_m": math.hypot(est[0] - truth[0], est[1] - truth[1]), "yaw_rad": cmp._yaw_err(est[2], truth[2])}


DOCKING_TIER_M, DOCKING_TIER_RAD = 0.05, 0.05  # plan 3.2: the docking grade, recorded only


def reloc_summary(judged: dict, sessions: Path | None = None) -> dict:
    """Plan 3.2 / 4.3 from tools/reloc_judge.py's output rows (its own summary gives a one-sided success bound and a
    wrong-or-imprecise bound): planned, valid, started; success k/valid with the two-sided CP interval; wrong alone
    with its one-sided upper bound (none while a started session's pose is unjudged); imprecise apart; the start-tick
    errors of the successes, the docking grade count and the matcher estimate's own error."""
    rows = judged["rows"]
    valid = [r for r in rows if r["class"] == "valid"]
    started = [r for r in valid if r.get("started")]
    success = [r for r in valid if r.get("outcome") == "success"]
    wrong = sum(r.get("pose_class") == "wrong" for r in started)
    unjudged = sum(r.get("pose_class") is None for r in started)
    lo, hi = cp_interval(len(success), len(valid))
    errs = [r["error_m"] for r in success if r.get("error_m") is not None]
    yaws = [r["error_rad"] for r in success if r.get("error_rad") is not None]
    out = {"planned": len(rows), "valid": len(valid), "invalid": sum(r["class"] == "invalid" for r in rows),
           "not_run": sum(r["class"] == "not_run" for r in rows), "started": len(started),
           "success": len(success), "success_cp95": [lo, hi], "wrong": wrong,
           "imprecise": sum(r.get("pose_class") == "imprecise" for r in started), "unjudged_starts": unjudged,
           "wrong_upper95_valid": None if unjudged else cp_upper_one_sided(wrong, len(valid)),
           "outcomes": {o: sum(r.get("outcome") == o for r in rows) for o in sorted({str(r.get("outcome")) for r in rows})},
           "success_error_m": {"median": float(np.median(errs)), "max": max(errs)} if errs else None,
           "success_error_rad": {"median": float(np.median(yaws)), "max": max(yaws)} if yaws else None,
           "docking_grade": sum((r.get("error_m") or 1.0) <= DOCKING_TIER_M and (r.get("error_rad") or 1.0) <= DOCKING_TIER_RAD
                                for r in success),
           "matcher_stage_s": {"median": float(np.median(t)), "max": max(t)}
           if (t := [r["matcher_stage_max_s"] for r in valid if r.get("matcher_stage_max_s") is not None]) else None}
    if sessions is not None:
        out["estimate_errors"] = {r["id"]: _estimate_error(Path(sessions) / r["id"]) for r in valid}
    return out


def markdown(result: dict) -> str:
    def f(v, d=3):
        return "–" if v is None else f"{v:.{d}f}"

    lines = ["| 팔 | 장면 | seed | 적용 위치 평균·p90·최대 m | ATE 정렬 m | 방향 p90·최대 rad | RPE 1 m p90 m | "
             "오도메트리 최대 m | 경로 m | 4.1 |", "|---|---|---|---|---|---|---|---|---|---|"]
    for s in result["sessions"]:
        m = s["metrics"]
        if m.get("invalid") or m.get("not_run"):
            what = "무효" if m.get("invalid") else "미실행"
            lines.append(f"| {s['arm']} | {s['scene']} | {s['seed']} | {what}({m.get('status')}) | | | | | | – |")
            continue
        if m.get("load_error") or m.get("empty_record"):
            why = m.get("failure") or ("빈 기록" if m.get("empty_record") else m.get("load_error"))
            lines.append(f"| {s['arm']} | {s['scene']} | {s['seed']} | 기록 없음({why}) | | | | | | 밖 |")
            continue
        a, r1 = m["applied"], m["rpe"]["1m"]
        lines.append(f"| {s['arm']} | {s['scene']} | {s['seed']} | {f(a.get('position_mean_m'))}·"
                     f"{f(a.get('position_p90_m'))}·{f(a.get('position_max_m'))} | {f(m['ate_aligned_rmse_m'])} | "
                     f"{f(a.get('yaw_p90_rad'), 4)}·{f(a.get('yaw_max_rad'), 4)} | {f(r1.get('position_p90_m'))} | "
                     f"{f(m['odometry'].get('position_max_m'))} | {m['path_m']:.1f} | {'안' if m['within'] else '밖'} |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    one = sub.add_parser("session")
    one.add_argument("run", type=Path)
    one.add_argument("--json", type=Path)
    many = sub.add_parser("summary")
    many.add_argument("spec", type=Path)
    many.add_argument("--json", type=Path)
    many.add_argument("--markdown", type=Path)
    ex = sub.add_parser("exposure")
    ex.add_argument("run", type=Path)
    ex.add_argument("boxes", type=Path)
    ex.add_argument("--until-s", type=float, default=None)
    rl = sub.add_parser("reloc")
    rl.add_argument("judged", type=Path, help="tools/reloc_judge.py --out")
    rl.add_argument("--sessions", type=Path, default=None)
    rl.add_argument("--json", type=Path)
    ex.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "session":
        result = load_session(a.run)
    elif a.cmd == "reloc":
        result = reloc_summary(json.loads(a.judged.read_text()), a.sessions)
    elif a.cmd == "exposure":
        from forklift_core.live.spool import load_slam_log  # noqa: PLC0415

        result = exposure(load_slam_log(a.run), json.loads(a.boxes.read_text())["boxes"], until_s=a.until_s)
    else:
        result = summary(json.loads(a.spec.read_text()))
        if a.markdown:
            a.markdown.write_text(markdown(result))
    text = json.dumps(result, indent=1, ensure_ascii=False)
    if a.json:
        a.json.write_text(text + "\n")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
