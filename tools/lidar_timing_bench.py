#!/usr/bin/env python3
"""7a-3 on the hardware day (docs/plans/2026-12-07-7a3-bench-day.md): from one capture to lidar.yaml's timing bound.

    lidar_timing_bench.py rx <sdk_rx_<run>.log> [--out rx.json]
    lidar_timing_bench.py shift --scans <scans.scan.jsonl> --imu <imu.jsonl> [--out shift.json]
    lidar_timing_bench.py propose --rx rx.json --shift shift.json [--latency-timer-ms T] [--imu-fixed-ms 1.0]
                                  [--doc-out docs/validation/<date>-7a3-bench.md]
    lidar_timing_bench.py write --bound-ms B --decision-id ID --basis-doc <repo path> --scans <scans.scan.jsonl>
                                [--lidar config/real/lidar.yaml] [--replace]

``rx`` is (가) of docs/plans/2026-11-26-7a3-sdk-arrival-stamp.md 4: the residual of the completed units' arrival
against their sequence number (patch 0002's receive record). ``shift`` is (나): the time shift between the wall
direction the scans show and the integrated gyro while the truck is turned by hand. ``propose`` adds them into the
engineering bound of decision B (plan 9) and refuses one over the 11 ms one-side budget. ``write`` puts the lead's
value into lidar.yaml's timing block, its ``applies_to`` taken from the captured frames, and checks it against them.
Each command prints one JSON object; exit 0 is ``ok``, 1 a refusal, 2 a usage or input error.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
import re
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]

BUDGET_MS = 11.0  # one side at scan_period_s 0.12 for a 98 ms rotation (plan 4, decision B)
BUDGET_HELP = ("the one-side budget, ms (default 11, decision B). Only the lead changes it (2026-12-07: from the "
               "measured span if (나) needs more); a larger bound also widens the layer's evidence time and stop model")
RUN_GAP_US = 50_000  # a pause this long between two consecutive units is a delivery stall: the record is refused
MIN_RUN_UNITS = 50
MIN_UNITS = 1000
MIN_END_PAIRS = 100
WINDOW_S = 30.0
WINDOW_STEP_S = 15.0
WINDOW_TURN_S = 1.5
MIN_WINDOWS = 2
TAU_SPREAD_MS = 2.0  # the windows' tau must agree within this: a delay that moves more gives no bound
END_PAIR_MAX_NS = 50_000_000  # a pair of scans further apart than this skipped a rotation
UNIT_BYTES = {0x81: 5}  # the answer types whose SDK delay model is written here: Standard's plain 5-byte node
TAU_RANGE_MS = 150.0
TAU_STEP_MS = 0.5
WALL_RANGE_M = (0.15, 6.0)
WALL_TOL_M = 0.03
WALL_MIN_INLIERS = 20
WALL_MIN_LENGTH_M = 0.5
WALL_TRACK_DEG = 10.0
STILL_RAD_S = math.radians(2.0)
TURN_RAD_S = math.radians(5.0)
MIN_STILL_S = 10.0
MIN_TURN_S = 5.0
MIN_SCANS = 300
MIN_WALL_SHARE = 0.8
GAIN_RANGE = (0.8, 1.2)
MIN_LAYER_SHARE = 0.95  # write: this share of the captured scans must still fit the layer's scan period
TIMING_KEYS = ("first_beam_err_s", "basis", "decision_id", "basis_doc", "applies_to")


class Refused(Exception):
    pass


def _pct(a, q) -> float:
    return float(np.percentile(np.asarray(a, dtype=float), q))


# ---------------------------------------------------------------------------------------------------------- (가) rx
def rx_summary(path) -> dict:
    """The receive record's completed units: each one's arrival is the ``rx_us`` of the read its last byte came in.
    Within each run of consecutive ``unit_seq`` (no gap, one answer type; a pause over ``RUN_GAP_US`` refuses) arrival is
    fitted on ``unit_seq`` with a straight line; the residual is the jitter the bound must carry."""
    reads, units, overflow, end, bad = {}, [], 0, None, 0
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        f = line.split()
        if not f:
            continue
        try:
            if f[0] == "R" and len(f) == 5:
                reads[int(f[1])] = int(f[2])
            elif f[0] == "C" and len(f) == 5:
                units.append((int(f[2]), int(f[1]), int(f[3]), int(f[4])))
            elif f[0] == "D" and len(f) == 2:
                overflow = max(overflow, int(f[1]))  # the writer's running count, every 200 ms flush
            elif f[0] == "E" and len(f) == 3:
                end = (int(f[1]), int(f[2]))
            else:
                bad += 1
        except ValueError:
            bad += 1
    units.sort()
    no_read = sum(1 for u in units if u[1] not in reads)
    inexact = sum(1 for u in units if u[3] != 1)
    runs, cur, prev, pauses = [], [], None, 0
    for seq, rx, ans, _exact in units:
        if rx not in reads:
            continue
        t = reads[rx]
        if prev is not None and seq == prev[0] + 1 and t - prev[1] > RUN_GAP_US:
            pauses += 1  # consecutive units with a long pause between them: the delivery stalled (Codex r2 P1)
        if prev is not None and (seq != prev[0] + 1 or ans != prev[2]):
            runs.append(cur)
            cur = []
        cur.append((seq, t))
        prev = (seq, t, ans)
    if cur:
        runs.append(cur)
    resid, slopes, used = [], [], 0
    for run in runs:
        if len(run) < MIN_RUN_UNITS:
            continue
        s = np.array([r[0] for r in run], dtype=float)
        t = np.array([r[1] for r in run], dtype=float)
        b, a = np.polyfit(s - s[0], t - t[0], 1)
        resid.append((t - t[0]) - (a + b * (s - s[0])))
        slopes.append(b)
        used += len(run)
    why = []
    if bad:
        why.append(f"unreadable_lines:{bad}")
    if overflow:
        why.append(f"queue_full_lines:{overflow}")
    if end is None:
        why.append("no_end_line")
    if no_read:
        why.append(f"units_without_read:{no_read}")
    if used < MIN_UNITS:
        why.append(f"too_few_units:{used}")
    if pauses:
        why.append(f"delivery_pauses:{pauses}")  # a stall over RUN_GAP_US between consecutive units: no bound
    r = np.concatenate(resid) / 1000.0 if resid else np.zeros(0)
    m = re.search(r"sdk_rx_([0-9a-f]{8,32})\.log$", str(path))
    out = {
        "kind": "rx", "path": str(path), "run": m.group(1) if m else None,
        "units": len(units), "units_fitted": used, "runs": len(runs), "delivery_pauses": pauses,
        "runs_fitted": len(slopes), "inexact_units": inexact, "queue_full_lines": overflow,
        "end": list(end) if end else None, "ans_types": sorted({u[2] for u in units}),
        "unit_period_ms": float(np.median(slopes)) / 1000.0 if slopes else None,
        "resid_p0_5_ms": _pct(r, 0.5) if r.size else None, "resid_p99_5_ms": _pct(r, 99.5) if r.size else None,
    }
    out["resid_max_abs_ms"] = float(np.max(np.abs(r))) if r.size else None
    # the bound takes the largest residual, not a percentile: one late read moves every sample it carried (Codex r1)
    out["jitter_ms"] = out["resid_max_abs_ms"]
    out["verdict"], out["why"] = ("ok" if not why else "refused"), why
    return out


# ------------------------------------------------------------------------------------------------------- (나) shift
def accepted_frames(path) -> tuple[list, dict]:
    """The record's frames judged again by a new ScanFeed (the live verdicts): the accepted patch-0002 frames with
    both beam times, and a count of everything else."""
    from forklift_core.sensors.lidar_cfg import RX_STAMP
    from forklift_core.sensors.scan_feed import ScanFeed

    feed, out, other = ScanFeed(), [], {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        scan, why = feed.judge(base64.b64decode(row["frame"]), int(row["host_recv_ns"]))
        if why is None and scan.meta.get("stamp_kind") != RX_STAMP:
            why = f"stamp_{scan.meta.get('stamp_kind')}"
        elif why is None and "last_beam_mono_ns" not in scan.meta:
            why = "no_beam_times"
        if why is None:
            out.append(scan)
        else:
            other[why] = other.get(why, 0) + 1
    return out, other


def beam_times_ns(scan, order: str) -> np.ndarray:
    """Each beam's time between the scan's first and last sample. ``reversed``: the node publishes the sensor's
    samples in reverse (sllidar_node publish_scan, ``reverse_data`` with angle compensation, inverted false -- the
    driver's default), so the last beam is the first sample."""
    n = len(scan.ranges)
    first, last = scan.meta["first_beam_mono_ns"], scan.meta["last_beam_mono_ns"]
    frac = np.arange(n) / max(n - 1, 1)
    if order == "reversed":
        frac = frac[::-1]
    return first + (last - first) * frac


def _lines(x, y, rng, max_lines=3, iters=200):
    """Up to ``max_lines`` straight lines by RANSAC, most inliers first: ``(inlier index, direction rad)``."""
    idx = np.arange(len(x))
    found = []
    for _ in range(max_lines):
        if idx.size < WALL_MIN_INLIERS:
            break
        pairs = rng.integers(0, idx.size, size=(iters, 2))
        p, q = idx[pairs[:, 0]], idx[pairs[:, 1]]
        d = np.column_stack([x[q] - x[p], y[q] - y[p]])
        L = np.hypot(d[:, 0], d[:, 1])
        ok = L >= 0.05
        if not ok.any():
            break
        p, d, L = p[ok], d[ok], L[ok]
        nrm = np.column_stack([-d[:, 1], d[:, 0]]) / L[:, None]
        dist = np.abs((x[idx][None, :] - x[p][:, None]) * nrm[:, :1] + (y[idx][None, :] - y[p][:, None]) * nrm[:, 1:])
        best = idx[dist[int(np.argmax((dist < WALL_TOL_M).sum(axis=1)))] < WALL_TOL_M]
        if best is None or best.size < WALL_MIN_INLIERS:
            break
        pts = np.column_stack([x[best], y[best]])
        c = pts - pts.mean(axis=0)
        w, v = np.linalg.eigh(c.T @ c)
        u = v[:, 1]
        ext = c @ u
        if ext.max() - ext.min() >= WALL_MIN_LENGTH_M:
            ang = math.atan2(u[1], u[0])
            ang = (ang + math.pi / 2) % math.pi - math.pi / 2  # a direction, not an orientation: (-pi/2, pi/2]
            found.append((best, ang))
        idx = np.setdiff1d(idx, best)
    return found


def wall_track(scans, order: str = "reversed") -> tuple[np.ndarray, np.ndarray, int]:
    """One wall followed through the scans: ``(times ns, unwrapped directions rad, scans lost)``. The first scan takes
    its line with the most inliers; each later one the line nearest the last direction (within WALL_TRACK_DEG). A
    scan's wall time is the mean time of the wall's own beams, not the scan's first beam."""
    rng = np.random.default_rng(0)
    ts, angs, lost, prev = [], [], 0, None
    for scan in scans:
        r = np.asarray(scan.ranges, dtype=float)
        a = np.asarray(scan.angles, dtype=float)
        keep = np.isfinite(r) & (r > WALL_RANGE_M[0]) & (r < WALL_RANGE_M[1])
        if keep.sum() < WALL_MIN_INLIERS:
            lost += 1
            continue
        k = np.flatnonzero(keep)
        lines = _lines(r[k] * np.cos(a[k]), r[k] * np.sin(a[k]), rng)
        if not lines:
            lost += 1
            continue
        if prev is None:
            inl, ang = lines[0]
        else:
            def gap(line, prev=prev):
                return abs((line[1] - prev + math.pi / 2) % math.pi - math.pi / 2)

            inl, ang = min(lines, key=gap)
            if math.degrees(gap((inl, ang))) > WALL_TRACK_DEG:
                lost += 1
                continue
            ang = prev + ((ang - prev + math.pi / 2) % math.pi - math.pi / 2)
        j = k[inl]
        if j.min() < 0.1 * len(r) and j.max() > 0.9 * len(r):
            lost += 1  # the wall straddles the scan's start and end (behind the sensor): its beams' mean time is not
            continue  # the wall's
        bt = beam_times_ns(scan, order)
        ts.append(float(np.mean(bt[j])))
        angs.append(ang)
        prev = ang
    return np.asarray(ts), np.asarray(angs), lost


def load_gyro(path) -> dict:
    """The gyro on the host clock without the callback's delay: device time mapped to host time through the lower
    edge of (host - device) after its drift line -- the fastest delivery. Also the callback delay's spread above that
    edge (the host stamps' jitter, reported only)."""
    from forklift_core.sensors.imu_record import TIME_DOMAINS_DEVICE, unwrap_u32_us

    dev, ts, dom, host, xyz = [], [], [], [], []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        r = json.loads(line)
        if r.get("t") == "imu" and r.get("s") == "g":
            dev.append(r.get("dev_us"))
            ts.append(r.get("ts_ms"))
            dom.append(r.get("dom"))
            host.append(int(r["host_ns"]))
            xyz.append((float(r["x"]), float(r["y"]), float(r["z"])))
    if len(host) < 100:
        raise Refused(f"{path}: {len(host)} gyro samples")
    if all(d is not None for d in dev):
        us, source = np.asarray(unwrap_u32_us(dev), dtype=float), "dev_us"
    elif all(d is None for d in dev) and all(d in TIME_DOMAINS_DEVICE for d in dom):
        us, source = np.asarray(unwrap_u32_us([int(round(float(t) * 1000)) for t in ts]), dtype=float), "ts_ms"
    else:
        raise Refused(f"{path}: the gyro has no single device clock (global time on?)")
    order = np.argsort(us, kind="stable")
    us, host, xyz = us[order], np.asarray(host, dtype=float)[order], np.asarray(xyz)[order]
    off = host / 1000.0 - us  # µs
    b, a = np.polyfit(us - us[0], off, 1)
    res = off - (a + b * (us - us[0]))
    edge = _pct(res, 0.5)
    t_ns = (us + a + b * (us - us[0]) + edge) * 1000.0
    return {"t_ns": t_ns, "xyz": xyz, "time_source": source, "host_lag_p99_5_ms": (_pct(res, 99.5) - edge) / 1000.0}


def end_gaps(scans) -> tuple[np.ndarray, int]:
    """``first(k+1) - last(k) - one sample period`` (ms) for consecutive scans of one driver start: the SDK's scan
    buffers tile the rotation, so this is the difference between the error at one scan's start and the error at the
    scan before's end. The wall time sits between the two ends; this term carries it out to either end (Codex r1)."""
    out, prev, odd = [], None, 0
    firsts = [s.meta["first_beam_mono_ns"] for s in scans]
    rot = float(np.median(np.diff(firsts))) if len(firsts) > 1 else 0.0
    for s in scans:
        src = s.meta.get("source") or {}
        key = (src.get("start"), s.producer_gen)
        if prev is not None and key == prev[0] and s.scan_id == prev[1] + 1:
            gap = s.meta["first_beam_mono_ns"] - prev[2]
            period_ns = float((src.get("sdk_info") or {}).get("sample_period_us", 0.0)) * 1e3
            if 0 < gap < END_PAIR_MAX_NS:
                out.append((gap - period_ns) / 1e6)
            elif rot <= 0 or abs(gap - round(gap / rot) * rot) > END_PAIR_MAX_NS / 10:
                odd += 1  # neither the next buffer nor whole rotations later: the stamps jumped (Codex r2 P1)
        prev = (key, s.scan_id, s.meta["last_beam_mono_ns"])
    return np.asarray(out), odd


def fit_tau(tw, aw, t, yaw) -> tuple[float, float, float, float]:
    """``(tau ms, sigma of tau ms, gain, rms rad)``: the shift that best fits ``wall = a * yaw(t - tau) + c + d * t``,
    sigma from the curvature of the squared error around it."""
    t0 = tw[0]
    taus = np.arange(-TAU_RANGE_MS, TAU_RANGE_MS + TAU_STEP_MS / 2, TAU_STEP_MS)
    sse, fits = [], []
    for tau in taus:
        X = np.column_stack([np.interp(tw - tau * 1e6, t, yaw), np.ones_like(tw), (tw - t0) / 1e9])
        coef, *_ = np.linalg.lstsq(X, aw, rcond=None)
        e = aw - X @ coef
        sse.append(float(e @ e))
        fits.append(coef)
    sse = np.asarray(sse)
    k = int(np.argmin(sse))
    tau, gain = float(taus[k]), float(fits[k][0])
    near = np.abs(taus - tau) <= 5.0
    c2 = np.polyfit(taus[near] - tau, sse[near], 2)[0] if near.sum() >= 5 else 0.0
    sigma2 = sse[k] / max(tw.size - 4, 1)
    sigma_tau = math.sqrt(sigma2 / c2) if c2 > 0 else math.inf
    return tau, sigma_tau, gain, math.sqrt(sse[k] / tw.size)


def shift_summary(scans_path, imu_path, *, order: str = "reversed") -> dict:
    scans, other = accepted_frames(scans_path)
    why = []
    if len(scans) < MIN_SCANS:
        raise Refused(f"{len(scans)} accepted patch-0002 scans (need {MIN_SCANS}); others: {other}")
    tw, aw, lost = wall_track(scans, order)
    wall_share = tw.size / len(scans)
    g = load_gyro(imu_path)
    # the vertical axis: the gyro's main axis while turning (the mount need not be level)
    xyz = g["xyz"]
    w, v = np.linalg.eigh(xyz.T @ xyz)
    om = xyz @ v[:, 2]
    t = g["t_ns"]
    first5 = t < t[0] + 5e9
    om = om - float(np.median(om[first5]))
    yaw = np.concatenate(([0.0], np.cumsum(0.5 * (om[1:] + om[:-1]) * np.diff(t) / 1e9)))
    inside = (tw > t[0] + TAU_RANGE_MS * 1e6) & (tw < t[-1] - TAU_RANGE_MS * 1e6)
    tw, aw = tw[inside], aw[inside]
    if tw.size < MIN_SCANS:
        raise Refused(f"{tw.size} wall directions inside the gyro record (need {MIN_SCANS})")
    tau, sigma_tau, gain, rms = fit_tau(tw, aw, t, yaw)
    # still and turning seconds from the gyro over the scans' span (0.2 s mean)
    span = (t >= tw[0]) & (t <= tw[-1])
    dt = float(np.median(np.diff(t))) / 1e9
    win = max(int(round(0.2 / dt)), 1)
    smooth = np.convolve(om, np.ones(win) / win, mode="same")
    sm = smooth[span]
    # the same fit in 30 s windows (15 s apart) holding turns both ways: a delay that drifts through the capture shows
    # in some window, and the bound takes the worst window (Codex r2 P1)
    windows = []
    a = tw[0]
    while a + WINDOW_S * 1e9 <= tw[-1] + 1:
        b = a + WINDOW_S * 1e9
        g_in = (t >= a) & (t < b)
        pos = float((smooth[g_in] > TURN_RAD_S).sum() * dt)
        neg = float((smooth[g_in] < -TURN_RAD_S).sum() * dt)
        w_in = (tw >= a) & (tw < b)
        if pos >= WINDOW_TURN_S and neg >= WINDOW_TURN_S and w_in.sum() >= 50:
            wt, ws, _, _ = fit_tau(tw[w_in], aw[w_in], t, yaw)
            windows.append({"from_s": (a - tw[0]) / 1e9, "tau_ms": wt, "tau_3sigma_ms": 3 * ws if math.isfinite(ws)
                            else None})
        a += WINDOW_STEP_S * 1e9
    worst = [abs(w["tau_ms"]) + w["tau_3sigma_ms"] for w in windows if w["tau_3sigma_ms"] is not None]
    # a delay that drifts keeps drifting through the still stretches no window sees (Codex r3 P1): the windows must
    # agree within TAU_SPREAD_MS (a stationary delay), and their spread is added to the bound for the stretches between
    spread = None
    good = [w["tau_ms"] for w in windows if w["tau_3sigma_ms"] is not None]
    if len(good) >= MIN_WINDOWS:
        spread = float(max(good) - min(good))
    secs = {"still_s": float((np.abs(sm) < STILL_RAD_S).sum() * dt), "turn_pos_s": float((sm > TURN_RAD_S).sum() * dt),
            "turn_neg_s": float((sm < -TURN_RAD_S).sum() * dt)}
    if wall_share < MIN_WALL_SHARE:
        why.append(f"wall_share:{wall_share:.2f}")
    if secs["still_s"] < MIN_STILL_S:
        why.append(f"still_s:{secs['still_s']:.1f}")
    for key in ("turn_pos_s", "turn_neg_s"):
        if secs[key] < MIN_TURN_S:
            why.append(f"{key}:{secs[key]:.1f}")
    if not GAIN_RANGE[0] <= abs(gain) <= GAIN_RANGE[1]:
        why.append(f"gain:{gain:.3f}")
    if abs(tau) >= TAU_RANGE_MS - TAU_STEP_MS:
        why.append("tau_at_edge")
    if not math.isfinite(sigma_tau):
        why.append("tau_not_resolved")
    if len(worst) < MIN_WINDOWS:
        why.append(f"tau_windows:{len(worst)}")
    elif spread > TAU_SPREAD_MS:
        why.append(f"tau_not_stationary:{spread:.1f}ms")  # the delay moved through the capture: no bound from it
    runs = sorted({s.meta["source"]["run"] for s in scans if isinstance(s.meta.get("source"), dict)})
    gaps, odd = end_gaps(scans)
    if gaps.size < MIN_END_PAIRS:
        why.append(f"end_pairs:{gaps.size}")
    if odd:
        why.append(f"end_pairs_jumped:{odd}")
    infos = {json.dumps((s.meta.get("source") or {}).get("sdk_info"), sort_keys=True) for s in scans}
    return {
        "kind": "shift", "scans_path": str(scans_path), "imu_path": str(imu_path), "runs": runs,
        "beam_order": order, "scans": len(scans), "other_frames": other, "wall_scans": int(tw.size),
        "wall_lost": lost, "wall_share": wall_share, "tau_ms": tau,
        "tau_3sigma_ms": 3 * sigma_tau if math.isfinite(sigma_tau) else None,
        "tau_windows": windows, "tau_window_worst_ms": max(worst) if worst else None,
        "tau_window_spread_ms": spread,
        "rms_deg": math.degrees(rms), "gain": gain, **secs, "imu_time_source": g["time_source"],
        "imu_host_lag_p99_5_ms": g["host_lag_p99_5_ms"],
        "end_pairs": int(gaps.size), "end_pairs_jumped": odd, "end_gap_median_ms": float(np.median(gaps)) if gaps.size else None,
        "end_gap_max_abs_ms": float(np.max(np.abs(gaps))) if gaps.size else None,
        "sdk_info": json.loads(next(iter(infos))) if len(infos) == 1 else None,
        "sign": "tau > 0: the scan times are later than the gyro's for the same motion",
        "verdict": "ok" if not why else "refused", "why": why,
    }


# ------------------------------------------------------------------------------------------------------- propose
def sdk_model_ms(info) -> float | None:
    """What the SDK's delay model takes off a Standard node (handler_normalnode: half a sample, one filter period and
    the node's transfer) -- carried whole as the model's own uncertainty. None for an answer type not written here."""
    if not isinstance(info, dict) or info.get("ans_type") not in UNIT_BYTES:
        return None
    period = float(info["sample_period_us"]) / 1000.0
    return 1.5 * period + UNIT_BYTES[info["ans_type"]] * 10 * 1000.0 / float(info["baudrate"])


def propose(rx: dict, sh: dict, *, latency_timer_ms: float | None, imu_fixed_ms: float | None,
            budget_ms: float = BUDGET_MS) -> dict:
    why = []
    if imu_fixed_ms is None:
        why.append("imu_fixed_ms:not_given (the gyro's own delay is the lead's assumption: --imu-fixed-ms)")
    for name, v in (("imu_fixed_ms", imu_fixed_ms), ("latency_timer_ms", latency_timer_ms)):
        if v is not None and not (math.isfinite(v) and 0 <= v <= 100):
            why.append(f"{name}:out_of_range:{v}")  # a delay is not negative (Codex r2 P2-1)
    model = sdk_model_ms(sh.get("sdk_info"))
    if model is None:
        why.append(f"sdk_model_unknown:{sh.get('sdk_info')}")
    if rx.get("verdict") != "ok":
        why.append(f"rx:{rx.get('why')}")
    if sh.get("verdict") != "ok":
        why.append(f"shift:{sh.get('why')}")
    if rx.get("run") and sh.get("runs") and sh["runs"] != [rx["run"]]:
        why.append(f"other_capture:rx {rx['run']} scans {sh['runs']}")
    terms = {
        # the worse of the whole capture and its worst 30 s window, plus the windows' spread
        "tau_ms": max(abs(sh.get("tau_ms") or 0.0) + (sh.get("tau_3sigma_ms") or 0.0),
                      sh.get("tau_window_worst_ms") or 0.0) + (sh.get("tau_window_spread_ms") or 0.0),
        "rx_jitter_ms": rx.get("jitter_ms") or 0.0,
        "end_gap_ms": sh.get("end_gap_max_abs_ms") or 0.0,
        "sdk_model_ms": model or 0.0,
        "imu_fixed_ms": float(imu_fixed_ms or 0.0),
        "latency_timer_ms": float(latency_timer_ms or 0.0),
    }
    bound = sum(terms.values())
    assumptions = [
        "tau is the scan stamps' delay relative to the gyro mapped through its fastest delivery (tau = scan error - "
        "gyro delay); the gyro's own delay is not measured (config/real/imu.yaml delay_bound_s is null) and is the "
        f"lead's assumption: {imu_fixed_ms} ms",
        "tau with its 3 sigma is the worse of the whole capture and its worst 30 s window, plus the spread of the "
        f"windows' tau (they must agree within {TAU_SPREAD_MS:g} ms: a stationary delay); the still stretches "
        "between turns are covered by that spread, and beyond the capture the delay is taken as stationary -- the "
        "re-measurement under load checks it; a delivery pause between consecutive units refuses the capture",
        "the jitter about the mean delay is the largest receive-record residual (arrival against unit number, "
        "straight line per run); the mean delay is inside tau",
        "the difference between a scan's two ends is the largest |first(k+1) - last(k) - one sample|: the wall's "
        "time lies between the ends, this carries it out to either end",
        "the SDK's Standard delay model (1.5 samples + one node's transfer) is carried whole as its uncertainty",
        "the beams are in reverse time order (sllidar_node reverse_data, inverted false); the wall time is the mean "
        "time of its own beams",
        "latency_timer " + (f"{latency_timer_ms:g} ms added" if latency_timer_ms is not None
                            else "absent (CP210x has none): the USB/TTY delay is inside tau and the residual"),
        "measured at rest on the bench (one wall, hand turns); not under operating load, where the receive stalls "
        "may grow -- remeasure there (decision B), and a diagnostic over half the bound voids it",
    ]
    if bound > budget_ms:
        why.append(f"over_budget:{bound:.2f}>{budget_ms}")
    return {"kind": "propose", "bound_ms": round(bound, 2), "budget_ms": budget_ms, "terms": terms,
            "assumptions": assumptions, "rx": rx, "shift": sh,
            "verdict": "ok" if not why else "refused", "why": why,
            "next": ("the lead decides the value and its decision_id; then: lidar_timing_bench.py write --bound-ms "
                     f"{bound:.2f} --decision-id <id> --basis-doc <this document> --scans {sh.get('scans_path')}")
            if not why else ("no bound: tell the lead (over the budget: A or C, plan 9); the survey waits for the "
                             "lead's decision")}


def _md5(path) -> str:
    try:
        return hashlib.md5(Path(path).read_bytes()).hexdigest()
    except (OSError, TypeError):
        return "(missing)"


def basis_doc(p: dict) -> str:
    rx, sh, t = p["rx"], p["shift"], p["terms"]
    lines = [
        "# 7a-3 A2M12 timing bound: bench capture (engineering estimate, not a measurement)",
        "",
        "Decision B of `docs/plans/2026-11-26-7a3-sdk-arrival-stamp.md` 9; procedure "
        "`docs/plans/2026-12-07-7a3-bench-day.md`. Written by `tools/lidar_timing_bench.py propose`.",
        "",
        "## Inputs",
        "",
        f"- receive record `{rx.get('path')}` (run {rx.get('run')}): {rx.get('units_fitted')} units in "
        f"{rx.get('runs_fitted')} runs, answer types {rx.get('ans_types')}, queue-full lines "
        f"{rx.get('queue_full_lines')}, end line {rx.get('end')}",
        f"- scans `{sh.get('scans_path')}`: {sh.get('scans')} accepted patch-0002 scans, wall in "
        f"{sh.get('wall_scans')} ({sh.get('wall_share', 0):.0%}); others {sh.get('other_frames')}",
        f"- gyro `{sh.get('imu_path')}` ({sh.get('imu_time_source')}): still {sh.get('still_s', 0):.1f} s, turning "
        f"{sh.get('turn_pos_s', 0):.1f} s one way and {sh.get('turn_neg_s', 0):.1f} s the other",
        "",
        "## Numbers",
        "",
        "| term | ms |",
        "|---|---|",
        f"| abs(tau) + 3 sigma (worse of the whole capture and its worst 30 s window) + the windows' spread | "
        f"{t['tau_ms']:.2f} |",
        f"| receive jitter: largest residual (p0.5 {rx.get('resid_p0_5_ms')}, p99.5 {rx.get('resid_p99_5_ms')}) | "
        f"{t['rx_jitter_ms']:.2f} |",
        f"| ends of a scan: max abs(first(k+1) - last(k) - one sample) | {t['end_gap_ms']:.2f} |",
        f"| SDK delay model (Standard), whole | {t['sdk_model_ms']:.3f} |",
        f"| gyro delay (the lead's assumption) | {t['imu_fixed_ms']:.2f} |",
        f"| latency_timer | {t['latency_timer_ms']:.2f} |",
        f"| **sum = proposed bound** | **{p['bound_ms']:.2f}** (budget {p['budget_ms']:g}) |",
        "",
        f"Shift fit: tau {sh.get('tau_ms')} ms, RMS {sh.get('rms_deg', 0):.3f} deg, gyro gain "
        f"{sh.get('gain', 0):.3f}; the gyro's host stamps lag up to {sh.get('imu_host_lag_p99_5_ms', 0):.2f} ms "
        "(p99.5, not used: the fit uses its device time).",
        "",
        "## Assumptions",
        "",
        *[f"- {a}" for a in p["assumptions"]],
        "",
        "## Decision",
        "",
        "- decision_id: (the lead's)",
        "- value written: (ms)",
        f"- verdict of the tool: {p['verdict']} {p['why'] or ''}".rstrip(),
        "",
    ]
    return "\n".join(lines)


# --------------------------------------------------------------------------------------------------------- write
def _yaml_value(v) -> str:
    if isinstance(v, str):
        return json.dumps(v)
    return repr(v)


def _applies_line(facts: dict) -> str:
    from forklift_core.sensors.lidar_cfg import APPLIES_KEYS

    parts = []
    for k in APPLIES_KEYS:
        v = facts[k]
        parts.append(f"{k}: {v:#x}" if k == "ans_type" else f"{k}: {_yaml_value(v)}")
    return "{" + ", ".join(parts) + "}"


def _inside_repo(rel: str) -> bool:
    if not rel or Path(rel).is_absolute():
        return False
    try:
        target = (REPO / rel).resolve(strict=True)
    except (OSError, RuntimeError):
        return False
    return target.is_file() and REPO.resolve() in target.parents


def new_timing_text(text: str, values: dict, *, replace: bool) -> str:
    """``text`` with the timing block's five rows set to ``values`` (already YAML), every other byte kept."""
    lines = text.splitlines(keepends=True)
    heads = [i for i, line in enumerate(lines) if re.match(r"^timing:[ \t]*(#.*)?$", line.rstrip("\r\n"))]
    if len(heads) != 1:
        raise Refused("lidar.yaml: not one `timing:` line")
    at = {}
    for i in range(heads[0] + 1, len(lines)):
        line = lines[i]
        if line.strip() and not line[:1].isspace() and not line.startswith("#"):
            break
        m = re.match(r"^  ([a-z_]+):", line)
        if m and m.group(1) in TIMING_KEYS:
            if m.group(1) in at:
                raise Refused(f"lidar.yaml: timing.{m.group(1)} twice")
            at[m.group(1)] = i
    missing = [k for k in TIMING_KEYS if k not in at]
    if missing:
        raise Refused(f"lidar.yaml: timing has no {missing}")
    old = lines[at["first_beam_err_s"]].split(":", 1)[1].split("#", 1)[0].strip()
    if old not in ("null", "~", "") and not replace:
        raise Refused(f"lidar.yaml: timing.first_beam_err_s is already {old} (--replace to overwrite)")
    for k in TIMING_KEYS:
        i = at[k]
        end = lines[i][len(lines[i].rstrip("\r\n")):]
        lines[i] = f"  {k}: {values[k]}{end}"
    return "".join(lines)


def write_bound(*, bound_ms: float, decision_id: str, doc: str, scans_path, lidar: Path, replace: bool,
                budget_ms: float = BUDGET_MS) -> dict:
    import yaml

    from forklift_core.sensors.lidar_cfg import (
        frame_bound,
        lidar_config_from,
        source_facts,
    )

    sys.path.insert(0, str(REPO / "tools"))
    import scan_image

    if not (0 < bound_ms <= budget_ms):
        raise Refused(f"bound {bound_ms} ms is not in (0, {budget_ms}]")
    if not decision_id.strip():
        raise Refused("an empty decision id")
    if not _inside_repo(doc):
        raise Refused(f"basis doc {doc!r} is not a repo-relative file in this repository")
    scans, other = accepted_frames(scans_path)
    if not scans:
        raise Refused(f"no accepted patch-0002 frame in {scans_path} ({other})")
    facts = {json.dumps(source_facts(s.meta), sort_keys=True) for s in scans}
    if len(facts) != 1 or json.loads(next(iter(facts))) is None:
        raise Refused(f"the frames name {len(facts)} sources: {sorted(facts)[:3]}")
    fact = json.loads(next(iter(facts)))
    if any(fact.get(k) is None for k in ("image_id", "usb", "host", "ans_type", "sample_period_us", "baudrate")):
        raise Refused(f"the frames' source facts are incomplete: {fact}")
    before = lidar.read_bytes()
    bound_s = round(bound_ms / 1000.0, 6)
    values = {"first_beam_err_s": repr(bound_s), "basis": "engineering", "decision_id": _yaml_value(decision_id),
              "basis_doc": _yaml_value(doc), "applies_to": _applies_line(fact)}
    text = new_timing_text(before.decode("utf-8"), values, replace=replace)
    try:
        cfg = lidar_config_from(yaml.safe_load(text))
    except ValueError as exc:
        raise Refused(f"the loader refuses the new file: {exc}") from None
    if not cfg.bound_usable or cfg.first_beam_err_s != bound_s:
        raise Refused("the loader does not give the bound back")
    got = [frame_bound(s, cfg) for s in scans]
    bad = [w for b, w in got if b != bound_s]
    if bad:
        raise Refused(f"{len(bad)} of {len(scans)} frames get no bound ({sorted(set(bad))})")
    err_ns = int(round(bound_s * 1e9))  # the obstacle layer's own test (lidar_cfg.to_layer_scan), in integer ns
    span_ok = sum(1 for s in scans if not ((s.meta["last_beam_mono_ns"] + err_ns) - (s.meta["first_beam_mono_ns"] - err_ns)
                                           > cfg.scan_period_s * 1e9))
    if span_ok < MIN_LAYER_SHARE * len(scans):
        raise Refused(f"only {span_ok} of {len(scans)} captured scans fit scan_period_s {cfg.scan_period_s} with the "
                      f"bound at both ends: the obstacle layer would drop the rest (scan_too_long)")
    fd, tmp = tempfile.mkstemp(dir=lidar.parent, prefix=".lidar.", suffix=".yaml")
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as fh:
            fh.write(text)
        if not scan_image.timing_bound_written(Path(tmp)):
            raise Refused("tools/scan_image.py does not read the bound as written")
        scan_image.scan_mode(Path(tmp))  # the launcher's own reading of the new file
        os.replace(tmp, lidar)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
    return {"kind": "write", "lidar": str(lidar), "first_beam_err_s": bound_s, "decision_id": decision_id,
            "basis_doc": doc, "applies_to": fact, "frames_checked": len(scans),
            "layer_span_ok_share": span_ok / len(scans),
            "sha256_before": hashlib.sha256(before).hexdigest(),
            "sha256_after": hashlib.sha256(lidar.read_bytes()).hexdigest(), "verdict": "ok", "why": [],
            "next": "commit lidar.yaml and the basis document, push, tools/hwday/sync_main.sh; survey after this"}


# ---------------------------------------------------------------------------------------------------------- main
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("rx")
    p.add_argument("log")
    p.add_argument("--out")
    p = sub.add_parser("shift")
    p.add_argument("--scans", required=True)
    p.add_argument("--imu", required=True)
    p.add_argument("--beam-order", choices=("reversed", "forward"), default="reversed")
    p.add_argument("--out")
    p = sub.add_parser("propose")
    p.add_argument("--rx", required=True)
    p.add_argument("--shift", required=True)
    p.add_argument("--latency-timer-ms", type=float)
    p.add_argument("--imu-fixed-ms", type=float, help="the gyro's own delay, the lead's assumption (no default)")
    p.add_argument("--doc-out")
    p.add_argument("--out")
    p.add_argument("--budget-ms", type=float, default=BUDGET_MS, help=BUDGET_HELP)
    p = sub.add_parser("write")
    p.add_argument("--bound-ms", type=float, required=True)
    p.add_argument("--decision-id", required=True)
    p.add_argument("--basis-doc", required=True)
    p.add_argument("--scans", required=True)
    p.add_argument("--lidar", default=str(REPO / "config" / "real" / "lidar.yaml"))
    p.add_argument("--replace", action="store_true")
    p.add_argument("--budget-ms", type=float, default=BUDGET_MS, help=BUDGET_HELP)
    args = ap.parse_args(argv)
    try:
        if args.cmd == "rx":
            out = rx_summary(args.log)
        elif args.cmd == "shift":
            out = shift_summary(args.scans, args.imu, order=args.beam_order)
        elif args.cmd == "propose":
            rx = json.loads(Path(args.rx).read_text(encoding="utf-8"))
            sh = json.loads(Path(args.shift).read_text(encoding="utf-8"))
            out = propose(rx, sh, latency_timer_ms=args.latency_timer_ms, imu_fixed_ms=args.imu_fixed_ms,
                          budget_ms=args.budget_ms)
            if args.doc_out:
                Path(args.doc_out).write_text(basis_doc(out), encoding="utf-8")
                out["doc"] = args.doc_out
        else:
            out = write_bound(bound_ms=args.bound_ms, decision_id=args.decision_id, doc=args.basis_doc,
                              scans_path=args.scans, lidar=Path(args.lidar), replace=args.replace,
                              budget_ms=args.budget_ms)
    except Refused as exc:
        out = {"kind": args.cmd, "verdict": "refused", "why": [str(exc)]}
    except (OSError, ValueError, KeyError) as exc:
        print(json.dumps({"kind": args.cmd, "verdict": "error", "why": [f"{type(exc).__name__}: {exc}"]}))
        return 2
    text = json.dumps(out, indent=1)
    if getattr(args, "out", None):
        Path(args.out).write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0 if out.get("verdict") == "ok" else 1


if __name__ == "__main__":
    sys.exit(main())
