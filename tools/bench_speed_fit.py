#!/usr/bin/env python3
"""Fit a wheel motor's speed response from a bench run record and suggest the speed loop's PI gains (2026-12-02).

Reads one run's ``run.jsonl`` (a speed run, or any duty run on a wheel): the STATE rows' board time, the run wheel's
duty (``duty_e4``) and accumulated MT count (``wheel_count``). The speed is the count's slope over 10 ms, and a
first-order model ``tau dv/dt = K u - v`` is fitted by least squares on the driven samples (motor shaft rev/s per
duty, and seconds). The suggestion is lambda (IMC) tuning for a first-order plant -- integral time = tau, closed-loop
time constant ``--lam`` (default: the larger of tau and 0.3 s, since the duty may change by only 0.5 a second):

    kp = tau / (K lam)        ki = kp / tau = 1 / (K lam)

No hardware is touched. Usage: ``bench_speed_fit.py RUN_DIR_or_run.jsonl [--axis L|R] [--cpr 4096] [--lam S]``.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path


def load(path: Path, axis: int) -> list[tuple[float, float, int]]:
    """(t_s, duty, count) of the run wheel from the STATE rows, in board time order."""
    f = path / "run.jsonl" if path.is_dir() else path
    out = []
    for line in f.read_text().splitlines():
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if "duty_e4" in r and "mcu_time_us" in r and "wheel_count_left" in r:
            count = r["wheel_count_left"] if axis == 0 else r["wheel_count_right"]
            out.append((r["mcu_time_us"] / 1e6, r["duty_e4"][axis] / 10000.0, int(count)))
    out.sort()
    dedup = []
    for row in out:
        if not dedup or row[0] > dedup[-1][0]:
            dedup.append(row)
    return dedup


def fit(rows: list[tuple[float, float, int]], cpr: int) -> dict | None:
    """K (rev/s per duty) and tau (s) of ``v[k+1] = a v[k] + b u[k]`` on consecutive driven samples."""
    v = []
    for (t0, u0, c0), (t1, _u1, c1) in zip(rows, rows[1:]):
        if t1 - t0 > 0.05:  # a hole: no speed across it
            v.append(None)
            continue
        d = (c1 - c0) & 0xFFFFFFFF  # the 32-bit wheel count wraps
        d = d - (1 << 32) if d >= 1 << 31 else d
        v.append((d / cpr / (t1 - t0), u0, t1 - t0))
    pts = [(v[k][0], v[k][1], v[k + 1][0], v[k][2]) for k in range(len(v) - 1)
           if v[k] is not None and v[k + 1] is not None and v[k][1] != 0.0]
    if len(pts) < 20:
        return None
    dt = sorted(p[3] for p in pts)[len(pts) // 2]
    # least squares for [a, b] in v1 = a v0 + b u
    s_vv = sum(p[0] * p[0] for p in pts)
    s_vu = sum(p[0] * p[1] for p in pts)
    s_uu = sum(p[1] * p[1] for p in pts)
    s_yv = sum(p[2] * p[0] for p in pts)
    s_yu = sum(p[2] * p[1] for p in pts)
    det = s_vv * s_uu - s_vu * s_vu
    if abs(det) < 1e-12:
        return None
    a = (s_yv * s_uu - s_yu * s_vu) / det
    b = (s_vv * s_yu - s_vu * s_yv) / det
    if not (0.0 < a < 1.0) or b == 0.0:
        return {"samples": len(pts), "a": a, "b": b, "why": "no first-order fit (a outside 0..1)"}
    tau = -dt / math.log(a)
    gain = b / (1.0 - a)
    resid = [p[2] - (a * p[0] + b * p[1]) for p in pts]
    rms = math.sqrt(sum(r * r for r in resid) / len(resid))
    return {"samples": len(pts), "dt_s": round(dt, 4), "K_rps_per_duty": round(gain, 2), "tau_s": round(tau, 4),
            "fit_rms_rps": round(rms, 3)}


def suggest(model: dict, lam: float | None) -> dict:
    gain, tau = model["K_rps_per_duty"], model["tau_s"]
    lam = max(tau, 0.3) if lam is None else lam
    kp = tau / (abs(gain) * lam)
    return {"lambda_s": round(lam, 3), "kp": round(kp, 5), "ki": round(kp / tau, 5)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", type=Path, help="a run folder or its run.jsonl")
    ap.add_argument("--axis", choices=("L", "R"), default=None, help="the wheel (default: the record's request)")
    ap.add_argument("--cpr", type=int, default=4096, help="MT counts per motor shaft turn (vehicle.yaml: 4096)")
    ap.add_argument("--lam", type=float, default=None, help="closed-loop time constant, s")
    a = ap.parse_args(argv)
    if a.cpr < 1:
        ap.error("--cpr: a positive whole number")
    if a.lam is not None and not (math.isfinite(a.lam) and a.lam > 0):
        ap.error("--lam: a positive number of seconds")
    axis_name = a.axis
    if axis_name is None:
        f = a.run / "run.jsonl" if a.run.is_dir() else a.run
        first = json.loads(f.read_text().splitlines()[0])
        axis_name = (first.get("msg") or {}).get("axis", "L")
    rows = load(a.run, 0 if axis_name == "L" else 1)
    model = fit(rows, a.cpr)
    out = {"axis": axis_name, "states": len(rows), "model": model}
    if model and "K_rps_per_duty" in model:
        out["suggest"] = suggest(model, a.lam)
    print(json.dumps(out, indent=1))
    return 0 if model and "K_rps_per_duty" in model else 1


if __name__ == "__main__":
    sys.exit(main())
