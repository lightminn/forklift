"""The gyro's scale from whole turns between standstills (gyro plan v5's G4, docs/plans/2026-10-21-gyro-heading-odometry.md
9; the scale measurement of docs/plans/2026-12-02-gyro-g4-measurement.md).

The record (``tools/imu_record.py``) holds: a standstill, a turn of N whole laps that ends on the start heading (a mark
on the floor or an edge on the table), a standstill, the next turn, ... and a standstill. For every turn the bias is the
mean of the standstills before and after it (the last / first ``bias_window_s``, ``trim_s`` away from the motion); the
bias-free rate is integrated over the turn (sample times from the device clock; a gap over ``gap_s`` refuses it) into a
rotation vector. The turns' vectors, each signed so the turn the operator wrote (counter-clockwise seen from above = up)
points up, give one axis; each turn's angle about it against 2 pi N (+ the end offset measured by tape, ``residual_deg``,
signed in the turn's direction) gives its scale. Turning both ways makes a residual bias cancel in the mean; the
``consistent`` flag compares the two directions against their alignment uncertainty. A standstill is ``min_still_s`` of
the smoothed bias-free rate under ``still_dps``; a shorter pause inside a turn (a re-grip) stays in the turn.

With an accelerometer the standstills give gravity's up. Two sign conventions are not known in advance and are
settled here against the table's nominal up (``--table-up``, IMU = optical frame: camera upright on a level table,
looking level -> (0, -1, 0)): whether the accelerometer reports specific force (``imu_mount.up_from_gravity``'s
assumption: at rest it reads up) or the gravity vector (it reads down; the 2026-10-23 desk record, camera orientation
not written down, reads 177 deg from the nominal), and whether the turns' axis -- gyro handedness times the operator's
directions -- points up. ``accel_reversed`` says which; the up used for each turn's sign check
(``imu_mount.spin_check``, independent of the turns' own axis) is gravity's up with that sign. ``fit_gyro_static.py
--turns`` takes ``accel_reversed`` for the on-truck mount angle.

    python tools/fit_gyro_turns.py record.jsonl --turns ccw:3,cw:3 [--residual-deg 0.4,-0.2] --out turns.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

STILL_DPS = 1.0  # smoothed |rate - start bias| under this is still (a hand turn runs at tens of deg/s)
MIN_STILL_S = 10.0  # a standstill lasts this long; a shorter pause stays inside its turn
SMOOTH_S = 0.5
TRIM_S = 1.0
BIAS_WINDOW_S = 20.0
ALIGN_SIGMA_DEG = 0.5  # the start and end headings set by hand against a mark: 1 sigma each
GAP_S = 0.05
RANGE_DPS = 1000.0
MAX_SCALE = 0.05  # gyro plan 9.2's acceptance band; one lap miscounted in 3 reads 0.25-0.33 off
TABLE_UP = (0.0, -1.0, 0.0)  # the IMU (optical) frame's up with the camera upright and level: y points down
CONVENTION_MAX_DEG = 30.0  # an up within this of the table's nominal (or of its opposite) settles a sign


def _angle_deg(u, v) -> float:
    return math.degrees(math.acos(float(np.clip(np.asarray(u) @ np.asarray(v), -1.0, 1.0))))


def _sign_against(up: np.ndarray, nominal: np.ndarray, what: str) -> bool:
    """True when ``up`` points opposite to the table's nominal up, False when along it; neither within
    ``CONVENTION_MAX_DEG`` refuses (the camera was not upright and level, or ``--table-up`` is wrong)."""
    angle = _angle_deg(up, nominal)
    if angle <= CONVENTION_MAX_DEG:
        return False
    if angle >= 180.0 - CONVENTION_MAX_DEG:
        return True
    raise ValueError(f"{what} is {angle:.1f} deg from the table's nominal up {nominal.tolist()}: neither along it nor "
                     f"opposite (within {CONVENTION_MAX_DEG} deg) -- was the camera upright and level, is --table-up "
                     f"right?")


def _integral(y: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Trapezoid rule over the first axis (numpy 1.26 on ws1 has no ``trapezoid``; ``trapz`` warns on numpy 2)."""
    dt = np.diff(t)
    return (0.5 * (y[1:] + y[:-1]) * (dt if y.ndim == 1 else dt[:, None])).sum(axis=0)


def parse_turns(text: str) -> list[tuple[bool, int]]:
    """``"ccw:3,cw:2"`` -> [(True, 3), (False, 2)]: the direction seen from above and whole laps."""
    out = []
    for part in text.split(","):
        way, _, laps = part.strip().partition(":")
        if way not in ("ccw", "cw") or not laps.isdigit() or int(laps) < 1:
            raise ValueError(f"a turn is ccw:N or cw:N with N whole laps >= 1, got {part!r}")
        out.append((way == "ccw", int(laps)))
    return out


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """[start, end) index runs where ``mask`` is True."""
    d = np.diff(np.concatenate(([0], mask.astype(np.int8), [0])))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1), strict=True))


def segments(t: np.ndarray, gyro: np.ndarray, *, still_dps: float = STILL_DPS, min_still_s: float = MIN_STILL_S,
             smooth_s: float = SMOOTH_S) -> tuple[list[tuple[int, int]], list[tuple[int, int]]]:
    """(standstills, turns) as [start, end) sample ranges. The start bias is the record's first second (it must start
    still); the motion measure is the 0.5 s moving mean of |rate - start bias|."""
    fs = 1.0 / float(np.median(np.diff(t)))
    b0 = gyro[t - t[0] < 1.0].mean(axis=0)
    size = np.degrees(np.linalg.norm(gyro - b0, axis=1))
    k = max(1, int(round(smooth_s * fs)))
    smooth = np.convolve(size, np.ones(k) / k, mode="same")
    stills = [(a, b) for a, b in _runs(smooth < still_dps) if t[b - 1] - t[a] >= min_still_s]
    if not stills or stills[0][0] > int(fs * 2.0):
        raise ValueError("the record does not start with a standstill")
    turns = [(a[1], b[0]) for a, b in zip(stills[:-1], stills[1:], strict=True)]
    return stills, turns


def _window(t, a, b, *, side: str, trim_s: float, window_s: float) -> np.ndarray:
    """Sample indices of a standstill's bias window: its last (``side="before"``) or first ``window_s``, ``trim_s``
    away from the motion."""
    if side == "before":
        hi = t[b - 1] - trim_s
        sel = (t >= max(t[a], hi - window_s)) & (t <= hi)
    else:
        lo = t[a] + trim_s
        sel = (t >= lo) & (t <= min(t[b - 1], lo + window_s))
    idx = np.flatnonzero(sel)
    if len(idx) < 10:
        raise ValueError(f"a standstill too short for its bias window ({t[b - 1] - t[a]:.1f} s)")
    return idx


def fit_turns(path, turns: list[tuple[bool, int]], *, residual_deg=None, align_sigma_deg: float = ALIGN_SIGMA_DEG,
              still_dps: float = STILL_DPS, min_still_s: float = MIN_STILL_S, trim_s: float = TRIM_S,
              bias_window_s: float = BIAS_WINDOW_S, gap_s: float = GAP_S, table_up=TABLE_UP,
              max_scale: float = MAX_SCALE) -> dict:
    from forklift_core.sensors.imu_mount import off_axis_rate, spin_check, up_from_gravity
    from forklift_core.sensors.imu_record import load_imu_arrays

    a = load_imu_arrays(path)
    try:
        from tools.fit_gyro_static import closure_problems
    except ImportError:  # run as a script: tools/ is the path
        from fit_gyro_static import closure_problems
    closure = closure_problems(a.footer, a.rows_after_footer)
    t, g = a.gyro_t_s, a.gyro
    residual = [0.0] * len(turns) if residual_deg is None else [float(r) for r in residual_deg]
    if len(residual) != len(turns):
        raise ValueError(f"{len(residual)} end offsets for {len(turns)} turns")
    stills, spans = segments(t, g, still_dps=still_dps, min_still_s=min_still_s)
    found = [[round(float(t[s]), 1), round(float(t[e - 1]), 1)] for s, e in spans]
    if len(spans) != len(turns):
        raise ValueError(f"{len(spans)} turn segment(s) found between standstills, {len(turns)} declared; turns at "
                         f"{found} s, standstills at {[[round(float(t[s]), 1), round(float(t[e - 1]), 1)] for s, e in stills]} s")
    up_g = None
    if len(a.accel):
        sel = np.zeros(len(a.accel_t_s), bool)
        for s, e in stills:
            sel |= (a.accel_t_s >= t[s] + trim_s) & (a.accel_t_s <= t[e - 1] - trim_s)
        idx = np.floor(a.accel_t_s[sel]).astype(int)
        means = np.array([a.accel[sel][idx == k].mean(axis=0) for k in np.unique(idx)])
        up_g = up_from_gravity(means)
    nominal = np.asarray(table_up, float) / np.linalg.norm(table_up)
    accel_reversed = None
    if up_g is not None:
        accel_reversed = _sign_against(up_g, nominal, "the standstills' gravity up")
        if accel_reversed:
            up_g = -up_g
    per, vectors = [], []
    for i, ((ccw, laps), (s, e)) in enumerate(zip(turns, spans, strict=True)):
        wb = _window(t, *stills[i], side="before", trim_s=trim_s, window_s=bias_window_s)
        wa = _window(t, *stills[i + 1], side="after", trim_s=trim_s, window_s=bias_window_s)
        b0, b1 = g[wb].mean(axis=0), g[wa].mean(axis=0)
        bias = (b0 + b1) / 2
        lo, hi = wb[-1], wa[0] + 1  # from the end of one bias window to the start of the next
        tt, w = t[lo:hi], g[lo:hi] - bias
        if np.max(np.diff(tt)) > gap_s:
            raise ValueError(f"turn {i + 1}: a {np.max(np.diff(tt)):.3f} s gap in the samples")
        if np.degrees(np.abs(g[lo:hi]).max()) > 0.95 * RANGE_DPS:
            raise ValueError(f"turn {i + 1}: the rate reaches the gyro's range")
        vec = _integral(w, tt)
        vectors.append(vec if ccw else -vec)
        rec = {"ccw": ccw, "laps": laps, "start_s": float(t[s]), "end_s": float(t[e - 1]),
               "bias_rad_s": bias.tolist(), "bias_change_rad_s": float(np.linalg.norm(b1 - b0)),
               "peak_dps": float(np.degrees(np.linalg.norm(w, axis=1).max())), "residual_deg": residual[i],
               "_w": w, "_t": tt, "_vec": vec, "_bias": bias}
        if up_g is not None:
            rec["sign_matches_operator"] = bool(spin_check(g[s:e], bias=bias, up_gravity=up_g,
                                                           operator_ccw=ccw)["sign_matches_operator"])
        per.append(rec)
    axis = np.sum(vectors, axis=0)
    axis /= np.linalg.norm(axis)
    turns_reversed = _sign_against(axis, nominal, "the turns' axis")
    sig_align = math.radians(align_sigma_deg)
    for i, rec in enumerate(per, 1):
        angle = float(_integral(rec["_w"] @ axis, rec["_t"]))
        true = 2 * math.pi * rec["laps"] + math.radians(rec["residual_deg"])
        rec["angle_deg"] = math.degrees(angle)
        rec["scale"] = abs(angle) / true - 1.0
        if abs(rec["scale"]) > max_scale:  # a lap miscounted (declared N, turned N +- 1) reads 1/N off on every turn
            raise ValueError(f"turn {i}: {abs(math.degrees(angle)) / 360.0:.2f} laps "
                             f"measured, {rec['laps']} declared (+ {rec['residual_deg']} deg): scale {rec['scale']:+.3f} "
                             f"past {max_scale} -- check the lap count")
        rec["scale_sigma"] = math.sqrt(2) * sig_align / (2 * math.pi * rec["laps"])
        rec["off_axis_rad_s"] = off_axis_rate(rec["_w"] + rec["_bias"], axis, bias=rec["_bias"])
        for k in ("_w", "_t", "_vec", "_bias"):
            del rec[k]
    # per direction: the mean scale and its alignment sigma; both directions present -> the mean of the two means (a
    # residual bias adds to one and takes from the other), and they must agree within 3 sigma of their difference
    ways = {}
    for c in (True, False):
        mine = [p for p in per if p["ccw"] is c]
        if mine:
            ways[c] = (float(np.mean([p["scale"] for p in mine])),
                       math.sqrt(sum(p["scale_sigma"] ** 2 for p in mine)) / len(mine))
    means = [m for m, _ in ways.values()]
    scale = float(np.mean(means))
    sigma = math.sqrt(sum(s ** 2 for _, s in ways.values())) / len(ways)
    consistent = True
    if len(ways) == 2:
        consistent = bool(abs(ways[True][0] - ways[False][0]) <= 3 * math.hypot(ways[True][1], ways[False][1]))
    return {"record": str(path), "turns": len(per), "scale": scale, "scale_sigma": sigma,
            "scale_by_direction": {("ccw" if c else "cw"): {"scale": m, "sigma": s} for c, (m, s) in ways.items()},
            "consistent": consistent,
            "align_sigma_deg": align_sigma_deg, "up_turns": axis.tolist(),
            "up_gravity": None if up_g is None else up_g.tolist(),
            "angle_turns_gravity_deg": None if up_g is None else _angle_deg(axis, up_g),
            "table_up": nominal.tolist(), "angle_turns_table_deg": _angle_deg(axis, nominal),
            "angle_gravity_table_deg": None if up_g is None else _angle_deg(up_g, nominal),
            "accel_reversed": accel_reversed, "turns_axis_reversed": turns_reversed,
            "per_turn": per, "standstills_s": [[float(t[s]), float(t[e - 1])] for s, e in stills],
            "time_source": a.time_source, "header": a.header,
            "closure_problems": closure, "closed": not closure,
            "settings": {"still_dps": still_dps, "min_still_s": min_still_s, "trim_s": trim_s,
                         "bias_window_s": bias_window_s, "gap_s": gap_s}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("record", type=Path)
    ap.add_argument("--turns", required=True, help="the turns in order, e.g. ccw:3,cw:3 (seen from above)")
    ap.add_argument("--residual-deg", help="each turn's (end offset - start offset) from the mark, in deg, positive in "
                                           "the turn's direction, comma-separated, e.g. --residual-deg=-0.2,0.4 "
                                           "(default 0)")
    ap.add_argument("--align-sigma-deg", type=float, default=ALIGN_SIGMA_DEG)
    ap.add_argument("--min-still-s", type=float, default=MIN_STILL_S)
    ap.add_argument("--still-dps", type=float, default=STILL_DPS)
    ap.add_argument("--table-up", default="0,-1,0",
                    help="the IMU frame's up during the record (default: camera upright and level on the table)")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    try:  # every failure, a mistyped argument or an unreadable record too, ends in the one word the procedure reads
        residual = None if not args.residual_deg else [float(v) for v in args.residual_deg.split(",")]
        out = fit_turns(args.record, parse_turns(args.turns), residual_deg=residual,
                        align_sigma_deg=args.align_sigma_deg, min_still_s=args.min_still_s, still_dps=args.still_dps,
                        table_up=[float(v) for v in args.table_up.split(",")])
    except (ValueError, OSError) as e:
        print(f"fit_gyro_turns: {e}", file=sys.stderr)
        print("REFUSED (take the turns again, once)", file=sys.stderr)
        return 1
    args.out.write_text(json.dumps(out, indent=1, allow_nan=False))
    try:  # the same acceptance the model fit applies (gyro plan 9.2), here at the table so a refusal can be re-taken
        from tools.fit_gyro_static import check_turns
    except ImportError:  # run as a script: tools/ is the path
        from fit_gyro_static import check_turns
    refused = check_turns(out, None)
    for p in out["per_turn"]:
        print(f"{'ccw' if p['ccw'] else 'cw '} {p['laps']} laps: {p['angle_deg']:+.2f} deg, scale {p['scale']:+.5f} "
              f"(1 sigma {p['scale_sigma']:.5f}), sign ok {p.get('sign_matches_operator')}", file=sys.stderr)
    print(f"scale {out['scale']:+.5f} +- {out['scale_sigma']:.5f}, consistent {out['consistent']}, axis vs gravity "
          f"{out['angle_turns_gravity_deg']} deg, accelerometer reversed {out['accel_reversed']}, turns' axis "
          f"reversed {out['turns_axis_reversed']}", file=sys.stderr)
    if refused:
        print("REFUSED (take the turns again, once): " + "; ".join(refused), file=sys.stderr)
        return 1
    print("ACCEPTED", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
