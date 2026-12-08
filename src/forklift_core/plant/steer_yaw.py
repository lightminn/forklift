"""The steering's straight-ahead angle, rolling backlash and curvature table from the D435i yaw rate (steering plan
2026-12-09 section 3, lead-approved).

Inputs are the teleop bridge record (``state`` rows: ``host_ns``, ``steering_rad`` = the KTH mechanism angle q,
``wheel_count_left``) and an ``imu_record/1`` file (``imu`` rows) taken at the same time on the same Jetson, so both
carry the host monotonic clock. The IMU's own ``host_ns`` is the callback time (a few ms of USB delay); every value
here is a mean over seconds, so it needs no device-clock fit.

- Still windows (wheels and steering standing at least ``STILL_MIN_S``): the gyro bias at each (interpolated between
  them over time) and the body-up axis from gravity (``imu_mount.up_from_gravity``).
- Steady segments (the left wheel rolling, q within ``Q_BAND_RAD`` for at least ``SEG_MIN_S``): the yaw change
  ``dpsi`` (bias-free gyro on the up axis) and the left wheel's distance ``ds_L``; the curvature about the rear axle's
  middle is ``dpsi / (ds_L + track * dpsi / 2)`` (left turn +; the left wheel is the inner one then).
- Each segment's approach: whether the steering came to it from a larger q ("above") or a smaller one ("below").
  The backlash puts the wheels behind the KTH, so the two approaches give two curves.
- q0: per approach, the q where the curvature crosses 0 (linear between the nearest points either side, no slope
  assumed); their mean is q0 and their difference the rolling backlash ``b_roll``.
- The proposed ``steering_map`` table: the measured points (each angle's two approaches averaged, the straight
  cluster replaced by (q0, 0)) inside the file's end points, which stay where they are (they make the firmware limits
  and the calibration id); the ends' curvature continues the last measured slope and is made symmetric (the smaller
  of the two). Nothing is written: the operator copies it after reading the report.

Only the left wheel is read (the right MT reads wrongly since 2026-12-08).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass

import numpy as np

from forklift_core.sensors.imu_mount import up_from_gravity

STILL_MIN_S = 10.0  # a still window: no left count and q within STILL_Q_RAD for this long
STILL_Q_RAD = 0.003
Q_BAND_RAD = 0.005  # a steady segment's q stays this close to its mean
SEG_MIN_S = 3.0
V_MIN_MPS = 0.05  # the left wheel at least this fast (over SPEED_WINDOW_S) counts as rolling
SPEED_WINDOW_S = 0.2
APPROACH_RAD = 0.02  # the approach is read from the last q at least this far from the segment's
APPROACH_LOOKBACK_S = 60.0  # longer than the 20 s standstill before each run
CLUSTER_RAD = 0.03  # segments whose q are this close form one table point
STRAIGHT_RAD = 0.06  # the cluster round q = 0 is the straight one, replaced by (q0, 0)


@dataclass(frozen=True)
class StateSeries:
    t_ns: np.ndarray
    q: np.ndarray
    count_l: np.ndarray
    boot: np.ndarray


@dataclass(frozen=True)
class ImuSeries:
    gyro_t_ns: np.ndarray
    gyro: np.ndarray  # N x 3 rad/s, SDK axes
    accel_t_ns: np.ndarray
    accel: np.ndarray  # M x 3 m/s^2


def load_state(path) -> StateSeries:
    t, q, c, b = [], [], [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if '"t": "state"' not in line:
                continue
            r = json.loads(line)
            if r.get("t") != "state" or r.get("steering_rad") is None:
                continue
            qv = float(r["steering_rad"])
            if not math.isfinite(qv):
                continue
            t.append(int(r["host_ns"]))
            q.append(qv)
            c.append(int(r["wheel_count_left"]))
            b.append(int(r["boot_id"]))
    if len(t) < 2:
        raise ValueError(f"{path}: fewer than two state rows with a steering angle")
    o = np.argsort(np.asarray(t), kind="stable")
    return StateSeries(*(np.asarray(x)[o] for x in (t, q, c, b)))


def load_imu(path) -> ImuSeries:
    g, a = [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if '"t": "imu"' not in line:
                continue
            r = json.loads(line)
            row = (int(r["host_ns"]), float(r["x"]), float(r["y"]), float(r["z"]))
            (g if r.get("s") == "g" else a if r.get("s") == "a" else []).append(row)
    if len(g) < 2 or len(a) < 2:
        raise ValueError(f"{path}: needs gyro and accel samples ({len(g)}, {len(a)})")
    g, a = np.asarray(sorted(g)), np.asarray(sorted(a))
    return ImuSeries(g[:, 0].astype(np.int64), g[:, 1:], a[:, 0].astype(np.int64), a[:, 1:])


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """[start, end) index runs where mask is True."""
    d = np.diff(np.concatenate(([0], mask.astype(np.int8), [0])))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def left_speed(st: StateSeries, metres_per_count: float) -> np.ndarray:
    """The left wheel's speed (m/s) at each state row over the SPEED_WINDOW_S before it (0 across a board restart)."""
    j = np.searchsorted(st.t_ns, st.t_ns - int(SPEED_WINDOW_S * 1e9))
    dt = (st.t_ns - st.t_ns[j]) / 1e9
    v = np.where(dt > 0, (st.count_l - st.count_l[j]) * metres_per_count / np.where(dt > 0, dt, 1.0), 0.0)
    return np.where(st.boot == st.boot[j], v, 0.0)


def still_windows(st: StateSeries, v: np.ndarray) -> list[tuple[int, int]]:
    """Host-ns spans where the left count and q stand for at least STILL_MIN_S."""
    out = []
    for a, b in _runs(np.abs(v) == 0.0):
        i = a
        while i < b:  # split where q drifts: a steering move inside a standstill is not still
            j = i
            while j < b and abs(st.q[j] - st.q[i]) <= STILL_Q_RAD and st.count_l[j] == st.count_l[i]:
                j += 1
            if (st.t_ns[j - 1] - st.t_ns[i]) / 1e9 >= STILL_MIN_S:
                out.append((int(st.t_ns[i]), int(st.t_ns[j - 1])))
            i = max(j, i + 1)
    return out


def _within(t: np.ndarray, span) -> np.ndarray:
    return (t >= span[0]) & (t <= span[1])


def bias_and_up(imu: ImuSeries, windows) -> tuple[list[dict], np.ndarray]:
    """Each still window's gyro bias (centre time, vector) and the body-up axis (mean of the windows' gravity axes)."""
    if not windows:
        raise ValueError(f"no still window (wheels and steering standing {STILL_MIN_S:.0f} s): no bias")
    biases, ups = [], []
    for w in windows:
        g = imu.gyro[_within(imu.gyro_t_ns, w)]
        a = imu.accel[_within(imu.accel_t_ns, w)]
        if len(g) < 10 or len(a) < 10:
            continue
        ups.append(up_from_gravity(a))
        biases.append({"t_ns": (w[0] + w[1]) // 2, "bias": g.mean(axis=0), "span_ns": w})
    if not biases:
        raise ValueError("no still window has IMU samples: were the two records taken together?")
    up = np.mean(ups, axis=0)
    return biases, up / np.linalg.norm(up)


def bias_at(biases: list[dict], t_ns: np.ndarray) -> np.ndarray:
    """The bias at each time, linear between still windows (held flat before the first and after the last)."""
    tc = np.asarray([b["t_ns"] for b in biases], float)
    bv = np.asarray([b["bias"] for b in biases])
    return np.column_stack([np.interp(np.asarray(t_ns, float), tc, bv[:, k]) for k in range(3)])


def steady_segments(st: StateSeries, v: np.ndarray) -> list[tuple[int, int]]:
    """[start, end) state-index runs: rolling forward, one board, q within Q_BAND_RAD of the run's first, SEG_MIN_S."""
    out = []
    for a, b in _runs(v >= V_MIN_MPS):
        i = a
        while i < b:
            j = i + 1
            while j < b and st.boot[j] == st.boot[i] and abs(st.q[j] - st.q[i]) <= Q_BAND_RAD:
                j += 1
            if (st.t_ns[j - 1] - st.t_ns[i]) / 1e9 >= SEG_MIN_S:
                out.append((i, j))
            i = j
    return out


def approach(st: StateSeries, i0: int, q_seg: float) -> str:
    """'above' if the steering last stood more than APPROACH_RAD above q_seg before the segment, 'below' if under it."""
    lo = np.searchsorted(st.t_ns, st.t_ns[i0] - int(APPROACH_LOOKBACK_S * 1e9))
    far = np.flatnonzero(np.abs(st.q[lo:i0] - q_seg) > APPROACH_RAD)
    if len(far) == 0:
        return "unknown"
    return "above" if st.q[lo + far[-1]] > q_seg else "below"


def segment_rows(st: StateSeries, imu: ImuSeries, biases, up, *, metres_per_count: float, track_m: float,
                 distance_scale: float = 1.0) -> list[dict]:
    v = left_speed(st, metres_per_count)
    rows = []
    for i, j in steady_segments(st, v):
        t0, t1 = int(st.t_ns[i]), int(st.t_ns[j - 1])
        m = _within(imu.gyro_t_ns, (t0, t1))
        if m.sum() < 10:
            continue
        tg = imu.gyro_t_ns[m]
        rate = ((imu.gyro[m] - bias_at(biases, tg)) @ up)
        dpsi = float(np.trapezoid(rate, tg / 1e9)) if hasattr(np, "trapezoid") else float(np.trapz(rate, tg / 1e9))
        ds_l = float(st.count_l[j - 1] - st.count_l[i]) * metres_per_count * distance_scale
        ds_c = ds_l + track_m * dpsi / 2
        q_seg = float(st.q[i:j].mean())
        rows.append({"t0_ns": t0, "t1_ns": t1, "duration_s": (t1 - t0) / 1e9, "q_rad": q_seg,
                     "q_spread_rad": float(np.ptp(st.q[i:j])), "approach": approach(st, i, q_seg),
                     "ds_left_m": ds_l, "ds_centre_m": ds_c, "dpsi_rad": dpsi,
                     "speed_mps": ds_c / ((t1 - t0) / 1e9), "kappa_inv_m": dpsi / ds_c if ds_c > 0 else math.nan})
    return rows


def zero_crossing(points: list[tuple[float, float]]) -> float | None:
    """The q where kappa crosses 0: linear between the nearest points either side (None without both sides)."""
    neg = [p for p in points if p[1] < 0]
    pos = [p for p in points if p[1] >= 0]
    if not neg or not pos:
        return None
    a = max(neg, key=lambda p: p[1])  # the negative point nearest 0
    b = min(pos, key=lambda p: p[1])
    if b[1] == a[1]:
        return (a[0] + b[0]) / 2
    return a[0] + (0.0 - a[1]) * (b[0] - a[0]) / (b[1] - a[1])


def _clusters(rows: list[dict]) -> list[list[dict]]:
    out: list[list[dict]] = []
    for r in sorted(rows, key=lambda r: r["q_rad"]):
        if out and r["q_rad"] - out[-1][-1]["q_rad"] <= CLUSTER_RAD:
            out[-1].append(r)
        else:
            out.append([r])
    return out


def fit(rows: list[dict], *, end_q: tuple[float, float]) -> dict:
    """q0 per approach and their mean, the rolling backlash, the per-angle half difference of the two approaches and
    the proposed table (strictly increasing, end points at ``end_q``, symmetric end curvature)."""
    ok = [r for r in rows if math.isfinite(r["kappa_inv_m"])]
    q0 = {a: zero_crossing([(r["q_rad"], r["kappa_inv_m"]) for r in ok if r["approach"] == a])
          for a in ("above", "below")}
    found = [v for v in q0.values() if v is not None]
    problems = []
    if not found:
        problems.append("no approach has points on both sides of kappa 0: q0 not found")
    q0_mean = float(np.mean(found)) if found else None
    b_roll = None if None in q0.values() else q0["below"] - q0["above"]
    points, residual = [], []
    for cl in _clusters(ok):
        q = float(np.mean([r["q_rad"] for r in cl]))
        by = {a: [r["kappa_inv_m"] for r in cl if r["approach"] == a] for a in ("above", "below")}
        means = [float(np.mean(v)) for v in by.values() if v]
        k = float(np.mean(means))
        if by["above"] and by["below"]:
            residual.append({"q_rad": q, "half_difference_inv_m": abs(np.mean(by["above"]) - np.mean(by["below"])) / 2})
        if abs(q) <= STRAIGHT_RAD and q0_mean is not None:
            continue  # the straight cluster: (q0, 0) instead
        points.append((q, k))
    if q0_mean is not None:
        points.append((q0_mean, 0.0))
    points.sort()
    table = None
    lo, hi = end_q
    beyond = [q for q, _k in points if not lo < q < hi]
    if beyond:
        problems.append(f"measured angles {[round(q, 3) for q in beyond]} lie outside the steering map's ends "
                        f"({lo:.4f}, {hi:.4f}): the table keeps its ends, so these cannot go in")
    if len(points) >= 2:
        (qa, ka), (qb, kb) = points[0], points[1]
        k_lo = ka + (lo - qa) * (kb - ka) / (qb - qa)
        (qa, ka), (qb, kb) = points[-2], points[-1]
        k_hi = kb + (hi - qb) * (kb - ka) / (qb - qa)
        k_end = min(-k_lo, k_hi)
        table = [(lo, -k_end), *points, (hi, k_end)]
        qs, ks = np.asarray(table).T
        if not (np.all(np.diff(qs) > 0) and np.all(np.diff(ks) > 0)):
            problems.append("the proposed table is not strictly increasing in q and kappa: not usable as is")
    else:
        problems.append("fewer than two measured points: no table")
    return {"q0_rad": q0_mean, "q0_by_approach_rad": q0, "b_roll_rad": b_roll, "kappa_residual": residual,
            "points": points, "table": table, "problems": problems}


def table_yaml(table) -> str:
    return "points: [" + ", ".join(f"[{q:.5f}, {k:.5f}]" for q, k in table) + "]"


__all__ = ["ImuSeries", "StateSeries", "bias_and_up", "bias_at", "fit", "left_speed", "load_imu", "load_state",
           "segment_rows", "still_windows", "table_yaml", "zero_crossing"]
