"""The steering's straight-ahead angle, rolling backlash and curvature table from the D435i yaw rate (steering plan
2026-12-09 section 3, lead-approved).

Inputs are the teleop console record (``state`` rows: ``host_ns``, ``steering_rad`` = the KTH mechanism angle q,
``wheel_count_left``, ``boot_id``) and an ``imu_record/1`` file (``imu`` rows) taken at the same time on the same
Jetson, so both carry the host monotonic clock (their headers' ``host_boot_id`` must match). The IMU's own ``host_ns``
is the callback time (a few ms of USB delay); every value here is a mean over seconds, so it needs no device-clock
fit. A record copied while it is written may end in a cut line: that last line alone is dropped.

- Still windows (wheels and steering standing at least ``STILL_MIN_S``, no STATE gap over ``STILL_GAP_S``, the IMU
  covering it): the gyro bias at each (linear between them) and the body-up axis from gravity
  (``imu_mount.up_from_gravity``).
- Steady segments (the left wheel rolling forward, q within ``Q_BAND_RAD``, no STATE gap over ``SEG_GAP_S``, at
  least ``SEG_MIN_S``): the yaw change ``dpsi`` (bias-free gyro on the up axis) and the left wheel's distance
  ``ds_L``; the curvature about the rear axle's middle is ``dpsi / (ds_L + track * dpsi / 2)`` (left turn +; the left
  wheel is the inner one then). A segment is used only with the gyro covering it without a gap over ``SEG_GAP_S`` and
  a still window on both sides within ``BIAS_REACH_S`` (no bias held flat past the last window); others are listed
  as skipped with the reason, never dropped silently.
- Each segment's approach: whether the steering came to it from a larger q ("above") or a smaller one ("below").
  The backlash puts the wheels behind the KTH, so the two approaches give two curves.
- q0: per approach, the repeats at one angle are averaged first (clusters of ``CLUSTER_RAD``), then the q where the
  curvature crosses 0 is read linearly between the nearest clusters either side. q0 is proposed only when both
  approaches give one; their difference is the rolling backlash ``b_roll``.
- The proposed ``steering_map`` table: the measured angles (both approaches averaged, the straight cluster replaced
  by (q0, 0)) inside the file's end points, which stay where they are (they make the firmware limits and the
  calibration id); the ends' curvature continues the last measured slope and is made symmetric (the smaller of the
  two). Nothing is written: the operator copies it after reading the report.
- ``drives``: each continuous forward roll from standing to standing with its left-wheel distance, for the tape check
  (3 m straight) -- the tape over that distance is the ``distance_scale``.

Only the left wheel is read (the right MT reads wrongly since 2026-12-08).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass

import numpy as np

from forklift_core.sensors import gyro_yaw

_LEFT_COUNT_LOST = {"ENCODER_JUMP_L", "ENCODER_GAP"}  # fault_flags names in the console record's state rows
STILL_MIN_S = 10.0  # a still window: no left count and q within STILL_Q_RAD for this long
STILL_Q_RAD = 0.003
STILL_GAP_S = 0.5  # STATE rows (100 Hz) or IMU samples further apart than this break a still window
Q_BAND_RAD = 0.005  # a steady segment's q stays this close to its first
SEG_MIN_S = 3.0
SEG_GAP_S = 0.1  # STATE rows or gyro samples further apart than this break / refuse a segment
BIAS_REACH_S = 120.0  # a segment needs a still window ending and one starting this close before and after it
V_MIN_MPS = 0.05  # the left wheel at least this fast (over SPEED_WINDOW_S) counts as rolling
SPEED_WINDOW_S = 0.2
APPROACH_RAD = 0.02  # the approach is read from the last q at least this far (1.1 deg) from the segment's
APPROACH_LOOKBACK_S = 60.0  # longer than the 20 s standstill before each run
CLUSTER_RAD = 0.03  # segments whose q are this close are one angle
STRAIGHT_RAD = 0.06  # the cluster round q = 0 is the straight one, replaced by (q0, 0)


@dataclass(frozen=True)
class StateSeries:
    t_ns: np.ndarray
    q: np.ndarray
    count_l: np.ndarray
    boot: np.ndarray
    host_boot: str | None = None
    # the STATE carries the left encoder's jump bit or the shared gap bit: the firmware dropped an increment there
    # (DEGRADE drives on), so a segment over it has a short distance (Codex yaw r4 P2-2); None: not recorded
    enc_bad: np.ndarray | None = None


@dataclass(frozen=True)
class ImuSeries:
    gyro_t_ns: np.ndarray
    gyro: np.ndarray  # N x 3 rad/s, SDK axes
    accel_t_ns: np.ndarray
    accel: np.ndarray  # M x 3 m/s^2
    host_boot: str | None = None


def _rows(path):
    """The record's rows; a cut last line (a copy taken while the file grows) is dropped, a bad line before it is not."""
    with open(path, encoding="utf-8") as fh:
        lines = fh.readlines()
    for k, line in enumerate(lines):
        if not line.strip():
            continue
        try:
            yield json.loads(line)
        except json.JSONDecodeError:
            if k == len(lines) - 1 and not line.endswith("\n"):
                return
            raise ValueError(f"{path}: line {k + 1} is not JSON") from None


def load_state(path) -> StateSeries:
    t, q, c, b, bad, host_boot = [], [], [], [], [], None
    for r in _rows(path):
        if r.get("t") == "header":
            host_boot = host_boot or r.get("host_boot_id")
        if r.get("t") != "state" or r.get("steering_rad") is None:
            continue
        qv = float(r["steering_rad"])
        if not math.isfinite(qv):
            continue
        t.append(int(r["host_ns"]))
        q.append(qv)
        c.append(int(r["wheel_count_left"]))
        b.append(int(r["boot_id"]))
        bad.append(bool(set(r.get("fault_flags") or ()) & _LEFT_COUNT_LOST))
    if len(t) < 2:
        raise ValueError(f"{path}: fewer than two state rows with a steering angle")
    o = np.argsort(np.asarray(t), kind="stable")
    return StateSeries(*(np.asarray(x)[o] for x in (t, q, c, b)), host_boot=host_boot, enc_bad=np.asarray(bad)[o])


def load_imu(path) -> ImuSeries:
    g, a, host_boot = [], [], None
    for r in _rows(path):
        if r.get("t") == "header":
            host_boot = host_boot or r.get("host_boot_id")
        if r.get("t") != "imu" or r.get("s") not in ("g", "a"):
            continue
        (g if r["s"] == "g" else a).append((int(r["host_ns"]), float(r["x"]), float(r["y"]), float(r["z"])))
    if len(g) < 2 or len(a) < 2:
        raise ValueError(f"{path}: needs gyro and accel samples ({len(g)}, {len(a)})")
    g, a = np.asarray(sorted(g)), np.asarray(sorted(a))
    return ImuSeries(g[:, 0].astype(np.int64), g[:, 1:], a[:, 0].astype(np.int64), a[:, 1:], host_boot=host_boot)


def check_together(st: StateSeries, imu: ImuSeries) -> None:
    """The two records share one host clock: the same host boot (when both name it) and overlapping times."""
    if st.host_boot and imu.host_boot and st.host_boot != imu.host_boot:
        raise ValueError(f"different host boots ({st.host_boot} / {imu.host_boot}): not one clock")
    if imu.gyro_t_ns[-1] < st.t_ns[0] or imu.gyro_t_ns[0] > st.t_ns[-1]:
        raise ValueError("the IMU record does not overlap the console record in time")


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
    """Host-ns spans where the left count and q stand for at least STILL_MIN_S without a STATE gap."""
    out = []
    for a, b in _runs(np.abs(v) == 0.0):
        i = a
        while i < b:
            j = i + 1
            while (j < b and abs(st.q[j] - st.q[i]) <= STILL_Q_RAD and st.count_l[j] == st.count_l[i]
                   and st.boot[j] == st.boot[i] and st.t_ns[j] - st.t_ns[j - 1] <= STILL_GAP_S * 1e9):
                j += 1
            if (st.t_ns[j - 1] - st.t_ns[i]) / 1e9 >= STILL_MIN_S:
                out.append((int(st.t_ns[i]), int(st.t_ns[j - 1])))
            i = j
    return out


_within = gyro_yaw.within
_covers = gyro_yaw.covers
bias_at = gyro_yaw.bias_at


def bias_and_up(imu: ImuSeries, windows) -> tuple[list[dict], np.ndarray]:
    """Each still window's gyro bias (centre time, vector) and the body-up axis (mean of the windows' gravity axes).
    A window the IMU does not cover is left out; each is cut to the span both IMU streams cover first (the console
    record runs past the IMU record's end or starts before it, Codex yaw r2 P2-4). The calculation is
    ``forklift_core.sensors.gyro_yaw``, shared with the real odometry."""
    return gyro_yaw.bias_and_up(imu.gyro_t_ns, imu.gyro, imu.accel_t_ns, imu.accel, windows,
                                min_s=STILL_MIN_S, gap_s=STILL_GAP_S)


TURN_MIN_RAD = 1.5 * math.pi  # a yaw between two still windows past this is reported as a turn (the circle check)


def turns(imu: ImuSeries, biases, up) -> list[dict]:
    """The yaw over the whole span between each two neighbouring still windows (wheels moving or not, every speed),
    where it passes TURN_MIN_RAD: the field sheet's circle check compares it with 2 pi for the gyro's scale -- the
    segments' dpsi leave out the start and the stop (Codex yaw r5 P2-3). A span with a gyro gap over SEG_GAP_S is left
    out."""
    out = []
    for a, b in zip(biases, biases[1:]):
        t0, t1 = int(a["span_ns"][1]), int(b["span_ns"][0])
        if t1 <= t0:
            continue
        dpsi = gyro_yaw.yaw_change(imu.gyro_t_ns, imu.gyro, biases, up, t0, t1, gap_s=SEG_GAP_S)
        if dpsi is not None and abs(dpsi) >= TURN_MIN_RAD:
            out.append({"t0_ns": t0, "t1_ns": t1, "dpsi_rad": dpsi, "dpsi_deg": math.degrees(dpsi)})
    return out


def steady_segments(st: StateSeries, v: np.ndarray) -> list[tuple[int, int]]:
    """[start, end) state-index runs: rolling forward, one board, q within Q_BAND_RAD of the run's first, no STATE
    gap over SEG_GAP_S, at least SEG_MIN_S."""
    out = []
    for a, b in _runs(v >= V_MIN_MPS):
        i = a
        while i < b:
            j = i + 1
            while (j < b and st.boot[j] == st.boot[i] and abs(st.q[j] - st.q[i]) <= Q_BAND_RAD
                   and st.t_ns[j] - st.t_ns[j - 1] <= SEG_GAP_S * 1e9):
                j += 1
            if (st.t_ns[j - 1] - st.t_ns[i]) / 1e9 >= SEG_MIN_S:
                out.append((i, j))
            i = j
    return out


def drives(st: StateSeries, v: np.ndarray, metres_per_count: float) -> list[dict]:
    """Each forward roll from standing to standing: its left-wheel distance (the tape check's encoder side)."""
    out = []
    for a, b in _runs(np.abs(v) > 0.0):
        i0, i1 = max(a - 1, 0), min(b, len(st.t_ns) - 1)
        if st.boot[i0] != st.boot[i1]:
            continue
        ds = float(st.count_l[i1] - st.count_l[i0]) * metres_per_count
        # a roll over a state row with a dropped left increment reads short: kept for the record, flagged so the tape
        # check leaves it out of the distance scale (Codex yaw r5 P2-1)
        lost = st.enc_bad is not None and bool(st.enc_bad[i0:i1 + 1].any())
        out.append({"t0_ns": int(st.t_ns[i0]), "t1_ns": int(st.t_ns[i1]), "ds_left_m": ds,
                    "q_mean_rad": float(st.q[i0:i1 + 1].mean()), "left_counts_lost": lost})
    return out


def approach(st: StateSeries, i0: int, q_seg: float) -> str:
    """'above' if the steering last stood more than APPROACH_RAD above q_seg before the segment, 'below' if under it."""
    lo = np.searchsorted(st.t_ns, st.t_ns[i0] - int(APPROACH_LOOKBACK_S * 1e9))
    far = np.flatnonzero(np.abs(st.q[lo:i0] - q_seg) > APPROACH_RAD)
    if len(far) == 0:
        return "unknown"
    return "above" if st.q[lo + far[-1]] > q_seg else "below"


def segment_rows(st: StateSeries, imu: ImuSeries, biases, up, *, metres_per_count: float, track_m: float,
                 distance_scale: float = 1.0) -> tuple[list[dict], list[dict]]:
    """(used segments, skipped segments with the reason)."""
    v = left_speed(st, metres_per_count)
    ends = [b["span_ns"] for b in biases]
    reach = int(BIAS_REACH_S * 1e9)
    rows, skipped = [], []
    for i, j in steady_segments(st, v):
        t0, t1 = int(st.t_ns[i]), int(st.t_ns[j - 1])
        q_seg = float(st.q[i:j].mean())
        base = {"t0_ns": t0, "t1_ns": t1, "q_rad": q_seg}
        # covered: a sample at or before t0 and at or after t1 and no step over SEG_GAP_S between them -- the end
        # rates are interpolated only across such a step (Codex yaw r3 P2-2); the yaw over exactly [t0, t1], the
        # wheel distance's own ends (Codex yaw r2 P2-5)
        if st.enc_bad is not None and bool(st.enc_bad[i:j].any()):
            skipped.append({**base, "reason": "the left encoder dropped counts in the segment (ENCODER_JUMP_L/GAP)"})
            continue
        bias_ok = any(t0 - reach <= e <= t0 for _s, e in ends) and any(t1 <= s <= t1 + reach for s, _e in ends)
        dpsi = gyro_yaw.yaw_change(imu.gyro_t_ns, imu.gyro, biases, up, t0, t1, gap_s=SEG_GAP_S)
        if dpsi is None:
            skipped.append({**base, "reason": "the gyro does not cover the segment"})
            continue
        if not bias_ok:
            skipped.append({**base, "reason": f"no still window within {BIAS_REACH_S:.0f} s on both sides (bias)"})
            continue
        ds_l = float(st.count_l[j - 1] - st.count_l[i]) * metres_per_count * distance_scale
        ds_c = ds_l + track_m * dpsi / 2
        rows.append({**base, "duration_s": (t1 - t0) / 1e9, "q_spread_rad": float(np.ptp(st.q[i:j])),
                     "approach": approach(st, i, q_seg), "ds_left_m": ds_l, "ds_centre_m": ds_c, "dpsi_rad": dpsi,
                     "speed_mps": ds_c / ((t1 - t0) / 1e9), "kappa_inv_m": dpsi / ds_c if ds_c > 0 else math.nan})
    return rows, skipped


def zero_crossing(points: list[tuple[float, float]]) -> float | None:
    """The q where kappa crosses 0: linear between the two neighbours in q order whose kappa changes sign (Codex yaw
    r4 P2-3: not the two points nearest kappa 0, which need not be neighbours). None without exactly one such pair
    (none, or the curve crossing more than once -- no q0 is proposed) or with the pair at one q."""
    pts = sorted(points)
    nz = [k for k, p in enumerate(pts) if p[1] != 0.0]
    # a point at exactly 0 is a touch unless the nonzero neighbours either side differ in sign (Codex yaw r5 P2-2)
    pairs = [(i, j) for i, j in zip(nz, nz[1:]) if (pts[i][1] < 0) != (pts[j][1] < 0)]
    if len(pairs) != 1:
        return None
    i, j = pairs[0]
    a, b = pts[i], pts[j]
    zeros = [p[0] for p in pts[i + 1:j]]  # all exactly 0 between them
    if zeros:
        return float(np.mean(zeros))
    if abs(b[0] - a[0]) < 1e-9:
        return None
    return a[0] + (0.0 - a[1]) * (b[0] - a[0]) / (b[1] - a[1])


def _clusters(rows: list[dict]) -> list[list[dict]]:
    out: list[list[dict]] = []
    for r in sorted(rows, key=lambda r: r["q_rad"]):
        if out and r["q_rad"] - out[-1][-1]["q_rad"] <= CLUSTER_RAD:
            out[-1].append(r)
        else:
            out.append([r])
    return out


def _cluster_means(rows: list[dict]) -> list[tuple[float, float]]:
    return [(float(np.mean([r["q_rad"] for r in cl])), float(np.mean([r["kappa_inv_m"] for r in cl])))
            for cl in _clusters(rows)]


def fit(rows: list[dict], *, end_q: tuple[float, float]) -> dict:
    """q0 per approach (repeats averaged first) and their mean, the rolling backlash, the per-angle half difference of
    the two approaches and the proposed table (strictly increasing, end points at ``end_q``, symmetric ends)."""
    ok = [r for r in rows if math.isfinite(r["kappa_inv_m"])]
    q0 = {a: zero_crossing(_cluster_means([r for r in ok if r["approach"] == a])) for a in ("above", "below")}
    problems = []
    for a, v in q0.items():
        if v is None:
            problems.append(f"no q0 from the '{a}' approach (it needs angles on both sides of kappa 0): q0 and the "
                            "backlash need both approaches")
    both = None not in q0.values()
    q0_mean = (q0["above"] + q0["below"]) / 2 if both else None
    b_roll = q0["below"] - q0["above"] if both else None
    points, residual = [], []
    for cl in _clusters(ok):
        q = float(np.mean([r["q_rad"] for r in cl]))
        by = {a: [r["kappa_inv_m"] for r in cl if r["approach"] == a] for a in ("above", "below")}
        means = [float(np.mean(v)) for v in by.values() if v] or [float(np.mean([r["kappa_inv_m"] for r in cl]))]
        if by["above"] and by["below"]:
            residual.append({"q_rad": q, "half_difference_inv_m": abs(np.mean(by["above"]) - np.mean(by["below"])) / 2})
        if abs(q) <= STRAIGHT_RAD and q0_mean is not None:
            continue  # the straight cluster: (q0, 0) instead
        points.append((q, float(np.mean(means))))
    if q0_mean is not None:
        points.append((q0_mean, 0.0))
    points.sort()
    lo, hi = end_q
    beyond = [q for q, _k in points if not lo < q < hi]
    if beyond:
        problems.append(f"measured angles {[round(q, 3) for q in beyond]} lie outside the steering map's ends "
                        f"({lo:.4f}, {hi:.4f}): the table keeps its ends, so these cannot go in")
    table = None
    if q0_mean is not None and len(points) >= 3:
        (qa, ka), (qb, kb) = points[0], points[1]
        k_lo = ka + (lo - qa) * (kb - ka) / (qb - qa)
        (qa, ka), (qb, kb) = points[-2], points[-1]
        k_hi = kb + (hi - qb) * (kb - ka) / (qb - qa)
        k_end = min(-k_lo, k_hi)
        table = [(lo, -k_end), *points, (hi, k_end)]
        qs, ks = np.asarray(table).T
        if not (np.all(np.diff(qs) > 0) and np.all(np.diff(ks) > 0)):
            problems.append("the proposed table is not strictly increasing in q and kappa: not usable as is")
    elif q0_mean is not None:
        problems.append("fewer than two measured angles besides the straight one: no table")
    return {"q0_rad": q0_mean, "q0_by_approach_rad": q0, "b_roll_rad": b_roll, "kappa_residual": residual,
            "points": points, "table": table, "problems": problems}


def table_yaml(table) -> str:
    return "points: [" + ", ".join(f"[{q:.5f}, {k:.5f}]" for q, k in table) + "]"


__all__ = ["ImuSeries", "StateSeries", "bias_and_up", "bias_at", "check_together", "drives", "fit", "left_speed",
           "load_imu", "load_state", "segment_rows", "still_windows", "table_yaml", "zero_crossing"]
