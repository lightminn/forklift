#!/usr/bin/env python3
"""The steering play learner run offline over a teleop console record and a D435i IMU record taken together, record
only (docs/plans/2026-12-11-play-learner-record-only.md; order sheet row 4a).

    steer_play_learn_replay.py --teleop teleop.jsonl --imu imu.jsonl [--vehicle config/real/vehicle.yaml]
                               [--distance-scale K] [--out learn.json]

The learner (``forklift_core.control.steering_play.SteeringPlayLearner``, built as the simulation builds it) is given
each STATE interval inside the IMU record's span (a part's own record: a retry in the same console session starts its
learner afresh): the console's armed, queued steering target and the motor-side KTH angle, the left wheel's distance
and the gyro's yaw over the interval turned through the truck's steering table. Nothing is commanded. Written beside
the learned per-side half-play is what taught it: the metres learned on an approach that did not come from at least
``CROSS_RAD`` on the other side (``uncrossed_m``) or that came the other way from the side the learner assigned
(``mismatch_m``), and each side's median gap before the cap. Whether the approaches crossed the whole play needs the
play measured on the floor (order sheet row 4, read from that record): ``--floor-play-rad``; without it the crossing is
``not_checked``. Exit 0 both sides complete with none of those, below the cap and (given the floor play) every approach
past it; 1 otherwise (written anyway); 2 a refused input.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from forklift_core.control.steering_play import STILL_M, SteeringPlayLearner
from forklift_core.plant import steer_yaw as sy
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD, load_real_vehicle
from forklift_core.sensors import gyro_yaw

ROOT = Path(__file__).resolve().parents[1]
OFFSET_BIN_NS = 10_000_000_000  # the receipt offset's floor read per 10 s of MCU time, then a line through the floors
STEP_GAP_NS = 50_000_000  # an MCU time step past this (a dropped or invalid STATE) breaks the window
REVERSAL_RAD = 0.005  # the motor's travel since its last reversal, with this hysteresis (KTH count 1.5 mrad)
# An approach counts only when the motor came at least this far from its last reversal (the order sheet's legs start
# at +-17 deg, 0.30 rad); with the floor play given, also at least that play plus CROSS_MARGIN_RAD (Codex impl review 2
# P2: the learner's capped halves cannot show a play larger than the approach by themselves).
CROSS_RAD = 0.25
CROSS_MARGIN_RAD = 0.03
LEFT_LOST = {"ENCODER_JUMP_L", "ENCODER_GAP"}
FATES = ("observed", "standing", "not_commanded", "state_gap", "lost_count", "gyro_gap", "no_bias", "outside_table")


def state_times(mcu_us: np.ndarray, host_ns: np.ndarray, boot: np.ndarray) -> np.ndarray:
    """Each STATE's host time from its MCU time: per boot, the least receipt offset (host - MCU) in each 10 s of MCU
    time, and a straight line through those floors (one bin: a constant). The console reads STATEs in batches under one
    receipt time (Codex 3.1b plan review 1 P1); the floor is the transport delay's, and the line follows the two clocks'
    drift while keeping the MCU's order and spacing (Codex impl review 1 P2: a moving window's minimum did not)."""
    mcu_ns = np.asarray(mcu_us, dtype=np.int64) * 1000
    off = np.asarray(host_ns, dtype=np.int64) - mcu_ns
    out = np.empty_like(mcu_ns)
    for b in np.unique(boot):
        idx = np.flatnonzero(boot == b)
        m, o = mcu_ns[idx], off[idx]
        k = (m - m.min()) // OFFSET_BIN_NS
        xs, ys = [], []
        for kk in np.unique(k):
            j = np.flatnonzero(k == kk)
            jj = j[np.argmin(o[j])]
            xs.append(float(m[jj]))
            ys.append(float(o[jj]))
        if len(xs) >= 2:
            slope, icpt = np.polyfit(np.asarray(xs) - xs[0], ys, 1)
        else:
            slope, icpt = 0.0, ys[0]
        line = icpt + slope * (m - xs[0])
        out[idx] = m + np.floor(line).astype(np.int64)
    return out


def record_breaks(mcu_us: np.ndarray, boot: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Per interval i -> i+1: a break in the record -- a boot change, an MCU time step over STEP_GAP_NS on the MCU's own
    clock (not the host-time line: Codex impl review 2 P2), or an invalid KTH angle at either end."""
    m = np.asarray(mcu_us, dtype=np.int64)
    gap = np.diff(m) * 1000 > STEP_GAP_NS
    return gap | (boot[1:] != boot[:-1]) | ~np.isfinite(q[:-1]) | ~np.isfinite(q[1:])


def trusted_windows(series, speed, lost_t_ns: np.ndarray) -> list:
    """``steer_yaw.still_windows`` on the rows with a valid angle, less every window that holds a row flagged with a
    lost left count (Codex impl review 2 P2: dropping those rows first let the rows around them join into one window
    over a stretch the counts did not see)."""
    lost_t_ns = np.asarray(lost_t_ns, dtype=np.int64)
    return [(a, b) for a, b in sy.still_windows(series, speed)
            if not np.any((lost_t_ns >= a) & (lost_t_ns <= b))]


def wheel_yaw(veh, ds: float, dpsi: float) -> float | None:
    """The yaw the learner's ``atan(L dpsi / ds)`` reads as the table's angle for the measured curvature: ds x
    tan(map.angle(dpsi / ds)) / L; None outside the table's curvature range."""
    if dpsi == 0.0:
        return 0.0
    q = veh.steering.angle(dpsi / ds)
    if q is None:
        return None
    return ds * math.tan(q) / veh.wheelbase_m


def load(teleop: Path):
    """(STATE arrays in (boot, MCU time) order, boots ordered by their first receipt; cycle commands; the header's
    host boot)."""
    st, cyc, host_boot = [], [], None
    for r in sy._rows(teleop):
        t = r.get("t")
        if t == "header":
            host_boot = host_boot or r.get("host_boot_id")
        elif t == "state":
            if r.get("mcu_time_us") is None or r.get("wheel_count_left") is None:
                continue
            q = r.get("steering_rad")
            q = float(q) if q is not None and math.isfinite(float(q)) else math.nan
            st.append((int(r["mcu_time_us"]), int(r["host_ns"]), int(r["boot_id"]), q, int(r["wheel_count_left"]),
                       bool(set(r.get("fault_flags") or ()) & LEFT_LOST)))
        elif t is None and "now_ns" in r:
            ap = (r.get("applied") or {}).get("steering_rad")
            cmd = float(ap[0]) if isinstance(ap, list) and ap and ap[0] is not None else None
            ok = bool(r.get("armed")) and r.get("port") == "queued" and cmd is not None
            cyc.append((int(r["now_ns"]), cmd if ok else None))
    if len(st) < 2:
        raise ValueError(f"{teleop}: fewer than two state rows")
    first = {}
    for s in st:
        first[s[2]] = min(first.get(s[2], s[1]), s[1])
    order = {b: n for n, b in enumerate(sorted(first, key=first.get))}
    st.sort(key=lambda x: (order[x[2]], x[0]))
    a = {k: np.array([s[i] for s in st]) for i, k in enumerate(("mcu", "host", "boot", "q", "count", "lost"))}
    cyc.sort(key=lambda x: x[0])
    return a, cyc, host_boot


def _sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Approach:
    """The motor's travel since its last reversal: ``direction`` (+1 rising, -1 falling, 0 unknown) and ``span``.
    ``reset`` after a break in the record: the next approach must be seen whole again."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.start = self.extreme = None
        self.direction = 0

    def push(self, q: float) -> None:
        if self.extreme is None:
            self.start = self.extreme = q
        elif self.direction == 0:
            self.direction = 1 if q > self.start + REVERSAL_RAD else -1 if q < self.start - REVERSAL_RAD else 0
            self.extreme = q
        elif self.direction * (q - self.extreme) > 0.0:
            self.extreme = q
        elif self.direction * (self.extreme - q) > REVERSAL_RAD:
            self.start, self.extreme, self.direction = self.extreme, q, -self.direction

    def span(self, q: float) -> float:
        return 0.0 if self.start is None or self.direction == 0 else abs(q - self.start)


def replay(teleop: Path, imu_path: Path, veh, distance_scale: float = 1.0, floor_play_rad: float | None = None) -> dict:
    a, cyc, host_boot = load(Path(teleop))
    imu = sy.load_imu(imu_path)
    if host_boot and imu.host_boot and host_boot != imu.host_boot:
        raise ValueError(f"different host boots ({host_boot} / {imu.host_boot}): not one clock")
    t_all = state_times(a["mcu"], a["host"], a["boot"])
    # the IMU record's span only: a part's own record (Codex impl review 1 P2: a retry in one console session)
    lo, hi = int(min(imu.gyro_t_ns[0], imu.accel_t_ns[0])), int(max(imu.gyro_t_ns[-1], imu.accel_t_ns[-1]))
    keep = (t_all >= lo) & (t_all <= hi)
    if keep.sum() < 2:
        raise ValueError("the IMU record does not overlap the console record")
    t, q, count, boot, lost = t_all[keep], a["q"][keep], a["count"][keep], a["boot"][keep], a["lost"][keep]
    mcu = a["mcu"][keep]
    mpc = 2 * math.pi * veh.wheel_radius_m[0] / veh.counts_per_wheel_rev[0] * float(distance_scale)
    valid = np.isfinite(q)
    series = sy.StateSeries(t[valid], q[valid], count[valid], boot[valid])
    if len(series.t_ns) < 2:
        raise ValueError("no state rows with a valid angle in the IMU record's span")
    windows = trusted_windows(series, sy.left_speed(series, mpc), t[lost])
    biases, up = sy.bias_and_up(imu, windows)
    ends = [b["span_ns"] for b in biases]
    reach = int(sy.BIAS_REACH_S * 1e9)
    cmd_t = np.array([c[0] for c in cyc], dtype=np.int64)
    limit = max(abs(veh.steering.angles_rad[0]), abs(veh.steering.angles_rad[-1]))
    learner = SteeringPlayLearner(float(veh.wheelbase_m), STEERING_BACKLASH_RAD / 2.0)
    fates: Counter = Counter({k: 0 for k in FATES})
    sides = {s: {"uncrossed_m": 0.0, "mismatch_m": 0.0, "capped_m": 0.0, "gaps": [], "spans": []}
             for s in ("up", "down")}
    appr = Approach()
    last_q = None
    broken = record_breaks(mcu, boot, q)
    for i in range(len(t) - 1):
        same_boot = boot[i + 1] == boot[i]
        dc = int(np.int32(np.int64(count[i + 1]) - np.int64(count[i]))) if same_boot else 0  # int32 counts
        ds_l = dc * mpc
        qi = q[i]
        # a break in the record: the learner's window and the approach both start again (Codex impl review 1 P2)
        if broken[i]:
            fates["state_gap"] += 1
            appr.reset()
            if last_q is not None:
                learner.follow([last_q])
            learner.observe(ds_l, 0.0)
            continue
        last_q = qi
        appr.push(qi)
        k = int(np.searchsorted(cmd_t, t[i], side="right")) - 1
        cmd = cyc[k][1] if k >= 0 else None
        why = None
        if cmd is None:
            why = "not_commanded"
        elif lost[i] or lost[i + 1]:
            why = "lost_count"
        elif abs(ds_l) < STILL_M:
            # standing: the command still sets the side the motor pushes from (the order sheet turns the stick
            # standing); the learner restarts its settle on a standing step and reads nothing
            fates["standing"] += 1
            learner.target(np.array([cmd]), np.array([qi]), limit_rad=limit)
            learner.observe(ds_l, 0.0)
            continue
        dpsi = None
        if why is None:
            dpsi = gyro_yaw.yaw_change(imu.gyro_t_ns, imu.gyro, biases, up, int(t[i]), int(t[i + 1]),
                                       gap_s=sy.SEG_GAP_S)
            if dpsi is None:
                why = "gyro_gap"
        if why is None:
            # steering yaw plan 3's rule: a still window ending at most BIAS_REACH_S before the interval and one
            # starting at most that long after it -- the bias interpolated, never held flat past the last window
            t0, t1 = int(t[i]), int(t[i + 1])
            if not (any(t0 - reach <= e <= t0 for _s, e in ends) and any(t1 <= s <= t1 + reach for s, _e in ends)):
                why = "no_bias"
        if why is None:
            ds = ds_l + veh.track_m * dpsi / 2
            dpsi_w = wheel_yaw(veh, ds, dpsi) if abs(ds) >= STILL_M else 0.0
            if dpsi_w is None:
                why = "outside_table"
        if why is not None:
            fates[why] += 1
            learner.follow([qi])
            learner.observe(ds_l, 0.0)  # the window breaks, the travel still counts against the learner's 13 m
            continue
        fates["observed"] += 1
        learner.target(np.array([cmd]), np.array([qi]), limit_rad=limit)
        before = dict(learner._learned_m)
        learner.observe(ds, dpsi_w)
        for s, name in ((1, "up"), (-1, "down")):
            got = learner._learned_m[s] - before[s]
            if got <= 0.0:
                continue
            g = sides[name]
            g["gaps"].append(float(learner.last_reading[1]))
            g["spans"].append(float(appr.span(qi)))
            if appr.direction != s:
                g["mismatch_m"] += got  # the motor came the other way: the learner's side is not the push's
            elif appr.span(qi) < CROSS_RAD:
                g["uncrossed_m"] += got
            if learner.last_reading[1] >= learner.max_half_rad:
                g["capped_m"] += got
    rec = learner.record()
    out_sides = {}
    for name, key in (("up", "learned_m_up"), ("down", "learned_m_down")):
        g = sides[name]
        med = float(np.median(g["gaps"])) if g["gaps"] else None
        out_sides[name] = {"learned_m": rec[key], "uncrossed_m": g["uncrossed_m"], "mismatch_m": g["mismatch_m"],
                           "capped_m": g["capped_m"], "median_gap_rad": med,
                           "least_span_rad": float(min(g["spans"])) if g["spans"] else None,
                           "at_cap": med is not None and med > learner.max_half_rad,
                           "verdict": "complete" if rec[key] >= learner.learn_m else "short"}
    full = rec["half_up_rad"] + rec["half_down_rad"]
    spans = [s for g in sides.values() for s in g["spans"]]
    least = float(min(spans)) if spans else None
    if floor_play_rad is None:
        crossing = {"floor_play_rad": None, "least_span_rad": least, "verdict": "not_checked"}
    else:
        need = float(floor_play_rad) + CROSS_MARGIN_RAD
        crossing = {"floor_play_rad": float(floor_play_rad), "least_span_rad": least, "needed_rad": need,
                    "verdict": "crossed" if least is not None and least >= need else "short"}
    off = a["host"][keep] - t
    return {"teleop": str(teleop), "imu": str(imu_path), "learner": rec, "sides": out_sides, "full_play_rad": full,
            "crossing": crossing, "cross_rad": CROSS_RAD, "intervals": dict(fates),
            "receipt_after_state_ms": {"min": float(off.min() / 1e6), "max": float(off.max() / 1e6)},
            "still_windows": len(biases), "up_axis": up.tolist(), "distance_scale": float(distance_scale),
            "calibration_id": veh.calibration_id,
            "inputs": {"teleop_sha256": _sha(teleop), "imu_sha256": _sha(imu_path)}}


def problems(r: dict) -> list[str]:
    out = []
    for name, s in r["sides"].items():
        if s["verdict"] != "complete":
            out.append(f"{name} short of its 4 m ({s['learned_m']:.2f} m)")
        if s["mismatch_m"] > 0:
            out.append(f"{name} learned {s['mismatch_m']:.2f} m with the motor coming the other way (an overshoot "
                       "past the centre?)")
        if s["uncrossed_m"] > 0:
            out.append(f"{name} learned {s['uncrossed_m']:.2f} m on approaches under {CROSS_RAD} rad (start each leg "
                       "at 17 deg on the other side)")
        if s["at_cap"]:
            out.append(f"{name} median gap {s['median_gap_rad']:.4f} rad past the cap {STEERING_BACKLASH_RAD / 2} rad:"
                       " the play may be larger")
    c = r["crossing"]
    if c["verdict"] == "short":
        out.append(f"the least approach {c['least_span_rad']} rad is under the floor play {c['floor_play_rad']} rad + "
                   f"{CROSS_MARGIN_RAD}: the play may not have been crossed")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--teleop", required=True, type=Path)
    ap.add_argument("--imu", required=True, type=Path)
    ap.add_argument("--vehicle", type=Path, default=ROOT / "config/real/vehicle.yaml")
    ap.add_argument("--distance-scale", type=float, default=1.0)
    ap.add_argument("--floor-play-rad", type=float, help="row 4's full play on the floor (read from its record)")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    if not (math.isfinite(a.distance_scale) and a.distance_scale > 0):
        print("--distance-scale must be a positive number", file=sys.stderr)
        return 2
    if a.floor_play_rad is not None and not (math.isfinite(a.floor_play_rad) and a.floor_play_rad > 0):
        print("--floor-play-rad must be a positive number", file=sys.stderr)
        return 2
    try:
        r = replay(a.teleop, a.imu, load_real_vehicle(a.vehicle), a.distance_scale, a.floor_play_rad)
    except ValueError as e:
        print(f"REFUSED: {e}", file=sys.stderr)
        return 2
    r["problems"] = problems(r)
    if a.out is not None:
        a.out.write_text(json.dumps(r, indent=1) + "\n", encoding="utf-8")
    lr = r["learner"]
    print(f"half_up {lr['half_up_rad']:.4f} rad, half_down {lr['half_down_rad']:.4f} rad, full play "
          f"{r['full_play_rad']:.4f} rad (compare with row 4's floor play)")
    for name, s in r["sides"].items():
        print(f"  {name}: {s['verdict']} {s['learned_m']:.2f} m, median gap {s['median_gap_rad']}, least approach "
              f"{s['least_span_rad']}")
    print("intervals " + ", ".join(f"{k} {v}" for k, v in sorted(r["intervals"].items())))
    if r["crossing"]["verdict"] == "not_checked":
        print("NOTE: the crossing of the whole play is not checked without --floor-play-rad (row 4's play)")
    for p in r["problems"]:
        print(f"PROBLEM: {p}")
    return 1 if r["problems"] else 0


if __name__ == "__main__":
    sys.exit(main())
