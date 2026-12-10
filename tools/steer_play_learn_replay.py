#!/usr/bin/env python3
"""The steering play learner run offline over a teleop console record and a D435i IMU record taken together, record
only (docs/plans/2026-12-11-play-learner-record-only.md; order sheet row 4a).

    steer_play_learn_replay.py --teleop teleop.jsonl --imu imu.jsonl [--vehicle config/real/vehicle.yaml]
                               [--distance-scale K] [--out learn.json]

The learner (``forklift_core.control.steering_play.SteeringPlayLearner``, built as the simulation builds it) is given
each STATE interval: the console's armed, queued steering target and the motor-side KTH angle, the left wheel's
distance and the gyro's yaw over the interval turned through the truck's steering table. Nothing is commanded: the
learned per-side half-play is written beside what taught it -- the metres whose approach did not cross the provisional
play (``uncrossed_m``) and those read past the cap (``capped_m``). Exit 0 both sides complete with neither, 1 a side
short, uncrossed or capped (written anyway), 2 a refused input.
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
OFFSET_WINDOW_NS = 10_000_000_000  # a STATE's receipt offset: the least over +-10 s of its boot's MCU time
STEP_GAP_NS = 50_000_000  # an MCU time step past this (a dropped or invalid STATE) breaks the window
REVERSAL_RAD = 0.005  # the motor's travel since its last reversal, with this hysteresis
CROSS_RAD = STEERING_BACKLASH_RAD  # an approach shorter than the provisional full play may not have crossed it
LEFT_LOST = {"ENCODER_JUMP_L", "ENCODER_GAP"}
FATES = ("observed", "standing", "not_commanded", "state_gap", "lost_count", "gyro_gap", "no_bias", "outside_table")


def state_times(mcu_us: np.ndarray, host_ns: np.ndarray, boot: np.ndarray) -> np.ndarray:
    """Each STATE's host time: its MCU time plus the least receipt offset (host - MCU) over +-10 s of its boot. The
    console reads STATEs in batches under one receipt time (Codex 3.1b plan review 1 P1); the least offset is the
    transport delay's floor, and taken over a window it follows the two clocks' drift."""
    mcu_ns = np.asarray(mcu_us, dtype=np.int64) * 1000
    off = np.asarray(host_ns, dtype=np.int64) - mcu_ns
    out = np.empty_like(mcu_ns)
    for b in np.unique(boot):
        idx = np.flatnonzero(boot == b)
        m, o = mcu_ns[idx], off[idx]
        lo = np.searchsorted(m, m - OFFSET_WINDOW_NS, side="left")
        hi = np.searchsorted(m, m + OFFSET_WINDOW_NS, side="right")
        out[idx] = m + np.array([o[a:z].min() for a, z in zip(lo, hi)])
    return out


def wheel_yaw(veh, ds: float, dpsi: float) -> float | None:
    """The yaw the learner's ``atan(L dpsi / ds)`` reads as the table's angle for the measured curvature: ds x
    tan(map.angle(dpsi / ds)) / L; None outside the table's curvature range. Standing (ds 0): the yaw itself."""
    if ds == 0.0:
        return dpsi
    if dpsi == 0.0:
        return 0.0
    q = veh.steering.angle(dpsi / ds)
    if q is None:
        return None
    return ds * math.tan(q) / veh.wheelbase_m


def _rows(path: Path):
    return sy._rows(path)


def load(teleop: Path):
    """(STATE arrays, cycle commands, the header's host boot)."""
    st, cyc, host_boot = [], [], None
    for r in _rows(teleop):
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
    st.sort(key=lambda x: (x[2], x[0]))
    a = {k: np.array([s[i] for s in st]) for i, k in enumerate(("mcu", "host", "boot", "q", "count", "lost"))}
    cyc.sort(key=lambda x: x[0])
    return a, cyc, host_boot


def _sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def replay(teleop: Path, imu_path: Path, veh, distance_scale: float = 1.0) -> dict:
    a, cyc, host_boot = load(Path(teleop))
    imu = sy.load_imu(imu_path)
    if host_boot and imu.host_boot and host_boot != imu.host_boot:
        raise ValueError(f"different host boots ({host_boot} / {imu.host_boot}): not one clock")
    t = state_times(a["mcu"], a["host"], a["boot"])
    o = np.argsort(t, kind="stable")
    t, q, count, boot, lost = t[o], a["q"][o], a["count"][o], a["boot"][o], a["lost"][o]
    if imu.gyro_t_ns[-1] < t[0] or imu.gyro_t_ns[0] > t[-1]:
        raise ValueError("the IMU record does not overlap the console record")
    mpc = 2 * math.pi * veh.wheel_radius_m[0] / veh.counts_per_wheel_rev[0] * float(distance_scale)
    valid = np.isfinite(q)
    series = sy.StateSeries(t[valid], q[valid], count[valid], boot[valid])
    windows = sy.still_windows(series, sy.left_speed(series, mpc))
    biases, up = sy.bias_and_up(imu, windows)
    ends = [b["span_ns"] for b in biases]
    reach = int(sy.BIAS_REACH_S * 1e9)
    cmd_t = np.array([c[0] for c in cyc], dtype=np.int64)
    limit = max(abs(veh.steering.angles_rad[0]), abs(veh.steering.angles_rad[-1]))
    learner = SteeringPlayLearner(float(veh.wheelbase_m), STEERING_BACKLASH_RAD / 2.0)
    fates: Counter = Counter({k: 0 for k in FATES})
    side_m = {s: {"uncrossed_m": 0.0, "capped_m": 0.0, "gaps": []} for s in ("up", "down")}
    extreme, direction = None, 0
    for i in range(len(t) - 1):
        qi = q[i]
        if not math.isfinite(qi):
            continue
        # the motor's travel since its last reversal (the turning point ``start``, the hysteresis REVERSAL_RAD)
        if extreme is None:
            extreme = start = qi
        elif direction == 0:
            direction = 1 if qi > start + REVERSAL_RAD else -1 if qi < start - REVERSAL_RAD else 0
            extreme = qi
        elif direction * (qi - extreme) > 0.0:
            extreme = qi
        elif direction * (extreme - qi) > REVERSAL_RAD:
            start, extreme, direction = extreme, qi, -direction
        span = abs(qi - start)
        dc = int(np.int32(np.int64(count[i + 1]) - np.int64(count[i])))  # int32 counts, modulo 2^32
        ds_l = dc * mpc
        k = int(np.searchsorted(cmd_t, t[i], side="right")) - 1
        cmd = cyc[k][1] if k >= 0 else None
        why = None
        if boot[i + 1] != boot[i] or t[i + 1] - t[i] > STEP_GAP_NS or not math.isfinite(q[i + 1]):
            why = "state_gap"
        elif cmd is None:
            why = "not_commanded"
        elif lost[i] or lost[i + 1]:
            why = "lost_count"
        if why is None and abs(ds_l) < STILL_M:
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
            t0, t1 = int(t[i]), int(t[i + 1])
            # a still window ending at most BIAS_REACH_S before the interval (or around it) and one starting at most
            # that long after it (or around it): the bias is interpolated, never held flat past the last window
            if not (any(s <= t1 and e >= t0 - reach for s, e in ends) and any(e >= t0 and s <= t1 + reach for s, e in ends)):
                why = "no_bias"
        dpsi_w = None
        if why is None:
            ds = ds_l + veh.track_m * dpsi / 2
            dpsi_w = wheel_yaw(veh, ds, dpsi)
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
            if got > 0.0:
                gap = learner.last_reading[1] if learner.last_reading is not None else math.nan
                side_m[name]["gaps"].append(gap)
                if span < CROSS_RAD:
                    side_m[name]["uncrossed_m"] += got
                if gap >= learner.max_half_rad:
                    side_m[name]["capped_m"] += got
    rec = learner.record()
    sides = {}
    for name, key in (("up", "learned_m_up"), ("down", "learned_m_down")):
        g = side_m[name]
        sides[name] = {"learned_m": rec[key], "uncrossed_m": g["uncrossed_m"], "capped_m": g["capped_m"],
                       "median_gap_rad": float(np.median(g["gaps"])) if g["gaps"] else None,
                       "verdict": "complete" if rec[key] >= learner.learn_m else "short"}
    off = np.asarray(a["host"])[o] - t
    return {"teleop": str(teleop), "imu": str(imu_path), "learner": rec, "sides": sides,
            "full_play_rad": rec["half_up_rad"] + rec["half_down_rad"], "intervals": dict(fates),
            "receipt_after_state_ms": {"min": float(off.min() / 1e6), "max": float(off.max() / 1e6)},
            "still_windows": len(biases), "up_axis": up.tolist(), "distance_scale": float(distance_scale),
            "calibration_id": veh.calibration_id,
            "inputs": {"teleop_sha256": _sha(teleop), "imu_sha256": _sha(imu_path)}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--teleop", required=True, type=Path)
    ap.add_argument("--imu", required=True, type=Path)
    ap.add_argument("--vehicle", type=Path, default=ROOT / "config/real/vehicle.yaml")
    ap.add_argument("--distance-scale", type=float, default=1.0)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    if not (math.isfinite(a.distance_scale) and a.distance_scale > 0):
        print("--distance-scale must be a positive number", file=sys.stderr)
        return 2
    try:
        r = replay(a.teleop, a.imu, load_real_vehicle(a.vehicle), a.distance_scale)
    except ValueError as e:
        print(f"REFUSED: {e}", file=sys.stderr)
        return 2
    if a.out is not None:
        a.out.write_text(json.dumps(r, indent=1) + "\n", encoding="utf-8")
    lr = r["learner"]
    print(f"half_up {lr['half_up_rad']:.4f} rad, half_down {lr['half_down_rad']:.4f} rad, full play "
          f"{r['full_play_rad']:.4f} rad (compare with row 4's floor play)")
    bad = False
    for name, s in r["sides"].items():
        print(f"  {name}: {s['verdict']} {s['learned_m']:.2f} m, uncrossed {s['uncrossed_m']:.2f} m, capped "
              f"{s['capped_m']:.2f} m, median gap {s['median_gap_rad']}")
        if s["verdict"] != "complete":
            print(f"PROBLEM: {name} short of its {SteeringPlayLearner(1.0, 1.0).learn_m:.0f} m")
            bad = True
        if s["uncrossed_m"] > 0:
            print(f"PROBLEM: {name} learned on approaches shorter than the provisional play {CROSS_RAD} rad "
                  "(start each leg past the play on the other side)")
            bad = True
        if s["capped_m"] > 0:
            print(f"PROBLEM: {name} read past the cap {STEERING_BACKLASH_RAD / 2} rad: the play may be larger")
            bad = True
    print("intervals " + ", ".join(f"{k} {v}" for k, v in sorted(r["intervals"].items())))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
