"""Real odometry plan 2026-12-09, 5.2 (PR-1): replay recorded Isaac runs through the real odometry, with and without
the measurement faults of ``forklift_core.localization.odom_faults``, and score it against the run's truth.

Each record's rear wheels become mcu-link-like STATE samples (MCU time from the joint stamps, counts from the
counted wheel angles at the real truck's counts per revolution), and its two front steering angles become the
mechanism angle q of an ideal-bicycle steering map built from the record's own geometry (the provisional chassis of
the 2026-10-21 surveys, not the real truck's table). ``RealOdometry`` then integrates them exactly as on the truck.
The score is the rear axle's position and heading error against the truth, its maximum and end, and for the slip
variant the error growth across each event.

Variants (fixed before the results; plan 5.2 / 6):
- ``none``: the readings are the truth's.
- ``backlash``: q is the motor side, the play 0.117 rad crossed at the steering rate (``motor_side_steering``).
- ``slip``: the counted wheel angles carry the seeded event table (``slip_events``).
- ``bias``: the gyro carries a 0.005 rad/s bias step, and q a 0.005 rad zero error. The baseline arm has no gyro, so
  only the zero error reaches it.

Arms: ``baseline`` is today's ``RealOdometry`` (two-wheel mean distance x the q curvature). PR-2 adds the corrected
arm on the same inputs.

Record lists: ``DEV_RUNS`` are gyro plan v5 A4's six surveys, used for development only (thresholds, tau_b).
``VERDICT_RUNS`` are the twelve other surveys of the same V-G2 rounds (gdrive forklift-archive ws1-cleanup-20261022
live_vg2 / live_vg2b / live_vg2c), read once for the verdict. They share scenes and seeds with the development
records; a verdict on them is a verdict on those scenes.

    python -m tools.odom_fault_replay run --run <DIR> --variant backlash --seed 0 --out r.json
    python -m tools.odom_fault_replay batch --root <ROOT> --list verdict --seeds 0 --out batch.json
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

from forklift_core.live.spool import load_slam_log
from forklift_core.localization.odom_faults import (PLAY_RAD, STEER_RATE_RAD_S, ZERO_ERROR_RAD, apply_slip,
                                                    bicycle_angle, motor_side_steering, slip_events)
from forklift_core.plant.real_vehicle import RealOdometry, SteeringMap, load_real_vehicle

FORMAT = "odom_fault_replay/1"
VERDICT_SEED = 0  # the verdict's injection seed, fixed (plan 6): one pair per record and variant
VARIANTS = ("none", "backlash", "slip", "bias")
ARMS = ("baseline",)
REAR_AXLE_OFFSET_M = 0.34  # the provisional chassis of the 2026-10-21 surveys (tools/gyro_heading_offline.py)
MAX_GAP_S = 0.2  # the operating loop's RealOdometry gap (real_run.py): a longer joint gap breaks continuity, counted
EVENT_SETTLE_S = 2.0  # the slip score reads the error this long after an event's end
VEHICLE = Path(__file__).resolve().parents[1] / "config" / "real" / "vehicle.yaml"
DEV_RUNS = tuple(f"test_runs/live/{r}/epoch_1/run" for r in (
    "vg2b/gyro_s0", "vg2b/gyro_s1", "vg2b/gyro_s2", "vg2c/gyro_s3", "vg2c/gyro_s4", "vg2c/gyro_s5"))
VERDICT_RUNS = tuple(f"test_runs/live/{r}/epoch_1/run" for r in (
    "vg2/gyro_s0", "vg2/gyro_s1", "vg2/gyro_s2", "vg2/steer_s0", "vg2/steer_s1", "vg2/steer_s2",
    "vg2b/steer_s0", "vg2b/steer_s1", "vg2b/steer_s2", "vg2c/steer_s3", "vg2c/steer_s4", "vg2c/steer_s5"))


def ackermann_curvature(steering_lr: np.ndarray, wheelbase_m: float, track_m: float) -> np.ndarray:
    """The rear-axle curvature of the two front wheels' angles, their mean (as the simulated odometry reads it)."""
    st = np.asarray(steering_lr, float)
    left, right = np.tan(st[:, 0]), np.tan(st[:, 1])
    return (left / (wheelbase_m + left * track_m / 2) + right / (wheelbase_m - right * track_m / 2)) / 2


def yaw_of(quaternions_wxyz: np.ndarray) -> np.ndarray:
    qw, qx, qy, qz = np.asarray(quaternions_wxyz, float).T
    return np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def truth_rear(base_pose: np.ndarray) -> np.ndarray:
    """(N, 3) rear-axle x, y, yaw from the logged base pose (x, y, z, qw, qx, qy, qz)."""
    b = np.asarray(base_pose, float)
    yaw = yaw_of(b[:, 3:7])
    return np.column_stack((b[:, 0] - REAR_AXLE_OFFSET_M * np.cos(yaw), b[:, 1] - REAR_AXLE_OFFSET_M * np.sin(yaw), yaw))


def replay_config(geometry: dict, q_limit_rad: float):
    """The real truck's config with the record's geometry and an ideal-bicycle map wide enough for every reading."""
    cfg = load_real_vehicle(VEHICLE)
    wheelbase = float(geometry["wheelbase_m"])
    q = min(float(q_limit_rad), 1.4)
    k = math.tan(q) / wheelbase
    return dataclasses.replace(cfg, wheelbase_m=wheelbase, track_m=float(geometry["track_m"]),
                               wheel_radius_m=(float(geometry["wheel_radius_m"]),) * 2,
                               steering=SteeringMap("ideal_bicycle", (-q, q), (-k, k), wheelbase))


def readings(t: np.ndarray, wheel_angles: np.ndarray, steering_lr: np.ndarray, geometry: dict, variant: str,
             seed: int) -> dict:
    """The sensor readings of one variant: counted wheel angles (N, 2), q (N), the in-play mask and the event table."""
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant {variant!r}")
    wheelbase, track = float(geometry["wheelbase_m"]), float(geometry["track_m"])
    q_true = bicycle_angle(ackermann_curvature(steering_lr, wheelbase, track), wheelbase)
    counted, q, in_play, events = np.asarray(wheel_angles, float), q_true, np.zeros(len(t), bool), []
    if variant == "backlash":
        q, in_play = motor_side_steering(t, q_true, play_rad=PLAY_RAD, rate_rad_s=STEER_RATE_RAD_S)
    elif variant == "slip":
        events = slip_events(t, counted, float(geometry["wheel_radius_m"]), seed)
        counted = apply_slip(t, counted, events)
    elif variant == "bias":
        q = q_true + ZERO_ERROR_RAD
    return {"counted": counted, "q": q, "q_true": q_true, "in_play": in_play, "events": events}


def baseline_poses(t: np.ndarray, counted: np.ndarray, q: np.ndarray, cfg, start) -> tuple[np.ndarray, dict]:
    """Today's RealOdometry over the synthesized STATE samples: (N, 3) rear poses and the step reasons counted."""
    odo = RealOdometry(cfg, max_gap_s=MAX_GAP_S, initial_pose=tuple(start))
    cpr = cfg.counts_per_wheel_rev
    counts = np.floor(counted / (2 * math.pi) * np.asarray(cpr)).astype(np.int64)
    poses = np.empty((len(t), 3))
    reasons: dict[str, int] = {}
    for i in range(len(t)):
        step = odo.update(int(round(t[i] * 1e6)), 1, int(counts[i, 0]) % 2**32, int(counts[i, 1]) % 2**32, float(q[i]))
        if step.reason is not None:
            reasons[step.reason] = reasons.get(step.reason, 0) + 1
        poses[i] = step.pose
    return poses, reasons


def position_error(poses: np.ndarray, truth: np.ndarray) -> np.ndarray:
    return np.hypot(*(poses[:, :2] - truth[:, :2]).T)


def score(t: np.ndarray, poses: np.ndarray, truth: np.ndarray, events, clean_error: np.ndarray | None = None) -> dict:
    """``clean_error``: the same arm's position error without the faults, so an event's growth is read against what
    the clean replay did over the same window (the paired growth)."""
    pos = position_error(poses, truth)
    head = np.abs(np.angle(np.exp(1j * (poses[:, 2] - truth[:, 2]))))
    out = {"position_max_m": float(pos.max()), "position_end_m": float(pos[-1]),
           "heading_max_rad": float(head.max()), "heading_end_rad": float(head[-1]),
           "duration_s": float(t[-1] - t[0]),
           "path_m": float(np.hypot(*np.diff(truth[:, :2], axis=0).T).sum())}
    growth = []
    for e in events:
        i0 = int(np.searchsorted(t, e.t0_s))
        i1 = min(int(np.searchsorted(t, e.t1_s + EVENT_SETTLE_S)), len(t) - 1)
        row = {**e.as_dict(), "position_growth_m": float(pos[i1] - pos[i0]),
               "heading_growth_rad": float(head[i1] - head[i0])}
        if clean_error is not None:
            row["position_growth_vs_clean_m"] = row["position_growth_m"] - float(clean_error[i1] - clean_error[i0])
        growth.append(row)
    out["events"] = growth
    return out


def check_record(t: np.ndarray, wheel_angles, steering_lr, base_pose) -> None:
    """Refuse a record the score would misread: unequal lengths (numpy would broadcast a one-row truth over the run),
    wrong shapes, non-finite values or stamps that do not increase."""
    if t.ndim != 1 or len(t) < 2 or not np.all(np.isfinite(t)) or np.any(np.diff(t) <= 0):
        raise ValueError("joint stamps must be finite and strictly increasing")
    for name, arr, cols in (("wheel_angles", wheel_angles, 2), ("steering", steering_lr, 2), ("base_pose", base_pose, 7)):
        a = np.asarray(arr, float)
        if a.shape != (len(t), cols) or not np.all(np.isfinite(a)):
            raise ValueError(f"{name} must be finite with shape ({len(t)}, {cols}), got {a.shape}")


def replay_arrays(t, wheel_angles, steering_lr, base_pose, geometry: dict, variant: str, seed: int) -> dict:
    t = np.asarray(t, float)
    check_record(t, wheel_angles, steering_lr, base_pose)
    r = readings(t, wheel_angles, steering_lr, geometry, variant, seed)
    if variant == "slip" and not r["events"]:
        raise ValueError("the slip variant placed no event in this record")
    truth = truth_rear(base_pose)
    cfg = replay_config(geometry, float(np.abs(r["q"]).max()) + 0.05)
    poses, reasons = baseline_poses(t, r["counted"], r["q"], cfg, truth[0])
    clean = None
    if r["events"]:
        clean = position_error(baseline_poses(t, np.asarray(wheel_angles, float), r["q"], cfg, truth[0])[0], truth)
    gaps = int(np.sum(np.diff(t) > MAX_GAP_S))
    return {"variant": variant, "seed": int(seed), "joint_gaps": gaps,
            "slip_kinds": sorted({e.kind for e in r["events"]}), "in_play_s": float(np.sum(np.diff(t)[r["in_play"][1:]])),
            "arms": {"baseline": {**score(t, poses, truth, r["events"], clean), "step_reasons": reasons}}}


def run_record(run: Path, variant: str, seed: int) -> dict:
    log = load_slam_log(run)
    geometry = json.loads((run / "result.json").read_text())["arguments"]["drive_geometry"]
    t = np.asarray(log["joint_stamps_s"], float)
    out = replay_arrays(t, np.asarray(log["wheel_angles_rad"], float)[:, 2:4], np.asarray(log["steering_rad"], float),
                        np.asarray(log["base_pose_world"], float), geometry, variant, seed)
    digest = hashlib.sha256()
    for key in ("joint_stamps_s", "wheel_angles_rad", "steering_rad", "base_pose_world"):
        digest.update(np.ascontiguousarray(log[key]).tobytes())
    return {**out, "run": str(run), "record_sha256": digest.hexdigest()}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    one = sub.add_parser("run")
    one.add_argument("--run", type=Path, required=True)
    one.add_argument("--variant", choices=VARIANTS, required=True)
    one.add_argument("--seed", type=int, default=0)
    one.add_argument("--out", type=Path, required=True)
    many = sub.add_parser("batch")
    many.add_argument("--root", type=Path, required=True, help="the folder holding test_runs/live/...")
    many.add_argument("--list", choices=("dev", "verdict"), required=True)
    many.add_argument("--seeds", default=str(VERDICT_SEED), help="comma-separated slip seeds (dev only; the verdict uses its fixed seed)")
    many.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    if a.cmd == "run":
        rows = [run_record(a.run, a.variant, a.seed)]
    else:
        runs = DEV_RUNS if a.list == "dev" else VERDICT_RUNS
        seeds = [int(s) for s in a.seeds.split(",")]
        if a.list == "verdict" and seeds != [VERDICT_SEED]:
            ap.error(f"the verdict list takes only its fixed seed {VERDICT_SEED} (plan 6)")
        rows = []
        for rel in runs:
            for variant in VARIANTS:
                for seed in (seeds if variant == "slip" else seeds[:1]):
                    try:
                        rows.append(run_record(a.root / rel, variant, seed))
                    except Exception as exc:  # a missing record counts as a failure in the verdict (plan 6)
                        rows.append({"run": rel, "variant": variant, "seed": seed, "error": f"{type(exc).__name__}: {exc}"})
    a.out.write_text(json.dumps({"format": FORMAT, "rows": rows}, indent=1))
    failed = sum("error" in r for r in rows)
    print(f"{len(rows)} rows, {failed} failed -> {a.out}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
