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

Arms: ``baseline`` is today's ``RealOdometry`` (two-wheel mean distance x the q curvature). ``gyro_tauinf`` (PR-2a)
is its corrected pose on the same inputs: the same wheel distance turned by ``RealGyroYaw`` (standstill bias blocks;
the straight bias correction off, its default since plan v5.2). ``gyro_tau<N>`` adds the straight correction with time
constant N s: on the dev list any of ``TAU_CHOICES_S``, on the verdict list only ``BIAS_TAU_S`` and only on the bias
variant (plan v5.2, 10.8 5). The gyro is synthesized from the truth's yaw rate at 200 Hz with the measured static model
(gyro_model_d435i_static_20261023: initial bias U(+-0.2473 deg/s) per axis, random walk 0.000177 deg/s/rts, noise
0.01177 deg/s/rtHz; the 0.1 deg/s quantization is left out) and, as amended before the verdict (plan v5.2, 10.8): the
warm-up as the desk fit's saturating exponential A (1 - exp(-t / tau)), A = 0.0318 deg/s, tau = 451.4 s, cold at each
record's first sample (``warmup_rad_s``), a +-1 % scale error (the residual after the circle check) and 30-50 ms
delivery delay. The host sees each IMU acquisition stamp with one constant error per record. The scale sign and that
error are set by the record's place in its list (``imu_index``), so a list is balanced: even places +1 %, odd -1 %,
and the stamp error steps through -10, -5, +5, +10 ms. Each STATE arrives U(5, 30) ms after its MCU time (never before
the one before it, so reads batch). The corrected arm believes the straight zero 0.005 rad off (plan 5.2: the
simulator's zero is perfect) and the play to be the one the variant injects (0.117 rad in ``backlash``, none
elsewhere; the truck's b_roll waits for steering plan 3).

A recorded run is replayed with mission stops and a start stand. The Isaac surveys never stand still long enough for
a bias block (the longest stretch under 1 cm/s in the dev records is 1.6 s and the simulated wheels jitter by counts),
while a transport mission stops at every pick and place. ``with_mission_stops`` inserts ``MISSION_STOP_S`` of standing
every ``MISSION_STOP_EVERY_S`` of record time, at the slowest sample within +-10 s of each mark (plan v5.2, 10.8 2:
the Isaac transport records' stop starts are p50 17 s, p90 128 s apart, their stops p10 2.8 s, p50 3.6 s long); then
``with_start_stand`` prepends ``START_STAND_S`` at the first sample (the stop before driving).

The bias variant puts a 0.005 rad/s step on the gyro at the MCU start of the first verified-straight interval after
the first standstill block, found by a ``gyro_tauinf`` pass without the step. The window runs from the step to the next
standstill block of the ``gyro_tauinf`` arm with the step; both gyro arms are read at that same end, and the record is
applicable only when that arm has a block after the step and at least 10 s of verified straight inside (plan 6).

Record lists: ``DEV_RUNS`` are gyro plan v5 A4's six surveys, used for development only (thresholds, tau_b).
``VERDICT_RUNS`` are the twelve other surveys of the same V-G2 rounds (gdrive forklift-archive ws1-cleanup-20261022
live_vg2 / live_vg2b / live_vg2c), read once for the verdict. They share scenes and seeds with the development
records; a verdict on them is a verdict on those scenes.

    python -m tools.odom_fault_replay run --run <DIR> --variant backlash --seed 0 --out r.json
    python -m tools.odom_fault_replay batch --root <ROOT> --list verdict --seeds 0 --out batch.json
    python -m tools.odom_fault_replay batch --root <ROOT> --list dev --taus 60,120,240 --out dev.json  # + gyro_tauinf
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
from forklift_core.localization.odom_faults import (PLAY_RAD, STEER_RATE_RAD_S, ZERO_ERROR_RAD, GyroFaults, SlipEvent,
                                                    apply_slip, bicycle_angle, gyro_readings, motor_side_steering,
                                                    slip_events)
from forklift_core.localization.real_corrected_odometry import CorrectedTurn, CorrectedTurnConfig
from forklift_core.localization.real_gyro_yaw import GyroYawConfig, RealGyroYaw
from forklift_core.plant.real_vehicle import RealOdometry, SteeringMap, load_real_vehicle

FORMAT = "odom_fault_replay/3"
VERDICT_SEED = 0  # the verdict's injection seed, fixed (plan 6): one pair per record and variant
VARIANTS = ("none", "backlash", "slip", "bias")
ARMS = ("baseline", "gyro_tau<N>", "gyro_tauinf")
TAU_CHOICES_S = (60.0, 120.0, 240.0)  # plan 5.2: tau_b is chosen among these on the dev list
BIAS_TAU_S = 240.0  # plan v5.2 (10.8) 5: the bias variant's third arm, chosen on the v5.2 dev list (median |window-end heading| 2.46 rad vs 2.77 at 120, 2.89 at 60)
GYRO_HZ = 200.0
GYRO_BIAS_RAD_S = math.radians(0.2473)  # initial bias bound per axis (measured static model)
GYRO_WARMUP_RAD_S = math.radians(0.0318)  # warm-up change A (measured static model, axis y; plan v5.2 10.8 1)
GYRO_WARMUP_S = 451.4  # its time constant
GYRO_NOISE = math.radians(0.01177)  # rad/s/rtHz
GYRO_RW = math.radians(0.000177)  # rad/s/rts
GYRO_SCALE_ERROR = 0.01  # plan v5.2 (10.8) 3: the residual after the circle check, +-1 %, the sign by imu_index
GYRO_DELAY_S, GYRO_JITTER_S = 0.03, 0.02  # plan 5.2: 30-50 ms
GYRO_STAMP_ERROR_S = 0.01  # the host's acquisition-stamp error, one draw per record in +-this
STATE_DELAY_S = (0.005, 0.030)  # a STATE's receipt delay, drawn per STATE (the bound plan 3.1 assumes is 30 ms)
BIAS_STEP_RAD_S = 0.005
STRAIGHT_MIN_S = 10.0  # plan 6: a bias window with less verified straight is not applicable
START_STAND_S = 3.0  # the stand replayed before each recorded run (the first bias block: settle 1 s + block 0.5 s)
MISSION_STOP_EVERY_S = 120.0  # plan v5.2 (10.8) 2: a mission stop every this much record time
MISSION_STOP_S = 3.0  # its length
MISSION_STOP_SEARCH_S = 10.0  # placed at the slowest sample within +- this of each mark
MISSION_STOP_TAIL_S = 10.0  # no mark inside the record's last this much
SPEED_WINDOW_S = 0.25  # the wheel speed's window when placing a stop
MISSION_STOP_MAX_MPS = 0.05  # a stop goes only where each rear wheel is this slow (plan v5.2 10.8 2, Codex P2-1)
MISSION_STOP_MAX_YAW_RAD_S = 0.05  # and the truth turns this slowly
MISSION_STOP_MAX_STEER_RAD = 0.002  # and each front wheel's steering moves at most this (summed) in the window: the
#                                     corrected arm's still rule (CorrectedTurnConfig.still_q_rad; Codex v5.2 r2 P2-1)
MISSION_STOP_EVENT_MARGIN_S = 1.0  # and no slip event of the record's table is this near (Codex P2-2)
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
             seed: int, events=None) -> dict:
    """The sensor readings of one variant: counted wheel angles (N, 2), q (N), the in-play mask and the event table."""
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant {variant!r}")
    wheelbase, track = float(geometry["wheelbase_m"]), float(geometry["track_m"])
    q_true = bicycle_angle(ackermann_curvature(steering_lr, wheelbase, track), wheelbase)
    given, events = events, []
    counted, q, in_play = np.asarray(wheel_angles, float), q_true, np.zeros(len(t), bool)
    if variant == "backlash":
        q, in_play = motor_side_steering(t, q_true, play_rad=PLAY_RAD, rate_rad_s=STEER_RATE_RAD_S)
    elif variant == "slip":
        events = slip_events(t, counted, float(geometry["wheel_radius_m"]), seed) if given is None else list(given)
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


STAMP_ERRORS_S = (-0.010, -0.005, 0.005, 0.010)
ABLATIONS = ("scale", "warmup", "stamp", "zero")  # dev only: which synthesized error sources to leave out


def warmup_rad_s(t_rel) -> np.ndarray:
    """The gyro's warm-up bias change ``t_rel`` s after a cold start: A (1 - exp(-t / tau)), saturating at A."""
    return GYRO_WARMUP_RAD_S * -np.expm1(-np.asarray(t_rel, float) / GYRO_WARMUP_S)




def gyro_stream(t: np.ndarray, truth: np.ndarray, seed: int, step_at_s: float | None, imu_index: int = 0,
                ablate: frozenset = frozenset()):
    """The synthesized IMU and STATE receipt over the record: (acquisition stamps as the host sees them, arrival s,
    (M, 3) rates, (M, 3) accel, (N,) STATE receipt s). The same seed and index give the same draws with or without the
    step."""
    rng = np.random.default_rng([int(seed), 41, int(imu_index)])
    b0 = rng.uniform(-GYRO_BIAS_RAD_S, GYRO_BIAS_RAD_S, 3)
    scale = 0.0 if "scale" in ablate else GYRO_SCALE_ERROR * (1.0 if imu_index % 2 == 0 else -1.0)
    stamp_err = 0.0 if "stamp" in ablate else STAMP_ERRORS_S[imu_index % len(STAMP_ERRORS_S)]
    rx = np.maximum.accumulate(t + rng.uniform(*STATE_DELAY_S, len(t)))
    tg = np.arange(t[0], t[-1], 1.0 / GYRO_HZ)
    walk = np.cumsum(rng.normal(0.0, GYRO_RW / math.sqrt(GYRO_HZ), len(tg)))
    xy = b0[:2] + rng.normal(0.0, 1.0, (len(tg), 2)) * GYRO_NOISE * math.sqrt(GYRO_HZ)
    accel = np.tile([0.0, 0.0, 9.80665], (len(tg), 1)) + rng.normal(0.0, 0.02, (len(tg), 3))
    rate = np.interp(tg, t, np.gradient(np.unwrap(truth[:, 2]), t))
    faults = GyroFaults(scale_error=scale, delay_s=GYRO_DELAY_S, jitter_s=GYRO_JITTER_S,
                        bias_step_rad_s=BIAS_STEP_RAD_S if step_at_s is not None else 0.0, bias_step_at_s=step_at_s)
    acq, arrival, z = gyro_readings(tg, rate, faults, bias_rad_s=float(b0[2]), noise_rad_s_rthz=GYRO_NOISE, seed=seed)
    z = z + (0.0 if "warmup" in ablate else warmup_rad_s(tg - tg[0])) + walk
    return acq + stamp_err, arrival, np.column_stack([xy, z]), accel, rx


def gyro_poses(t, counted, q, cfg, start, imu, tau_b_s: float, q0_rad: float,
               play_rad: float) -> tuple[np.ndarray, dict]:
    """The corrected arm: (N, 3) corrected rear poses and per-step traces (straight seconds, blocks, slip marks,
    the first verified-straight interval's MCU start) over the same STATE samples as ``baseline_poses``."""
    acq, arrival, rates, accel, rx = imu
    gyro = RealGyroYaw(GyroYawConfig(tau_b_s=tau_b_s))
    turn = CorrectedTurn(gyro, CorrectedTurnConfig(q0_rad=q0_rad, backlash_rad=play_rad), initial_pose=tuple(start))
    odo = RealOdometry(cfg, max_gap_s=MAX_GAP_S, initial_pose=tuple(start), corrected=turn)
    cpr = cfg.counts_per_wheel_rev
    counts = np.floor(counted / (2 * math.pi) * np.asarray(cpr)).astype(np.int64)
    poses = np.empty((len(t), 3))
    straight, blocks, marks = np.zeros(len(t)), np.zeros(len(t), int), np.zeros(len(t), int)
    j = 0
    for i in range(len(t)):
        while j < len(acq) and arrival[j] <= rx[i]:
            ns = int(round(acq[j] * 1e9))
            gyro.push_gyro(ns, rates[j], rx_ns=int(round(arrival[j] * 1e9)))
            gyro.push_accel(ns, accel[j])
            j += 1
        still = i > 0 and np.array_equal(counts[i], counts[i - 1])
        odo.update(int(round(t[i] * 1e6)), 1, int(counts[i, 0]) % 2**32, int(counts[i, 1]) % 2**32, float(q[i]),
                   rx_ns=int(round(rx[i] * 1e9)), drive_zero=bool(still))
        poses[i] = odo.corrected_pose
        straight[i], blocks[i], marks[i] = gyro.straight_s, len(gyro.blocks), turn.slip_marks["differential"]
    first = turn.first_straight_mcu_us
    return poses, {"straight_s": straight, "blocks": blocks, "marks": marks, "summary": turn.summary(),
                   "first_straight_s": None if first is None else first / 1e6}


def bias_window(t, trace, step_at_s: float | None) -> dict:
    """Plan 6's window, from the ``gyro_tauinf`` arm with the step: the step to that arm's next standstill block."""
    if step_at_s is None:
        return {"applicable": False, "why": "no verified straight after a block"}
    i0 = int(np.searchsorted(t, step_at_s))
    later = np.flatnonzero(trace["blocks"][i0:] > trace["blocks"][i0])
    if not len(later):
        return {"applicable": False, "why": "no standstill block after the step", "step_at_s": float(step_at_s)}
    i1 = i0 + int(later[0])
    w1 = float(trace["straight_s"][i1] - trace["straight_s"][i0])
    return {"applicable": w1 >= STRAIGHT_MIN_S - 1e-6, "step_at_s": float(step_at_s), "end_index": i1,
            "window_end_s": float(t[i1]), "straight_in_window_s": w1}


def heading_at(poses, truth, i: int) -> float:
    return float(abs(np.angle(np.exp(1j * (poses[i, 2] - truth[i, 2])))))


def mark_hits(t, trace, events) -> dict:
    """The differential slip mark against the event table: the events marked and the marks outside every event."""
    marks = trace["marks"]
    inside = np.zeros(len(t), bool)
    hit = 0
    for e in events:
        i0, i1 = int(np.searchsorted(t, e.t0_s)), min(int(np.searchsorted(t, e.t1_s + EVENT_SETTLE_S)), len(t) - 1)
        inside[i0:i1 + 1] = True
        hit += int(marks[i1] > marks[max(i0 - 1, 0)])
    new = np.diff(marks, prepend=0) > 0
    return {"events": len(events), "events_marked": hit, "marks_outside": int(np.sum(new & ~inside)),
            "minutes_outside": float(np.sum(np.diff(t, prepend=t[0])[~inside]) / 60)}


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


def replay_arrays(t, wheel_angles, steering_lr, base_pose, geometry: dict, variant: str, seed: int,
                  taus=(), imu_index: int = 0, ablate: frozenset = frozenset(), events=None) -> dict:
    """One record and variant through both arms. ``events`` replaces the slip variant's seeded table (``run_record``
    draws it on the record's own clock and moves it past the inserted stops)."""
    t = np.asarray(t, float)
    check_record(t, wheel_angles, steering_lr, base_pose)
    r = readings(t, wheel_angles, steering_lr, geometry, variant, seed, events)
    if variant == "slip" and not r["events"]:
        raise ValueError("the slip variant placed no event in this record")
    truth = truth_rear(base_pose)
    cfg = replay_config(geometry, float(np.abs(r["q"]).max()) + 0.05)
    poses, reasons = baseline_poses(t, r["counted"], r["q"], cfg, truth[0])
    clean = None
    if r["events"]:
        clean = position_error(baseline_poses(t, np.asarray(wheel_angles, float), r["q"], cfg, truth[0])[0], truth)
    gaps = int(np.sum(np.diff(t) > MAX_GAP_S))
    arms = {"baseline": {**score(t, poses, truth, r["events"], clean), "step_reasons": reasons}}
    q0 = (ZERO_ERROR_RAD if variant == "bias" else 0.0) - (0.0 if "zero" in ablate else ZERO_ERROR_RAD)  # believed zero
    play = PLAY_RAD if variant == "backlash" else 0.0
    gyro_taus = [math.inf] + [float(x) for x in taus]  # plan v5.2: tau_b = inf is the corrected arm everywhere
    step_at, window = None, None
    if variant == "bias":  # the step goes in at the first verified straight after the first block, found without it
        probe = gyro_poses(t, r["counted"], r["q"], cfg, truth[0], gyro_stream(t, truth, seed, None, imu_index, ablate), math.inf,
                           q0, play)
        step_at = probe[1]["first_straight_s"]
    imu = gyro_stream(t, truth, seed, step_at, imu_index, ablate)
    clean_imu = gyro_stream(t, truth, seed, None, imu_index, ablate) if r["events"] else None
    for tau in dict.fromkeys(gyro_taus):
        name = "gyro_tauinf" if math.isinf(tau) else f"gyro_tau{tau:g}"
        gp, trace = gyro_poses(t, r["counted"], r["q"], cfg, truth[0], imu, tau, q0, play)
        gclean = None
        if r["events"]:
            gclean = position_error(gyro_poses(t, np.asarray(wheel_angles, float), r["q"], cfg, truth[0], clean_imu,
                                               tau, q0, play)[0], truth)
        arm = {**score(t, gp, truth, r["events"], gclean), "corrected": trace["summary"]}
        if variant == "bias":
            if window is None:  # the gyro_tauinf arm runs first and fixes the window for both
                window = bias_window(t, trace, step_at)
            arm["bias_window"] = {**window, "heading_end_rad": heading_at(gp, truth, window["end_index"])} \
                if "end_index" in window else dict(window)
        if r["events"]:
            arm["slip_marks"] = mark_hits(t, trace, r["events"])
        arms[name] = arm
    return {"variant": variant, "seed": int(seed), "imu_index": int(imu_index), "ablate": sorted(ablate), "joint_gaps": gaps,
            "slip_kinds": sorted({e.kind for e in r["events"]}), "in_play_s": float(np.sum(np.diff(t)[r["in_play"][1:]])),
            "arms": arms}


def with_start_stand(t, wheel_angles, steering_lr, base_pose, seconds: float = START_STAND_S):
    """The record with ``seconds`` of standing at its first sample prepended, on its median sample spacing."""
    t = np.asarray(t, float)
    dt = float(np.median(np.diff(t)))
    n = int(round(seconds / dt))
    lead = t[0] - dt * np.arange(n, 0, -1)
    rows = [np.asarray(a, float) for a in (wheel_angles, steering_lr, base_pose)]
    return (np.concatenate((lead, t)), *(np.vstack((np.repeat(a[:1], n, 0), a)) for a in rows))


def with_mission_stops(t, wheel_angles, steering_lr, base_pose, radius_m: float, avoid=(),
                       every: float = MISSION_STOP_EVERY_S, seconds: float = MISSION_STOP_S,
                       search: float = MISSION_STOP_SEARCH_S, tail: float = MISSION_STOP_TAIL_S):
    """The record with a ``seconds`` stand inserted near every ``every`` s of its own clock (plan v5.2, 10.8 2), and the
    original stamps of the samples held. Within +- ``search`` s of each mark, a sample is eligible when each rear wheel
    moves at most ``MISSION_STOP_MAX_MPS`` and the truth turns at most ``MISSION_STOP_MAX_YAW_RAD_S`` (over
    ``SPEED_WINDOW_S``, every interval of the window: a reversal inside it does not cancel), each front wheel's
    steering moves at most ``MISSION_STOP_MAX_STEER_RAD`` in all over the window, and no event of ``avoid`` lies within
    ``MISSION_STOP_EVENT_MARGIN_S``; the eligible sample of lowest mean wheel speed is held and every later stamp moves
    ``seconds`` on. A mark with no eligible sample, or inside the last ``tail`` s, gets no stop."""
    t = np.asarray(t, float)
    rows = [np.asarray(a, float) for a in (wheel_angles, steering_lr, base_pose)]
    dt = float(np.median(np.diff(t)))
    n = int(round(seconds / dt))
    half = max(1, int(round(SPEED_WINDOW_S / dt / 2)))
    gap = np.diff(t)
    wheel_v = np.abs(np.diff(rows[0], axis=0)) * float(radius_m) / gap[:, None]  # per interval, (N-1, 2)
    yaw_rate = np.abs(np.diff(np.unwrap(truth_rear(rows[2])[:, 2]))) / gap
    steer_moved = np.abs(np.diff(rows[1], axis=0))

    def over_window(per_interval, reduce):
        """For each sample, ``reduce`` over the intervals from ``half`` before it to ``half`` after it."""
        pad = np.pad(per_interval, [(half, half)] + [(0, 0)] * (per_interval.ndim - 1), mode="edge")
        win = np.lib.stride_tricks.sliding_window_view(pad, 2 * half, axis=0)
        return reduce(win, axis=-1)

    v_max = over_window(wheel_v, np.max)  # (N, 2)
    ok = ((v_max.max(axis=1) <= MISSION_STOP_MAX_MPS) & (over_window(yaw_rate, np.max) <= MISSION_STOP_MAX_YAW_RAD_S)
          & (over_window(steer_moved, np.sum).max(axis=1) <= MISSION_STOP_MAX_STEER_RAD))
    wheel_v = over_window(wheel_v, np.mean)
    for e in avoid:
        ok &= (t < e.t0_s - MISSION_STOP_EVENT_MARGIN_S) | (t > e.t1_s + MISSION_STOP_EVENT_MARGIN_S)
    picks = []
    for k in range(1, int((t[-1] - t[0]) // every) + 1):
        mark = t[0] + every * k
        if mark > t[-1] - tail:
            break
        near = np.flatnonzero((np.abs(t - mark) <= search) & ok)
        if len(near):
            picks.append(int(near[np.argmin(wheel_v[near].mean(axis=1))]))
    out_t, out_rows, start, shift = [], [[] for _ in rows], 0, 0.0
    for i in picks:
        out_t += [t[start:i + 1] + shift, t[i] + shift + dt * np.arange(1, n + 1)]
        for o, a in zip(out_rows, rows):
            o += [a[start:i + 1], np.repeat(a[i:i + 1], n, 0)]
        start, shift = i + 1, shift + n * dt
    out_t.append(t[start:] + shift)
    for o, a in zip(out_rows, rows):
        o.append(a[start:])
    return (np.concatenate(out_t), *(np.vstack(o) for o in out_rows), [float(t[i]) for i in picks], n * dt)


def shift_events(events, held_s, stop_s: float) -> list:
    """The event table on the record with stops: each event moved on by ``stop_s`` per stop held before it (no event
    lies across a stop: ``with_mission_stops`` keeps its stops clear of them)."""
    out = []
    for e in events:
        before = sum(h < e.t0_s for h in held_s)
        assert before == sum(h < e.t1_s for h in held_s), "a mission stop inside a slip event"
        out.append(dataclasses.replace(e, t0_s=e.t0_s + before * stop_s, t1_s=e.t1_s + before * stop_s))
    return out


def verdict_taus(variant: str) -> tuple:
    """The straight-correction arms the verdict adds to ``gyro_tauinf`` (plan v5.2, 10.8 5): the chosen tau_b on the
    bias variant only."""
    return (BIAS_TAU_S,) if variant == "bias" else ()


def run_record(run: Path, variant: str, seed: int, taus=(), imu_index: int = 0,
               ablate: frozenset = frozenset()) -> dict:
    log = load_slam_log(run)
    geometry = json.loads((run / "result.json").read_text())["arguments"]["drive_geometry"]
    t = np.asarray(log["joint_stamps_s"], float)
    wheels = np.asarray(log["wheel_angles_rad"], float)[:, 2:4]
    # the slip table is drawn on the record's own clock (as in PR-1), the stops kept clear of it in every variant
    # (so the variants share their stops), then moved past them (Codex v5.2 P2-2)
    table = slip_events(t, wheels, float(geometry["wheel_radius_m"]), seed)
    *record, held, stop_s = with_mission_stops(t, wheels, np.asarray(log["steering_rad"], float),
                                               np.asarray(log["base_pose_world"], float),
                                               float(geometry["wheel_radius_m"]), avoid=table)
    out = replay_arrays(*with_start_stand(*record), geometry, variant, seed, taus, imu_index, ablate,
                        events=shift_events(table, held, stop_s) if variant == "slip" else None)
    marks = sum(1 for k in range(1, int((t[-1] - t[0]) // MISSION_STOP_EVERY_S) + 1)
                if t[0] + MISSION_STOP_EVERY_S * k <= t[-1] - MISSION_STOP_TAIL_S)
    out["mission_stops"] = {"marks": marks, "placed": len(held), "held_at_s": held}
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
    one.add_argument("--imu-index", type=int, default=0, help="the record's place in its batch list (a batch row's imu_index)")
    one.add_argument("--out", type=Path, required=True)
    many = sub.add_parser("batch")
    many.add_argument("--root", type=Path, required=True, help="the folder holding test_runs/live/...")
    many.add_argument("--list", choices=("dev", "verdict"), required=True)
    many.add_argument("--seeds", default=str(VERDICT_SEED), help="comma-separated slip seeds (dev only; the verdict uses its fixed seed)")
    many.add_argument("--taus", default=None,
                      help=f"dev only: comma-separated straight-correction arms beside gyro_tauinf, of {TAU_CHOICES_S} "
                           f"(the verdict adds only {BIAS_TAU_S:g}, on the bias variant)")
    many.add_argument("--variants", default=",".join(VARIANTS), help="dev only: a subset of the variants")
    many.add_argument("--ablate", default="", help=f"dev only: comma-separated sources left out of the IMU, of {ABLATIONS}")
    many.add_argument("--index", type=int, default=None,
                      help="run only this entry of the list (its imu_index stays its place in the list); a shard")
    many.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    if a.cmd == "run":
        rows = [run_record(a.run, a.variant, a.seed, verdict_taus(a.variant), a.imu_index)]
    else:
        runs = DEV_RUNS if a.list == "dev" else VERDICT_RUNS
        seeds = [int(s) for s in a.seeds.split(",")]
        taus = [float(x) for x in a.taus.split(",")] if a.taus else []
        if a.list == "verdict" and seeds != [VERDICT_SEED]:
            ap.error(f"the verdict list takes only its fixed seed {VERDICT_SEED} (plan 6)")
        if a.list == "verdict" and a.taus is not None:
            ap.error(f"the verdict list takes no --taus: gyro_tauinf, plus {BIAS_TAU_S:g} s on the bias variant (plan v5.2)")
        variants = a.variants.split(",")
        ablate = frozenset(x for x in a.ablate.split(",") if x)
        if not set(variants) <= set(VARIANTS) or not ablate <= set(ABLATIONS):
            ap.error("unknown variant or ablation")
        if a.list == "verdict" and (variants != list(VARIANTS) or ablate):
            ap.error("the verdict list runs every variant with the full IMU model (plan 6)")
        if not set(taus) <= set(TAU_CHOICES_S):
            ap.error(f"tau_b must be among {TAU_CHOICES_S} (gyro_tauinf always runs; plan 5.2)")
        rows = []
        for index, rel in enumerate(runs):
            if a.index is not None and index != a.index:
                continue
            for variant in variants:
                for seed in (seeds if variant == "slip" else seeds[:1]):
                    try:
                        rows.append(run_record(a.root / rel, variant, seed,
                                               verdict_taus(variant) if a.list == "verdict" else taus, index, ablate))
                    except Exception as exc:  # a missing record counts as a failure in the verdict (plan 6)
                        rows.append({"run": rel, "variant": variant, "seed": seed, "error": f"{type(exc).__name__}: {exc}"})
    a.out.write_text(json.dumps({"format": FORMAT, "rows": rows}, indent=1))
    failed = sum("error" in r for r in rows)
    print(f"{len(rows)} rows, {failed} failed -> {a.out}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
