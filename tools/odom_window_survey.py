#!/usr/bin/env python3
"""Where do the wheel-odometry errors between two SLAM-processed scans fall against slam_toolbox's search windows?
(PR-4 step 1, docs/plans/2026-12-09-real-slam-odom-trust.md.)

slam_toolbox localization predicts each processed scan's pose as the previous scan's corrected pose moved by the
odometry increment between the two, and searches a square of ``correlation_search_space_dimension`` (centred, so
+-half in world x and y) and an angle range of ``coarse_search_angle_offset`` around that prediction. This tool takes a
live localization session's joint record, synthesizes the real truck's wheel readings with PR-1's fault models
(``tools/odom_fault_replay.readings``: none / steering play / wheel slip), integrates them with today's RealOdometry, and
for each pair of consecutive processed scans (``bridge/records.jsonl`` status ``processed``) puts the previous scan at
its truth pose, moves it by the odometry increment and measures the prediction's world-frame error against the truth,
at the LiDAR origin (the session's ``meta.json`` ``laser`` mount; Karto searches around the sensor pose).
That is the error the matcher must absorb when the previous match was right (a lower bound otherwise). It also reports
the distance penalty factor at the truth's offset for the session's value and for the candidate (the factor at one
point, not the match's outcome), and the odometry-only drift at the rear axle over each SLAM hold.

No SLAM is run. Usage: odom_window_survey.py OUT.json SESSION_DIR... (SESSION_DIR holds run/ and bridge/).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from odom_fault_replay import (REAR_AXLE_OFFSET_M, baseline_poses, check_record, readings,  # noqa: E402
                               replay_config, truth_rear)
from forklift_core.live.spool import load_slam_log  # noqa: E402

FORMAT = "odom_window_survey/2"
SLIP_SEEDS = (0, 1, 2)
CANDIDATE_DISTANCE_VARIANCE = 1.0
PARAM_KEYS = ("correlation_search_space_dimension", "correlation_search_space_resolution", "coarse_search_angle_offset",
              "fine_search_angle_offset", "distance_variance_penalty", "angle_variance_penalty",
              "minimum_distance_penalty", "minimum_angle_penalty", "scan_buffer_size")
TICK_TOLERANCE_S = 0.02  # a processed scan's stamp must have a joint sample this near


def params_of(path: Path) -> dict:
    out = {}
    for line in path.read_text().splitlines():
        key, _, value = line.strip().partition(":")
        if key in PARAM_KEYS and value.strip():
            out[key] = float(value)
    missing = [k for k in PARAM_KEYS if k not in out]
    if missing:
        raise ValueError(f"{path}: missing {missing}")
    return out


def penalty(offset, variance, floor):
    """Karto 2.8.5: max(floor, 1 - 0.2 * offset^2 / variance^2) (the setter squares the YAML value)."""
    return np.maximum(floor, 1.0 - 0.2 * np.square(offset) / variance ** 2)


def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def to_frame(rear: np.ndarray, x_from_rear_m: float, yaw_rad: float = 0.0) -> np.ndarray:
    """Rear-axle poses moved to a point ``x_from_rear_m`` ahead on the centre line, turned by ``yaw_rad``."""
    return np.column_stack((rear[:, 0] + x_from_rear_m * np.cos(rear[:, 2]),
                            rear[:, 1] + x_from_rear_m * np.sin(rear[:, 2]), wrap(rear[:, 2] + yaw_rad)))


def predict_errors(odom: np.ndarray, truth: np.ndarray) -> np.ndarray:
    """(K-1, 3) world-frame (dx, dy, dyaw) of truth[k-1] moved by odom's increment k-1 -> k, minus truth[k]."""
    o0, o1, t0 = odom[:-1], odom[1:], truth[:-1]
    c, s = np.cos(o0[:, 2]), np.sin(o0[:, 2])
    dx, dy = o1[:, 0] - o0[:, 0], o1[:, 1] - o0[:, 1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy  # the increment in the previous odom frame
    dth = wrap(o1[:, 2] - o0[:, 2])
    ct, st = np.cos(t0[:, 2]), np.sin(t0[:, 2])
    px, py = t0[:, 0] + ct * lx - st * ly, t0[:, 1] + st * lx + ct * ly
    return np.column_stack((px - truth[1:, 0], py - truth[1:, 1], wrap(t0[:, 2] + dth - truth[1:, 2])))


def stats(err: np.ndarray, gaps: np.ndarray, p: dict, event_mask: np.ndarray | None) -> dict:
    half = p["correlation_search_space_dimension"] / 2
    axis = np.max(np.abs(err[:, :2]), axis=1)  # the square window's binding axis
    radial = np.hypot(err[:, 0], err[:, 1])
    ang = np.abs(err[:, 2])
    inside = (axis <= half) & (ang <= p["coarse_search_angle_offset"])
    out = {"intervals": int(len(err)), "gap_s": {"p50": float(np.median(gaps)), "max": float(gaps.max())},
           "axis_m": {"p50": float(np.median(axis)), "p95": float(np.percentile(axis, 95)), "max": float(axis.max())},
           "radial_m": {"p50": float(np.median(radial)), "p95": float(np.percentile(radial, 95)),
                        "max": float(radial.max())},
           "yaw_rad": {"p50": float(np.median(ang)), "p95": float(np.percentile(ang, 95)), "max": float(ang.max())},
           "outside_window": int(np.sum(~inside)), "outside_xy": int(np.sum(axis > half)),
           "outside_angle": int(np.sum(ang > p["coarse_search_angle_offset"])),
           "outside_half_window": int(np.sum(axis > half / 2))}
    for name, var in (("session", p["distance_variance_penalty"]), ("candidate", CANDIDATE_DISTANCE_VARIANCE)):
        f = penalty(np.minimum(radial, half * math.sqrt(2)), var, p["minimum_distance_penalty"])
        out[f"distance_factor_{name}"] = {"p50": float(np.median(f)), "min": float(f.min())}
    if event_mask is not None and event_mask.any():
        out["event_intervals"] = {"n": int(event_mask.sum()), "axis_max_m": float(axis[event_mask].max()),
                                  "yaw_max_rad": float(ang[event_mask].max()),
                                  "outside_window": int(np.sum(~inside[event_mask]))}
    return out


def hold_windows(result: dict, t_end: float) -> list[tuple[float, float, str]]:
    """(start, end, phase) of each SLAM hold: a ``hold`` event to the next release (the run's end if none)."""
    out, start = [], None
    for h in result.get("slam_summary", {}).get("holds", []):
        if h["event"].startswith("hold") and start is None:  # hold, hold_reapproach (D7)
            start = (float(h["time_s"]), h["phase"])
        elif h["event"].startswith("release") and start is not None:
            out.append((start[0], float(h["time_s"]), start[1]))
            start = None
    if start is not None:
        out.append((start[0], t_end, start[1]))
    return out


def hold_drift(t: np.ndarray, odom_b: np.ndarray, truth_b: np.ndarray, windows) -> dict:
    """The odometry-only error at each hold's release: truth at the hold's start moved by the odometry increment
    (rear axle, the point the runner controls)."""
    rows = []
    for t0, t1, phase in windows:
        i0, i1 = int(np.searchsorted(t, t0)), min(int(np.searchsorted(t, t1)), len(t) - 1)
        if i1 <= i0:
            continue
        e = predict_errors(odom_b[[i0, i1]], truth_b[[i0, i1]])[0]
        travel = float(np.sum(np.hypot(*np.diff(truth_b[i0:i1 + 1, :2], axis=0).T)))
        rows.append({"t0_s": t0, "t1_s": t1, "phase": phase, "travel_m": travel,
                     "error_m": float(math.hypot(e[0], e[1])), "yaw_rad": float(abs(e[2]))})
    err = [r["error_m"] for r in rows] or [0.0]
    return {"n": len(rows), "error_m_max": max(err), "error_m_p50": float(np.median(err)),
            "yaw_rad_max": max([r["yaw_rad"] for r in rows] or [0.0]), "rows": rows}


def survey(session: Path) -> dict:
    """Window statistics at the LiDAR origin (Karto searches around the sensor pose), hold drift at the rear axle."""
    run, bridge = session / "run", session / "bridge"
    meta = json.loads((run / "meta.json").read_text())
    offset = -float(meta["odometry_geometry"]["rear_axle_x_in_base_m"])
    if abs(offset - REAR_AXLE_OFFSET_M) > 1e-9:
        raise ValueError(f"{session}: rear axle offset {offset} differs from the replay's {REAR_AXLE_OFFSET_M}")
    p = params_of(bridge / "localization_params.yaml")
    result = json.loads((run / "result.json").read_text())
    geometry = result["arguments"]["drive_geometry"]
    log = load_slam_log(run)
    t = np.asarray(log["joint_stamps_s"], float)
    wheels = np.asarray(log["wheel_angles_rad"], float)[:, 2:4]
    steering = np.asarray(log["steering_rad"], float)
    base_pose = np.asarray(log["base_pose_world"], float)
    check_record(t, wheels, steering, base_pose)
    laser = meta["laser"]
    if any(abs(float(v)) > 1e-9 for v in laser["mount_xyz_m"][1:2]):
        raise ValueError(f"{session}: an off-centre LiDAR mount is not handled: {laser['mount_xyz_m']}")
    sensor_from_rear = REAR_AXLE_OFFSET_M + float(laser["mount_xyz_m"][0])
    sensor_yaw = float(laser.get("mount_yaw_rad", 0.0))
    stamps = np.array([r["stamp_s"] for r in map(json.loads, (bridge / "records.jsonl").read_text().splitlines())
                       if r["status"] == "processed"], float)
    idx = np.clip(np.searchsorted(t, stamps), 0, len(t) - 1)
    lower = np.clip(idx - 1, 0, len(t) - 1)
    idx = np.where(np.abs(t[lower] - stamps) < np.abs(t[idx] - stamps), lower, idx)
    tick_err = np.abs(t[idx] - stamps)
    keep = tick_err <= TICK_TOLERANCE_S
    idx, stamps = idx[keep], stamps[keep]
    if len(np.unique(idx)) != len(idx):
        raise ValueError(f"{session}: two processed scans map to one joint sample")
    truth_r = truth_rear(base_pose)
    truth_s = to_frame(truth_r, sensor_from_rear, sensor_yaw)[idx]
    windows = hold_windows(result, float(t[-1]))
    gaps = np.diff(stamps)
    out = {"session": session.parents[1].name if session.name.startswith("epoch_") else session.name, "params": p,
           "processed": int(len(stamps) + np.sum(~keep)), "processed_off_tick": int(np.sum(~keep)),
           "tick_error_max_s": float(tick_err.max()), "sensor_from_rear_m": sensor_from_rear,
           "duration_s": float(t[-1] - t[0]), "variants": {}}
    cases = [("none", 0), ("backlash", 0)] + [("slip", s) for s in SLIP_SEEDS]
    for variant, seed in cases:
        r = readings(t, wheels, steering, geometry, variant, seed)
        cfg = replay_config(geometry, float(np.abs(r["q"]).max()) + 0.05)
        poses, reasons = baseline_poses(t, r["counted"], r["q"], cfg, truth_r[0])
        err = predict_errors(to_frame(poses, sensor_from_rear, sensor_yaw)[idx], truth_s)
        mask = None
        if r["events"]:
            mask = np.zeros(len(err), bool)
            for e in r["events"]:
                mask |= (stamps[1:] >= e.t0_s) & (stamps[:-1] <= e.t1_s + 2.0)
        key = variant if variant != "slip" else f"slip_s{seed}"
        out["variants"][key] = {**stats(err, gaps, p, mask), "step_reasons": reasons,
                                "holds": hold_drift(t, poses, truth_r, windows),
                                "events": [{"kind": e.kind, "t0_s": e.t0_s, "t1_s": e.t1_s} for e in r["events"]]}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out")
    ap.add_argument("sessions", nargs="+")
    a = ap.parse_args(argv)
    rows = [survey(Path(s)) for s in a.sessions]
    Path(a.out).write_text(json.dumps({"format": FORMAT, "candidate_distance_variance": CANDIDATE_DISTANCE_VARIANCE,
                                       "rows": rows}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
