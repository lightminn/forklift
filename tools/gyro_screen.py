"""Gyro plan v5 A4 (V-G0'): the offline screen of the standstill bias estimators -- development only, not a verdict.

The inputs are V-G2's second and third rounds' gyro surveys (``vg2b/gyro_s0-2``, ``vg2c/gyro_s3-5``): 120 Hz truth
attitude, rear wheel counts, ``drive_command_zero`` and measured steering. ``replay`` draws a new simulated gyro on one
of them (the model with the A1 pose-difference rate, the A2 saturating warm-up from t_on 0 and one of the A3
estimators E0-E3), integrates the uncorrected odometry on its heading through the runner's sampler and
``heading_step`` (``tools/p0a_measure.py gyro_rear_odometry``, the age table's replay path) and compares it with the
truth at the survey's node stamps (``readback/dump/nodes.csv``), no alignment -- the desk review's comparison
(docs/design/2026-10-22-d435i-imu-desk-review.md 2). ``--estimator steering`` gives the steering odometry on the same
recorded counts. ``select`` applies the plan's fixed rule (9.3 A4): the estimator with the smallest median heading
maximum over 6 records x 10 seeds, a replay without a first bias counting +inf, the simpler one (E0 < E1 < E2 < E3)
when within 5 % of the smallest, a stop when all four medians are +inf. Recorded only: the 10 / 30 / 60 s relative
heading error, the sensitivity with the random walk set to 0, the accepted blocks.

These six runs mix the old gyro arm's failures and stalls: they stand for neither transport nor start-up, and there is
no SLAM correction here -- the screen picks an estimator, it does not stand in for stage C.

    python -m tools.gyro_screen replay --survey <OUT> --model <yaml> --estimator E0 --seeds 2000-2009 --out r.json
    python -m tools.gyro_screen select r_*.json --out select.json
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
from forklift_core.localization.encoders import encoder_odometry_inputs
from forklift_core.localization.gyro import ESTIMATORS, GyroModel
from forklift_core.localization.wheel_odometry import AckermannOdometryGeometry, integrate_wheel_odometry_increments
from tools.p0a_measure import gyro_mount_rotation, gyro_rear_odometry, rear_truth

FORMAT = "gyro_screen/1"
WINDOWS_S = (10.0, 30.0, 60.0)
SIMPLICITY = 0.05  # within 5 % of the smallest median: the simpler estimator
ORDER = ("E0", "E1", "E2", "E3")  # simplest first
ARMS = (*ESTIMATORS, "steering")


def screen_model(base: GyroModel, estimator: str, *, walk_zero: bool = False) -> GyroModel:
    """The A4 model: A1 pose-difference rate, A2 exponential warm-up from t_on 0, the estimator under test."""
    model = dataclasses.replace(base, rate_source="pose_delta", warm_up="exponential", warm_up_powered_s=0.0,
                                bias_estimator=estimator,
                                **({"random_walk_dps_rts": 0.0} if walk_zero else {}))
    model.check()
    return model


def read_nodes(path: Path) -> np.ndarray:
    import csv

    with open(path, newline="") as handle:
        return np.asarray([float(r["stamp_s"]) for r in csv.DictReader(handle)])


def node_rows(node_stamps: np.ndarray, joint_stamps: np.ndarray) -> np.ndarray:
    """Each node's joint row (nearest within half a physics step, as the survey's world check pairs them)."""
    tolerance = 0.5 * float(np.median(np.diff(joint_stamps)))
    right = np.clip(np.searchsorted(joint_stamps, node_stamps), 0, len(joint_stamps) - 1)
    left = np.clip(right - 1, 0, len(joint_stamps) - 1)
    nearest = np.where(np.abs(joint_stamps[left] - node_stamps) < np.abs(joint_stamps[right] - node_stamps), left, right)
    if np.any(np.abs(joint_stamps[nearest] - node_stamps) > tolerance):
        raise ValueError("a node stamp with no joint row within half a physics step")
    return nearest


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def errors(stamps, truth, odom, rows) -> dict:
    """Position and heading maxima at the node rows, and the relative heading error over each window ending there."""
    position = np.hypot(odom[rows, 0] - truth[rows, 0], odom[rows, 1] - truth[rows, 1])
    yaw = np.abs(wrap(odom[rows, 2] - truth[rows, 2]))
    out = {"position_max_m": float(position.max()), "yaw_max_rad": float(yaw.max())}
    for w in WINDOWS_S:
        starts = np.searchsorted(stamps, stamps[rows] - w)
        keep = stamps[rows] - w >= stamps[0]
        if not keep.any():
            out[f"relative_yaw_max_{w:.0f}s_rad"] = None
            continue
        r, s = rows[keep], starts[keep]
        out[f"relative_yaw_max_{w:.0f}s_rad"] = float(np.abs(wrap((odom[r, 2] - odom[s, 2]) - (truth[r, 2] - truth[s, 2]))).max())
    return out


def load_survey(survey: Path) -> dict:
    run = survey / "epoch_1" / "run"
    log = load_slam_log(run)
    meta = json.loads((run / "meta.json").read_text())
    result = json.loads((run / "result.json").read_text())
    g = meta["odometry_geometry"]
    stamps = np.asarray(log["joint_stamps_s"], float)
    inputs = encoder_odometry_inputs(log, meta)  # the run's own recorded counts, checked
    if inputs["kind"] != "increments":
        raise SystemExit(f"{survey}: not a team-spec encoder run ({inputs['kind']})")
    if "drive_command_zero" not in log:
        raise SystemExit(f"{survey}: no drive_command_zero (recorded before the gyro build)")
    base_pose = np.asarray(log["base_pose_world"], float)
    return {"stamps": stamps, "inputs": inputs, "base_pose": base_pose, "command_zero": log["drive_command_zero"],
            "geometry": AckermannOdometryGeometry(g["wheelbase_m"], g["track_m"], g["wheel_radius_m"]),
            "truth": rear_truth(base_pose, float(g["rear_axle_x_in_base_m"])),
            "rows": node_rows(read_nodes(survey / "readback" / "dump" / "nodes.csv"), stamps),
            "mount": result["arguments"]["perception_mount"]}


def replay(survey: Path, model_path: Path | None, estimator: str, seeds: list[int], walk_zero: bool) -> dict:
    data = load_survey(survey)
    rows, stamps, truth = data["rows"], data["stamps"], data["truth"]
    head = {"format": FORMAT, "survey": str(survey), "estimator": estimator, "nodes": int(len(rows))}
    if estimator == "steering":
        odom = integrate_wheel_odometry_increments(stamps, data["inputs"]["increments"], data["inputs"]["steering"],
                                                   data["geometry"], initial_pose=tuple(truth[0]))
        return {**head, "replays": [{"seed": None, "ok": True, **errors(stamps, truth, odom, rows)}]}
    base, sha = GyroModel.load(model_path)
    model = screen_model(base, estimator, walk_zero=walk_zero)
    mount = gyro_mount_rotation(data["mount"])
    out = []
    for seed in seeds:
        try:
            odom, updates = gyro_rear_odometry(stamps, data["inputs"]["increments"], data["inputs"]["steering"],
                                               data["base_pose"], data["command_zero"], data["geometry"], truth[0],
                                               model, mount, seed)
        except Exception as exc:  # no first bias (late, or the truck moved before it) or a gyro fault: +inf
            out.append({"seed": seed, "ok": False, "reason": f"{type(exc).__name__}: {exc}",
                        "position_max_m": math.inf, "yaw_max_rad": math.inf})
            continue
        out.append({"seed": seed, "ok": True, "accepted_blocks": int(updates), **errors(stamps, truth, odom, rows)})
    return {**head, "model": str(model_path), "model_sha256": sha, "walk_zero": walk_zero,
            "screen_model": {k: getattr(model, k) for k in ("rate_source", "warm_up", "warm_up_powered_s",
                                                            "bias_estimator", "random_walk_dps_rts")},
            "mount": data["mount"], "replays": out}


def median(values: list[float]) -> float:
    v = sorted(values)
    if not v:
        return math.nan
    n = len(v)
    if n % 2:
        return v[n // 2]
    a, b = v[n // 2 - 1], v[n // 2]
    return a if a == b else (a + b) / 2


def select(results: list[dict]) -> dict:
    """The 9.3 A4 rule over the main replays (random walk as modelled)."""
    by, cells = {}, {}
    for r in results:
        if r.get("format") != FORMAT:
            raise ValueError(f"not a {FORMAT} replay")
        key = (r["estimator"], bool(r.get("walk_zero")))
        for x in r["replays"]:
            cell = (r["survey"], x["seed"])
            if cell in cells.setdefault(key, set()):
                raise ValueError(f"{key}: {cell} given twice")
            cells[key].add(cell)
            by.setdefault(key, []).append(x["yaw_max_rad"])
    medians = {e: median(by.get((e, False), [])) for e in ORDER}
    counts = {e: len(by.get((e, False), [])) for e in ORDER}
    out = {"format": FORMAT, "medians_rad": medians, "replays": counts,
           "failed_first_bias": {e: sum(v == math.inf for v in by.get((e, False), [])) for e in ORDER},
           "steering_median_rad": median(by.get(("steering", False), [])),
           "walk_zero_medians_rad": {e: median(by[(e, True)]) for e in ORDER if (e, True) in by}}
    if any(counts[e] == 0 for e in ORDER) or len({frozenset(cells.get((e, False), ())) for e in ORDER}) != 1:
        out.update(choice=None, reason=f"the four estimators do not cover the same records and seeds: {counts}")
        return out
    if all(medians[e] == math.inf for e in ORDER):
        out.update(choice=None, reason="all four medians +inf: stop and report (no C registration)")
        return out
    best = min(medians[e] for e in ORDER)
    choice = next(e for e in ORDER if medians[e] <= best * (1 + SIMPLICITY))
    out.update(choice=choice, smallest=best)
    return out


def _seeds(text: str) -> list[int]:
    if "-" in text:
        a, b = text.split("-")
        return list(range(int(a), int(b) + 1))
    return [int(x) for x in text.split(",")]


def _jsonable(x):
    if isinstance(x, float) and not math.isfinite(x):
        return "inf" if x > 0 else ("-inf" if x < 0 else "nan")
    if isinstance(x, dict):
        return {k: _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    return x


def _unjson(x):
    if x in ("inf", "-inf", "nan"):
        return float(x)
    if isinstance(x, dict):
        return {k: _unjson(v) for k, v in x.items()}
    if isinstance(x, list):
        return [_unjson(v) for v in x]
    return x


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("replay")
    r.add_argument("--survey", type=Path, required=True, help="a V-G2 gyro survey's OUT")
    r.add_argument("--model", type=Path, help="the gyro model YAML (not for --estimator steering)")
    r.add_argument("--estimator", choices=ARMS, required=True)
    r.add_argument("--seeds", default="2000-2009")
    r.add_argument("--walk-zero", action="store_true", help="the random walk set to 0 (recorded sensitivity)")
    r.add_argument("--out", type=Path, required=True)
    s = sub.add_parser("select")
    s.add_argument("results", type=Path, nargs="+")
    s.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    if args.cmd == "replay":
        if (args.estimator == "steering") == (args.model is not None):
            ap.error("--model is for a gyro estimator, and a gyro estimator needs it")
        if args.estimator == "steering" and args.walk_zero:
            ap.error("--walk-zero is for a gyro estimator")
        report = replay(args.survey, args.model, args.estimator, _seeds(args.seeds), args.walk_zero)
    else:
        report = select([_unjson(json.loads(p.read_text())) for p in args.results])
        report["inputs"] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in args.results}
    args.out.write_text(json.dumps(_jsonable(report), indent=1, allow_nan=False))
    print(json.dumps(_jsonable({k: v for k, v in report.items() if k != "replays"})))
    return 0


if __name__ == "__main__":
    sys.exit(main())
