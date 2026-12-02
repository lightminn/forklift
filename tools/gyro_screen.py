"""Gyro plan v5 A4 (V-G0'): the offline screen of the standstill bias estimators -- development only, not a verdict.

The inputs are V-G2's second and third rounds' gyro surveys (``vg2b/gyro_s0-2``, ``vg2c/gyro_s3-5``): 120 Hz truth
attitude, rear wheel counts, ``drive_command_zero`` and measured steering. ``replay`` draws a new simulated gyro on one
of them (the model with the A1 pose-difference rate, its A2 warm-up from t_on 0 -- the saturating shape for a model
that names none, the fitted shape a G4 model names -- and one of the A3 estimators E0-E3), integrates the uncorrected
odometry on its heading through the runner's sampler and ``heading_step`` (``tools/p0a_measure.py
gyro_rear_odometry``, the age table's replay path) and compares it with the truth at the survey's node stamps
(``readback/dump/nodes.csv``), no alignment, the replay starting at the first truth rear axle -- the desk review's
comparison (docs/design/2026-10-22-d435i-imu-desk-review.md 2). As the runner does, the replay first stands at the
record's first pose until the first standstill bias (``preroll``: a gyro run holds its first control tick for it), then
follows the record; a replay that catches no bias in 60 s standing counts +inf. ``--estimator steering`` gives the
steering odometry on the same recorded counts. ``select`` applies the plan's fixed rule (9.3 A4) over exactly the six
records x seeds 2000-2009 on one model: the estimator with the smallest median heading maximum, the simpler one
(E0 < E1 < E2 < E3) when within 5 % of the smallest, a stop when all four medians are +inf. Recorded only: the
10 / 30 / 60 s relative heading error, the sensitivity with the random walk set to 0 (the same grid; it also takes the
walk term out of E2 / E3's Kalman variance growth), the accepted blocks and the wait for the first bias.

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
from tools.p0a_measure import FirstBiasMissing, gyro_mount_rotation, gyro_rear_odometry, rear_truth

FORMAT = "gyro_screen/1"
WINDOWS_S = (10.0, 30.0, 60.0)
SIMPLICITY = 0.05  # within 5 % of the smallest median: the simpler estimator
ORDER = ("E0", "E1", "E2", "E3")  # simplest first
ARMS = (*ESTIMATORS, "steering")
# 9.3 A4: the V-G2 second and third rounds' gyro surveys and the noise seeds, fixed before the results
SURVEYS = ("vg2b/gyro_s0", "vg2b/gyro_s1", "vg2b/gyro_s2", "vg2c/gyro_s3", "vg2c/gyro_s4", "vg2c/gyro_s5")
SEEDS = tuple(range(2000, 2010))
TICK_S = 1 / 120


def screen_model(base: GyroModel, estimator: str, *, walk_zero: bool = False) -> GyroModel:
    """The A4 model: A1 pose-difference rate, A2 warm-up from t_on 0 (the saturating shape when the model names none --
    the 10-27 model; a G4 model's fitted shape kept), the estimator under test."""
    model = dataclasses.replace(base, rate_source="pose_delta", warm_up=base.warm_up or "exponential",
                                warm_up_powered_s=0.0, bias_estimator=estimator,
                                **({"random_walk_dps_rts": 0.0} if walk_zero else {}))
    model.check()
    return model


def survey_name(path) -> str:
    """vg2b/gyro_s0 ... from a survey OUT path."""
    parts = Path(path).parts
    return "/".join(parts[-2:])


def read_nodes(path: Path) -> np.ndarray:
    import csv

    with open(path, newline="") as handle:
        return np.asarray([float(r["stamp_s"]) for r in csv.DictReader(handle)])


def node_rows(node_stamps: np.ndarray, joint_stamps: np.ndarray) -> np.ndarray:
    """Each node's joint row (nearest within half a physics step, as the survey's world check pairs them)."""
    if len(node_stamps) == 0 or not np.isfinite(node_stamps).all():
        raise ValueError("no nodes, or a node stamp that is not finite")
    tolerance = 0.5 * float(np.median(np.diff(joint_stamps)))
    right = np.clip(np.searchsorted(joint_stamps, node_stamps), 0, len(joint_stamps) - 1)
    left = np.clip(right - 1, 0, len(joint_stamps) - 1)
    nearest = np.where(np.abs(joint_stamps[left] - node_stamps) < np.abs(joint_stamps[right] - node_stamps), left, right)
    if np.any(np.abs(joint_stamps[nearest] - node_stamps) > tolerance):
        raise ValueError("a node stamp with no joint row within half a physics step")
    return nearest


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def errors(truth, odom, rows, tick_s: float = TICK_S) -> dict:
    """Position and heading maxima at the node rows, and the relative heading error over each window ending there (the
    window's start a whole number of ticks back: the record is checked continuous)."""
    position = np.hypot(odom[rows, 0] - truth[rows, 0], odom[rows, 1] - truth[rows, 1])
    yaw = np.abs(wrap(odom[rows, 2] - truth[rows, 2]))
    out = {"position_max_m": float(position.max()), "yaw_max_rad": float(yaw.max())}
    for w in WINDOWS_S:
        starts = rows - int(round(w / tick_s))
        keep = starts >= 0
        if not keep.any():
            out[f"relative_yaw_max_{w:.0f}s_rad"] = None
            continue
        r, s = rows[keep], starts[keep]
        out[f"relative_yaw_max_{w:.0f}s_rad"] = float(np.abs(wrap((odom[r, 2] - odom[s, 2]) - (truth[r, 2] - truth[s, 2]))).max())
    return out


def check_record(stamps, inputs, base_pose, command_zero, where) -> None:
    """A record the replay can take tick for tick: every array one row per tick and finite, the command flags booleans,
    the first row the session's first tick (the 60 s first-bias limit counts from the session's start) and the ticks
    1/120 s apart (the replay's heading step integrates a fixed 1/120 s; a missing tick would halve a turn)."""
    n = len(stamps)
    if np.asarray(command_zero).dtype != bool:
        raise ValueError(f"{where}: drive_command_zero is not boolean ({np.asarray(command_zero).dtype})")
    if n < 1 or abs(float(stamps[0]) - TICK_S) > 1e-6:
        raise ValueError(f"{where}: the first row is not the session's first tick ({stamps[0] if n else None} s)")
    arrays = {"increments": inputs["increments"], "steering": inputs["steering"], "base_pose_world": base_pose,
              "drive_command_zero": command_zero}
    for name, a in arrays.items():
        a = np.asarray(a)
        if len(a) != n:
            raise ValueError(f"{where}: {name} has {len(a)} rows for {n} ticks")
        if a.dtype.kind == "f" and not np.isfinite(a).all():
            raise ValueError(f"{where}: {name} is not finite")
    gaps = np.diff(stamps)
    if n < 2 or np.abs(gaps - TICK_S).max() > 1e-6:
        raise ValueError(f"{where}: ticks not 1/120 s apart (gaps {gaps.min():.6f}-{gaps.max():.6f} s)")


GEOMETRY_KEYS = ("wheelbase_m", "track_m", "wheel_radius_m", "rear_axle_x_in_base_m")


def record_digest(stamps, inputs, base_pose, command_zero, nodes_bytes: bytes, geometry: dict) -> str:
    """What a replay read: the arrays, the node stamps and the odometry geometry (one grid name, one record)."""
    digest = hashlib.sha256()
    for a in (np.asarray(stamps, float), np.asarray(inputs["increments"], float),
              np.asarray(inputs["steering"], float), np.asarray(base_pose, float), np.asarray(command_zero)):
        digest.update(np.ascontiguousarray(a).tobytes())
    digest.update(nodes_bytes)
    digest.update(json.dumps({k: float(geometry[k]) for k in GEOMETRY_KEYS}, sort_keys=True).encode())
    return digest.hexdigest()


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
    command_zero = np.asarray(log["drive_command_zero"])
    check_record(stamps, inputs, base_pose, command_zero, survey)
    nodes_csv = survey / "readback" / "dump" / "nodes.csv"
    return {"stamps": stamps, "inputs": inputs, "base_pose": base_pose, "command_zero": command_zero,
            "record_sha256": record_digest(stamps, inputs, base_pose, command_zero, nodes_csv.read_bytes(), g),
            "geometry": AckermannOdometryGeometry(g["wheelbase_m"], g["track_m"], g["wheel_radius_m"]),
            "truth": rear_truth(base_pose, float(g["rear_axle_x_in_base_m"])),
            "rows": node_rows(read_nodes(nodes_csv), stamps),
            "mount": result["arguments"]["perception_mount"]}


def replay(survey: Path, model_path: Path | None, estimator: str, seeds: list[int], walk_zero: bool) -> dict:
    data = load_survey(survey)
    rows, stamps, truth = data["rows"], data["stamps"], data["truth"]
    head = {"format": FORMAT, "survey": str(survey), "estimator": estimator, "nodes": int(len(rows)),
            "record_sha256": data["record_sha256"], "mount": data["mount"]}
    if estimator == "steering":
        odom = integrate_wheel_odometry_increments(stamps, data["inputs"]["increments"], data["inputs"]["steering"],
                                                   data["geometry"], initial_pose=tuple(truth[0]))
        return {**head, "replays": [{"seed": None, "ok": True, **errors(truth, odom, rows)}]}
    base, sha = GyroModel.load(model_path)
    model = screen_model(base, estimator, walk_zero=walk_zero)
    mount = gyro_mount_rotation(data["mount"])
    out = []
    for seed in seeds:
        info = {}
        try:
            odom, updates = gyro_rear_odometry(stamps, data["inputs"]["increments"], data["inputs"]["steering"],
                                               data["base_pose"], data["command_zero"], data["geometry"], truth[0],
                                               model, mount, seed, preroll=True, info=info)
        except FirstBiasMissing as exc:  # 9.3 A4: no first bias -> +inf; anything else is an error, not a score
            out.append({"seed": seed, "ok": False, "reason": str(exc), **info,
                        "position_max_m": math.inf, "yaw_max_rad": math.inf})
            continue
        out.append({"seed": seed, "ok": True, "accepted_blocks": int(updates), **info, **errors(truth, odom, rows)})
    return {**head, "model": str(model_path), "model_sha256": sha, "walk_zero": walk_zero, "preroll": True,
            "screen_model": {k: getattr(model, k) for k in ("rate_source", "warm_up", "warm_up_powered_s",
                                                            "bias_estimator", "random_walk_dps_rts")},
            "replays": out}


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
    by, cells, models, records, walks = {}, {}, set(), {}, set()
    for r in results:
        if r.get("format") != FORMAT:
            raise ValueError(f"not a {FORMAT} replay")
        name = survey_name(r["survey"])
        ident = (r.get("record_sha256"), r.get("nodes"), r.get("mount"))
        if ident[0] is None or records.setdefault(name, ident) != ident:
            raise ValueError(f"{name}: replays of different records (or one without its record hash)")
        if r["estimator"] != "steering":
            sm = r["screen_model"]
            if r.get("preroll") is not True:
                raise ValueError(f"{r['estimator']} {name}: not replayed with the standing warm-up (preroll)")
            if sm.get("bias_estimator") != r["estimator"]:
                raise ValueError(f"{r['estimator']} {name}: the model's estimator is {sm.get('bias_estimator')}")
            if r.get("walk_zero"):
                if sm.get("random_walk_dps_rts") != 0.0:
                    raise ValueError(f"{r['estimator']} {name}: a walk-zero replay with a random walk")
            else:
                walks.add(sm.get("random_walk_dps_rts"))  # the model's own walk, whatever it is (0 included)
        for x in r["replays"]:
            finite = math.isfinite(x["yaw_max_rad"])
            if x.get("ok") is not finite or (not finite and x["yaw_max_rad"] != math.inf):
                raise ValueError(f"{r['estimator']} {name} seed {x['seed']}: ok and the score disagree")
        if r["estimator"] != "steering":
            models.add((r.get("model_sha256"), json.dumps({k: v for k, v in r["screen_model"].items()
                                                           if k not in ("bias_estimator", "random_walk_dps_rts")},
                                                          sort_keys=True), r.get("preroll")))
        key = (r["estimator"], bool(r.get("walk_zero")))
        for x in r["replays"]:
            cell = (survey_name(r["survey"]), x["seed"])
            if cell in cells.setdefault(key, set()):
                raise ValueError(f"{key}: {cell} given twice")
            cells[key].add(cell)
            by.setdefault(key, []).append(x["yaw_max_rad"])
    medians = {e: median(by.get((e, False), [])) for e in ORDER}
    counts = {e: len(by.get((e, False), [])) for e in ORDER}
    out = {"format": FORMAT, "medians_rad": medians, "replays": counts,
           "failed_first_bias": {e: sum(v == math.inf for v in by.get((e, False), [])) for e in ORDER},
           "steering_median_rad": median(by.get(("steering", False), [])),
           "walk_zero_medians_rad": {e: median(by[(e, True)]) for e in ORDER if (e, True) in by},
           "records": {k: v[0] for k, v in sorted(records.items())}}
    grid = {(s, n) for s in SURVEYS for n in SEEDS}
    if len(models) != 1 or len(walks) != 1:
        raise ValueError(f"the gyro replays are not all on one model and screen setting: {sorted(map(str, models))}")
    out["model_sha256"] = next(iter(models))[0]
    for e in ORDER:
        if cells.get((e, False), set()) != grid:
            raise ValueError(f"{e}: the replays are not exactly the six records x seeds 2000-2009")
        if (e, True) in cells and cells[(e, True)] != grid:
            raise ValueError(f"{e} walk-zero: the replays are not exactly the six records x seeds 2000-2009")
    if cells.get(("steering", False), set()) != {(s, None) for s in SURVEYS}:
        raise ValueError("steering: not exactly one replay of each of the six records")
    if len({records[n][0] for n in SURVEYS}) != len(SURVEYS):
        raise ValueError("the six grid names are not six different records")
    # recorded only: whether the walk-zero sensitivity covers the whole grid for all four (9.6's 486 replays)
    out["walk_zero_complete"] = all(cells.get((e, True)) == grid for e in ORDER)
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
