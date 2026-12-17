"""TEST ONLY: the mock day's record in one table (docs/plans/2026-12-17-mock-day-chain.md 5): did it go to its end, and
how far the robot was from the truth. Only ``complete`` is judged; every error is recorded, none fails the day.

    python judge.py DIR      DIR/judge.json and the same on the screen
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
for p in ("src", "tests/integration/mock_day"):
    sys.path.insert(0, str(REPO / p))

MARKS = {"M1": 1.0, "M2": 2.5, "M3": 4.0}
# from the rear axle (sim/models/dls08_measured/parameters.yaml, rear_axle_x -0.34): the body to the carriage, the
# forks as one block (tip, outer half width)
BODY, FORKS = (-0.17, 0.93, 0.36), (0.93, 1.29, 0.214)
HALF_D, HALF_W = (0.1475, 0.2275) if os.environ.get("MOCK_KIND") == "bundled" else (0.3, 0.4)  # the pallet's
STEPS = {"config_day1", "survey", "hub_off", "build", "register", "config_s10", "hub_teleop", "look", "hub_operating",
         "operate", "hub_off2"}


def _json(path: Path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def _last_json(path: Path):
    for line in reversed(path.read_text(errors="replace").splitlines() if path.exists() else []):
        if line.startswith("{"):
            try:
                return json.loads(line)
            except ValueError:
                continue
    return None


def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def summary(e) -> dict:
    e = np.asarray(e)
    return {} if not len(e) else {"median": round(float(np.median(e)), 4), "p95": round(float(np.quantile(e, 0.95)), 4),
                                  "max": round(float(e.max()), 4)}


def clearance(truth: np.ndarray, load=None) -> float:
    """The smallest distance from the truck (body and forks, every 2 cm) to a wall or a block over the day (0: hit)."""
    from world import boxes

    edge = []
    for back, front, half in (BODY, FORKS, *([load] if load else [])):
        xs, ys = np.arange(back, front + 0.01, 0.02), np.arange(-half, half + 0.01, 0.02)
        edge += [(x, y) for x in xs for y in (-half, half)] + [(x, y) for x in (back, front) for y in ys]
    edge = np.array(edge)
    truth = truth[::5]  # 10 Hz
    c, s = np.cos(truth[:, 3])[:, None], np.sin(truth[:, 3])[:, None]
    px, py = truth[:, 1][:, None] + c * edge[:, 0] - s * edge[:, 1], truth[:, 2][:, None] + s * edge[:, 0] + c * edge[:, 1]
    best = np.inf
    for x0, x1, y0, y1 in boxes():
        best = min(best, float(np.hypot(np.maximum(np.maximum(x0 - px, px - x1), 0),
                                        np.maximum(np.maximum(y0 - py, py - y1), 0)).min()))
    return round(best, 3)


def main() -> int:
    d = Path(sys.argv[1])
    w = d / "world"
    steps = [x.split("\t") for x in (d / "steps.tsv").read_text().splitlines()]
    out: dict = {"steps": {n: {"exit": int(c), "s": int(t)} for n, c, t in steps}}
    truth = np.genfromtxt(w / "truth.csv", delimiter=",", skip_header=1, invalid_raise=False)
    out["clearance_m"] = clearance(truth)
    out["world"] = [json.loads(x) for x in (w / "events.jsonl").read_text().splitlines()]
    survey, operate = _json(w / "person_survey.json"), _json(w / "person_operate.json")
    if survey:
        out["survey"] = {"stopped": survey.get("stopped"),
                         "at_marks": [{k: v for k, v in e.items() if k != "mono"} for e in survey["events"]
                                      if e["what"].startswith(("stands", "the explorer ended"))]}
    ex = (_json(w / "explore.json") or {}).get("explore") or {}
    out["explore"] = {"end": ex.get("end"), "paused": (ex.get("paused") or {}).get("t"),
                      "lease_release": (ex.get("lease_release") or {}).get("t"), "keys": sorted(ex)[:40]}
    out["build"] = _last_json(d / "log" / "build.log")
    out["register"] = _last_json(d / "log" / "register.log")
    started = math.inf  # the operating run's first pose: the pallet is put down for it, after the survey drove there
    rp = w / "robot_pose.csv"
    if rp.exists():
        rows = [x.split(",") for x in rp.read_text().splitlines() if x.count(",") == 4]
        t = np.array([int(r[0]) for r in rows], float)
        started = t[0] if len(t) else math.inf
        pose, phase = np.array([[float(v) for v in r[1:4]] for r in rows]), np.array([r[4] for r in rows])
        want = np.stack([np.interp(t, truth[:, 0], truth[:, j]) for j in (1, 2, 3)], axis=1)
        dist, yaw = np.hypot(*(pose - want)[:, :2].T), np.degrees(np.abs(wrap(pose[:, 2] - want[:, 2])))
        out["robot_vs_truth"] = {"position_m": summary(dist), "yaw_deg": summary(yaw), "by_phase_position_m": {
            p: summary(dist[phase == p]) for p in dict.fromkeys(phase)}}
    if operate:
        out["field_recovery_at_start"] = operate.get("field_recovery_at_start")
        out["operate"] = {"stopped": operate.get("stopped"), "final": operate.get("final"),
                          "asked": [e for e in operate["events"] if e["what"] == "the truck asks"]}
    fin = (operate or {}).get("final") or {}
    lowered = [e for e in out["world"] if e["event"] == "lowered" and e.get("carried")]
    lifted = [e for e in out["world"] if e["event"] == "lifted"]
    gaps = [e.get("least_gap_m") for e in out["world"] if e["event"] in ("lifted", "forks_out")
            and e["mono_ns"] >= started]
    if lifted:
        e = lifted[-1]
        dx, dy, yaw = e["pallet_in_rear"]
        out["insertion"] = {"fork_in_m": round(FORKS[1] - (dx - HALF_D), 3), "side_m": round(dy, 4),
                            "yaw_deg": round(math.degrees(yaw), 2), "taken": e["taken"], "least_gaps_m": gaps}
        if e["taken"]:  # with the pallet on: its own outline, over the carry
            end = min([x["mono_ns"] for x in lowered if x["mono_ns"] > e["mono_ns"]] or [truth[-1, 0]])
            carry = truth[(truth[:, 0] >= e["mono_ns"]) & (truth[:, 0] <= end)]
            out["clearance_loaded_m"] = clearance(carry, (dx - HALF_D, dx + HALF_D, HALF_W + abs(dy))) if len(carry) else None
    truth_bad = [e for e in out["world"] if e["event"] == "truth_late"]
    modes = [_json(p) or {} for p in sorted(w.glob("person_mode_*.json"))]
    out["stops_not_confirmed"] = [m["stop_not_confirmed"] for m in modes if m.get("stop_not_confirmed")]
    touched = min([out["clearance_m"], *(g for g in gaps if g is not None),
                   *([out["clearance_loaded_m"]] if out.get("clearance_loaded_m") is not None else [])]) <= 0
    out["collision"] = bool(touched)
    if lowered:
        x, y, yaw = lowered[-1]["pallet"]
        out["drop_error"] = {"m": round(math.hypot(x - 4.0, y + 1.5), 4),
                             "yaw_deg": round(float(np.degrees(wrap(yaw + math.pi / 2))), 2)}
    # complete: every step went through, the run's own verdict is a clean end (exit 0: the record whole, DISARM confirmed),
    # the pallet really went up and down, and the explorer really covered and came back
    out["complete"] = bool(steps and all(int(c) in ((0, 1, 5) if n == "build" else (0,)) for n, c, _ in steps)
                           and {n for n, *_ in steps} == STEPS
                           and (out["build"] or {}).get("registrable") is True
                           and ex.get("end") in ("complete", "partial") and out["explore"]["paused"] == "ack"
                           and out["explore"]["lease_release"] == "ack" and fin.get("exit") == 0
                           and fin.get("last_result") == {"outcome": "done", "reason": "complete"}
                           and fin.get("closing") == "confirmed" and lowered
                           and not truth_bad and not out["stops_not_confirmed"])
    out["what_this_is"] = "a mock day on the MCU model: no measurement, no camera, no contact (plan 2026-12-17 3, 6)"
    out["waived"] = [json.loads(x) for x in (w / "waived.jsonl").read_text().splitlines()] \
        if (w / "waived.jsonl").exists() else []
    out["truck_values"] = {n: len(v) for n, v in (_json(w / "truck_values.json") or {}).items()}
    before = (d / "bundles.before").read_bytes()
    out["other_bundles_unchanged"] = bool(before) and before == (d / "bundles.after").read_bytes()
    out["refused_starts"] = [x for m in modes for x in m.get("refused_starts", [])]
    out["registered"] = bool((out["register"] or {}).get("registration_id")) and out["register"]["registration_id"] == (
        _json(d / "home" / "maps" / "current_site.json") or {}).get("registration_id")
    down = [e for e in out["world"] if e["event"] == "world_down"]
    out["world_whole"] = len(down) == 1 and down[0].get("whole") is True
    out["complete"] = bool(out["complete"] and out["other_bundles_unchanged"] and out["registered"] and out["world_whole"])
    (d / "judge.json").write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str))
    print(json.dumps(out, ensure_ascii=False, indent=1, default=str))
    return 0 if out["complete"] else 1


if __name__ == "__main__":
    sys.exit(main())
