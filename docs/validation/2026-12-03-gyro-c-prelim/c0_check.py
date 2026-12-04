"""C0 smoke check of the preliminary C (plan v5 9.4: arguments, model hash, age table accepted, A0's set-up match,
the survey bundle written and read back; not judged). Uses tools/gyro_v5_judge.py's own readers and A0 check.

    python c0_check.py --repo SNAP --riib STEER_OUT GYRO_OUT --survey STEER_OUT GYRO_OUT [--json out.json]
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--repo", type=Path, required=True)
ap.add_argument("--riib", nargs=2, type=Path, required=True)
ap.add_argument("--survey", nargs=2, type=Path, required=True)
ap.add_argument("--json", type=Path)
args = ap.parse_args()
sys.path.insert(0, str(args.repo))
from tools import gyro_v5_judge as J  # noqa: E402

MODEL_SHA = "cde2a678af8a6aed388c01b5a4bdd0e5ec6b70f4244735bdabfcd4396587341e"


def du(p: Path) -> int:
    return int(subprocess.run(["du", "-sb", str(p)], capture_output=True, text=True).stdout.split()[0])


def attempts(p: Path) -> list:
    return sorted(str(q) for q in p.parent.glob(p.name + ".attempt*"))


out = {}
cb = {arm: J.read_run("cb", p) for arm, p in zip(J.ARMS, args.riib)}
out["riib"] = {
    "setup_mismatch": J.setup_mismatch("cb", cb["steer"], cb["gyro"], args.repo),
    "runs": {arm: {
        "bytes": du(args.riib[i]), "attempt_dirs": attempts(args.riib[i]),
        "metrics": J.cb_metrics(cb[arm]),
        "gyro_model_sha256": ((cb[arm]["result"] or {}).get("gyro_model") or {}).get("sha256"),
        "defaults_gyro": {k: v for k, v in (cb[arm]["defaults"] or {}).items() if k.startswith("GYRO")},
        "scene_file": (cb[arm]["defaults"] or {}).get("SCENE_FILE"),
        "bottom_deck": (cb[arm]["defaults"] or {}).get("BOTTOM_DECK"),
        "gyro_heading": (cb[arm]["result"] or {}).get("gyro_heading"),
    } for i, arm in enumerate(J.ARMS)}}
ca = {arm: J.read_run("ca", p) for arm, p in zip(J.ARMS, args.survey)}
out["survey"] = {
    "setup_mismatch": J.setup_mismatch("ca", ca["steer"], ca["gyro"], args.repo),
    "runs": {arm: {
        "bytes": du(args.survey[i]),
        "comparable": J.comparable_map(ca[arm], "factory"),
        "metrics": J.ca_metrics(ca[arm], "factory"),
        "report_ok": {k: ((ca[arm]["report"] or {}).get(k) or {}).get("ok") if k != "bundle_written"
                      else (ca[arm]["report"] or {}).get(k)
                      for k in ("bundle_written", "finalize", "world", "start", "coverage", "cost", "moving", "nodes")},
        "coverage_tour": {k: ((ca[arm]["report"] or {}).get("coverage") or {}).get(k) for k in
                          ("tour_scene_matches", "judged_matches_tour", "tour_sha256")},
        "tour": (ca[arm]["report"] or {}).get("tour"),
        "world": {k: ((ca[arm]["report"] or {}).get("world") or {}).get(k) for k in
                  ("nodes", "paired", "position_max_m", "yaw_max_rad")},
        "env_gyro": {k: v for k, v in (ca[arm]["env"] or {}).items() if k.startswith("GYRO")},
        "gyro_model_sha256": ((ca[arm]["result"] or {}).get("gyro_model") or {}).get("sha256"),
        "failure_reason": (ca[arm]["result"] or {}).get("failure_reason"),
    } for i, arm in enumerate(J.ARMS)}}
for kind in ("riib", "survey"):
    g = out[kind]["runs"]["gyro"]
    out[kind]["gyro_model_matches"] = g["gyro_model_sha256"] == MODEL_SHA
text = json.dumps(J._jsonable(out), indent=1, default=str)
print(text)
if args.json:
    args.json.write_text(text)
