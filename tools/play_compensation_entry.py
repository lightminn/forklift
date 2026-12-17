#!/usr/bin/env python3
"""The hardware day's row 4 / 4a values -> vehicle.yaml ``steering_control.play_compensation`` (plan
docs/plans/2026-12-12-real-play-compensation.md D1; order sheet rows 4 and 4a).

Row 4 gives each side's half play against the day's straight zero (``--half-up`` / ``--half-down``), each side's error
bound (``--e-up`` / ``--e-down``: the repeats' spread + the ruler + q0's uncertainty + the reading lag x the steering
rate) and the full play's upper bound (``--full-play-upper``: the largest repeat plus its error). Each row 4a record
(``tools/steer_play_learn_replay.py --floor-play-rad ... --out learn.json``) is given with the condition it was driven
in, ``--learn unloaded_forward=PATH`` (repeat for every condition measured). A condition is listed only when its
record is clean (both sides complete, not at the cap, no uncrossed or mismatched metres, the crossing ``crossed``) and
its learned halves lie within each side's error bound of row 4's; another condition stays off (PROBLEM on stderr, the
truck runs it as before, lead 2026-12-12 partial use). The entry is printed as YAML and read back through
the operating parser against ``--vehicle``; the run's assembly checks the outline margin (e about 0.010 rad or less
passes at today's stop model and speed cap, with the 5 mrad settle band added). Exit 0: the entry printed (conditions left off are told on stderr); 1: no entry (nothing on stdout)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))

from forklift_core.plant.real_play import CONDITIONS, play_for_vehicle, unmeasured_error_rad  # noqa: E402
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD, load_real_vehicle  # noqa: E402

MEASURED_ARGS = ("half_up", "half_down", "e_up", "e_down", "full_play_upper")


def learn_problems(cond: str, r: dict, half: dict, e: dict) -> list[str]:
    out = []
    for side in ("up", "down"):
        s = r["sides"][side]
        if s["verdict"] != "complete":
            out.append(f"{cond}: {side} not complete")
        if s["at_cap"]:
            out.append(f"{cond}: {side} at the cap")
        if s["uncrossed_m"] != 0 or s["mismatch_m"] != 0:
            out.append(f"{cond}: {side} uncrossed {s['uncrossed_m']} m, mismatch {s['mismatch_m']} m")
        learned = float(r["learner"][f"half_{side}_rad"])
        if abs(learned - half[side]) > e[side]:
            out.append(f"{cond}: {side} learned {learned:.4f} rad, row 4 {half[side]:.4f} rad: more than e "
                       f"{e[side]:.4f} apart")
    if r["crossing"]["verdict"] != "crossed":
        out.append(f"{cond}: crossing {r['crossing']['verdict']} (give --floor-play-rad to the replay)")
    return out


def entry_for(args) -> tuple[dict | None, list[str]]:
    half = {"up": args.half_up, "down": args.half_down}
    e = {"up": args.e_up, "down": args.e_down}
    problems, conds, seen = [], [], {}
    for item in args.learn:
        cond, _, path = item.partition("=")
        if cond not in CONDITIONS or not path:
            problems.append(f"--learn {item}: COND=PATH with COND one of {list(CONDITIONS)}")
            continue
        r = json.loads(Path(path).read_text(encoding="utf-8"))
        # the IMU record the replay read is the drive (Codex PR-2a r2 P2: the teleop log spans the whole console session)
        key = (r.get("inputs") or {}).get("imu_sha256") or str(Path(path).resolve())
        if key in seen or cond in seen.values():
            # one drive is one condition: the same record (or a condition given twice) never counts twice (Codex
            # PR-2a r1 P2)
            problems.append(f"{cond}: {path} is the same record or condition as {seen.get(key, cond)}'s")
            continue
        seen[key] = cond
        got = learn_problems(cond, r, half, e)
        problems += got
        if not got:
            conds.append(cond)
    if not conds:
        problems.append("no condition with a clean row 4a record")
        return None, problems  # an unclean condition beside a clean one stays off, warned (partial use)
    entry = {"mode": "fixed", "half_up_rad": args.half_up, "half_down_rad": args.half_down,
             "full_play_upper_rad": args.full_play_upper, "mechanism_end_rad": args.mechanism_end,
             "conditions": sorted(conds, key=CONDITIONS.index),
             "evidence": {"record": args.record, "e_up_rad": args.e_up, "e_down_rad": args.e_down,
                          "cross_check": {"complete": True, "crossed": True, "at_cap": False, "uncrossed_m": 0.0,
                                          "mismatch_m": 0.0},
                          "lead_agreement": args.lead},
             "provenance": {"source": args.source, "measured": True, "until": "remeasured"}}
    try:
        play_for_vehicle(entry, load_real_vehicle(args.vehicle))
    except ValueError as err:
        return None, problems + [f"the parser refuses it: {err}"]
    return entry, problems


def unmeasured_entry(args) -> dict:
    """The day's fallback (order sheet, "before the pallet" item 1): one half both ways in every condition, named as not
    measured; its error bound is the larger of no play at all and the widest play the stop bounds assume."""
    half = float(args.unmeasured)
    e = unmeasured_error_rad(half)
    entry = {"mode": "fixed", "half_up_rad": half, "half_down_rad": half, "full_play_upper_rad": STEERING_BACKLASH_RAD,
             "mechanism_end_rad": args.mechanism_end, "conditions": list(CONDITIONS),
             "evidence": {"record": args.record, "e_up_rad": e, "e_down_rad": e, "cross_check": None,
                          "lead_agreement": args.lead},
             "provenance": {"source": args.source, "measured": False, "until": "remeasured"}}
    play_for_vehicle(entry, load_real_vehicle(args.vehicle))
    return entry


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for name in ("half-up", "half-down", "e-up", "e-down", "full-play-upper"):
        ap.add_argument(f"--{name}", type=float)
    ap.add_argument("--unmeasured", type=float, metavar="HALF_RAD",
                    help="the day's fallback when the play could not be measured: this half both ways, no measured value")
    ap.add_argument("--mechanism-end", type=float, default=0.529, help="rad, measured 2026-12-08")
    ap.add_argument("--learn", action="append", default=[], help="COND=row 4a learn.json (repeatable)")
    ap.add_argument("--record", required=True, help="the day's record folder (row 4 sheet and 4a learn.json)")
    ap.add_argument("--lead", required=True, help="the lead's agreement, e.g. 'lead 2026-12-20'")
    ap.add_argument("--source", required=True, help="provenance source, e.g. hwday_2026_12_20_row4_row4a")
    ap.add_argument("--vehicle", type=Path, default=REPO / "config/real/vehicle.yaml")
    a = ap.parse_args(argv)
    given = [f"--{n.replace('_', '-')}" for n in MEASURED_ARGS if getattr(a, n) is not None]
    if a.unmeasured is not None:
        if given or a.learn:
            ap.error(f"--unmeasured takes no measured value beside it: {', '.join(given + ['--learn'] * bool(a.learn))}")
        try:
            entry, problems = unmeasured_entry(a), []
        except ValueError as err:
            entry, problems = None, [f"the parser refuses it: {err}"]
    elif len(given) < len(MEASURED_ARGS):
        ap.error("a measured entry needs " + ", ".join(f"--{n.replace('_', '-')}" for n in MEASURED_ARGS))
    else:
        entry, problems = entry_for(a)
    for p in problems:
        print(f"PROBLEM: {p}", file=sys.stderr)
    if entry is None:
        return 1
    import yaml

    print(yaml.safe_dump({"play_compensation": entry}, sort_keys=False, default_flow_style=None), end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())
