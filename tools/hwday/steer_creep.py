"""How much of an operating run the wheels crept behind the steering, and what moved the steering's target
(docs/plans/2026-12-25-steady-follow.md).

    python tools/hwday/steer_creep.py ~/hwday/operating/run_*/run.jsonl

A line a stage: its seconds, the share of its ticks with the motor more than 0.05 rad from its target (the wheels go at a
quarter then), the target's jumps of more than 0.08 rad a minute and how many of them came with a new correction of the
SLAM, and those corrections' sizes at the truck.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

BEHIND_RAD, JUMP_RAD, TICK_S = 0.05, 0.08, 0.05  # the creep rule's threshold; a target's jump; the longest gap in a row


def _moved(a, b) -> tuple[float, float]:
    """(m, rad) the truck was moved between two rows by a new correction alone."""
    turn = [r["rear"][2] - r["odom"][2] for r in (a, b)]
    c, s = math.cos(turn[0]), math.sin(turn[0])
    dx, dy = (b["odom"][i] - a["odom"][i] for i in (0, 1))
    return (math.hypot(b["rear"][0] - a["rear"][0] - (c * dx - s * dy), b["rear"][1] - a["rear"][1] - (s * dx + c * dy)),
            abs(math.remainder(turn[1] - turn[0], math.tau)))


def _at(values, share: float) -> float:
    return sorted(values)[int(share * (len(values) - 1))] if values else 0.0


def summary(lines) -> dict:
    """The rows of each stage as the module says."""
    stages = defaultdict(list)
    for line in lines:
        if '"tick"' not in line[:60]:
            continue
        row = json.loads(line)
        steer = row.get("steer") or {}
        if row.get("odom") and row.get("rear") and steer.get("motor_target_rad") is not None and steer.get("q_rad") is not None:
            stages[row["phase"]].append({"t": float(row["core_t"]), "q": float(steer["q_rad"]),
                                         "target": float(steer["motor_target_rad"]), "odom": row["odom"], "rear": row["rear"]})
    out = {}
    for phase, rows in stages.items():
        pairs = [(a, b) for a, b in zip(rows, rows[1:]) if 0.0 < b["t"] - a["t"] < TICK_S]
        seconds = sum(b["t"] - a["t"] for a, b in pairs)
        if not seconds:
            continue
        moved = [_moved(a, b) for a, b in pairs]
        new = [m for m in moved if m[0] > 1e-5 or m[1] > 1e-5]
        jumps = [m[0] > 1e-5 or m[1] > 1e-5 for (a, b), m in zip(pairs, moved) if abs(b["target"] - a["target"]) > JUMP_RAD]
        out[phase] = {"seconds": round(seconds, 1),
                      "behind": round(sum(abs(r["target"] - r["q"]) > BEHIND_RAD for r in rows) / len(rows), 3),
                      "jumps_per_min": round(60 * len(jumps) / seconds, 1), "jumps_on_a_correction": sum(jumps),
                      "corrections_per_s": round(len(new) / seconds, 1),
                      "correction_mm": [round(1e3 * _at([m[0] for m in new], p), 1) for p in (0.5, 0.95)],
                      "correction_mrad": [round(1e3 * _at([m[1] for m in new], p), 1) for p in (0.5, 0.95)]}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("run", type=Path, nargs="+", help="run.jsonl")
    for path in ap.parse_args(argv).run:
        print(path)
        with path.open(errors="replace") as f:
            for phase, r in summary(f).items():
                print(f"  {phase:12s} {r['seconds']:6.1f} s  steering behind {r['behind']:.0%}  target jumps {r['jumps_per_min']:.0f}/min "
                      f"({r['jumps_on_a_correction']} with a correction)  corrections {r['corrections_per_s']}/s, half within "
                      f"{r['correction_mm'][0]} mm {r['correction_mrad'][0]} mrad, 95 % within {r['correction_mm'][1]} mm "
                      f"{r['correction_mrad'][1]} mrad")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
