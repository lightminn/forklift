"""TEST ONLY: did the mock demo do what the audience is shown (deploy/slurm/mock_demo.sbatch)? By the world's truth alone:
the pallet taken, set down by its place, the truck back at its own, nothing touched on the way.

    python judge_demo.py DIR DROP_X DROP_Y DROP_YAW HOME_X HOME_Y HOME_YAW      (m, m, deg; the pallet's front face)"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[2] / "src"), str(HERE), str(HERE.parent)]

import judge  # noqa: E402 -- its clearance reads world.boxes at the call: narrowed to those by the way
import world  # noqa: E402
from world import HALF_DEPTH, boxes  # noqa: E402


def main() -> int:
    d, (dx, dy, dw, hx, hy, hw) = Path(sys.argv[1]), map(float, sys.argv[2:8])
    events = [json.loads(e) for e in (d / "world/events.jsonl").read_text().splitlines()]
    t = np.genfromtxt(d / "world/truth.csv", delimiter=",", skip_header=1, invalid_raise=False)
    took = [e for e in events if e["event"] == "lifted"]
    left = [e for e in events if e["event"] == "lowered"]
    b, (x0, y0), (x1, y1) = boxes(), t[:, 1:3].min(axis=0) - 2.0, t[:, 1:3].max(axis=0) + 2.0
    near = b[(b[:, 1] > x0) & (b[:, 0] < x1) & (b[:, 3] > y0) & (b[:, 2] < y1)]
    world.boxes = lambda: near if len(near) else np.array([[99.0, 100.0, 99.0, 100.0]])
    r = {"taken": [e["taken"] for e in took], "carried": [e["carried"] for e in left],
         "fork_gap_m": [e["least_gap_m"] for e in events if e["event"] == "forks_out"], "wall_m": round(float(judge.clearance(t)), 3),
         "driven_m": round(float(np.abs(np.diff(t[:, 0]) * 1e-9 * t[1:, 4]).sum()), 1)}
    if left:
        x, y, w = left[-1]["pallet"]
        fx, fy = x - HALF_DEPTH * math.cos(w), y - HALF_DEPTH * math.sin(w)
        r["put_off"] = [round(math.hypot(fx - dx, fy - dy), 3), round(math.degrees(math.remainder(w - math.radians(dw), 2 * math.pi)), 1)]
    x, y, w = t[-1, 1:4]
    r["home_off"] = [round(math.hypot(x - hx, y - hy), 3), round(math.degrees(math.remainder(w - math.radians(hw), 2 * math.pi)), 1)]
    r["ok"] = bool(r["taken"] and all(r["taken"]) and len(r["carried"]) == len(r["taken"]) and all(r["carried"]) and min(r["fork_gap_m"], default=-1.0) >= 0.0 and r["wall_m"] > 0.0
                   and r["put_off"][0] < 0.35 and abs(r["put_off"][1]) < 12 and r["home_off"][0] < 0.35 and abs(r["home_off"][1]) < 12)
    (d / "judge.json").write_text(json.dumps(r, indent=1))
    print(json.dumps(r))
    return 0 if r["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
