"""TEST ONLY: the two-pallet run in one table (person_two.py): did both go up, down and the truck home, and how far the
world's pallets were from where the person placed them. ``complete`` is what it asks; the errors are recorded.

    python judge_two.py WORLD      WORLD/judge_two.json and the same on the screen"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import judge  # noqa: E402
import world  # noqa: E402

PALLET_HALF = (0.3, 0.4)  # the world's pallet along and across its entry


def outline(pose) -> tuple:
    """The axis-parallel box round a pallet (its drops lie along the axes but for a degree or so: a little large)."""
    x, y, yaw = pose
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    hx, hy = PALLET_HALF[0] * c + PALLET_HALF[1] * s, PALLET_HALF[0] * s + PALLET_HALF[1] * c
    return (x - hx, x + hx, y - hy, y + hy)


def clear_of(truth, rects, load=None) -> float | None:
    real = world.boxes
    world.boxes = lambda: np.array(rects)
    try:
        return judge.clearance(truth, load) if len(truth) else None
    finally:
        world.boxes = real


def main() -> int:
    w = Path(sys.argv[1])
    if not (w / "person_two.json").exists():
        print("no judgement: the person never had the console")
        return 1
    ev = [json.loads(x) for x in (w / "events.jsonl").read_text().splitlines()]
    truth = np.genfromtxt(w / "truth.csv", delimiter=",", skip_header=1, invalid_raise=False)
    person = json.loads((w / "person_two.json").read_text())
    of = lambda kind, rows=ev, key="event": [e for e in rows if e[key] == kind]  # noqa: E731
    put = of("put")
    cut = put[0]["mono_ns"] if put else math.inf
    out: dict = {"stopped": person.get("stopped"), "map_said": [{k: v for k, v in e.items() if k != "mono"}
                                                                 for e in of("the map says", person["events"], "what")],
                 "missions": [{k: e.get(k) for k in ("n", "end_reason", "took_s")}
                              for e in of("the mission ended", person["events"], "what")], "pallets": []}
    spans = [(-math.inf, cut), (cut, math.inf)]
    for (_pallet, drop, *_tried), (a, b) in zip(person["spots"], spans):
        up = [e for e in of("lifted") if a <= e["mono_ns"] < b]
        down = [e for e in of("lowered") if a <= e["mono_ns"] < b and e["carried"]]
        gaps = [e["least_gap_m"] for e in (*up, *of("forks_out")) if a <= e["mono_ns"] < b and e["least_gap_m"] is not None]
        row: dict = {"taken": [e["taken"] for e in up], "least_gap_m": min(gaps, default=None)}
        if up:
            dx, dy, yaw = up[-1]["pallet_in_rear"]
            row.update(fork_in_m=round(world.FORK_TIP_M - (dx - PALLET_HALF[0]), 3), side_m=round(dy, 4),
                       yaw_deg=round(math.degrees(yaw), 2))
        if up and down:
            x, y, yaw = down[-1]["pallet"]
            row["drop_error_m"] = round(math.hypot(x - drop[0], y - drop[1]), 4)
            row["drop_yaw_error_deg"] = round(math.degrees(math.remainder(yaw - math.radians(drop[2]), math.tau)), 2)
            carry = truth[(truth[:, 0] >= up[-1]["mono_ns"]) & (truth[:, 0] <= down[-1]["mono_ns"])]
            load = (dx - PALLET_HALF[0], dx + PALLET_HALF[0], PALLET_HALF[1] + abs(dy))
            row["clearance_loaded_m"] = judge.clearance(carry, load)
            if a == cut:  # past the first one, with the second on the forks
                row["loaded_to_first_m"] = clear_of(carry, [outline(put[0]["before"])], load)
        out["pallets"].append(row)
    out["clearance_m"] = judge.clearance(truth)
    if put:
        out["truck_to_first_m"] = clear_of(truth[truth[:, 0] >= cut], [outline(put[0]["before"])])
    down = of("world_down")
    out["world_whole"] = len(down) == 1 and down[0]["whole"] is True and not of("truth_late") and not of("put_refused")
    near = [out["clearance_m"], out.get("truck_to_first_m"), *(r.get(k) for r in out["pallets"]
            for k in ("least_gap_m", "clearance_loaded_m", "loaded_to_first_m"))]
    out["collision"] = min(v for v in near if v is not None) <= 0
    out["complete"] = bool(out["stopped"] is None and out["world_whole"] and [m["end_reason"] for m in out["missions"]]
                           == ["complete"] * 2 and all(r["taken"] == [True] and "drop_error_m" in r for r in out["pallets"]))
    out["what_this_is"] = "the MCU model and a made-up world: no measurement, no camera, no contact"
    (w / "judge_two.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0 if out["complete"] and not out["collision"] else 1


if __name__ == "__main__":
    sys.exit(main())
