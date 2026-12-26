"""How far the camera's reads of the pallet's deck jump from one to the next on the ways in of a recording: what
docs/plans/2026-12-25-next-power-on.md 7-2 is switched on by.

    python tools/hwday/deck_jumps.py FOLDER_OR_JSONL [...]

A line a way in. Each read's side at the forks' tips is taken less the wheels' own there, so that the truck's moving is no jump:
the largest step between two reads in a row, the farthest one from the middle of them all, and the most in a row more than
OFF_M from it on one side. The steering bears three wrong reads in a row and not four (docs/validation/2026-12-27-insert-deck-tracking.md).
Reads pallet_go.py's log (``tracked``) and the operating mode's run.jsonl (``deck_track``)."""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

OFF_M = 0.015  # a third of the room beside a centred blade
BORNE = 3


def ways_of(lines) -> list[list[float]]:
    """The reads of each way in as the camera's side less the wheels' (m, at the tips)."""
    ways, last = [], None
    for line in lines:
        if '"tracked"' not in line and '"deck_track' not in line:
            continue
        try:
            r = json.loads(line)
        except ValueError:  # the last line of a run cut off
            continue
        if r.get("t") == "deck_track_end":
            last = None
            continue
        if r.get("e") != "tracked" and r.get("t") != "deck_track":
            continue
        way = r.get("id", "operating")
        if way != last:
            ways.append([])
            last = way
        wheels = r.get("wheels_face") or r.get("by_map")
        if r.get("face") and wheels:
            x, y, w = r["face"]
            tip_x = x + (y * math.sin(w) - r["tip_m"]) / math.cos(w)
            ways[-1].append(r["side_m"] - (wheels[1] + (tip_x - wheels[0]) * math.tan(wheels[2])))
    return ways


def jumps(side: list[float]) -> dict:
    """``step``: the largest between neighbours; ``off``: the farthest from the middle; ``row``: the most in a row past OFF_M."""
    mid, row, most, way = statistics.median(side), 0, 0, 0
    for s in side:
        now = (s - mid > OFF_M) - (s - mid < -OFF_M)
        row = 0 if not now else row + 1 if now == way else 1
        way, most = now, max(most, row)
    return {"n": len(side), "step": max((abs(b - a) for a, b in zip(side, side[1:])), default=0.0),
            "off": max(abs(s - mid) for s in side), "row": most}


def told(side: list[float]) -> str:
    if len(side) < 3:
        return f"자리가 나온 읽기 {len(side)} 장 — 튐을 볼 수 없음"
    j = jumps(side)
    return (f"읽기 {j['n']} 장, 이웃 사이 가장 큰 튐 {j['step'] * 1e3:.1f} mm, 가운데에서 가장 먼 것 {j['off'] * 1e3:.1f} mm, "
            f"{OFF_M * 1e3:.0f} mm 넘게 벗어난 것이 이어진 개수 {j['row']}" + (f" — {BORNE} 개까지만 버틴다. 7-2 를 켜지 않는다" if j["row"] > BORNE else ""))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("paths", nargs="+", type=Path)
    found = 0
    for path in ap.parse_args(argv).paths:
        for file in sorted(path.rglob("*.jsonl")) if path.is_dir() else [path]:
            with file.open(errors="replace") as f:
                for i, side in enumerate(ways_of(f), 1):
                    found += 1
                    print(f"{file.name} {i}번째: {told(side)}")
    if not found:
        print("넣는 동안 읽은 기록이 없음")
    return 0 if found else 1


if __name__ == "__main__":
    sys.exit(main())
