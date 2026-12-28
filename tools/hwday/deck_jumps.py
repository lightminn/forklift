"""How far the camera's reads of the pallet's deck jump from one to the next on the ways in of a recording: what
docs/plans/2026-12-25-next-power-on.md 7-2 is switched on by.

    python tools/hwday/deck_jumps.py FOLDER_OR_JSONL [...]

A line a way in. Each read's side at the forks' tips is taken less the wheels' own there, so that the truck's moving is no jump:
the largest step between two reads in a row, the most in a row more than OFF_M off on one side, and how far the place the steering
goes by, the middle of the last seven, moved at once. That last one says no: wrong reads took it with them, in a row or not. What
is wrong all along, or little by little, it does not see: that is the ruler's (row 7-1). The wheels' side is of the moment the read
came, not of its frame: a few mm where the truck comes in turned and the reads are slow.
Reads pallet_go.py's log (``tracked``) and the operating mode's run.jsonl (``deck_track``)."""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from forklift_core.survey.pallet_align import Sight, from_face  # noqa: E402

OFF_M = 0.015  # a third of the room beside a centred blade
BORNE, SIGHT_N = 3, 7  # wrong reads in a row the steering bears; the reads its place is the middle of


def ways_of(lines) -> list[list[tuple]]:
    """The reads of each way in: (the face by the camera, by the wheels, base_link to the tips)."""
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
        if r.get("face") and wheels and r.get("by") != "whole":  # the deck's own reads, which the insert is steered by
            x, y, w = r["face"]
            ways[-1].append(((x, y, w), tuple(wheels), x + (y * math.sin(w) - r.get("deck_tip_m", r["tip_m"])) / math.cos(w)))
    return ways


def sides(way) -> tuple[list[float], list[float]]:
    """(each read's, from the third on the steering's place's) side at the tips less the wheels' (m): the steering's own
    ``Sight`` given the reads again."""
    reads, place, sight, was = [], [], None, None
    for face, wheels, tip_x in way:
        sight = sight or Sight(tip_x)  # base_link stands for the axle: the tips are the same point from either
        cam, now = from_face(face, 0.0), from_face(wheels, 0.0)
        if was is not None:
            sight.rolled(was, now)
        was = now
        sight.took(cam)
        at = now[1] + tip_x * math.sin(now[2])
        reads.append(cam[1] + tip_x * math.sin(cam[2]) - at)
        if sight.pose is not None:
            place.append(sight.pose[1] + tip_x * math.sin(sight.pose[2]) - at)
    return reads, place


def jumps(way) -> dict:
    """``step``: the largest between neighbours; ``row``: the most in a row past OFF_M on one side of the reads' own line (the
    wheels' turn is counted wrong and lets them drift); ``place``: the most the steering's place moved in two reads."""
    side, at = sides(way)
    slope = statistics.median((b - a) / (j - i) for i, a in enumerate(side) for j, b in enumerate(side) if j > i)
    flat = [s - slope * i for i, s in enumerate(side)]
    mid, row, most, last = statistics.median(flat), 0, 0, 0
    for s in flat:
        now = (s - mid > OFF_M) - (s - mid < -OFF_M)
        row = 0 if not now else row + 1 if now == last else 1
        last, most = now, max(most, row)
    return {"n": len(side), "step": max(abs(b - a) for a, b in zip(side, side[1:])), "row": most,
            "place": max((abs(b - a) for k in (1, 2) for a, b in zip(at, at[k:])), default=0.0)}


def told(way) -> str:
    if len(way) < SIGHT_N:
        return f"자리가 나온 읽기 {len(way)} 장 — 적어서 판단 못 함. 7-2 를 켜지 않는다"
    j = jumps(way)
    return (f"읽기 {j['n']} 장, 이웃 사이 가장 큰 튐 {j['step'] * 1e3:.1f} mm, {OFF_M * 1e3:.0f} mm 넘게 벗어난 것이 이어진 개수 {j['row']}, "
            f"조향이 쓰는 자리의 튐 {j['place'] * 1e3:.1f} mm" + (" — 7-2 를 켜지 않는다" if j["place"] > OFF_M or j["row"] > BORNE else ""))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("paths", nargs="+", type=Path)
    found = 0
    for path in ap.parse_args(argv).paths:
        for file in sorted(path.rglob("*.jsonl")) if path.is_dir() else [path]:
            with file.open(errors="replace") as f:
                for i, way in enumerate(ways_of(f), 1):
                    found += 1
                    print(f"{file.name} {i}번째: {told(way)}")
    if not found:
        print("넣는 동안 읽은 기록이 없음")
    return 0 if found else 1


if __name__ == "__main__":
    sys.exit(main())
