"""What each round of an operating record took, beside the truck's two rounds of 2026-12-28 and the mock's.

    python tools/hwday/round_table.py RUN_FOLDER_OR_JSONL [...]

A folder: the newest run.jsonl in it. A round goes from its first drive to the pallet to the job's own end; one that did not end is
told too. A leg is a stretch driven one way: it ends where the truck really turned back or its driving ended, not where the command
was zero for a moment. Reads only."""

from __future__ import annotations

import argparse
import json
import math
import sys
import unicodedata
from collections import Counter
from pathlib import Path

OWN_ENDS = {"approach_only_done", "b_plan_changed", "cusp_off_tolerance"}  # a drive's end that is not the job's
DRIVEN = ("approach", "insert", "extract", "transport", "withdraw", "return_home")
STILL_MPS, BACK_M, END_M, STOP_M = 0.003, 0.02, 0.05, 0.002  # the last 2 mm are the stop's own creeping
KINDS = ("tick", "mission_result", "b_mission", "c_relook", "held_heading")
ROWS = (("reason", "끝"), ("total_s", "전체 (초)"), ("to_insert_s", "넣기 시작까지 (초)"), ("still_s", "서 있은 시간 (초)"),
        ("longest_still_s", "가장 오래 선 시간 (초)"), ("looks", "보기 수"), ("look_s", "보기 (초)"), ("refused", "줄이 안 맞아 거절"),
        ("person", "사람을 부른 수"), ("legs", "구간 수, 모두"), ("approach_legs", "구간 수, 팔레트까지"), ("end_s", "구간 끝 5 cm (초)"),
        ("holds", "붙들기 수"), ("gyro_holds", "그 가운데 자이로"), ("bias_age_s", "치우침의 나이, 가장 긴 것 (초)"),
        ("wheels_why", "바퀴로 간 까닭"))
# by this file: run_20261228_231039_4982 on the truck, and the middle of twelve mock rounds of the same night with the truck's errors
BEFORE: dict[str, dict] = {
    "12-28 실차 1판": {
        "reason": "complete", "total_s": 618.5, "to_insert_s": 431.4, "still_s": 310.6, "longest_still_s": 84.9,
        "looks": 12, "look_s": 113.5, "refused": 4, "person": 1, "legs": 22, "approach_legs": 17, "end_s": 99.2,
    },
    "12-28 실차 2판": {
        "reason": "complete", "total_s": 917.8, "to_insert_s": 705.7, "still_s": 497.8, "longest_still_s": 38.9,
        "looks": 25, "look_s": 342.6, "refused": 8, "person": 3, "legs": 37, "approach_legs": 28, "end_s": 167.1,
    },
    "모의 1판": {
        "reason": "6/6", "total_s": 240.8, "to_insert_s": 95.3, "still_s": 45.4, "longest_still_s": 6.8, "looks": 2,
        "look_s": 5.3, "refused": 0, "person": 0, "legs": 10.5, "approach_legs": 5.5, "end_s": 28.8, "holds": 3,
        "gyro_holds": 3, "bias_age_s": 77.3,
    },
    "모의 2판": {
        "reason": "6/6", "total_s": 237.2, "to_insert_s": 65.8, "still_s": 48.9, "longest_still_s": 6.8, "looks": 2,
        "look_s": 5.2, "refused": 0, "person": 0, "legs": 11, "approach_legs": 3, "end_s": 37.5, "holds": 3,
        "gyro_holds": 3, "bias_age_s": 46.5,
    },
}


def load(path: Path) -> tuple[list[tuple], list[dict]]:
    """The ticks (s, phase, x, y, yaw, permit) and the events of KINDS, each with its ``_s``."""
    ticks, events = [], []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if not any(f'"{k}"' in line[:60] for k in KINDS):
                continue
            try:
                q = json.loads(line)
            except ValueError:  # the last line of a run cut off
                continue
            if q.get("t") == "tick":
                if q.get("odom") and q.get("ns"):
                    ticks.append((q["ns"] / 1e9, q.get("phase"), *q["odom"][:3], q.get("permit")))
            elif q.get("t") in KINDS:
                q["_s"] = q["ns"] / 1e9 if q.get("ns") else ticks[-1][0] if ticks else 0.0
                events.append(q)
    return ticks, events


def rounds(ticks, events) -> list[tuple[float, float, str]]:
    out, at = [], None
    for q in events:
        if q["t"] == "b_mission" and at is None:
            at = q["_s"]
        elif q["t"] == "mission_result" and at is not None and q.get("reason") not in OWN_ENDS:
            out.append((at, q["_s"], str(q.get("reason"))))
            at = None
    if at is not None and ticks:
        out.append((at, ticks[-1][0], "not_ended"))
    return out


def legs(ticks) -> list[tuple[str, float]]:
    """(its stage, the seconds of its last END_M) of each leg."""
    way, out, i = [0.0], [], 0
    for a, b in zip(ticks, ticks[1:]):
        way.append(way[-1] + (b[2] - a[2]) * math.cos(b[4]) + (b[3] - a[3]) * math.sin(b[4]))

    def done(first: int, last: int, sign: int) -> None:
        end = way[last] - sign * STOP_M
        stop = next(m for m in range(first, last + 1) if (way[m] - end) * sign >= 0)
        near = stop
        while near > first and (way[stop] - way[near]) * sign < END_M:
            near -= 1
        out.append((ticks[first][1], ticks[stop][0] - ticks[near][0]))

    while i < len(ticks):
        if ticks[i][1] not in DRIVEN or ticks[i][5] != "DRIVING":
            i += 1
            continue
        k = i
        while k + 1 < len(ticks) and ticks[k + 1][5] == "DRIVING" and ticks[k + 1][1] == ticks[i][1]:
            k += 1
        first, sign, far = i, 0, i
        for m in range(i, k + 1):
            if sign == 0:
                if abs(way[m] - way[first]) > 0.03:
                    sign, far = (1 if way[m] > way[first] else -1), m
            elif (way[m] - way[far]) * sign > 0:
                far = m
            elif (way[far] - way[m]) * sign > BACK_M:
                done(first, far, sign)
                first, sign, far = far, -sign, m
        if sign:
            done(first, far, sign)
        i = k + 1
    return out


def tell(ticks, events, start: float, end: float, reason: str) -> dict:
    at = [t for t in ticks if start < t[0] <= end]
    of = lambda kind: [q for q in events if q["t"] == kind and start <= q["_s"] <= end]  # noqa: E731
    still = longest = run = 0.0
    for a, b in zip(at, at[1:]):
        dt = b[0] - a[0]
        if math.hypot(b[2] - a[2], b[3] - a[3]) < STILL_MPS * dt:
            still, run = still + dt, run + dt
            longest = max(longest, run)
        elif dt > 0:
            run = 0.0
    looks = of("c_relook")
    look_s = sum(b["_s"] - a["_s"] for a, b in zip(looks, looks[1:]) if a.get("state") == "observing")
    driven, holds = legs(at), of("held_heading")
    ages = [q["bias_age_s"] for q in holds if q.get("bias_age_s") is not None]
    why = Counter(str(q.get("why")) for q in holds if not q.get("gyro_s") or q.get("wheels_s"))
    inserted = next((t[0] for t in at if t[1] == "insert"), None)
    return {"reason": reason, "total_s": end - start, "to_insert_s": None if inserted is None else inserted - start, "still_s": still,
            "longest_still_s": longest, "looks": sum(q.get("state") == "observing" for q in looks), "look_s": look_s,
            "refused": sum(b.get("why") == "not_in_line" and a.get("state") == "observing" for a, b in zip(looks, looks[1:])),
            "person": sum(q.get("state") == "person" for q in looks), "legs": len(driven),
            "approach_legs": sum(p == "approach" for p, _ in driven), "end_s": sum(s for _, s in driven),
            "holds": len(holds) or None, "gyro_holds": sum(q.get("gyro_s", 0) > 0 for q in holds) if holds else None,
            "bias_age_s": max(ages, default=None), "wheels_why": ", ".join(f"{k} {n}" for k, n in why.items()) or None}


def table(columns: list[tuple[str, dict]]) -> str:
    wide = lambda s: sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)  # noqa: E731
    say = lambda v: "-" if v is None else f"{v:.1f}" if isinstance(v, float) else str(v)  # noqa: E731
    lines = [["", *(n for n, _ in columns)], *([name, *(say(c.get(key)) for _, c in columns)] for key, name in ROWS)]
    size = [max(wide(row[k]) for row in lines) for k in range(len(columns) + 1)]
    return "\n".join("  ".join(" " * (w - wide(v)) + v if k else v + " " * (w - wide(v)) for k, (v, w) in enumerate(zip(row, size)))
                     for row in lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", nargs="+", type=Path)
    ap.add_argument("--json", action="store_true", help="the rounds as JSON, without the ones before")
    a = ap.parse_args(argv)
    columns = []
    for p in a.run:
        if p.is_dir():
            found = sorted(p.rglob("run.jsonl"), key=lambda f: f.stat().st_mtime)
            if not found:
                print(f"{p}: run.jsonl 이 없습니다", file=sys.stderr)
                return 1
            p = found[-1]
        ticks, events = load(p)
        got = [tell(ticks, events, *r) for r in rounds(ticks, events)]
        if not got:
            print(f"{p}: 운용 모드로 달린 판이 없습니다", file=sys.stderr)
        columns += [(f"{p.parent.name[-15:]} {k + 1}판", c) for k, c in enumerate(got)]
    if a.json:
        print(json.dumps([c for _, c in columns], ensure_ascii=False))
    elif columns:
        print(table([*columns, *BEFORE.items()]))
    return 0 if columns else 1


if __name__ == "__main__":
    raise SystemExit(main())
