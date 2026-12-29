"""What each round of an operating record took, beside the truck's two rounds of 2026-12-28 and the mock's.

    python tools/hwday/round_table.py RUN_FOLDER_OR_JSONL [...]

A folder: the newest run.jsonl in it. A round is one job of the person's, from its first drive to the pallet: what the truck tried again
by itself, and what it went on with after a person's look, is the same round. A round with no end of its own is told with its last
reason. A leg is a stretch driven one way in one drive: it ends where the truck really turned back or the drive ended, not where it
stood for a moment. Below the table: where the truck stood before the pallet, of the whole record. Reads only."""

from __future__ import annotations

import argparse
import json
import math
import sys
import unicodedata
from collections import Counter
from pathlib import Path
from statistics import median

DRIVEN = ("approach", "insert", "extract", "transport", "withdraw", "return_home")
STILL_MPS, BACK_M, END_M, STOP_M = 0.003, 0.02, 0.05, 0.002  # the last 2 mm are the stop's own creeping
KINDS = ("tick", "mission_result", "b_mission", "c_relook", "held_heading", "operator_wait", "recognition_observed", "docking_slam")
ROWS = (("reason", "끝"), ("total_s", "전체 (초)"), ("to_insert_s", "넣기 시작까지 (초)"), ("still_s", "서 있은 시간 (초)"),
        ("longest_still_s", "가장 오래 선 시간 (초)"), ("looks", "보기 수"), ("look_s", "보기 (초)"), ("look_took", "보기 한 번 (초)"), ("refused", "줄이 안 맞아 거절"),
        ("person", "사람을 부른 수"), ("waits", "조종 신호·누르기 기다림 수"), ("wait_s", "그 기다림 (초)"),
        ("legs", "구간 수, 모두"), ("approach_legs", "구간 수, 팔레트까지"), ("end_s", "구간 끝 5 cm (초)"),
        ("holds", "붙들기 수"), ("gyro_holds", "그 가운데 자이로"), ("bias_age_s", "치우침의 나이, 가장 긴 것 (초)"),
        ("wheels_why", "바퀴로 간 까닭"), ("in_turned", "넣는 동안 바퀴와 다르게 돈 것, SLAM / 자이로 (°)"))
# by this file: run_20261228_231039_4982 on the truck, and the middle of twelve mock rounds of the same night with the truck's errors
BEFORE: dict[str, dict] = {
    "12-28 실차 1판": {
        "reason": "complete", "total_s": 618.5, "to_insert_s": 431.4, "still_s": 310.6, "longest_still_s": 84.9,
        "looks": 12, "look_s": 113.5, "refused": 4, "person": 1, "waits": 0, "wait_s": 0, "legs": 22,
        "approach_legs": 17, "end_s": 99.4, "in_turned": "-0.30 / -0.03",
    },
    "12-28 실차 2판": {
        "reason": "complete", "total_s": 917.8, "to_insert_s": 705.7, "still_s": 497.8, "longest_still_s": 38.9,
        "looks": 25, "look_s": 342.6, "refused": 8, "person": 3, "waits": 2, "wait_s": 3.9, "legs": 36,
        "approach_legs": 27, "end_s": 167.5, "in_turned": "-0.27 / -0.04",
    },
    "모의 1판": {
        "reason": "6/6", "total_s": 240.8, "to_insert_s": 95.3, "still_s": 45.4, "longest_still_s": 6.8, "looks": 2,
        "look_s": 5.3, "refused": 0, "person": 0, "waits": 0, "wait_s": 0.0, "legs": 10.5, "approach_legs": 5.5,
        "end_s": 28.8, "holds": 3, "gyro_holds": 3, "bias_age_s": 77.3,
    },
    "모의 2판": {
        "reason": "6/6", "total_s": 237.2, "to_insert_s": 65.8, "still_s": 48.9, "longest_still_s": 6.8, "looks": 2,
        "look_s": 5.2, "refused": 0, "person": 0, "waits": 0, "wait_s": 0.0, "legs": 11, "approach_legs": 3,
        "end_s": 37.5, "holds": 3, "gyro_holds": 3, "bias_age_s": 46.5,
    },
}
# (what, looks, aside cm: middle, 10 %, 90 %, turned degrees: the same) of 2026-12-28 23:10 on the truck, the LiDAR's mounting 1.2 deg
# off, and of six mock runs of that night with it so and set right (docs/plans/2026-12-28-lidar-yaw-check.md)
STOOD = (("12-28 실차 (라이다 1.2° 틀어진 채)", 15, (2.0, -1.2, 8.0), (-0.4, -2.5, 2.6)),
         ("모의, 라이다 1.2° 틀어진 채", 21, (1.7, -0.7, 9.0), (0.2, -2.3, 1.6)),
         ("모의, 라이다 바로잡음", 49, (0.2, -2.9, 6.9), (-0.4, -2.9, 1.4)))


def load(path: Path) -> tuple[list[tuple], list[dict]]:
    """The ticks (s, phase, x, y, yaw) and the events of KINDS, each with its ``_s``."""
    ticks, events, rear = [], [], None
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if not any(f'"{k}"' in line[:60] for k in KINDS):
                continue
            try:
                q = json.loads(line)
            except ValueError:  # the last line of a run cut off
                continue
            if q.get("t") == "tick":
                rear = q.get("rear") or rear
                if q.get("odom") and q.get("ns"):
                    ticks.append((q["ns"] / 1e9, q.get("phase"), *q["odom"][:3]))
            elif q.get("t") in KINDS:
                q["_s"] = q["ns"] / 1e9 if q.get("ns") else ticks[-1][0] if ticks else 0.0
                q["_rear"] = rear
                events.append(q)
    return ticks, events


def rounds(ticks, events) -> list[tuple[float, float, str]]:
    """After a drive's end the look's own row (``c_relook``) comes when the job goes on; a next drive without one, or one begun
    while the person was still asked for, is a new job."""
    out, at, ended, relook = [], None, None, None
    for q in events:
        if q["t"] == "b_mission":
            if at is not None and ended is not None and relook in (None, "person"):
                out.append((at, *ended))
                at = None
            if at is None:
                at = q["_s"]
            ended = relook = None
        elif q["t"] == "c_relook":
            relook = q.get("state")
        elif q["t"] == "mission_result" and at is not None:
            ended, relook = (q["_s"], str(q.get("reason"))), None
            if ended[1] == "complete":
                out.append((at, *ended))
                at = ended = None
    if at is not None:
        last = max([at, *(t[0] for t in ticks[-1:])])
        out.append((at, last, "not_ended") if ended is None else (at, last if relook else ended[0], ended[1]))
    return out


def legs(ticks, drives=()) -> list[tuple[str, float]]:
    """(its stage, the seconds of its last END_M) of each leg; ``drives``: when each drive began."""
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
        if ticks[i][1] not in DRIVEN:
            i += 1
            continue
        k, new = i, min((d for d in drives if d > ticks[i][0]), default=math.inf)
        while k + 1 < len(ticks) and ticks[k + 1][1] == ticks[i][1] and ticks[k + 1][0] < new:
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


def look_took(looks: list[dict]) -> str | None:
    """The middle of what a look took from its asking (``took_ms`` of real_recognition.py), the most, and of the middle the reading."""
    took = [q["took_ms"] for q in looks if (q.get("took_ms") or {}).get("all") is not None]
    if not took:
        return None
    read = [t["read"] for t in took if t.get("read") is not None]
    s = lambda v: f"{v / 1000:.1f}"  # noqa: E731
    return f"{s(median(t['all'] for t in took))}, 최대 {s(max(t['all'] for t in took))}" + (f", 읽기 {s(median(read))}" if read else "")


def insert_turned(slams: list[dict], holds: list[dict]) -> str | None:
    """Of each way in, how far the truck turned beside its wheels by the SLAM's answers and by the gyro. 2026-12-28: the SLAM 0.12 to 0.52
    deg, all to one side, where the gyro had 0.04 and 0.11 -- the LiDAR's 1.2 deg perhaps, and then near 0 with that set right."""
    ways, out = [], []
    for q in slams:
        if q.get("phase") != "insert" or not q.get("received") or not q.get("applied"):
            continue
        if not ways or q["_s"] - ways[-1][-1]["_s"] > 5.0:
            ways.append([])
        ways[-1].append(q)
    for w in ways:
        n = max(len(w) // 10, 3)
        if len(w) < 2 * n:
            continue
        off = [math.degrees(math.remainder(q["received"][2] - q["applied"][2], math.tau)) for q in w]
        told = next((q for q in holds if q.get("phase") == "insert" and w[0]["_s"] < q["_s"] < w[-1]["_s"] + 5.0), None)
        # what the gyro turned is in the odometry already, and the SLAM's answer is beside that
        gyro = float(told["turned_deg"]) if told is not None and told.get("gyro_s") else None
        out.append(f"{median(off[-n:]) - median(off[:n]) + (gyro or 0.0):+.2f} / " + ("-" if gyro is None else f"{gyro:+.2f}"))
    return ", ".join(out) or None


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
    driven, holds = legs(at, [q["_s"] for q in of("b_mission")]), [q for q in of("held_heading") if q.get("phase") != "insert"]
    waits = [q for q in of("operator_wait") if q.get("event") != "again"]
    ages = [q["bias_age_s"] for q in holds if q.get("bias_age_s") is not None]
    why = Counter(str(q.get("why")) for q in holds if not q.get("gyro_s") or q.get("wheels_s"))
    inserted = next((t[0] for t in at if t[1] == "insert"), None)
    return {"reason": reason, "total_s": end - start, "to_insert_s": None if inserted is None else inserted - start, "still_s": still,
            "longest_still_s": longest, "looks": sum(q.get("state") == "observing" for q in looks), "look_s": look_s, "look_took": look_took([q for q in of("recognition_observed") if q.get("stage") == "C"]),
            "refused": sum(b.get("why") == "not_in_line" and a.get("state") == "observing" for a, b in zip(looks, looks[1:])),
            "person": sum(q.get("state") == "person" for q in looks), "waits": sum(q.get("event") == "start" for q in waits),
            "wait_s": sum(float(q.get("length_s") or 0.0) for q in waits), "legs": len(driven),
            "approach_legs": sum(p == "approach" for p, _ in driven), "end_s": sum(s for _, s in driven),
            "holds": len(holds) or None, "gyro_holds": sum(q.get("gyro_s", 0) > 0 for q in holds) if holds else None,
            "bias_age_s": max(ages, default=None), "wheels_why": ", ".join(f"{k} {n}" for k, n in why.items()) or None,
            "in_turned": insert_turned(of("docking_slam"), of("held_heading"))}


def table(columns: list[tuple[str, dict]]) -> str:
    wide = lambda s: sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)  # noqa: E731
    say = lambda v: "-" if v is None else f"{v:.1f}" if isinstance(v, float) else str(v)  # noqa: E731
    lines = [["", *(n for n, _ in columns)], *([name, *(say(c.get(key)) for _, c in columns)] for key, name in ROWS)]
    size = [max(wide(row[k]) for row in lines) for k in range(len(columns) + 1)]
    return "\n".join("  ".join(" " * (w - wide(v)) + v if k else v + " " * (w - wide(v)) for k, (v, w) in enumerate(zip(row, size)))
                     for row in lines)


def stood(events) -> tuple | None:
    """Where the truck stood before the pallet at the looks from there that read it: (looks, aside of the pallet's own axis in cm, + to
    its left as the truck goes in, turned from it in degrees), each as (middle, 10 %, 90 %)."""
    aside, turned = [], []
    for q in events:
        if q["t"] != "recognition_observed" or q.get("stage") != "C" or not q.get("clusters") or not q["_rear"]:
            continue
        c = q["clusters"][0]
        if c.get("votes", 0) < 2 or not c.get("face_map"):
            continue
        (x, y, yaw), (rx, ry, ryaw) = c["face_map"][:3], q["_rear"][:3]
        dx, dy = rx - x, ry - y
        if -(dx * math.cos(yaw) + dy * math.sin(yaw)) < 2.6:  # the rear axle to the face: a far look is not a stand before it
            aside.append(100 * (dy * math.cos(yaw) - dx * math.sin(yaw)))
            turned.append(math.degrees(math.remainder(ryaw - yaw, math.tau)))
    if not aside:
        return None
    share = lambda v: (median(v), *(sorted(v)[min(int(k * len(v)), len(v) - 1)] for k in (0.1, 0.9)))  # noqa: E731
    return len(aside), share(aside), share(turned)


def stood_table(rows) -> str:
    say = lambda v, unit: f"{v[0]:+.1f}{unit} ({v[1]:+.1f} ~ {v[2]:+.1f})"  # noqa: E731
    return "\n".join(["팔레트 앞에 선 자리: 옆(들어가는 쪽에서 보아 왼쪽이 +)과 방향의 가운데 값, 괄호는 10–90 %",
                      *(f"  {name}: 옆 {say(a, ' cm')}, 방향 {say(t, '°')}, 읽은 보기 {n}번" for name, n, a, t in rows)])


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", nargs="+", type=Path)
    ap.add_argument("--json", action="store_true", help="the rounds as JSON, without the ones before")
    a = ap.parse_args(argv)
    columns, stands = [], []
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
        if got and (where := stood(events)) is not None:
            stands.append((p.parent.name[-15:], *where))
    if a.json:
        print(json.dumps([c for _, c in columns], ensure_ascii=False))
    elif columns:
        print(table([*columns, *BEFORE.items()]))
        if stands:
            print("\n" + stood_table([*stands, *STOOD]))
    return 0 if columns else 1


if __name__ == "__main__":
    raise SystemExit(main())
