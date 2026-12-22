#!/usr/bin/env python3
"""One line for each goal of a goto session: the place corrected on its way (plan 2026-12-22-goto-live-fix.md).

    python tools/hwday/goto_live_view.py <record folder>     # goto_drive.json, and teleop.jsonl for the gaps between its state rows

The switch, read as each goal begins (no restart), beside the drive map:
    touch <drive map folder>/goto_live_fix_off      # off: stand and look every 2.5 m
    rm    <drive map folder>/goto_live_fix_off      # on
"""

from __future__ import annotations

import json
import sys
from pathlib import Path


def cycles(record: Path) -> list:
    """(host s, ms since the cycle before) of the record's state rows: the STATEs one 50 Hz cycle read
    share their time."""
    out, last = [], None
    if record.is_file():
        with record.open(encoding="utf-8") as f:
            for line in f:
                if '"t": "state"' not in line:
                    continue
                try:
                    t = int(json.loads(line)["host_ns"]) / 1e9
                except (ValueError, KeyError, TypeError):
                    continue  # the last line of a session cut off
                if last is not None and t > last:
                    out.append((t, 1e3 * (t - last)))
                last = t
    return out


def pct(values, q):
    v = sorted(values)
    return v[min(len(v) - 1, int(q * len(v)))] if v else None


def lines(report: dict, gaps: list) -> list[str]:
    g = report.get("goto") or {}
    out = []
    for n, goal in enumerate(g.get("goals") or [], 1):
        t0, t1 = goal.get("began_s"), goal.get("ended_s")
        if t0 is None or t1 is None:
            out.append(f"{n}. {goal.get('end')}: 시간 기록 없음")
            continue
        rows = [r for r in g.get("live") or [] if t0 <= r["stamp_s"] <= t1]
        took = [r for r in rows if r["taken"] == "yes"]
        ms = [r["ms"] for r in rows]
        text = (f"{n}. 달리며 보정 {'끔' if not goal.get('live_fix') else '켬' if goal.get('live_ready') else '켬(출발 때 아직 준비 전)'} | {goal.get('end')}"
                f"{'' if goal.get('reason') is None else '(' + str(goal['reason']) + ')'} {t1 - t0:.0f} s, 중간에 선 횟수 "
                f"{max(0, int(goal.get('stands') or 0) - 1)}")
        if goal.get("belief_error_m") is not None:
            text += f", 차가 믿는 도착 오차 {100 * goal['belief_error_m']:.1f} cm"
        if rows:
            why = {}
            for r in rows:
                if r["taken"] != "yes":
                    why[r["taken"]] = why.get(r["taken"], 0) + 1
            text += (f" | 받아들임 {len(took)}/{len(rows)}{'' if not why else ' ' + str(why)}, 맞춤 한 번 중앙값 "
                     f"{pct(ms, 0.5):.0f} 최대 {max(ms):.0f} ms, 한 번에 어긋난 최대 "
                     f"{100 * max((r.get('shift_m', 0.0) for r in rows), default=0.0):.1f} cm "
                     f"{max((r.get('turn_deg', 0.0) for r in rows), default=0.0):.2f} deg")
        during = [v for t, v in gaps if t0 <= t <= t1]
        if during:
            text += (f" | 상태 간격 p50 {pct(during, 0.5):.1f} p99 {pct(during, 0.99):.1f} 최대 {max(during):.1f} ms, "
                     f"40 ms 넘음 {sum(v > 40.0 for v in during)}")
        out.append(text)
    out += [f"달리며 보정 꺼짐: {w.get('why')}" for w in g.get("warnings") or [] if w.get("warning") == "live_fix_off"]
    return out or ["이동 기록 없음"]


def main(argv=None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    folder = Path(args[0])
    report = folder if folder.is_file() else folder / "goto_drive.json"
    print("\n".join(lines(json.loads(report.read_text(encoding="utf-8")), cycles(report.parent / "teleop.jsonl"))))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
