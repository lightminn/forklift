#!/usr/bin/env python3
"""How evenly an autonomy run's 50 Hz loop ran, from its record (``run.jsonl`` of tools/real_autonomy.py): the start
intervals over 30, 60 and 100 ms -- the loop's own limits and the board's command life -- the three-in-a-rows over 30 ms,
the longest ones with what the run was doing, and the STATE gaps on the board's clock and on the host's.

    python tools/hwday/tick_intervals.py RUN.jsonl [--json OUT.json]

Numbers only, no pass or fail (docs/plans/2026-12-17-jetson-loop-timing.md). Exit 2: no tick in the record."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

LIMITS_MS = (30, 60, 100)
IN_A_ROW = 3  # real_loop.SLOW_STARTS
WINDOW_S = 60.0


def _percentile(values: list, q: float) -> float:
    return sorted(values)[min(len(values) - 1, int(q * len(values)))]


def summary(rows: list) -> dict:
    ticks = [r for r in rows if r.get("t") == "tick" and r.get("branch") != "closing"]
    timed = [(int(r["ns"]), float(r["interval_s"]) * 1e3, r) for r in ticks if r.get("interval_s") is not None]
    ms = [v for _, v, _ in timed]
    streak, at = 0, []
    for ns, v, _ in timed:
        streak = streak + 1 if v > LIMITS_MS[0] else 0
        if streak == IN_A_ROW:
            at.append(ns)
            streak = 0
    most = max((sum(1 for b in at if 0 <= b - a < WINDOW_S * 1e9) for a in at), default=0)
    board, host, before = [], [], None
    states = [r for r in rows if r.get("t") == "state"]
    for r in states:
        if before is not None and before["boot"] == r["boot"]:
            board.append((int(r["mcu_us"]) - int(before["mcu_us"])) / 1e3)
            host.append((int(r["rx_ns"]) - int(before["rx_ns"])) / 1e6)
        before = r
    end = next((r for r in reversed(rows) if r.get("t") in ("real_final", "end")), None)
    return {
        "ticks": {"n": len(ticks), "p50_ms": round(_percentile(ms, 0.5), 2) if ms else None,
                  "p99_ms": round(_percentile(ms, 0.99), 2) if ms else None, "max_ms": round(max(ms), 2) if ms else None,
                  **{f"over_{n}ms": sum(v > n + 1e-6 for v in ms) for n in LIMITS_MS},
                  "three_in_a_row": len(at), "most_in_60_s": most,
                  "elapsed_max_ms": round(1e3 * max((float(r.get("elapsed_s") or 0.0) for r in ticks), default=0.0), 2)},
        "longest": [{"interval_ms": round(v, 2), "ns": ns, **{k: r.get(k) for k in ("phase", "permit", "branch", "reason")}}
                    for ns, v, r in sorted(timed, key=lambda x: -x[1])[:5]],
        "states": {"n": len(states), "board_gap_max_ms": round(max(board), 2) if board else None,
                   "host_gap_max_ms": round(max(host), 2) if host else None},
        "end": None if end is None else {k: end.get(k) for k in ("verdict", "reason")},
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path)
    ap.add_argument("--json", type=Path, default=None)
    args = ap.parse_args(argv)
    rows, cut = [], 0
    with open(args.run, encoding="utf-8", errors="replace") as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                cut += 1
                continue
            if isinstance(r, dict) and r.get("t") in ("tick", "state", "real_final", "end"):
                rows.append(r)
    d = {"run": str(args.run), **summary(rows), "cut_lines": cut}
    if not d["ticks"]["n"]:
        print(f"no tick in {args.run}")
        return 2
    if args.json is not None:
        args.json.write_text(json.dumps(d, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    t, s = d["ticks"], d["states"]
    print(f"ticks {t['n']}: interval p50 {t['p50_ms']} p99 {t['p99_ms']} max {t['max_ms']} ms; over 0.03 s {t['over_30ms']}, "
          f"0.06 s {t['over_60ms']}, 0.1 s {t['over_100ms']}; three in a row over 0.03 s {t['three_in_a_row']} "
          f"(at most {t['most_in_60_s']} in 60 s)")
    print(f"STATE gaps: board {s['board_gap_max_ms']} ms, host {s['host_gap_max_ms']} ms at most; cut lines {cut}; end {d['end']}")
    for r in d["longest"]:
        print(f"  {r['interval_ms']} ms  {r['phase']} {r['permit']} {r['branch']} {r['reason']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
