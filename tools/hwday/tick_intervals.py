#!/usr/bin/env python3
"""How evenly an autonomy run's 50 Hz loop ran, from its record (``run.jsonl`` of tools/real_autonomy.py): the start
intervals over 30, 60 and 100 ms -- the loop's own limits and the board's command life -- the three-in-a-rows over 30 ms,
the longest ones with what the run was doing before and at them, the STATE gaps on the board's clock and on the host's,
the garbage collections of 5 ms or more and the process's memory.

    python tools/hwday/tick_intervals.py RUN.jsonl [--json OUT.json]

Numbers only, no pass or fail (docs/plans/2026-12-17-jetson-loop-timing.md). Exit 2: no interval in the record."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

LIMITS_MS = (30, 60, 100)
IN_A_ROW = 3  # real_loop.SLOW_STARTS
WINDOW_S = 60.0


def _times(maps: list, planning: bool) -> dict | None:
    """One kind's computation times, and its newest scan's last beam to its first use (the 0.10 s budget's delay)."""
    rows = [r for r in maps if bool(r["planning"]) == planning]
    if not rows:
        return None
    out = {"n": len(rows)}
    for key, name in (("ms", "compute"), ("first_use_ms", "first_use")):
        v = [float(r[key]) for r in rows if r.get(key) is not None]
        out[name] = None if not v else {"p50_ms": round(float(np.percentile(v, 50)), 1), "max_ms": round(max(v), 1),
                                        "over_100ms": sum(x > 100.0 for x in v)}
    return out


def summary(rows: list) -> dict:
    ticks = [r for r in rows if r.get("t") == "tick" and r.get("branch") != "closing"]
    timed, missing, last = [], [], None  # (ns, interval ns, the row, the row before it)
    for r in ticks:
        if r.get("interval_s") is not None:
            ns, v = int(r["ns"]), round(float(r["interval_s"]) * 1e9)
            lost = last is not None and abs(ns - int(last["ns"]) - v) > 1_000  # a row between them was dropped
            missing += [ns] if lost else []
            timed.append((ns, v, r, None if lost else last))
        last = r
    ms = [v / 1e6 for _, v, _, _ in timed]
    streak, at, lost_at = 0, [], set(missing)
    for ns, v, _, _ in timed:
        if ns in lost_at:
            streak = 0
        streak = streak + 1 if v > LIMITS_MS[0] * 1_000_000 else 0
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
    gcs = [float(r["ms"]) for r in rows if r.get("t") == "pause" and r.get("kind") == "gc"]
    mem = [(int(r["ns"]), float(r["rss_mb"])) for r in rows if r.get("rss_mb") is not None]
    hours = (mem[-1][0] - mem[0][0]) / 3600e9 if mem else 0.0
    slow = [int(r.get("count") or 0) for r in rows if r.get("t") == "warning" and r.get("kind") == "loop_slow"]
    maps = [r for r in rows if r.get("t") == "layer_compute"]
    late = [r for r in rows if r.get("t") == "slow_hold" and r.get("why_held") == "layer_overdue" and r["event"] == "start"]
    end = next((r for r in reversed(rows) if r.get("t") in ("real_final", "end")), None)
    head = next((r for r in rows if r.get("t") == "head"), {})
    return {
        "kernels": (head.get("kernels") or {}).get("mode"),  # without numba the map's computation takes three times as long
        "ticks": {"n": len(ticks), "intervals": len(ms), "rows_missing": len(missing),
                  "p50_ms": round(float(np.percentile(ms, 50)), 2) if ms else None,
                  "p99_ms": round(float(np.percentile(ms, 99)), 2) if ms else None, "max_ms": round(max(ms), 2) if ms else None,
                  **{f"over_{n}ms": sum(v > n * 1_000_000 for _, v, _, _ in timed) for n in LIMITS_MS},
                  "three_in_a_row": len(at), "most_in_60_s": most,
                  "elapsed_max_ms": round(1e3 * max((float(r.get("elapsed_s") or 0.0) for r in ticks), default=0.0), 2)},
        # the loop's own count of three in a row (real_loop._slow_start: one over 60 ms among them ends the mission instead)
        "loop_slow": {"times": len(slow), "most_in_60_s": max(slow, default=0)},
        "record": {"tick_rows": len(ticks), "ticks_run": (end or {}).get("ticks"),
                   "incomplete": (end or {}).get("record_incomplete")},
        "longest": [{"interval_ms": round(v / 1e6, 2), "ns": ns, "permit_before": None if b is None else b.get("permit"),
                     **{k: r.get(k) for k in ("phase", "permit", "branch", "reason")}}
                    for ns, v, r, b in sorted(timed, key=lambda x: -x[1])[:5]],
        # the obstacle map's computations (lead 2026-12-18), the planning ones apart: theirs is about twice as long
        "maps": {"planning": _times(maps, True), "plain": _times(maps, False), "waits_over_1_s": len(late)},
        "gc": {"over_5ms": len(gcs), "max_ms": round(max(gcs), 2) if gcs else None},  # record_sync.SLOW_GC_MS
        "memory": None if not mem else {
            "first_mb": mem[0][1], "last_mb": mem[-1][1], "max_mb": max(m for _, m in mem), "hours": round(hours, 3),
            "mb_per_hour": round((mem[-1][1] - mem[0][1]) / hours, 1) if hours > 0 else None},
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
            if isinstance(r, dict) and r.get("t") in ("head", "tick", "state", "pause", "warning", "layer_compute", "slow_hold", "real_final", "end"):
                rows.append(r)
    d = {"run": str(args.run), **summary(rows), "cut_lines": cut}
    if not d["ticks"]["intervals"]:
        print(f"no interval in {args.run}")
        return 2
    if args.json is not None:
        args.json.write_text(json.dumps(d, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    t, s = d["ticks"], d["states"]
    print(f"ticks {t['n']}: interval p50 {t['p50_ms']} p99 {t['p99_ms']} max {t['max_ms']} ms; over 0.03 s {t['over_30ms']}, "
          f"0.06 s {t['over_60ms']}, 0.1 s {t['over_100ms']}; three in a row over 0.03 s {t['three_in_a_row']} "
          f"(at most {t['most_in_60_s']} in 60 s)")
    print(f"STATE gaps: board {s['board_gap_max_ms']} ms, host {s['host_gap_max_ms']} ms at most; cut lines {cut}, "
          f"ticks' rows missing {t['rows_missing']}; end {d['end']}")
    k = d["record"]
    if k["incomplete"] or (k["ticks_run"] or 0) > k["tick_rows"]:
        print(f"THE RECORD IS NOT WHOLE: {k['tick_rows']} tick rows of {k['ticks_run']}, {k['incomplete']}: the counts may be short")
    print(f"the loop's own slow count: {d['loop_slow']['times']} times, at most {d['loop_slow']['most_in_60_s']} in 60 s (10 end a mission)")
    g, m = d["gc"], d["memory"]
    print(f"garbage collections of 5 ms or more: {g['over_5ms']}, the longest {g['max_ms']} ms; memory "
          + ("not in the record" if m is None else f"{m['first_mb']} -> {m['last_mb']} MB in {m['hours']} h ({m['mb_per_hour']} MB/h)"))
    for name, label in (("planning", "during a mission"), ("plain", "without a planning map")):
        v = d["maps"][name]
        print(f"obstacle map {label}: " + ("none in the record" if v is None else f"{v['n']} computations, " + ", ".join(
            f"{what} p50 {c['p50_ms']} max {c['max_ms']} ms (over 0.1 s {c['over_100ms']})"
            for what, c in (("computing", v["compute"]), ("scan's end to first use", v["first_use"])) if c)))
    print(f"obstacle map late for over a second while driving: {d['maps']['waits_over_1_s']} times; kernels {d['kernels']}")
    for r in d["longest"]:
        print(f"  {r['interval_ms']} ms  {r['phase']} {r['permit_before']}->{r['permit']} {r['branch']} {r['reason']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
