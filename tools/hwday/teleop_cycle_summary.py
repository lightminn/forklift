#!/usr/bin/env python3
"""A teleop bridge record's loop timing while armed (plan docs/plans/2026-12-11-teleop-permit-cycle.md 4.1, the
hardware-day line in docs/plans/2026-12-08-real-hwday-operating-lines.md).

Reads the bridge's JSONL record and prints: the kernels the bridge took, the largest ``cycle_gap_ms`` while armed, the
most cycles over 40 ms (``LOOP_SLOW_GAP_S``) inside any 1 s armed window (3 there is ``loop_slow``), the largest
interval between armed cycle starts (an upper view of the DRIVE interval, not the send times themselves), and the scan
permit's installs (count, arcs per install, the slowest cycle's total install time). The cycle that disarms (a stop
records ``armed`` false) still counts as armed. Recorded, not judged.

    python tools/hwday/teleop_cycle_summary.py <record.jsonl> [--json out.json]
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import deque
from pathlib import Path

SLOW_MS = 40.0  # real_teleop.LOOP_SLOW_GAP_S
WINDOW_NS = 1_000_000_000  # real_teleop.LOOP_SLOW_WINDOW_S


def summarize(lines) -> dict:
    kernels, gaps, slow, worst_window, starts, installs = None, [], deque(), 0, [], []
    prev_start, armed_prev = None, False
    broken = 0
    for line in lines:
        try:
            row = json.loads(line)
        except ValueError:
            broken += 1
            continue
        if row.get("t") == "header":
            kernels = row.get("kernels")
            continue
        if "now_ns" not in row or "t" in row:
            continue
        inst = (row.get("scan") or {}).get("install")
        if inst is not None:
            installs.append(inst)
        was_armed, armed_prev = armed_prev, bool(row.get("armed"))
        if not (armed_prev or was_armed):  # the disarming cycle is the last armed one (Codex r1 P3)
            slow.clear()
            prev_start = None
            continue
        now = int(row["now_ns"])
        gap = row.get("cycle_gap_ms")
        if gap is not None:
            gaps.append(float(gap))
            if gap > SLOW_MS:
                slow.append(now)
            while slow and now - slow[0] > WINDOW_NS:
                slow.popleft()
            worst_window = max(worst_window, len(slow))
        start = row.get("cycle_start_ns", now)
        if prev_start is not None:
            starts.append((int(start) - prev_start) / 1e6)
        prev_start = int(start)
    arcs = [a for i in installs for a in i.get("arcs", ())]
    return {"kernels": None if kernels is None else kernels.get("mode"), "armed_cycles": len(gaps),
            "cycle_gap_ms_max": max(gaps, default=None),
            "over_40ms": sum(g > SLOW_MS for g in gaps), "over_40ms_in_1s_max": worst_window,
            "armed_cycle_interval_ms_max": round(max(starts), 3) if starts else None,
            "installs": sum(int(i.get("n", 1)) for i in installs), "install_arcs_max": max(arcs, default=None),
            "install_cycle_wall_ms_max": max((i.get("wall_ms", 0.0) for i in installs), default=None),
            "broken_lines": broken}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("record")
    ap.add_argument("--json")
    args = ap.parse_args(argv)
    with open(args.record, encoding="utf-8") as f:
        out = summarize(f)
    for k, v in out.items():
        print(f"{k:22s} {v}")
    if args.json:
        Path(args.json).write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
