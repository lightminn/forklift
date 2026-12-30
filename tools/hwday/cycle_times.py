#!/usr/bin/env python3
"""How often the bridge's cycles came late, from the console's own record: ``cycle_times.py [~/teleop_runs/teleop_*]``, the newest by default.

It only reads the record, a line at a time. Late: over 35 ms from one cycle to the next (20 ms are meant). A command timeout: the board had no
command that was still valid and stood the truck.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

LATE_MS = 35.0


def times(path: Path) -> tuple[int, int, float, int]:
    """(cycles, late ones, the longest in ms, command timeouts)."""
    cycles = late = timeouts = 0
    longest, was = 0.0, False
    with path.open() as rows:
        for line in rows:
            try:
                row = json.loads(line)
            except ValueError:
                continue  # the line being written
            gap = row.get("cycle_gap_ms")
            if gap is not None:
                cycles, late, longest = cycles + 1, late + (gap > LATE_MS), max(longest, gap)
            if row.get("t") == "state":
                now = "COMMAND_TIMEOUT" in row.get("fault_flags", ())
                timeouts, was = timeouts + (now and not was), now
    return cycles, late, longest, timeouts


def main(argv: list[str]) -> int:
    folders = [Path(a) for a in argv] or sorted(Path.home().glob("teleop_runs/teleop_*"), key=lambda p: p.stat().st_mtime)[-1:]
    if not folders:
        print("기록 없음: ~/teleop_runs")
        return 1
    for folder in folders:
        cycles, late, longest, timeouts = times(folder / "teleop.jsonl")
        print(f"{folder.name}: 주기 {cycles}번, 35 ms 넘음 {100 * late / max(cycles, 1):.1f} %, 가장 긴 것 {longest:.0f} ms, 명령 늦음 {timeouts}번")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
