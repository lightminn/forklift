"""TEST ONLY: what the mock day's wrappers share (docs/plans/2026-12-17-mock-day-chain.md 3): the day's folder is the one
that holds the world's bench.json, nothing registered leaves it, and every check passed over is written down by name."""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path


def day() -> Path:
    return Path(os.environ["MOCK_DAY_BENCH"]).resolve(strict=True).parents[1]


def bench() -> dict:
    return json.loads(Path(os.environ["MOCK_DAY_BENCH"]).read_text())


def keep_inside(**paths) -> None:
    """Stop before anything starts when a path (links followed) is relative or outside the day's folder."""
    home = day()
    for name, p in paths.items():
        if p is None or not Path(p).is_absolute() or home not in Path(p).resolve().parents:
            print(json.dumps({"ok": False, "reason": f"mock_day:{name} {p} is not inside {home}"}))
            sys.exit(2)


def waive(tool: str, check: str, why: str) -> None:
    with open(day() / "world" / "waived.jsonl", "a", encoding="utf-8") as f:
        f.write(json.dumps({"tool": tool, "check": check, "why": why}, ensure_ascii=False) + "\n")
