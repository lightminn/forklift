"""tools/hwday/goto_permit_cost.py times what the truck would run: the survey in use, the arcs walked to their end, not refused."""

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def test_the_timed_cycles_are_let_go_on_the_survey():
    spec = importlib.util.spec_from_file_location("goto_permit_cost", ROOT / "tools/hwday/goto_permit_cost.py")
    cost = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cost)
    on, off = cost.run("on", 20), cost.run("off", 20)
    assert all(r["on_map"] == 1.0 and r["open"] == 1.0 and r["walked_m"] > 1.7 and r["p99"] > 0.0 and r["arc_ms"] > 0.0
               for r in on.values())
    assert all(r["open"] == 1.0 and r["walked_m"] > 1.7 for r in off.values())
