"""tools/hwday/plan_time_bench.py runs against the planner of now (a changed signature broke it on 2026-12-18, the day-1
Jetson job would have lost its plan times)."""

import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def test_the_easy_place_is_planned_with_and_without_room(tmp_path):
    spec = importlib.util.spec_from_file_location("plan_time_bench", ROOT / "tools/hwday/plan_time_bench.py")
    bench = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bench)
    out = tmp_path / "plan_time.json"
    assert bench.main(["--places", "easy", "--json", str(out)]) == 0
    bare, room = json.loads(out.read_text())["rows"]
    assert bare["found"] and bare["margin_ratio"] is None and bare["kept"] == {}
    assert room["found"] and 0 < room["margin_ratio"] < 1 and set(room["kept"]) == {"approach", "transport", "return_home"}
    assert room["searched_twice"] == sorted(n for n, v in room["kept"].items() if v != "margin")
