"""tools/hwday/plan_time_bench.py runs against the planner of now (a changed signature broke it on 2026-12-18, the day-1
Jetson job would have lost its plan times)."""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]


def load():
    spec = importlib.util.spec_from_file_location("plan_time_bench", ROOT / "tools/hwday/plan_time_bench.py")
    bench = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bench)
    return bench


def test_the_easy_place_is_planned_with_and_without_room(tmp_path):
    from forklift_core import kernels

    bench, before = load(), kernels.mode()
    out = tmp_path / "plan_time.json"
    assert bench.main(["--places", "easy", "--json", str(out)]) == 0
    bare, room = json.loads(out.read_text())["rows"]
    # searched as the operating run searches, and the process left as it was
    assert bare["route_search"] == room["route_search"] == ("compiled" if kernels.find_numba() else "python")
    assert kernels.mode() == before
    assert bare["found"] and bare["margin_ratio"] is None and bare["kept"] == {}
    assert room["found"] and 0 < room["margin_ratio"] < 1 and set(room["kept"]) == {"approach", "transport", "return_home"}
    assert room["searched_twice"] == sorted(n for n, v in room["kept"].items() if v != "margin")


def test_the_close_start_is_answered_as_the_run_answers_it(tmp_path, monkeypatch):
    # the plan itself takes half a minute here (tests/unit/planning/test_plan_worker_lead_retry.py plans a like one)
    bench, asked, out = load(), [], tmp_path / "plan_time.json"
    monkeypatch.setattr(bench.plan_worker, "_run", lambda name, payload: asked.append((name, payload)) or {
        "result": SimpleNamespace(success=True, status="success"), "lead_retry": {"taken": True}})
    assert bench.main(["--places", "close", "--json", str(out)]) == 0
    rows = json.loads(out.read_text())["rows"]
    assert [r["pallet_m"] for r in rows] == [[0.295, 0.455], [0.6, 0.4]] and len(asked) == 2
    assert all(r["found"] and r["approach_again"] and r["place"] == "close" for r in rows)
    for _, p in asked:  # the front 25 cm before the fork tips, whatever the pallet's size
        g, site = p["kwargs"]["geometry"], p["args"][0].pickup
        assert site.x_m - g.pallet_depth_m / 2 - g.axle_to_fork_tip_m == pytest.approx(0.25)
    name, payload = asked[1]
    assert name == "plan_transport" and payload["lead_retry"]["straight_m"] > payload["lead_retry"]["lead_m"] > payload["kwargs"]["geometry"].alignment_straight_m
