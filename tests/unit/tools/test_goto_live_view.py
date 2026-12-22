"""The one line a goal of a goto session is read by on the truck day."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tools" / "hwday")]

import goto_drive as gd  # noqa: E402
import goto_live_view as view  # noqa: E402


def test_each_goal_is_one_line_with_its_own_matches_and_gaps(tmp_path, capsys):
    row = {"ms": 400.0, "shift_m": 0.03, "turn_deg": 0.4, "taken": "yes"}
    goals = [{"end": "arrived", "began_s": 10.0, "ended_s": 60.0, "live_fix": True, "stands": 1, "belief_error_m": 0.05},
             {"end": "failed", "reason": "lost", "began_s": 70.0, "ended_s": 90.0, "live_fix": False, "stands": 4}]
    live = [{**row, "stamp_s": 11.0}, {**row, "stamp_s": 12.0, "ms": 900.0}, {**row, "stamp_s": 13.0, "taken": "refused:bound"},
            {**row, "stamp_s": 65.0}]
    (tmp_path / "goto_drive.json").write_text(json.dumps({"goto": {"goals": goals, "live": live, "warnings": [
        {"warning": "live_fix_off", "why": "no_answer"}]}}))
    with open(tmp_path / "teleop.jsonl", "w") as f:
        for t, gap in ((20.0, 20.0), (20.02, 20.0), (20.07, 50.0), (65.0, 90.0), (80.0, 20.0)):
            f.write(json.dumps({"now_ns": int(t * 1e9), "cycle_gap_ms": gap}) + "\n")
            f.write(json.dumps({"t": "state", "host_ns": int(t * 1e9)}) + "\n")
        f.write('{"now_ns": 1, "cycle_gap_ms')
    assert view.main([str(tmp_path)]) == 0
    one, two, off = capsys.readouterr().out.strip().split("\n")
    assert "켬" in one and "받아들임 2/3" in one and "최대 900 ms" in one and "횟수 0" in one and "5.0 cm" in one
    assert "주기 p50 20.0" in one
    assert "최대 50.0 ms, 40 ms 넘음 1" in one
    assert "끔" in two and "failed(lost)" in two and "횟수 3" in two and "받아들임" not in two
    assert off.endswith("no_answer")


def test_the_switch_is_a_file_beside_the_drive_map(tmp_path):
    a = SimpleNamespace(live_fix=True, here=tmp_path / "goto_here.json")
    assert gd.live_wanted(a)
    (tmp_path / gd.LIVE_OFF).touch()
    assert not gd.live_wanted(a)
    assert gd.LIVE_OFF in view.__doc__
    assert gd.live_wanted(SimpleNamespace(live_fix=True, here=None))
    assert not gd.live_wanted(SimpleNamespace(live_fix=False, here=None))
