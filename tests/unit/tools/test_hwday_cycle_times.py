"""tools/hwday/cycle_times.py: the late cycles and the board's command timeouts of a console record."""
import importlib.util
import json
from pathlib import Path

SPEC = importlib.util.spec_from_file_location("cycle_times", Path(__file__).resolve().parents[3] / "tools/hwday/cycle_times.py")
ct = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ct)


def test_late_cycles_and_each_timeout_once(tmp_path, capsys):
    state = lambda *flags: {"t": "state", "fault_flags": ["LIFT_SENSOR_INVALID", *flags]}  # noqa: E731
    rows = [{"cycle_gap_ms": 20.0}, state(), {"cycle_gap_ms": 35.0}, {"cycle_gap_ms": 52.4}, state("COMMAND_TIMEOUT"), state("COMMAND_TIMEOUT"), state(),
            {"cycle_gap_ms": 20.1}, state("COMMAND_TIMEOUT"), {"t": "video"}]
    run = tmp_path / "teleop_1"
    run.mkdir()
    (run / "teleop.jsonl").write_text("\n".join(map(json.dumps, rows)) + '\n{"cycle_gap_ms": 9')  # the last line is still being written
    assert ct.times(run / "teleop.jsonl") == (4, 1, 52.4, 2)
    assert ct.main([str(run)]) == 0
    assert capsys.readouterr().out == "teleop_1: 주기 4번, 35 ms 넘음 25.0 %, 가장 긴 것 52 ms, 명령 늦음 2번\n"


def test_no_record_is_said(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(ct.Path, "home", lambda: tmp_path)
    assert ct.main([]) == 1 and "기록 없음" in capsys.readouterr().out
