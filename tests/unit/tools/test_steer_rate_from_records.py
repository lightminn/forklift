"""tools/steer_rate_from_records.py: the premise S1 check over teleop records (lead 2026-12-09, #869)."""

from __future__ import annotations

import gzip
import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("steer_rate_from_records", REPO / "tools" / "steer_rate_from_records.py")
sr = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = sr  # dataclasses read the module's namespace while the class is made
spec.loader.exec_module(sr)


def write(path: Path, qs, *, dt=0.02, boot=1, t0=1.0, invalid=(), gz=False):
    lines = [json.dumps({"t": "header"})]
    for i, q in enumerate(qs):
        flags = ["STEER_SENSOR_INVALID"] if i in invalid else []
        lines.append(json.dumps({"t": "state", "boot_id": boot, "mcu_time_us": int((t0 + i * dt) * 1e6),
                                 "steering_rad": q, "fault_flags": flags}))
        lines.append(json.dumps({"t": "cycle", "x": i}))
    text = "\n".join(lines) + "\n"
    if gz:
        with gzip.open(path, "wt") as f:
            f.write(text)
    else:
        path.write_text(text)


def run(capsys, *args):
    assert sr.main([*map(str, args), "--json"]) == 0
    return json.loads(capsys.readouterr().out)


def test_a_steady_turn_reads_its_rate_on_drive_and_holds_the_premise(tmp_path, capsys):
    write(tmp_path / "teleop.jsonl", [0.8 * 0.02 * i for i in range(60)])  # 0.8 rad/s for 1.2 s
    out = run(capsys, tmp_path)
    assert out["window_drive"]["max_rad_s"] == pytest.approx(0.8, abs=0.02)
    assert out["premise_holds"] and out["window_drive"]["over_premise"] == 0


def test_a_fast_move_past_the_play_breaks_the_premise_and_the_play_is_reported_apart(tmp_path, capsys):
    # through the play at 3 rad/s (0.12 rad in 40 ms), then on at 1.5 rad/s
    qs = [0.0, 0.06, 0.12] + [0.12 + 1.5 * 0.02 * i for i in range(1, 30)]
    write(tmp_path / "a.jsonl.gz", qs, gz=True)
    out = run(capsys, tmp_path)
    assert out["step_play"]["max_rad_s"] == pytest.approx(3.0, abs=0.01)
    assert out["window_drive"]["max_rad_s"] == pytest.approx(1.5, abs=0.02) and not out["premise_holds"]
    assert out["window_drive"]["over_premise"] > 0


def test_a_reversal_starts_the_play_again(tmp_path):
    run_ = [(1, 0.02 * i, q) for i, q in enumerate([0.0, 0.1, 0.2, 0.3, 0.25, 0.15, 0.05, -0.05])]
    assert sr.play_flags(run_, 0.117) == [True, True, False, False, True, False, False, False]


def test_breaks_gaps_and_boots_cut_the_pairs(tmp_path, capsys):
    write(tmp_path / "a.jsonl", [0.0, 0.5, 1.0, 1.5], invalid=(1,))  # 25 rad/s across the invalid row: no pair
    write(tmp_path / "b.jsonl", [0.0, 0.3], dt=0.5)  # 0.5 s apart: past max gap
    write(tmp_path / "c.jsonl", [0.0, 0.01], boot=2)
    assert sr.main([str(tmp_path), "--json"]) == 2  # no drive window either
    out = json.loads(capsys.readouterr().out)
    assert out["pairs"] == 2 and out["step_drive"]["max_rad_s"] <= 25.0 + 1e-9
    assert max(out["step_drive"]["max_rad_s"], out["step_play"]["max_rad_s"]) == pytest.approx(25.0)
    assert not math.isnan(out["window_drive"]["max_rad_s"])


def test_no_drive_window_is_no_verdict_and_a_single_fast_step_breaks_the_premise(tmp_path, capsys):
    write(tmp_path / "a.jsonl", [0.0, 0.05])  # inside the play only
    assert sr.main([str(tmp_path), "--json"]) == 2
    assert json.loads(capsys.readouterr().out)["premise_holds"] is None
    qs = [0.2 * i / 10 for i in range(11)] + [0.2 + 0.12] + [0.32] * 10  # a 6 rad/s step after the play
    write(tmp_path / "a.jsonl", qs)
    out = run(capsys, tmp_path)
    assert out["step_drive_net"]["max_rad_s"] > 5.0 and out["premise_holds"] is False


def test_the_step_that_leaves_the_play_is_not_judged(tmp_path, capsys):
    """Codex #869 r7 P2: the KTH crosses the play fast, then the wheel turns at 0.8 rad/s; the step ending just past
    the play is not a drive step."""
    qs = [0.0, 0.03, 0.06, 0.09, 0.12] + [0.12 + 0.8 * 0.01 * i for i in range(1, 40)]
    write(tmp_path / "a.jsonl", qs, dt=0.01)
    out = run(capsys, tmp_path)
    assert out["step_drive_net"]["max_rad_s"] < 1.0 and out["premise_holds"] is True


def test_no_data_is_exit_2(tmp_path):
    (tmp_path / "x.jsonl").write_text(json.dumps({"t": "header"}) + "\n")
    assert sr.main([str(tmp_path)]) == 2
