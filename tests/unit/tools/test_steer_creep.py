"""tools/hwday/steer_creep.py (docs/plans/2026-12-25-steady-follow.md): the creep's share and what moved the steering."""

import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "hwday"))
import steer_creep as sc  # noqa: E402


def row(k, target, q=0.0, corr=0.0, yaw=0.3):
    odom = [0.004 * k, 0.0, 0.0]
    c, s = math.cos(yaw), math.sin(yaw)
    return json.dumps({"t": "tick", "ns": k, "core_t": 0.02 * k, "phase": "transport", "odom": odom,
                       "rear": [c * odom[0] - s * odom[1], s * odom[0] + c * odom[1] + corr, yaw],
                       "steer": {"q_rad": q, "motor_target_rad": target}})


def test_a_jump_with_a_correction_and_one_without():
    lines = [row(k, 0.0) for k in range(100)] + [row(k, 0.2, corr=0.005) for k in range(100, 150)] \
        + [row(k, 0.0, corr=0.005) for k in range(150, 200)]
    r = sc.summary(lines)["transport"]
    assert r["behind"] == 0.25 and r["seconds"] == pytest.approx(4.0, abs=0.05)
    assert r["jumps_per_min"] == pytest.approx(30, abs=1) and r["jumps_on_a_correction"] == 1
    assert r["correction_mm"] == [5.0, 5.0] and r["correction_mrad"] == [0.0, 0.0]


def test_rows_without_a_steering_are_left_out(tmp_path, capsys):
    bare = json.dumps({"t": "tick", "core_t": 1.0, "phase": "idle", "steer": None})
    f = tmp_path / "run.jsonl"
    f.write_text("\n".join([bare, *(row(k, 0.0) for k in range(60))]))
    assert sc.main([str(f)]) == 0
    assert "idle" not in capsys.readouterr().out
