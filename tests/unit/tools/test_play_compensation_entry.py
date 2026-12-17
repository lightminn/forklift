"""tools/play_compensation_entry.py: row 4 / 4a -> the vehicle file's entry, refused on an unclean record or a learned
half outside row 4's error bound (plan 2026-12-12-real-play-compensation D1)."""

import json
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import play_compensation_entry as pce  # noqa: E402

from forklift_core.plant.real_play import play_for_vehicle  # noqa: E402
from forklift_core.plant.real_vehicle import load_real_vehicle  # noqa: E402


def learn(tmp_path, name, up=0.041, down=0.029, imu=None, **side_over):
    side = {"verdict": "complete", "at_cap": False, "uncrossed_m": 0.0, "mismatch_m": 0.0, **side_over}
    r = {"learner": {"half_up_rad": up, "half_down_rad": down}, "sides": {"up": dict(side), "down": dict(side)},
         "crossing": {"verdict": "crossed"}, "inputs": {"teleop_sha256": "t" * 64, "imu_sha256": imu or name * 8}}
    p = tmp_path / f"{name}.json"
    p.write_text(json.dumps(r))
    return p


ARGS = ["--half-up", "0.040", "--half-down", "0.030", "--e-up", "0.006", "--e-down", "0.007",
        "--full-play-upper", "0.080", "--record", "data/jetson_check/2026-12-20/steer_yaw-play", "--lead",
        "lead 2026-12-20", "--source", "hwday_2026_12_20_row4_row4a"]


def test_a_clean_record_prints_an_entry_the_parser_takes(tmp_path, capsys):
    a = learn(tmp_path, "f")
    assert pce.main(ARGS + ["--learn", f"unloaded_forward={a}"]) == 0
    e = yaml.safe_load(capsys.readouterr().out)["play_compensation"]
    assert e["conditions"] == ["unloaded_forward"]
    comp = play_for_vehicle(e, load_real_vehicle(ROOT / "config/real/vehicle.yaml"))
    assert comp.half_up_rad == 0.040 and comp.evidence["e_down_rad"] == 0.007


def test_only_the_clean_conditions_are_listed(tmp_path, capsys):
    a = learn(tmp_path, "f")
    b = learn(tmp_path, "r", up=0.055)  # 0.015 from row 4's up: more than e 0.006
    assert pce.main(ARGS + ["--learn", f"unloaded_forward={a}", "--learn", f"unloaded_reverse={b}"]) == 0
    out = capsys.readouterr()
    assert yaml.safe_load(out.out)["play_compensation"]["conditions"] == ["unloaded_forward"]
    assert "unloaded_reverse: up learned 0.0550" in out.err


def test_no_clean_record_prints_nothing(tmp_path, capsys):
    a = learn(tmp_path, "f", at_cap=True)
    assert pce.main(ARGS + ["--learn", f"unloaded_forward={a}"]) == 1
    out = capsys.readouterr()
    assert out.out == "" and "at the cap" in out.err


def test_one_record_never_counts_for_two_conditions(tmp_path, capsys):
    a = learn(tmp_path, "f")
    assert pce.main(ARGS + ["--learn", f"unloaded_forward={a}", "--learn", f"unloaded_reverse={a}"]) == 0
    out = capsys.readouterr()
    assert yaml.safe_load(out.out)["play_compensation"]["conditions"] == ["unloaded_forward"]
    assert "same record" in out.err


def test_two_drives_of_one_console_session_are_two_records_and_one_drive_replayed_again_is_one(tmp_path, capsys):
    """Codex PR-2a r2 P2: the key is the IMU record the replay read, not the console's whole teleop log."""
    f, r = learn(tmp_path, "f", imu="a" * 64), learn(tmp_path, "r", imu="b" * 64)  # same teleop sha, two IMU drives
    assert pce.main(ARGS + ["--learn", f"unloaded_forward={f}", "--learn", f"unloaded_reverse={r}"]) == 0
    assert yaml.safe_load(capsys.readouterr().out)["play_compensation"]["conditions"] == ["unloaded_forward",
                                                                                          "unloaded_reverse"]
    again = learn(tmp_path, "f2", imu="a" * 64)  # the same drive replayed after the log grew
    assert pce.main(ARGS + ["--learn", f"unloaded_forward={f}", "--learn", f"unloaded_reverse={again}"]) == 0
    out = capsys.readouterr()
    assert yaml.safe_load(out.out)["play_compensation"]["conditions"] == ["unloaded_forward"]
    assert "same record" in out.err


UNMEASURED = ["--unmeasured", "0.045", "--record", "order sheet", "--lead", "lead 2026-12-17", "--source",
              "seen_2026_12_08"]


def test_the_days_fallback_is_an_unmeasured_entry_in_every_condition(capsys):
    assert pce.main(UNMEASURED) == 0
    out = capsys.readouterr()
    e = yaml.safe_load(out.out)["play_compensation"]
    assert e["provenance"]["measured"] is False and e["evidence"]["cross_check"] is None
    assert len(e["conditions"]) == 4 and e["full_play_upper_rad"] == 0.117
    # the error it may have: against no play at all, or against the widest play the bounds assume
    assert e["evidence"]["e_up_rad"] == e["evidence"]["e_down_rad"] == 0.045
    assert not play_for_vehicle(e, load_real_vehicle(ROOT / "config/real/vehicle.yaml")).measured


def test_the_fallback_takes_no_measured_value_beside_it(tmp_path):
    import pytest

    for extra in (["--half-up", "0.04"], ["--learn", f"unloaded_forward={learn(tmp_path, 'f')}"]):
        with pytest.raises(SystemExit):
            pce.main(UNMEASURED + extra)
    with pytest.raises(SystemExit):
        pce.main([a for a in ARGS if a not in ("--half-up", "0.040")])  # measured: every value is still needed
