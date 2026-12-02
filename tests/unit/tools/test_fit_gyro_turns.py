"""``tools/fit_gyro_turns.py`` (gyro plan v5, G4): the scale of the gyro's yaw-relevant axis from whole turns between
standstills -- a synthetic record with a known scale, bias, white noise, a 0.1 deg/s LSB and a pause inside a turn."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from tools import fit_gyro_turns as ft

G = 9.80665
FS = 400.0


def _profile(laps, *, peak_dps=60.0, ramp_s=2.0, pause_at=None, pause_s=0.0):
    """A turn of ``laps`` laps: ramp up, cruise, ramp down (deg/s per sample at FS); a pause of ``pause_s`` (rate 0) at
    the fraction ``pause_at`` of the angle."""
    total = 360.0 * laps
    ramp = np.linspace(0, peak_dps, int(ramp_s * FS))
    ramp_angle = 2 * ramp.sum() / FS
    cruise = np.full(int((total - ramp_angle) / peak_dps * FS), peak_dps)
    rate = np.concatenate((ramp, cruise, ramp[::-1]))
    rate *= total / (rate.sum() / FS)  # exact angle
    if pause_at is not None:
        k = int(np.searchsorted(np.cumsum(rate) / FS, pause_at * total))
        rate = np.concatenate((rate[:k], np.zeros(int(pause_s * FS)), rate[k:]))
    return rate


def make_record(path, *, scale=0.012, laps=(3, 3), ccw=(True, False), still_s=25.0, extra_deg=(0.0, 0.0), seed=0,
                up=(0.0, -1.0, 0.0), pause=True, accel_sign=1.0):
    rng = np.random.default_rng(seed)
    up = np.asarray(up, float) / np.linalg.norm(up)
    rates = [np.zeros(int(still_s * FS))]
    for i, (n, c) in enumerate(zip(laps, ccw, strict=True)):
        prof = _profile(n + extra_deg[i] / 360.0, pause_at=0.5 if pause else None, pause_s=3.0)
        rates += [prof if c else -prof, np.zeros(int(still_s * FS))]
    yaw = np.concatenate(rates)  # deg/s, true body yaw rate (+ = counter-clockwise from above)
    n = len(yaw)
    t = np.arange(n) / FS
    bias = np.array([0.19, -0.25, 0.09]) + 0.01 * (t / t[-1])[:, None]  # deg/s, drifting a little
    meas = (1 + scale) * yaw[:, None] * up + bias + rng.normal(0, 0.012 * math.sqrt(FS), (n, 3))
    meas = np.round(meas / 0.1) * 0.1  # the D435i's 0.1 deg/s LSB
    gyro = np.radians(meas)
    accel = accel_sign * G * up + rng.normal(0, 0.03, (n, 3))  # +1: specific force (reads up at rest)
    lines = [{"t": "header", "schema": "imu_record/1", "host_clock": "monotonic", "host_boot_id": "b", "serial": "S1"}]
    for k in range(n):
        us = int(round(t[k] * 1e6))
        lines.append({"t": "imu", "s": "g", "dev_us": us, "ts_ms": us / 1e3, "dom": "hardware_clock",
                      "host_ns": us * 1000 + 5, "x": gyro[k, 0], "y": gyro[k, 1], "z": gyro[k, 2]})
        if k % 2 == 0:
            lines.append({"t": "imu", "s": "a", "dev_us": us + 50, "ts_ms": (us + 50) / 1e3, "dom": "hardware_clock",
                          "host_ns": us * 1000 + 9, "x": accel[k, 0], "y": accel[k, 1], "z": accel[k, 2]})
    lines.append({"t": "footer", "stop": "interrupt", "dropped": 0, "write_errors": 0})
    path.write_text("".join(json.dumps(r) + "\n" for r in lines))
    return path


def test_the_scale_is_recovered_from_turns_both_ways(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", scale=0.012)
    out = ft.fit_turns(rec, ft.parse_turns("ccw:3,cw:3"))
    assert out["scale"] == pytest.approx(0.012, abs=4e-4)
    assert [p["ccw"] for p in out["per_turn"]] == [True, False]
    assert all(p["sign_matches_operator"] for p in out["per_turn"])
    assert out["angle_turns_gravity_deg"] < 1.0
    assert out["consistent"]
    assert out["scale_sigma"] == pytest.approx(math.sqrt(2) * math.radians(0.5) / (2 * math.pi * 3) / math.sqrt(2))


def test_the_end_heading_offset_measured_by_tape_enters_the_true_angle(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", scale=0.0, extra_deg=(2.0, -1.0))  # turned 1082 and 1079 degrees
    plain = ft.fit_turns(rec, ft.parse_turns("ccw:3,cw:3"))
    told = ft.fit_turns(rec, ft.parse_turns("ccw:3,cw:3"), residual_deg=[2.0, -1.0])
    assert told["scale"] == pytest.approx(0.0, abs=4e-4)
    assert abs(plain["per_turn"][0]["scale"] - 2.0 / 1080.0) < 4e-4


def test_a_wrong_turn_count_is_refused_with_the_segments_found(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", laps=(2,), ccw=(True,))
    with pytest.raises(ValueError, match="1 turn segment"):
        ft.fit_turns(rec, ft.parse_turns("ccw:2,cw:2"))


def test_a_lap_miscounted_on_every_turn_is_refused_by_the_scale_band(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", laps=(2, 2))  # turned 2 + 2, written 3 + 3: consistent, scale -0.333
    with pytest.raises(ValueError, match="2.0. laps measured, 3 declared"):
        ft.fit_turns(rec, ft.parse_turns("ccw:3,cw:3"))


def test_a_pause_shorter_than_a_standstill_stays_inside_the_turn(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", laps=(2,), ccw=(True,), pause=True)
    out = ft.fit_turns(rec, ft.parse_turns("ccw:2"), min_still_s=10.0)
    assert len(out["per_turn"]) == 1
    with pytest.raises(ValueError, match="turn segment"):
        ft.fit_turns(rec, ft.parse_turns("ccw:2"), min_still_s=2.0)  # the 3 s pause now splits it


def test_the_operator_direction_against_gravity_is_checked(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", laps=(2,), ccw=(True,))
    out = ft.fit_turns(rec, ft.parse_turns("cw:2"))  # the operator wrote the wrong way
    assert out["per_turn"][0]["sign_matches_operator"] is False


def test_an_accelerometer_reporting_the_gravity_vector_is_found_against_the_table_up(tmp_path):
    plain = ft.fit_turns(make_record(tmp_path / "a.jsonl", laps=(2, 2)), ft.parse_turns("ccw:2,cw:2"))
    assert plain["accel_reversed"] is False and plain["turns_axis_reversed"] is False
    rev = ft.fit_turns(make_record(tmp_path / "b.jsonl", laps=(2, 2), accel_sign=-1.0), ft.parse_turns("ccw:2,cw:2"))
    assert rev["accel_reversed"] is True and rev["turns_axis_reversed"] is False
    assert all(p["sign_matches_operator"] for p in rev["per_turn"])  # checked against the corrected up
    assert rev["angle_turns_gravity_deg"] < 1.0 and rev["angle_gravity_table_deg"] < 1.0


def test_a_camera_neither_upright_nor_upside_down_is_refused(tmp_path):
    tilted = (0.0, -math.cos(math.radians(60)), -math.sin(math.radians(60)))  # lens 60 deg towards the ceiling
    rec = make_record(tmp_path / "r.jsonl", laps=(2,), ccw=(True,), up=tilted)
    with pytest.raises(ValueError, match="neither along it nor opposite"):
        ft.fit_turns(rec, ft.parse_turns("ccw:2"))
    out = ft.fit_turns(rec, ft.parse_turns("ccw:2"), table_up=tilted)  # told how it stood
    assert out["accel_reversed"] is False


def test_turn_strings_are_parsed_and_bad_ones_refused():
    assert ft.parse_turns("ccw:3, cw:2") == [(True, 3), (False, 2)]
    for bad in ("left:3", "ccw:0", "ccw", "ccw:1.5"):
        with pytest.raises(ValueError):
            ft.parse_turns(bad)


def test_the_cli_writes_the_result_the_model_fit_reads(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", laps=(2, 2))
    out = tmp_path / "turns.json"
    assert ft.main([str(rec), "--turns", "ccw:2,cw:2", "--out", str(out)]) == 0
    data = json.loads(out.read_text())
    assert {"scale", "scale_sigma", "record", "turns"} <= set(data) and data["turns"] == 2


def test_the_cli_refuses_at_the_table_what_the_model_fit_would_refuse(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", laps=(2,), ccw=(True,))
    out = tmp_path / "turns.json"
    assert ft.main([str(rec), "--turns", "cw:2", "--out", str(out)]) == 1  # the operator wrote the wrong way
    data = json.loads(out.read_text())  # still written, for the record
    assert data["closed"] is True and data["per_turn"][0]["sign_matches_operator"] is False



def test_a_turns_record_that_did_not_close_cleanly_is_refused_at_the_table(tmp_path):
    rec = make_record(tmp_path / "r.jsonl", laps=(2, 2))
    lines = rec.read_text().splitlines()
    rec.write_text("\n".join(lines[:-1] + ['{"t": "footer", "stop": "stalled", "dropped": 3}']) + "\n")
    out = tmp_path / "turns.json"
    assert ft.main([str(rec), "--turns", "ccw:2,cw:2", "--out", str(out)]) == 1
    assert json.loads(out.read_text())["closed"] is False



def test_a_mistyped_residual_or_a_missing_record_ends_refused(tmp_path, capsys):
    rec = make_record(tmp_path / "r.jsonl", laps=(2, 2))
    out = tmp_path / "turns.json"
    assert ft.main([str(rec), "--turns", "ccw:2,cw:2", "--residual-deg=a,b", "--out", str(out)]) == 1
    assert "REFUSED" in capsys.readouterr().err
    assert ft.main([str(tmp_path / "none.jsonl"), "--turns", "ccw:2,cw:2", "--out", str(out)]) == 1
    assert "REFUSED" in capsys.readouterr().err
