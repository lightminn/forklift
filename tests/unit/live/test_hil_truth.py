"""Real play PR-2b: the HIL run's wheel-side truth -- the model plant's fixed dead band mirrored on each STATE's KTH
steering, its own odometry on the same wheel counts, and the gap to the loop's pose."""

import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live.hil_truth import HilWheelTruth, parse_steer_play, steer_play_arg
from forklift_core.plant.real_vehicle import RealOdometry, load_real_vehicle

REPO = Path(__file__).resolve().parents[3]
VEHICLE = load_real_vehicle(REPO / "config/real/vehicle.yaml")


def st(t_ms, q, left=0, right=0, flags=0):
    return SimpleNamespace(mcu_time_us=int(t_ms * 1000), boot_id=7, wheel_count_left=int(left),
                           wheel_count_right=int(right), steering_rad=q, fault_flags=flags)


def test_parse_matches_the_model():
    assert parse_steer_play("0.04:0.03") == (0.04, 0.03, 0.0)
    assert parse_steer_play("0.04:0.03:-0.02") == (0.04, 0.03, -0.02)
    for bad in ("0.04", "-0.01:0.03", "0.04:0.03:0.05", "0.04:0.03:-0.05", "x:y", "0.5:0.1", "0.1:0.1:0:1"):
        with pytest.raises(ValueError, match="steer-play"):
            parse_steer_play(bad)


def test_the_wheel_takes_up_the_play_and_follows():
    tr = HilWheelTruth(VEHICLE, "0.04:0.03:0.01")
    tr.on_state(st(0, 0.0), (0.0, 0.0, 0.0))
    assert tr.wheel_rad == pytest.approx(0.01)
    tr.on_state(st(10, 0.04), (0.0, 0.0, 0.0))  # inside the up play: stays
    assert tr.wheel_rad == pytest.approx(0.01)
    tr.on_state(st(20, 0.10), (0.0, 0.0, 0.0))
    assert tr.wheel_rad == pytest.approx(0.06)
    tr.on_state(st(30, 0.05), (0.0, 0.0, 0.0))  # back inside the band
    assert tr.wheel_rad == pytest.approx(0.06)
    tr.on_state(st(40, 0.00), (0.0, 0.0, 0.0))
    assert tr.wheel_rad == pytest.approx(0.03)
    tr.on_state(st(50, math.nan), (0.0, 0.0, 0.0))  # no reading: the wheel keeps its place
    assert tr.wheel_rad == pytest.approx(0.03)


def test_the_truth_turns_with_the_wheel_and_the_gap_is_recorded():
    """Driving with the motor at 0.10 and the wheel at 0.06: the truth curves less than an odometry on the motor."""
    tr = HilWheelTruth(VEHICLE, "0.04:0.03:0.0")
    motor = RealOdometry(VEHICLE, max_gap_s=0.2)
    n = 0
    for k in range(200):
        q = min(0.10, k * 0.01)
        n += 40
        s = st(k * 20, q, left=n, right=n)
        motor.update(s.mcu_time_us, 7, n, n, q)
        tr.on_state(s, motor.pose)
    assert tr.wheel_rad == pytest.approx(0.06)
    assert abs(tr.pose[2]) < abs(motor.pose[2])
    s = tr.summary()
    assert s["steer_play"] == [0.04, 0.03, 0.0] and s["states"] == 200
    assert s["max_gap_m"] > 0.0 and s["max_gap_yaw_rad"] > 0.0
    assert s["final_gap_m"] == pytest.approx(math.hypot(tr.pose[0] - motor.pose[0], tr.pose[1] - motor.pose[1]))
    assert s["pose"] == pytest.approx(list(tr.pose))


def test_no_play_is_the_motor_odometry():
    tr = HilWheelTruth(VEHICLE, "0:0")
    motor = RealOdometry(VEHICLE, max_gap_s=0.2)
    for k in range(50):
        s = st(k * 20, 0.08, left=k * 40, right=k * 40)
        motor.update(s.mcu_time_us, 7, k * 40, k * 40, 0.08)
        tr.on_state(s, motor.pose)
    assert tr.pose == pytest.approx(motor.pose) and tr.summary()["max_gap_m"] == pytest.approx(0.0, abs=1e-12)


def test_the_models_value_is_the_parsed_numbers():
    assert steer_play_arg(" 0.04:0.03:0.0 ") == "0.04:0.03:0.0"
    assert steer_play_arg("4e-2:0.03") == "0.04:0.03:0.0"


def test_the_trace_has_each_state_and_a_missing_reading_is_counted():
    tr = HilWheelTruth(VEHICLE, "0.04:0.03:0.0")
    tr.on_state(st(0, 0.0), (0.0, 0.0, 0.0))
    tr.on_state(st(20, 0.10), (0.0, 0.0, 0.0))
    tr.on_state(st(40, math.nan), (0.0, 0.0, 0.0))
    lines = [line.split() for line in tr.trace_lines()]
    assert [int(r[0]) for r in lines] == [0, 20_000, 40_000]
    assert float(lines[1][2]) == pytest.approx(0.06) and lines[2][1] == "nan" and float(lines[2][2]) == pytest.approx(0.06)
    assert tr.summary()["steer_missing"] == 1
