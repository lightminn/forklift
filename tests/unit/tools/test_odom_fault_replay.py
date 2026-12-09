"""The real odometry fault replay (real odometry plan 2026-12-09, 5.2; PR-1) on a synthetic record."""

from __future__ import annotations

import math

import numpy as np
import pytest

from tools import odom_fault_replay as R

GEOM = {"wheelbase_m": 0.6, "track_m": 0.4, "wheel_radius_m": 0.1}
DT = 1 / 120


def synthetic(curvature: float = 0.5, speed: float = 0.3, duration: float = 30.0):
    """A truck driving straight 10 s, then on a constant arc, with the steering, wheels and truth that match."""
    t = np.arange(0, duration, DT)
    k = np.where(t < 10, 0.0, curvature)
    s = speed * t
    yaw = np.concatenate(([0.0], np.cumsum(k[:-1] * speed * DT)))
    x = np.concatenate(([0.0], np.cumsum(np.cos(yaw[:-1]) * speed * DT)))
    y = np.concatenate(([0.0], np.cumsum(np.sin(yaw[:-1]) * speed * DT)))
    # truth is the base, REAR_AXLE_OFFSET_M ahead of the rear axle
    bx, by = x + R.REAR_AXLE_OFFSET_M * np.cos(yaw), y + R.REAR_AXLE_OFFSET_M * np.sin(yaw)
    base = np.column_stack((bx, by, np.zeros_like(t), np.cos(yaw / 2), 0 * t, 0 * t, np.sin(yaw / 2)))
    # front wheel angles whose Ackermann mean curvature is k (both wheels at the bicycle angle is close enough
    # for the mean; solve each exactly)
    L, h = GEOM["wheelbase_m"], GEOM["track_m"] / 2
    left = np.arctan(k * L / (1 - k * h))
    right = np.arctan(k * L / (1 + k * h))
    wheels = np.column_stack((s / GEOM["wheel_radius_m"],) * 2)
    return t, wheels, np.column_stack((left, right)), base


def test_the_ackermann_mean_reads_back_the_curvature():
    t, _, steering, _ = synthetic()
    k = R.ackermann_curvature(steering, GEOM["wheelbase_m"], GEOM["track_m"])
    assert k[0] == pytest.approx(0.0)
    assert k[-1] == pytest.approx(0.5, rel=1e-3)


def test_the_baseline_tracks_the_truth_without_faults():
    out = R.replay_arrays(*synthetic(), GEOM, "none", 0)
    b = out["arms"]["baseline"]
    # wheel-count quantisation and the mid-curvature arc: millimetres over 9 m
    assert b["position_max_m"] < 0.02 and b["heading_max_rad"] < 0.01
    assert out["in_play_s"] == 0.0


def test_the_backlash_variant_marks_play_and_moves_the_baseline():
    t, wheels, steering, base = synthetic()
    clean = R.replay_arrays(t, wheels, steering, base, GEOM, "none", 0)["arms"]["baseline"]
    # a reversal: the steering swings left then right
    k = 0.4 * np.sin(2 * math.pi * t / 10)
    L, h = GEOM["wheelbase_m"], GEOM["track_m"] / 2
    steering2 = np.column_stack((np.arctan(k * L / (1 - k * h)), np.arctan(k * L / (1 + k * h))))
    out = R.replay_arrays(t, wheels, steering2, base, GEOM, "backlash", 0)
    assert out["in_play_s"] > 0.2  # six reversals x about 0.117 s
    r = R.readings(t, wheels, steering2, GEOM, "backlash", 0)
    assert np.abs(r["q"] - r["q_true"]).max() == pytest.approx(0.0585, abs=1e-6)
    del clean


def test_the_slip_variant_lengthens_the_counted_distance_and_scores_each_event():
    t = np.arange(0, 120, DT)
    v = np.where((t % 40) < 5, 0.0, 0.3)
    s = np.cumsum(v) * DT
    wheels = np.column_stack((s / GEOM["wheel_radius_m"],) * 2)
    base = np.column_stack((s + R.REAR_AXLE_OFFSET_M, 0 * t, 0 * t, 1 + 0 * t, 0 * t, 0 * t, 0 * t))
    steering = np.zeros((len(t), 2))
    out = R.replay_arrays(t, wheels, steering, base, GEOM, "slip", 2)
    b = out["arms"]["baseline"]
    kinds = {e["kind"] for e in b["events"]}
    assert "sustained" in kinds
    grow = {e["kind"]: e["position_growth_m"] for e in b["events"]}
    assert grow["sustained"] > 0.1  # 2 s at 0.3 m/s counted 1.3x: 0.18 m
    paired = {e["kind"]: e["position_growth_vs_clean_m"] for e in b["events"]}
    assert paired["sustained"] == pytest.approx(0.18, abs=0.02)  # the clean replay grows nothing on a straight
    assert R.replay_arrays(t, wheels, steering, base, GEOM, "none", 2)["arms"]["baseline"]["position_max_m"] < 0.01


def test_the_bias_variant_reaches_the_baseline_only_as_the_zero_error():
    t, wheels, steering, base = synthetic()
    r = R.readings(t, wheels, steering, GEOM, "bias", 0)
    np.testing.assert_allclose(r["q"] - r["q_true"], R.ZERO_ERROR_RAD)
    b = R.replay_arrays(t, wheels, steering, base, GEOM, "bias", 0)["arms"]["baseline"]
    assert b["heading_end_rad"] > 0.005  # 0.005 rad of q on 9 m: about 0.075 rad


def test_the_lists_are_fixed_and_disjoint():
    assert len(R.DEV_RUNS) == 6 and len(R.VERDICT_RUNS) == 12
    assert not set(R.DEV_RUNS) & set(R.VERDICT_RUNS)
    assert R.VARIANTS == ("none", "backlash", "slip", "bias")


def test_a_short_truth_or_a_slip_run_without_events_is_refused():
    # Codex PR-1 P2-1 / P2-2: numpy would broadcast a one-row truth; a slip row with no event is not a slip pair
    t, wheels, steering, base = synthetic()
    with pytest.raises(ValueError, match="base_pose"):
        R.replay_arrays(t, wheels, steering, base[:1], GEOM, "none", 0)
    moving = np.column_stack((3.0 * t, 3.0 * t))  # never stops, never brakes: still has sustained / one wheel
    assert R.replay_arrays(t, moving, steering, base, GEOM, "slip", 0)["slip_kinds"]
    short = t[:120]
    with pytest.raises(ValueError, match="no event"):
        R.replay_arrays(short, moving[:120], steering[:120], base[:120], GEOM, "slip", 0)


def test_the_verdict_list_takes_only_its_fixed_seed(tmp_path):
    # Codex PR-1 P2-4: the verdict's pairs are fixed (plan 6)
    with pytest.raises(SystemExit):
        R.main(["batch", "--root", str(tmp_path), "--list", "verdict", "--seeds", "0,1", "--out", str(tmp_path / "o.json")])


def stand_first(record, seconds: float = 3.0):
    """The record with ``seconds`` of standing at its start pose prepended (the corrected arm's first bias block)."""
    t, wheels, steering, base = record
    n = int(round(seconds / DT))
    t2 = np.concatenate((np.arange(n) * DT, t + n * DT))
    return (t2, np.vstack((np.repeat(wheels[:1], n, 0), wheels)), np.vstack((np.repeat(steering[:1], n, 0), steering)),
            np.vstack((np.repeat(base[:1], n, 0), base)))


def test_the_corrected_arm_turns_with_the_gyro_through_the_play():
    t, wheels, steering, base = stand_first(synthetic())
    k = np.where(t < 3, 0.0, 0.4 * np.sin(2 * math.pi * (t - 3) / 10))
    L, h = GEOM["wheelbase_m"], GEOM["track_m"] / 2
    steering2 = np.column_stack((np.arctan(k * L / (1 - k * h)), np.arctan(k * L / (1 + k * h))))
    out = R.replay_arrays(t, wheels, steering2, base, GEOM, "backlash", 0)
    base_arm, gyro_arm = out["arms"]["baseline"], out["arms"]["gyro_tauinf"]
    assert gyro_arm["corrected"]["gyro"]["blocks"] >= 1
    assert gyro_arm["heading_max_rad"] < 0.5 * base_arm["heading_max_rad"]
    assert set(out["arms"]) == {"baseline", "gyro_tauinf"}  # plan v5.2: the straight correction is off by default


def test_the_bias_variant_scores_its_window_on_three_arms():
    t, wheels, steering, base = stand_first(synthetic(curvature=0.0, duration=60.0), seconds=5.0)
    n = int(round(5.0 / DT))  # and a stand at the end: the window closes at the next standstill block
    t = np.concatenate((t, t[-1] + DT * np.arange(1, n + 1)))
    wheels, steering, base = (np.vstack((a, np.repeat(a[-1:], n, 0))) for a in (wheels, steering, base))
    out = R.replay_arrays(t, wheels, steering, base, GEOM, "bias", 0, taus=(R.BIAS_TAU_S,))
    assert set(out["arms"]) == {"baseline", f"gyro_tau{R.BIAS_TAU_S:g}", "gyro_tauinf"}
    on, off = out["arms"][f"gyro_tau{R.BIAS_TAU_S:g}"]["bias_window"], out["arms"]["gyro_tauinf"]["bias_window"]
    assert on["applicable"] and off["applicable"] and on["step_at_s"] == off["step_at_s"]
    assert on["straight_in_window_s"] >= R.STRAIGHT_MIN_S
    assert on["heading_end_rad"] < off["heading_end_rad"]


def test_a_bias_window_without_a_closing_block_is_not_applicable():
    t, wheels, steering, base = stand_first(synthetic(curvature=0.0, duration=60.0), seconds=5.0)
    out = R.replay_arrays(t, wheels, steering, base, GEOM, "bias", 0)
    w = out["arms"]["gyro_tauinf"]["bias_window"]
    assert not w["applicable"] and w["why"] == "no standstill block after the step"


def test_the_start_stand_prepends_standing_on_the_record_spacing():
    t, wheels, steering, base = synthetic()
    t2, w2, s2, b2 = R.with_start_stand(t, wheels, steering, base, seconds=1.0)
    n = len(t2) - len(t)
    assert n == 120 and t2[n] == t[0] and np.all(np.diff(t2) > 0)
    np.testing.assert_array_equal(w2[:n], np.repeat(wheels[:1], n, 0))
    np.testing.assert_array_equal(b2[n:], base)


def test_the_verdict_list_reads_the_bias_tau_only(tmp_path):
    # plan v5.2 (10.8): the verdict's corrected arm is tau_b = inf; the chosen tau_b is the bias variant's third arm
    with pytest.raises(SystemExit):
        R.main(["batch", "--root", str(tmp_path), "--list", "verdict", "--taus", "inf", "--out", str(tmp_path / "o.json")])
    assert R.verdict_taus("bias") == (R.BIAS_TAU_S,) and R.verdict_taus("none") == ()


def test_the_warm_up_saturates_at_its_measured_change():
    # plan v5.2 (10.8) 1: A (1 - exp(-t / tau)), never past A (the old ramp grew without bound)
    t = np.array([0.0, R.GYRO_WARMUP_S, 3 * R.GYRO_WARMUP_S, 1e6])
    w = R.warmup_rad_s(t)
    assert w[0] == 0.0 and np.all(np.diff(w) > 0) and w[-1] <= R.GYRO_WARMUP_RAD_S
    assert w[1] == pytest.approx(R.GYRO_WARMUP_RAD_S * (1 - math.exp(-1)))


def varying_speed(duration: float = 300.0, floor: float = 0.02):
    """A straight drive whose speed dips to ``floor`` m/s at 115 s and 245 s (and is 0.3 m/s elsewhere)."""
    t = np.arange(0, duration, DT)
    v = 0.3 - (0.3 - floor) * (np.exp(-((t - 115) / 2) ** 2) + np.exp(-((t - 245) / 2) ** 2))
    s = np.concatenate(([0.0], np.cumsum(v[:-1] * DT)))
    base = np.column_stack((s + R.REAR_AXLE_OFFSET_M, 0 * t, 0 * t, 1 + 0 * t, 0 * t, 0 * t, 0 * t))
    return t, np.column_stack((s / GEOM["wheel_radius_m"],) * 2), np.zeros((len(t), 2)), base


def test_mission_stops_go_in_every_interval_at_the_slowest_sample():
    # plan v5.2 (10.8) 2: 3 s every 120 s of record time, at the slowest eligible sample within +-10 s
    t, wheels, steering, base = varying_speed()
    t2, w2, s2, b2, held, stop_s = R.with_mission_stops(t, wheels, steering, base, GEOM["wheel_radius_m"])
    n = int(round(R.MISSION_STOP_S / DT))
    assert len(t2) == len(t) + 2 * n and np.all(np.diff(t2) > 0) and stop_s == pytest.approx(n * DT)
    held_rows = np.flatnonzero(np.all(np.diff(w2, axis=0) == 0, axis=1))  # samples whose next row repeats them
    runs = np.split(held_rows, np.flatnonzero(np.diff(held_rows) > 1) + 1)
    assert [len(r) for r in runs] == [n, n]
    for k, (r, dip) in enumerate(zip(runs, (115.0, 245.0))):
        i = r[0] - k * n  # its place in the original record
        assert abs(t[i] - dip) < 0.05 and held[k] == t[i]
        np.testing.assert_array_equal(b2[r[0]:r[-1] + 2], np.repeat(base[i:i + 1], n + 1, 0))
        assert t2[r[-1] + 1] == pytest.approx(t[i] + (k + 1) * n * DT)
    np.testing.assert_array_equal(w2[-10:], wheels[-10:])
    m = int(125 / DT)
    short = R.with_mission_stops(t[:m], wheels[:m], steering[:m], base[:m], GEOM["wheel_radius_m"])
    assert len(short[0]) == m and short[4] == []  # 120 s falls in the last 10 s: no stop


def test_mission_stops_need_a_slow_truck_clear_of_slip_events():
    # Codex v5.2 P2-1 / P2-2: no stop where the wheels run faster than the bound, none near an event of the table
    t, wheels, steering, base = varying_speed(floor=0.1)
    assert R.with_mission_stops(t, wheels, steering, base, GEOM["wheel_radius_m"])[4] == []
    t, wheels, steering, base = varying_speed()
    near = R.SlipEvent("launch", 114.5, 115.5, (0, 1), 1.5)
    later = R.SlipEvent("spin", 200.0, 202.0, (0, 1), 0.5)
    *_, held, stop_s = R.with_mission_stops(t, wheels, steering, base, GEOM["wheel_radius_m"], avoid=[near, later])
    assert len(held) == 1 and abs(held[0] - 245.0) < 0.05
    moved = R.shift_events([later, R.SlipEvent("lock", 250.0, 251.0, (0,), 0.0)], held, stop_s)
    assert moved[0].t0_s == later.t0_s and moved[1].t0_s == pytest.approx(250.0 + stop_s)


def test_mission_stops_refuse_a_reversal_or_moving_steering_inside_the_window():
    # Codex v5.2 r2 P2-1: the window's end-to-end difference cancels across a reversal; each interval is checked,
    # and the steering must hold still as the corrected arm's still rule asks
    t = np.arange(0, 140, DT)
    v = np.where(t < 120, -0.12, 0.12)  # reverses at 120 s without slowing
    s = np.concatenate(([0.0], np.cumsum(v[:-1] * DT)))
    base = np.column_stack((s + R.REAR_AXLE_OFFSET_M, 0 * t, 0 * t, 1 + 0 * t, 0 * t, 0 * t, 0 * t))
    wheels = np.column_stack((s / GEOM["wheel_radius_m"],) * 2)
    assert R.with_mission_stops(t, wheels, np.zeros((len(t), 2)), base, GEOM["wheel_radius_m"])[4] == []
    still = np.repeat(wheels[:1], len(t), 0)  # standing, but the steering sweeps at 0.2 rad/s
    sweep = np.column_stack((0.2 * t, 0.2 * t))
    assert R.with_mission_stops(t, still, sweep, np.repeat(base[:1], len(t), 0), GEOM["wheel_radius_m"])[4] == []
    assert len(R.with_mission_stops(t, still, 0 * sweep, np.repeat(base[:1], len(t), 0), GEOM["wheel_radius_m"])[4]) == 1
