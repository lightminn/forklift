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
