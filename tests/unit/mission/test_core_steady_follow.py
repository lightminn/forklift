"""The steering follows its path by the SLAM's corrections taken over half a second (docs/plans/2026-12-25-steady-follow.md):
the scan matches' scatter, ten a second, moved the steering's target about 200 times a minute (ws1 32926)."""

import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest
from forklift_core.control import RearAxlePathTracker, TrackerConfig
from forklift_core.live import real_run
from forklift_core.localization.slam_pose import compose, invert
from forklift_core.mission.core import MissionCore

DT = 0.02


def core_(tau=0.5, phase="transport"):
    c = object.__new__(MissionCore)
    c.options, c.state = SimpleNamespace(real_steady_follow_s=tau), {}
    c.slam = {"tracker": SimpleNamespace(applied=((0.0, 0.0, 0.0), 0.0, 0))}
    c.ms = SimpleNamespace(phase=phase)
    return c


def drive(c, corrections, speed=0.2, x0=20.0):
    """The steered and the newest pose each tick, a new correction every fifth."""
    out = []
    for k in range(5 * len(corrections)):
        c.slam["tracker"].applied = (tuple(corrections[k // 5]), 0.0, k // 5)
        rear = np.array(compose(corrections[k // 5], (x0 + speed * DT * k, 0.0, 0.0)))
        off = c.steady_aim(rear, DT)
        out.append((rear if off is None else rear + np.array(off), rear))
    return out


def test_the_real_run_turns_it_on():
    assert real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)["real_steady_follow_s"] == 0.5


def test_the_scan_matches_scatter_hardly_moves_the_followed_pose():
    rng = np.random.default_rng(0)
    # about the truck where it is then, not about the odometry's origin: a heading there is a side step here
    at = [(20.0 + 0.2 * DT * 5 * k, 0.0, 0.0) for k in range(300)]
    noise = [compose(compose(p, (*rng.normal(0, 0.004, 2), rng.normal(0, 0.0015))), invert(p)) for p in at]
    got = drive(core_(), noise)
    step = [(abs(b[0][1] - a[0][1]), abs(b[0][2] - a[0][2])) for a, b in zip(got, got[1:])]
    raw = [(abs(b[1][1] - a[1][1]), abs(b[1][2] - a[1][2])) for a, b in zip(got, got[1:])]
    assert max(s[0] for s in step) < 0.1 * max(s[0] for s in raw)
    assert max(s[1] for s in step) < 0.1 * max(s[1] for s in raw)


def test_a_drift_as_the_trucks_wheels_had_is_followed_within_a_centimetre():
    drift = [(0.0, 0.0014 * k, 0.0) for k in range(200)]  # 0.55 m in 8 m at 0.2 m/s
    steady, rear = drive(core_(), drift)[-1]
    assert abs(steady[1] - rear[1]) < 0.01


@pytest.mark.parametrize("jump", [(0.031, 0.0, 0.0), (0.0, 0.0, math.radians(0.51))])
def test_a_large_correction_is_taken_at_once(jump):
    c = core_()
    got = drive(c, [(0.0, 0.0, 0.0), jump], x0=0.0)
    assert np.allclose(got[5][0], got[5][1]) and np.allclose(got[-1][0], got[-1][1])


def test_a_jump_from_one_side_to_the_other_is_large_too():
    """Codex round 2: 17 mm to the one side, still being taken, then 17 mm to the other: 34 mm between two answers."""
    got = drive(core_(), [(0.0, 0.0, 0.0), (0.0, 0.017, 0.0), (0.0, -0.017, 0.0)], x0=0.0)
    assert not np.allclose(got[9][0], got[9][1])  # the first, small: on its way
    assert np.allclose(got[10][0], got[10][1])


@pytest.mark.parametrize("tau, phase", [(0.0, "transport"), (0.5, "insert")])
def test_off_and_in_the_insert_the_pose_is_the_newest(tau, phase):
    got = drive(core_(tau, phase), [(0.0, 0.0, 0.0), (0.01, 0.0, 0.0)])
    assert all(np.array_equal(a, b) for a, b in got)


def test_the_end_the_way_left_and_the_speed_are_the_newest_poses():
    """Codex round 1: a pose behind the truck's own would end a leg early, keep a truck off its path going and slow it late."""
    n = 101
    poses = np.column_stack([np.linspace(0.0, 2.0, n), np.zeros(n), np.zeros(n)])
    cfg = TrackerConfig(position_tolerance_m=0.008, yaw_tolerance_rad=0.03, max_cross_track_error_m=0.345)
    for x, y, v in ((1.9825, 0.0, 0.01), (1.0, 0.3455, 0.2), (1.502, 0.0, 0.2), (1.985, 0.02, 0.01)):
        plain, aimed = (RearAxlePathTracker(poses, np.ones(n, dtype=int), np.zeros(n), cfg) for _ in range(2))
        for tracker in (plain, aimed):
            for k in range(120):  # up to there on the path
                tracker.update((x * k / 119, 0.0, 0.0), 0.2, DT * 5)
        aimed.aim_offset = (0.0096, -0.0096, 0.004)
        a, b = plain.update((x, y, 0.0), v, DT), aimed.update((x, y, 0.0), v, DT)
        assert dataclasses.replace(a, curvature_inv_m=0.0) == dataclasses.replace(b, curvature_inv_m=0.0)
        assert plain._last_eval == aimed._last_eval  # noqa: SLF001
        if a.status == "tracking":
            assert a.curvature_inv_m != b.curvature_inv_m
        assert aimed.aim_offset is None  # one update's


def test_the_follower_is_given_the_newest_pose_and_what_to_steer_off_it():
    c = core_()
    drive(c, [(0.0, 0.0, 0.0)])
    c.slam["tracker"].applied = ((0.0, 0.01, 0.0), 0.0, 1)
    off = c.steady_aim(np.array((1.0, 0.01, 0.0)), DT)
    assert off[1] == pytest.approx(-0.01 * 0.5 / 0.52) and off[0] == off[2] == 0.0
