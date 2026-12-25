"""The steering follows its path by the SLAM's corrections taken over half a second (docs/plans/2026-12-25-steady-follow.md):
the scan matches' scatter, ten a second, moved the steering's target about 200 times a minute (ws1 32926)."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from forklift_core.live import real_run
from forklift_core.localization.slam_pose import compose
from forklift_core.mission.core import MissionCore

DT = 0.02


def core_(tau=0.5, phase="transport"):
    c = object.__new__(MissionCore)
    c.options, c.state = SimpleNamespace(real_steady_follow_s=tau), {}
    c.slam = {"tracker": SimpleNamespace(applied=((0.0, 0.0, 0.0), 0.0, 0))}
    c.ms = SimpleNamespace(phase=phase)
    return c


def drive(c, corrections, speed=0.2, x0=20.0):
    """The followed and the newest pose each tick, a new correction every fifth."""
    out = []
    for k in range(5 * len(corrections)):
        c.slam["tracker"].applied = (tuple(corrections[k // 5]), 0.0, k // 5)
        rear = np.array(compose(corrections[k // 5], (x0 + speed * DT * k, 0.0, 0.0)))
        out.append((np.array(c.steady_follow_pose(rear, speed, DT)), rear))
    return out


def test_the_real_run_turns_it_on():
    assert real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)["real_steady_follow_s"] == 0.5


def test_the_scan_matches_scatter_hardly_moves_the_followed_pose():
    rng = np.random.default_rng(0)
    # about the truck, not about the odometry's origin 20 m away: a heading there is a side step here
    noise = [compose(compose((20.0, 0.0, 0.0), (*rng.normal(0, 0.004, 2), rng.normal(0, 0.0015))), (-20.0, 0.0, 0.0))
             for _ in range(300)]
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


@pytest.mark.parametrize("tau, phase", [(0.0, "transport"), (0.5, "insert")])
def test_off_and_in_the_insert_the_pose_is_the_newest(tau, phase):
    got = drive(core_(tau, phase), [(0.0, 0.0, 0.0), (0.01, 0.0, 0.0)])
    assert all(np.array_equal(a, b) for a, b in got)


def test_a_stand_reads_the_newest_pose():
    """An arrival or a gear change is judged where the last answer puts the truck."""
    c = core_()
    drive(c, [(0.0, 0.0, 0.0), (0.01, 0.0, 0.0)])
    steady, rear = drive(c, [(0.02, 0.0, 0.0)], speed=0.0)[0]
    assert np.array_equal(steady, rear)


def test_the_follower_alone_reads_it(monkeypatch):
    """What the drive permission, the stops and the records read stays the newest pose."""
    from real_loop_rig import Rig

    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True,
            core_options={"real_steady_follow_s": 0.5})
    seen = []
    follow = MissionCore.steady_follow_pose
    monkeypatch.setattr(MissionCore, "steady_follow_pose",
                        lambda self, rear, v, dt: seen.append((follow(self, rear, v, dt), rear)) or seen[-1][0])
    r.start()
    r.submit()
    for _ in range(200):
        r.tick()
        if len(seen) > 20:
            break
    assert len(seen) > 20 and r.core.ms.phase == "approach"
