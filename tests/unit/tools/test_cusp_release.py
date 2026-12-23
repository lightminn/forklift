"""A gear change the tracker would not take (truck 2026-12-22, goto_2355: 0.125 m off, 3.3 s of standing) is released after
a second in a goto; the goal's own wait stays."""

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))

import survey_tour as st  # noqa: E402


def path(*legs, ds=0.05):
    """Straight legs (signed metres) along x."""
    x, xs, ds_ = 0.0, [0.0], []
    for leg in legs:
        d = 1 if leg > 0 else -1
        for _ in range(int(round(abs(leg) / ds))):
            x += d * ds
            xs.append(x)
            ds_.append(d)
    poses = np.column_stack((xs, np.zeros(len(xs)), np.zeros(len(xs))))
    return poses, np.array([ds_[0], *ds_], dtype=np.int8), np.zeros(len(xs))


def state(seq, x, y=0.0, yaw=0.0, v=0.0, k=0.0):
    return {"state_seq": seq, "mode": "TELEOP", "armed": True, "rear_axle_speed_mps": v, "applied": {"curvature_inv_m": k},
            "steering_rad": [0.0, 0.0], "pose": {"x_m": x, "y_m": y, "yaw_rad": yaw}}


def stand_short(driver, x, y, limit_s):
    """Drive to x, then stand there ``y`` aside; (seconds to the first event, its name, the end)."""
    driver.start(0.0)
    t, seq = 0.0, 0
    for px in np.linspace(0.0, x, 40):
        t, seq = t + 0.1, seq + 1
        driver.step(t, state(seq, px, 0.0, v=0.2))
    t0 = t
    while t - t0 < limit_s:
        t, seq = t + 0.1, seq + 1
        _, end = driver.step(t, state(seq, x, y))
        names = [e["event"] for e in driver.events if e["event"] in ("cusp_released", "arrived_slack")]
        if names or end:
            return t - t0, names, end
    return None, [], None


def test_a_gear_change_is_released_after_its_own_wait_and_the_goal_after_the_old_one():
    for args, wait in (({"cusp_release_s": 1.0}, 1.0), ({}, 3.0)):
        took, names, _ = stand_short(st.TourDriver(*path(2.0, -2.0), waypoints=None, **args), 2.0, 0.12, 6.0)
        assert names == ["cusp_released"] and took == pytest.approx(wait, abs=0.35), (args, took)
    # the last leg: a wait for the steering near the goal is no arrival any sooner
    took, names, end = stand_short(st.TourDriver(*path(2.0), waypoints=None, cusp_release_s=1.0), 2.0, 0.12, 6.0)
    assert end == "arrived" and took == pytest.approx(3.0, abs=0.35)


def test_the_goto_waits_a_second_at_a_gear_change(monkeypatch):
    import goto_drive as gd
    from test_goto_drive import _drive_client, _go

    asked = []
    real = st.TourDriver.__init__

    def init(self, *a, **k):
        asked.append(k)
        real(self, *a, **k)

    c, _ = _drive_client(monkeypatch, [0.0], motor=(0.0, 1.0))
    monkeypatch.setattr(st.TourDriver, "__init__", init)
    assert _go(c, 0.5)["end"] == "arrived"
    assert asked and all(k["cusp_release_s"] == gd.CUSP_RELEASE_S == 1.0 for k in asked)


def test_after_a_release_the_next_leg_waits_for_its_steering():
    """Released early is not driven off early: the truck stands until the wheels are where the way back asks them."""
    driver = st.TourDriver(*path(2.0, -2.0), waypoints=None, cusp_release_s=1.0)
    _, names, _ = stand_short(driver, 2.0, 0.12, 6.0)
    assert names == ["cusp_released"]
    seq, t = 1000, driver.last_state_wall
    for _ in range(30):  # 3 s, the wheels still straight
        seq, t = seq + 1, t + 0.1
        (speed, turn), end = driver.step(t, state(seq, 2.0, 0.12))
        assert speed == 0.0 and end is None
    asked = driver.last_cmd.curvature_inv_m
    assert abs(asked) > driver.steer_tolerance and turn != 0.0
    for _ in range(3):
        seq, t = seq + 1, t + 0.1
        (speed, _), end = driver.step(t, state(seq, 2.0, 0.12, k=asked))
    assert speed < 0.0 and end is None
