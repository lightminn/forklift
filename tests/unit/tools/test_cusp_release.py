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

    monkeypatch.setattr(gd, "full_bend", lambda: True)  # one search a way: the planner is a stand-in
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


def test_a_cusp_the_permit_lets_the_truck_no_nearer_to_is_taken_as_reached_between_walls():
    """ws1 34215, 2026-12-27: 2 cm before a cusp the permit allowed 0.05 m/s, which turned no wheel: 30 s, then 28 stops there."""
    def held(short_m, legs=(1.0, -1.0), blocked="occupied", **args):
        driver = st.TourDriver(*path(*legs), waypoints=None, cusp_release_s=1.0, **args)
        driver.start(0.0)
        t = 0.0
        for n, px in enumerate(np.linspace(0.0, legs[0] - short_m, 40)):
            t += 0.1
            driver.step(t, state(n + 1, px, v=0.2))
        for n in range(30):
            t += 0.1
            driver.step(t, {**state(100 + n, legs[0] - short_m), "permit": {"blocked": blocked, "limit_mps": 0.054}})
        return [e["event"] for e in driver.events if e["event"] == "cusp_released"]

    assert held(0.05, held_cusp_m=0.10) == ["cusp_released"]
    assert held(0.05) == held(0.05, held_cusp_m=0.10, blocked=None) == held(0.20, held_cusp_m=0.10) == []
    assert held(0.09, (0.15, -1.0), held_cusp_m=0.10) == []  # not past the middle of a short stroke: it is not left out


def test_a_stroke_the_truck_has_not_moved_in_is_not_taken_as_made():
    """Codex 2026-12-27: 8 cm ahead held at 4.1, then 6 cm back: what the first lacked lies on the second, which was released too
    with nothing driven, and that counted as progress."""
    driver = st.TourDriver(*path(0.08, -0.06, 1.0, ds=0.02), waypoints=None, cusp_release_s=1.0, held_cusp_m=0.10)
    driver.start(0.0)
    t, x = 0.0, 0.0
    for n in range(20):
        t = t + 0.1
        driver.step(t, state(n + 1, x, v=0.05))
        x = min(0.041, x + 0.005)
    held = {"permit": {"blocked": "occupied", "limit_mps": 0.019}}
    for n in range(60):
        t += 0.1
        driver.step(t, {**state(100 + n, x), **held})
    assert [e["event"] for e in driver.events].count("cusp_released") == 1
    assert driver.tracker.leg_index == 1
    for n in range(4):  # driven back, it goes on with the third
        t, x = t + 0.1, x - 0.008
        driver.step(t, state(200 + n, x, v=-0.08))
    driver.step(t + 0.1, state(300, x))
    assert driver.tracker.leg_index == 2


def test_a_goal_between_walls_alone_takes_such_a_cusp(monkeypatch):
    import goto_drive as gd
    from test_goto_drive import _drive_client, _go

    from forklift_core.planning import hybrid_astar

    asked, real = [], st.TourDriver.__init__
    monkeypatch.setattr(st.TourDriver, "__init__", lambda self, *a, **k: (asked.append(k["held_cusp_m"]), real(self, *a, **k))[1])
    monkeypatch.setattr(gd, "full_bend", lambda: True)  # one search a way: the planner is a stand-in
    for goal in ({}, {"narrow": 0.06}):
        c, _ = _drive_client(monkeypatch, [0.0], motor=(0.0, 1.0))
        monkeypatch.setattr(gd, "way_search", lambda *a: hybrid_astar.plan_hybrid_astar)
        monkeypatch.setattr(gd, "planner_for", lambda planner, goal: planner)
        _go(c, 0.5, **goal)
    assert asked == [None, gd.HELD_CUSP_M]
