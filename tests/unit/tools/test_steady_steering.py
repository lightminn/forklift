"""The goto's and the survey's steering held steady (truck 2026-12-22, goto_2355: 18 m in 270 s, 54 s of it in 36 waits
for the steering motor): the tracker looks farther ahead."""

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))

import survey_tour as st  # noqa: E402

from forklift_core.survey.link_drive import LOOKAHEAD_M  # noqa: E402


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


def test_the_tours_keep_their_lookahead_and_a_drive_may_ask_a_longer_one():
    assert st.TourDriver(*path(2.0)).tracker.config.lookahead_m == 0.28  # the Isaac tours'
    driver = st.TourDriver(*path(2.0), lookahead_m=0.6, waypoints=[])
    assert driver.tracker.config.lookahead_m == 0.6
    driver._set_path(*path(1.0))  # a replanned path too  # noqa: SLF001
    assert driver.tracker.config.lookahead_m == 0.6


@pytest.mark.parametrize("ahead, turn", [(0.28, 0.51), (0.6, 0.11)])
def test_a_pose_two_centimetres_aside_asks_a_smaller_turn_from_farther_ahead(ahead, turn):
    """2 cm is an ordinary correction of the place: at 0.28 m it asks more than the wheels surely reach (0.30 1/m)."""
    driver = st.TourDriver(*path(4.0), kappa=1.0, lookahead_m=ahead)
    driver.start(0.0)
    driver.step(0.05, state(1, 0.0, 0.02))
    assert driver.last_cmd.curvature_inv_m == pytest.approx(-turn, abs=0.01)


def state(seq, x, y=0.0, yaw=0.0, v=0.0, k=0.0):
    return {"state_seq": seq, "mode": "TELEOP", "armed": True, "rear_axle_speed_mps": v, "applied": {"curvature_inv_m": k},
            "steering_rad": [0.0, 0.0], "pose": {"x_m": x, "y_m": y, "yaw_rad": yaw}}


def test_the_goto_drives_on_the_long_lookahead(monkeypatch):
    import goto_drive as gd
    from test_goto_drive import _drive_client, _go

    monkeypatch.setattr(gd, "full_bend", lambda: True)  # one search a way: the planner here is a stand-in
    asked = []
    real = st.TourDriver.__init__

    def init(self, *a, **k):
        asked.append(k)
        real(self, *a, **k)

    c, _ = _drive_client(monkeypatch, [0.0], motor=(0.0, 1.0))
    monkeypatch.setattr(st.TourDriver, "__init__", init)
    assert _go(c, 0.5)["end"] == "arrived"
    assert all(k["lookahead_m"] == LOOKAHEAD_M for k in asked) and asked
    assert LOOKAHEAD_M > 0.28


@pytest.mark.parametrize("table", [True, False])
def test_the_survey_looks_farther_ahead_only_through_the_loose_link(monkeypatch, table):
    """Without the bridge's steering table (Isaac) the survey drives as it did."""
    from test_probe_explore_scenario import M3_LEFT, LooseVehicle, _handoff

    asked = []
    real = st.TourDriver.__init__

    def init(self, *a, **k):
        asked.append(k.get("lookahead_m", 0.28))
        real(self, *a, **k)

    monkeypatch.setattr(st.TourDriver, "__init__", init)
    _handoff(monkeypatch, M3_LEFT, vehicle=LooseVehicle, err_deg=(0.4, -0.4), short_deg=(5.0, 3.0), table=table)
    assert set(asked) == {LOOKAHEAD_M if table else 0.28}


def test_a_drive_that_asks_nearer_and_is_held_6_cm_short_ends_after_the_release():
    """With 3 cm asked and the way held 6 cm before the goal nothing ended the leg before the 30 s stall."""
    driver = st.TourDriver(*path(-0.2), goal_tolerance_m=0.03, stall_s=30.0, waypoints=[])
    driver.start(0.0)
    out, t, seq = None, 0.0, 0
    while out is None and t < 40.0:
        t, seq = t + 0.05, seq + 1
        out = driver.step(t, state(seq, max(-0.14, -0.1 * t), v=0.0 if t > 1.4 else -0.1))[1]
    assert out == "arrived" and 4.0 < t < 6.0
