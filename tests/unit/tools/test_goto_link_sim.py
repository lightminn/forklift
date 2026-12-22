"""Drive-to-spot PR-A (docs/validation/2026-12-22-goto-link-sim.md): the CPU measurement's two verdicts that the plan's
D2 rests on -- the KTH-sensor odometry loses the standing match within a few looks on the loose link, the rear
encoders' difference reaches the goal in the wide room."""

import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import goto_link_sim as gs  # noqa: E402

from forklift_core.plant import steer_link as sl  # noqa: E402


def test_sensor_odometry_is_lost_and_encoder_odometry_arrives():
    link = sl.load(use="loose")
    lost = gs.run_case(gs.CASES["sensor_rigid"], 0, link)
    assert lost[0]["end"] == "lost" and lost[0]["rejects"] == 3
    got = gs.run_case(gs.CASES["wheel_inverse_q30_yaw5_link-"], 0, link)
    assert [r["end"] for r in got] == ["arrived", "arrived"]
    # the truth's own verdict, plan D4's 0.15 m / 8 deg (Codex A P1-1: never the belief's)
    assert all(r["success"] and r["pos_err_m"] <= 0.15 and r["yaw_err_deg"] <= 8.0 for r in got)
    assert all(r["rejects"] == 0 for r in got)


def test_the_inverse_steers_the_wheel_to_the_wanted_curvature_from_either_side():
    link = sl.load(use="loose")
    t = gs.Truck(link, gs.CASES["wheel_inverse"], 0.0, 0.0, 0.0)
    want = 0.12
    for _ in range(400):
        t.step(0.0, t.motor_for(want))
    assert math.tan(t.wheel) / gs.WHEELBASE_M == pytest.approx(want, abs=0.01)
    for _ in range(400):  # from the other side: back down to straight
        t.step(0.0, t.motor_for(0.0))
    assert abs(math.tan(t.wheel) / gs.WHEELBASE_M) < 0.01


def test_followed_from_farther_ahead_the_straight_is_driven_with_few_waits():
    """The model of goto_2355: 0.28 m ahead every correction of the place turns the wheels through the play and the truck
    stands for it; the goto's lookahead drives the same straight as close to its line."""
    from forklift_core.survey.link_drive import LOOKAHEAD_M

    link = sl.load()
    old, new = (gs.follow(gs.ROUTES["straight_6m"], 0, link, turn=None, driver_args={"lookahead_m": a})
                for a in (0.28, LOOKAHEAD_M))
    assert old["arrived"] and new["arrived"]
    assert new["stand_s"] < 0.35 * old["stand_s"] and new["aside_max_m"] < old["aside_max_m"] + 0.01


def test_the_wall_gap_is_the_bodys():
    box = ((1.5, 2.0, -1.0, 1.0),)
    assert gs.wall_gap_m((0.0, 0.0, 0.0), box) == pytest.approx(1.5 - 1.29)
    assert gs.wall_gap_m((0.0, 0.0, math.pi), box) == pytest.approx(1.5 - 0.17)
    assert gs.wall_gap_m((0.4, 0.0, 0.0), box) < 0.0
    assert gs.wall_gap_m((0.0, 0.0, 0.0), ((0.5, 0.6, -1.0, 1.0),)) < 0.0  # a thin wall across it, no corner inside


def test_a_correction_of_the_place_is_no_way_driven_past_the_goal(monkeypatch):
    """As ``goto_drive.drive``: a place corrected farther from the goal while the truck stands beside it moves the nearest it
    was with it; the leg is not over for that (seed 3's straight was, 8 cm short)."""
    from forklift_core.survey import goto
    from forklift_core.survey.link_drive import LOOKAHEAD_M

    ended = []

    class Pass(goto.GoalPass):
        def step(self, pose):
            over = super().step(pose)
            d = math.hypot(pose[0] - self.goal[0], pose[1] - self.goal[1])
            ended.extend([(self.best_m, d)] if over and d > 0.02 else [])
            return over

    monkeypatch.setattr(goto, "GoalPass", Pass)
    got = gs.follow(gs.ROUTES["straight_6m"], 3, sl.load(), turn=None, driver_args={"lookahead_m": LOOKAHEAD_M})
    assert ended == [] and got["end"] == "arrived"
