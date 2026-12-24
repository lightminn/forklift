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
    got = gs.follow(gs.ROUTES["straight_6m"], 3, sl.load(), turn=None,
                    driver_args={"lookahead_m": LOOKAHEAD_M, "goal_tolerance_m": 0.10})  # its end by the tracker alone
    assert ended == [] and got["end"] == "arrived"


def test_the_loaded_turn_of_the_truck_is_one_arc_driven_without_standing():
    """The truck's 45 deg way of 2026-12-23 19:20 took 47 s: two gear changes, 0.10 m/s while turning, 14 stands, and
    7.8 cm off at its end. The same goal now: one gear, and on every link of LINK_ERRORS under 20 s and 5 cm."""
    link = gs.sl.load()
    poses, dirs, _ = gs.route_path(gs.ROUTES["turn_45"], link)
    assert set(dirs) == {1}
    for seed in range(6):
        r = gs.follow(gs.ROUTES["turn_45"], seed, link, driver_args={"lookahead_m": 0.70, "cusp_release_s": 1.0}, turn=None)
        assert r["arrived"] and r["total_s"] < 20.0 and r["stand_s"] < 4.0 and r["end_off_m"] < 0.05, r


def test_a_straight_way_is_not_stood_on():
    """1.5 m took the truck 22.7 s from its first motion, 9.8 s of it standing in 19 stands, 4.4 cm short."""
    route = gs.Route("straight_1.5m", ((1, 0.0, 1.5),))
    for seed in range(6):
        r = gs.follow(route, seed, gs.sl.load(), driver_args={"lookahead_m": 0.70, "cusp_release_s": 1.0}, turn=None)
        assert r["arrived"] and r["total_s"] < 13.0 and r["stand_s"] < 1.5 and r["end_off_m"] < 0.05, r
