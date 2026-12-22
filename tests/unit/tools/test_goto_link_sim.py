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
