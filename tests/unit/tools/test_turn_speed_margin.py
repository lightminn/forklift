"""The turning speed of the goto and the survey (truck 2026-12-22, goto_2355: 0.10 m/s on every curve for 191 s, the permit
allowing 0.27): no cap where the scans are placed at any turn, the play counted once where they are not."""

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))

from test_bridge_scan import MOUNT, VEH, World  # noqa: E402

from forklift_core.plant import steer_link as sl  # noqa: E402
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD  # noqa: E402
from forklift_core.survey.link_drive import LinkDrive, turn_cap_mps  # noqa: E402


def linked(any_motion=False):
    w = World(mount=MOUNT)
    w.permit.set_link(sl.load(), VEH.steering.wheelbase_m)
    w.permit.place_any_motion = any_motion
    return w


def test_no_turn_is_slowed_while_scans_are_placed_at_any_turn():
    """The goto with ``unseen_blocks`` off: ``poll`` skips its turning_fast gate, so there is nothing to slow for."""
    w = linked(any_motion=True)
    assert w.permit.turn_view() is None
    assert turn_cap_mps(LinkDrive(sl.load(), VEH.steering).steer, VEH.steering, w.permit.turn_view(), 0.25) is None


def test_the_play_is_not_counted_a_second_time_on_the_tables_angle():
    """The gate, the motion step and the client's cap widen the wheels' angle by the table's uncertainty alone; a session
    without the table keeps the backlash."""
    w, bare = linked(), World(mount=MOUNT)
    q = math.radians(9.4)  # the wheels' angle at 0.252 1/m
    margin = sl.GAIN_UNCERTAINTY * q + sl.OFFSET_UNCERTAINTY_RAD
    assert bare.permit._play_margin([0.0, q]) == STEERING_BACKLASH_RAD  # noqa: SLF001
    assert w.permit._play_margin([0.0, -q]) == pytest.approx(margin)  # noqa: SLF001
    assert margin < STEERING_BACKLASH_RAD
    view, old = w.permit.turn_view(), bare.permit.turn_view()
    assert old["gain"] == 0.0 and old["margin_rad"] - view["margin_rad"] == pytest.approx(
        STEERING_BACKLASH_RAD - sl.OFFSET_UNCERTAINTY_RAD)
    p = w.permit
    p._motion.clear()  # noqa: SLF001
    dt = p.timing["dt_s"]
    p._motion.extend((1.0 - dt + 0.02 * i, (q,), 0.1, True) for i in range(int(2 * dt / 0.02) + 1))  # noqa: SLF001
    t_last = p._motion[-1][0]  # noqa: SLF001
    k = VEH.steering.curvature_bound([q], margin + p.steer_rate * 0.02)
    assert p._yaw_rate_bound(1.0, t_last) == pytest.approx((0.1, 0.1 * k))  # noqa: SLF001


def test_the_speed_the_client_asks_is_one_the_gate_places_at():
    """The cap and the gate count the same margin: at the client's cap the bridge's own bound stays under the table."""
    w = linked()
    view, steer = w.permit.turn_view(), LinkDrive(sl.load(), VEH.steering).steer
    for k in (-0.3, -0.252, -0.1, 0.1, 0.252, 0.3):
        v = turn_cap_mps(steer, VEH.steering, view, k)
        q = VEH.steering.angle(k)
        bound = VEH.steering.curvature_bound([q], w.permit._play_margin([q]) + w.permit.steer_rate * 0.05)  # noqa: SLF001
        assert (v + view["lag_mps"]) * bound <= view["yaw_rate_max_rad_s"] + 1e-9
    old = {**view, "margin_rad": 0.167, "gain": 0.0}
    assert turn_cap_mps(steer, VEH.steering, view, 0.252) > 1.25 * turn_cap_mps(steer, VEH.steering, old, 0.252)
