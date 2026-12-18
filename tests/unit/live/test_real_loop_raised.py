"""17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 1.5): the real loop's part of a raised pick -- the wheel stand
the stand-and-lift waits for (only STATEs after the last wheel-moving frame's MCU deadline and after the stand began,
a lift step being no wheel motion), the first moving insert frame waiting for a fresh reading at the pick height, and
the insert's run-time margin judged where the stand-and-lift would enter it."""
from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from forklift_core.live.real_loop import RealLoop

P = SimpleNamespace(dt_max_s=0.05)


def st(us, left=0, right=0, boot=7):
    return SimpleNamespace(state=SimpleNamespace(mcu_time_us=us, boot_id=boot, fault_flags=0, wheel_count_left=left,
                                                 wheel_count_right=right))


def loop(samples, *, wheel_until=None, reset=True, valid=True, continuous=True):
    return SimpleNamespace(samples=list(samples), _raise_reset=reset, _raise_from_us=None, _wheel_mcu_until=wheel_until,
                           speed=SimpleNamespace(valid=valid), odom_continuous=continuous, params=P)


def still(t0_us, n, step_us=20_000, left=0):
    return [st(t0_us + i * step_us, left=left) for i in range(n)]


def test_the_stand_counts_only_states_after_it_began():
    lp = loop(still(0, 20))
    assert RealLoop.raise_stand(lp, 1.0) is False  # began on the newest STATE: nothing after it yet
    lp.samples += still(20 * 20_000, 12)  # 0.24 s more of still STATEs
    assert RealLoop.raise_stand(lp, 1.3) is True


def test_states_before_a_wheel_frames_deadline_do_not_count():
    lp = loop(still(0, 30), reset=False, wheel_until=25 * 20_000)
    lp._raise_from_us = 0
    assert RealLoop.raise_stand(lp, 1.0) is False  # 4 STATEs after the deadline: 0.08 s < the 0.2 s window
    lp.samples += still(30 * 20_000, 10)
    assert RealLoop.raise_stand(lp, 1.2) is True


def test_moving_wheel_counts_or_an_invalid_speed_restart_the_stand():
    moving = [st(i * 20_000, left=i * 5) for i in range(30)]
    lp = loop(moving, reset=False)
    lp._raise_from_us = 0
    assert RealLoop.raise_stand(lp, 1.0) is False
    lp = loop(still(0, 30), reset=False, valid=False)
    lp._raise_from_us = 0
    assert RealLoop.raise_stand(lp, 1.0) is False and lp._raise_reset is True
    lp = loop(still(0, 30), reset=False, continuous=False)
    lp._raise_from_us = 0
    assert RealLoop.raise_stand(lp, 1.0) is False and lp._raise_reset is True


def lifted_loop(reading, fresh=True, pick=0.13):
    plan = SimpleNamespace(pick_m=pick, pick_command_m=pick)
    core = SimpleNamespace(_raised_plan=lambda: plan if pick > 0 else None, LIFT_REACH_M=0.005)
    return SimpleNamespace(core=core, lift_sample=lambda: (reading, 0, 0.01, fresh, reading, reading))


def test_the_first_moving_insert_frame_waits_for_a_fresh_reading_at_the_pick_height():
    assert RealLoop._raised_insert_lift_refusal(lifted_loop(0.128)) is None
    assert RealLoop._raised_insert_lift_refusal(lifted_loop(0.12)) == "raised_insert_lift"
    assert RealLoop._raised_insert_lift_refusal(lifted_loop(0.13, fresh=False)) == "raised_insert_lift"
    assert RealLoop._raised_insert_lift_refusal(lifted_loop(math.nan)) == "raised_insert_lift"
    assert RealLoop._raised_insert_lift_refusal(lifted_loop(0.0, pick=0.0)) is None  # a floor job: no wait


def test_the_insert_margin_is_judged_where_the_stand_and_lift_enters_it():
    def lp(remaining_s, operating=True):
        return SimpleNamespace(operating=operating, run_deadline_ns=int(remaining_s * 1e9), clock=lambda: 0,
                               insert_time_min_s=30.0,
                               core=SimpleNamespace(slam_jump_why=lambda: None, insert_side_why=lambda: side))
    side = None
    assert RealLoop.raise_insert_wait(lp(20.0), 1.0) == "run_time_short:insert"
    assert RealLoop.raise_insert_wait(lp(40.0), 1.0) is None
    assert RealLoop.raise_insert_wait(lp(20.0, operating=False), 1.0) is None
    side = "insert_side"  # the forks read beside the pocket: the next answers say first
    assert RealLoop.raise_insert_wait(lp(40.0), 1.0) == "insert_side"


def test_the_tips_are_read_from_the_real_cores_pose2d_pickup():
    """Codex 17-a impl r1 P1-1: the real core keeps a Pose2D as planning_pickup."""
    from forklift_core.live import real_lift_plan as rlp
    from forklift_core.planning.geometry import Pose2D

    lift = rlp.RealLift(plan=object(), blades_xy=((0.0, 0.5, 0.05, 0.1), (0.0, 0.5, -0.1, -0.05)))
    core = SimpleNamespace(ms=SimpleNamespace(phase="raise_pick"), pocket={"planning_pickup": Pose2D(3.0, 0.0, 0.0)},
                           options=SimpleNamespace(rear_axle_offset_m=-0.3),
                           geometry=SimpleNamespace(pallet_depth_m=0.6))
    lp = SimpleNamespace(raised_lift=lift, _rear_now=(1.0, 0.0, 0.0), core=core)
    # base 1.3, tips at 1.8; the face at 3.0 - 0.3 = 2.7 (the pallet's yaw 0: the truck's side is behind it)
    assert RealLoop.raise_tips(lp) == pytest.approx(0.9)


def test_a_fresh_reading_off_the_pick_height_sends_the_insert_back():
    assert RealLoop._raised_insert_lift_off(lifted_loop(0.12)) is True
    assert RealLoop._raised_insert_lift_off(lifted_loop(0.128)) is False
    assert RealLoop._raised_insert_lift_off(lifted_loop(0.12, fresh=False)) is False  # the gate's wait, not this
    assert RealLoop._raised_insert_lift_off(lifted_loop(0.0, pick=0.0)) is False
