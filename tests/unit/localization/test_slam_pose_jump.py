"""A correction that jumps is not followed until a second answer says the same (docs/plans/2026-12-17-insert-follow-slam.md 3.3):
how far it moves a given odometry pose, whichever way it would come in -- a reply, a skipped one, the stand's end."""

import math

import pytest
from forklift_core.localization.slam_pose import SlamPoseTracker, correction_move

AT = (3.0, 1.0, 0.2)
LIMIT = (0.02, math.radians(1.0))


def tracker(**kw):
    tr = SlamPoseTracker(max_age_s=0.5, hold_limit_m=1.5, bootstrap_scan_id=0, **kw)
    tr.receive(1, 0.1, "processed", (0.0, 0.0, 0.0))
    assert tr.mode == "tracking"
    return tr


def test_the_move_is_the_poses_not_the_corrections():
    turn = (0.0, 0.0, math.radians(1.0))
    d, a = correction_move((0.0, 0.0, 0.0), turn, AT)
    assert d == pytest.approx(math.hypot(3.0, 1.0) * 2 * math.sin(math.radians(0.5))) and a == pytest.approx(math.radians(1.0))


def test_without_a_watch_every_correction_is_followed_as_before():
    tr = tracker()
    tr.receive(2, 0.2, "processed", (0.5, 0.0, 0.0))
    assert tr.applied[0] == (0.5, 0.0, 0.0) and tr.jump is None


def test_a_jump_waits_and_a_second_answer_like_it_is_followed():
    tr = tracker()
    tr.watch_jumps(AT, LIMIT)
    tr.receive(2, 0.2, "processed", (0.015, 0.0, 0.0))
    assert tr.applied[0] == (0.015, 0.0, 0.0) and tr.jump is None  # inside the limit
    tr.receive(3, 0.3, "processed", (0.015, 0.03, 0.0))
    assert tr.applied[0] == (0.015, 0.0, 0.0) and tr.applied[1] == 0.3  # kept, and as fresh as the answer
    assert tr.jump == (0.015, 0.03, 0.0)
    tr.receive(4, 0.4, "processed", (0.013, 0.034, 0.0))
    assert tr.applied == ((0.013, 0.034, 0.0), 0.4, 4) and tr.jump is None


def test_a_jump_not_said_again_is_dropped_and_a_third_place_is_the_new_candidate():
    tr = tracker()
    tr.watch_jumps(AT, LIMIT)
    tr.receive(2, 0.2, "processed", (0.0, 0.05, 0.0))
    tr.receive(3, 0.3, "processed", (0.0, -0.05, 0.0))
    assert tr.applied[0] == (0.0, 0.0, 0.0) and tr.jump == (0.0, -0.05, 0.0)
    tr.receive(4, 0.4, "processed", (0.0, 0.004, 0.0))
    assert tr.applied[0] == (0.0, 0.004, 0.0) and tr.jump is None


def test_a_skipped_answer_confirms_nothing():
    tr = tracker()
    tr.watch_jumps(AT, LIMIT)
    tr.receive(2, 0.2, "processed", (0.0, 0.05, 0.0))
    tr.receive(3, 0.3, "skipped", None)
    assert tr.applied[0] == (0.0, 0.0, 0.0) and tr.applied[1] == 0.3 and tr.jump == (0.0, 0.05, 0.0)


def test_what_a_stand_kept_back_is_judged_too():
    tr = tracker(stand_correction=(0.03, math.radians(0.5)))
    tr.watch_jumps(AT, LIMIT)
    tr.set_stand(AT)
    tr.receive(2, 0.2, "processed", (0.0, 0.015, 0.0))
    assert tr.applied[0] == (0.0, 0.0, 0.0) and tr.jump is None  # the stand's own jitter: kept back as ever
    tr.receive(3, 0.3, "processed", (0.0, 0.025, 0.0))
    assert tr.applied[0] == (0.0, 0.0, 0.0) and tr.jump == (0.0, 0.025, 0.0)
    assert tr.set_stand(None) is False  # the motion does not let it in
    assert tr.applied[0] == (0.0, 0.0, 0.0)
    tr.set_stand(AT)
    tr.receive(4, 0.4, "processed", (0.0, 0.026, 0.0))
    assert tr.applied[0] == (0.0, 0.026, 0.0) and tr.jump is None


def test_the_watchs_end_lets_the_received_one_in_at_the_next_answer():
    tr = tracker()
    tr.watch_jumps(AT, LIMIT)
    tr.receive(2, 0.2, "processed", (0.0, 0.05, 0.0))
    tr.watch_jumps(None)
    assert tr.jump is None and tr.applied[0] == (0.0, 0.0, 0.0)
    tr.receive(3, 0.3, "processed", (0.0, 0.05, 0.0))
    assert tr.applied[0] == (0.0, 0.05, 0.0)


def test_a_hold_takes_the_applied_one_and_forgets_the_candidate():
    tr = tracker()
    tr.watch_jumps(AT, LIMIT)
    tr.receive(2, 0.2, "processed", (0.0, 0.05, 0.0))
    tr.hold(odom_from_base=AT)
    assert tr.applied[0] == (0.0, 0.0, 0.0) and tr.jump is None and tr.received[0] == (0.0, 0.05, 0.0)


def test_a_turn_alone_is_a_jump_and_a_stand_does_not_keep_its_second_answer_back():
    tr = tracker(stand_correction=(0.03, math.radians(3.0)))
    tr.watch_jumps((0.0, 0.0, 0.0), LIMIT)
    tr.set_stand((0.0, 0.0, 0.0))
    turn = (0.0, 0.0, math.radians(1.5))
    tr.receive(2, 0.2, "processed", turn)
    assert tr.applied[0] == (0.0, 0.0, 0.0) and tr.jump == turn
    tr.receive(3, 0.3, "processed", turn)
    assert tr.applied[0] == turn and tr.jump is None
