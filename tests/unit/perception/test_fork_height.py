"""perception/fork_height.py: how high the forks stand by the floor in the picture, and by the drive time where it shows none."""

import numpy as np
import pytest
from test_floor_refit import K, _mount, _scene

from forklift_core.perception import fork_height as fh

DOWN, PITCH = 0.334, 1.8
KK = (K.fx, K.fy, K.cx, K.cy)
UP = _mount(0.33, PITCH).rotation[2]


def _frame(high, *, boxes=(), pitch=0.0, roll=0.0, noise=0.003):
    """The room from a lens ``high`` over where it is with the forks down. A pallet on the forks lies under the picture (truck 2026-12-29)."""
    true = _mount(DOWN + high, PITCH + pitch, roll)
    return np.asarray(_scene(true, true, boxes=boxes, noise=noise).depth_m)


@pytest.mark.parametrize("ahead", [None, 1.7, 2.0])
@pytest.mark.parametrize("high", [0.0, 0.03, 0.06, 0.10, 0.15, 0.20, 0.25])
@pytest.mark.parametrize("pitch, roll", [(0.0, 0.0), (1.5, -1.0), (-1.5, 1.0)])
def test_the_height_comes_from_the_floor_a_pallet_standing_on_it_or_not(high, ahead, pitch, roll):
    pallet = [] if ahead is None else [(ahead, ahead + 0.295, -0.2275, 0.2275, 0.085)]
    d = _frame(high, boxes=pallet, pitch=pitch, roll=roll)
    assert ahead is None or (np.abs(d - _frame(high, pitch=pitch, roll=roll)) > 0.02).sum() > 1000  # it hides a good part
    got = fh.floor_under(d, KK, UP)
    assert got.lens_m == pytest.approx(DOWN + high, abs=0.003), got


@pytest.mark.parametrize("on", [0.03, 0.12])
def test_a_platform_ahead_with_the_floor_beside_it_is_not_the_floor(on):
    got = fh.floor_under(_frame(0.05, boxes=[(1.2, 1.7, -0.3, 0.3, on)]), KK, UP)
    assert got.lens_m == pytest.approx(DOWN + 0.05, abs=0.003)


def test_no_floor_in_the_picture_is_said_and_no_height_is_made_up():
    d = _frame(0.10)
    assert fh.floor_under(np.full_like(d, np.nan), KK, UP).lens_m is None
    wall = np.full_like(d, 0.45)
    assert fh.floor_under(wall, KK, UP).lens_m is None


def test_the_same_frame_gives_the_same_height():
    d = _frame(0.10, boxes=[(1.7, 1.995, -0.2275, 0.2275, 0.085)])
    assert fh.floor_under(d, KK, UP) == fh.floor_under(d, KK, UP)


def _lift(h, t, count, true, to, *, fast=1.0, place=0.0, seen=True, step=0.02):
    """The forks driven from ``count`` until the count is ``to``, the lift ``fast`` times as fast as counted; readings on the way."""
    while abs(to - count) > 1e-9:
        d = max(-step, min(step, to - count))
        t, count, true = t + 0.3, count + d, true + d * fast
        h.seen(t, count, DOWN + true + place if seen else None)
    return t, count, true


@pytest.mark.parametrize("fast", [0.85, 1.0, 1.15])
@pytest.mark.parametrize("place", [-0.009, 0.0, 0.008])
def test_a_lift_is_told_by_what_the_camera_saw_it_do(fast, place):
    h = fh.ForkHeight(DOWN, 0.252)
    h.seen(0.0, 0.0, DOWN + place)
    t, count, true = _lift(h, 0.0, 0.0, 0.0, 0.20, fast=fast, place=place)
    got = h.now(t, count)
    assert got.m == pytest.approx(true, abs=1e-6) and got.source == "camera"
    t, count, true = _lift(h, t + 5.0, count, true, 0.05, fast=fast, place=place)
    assert h.now(t, count).m == pytest.approx(true, abs=1e-6)


def test_the_floor_of_another_place_does_not_move_forks_that_stand():
    h = fh.ForkHeight(DOWN, 0.252)
    h.seen(0.0, 0.0, DOWN)
    t, count, true = _lift(h, 0.0, 0.0, 0.0, 0.10)
    for i, off in enumerate([0.003, -0.006, 0.009, -0.009, 0.0]):
        assert h.seen(t + 5.0 * (i + 1), count, DOWN + true + off)
        assert h.now(t + 5.0 * (i + 1), count).m == pytest.approx(0.10, abs=1e-6)
    assert h.seen(t + 60.0, count, DOWN + 0.10 - 0.016)  # further off than a place makes it: followed that far
    assert h.now(t + 60.0, count).m == pytest.approx(0.10 - 0.006, abs=1e-6)


def test_the_count_goes_on_from_the_last_reading_while_the_floor_is_hidden():
    h = fh.ForkHeight(DOWN, 0.252)
    assert h.now(0.0, 0.0) == fh.Height(0.0, "time", None)
    h.seen(0.0, 0.0, DOWN)
    t, count, true = _lift(h, 0.0, 0.0, 0.0, 0.10, fast=1.1)
    held = h.now(t, count).m
    t, count, true = _lift(h, t, count, true, 0.15, fast=1.1, seen=False)  # never without a height, never held up
    got = h.now(t + 60.0, count)
    assert got.source == "time" and got.m == pytest.approx(held + 0.05)
    assert h.seen(t + 61.0, count, DOWN + true) and h.now(t + 61.0, count).source == "camera"
    assert h.now(t + 61.0, count).m == pytest.approx(true, abs=0.0051)


@pytest.mark.parametrize("wrong", [1, 2, 3])
def test_a_few_wrong_readings_do_not_move_it(wrong):
    h = fh.ForkHeight(DOWN, 0.252)
    h.seen(0.0, 0.10, DOWN + 0.10)
    for i in range(wrong):
        assert not h.seen(0.1 * (i + 1), 0.10, DOWN + 0.02)
    assert h.now(0.4, 0.10).m == pytest.approx(0.10)
    assert h.seen(0.5, 0.10, DOWN + 0.101) and h.now(0.5, 0.10).m == pytest.approx(0.10)


def test_readings_that_go_on_alike_against_the_height_told_are_right():
    h = fh.ForkHeight(DOWN, 0.252)
    h.seen(0.0, 0.10, DOWN + 0.10)
    took = [h.seen(0.1 * i, 0.10, DOWN + 0.02 + 0.001 * (i % 2)) for i in range(1, 6)]
    assert took.index(True) == fh.AGREE - 1 and h.now(0.5, 0.10).m == pytest.approx(0.02, abs=0.002)


def test_a_platforms_top_taken_for_the_floor_moves_nothing_however_long():
    h = fh.ForkHeight(DOWN, 0.252, platforms_m=(0.12,))
    h.seen(0.0, 0.15, DOWN + 0.15)
    for i in range(1, 30):
        assert not h.seen(0.3 * i, 0.15, DOWN + 0.031)
    assert h.now(9.0, 0.15).m == pytest.approx(0.15) and h.now(9.0, 0.15).source == "time"
    assert h.seen(9.3, 0.15, DOWN + 0.152)


@pytest.mark.parametrize("platforms", [(), (0.032,)])
def test_a_lift_past_a_low_platforms_height_is_the_lifts_alone(platforms):
    """Codex 2026-12-29: with 3.2 cm offered as another floor the height jumped by it in one frame of a raise."""
    h = fh.ForkHeight(DOWN, 0.252, platforms_m=platforms)
    h.seen(0.0, 0.0, DOWN - 0.0098)
    for i, (count, cam) in enumerate([(0.0144, -0.0021), (0.035, 0.018), (0.055, 0.039), (0.080, 0.066), (0.1051, 0.0941)]):
        assert h.seen(0.3 * (i + 1), count, DOWN + cam)
    assert h.now(1.6, 0.1051).m == pytest.approx(0.1039, abs=0.001)


def test_a_way_down_the_count_had_ended_already_is_followed_to_the_end():
    """Codex 2026-12-29, the truck's 22:18: the count at 0 with the forks 5 cm up."""
    h = fh.ForkHeight(DOWN, 0.252)
    h.stands_at(0.10, 0.0)
    h.seen(0.0, 0.0, DOWN + 0.0915)
    for i, (driven, cam) in enumerate([(-0.030, 0.0742), (-0.055, 0.0492), (-0.080, 0.0248), (-0.105, 0.0092), (-0.125, -0.0083)]):
        assert h.seen(0.33 * (i + 1), driven, DOWN + cam)
        assert abs(h.now(0.33 * (i + 1), driven).m - max(0.0, cam)) <= 0.0101
    assert h.now(2.0, -0.145).m == 0.0  # pressed on at the rail's end
    t, driven, true = _lift(h, 3.0, -0.145, 0.0, 0.0, place=-0.0083)
    assert h.now(t, driven).m == pytest.approx(true, abs=0.0021)


def test_readings_against_it_that_lie_far_apart_in_time_are_not_put_together():
    h = fh.ForkHeight(DOWN, 0.252)
    h.seen(0.0, 0.10, DOWN + 0.10)
    for t in (0.2, 4.0, 8.0, 12.0, 16.0):
        assert not h.seen(t, 0.10, DOWN + 0.02) and not h.seen(t + 0.5, 0.10, None)
    assert h.now(16.0, 0.10).m == pytest.approx(0.10)


def test_with_no_count_at_all_nothing_is_said():
    assert fh.ForkHeight(DOWN, 0.252).now(0.0, None) == fh.Height(None, "none")


@pytest.mark.parametrize("p", [0.03, 0.10, 0.16])
def test_a_platforms_top_alone_is_no_floor_from_the_first_reading_on(p):
    """Six mm over it and nothing else in sight, the lens stands as over a floor with the forks at 6 mm."""
    for before in ((), (0.0,)):  # nothing read yet, or the floor before the way up
        h = fh.ForkHeight(0.3373, 0.25, (p,))
        h.stands_at(0.0, 0.0)
        for k, high in enumerate(before):
            assert h.seen(k, 0.0, 0.3373 + high)
        assert not any(h.seen(5.0 + k, p + 0.006, 0.3373 + 0.006) for k in range(8))
        assert h.now(13.0, p + 0.006).m == pytest.approx(p + 0.006)
        assert h.seen(14.0, p + 0.006, 0.3373 + 0.93 * (p + 0.006))  # the floor itself, the lift 7 % slow
