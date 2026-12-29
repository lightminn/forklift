"""perception/fork_height.py: how high the forks stand by the floor in the picture, and by the drive time where it shows none."""

import numpy as np
import pytest
from test_floor_refit import K, _mount, _scene

from forklift_core.perception import fork_height as fh

DOWN, PITCH = 0.334, 1.8
KK = (K.fx, K.fy, K.cx, K.cy)
UP = _mount(0.33, PITCH).rotation[2]


def _frame(high, *, load=False, boxes=(), pitch=0.0, roll=0.0, noise=0.003):
    """The room from a lens ``high`` over where it is with the forks down; ``load``: the pallet on the forks, going up with them."""
    true = _mount(DOWN + high, PITCH + pitch, roll)
    deck = [(0.6 + 0.10, 0.6 + 0.395, -0.23, 0.23, high + 0.085)] if load else []
    return np.asarray(_scene(true, true, boxes=[*boxes, *deck], noise=noise).depth_m)


@pytest.mark.parametrize("load", [False, True])
@pytest.mark.parametrize("high", [0.0, 0.03, 0.06, 0.10, 0.15, 0.20, 0.25])
@pytest.mark.parametrize("pitch, roll", [(0.0, 0.0), (1.5, -1.0), (-1.5, 1.0)])
def test_the_height_comes_from_the_floor_empty_and_loaded(high, load, pitch, roll):
    got = fh.floor_under(_frame(high, load=load, pitch=pitch, roll=roll), KK, UP)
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
    d = _frame(0.10, load=True)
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
    h = fh.ForkHeight(DOWN)
    h.seen(0.0, 0.0, DOWN + place)
    t, count, true = _lift(h, 0.0, 0.0, 0.0, 0.20, fast=fast, place=place)
    got = h.now(t, count)
    assert got.m == pytest.approx(true, abs=1e-6) and got.source == "camera"
    t, count, true = _lift(h, t + 5.0, count, true, 0.05, fast=fast, place=place)
    assert h.now(t, count).m == pytest.approx(true, abs=1e-6)


def test_the_floor_of_another_place_does_not_move_forks_that_stand():
    h = fh.ForkHeight(DOWN)
    h.seen(0.0, 0.0, DOWN)
    t, count, true = _lift(h, 0.0, 0.0, 0.0, 0.10)
    for i, off in enumerate([0.003, -0.006, 0.009, -0.009, 0.0]):
        assert h.seen(t + 5.0 * (i + 1), count, DOWN + true + off)
        assert h.now(t + 5.0 * (i + 1), count).m == pytest.approx(0.10, abs=1e-6)
    assert h.seen(t + 60.0, count, DOWN + 0.10 - 0.016)  # further off than a place makes it: followed that far
    assert h.now(t + 60.0, count).m == pytest.approx(0.10 - 0.006, abs=1e-6)


def test_the_count_goes_on_from_the_last_reading_while_the_floor_is_hidden():
    h = fh.ForkHeight(DOWN)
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
    h = fh.ForkHeight(DOWN)
    h.seen(0.0, 0.10, DOWN + 0.10)
    for i in range(wrong):
        assert not h.seen(0.1 * (i + 1), 0.10, DOWN + 0.02)
    assert h.now(0.4, 0.10).m == pytest.approx(0.10)
    assert h.seen(0.5, 0.10, DOWN + 0.101) and h.now(0.5, 0.10).m == pytest.approx(0.10)


def test_readings_that_go_on_alike_against_the_height_told_are_right():
    h = fh.ForkHeight(DOWN)
    h.seen(0.0, 0.10, DOWN + 0.10)
    took = [h.seen(0.1 * i, 0.10, DOWN + 0.02 + 0.001 * (i % 2)) for i in range(1, 6)]
    assert took.index(True) == fh.AGREE - 1 and h.now(0.5, 0.10).m == pytest.approx(0.02, abs=0.002)


def test_over_a_platform_of_known_height_the_forks_keep_theirs_over_the_floor():
    h = fh.ForkHeight(DOWN, surfaces_m=(0.0, 0.12))
    h.seen(0.0, 0.15, DOWN + 0.15)
    assert h.seen(5.0, 0.15, DOWN + 0.031) and h.now(5.0, 0.15).m == pytest.approx(0.15)


def test_with_no_count_at_all_nothing_is_said():
    assert fh.ForkHeight(DOWN).now(0.0, None) == fh.Height(None, "none")
