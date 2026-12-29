"""perception/fork_height.py: how high the forks stand by the floor in the picture, and by the drive time where it shows none."""

import numpy as np
import pytest

from forklift_core.perception import fork_height as fh
from test_floor_refit import K, _mount, _scene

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


def test_the_count_goes_on_from_the_last_reading_while_the_floor_is_hidden():
    h = fh.ForkHeight(DOWN)
    assert h.now(0.0, 0.0) == fh.Height(0.0, "time", None)
    assert h.seen(1.0, 0.10, DOWN + 0.112)  # the lift ran a little faster than counted
    now = h.now(1.2, 0.10)
    assert now.m == pytest.approx(0.112) and now.source == "camera"
    for t in range(2, 60):  # hidden for a minute, going up 5 cm meanwhile: never without a height, never held up
        assert not h.seen(t, 0.10 + min(0.05, 0.01 * (t - 2)), None)
        assert h.now(t, 0.10 + min(0.05, 0.01 * (t - 2))).source == "time"
    assert h.now(60.0, 0.15).m == pytest.approx(0.162)
    assert h.seen(60.0, 0.15, DOWN + 0.158) and h.now(60.0, 0.15) == fh.Height(pytest.approx(0.158), "camera", 0.0)


@pytest.mark.parametrize("wrong", [1, 2, 3])
def test_a_few_wrong_readings_do_not_move_it(wrong):
    h = fh.ForkHeight(DOWN)
    h.seen(0.0, 0.10, DOWN + 0.10)
    for i in range(wrong):
        assert not h.seen(0.1 * (i + 1), 0.10, DOWN + 0.02)
    assert h.now(0.4, 0.10).m == pytest.approx(0.10)
    assert h.seen(0.5, 0.10, DOWN + 0.101)


def test_readings_that_go_on_alike_against_the_count_are_right():
    h = fh.ForkHeight(DOWN)
    h.seen(0.0, 0.10, DOWN + 0.10)
    took = [h.seen(0.1 * i, 0.10, DOWN + 0.02 + 0.001 * (i % 2)) for i in range(1, 6)]
    assert took.index(True) == fh.AGREE - 1 and h.now(0.5, 0.10).m == pytest.approx(0.02, abs=0.002)


def test_over_a_platform_of_known_height_the_forks_keep_theirs_over_the_floor():
    h = fh.ForkHeight(DOWN, surfaces_m=(0.0, 0.12))
    h.seen(0.0, 0.15, DOWN + 0.15)
    assert h.seen(0.2, 0.15, DOWN + 0.031) and h.now(0.2, 0.15).m == pytest.approx(0.151)


def test_with_no_count_at_all_nothing_is_said():
    assert fh.ForkHeight(DOWN).now(0.0, None) == fh.Height(None, "none")
