"""perception/raised_level.py: a pallet on a platform seen with the forks raised to it, handed on as one on the floor."""
import math

import numpy as np
import pytest

from forklift_core.perception import raised_level as rl
from test_floor_refit import H, K, _mount, _scene

LENS = 0.334


def _on_platform(on, *, lip=0.05, half=0.4, off=0.0, **tilt):
    """The room's floor, a platform ``on`` high whose edge lies ``lip`` before a deck 1.2 m ahead, from forks ``off`` over it."""
    true = _mount(LENS + on + off)
    boxes = [(1.2 - lip, 2.0, -half, half, on), (1.2, 1.5, -0.23, 0.23, on + 0.10)]
    return true, _scene(true, _mount(0.30, 12.0 + tilt.get("pitch", 0.0), tilt.get("roll", 0.0)), boxes=boxes, noise=0.003)


@pytest.mark.parametrize("pitch, roll", [(0.0, 0.0), (5.0, -2.0)])
@pytest.mark.parametrize("drawn", [-0.015, 0.0, 0.015])
@pytest.mark.parametrize("on, lip, half, off", [(0.10, 0.05, 0.4, 0.0), (0.10, 0.15, 0.6, 0.02), (0.18, 0.05, 0.3, -0.02), (0.05, 0.10, 0.4, 0.01)])
def test_the_height_over_the_platform_is_told_and_the_ground_lies_on_its_level(on, lip, half, off, drawn, pitch, roll):
    true, scene = _on_platform(on, lip=lip, half=half, off=off, pitch=pitch, roll=roll)
    got, level = rl.raised(scene, on + drawn, LENS)
    assert level.surface and level.lens_m == pytest.approx(LENS + off, abs=0.004)
    tf = got.base_from_optical
    assert math.degrees(math.acos(min(1.0, float(tf.rotation[2] @ true.rotation[2])))) < 0.6
    v, u = np.mgrid[:H, :got.depth_m.shape[1]]
    p = np.stack([(u - K.cx) / K.fx, (v - K.cy) / K.fy, np.ones_like(got.depth_m)], -1) * got.depth_m[..., None] @ tf.rotation.T + tf.translation_m
    seen = np.isfinite(got.depth_m)
    assert (p[..., 2][seen] > -0.02).all()  # nothing lies lower than the platform any more
    was = np.asarray(scene.depth_m)
    deck = seen & (p[..., 2] > 0.02)
    assert deck.sum() > 1000 and (got.depth_m[deck] == was[deck]).all()  # what stands on it is as it was seen


def test_nothing_seen_level_leaves_the_height_as_it_was_to_be():
    _, scene = _on_platform(0.10)
    import dataclasses

    blind = dataclasses.replace(scene, depth_m=np.full_like(scene.depth_m, np.nan))
    got, level = rl.raised(blind, 0.10, LENS)
    assert not level.surface and not level.room and level.lens_m == LENS and np.isnan(got.depth_m).all()


def test_a_platform_that_shows_nothing_of_its_top_is_placed_by_the_rooms_floor():
    true = _mount(LENS + 0.12)
    got, level = rl.raised(_scene(true, _mount(0.30), boxes=[(1.2, 1.5, -0.23, 0.23, 0.22)], noise=0.003), 0.12, LENS)
    assert level.room and not level.surface and level.lens_m == pytest.approx(LENS, abs=0.004)


@pytest.mark.parametrize("uneven", [0.005, 0.006, 0.008])
@pytest.mark.parametrize("seen", [True, False])
def test_the_floors_own_unevenness_is_no_low_platform_over_its_room(uneven, seen):
    """2026-12-29, a 3 cm board, the forks still down: a part of the floor some mm higher was the board's top and the rest the
    room under it, so the forks were not raised. The board itself is a layer 3 cm up, or not in the picture."""
    on = 0.03
    boxes = [(0.3, 1.1, -0.8, 0.1, uneven), *([(1.2, 2.0, -0.4, 0.4, on), (1.25, 1.55, -0.23, 0.23, on + 0.085)] if seen else [])]
    _, level = rl.raised(_scene(_mount(LENS), _mount(0.30, 12.0), boxes=boxes, noise=0.002), on, LENS)
    both = level.surface and level.room
    assert not both or level.room_m - level.lens_m == pytest.approx(on, abs=0.010)
    if level.room:  # the forks are told to stand a board's height under where they are to be, not at it
        assert level.lens_m == pytest.approx(LENS - on, abs=0.010)


def test_a_low_platform_drawn_a_little_off_is_still_measured_with_the_forks_at_it():
    for drawn in (-0.008, 0.0, 0.008, 0.015, 0.02):
        _, scene = _on_platform(0.03, lip=0.10, half=0.4)
        _, level = rl.raised(scene, 0.03 + drawn, LENS)
        assert level.surface and level.room and level.room_m - level.lens_m == pytest.approx(0.03, abs=0.004)
