"""perception/floor_refit.py: the frame's own floor in place of the stated one (plan 2026-12-21 2.1)."""
import dataclasses
import math

import numpy as np
import pytest

from forklift_core.geometry import RigidTransform
from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import floor_refit as fr
from forklift_core.perception.scene_dataset import SceneInput
from forklift_core.sensors.rgbd import PinholeIntrinsics

W, H, F = 640, 480, 460.0
K = PinholeIntrinsics(W, H, F, F, 320.0, 240.0, "camera_optical_frame")


def _mount(height=0.33, down_deg=12.0, roll_deg=0.0, yaw_deg=0.0, x=0.6, y=0.02):
    a, r, w = (math.radians(v) for v in (down_deg, roll_deg, yaw_deg))
    c, s = math.cos(a), math.sin(a)
    rot = np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]])
    about_x = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    about_z = np.array([[math.cos(w), -math.sin(w), 0], [math.sin(w), math.cos(w), 0], [0, 0, 1]])
    return RigidTransform("camera_optical_frame", "base_link", about_z @ about_x @ rot, np.array([x, y, height]))


def _scene(true, stated, *, boxes=(), noise=0.0, floor=True):
    """The floor z = 0 and boxes (x0, x1, y0, y1, top) seen from ``true``, handed over with ``stated``."""
    v, u = np.mgrid[:H, :W]
    d = np.stack([(u - K.cx) / F, (v - K.cy) / F, np.ones((H, W))], -1) @ true.rotation.T
    t = true.translation_m
    with np.errstate(divide="ignore", invalid="ignore"):
        z = np.where(d[..., 2] < 0, -t[2] / d[..., 2], np.inf) if floor else np.full((H, W), np.inf)
        for x0, x1, y0, y1, top in boxes:
            q = (top - t[2]) / d[..., 2]
            px, py = t[0] + q * d[..., 0], t[1] + q * d[..., 1]
            z = np.where((q > 0) & (px > x0) & (px < x1) & (py > y0) & (py < y1) & (q < z), q, z)
    z[~(z < 6.0)] = np.nan
    z = z + noise * np.random.default_rng(1).standard_normal(z.shape) * np.nan_to_num(z) ** 2
    return SceneInput(np.zeros((H, W, 3), np.uint8), z, K, stated, 0, "device", "replay")


@pytest.mark.parametrize("dh, pitch, roll", [(0, 0, 0), (0.02, 0, 0), (-0.02, 0, 0), (0, 2, 0), (0, -2, 0), (0, 0, 2),
                                             (0.02, 2, -2), (-0.03, -2.5, 1),
                                             (-0.07, 0, 0), (-0.07, -2, 1), (0.06, 5, 0)])  # the truck day's 7 cm
def test_the_height_and_tilt_come_back_from_the_frame(dh, pitch, roll):
    true, stated = _mount(yaw_deg=1.5), _mount(0.33 + dh, 12.0 + pitch, roll, 1.5)
    got, why = fr.refit(_scene(true, stated, noise=0.004))
    tf = got.base_from_optical
    assert why.found and why.height_m == pytest.approx(-dh, abs=0.002)
    assert why.tilt_deg == pytest.approx(math.hypot(pitch, roll), abs=0.25)
    assert math.degrees(math.acos(min(1.0, float(tf.rotation[2] @ true.rotation[2])))) < 0.25
    # its place along and across the truck and its heading stay the stated mount's
    assert tuple(tf.translation_m[:2]) == (0.6, 0.02)
    ahead, want = tf.rotation[:, 2], stated.rotation[:, 2]
    assert math.degrees(abs(math.atan2(ahead[1], ahead[0]) - math.atan2(want[1], want[0]))) < 0.6


def test_the_same_frame_gives_the_same_floor():
    s = _scene(_mount(), _mount(0.35), noise=0.004)
    a, b = fr.refit(s)[0].base_from_optical, fr.refit(s)[0].base_from_optical
    assert np.array_equal(a.rotation, b.rotation) and np.array_equal(a.translation_m, b.translation_m)


def test_a_flat_top_nearer_the_stated_floor_is_not_taken_for_the_floor():
    """A 0.42 m wide top 4 cm up over the whole length ahead holds more points than the floor beside it, and the stated
    floor lies on it: the floor seen below the top refuses it."""
    s = _scene(_mount(), _mount(0.29), boxes=((0.5, 2.2, -0.19, 0.23, 0.04),), noise=0.002)
    _, why = fr.refit(s)
    assert why.found and why.height_m == pytest.approx(0.04, abs=0.003)


@pytest.mark.parametrize("scene", [
    _scene(_mount(), _mount(), floor=False),              # nothing returned
    _scene(_mount(), _mount(0.33 + 0.14)),                # further off than is taken
    _scene(_mount(), _mount(0.33, 12.0 + 10.0)),
], ids=["empty", "14 cm", "10 deg"])
def test_no_floor_within_reach_leaves_the_scene_as_it_is(scene):
    got, why = fr.refit(scene)
    assert got is scene and why == fr.FloorRefit(False)


def test_moved_reads_keep_what_the_floor_said():
    r = bd.FrameRead((), floor=fr.FloorRefit(True, 0.01, 1.0))
    assert bd.moved(r, (1.0, 2.0, 0.3)).floor == r.floor
    assert dataclasses.replace(r).floor.found
