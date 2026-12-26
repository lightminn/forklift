"""The bundled pallet's deck followed while the forks go in (``perception.deck_tracking``): drawn decks with the truth known."""

import math
import time

import numpy as np
import pytest

from forklift_core.geometry import RigidTransform
from forklift_core.perception import deck_tracking as dt
from forklift_core.sensors.rgbd import PinholeIntrinsics

K = PinholeIntrinsics(640, 480, 388.8, 388.8, 318.7, 238.6, "camera_optical_frame")
LENS = (0.619, 0.0, 0.334)
TIP_X = 0.95


def camera(pitch_deg=2.0):
    a = math.radians(pitch_deg)
    ahead, left = np.array([math.cos(a), 0.0, -math.sin(a)]), np.array([0.0, 1.0, 0.0])
    down = -np.cross(ahead, left)
    return RigidTransform("camera_optical_frame", "base_link", np.column_stack([-left, down, ahead]), np.array(LENS))


def picture(face, *, noise_m=0.0, seed=0, deck=dt.Deck()):
    """The depth of a deck whose front face's middle is ``face`` (x, y, way in) on an endless floor."""
    cam = camera()
    u, v = np.meshgrid(np.arange(K.width), np.arange(K.height))
    rays = np.stack([(u - K.cx) / K.fx, (v - K.cy) / K.fy, np.ones(u.shape)], axis=-1) @ np.asarray(cam.rotation).T
    c, s = math.cos(face[2]), math.sin(face[2])
    with np.errstate(divide="ignore", invalid="ignore"):
        floor = np.where(rays[..., 2] < 0, -LENS[2] / rays[..., 2], np.nan)
        top = np.where(rays[..., 2] < 0, (deck.top_m - LENS[2]) / rays[..., 2], np.nan)
    x, y = LENS[0] + rays[..., 0] * top - face[0], LENS[1] + rays[..., 1] * top - face[1]
    along, across = c * x + s * y, -s * x + c * y
    on = (along >= 0) & (along <= deck.depth_m) & (np.abs(across) <= deck.width_m / 2)
    d = np.where(on, top, floor)
    d[~(d < 6.0)] = np.nan
    if noise_m:
        d = d + np.random.default_rng(seed).normal(0.0, noise_m, d.shape)
    return np.round(d, 3)


def off(face, d_m=0.02, side_m=-0.012, turn_deg=1.0):
    return face[0] + d_m, face[1] + side_m, face[2] + math.radians(turn_deg)


@pytest.mark.parametrize("ahead_m", [0.05, -0.05, -0.12, -0.16])
@pytest.mark.parametrize("side_m, turn_deg", [(0.0, 0.0), (0.015, 2.0), (-0.02, -3.0)])
def test_the_place_is_read_until_the_tips_are_16cm_in(ahead_m, side_m, turn_deg):
    face = (TIP_X + ahead_m, side_m, math.radians(turn_deg))
    got = dt.read_deck(picture(face, noise_m=0.0015), K, camera(), off(face), dt.Deck())
    assert not got.why
    at_tip = lambda f: f[1] + (TIP_X - f[0]) * math.tan(f[2])  # noqa: E731
    assert abs(at_tip(got.face) - at_tip(face)) < 0.003
    assert abs(got.face[0] - face[0]) < 0.008
    assert abs(got.face[2] - face[2]) < math.radians(0.7)


def test_what_is_no_deck_is_not_read():
    gone = (TIP_X - 0.60, 0.0, 0.0)  # behind the lens
    assert dt.read_deck(picture(gone), K, camera(), gone, dt.Deck()).face is None
    bare = np.full((480, 640), np.nan)
    assert dt.read_deck(bare, K, camera(), (0.9, 0.0, 0.0), dt.Deck()).face is None


def _read(face):
    return dt.DeckRead(face, "", ("left", "right"), 4000, 0.001, 0.455)


def test_the_follower_looks_where_the_last_read_was_and_then_where_the_caller_says():
    f = dt.DeckFollow(TIP_X, move=(-0.043, 0.012, 0.0))
    by_caller = (1.0 - 0.043, 0.012, 0.0)
    assert f.expected(0.0, by_caller) == pytest.approx((1.0, 0.0, 0.0))  # as the camera sees it, the tape's move undone
    f.took(0.0, _read((1.0, 0.004, 0.0)))
    f.took(0.2, _read((0.98, 0.004, 0.0)))
    assert f.expected(0.4, by_caller) == pytest.approx((0.96, 0.004, 0.0))  # 0.10 m/s on
    assert f.expected(2.0, by_caller) == pytest.approx((1.0, 0.0, 0.0))  # long unread


def test_a_read_as_the_way_in_is_about():
    f = dt.DeckFollow(TIP_X)
    r = f.took(0.0, _read((TIP_X - 0.10, 0.010, math.radians(2.0))))
    assert r["tip_m"] == pytest.approx(-0.10, abs=1e-3)
    assert dt.DeckFollow(TIP_X).took(0.0, _read((TIP_X - 0.002, 0.040, math.radians(5.0))))["tip_m"] == pytest.approx(0.0015, abs=1e-4)  # beside it, turned
    assert r["side_m"] == pytest.approx(0.010 + 0.10 * math.tan(math.radians(2.0)))
    assert r["gap_m"] == pytest.approx(0.045 - r["side_m"])
    f.took(0.2, dt.DeckRead(None, "no_side_edge", (), 0, None, None))
    assert f.summary()["reads"] == 1 and f.summary()["missed"] == 1 and f.summary()["deepest"] is r


def test_a_child_of_the_read_pool_reads_it_too():
    from forklift_core.live.read_pool import ReadPool
    from forklift_core.perception.scene_dataset import SceneInput

    face = (TIP_X - 0.05, 0.01, 0.0)
    scene = SceneInput(np.zeros((480, 640, 3), np.uint8), picture(face), K, camera(), 0, "device", "test")
    pool = ReadPool(workers=1).start()
    try:
        end = time.monotonic() + 60
        while pool.state == "starting" and time.monotonic() < end:
            time.sleep(0.05)
        (got, pose), = pool.read([scene], dt.Deck(), "deck", None, (off(face), True))
    finally:
        pool.close()
    assert got.face == pytest.approx(face, abs=0.01)
    assert pose.translation_m[2] == pytest.approx(LENS[2], abs=0.003)  # the floor found
