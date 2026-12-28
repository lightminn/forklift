"""perception/whole_pallet.py: the bundled pallet by its whole shape, and C's reads made with it."""
import dataclasses
import math

import numpy as np
import pytest
from test_bundled_layered_front import CAM, NOISE_K, _scene, _spec

from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import bundled_recognition as br
from forklift_core.perception import whole_pallet as wp
from tools import scene_rig as R

WHOLE = br.BundledParams(whole_frames=3)
DEC = {"n_c_frames": 1, "c_cluster_m": 0.03, "c_cluster_deg": 3.0, "c_vote_share": 0.6667, "c_spread_lateral_m": 0.01,
       "c_spread_along_m": 0.015, "c_spread_deg": 1.5, "c_ambiguous_share": 0.3333, "b_distance_min_m": 1.5, "b_distance_max_m": 2.0}


def _off(got, x, y, deg):
    return abs(got[0] - x), abs(got[1] - y), abs(math.degrees(got[2]) - deg)


def test_frames_of_one_look_become_their_pixels_median_where_half_of_them_measured():
    n = np.nan
    a = np.array([[1.0, 1.0, n, 1.0]])
    b = np.array([[3.0, n, n, 9.0]])
    c = np.array([[2.0, 2.0, 5.0, 1.2]])
    assert np.allclose(wp.fused([a, b, c]), [[2.0, 1.5, n, 1.2]], equal_nan=True)
    assert wp.fused([a]) is not None and np.array_equal(wp.fused([a]), a.astype(np.float32), equal_nan=True)
    assert np.allclose(wp.fused([a, b]), [[2.0, 1.0, n, 5.0]], equal_nan=True)


@pytest.mark.parametrize("n, sizes", [(15, [3] * 5), (14, [3, 3, 3, 5]), (4, [4]), (2, [2]), (1, [1])])
def test_a_short_look_loses_no_frame(n, sizes):
    got = wp.grouped(range(n), 3)
    assert [len(g) for g in got] == sizes and [v for g in got for v in g] == list(range(n))


@pytest.mark.parametrize("x, y, deg", [(0.7, 0.0, 0.0), (0.7, 0.05, 12.0), (1.0, -0.08, -9.0), (1.2, 0.1, 5.0)])
@pytest.mark.parametrize("told", [(0.0, 0.0, 0.0), (0.18, -0.15, 12.0)])
def test_the_pallet_is_found_where_it_stands_though_looked_for_elsewhere(x, y, deg, told):
    spec = _spec()
    scene = wp.one_scene([_scene(spec, face_x=x, y=y, yaw_deg=deg, seed=s) for s in range(3)])
    (face, off), *more = wp.locate(scene, spec, (x + told[0], y + told[1], math.radians(deg + told[2]), 0.30, 20.0))
    dx, dy, dw = _off(face, x, y, deg)
    assert dx < 0.006 and dy < 0.004 and dw < 0.8 and off < 0.4 and not more


def test_a_second_pallet_beside_it_is_told_too():
    spec, boxes = _spec(), []
    from forklift_core.perception.bundled_pallet import bundled_boxes

    for y in (-0.26, 0.26):
        boxes += R.place([R.Box(b.centre_m, b.size_m) for b in bundled_boxes(spec)], x_m=0.9 + spec.deck_depth_m / 2, y_m=y, yaw_rad=0.0)
    scene = R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=0, min_range_m=0.28)
    got = wp.locate(scene, spec, (0.9, 0.0, 0.0, 0.30, 20.0))
    assert sorted(round(f[1], 1) for f, _ in got) == [-0.3, 0.3]


def test_nothing_measured_there_is_no_place():
    scene = _scene(_spec())
    blind = dataclasses.replace(scene, depth_m=np.full_like(scene.depth_m, np.nan))
    assert wp.locate(blind, _spec(), (0.5, 0.0, 0.0, 0.3, 20.0)) == []
    assert wp.locate(scene, _spec(), (-3.0, 0.0, 0.0, 0.3, 20.0)) == []  # behind the camera


def _read(scene, at=(0.7, 0.0, 0.0), **kw):
    return bd.read_frame(scene, _spec(), stage="C", params=dataclasses.replace(WHOLE, look_at=(*at, 0.3, 20.0)), b_openings_through=True, **kw)


def test_c_reads_a_few_frames_as_one_pallet_sure_of_it():
    scenes = tuple(_scene(_spec(), face_x=0.7, y=0.03, yaw_deg=4.0, seed=s) for s in range(3))
    r = _read(scenes)
    (e,) = r.entries
    assert e.identity == "confirmed_shape" and not e.blocked and not e.evidence_only
    assert abs(e.x - 0.7) < 0.006 and abs(e.y - 0.03) < 0.004 and abs(math.degrees(e.yaw) - 4.0) < 0.8
    assert e.lens_to_face_m == pytest.approx(0.7, abs=0.01)
    assert r.floor is not None and r.low is not None and r.ahead is not None  # the blades' way is looked at as before


@pytest.mark.parametrize("boxes", [
    [R.Box((0.85, 0.0, 0.0425), (0.30, 0.42, 0.085))],                                               # a closed box of its size
    [R.Box((0.85, 0.0, 0.0425), (0.12, 0.12, 0.085))],                                               # something small
    [R.Box((1.0, 0.0, 0.5), (0.05, 2.0, 1.0))],                                                      # a wall
    [],                                                                                              # the bare floor
], ids=["box", "small", "wall", "floor"])
def test_what_is_no_pallet_gives_no_vote(boxes):
    scene = R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=0, min_range_m=0.28)
    r = _read((scene,))
    assert not [e for e in r.entries if e.identity == "confirmed_shape"]
    d = bd.c_decide([r], (0.7, 0.0, 0.0), (0.3, 20.0), DEC, centre_depth_m=0.30, openings_apart=True)
    # a closed box of the pallet's size may be come up to, as with the front edge: the forks' gate keeps out of it
    assert d.status != "c_result" or bd.mostly_blocked(d.blockage), d


def test_without_the_place_or_the_switch_the_front_is_read_as_before():
    scene = _scene(_spec(), face_x=0.7)
    old = bd.read_frame(scene, _spec(), stage="C", params=br.BundledParams(whole_frames=0))
    same = bd.read_frame(scene, _spec(), stage="C", params=WHOLE)
    assert old.entries == same.entries and old.counts == same.counts
    b = bd.read_frame(scene, _spec(), stage="B", params=dataclasses.replace(WHOLE, look_at=(0.7, 0.0, 0.0, 0.3, 20.0)))
    assert b.entries == bd.read_frame(scene, _spec(), stage="B", params=WHOLE).entries
