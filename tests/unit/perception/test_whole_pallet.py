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


@pytest.mark.parametrize("y", [0.0, 0.15])
@pytest.mark.parametrize("gap, apart", [(0.0, False), (0.04, True), (0.05, True)])
def test_a_thing_standing_clear_beside_the_pallet_does_not_make_it_a_wider_thing(gap, apart, y):
    """docs/validation/2026-12-29-made-looks.md: a foot 4 cm beside it, nothing hidden, and no look read the pallet. What
    goes on from the deck's end without a gap is still a wider thing."""
    from forklift_core.perception.bundled_pallet import bundled_boxes

    spec, size = _spec(), (0.28, 0.10, 0.09)
    boxes = R.place([R.Box(b.centre_m, b.size_m) for b in bundled_boxes(spec)], x_m=0.7 + spec.deck_depth_m / 2, y_m=y, yaw_rad=0.0)
    front = 0.65 if apart else 0.7  # on from the deck: in one face with it
    boxes += [R.Box((front + size[0] / 2, y + spec.deck_width_m / 2 + gap + size[1] / 2, size[2] / 2), size)]
    scenes = tuple(R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=s, min_range_m=0.28) for s in range(3))
    params = dataclasses.replace(WHOLE, look_at=(0.7, y, 0.0, 0.3, 20.0), exterior_near_m=0.01)
    reads = bd.read_frame(scenes, spec, stage="C", params=params, b_openings_through=True)
    assert ["exterior" in r.entries[0].reasons for r in reads] == [not apart] * 3


@pytest.mark.parametrize("back", [0.0, 0.025])
def test_a_deck_going_on_a_little_behind_its_front_is_still_a_wider_thing(back):
    """Codex 2026-12-29 P2-1: slantwise a ray over the near centimetre meets such a deck just past it."""
    from forklift_core.perception.bundled_pallet import bundled_boxes

    spec, cam = _spec(), R.Camera(xyz_m=(0.0, 0.0, 0.34), tilt_rad=0.18)
    boxes = R.place([R.Box(b.centre_m, b.size_m) for b in bundled_boxes(spec)], x_m=0.7 + spec.deck_depth_m / 2, y_m=0.0, yaw_rad=0.0)
    deep = spec.deck_depth_m - back
    boxes += [R.Box((0.7 + back + deep / 2, spec.deck_width_m / 2 + 0.05, spec.entry_height_m + spec.deck_thickness_m / 2),
                    (deep, 0.10, spec.deck_thickness_m))]
    scenes = tuple(R.render(boxes, camera=cam, noise_k=NOISE_K, noise_seed=s, min_range_m=0.28) for s in range(3))
    params = dataclasses.replace(WHOLE, look_at=(0.7, 0.0, 0.0, 0.3, 20.0), exterior_near_m=0.01)
    assert all("exterior" in r.entries[0].reasons for r in bd.read_frame(scenes, spec, stage="C", params=params, b_openings_through=True))


def test_nothing_measured_there_is_no_place():
    scene = _scene(_spec())
    blind = dataclasses.replace(scene, depth_m=np.full_like(scene.depth_m, np.nan))
    assert wp.locate(blind, _spec(), (0.5, 0.0, 0.0, 0.3, 20.0)) == []
    assert wp.locate(scene, _spec(), (-3.0, 0.0, 0.0, 0.3, 20.0)) == []  # behind the camera


def _read(scenes, at=(0.7, 0.0, 0.0), **kw):
    return bd.read_frame(scenes, _spec(), stage="C", params=dataclasses.replace(WHOLE, look_at=(*at, 0.3, 20.0)), b_openings_through=True, **kw)


def test_c_finds_one_place_in_a_few_frames_and_gives_each_its_own_read():
    reads = _read(tuple(_scene(_spec(), face_x=0.7, y=0.03, yaw_deg=4.0, seed=s) for s in range(3)))
    assert len(reads) == 3 and len({(r.entries[0].x, r.entries[0].y, r.entries[0].yaw) for r in reads}) == 1
    for r in reads:
        (e,) = r.entries
        assert e.identity == "confirmed_shape" and not e.blocked and not e.evidence_only
        assert abs(e.x - 0.7) < 0.006 and abs(e.y - 0.03) < 0.004 and abs(math.degrees(e.yaw) - 4.0) < 0.8
        assert e.lens_to_face_m == pytest.approx(0.7, abs=0.01)
        assert r.floor is not None and r.low is not None and r.ahead is not None  # the blades' way is looked at as before
    assert len({id(r.low) for r in reads}) == 3


def test_what_only_one_of_the_frames_saw_in_an_opening_is_that_frames_to_say():
    """Codex 2026-12-29 P1: the median of three frames drops a thing seen in one of them, and its blocked vote with it."""
    from forklift_core.perception.bundled_pallet import bundled_boxes

    spec = _spec()
    pallet = R.place([R.Box(b.centre_m, b.size_m) for b in bundled_boxes(spec)], x_m=0.8 + spec.deck_depth_m / 2, y_m=0.0, yaw_rad=0.0)
    thing = R.Box((0.80, -0.095, 0.03), (0.05, 0.075, 0.06))
    shot = [R.render([*pallet, thing] if k == 1 else pallet, camera=CAM, noise_k=NOISE_K, noise_seed=k, min_range_m=0.28) for k in range(3)]
    reads = _read(tuple(shot), at=(0.8, 0.0, 0.0))
    assert [r.entries[0].blocked for r in reads] == [False, True, False]
    assert abs(reads[1].entries[0].x - 0.8) < 0.006


@pytest.mark.parametrize("boxes", [
    [R.Box((0.85, 0.0, 0.0425), (0.30, 0.42, 0.085))],                                               # a closed box of its size
    [R.Box((0.85, 0.0, 0.0425), (0.12, 0.12, 0.085))],                                               # something small
    [R.Box((1.0, 0.0, 0.5), (0.05, 2.0, 1.0))],                                                      # a wall
    [],                                                                                              # the bare floor
], ids=["box", "small", "wall", "floor"])
def test_what_is_no_pallet_gives_no_vote(boxes):
    scene = R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=0, min_range_m=0.28)
    (r,) = _read((scene,))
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
