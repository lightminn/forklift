"""Design docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md 3.3-3.5: evidence against the model's expected
depth, B and C rules, confirmed_shape. CPU rig, team noise; the judge never sees the placement."""
import dataclasses
import math

import numpy as np
import pytest

from forklift_core.perception import bundled_pallet as bp
from forklift_core.perception import bundled_recognition as br
from forklift_core.perception.instance_fit import camera_xyz, pixel_rays
from test_bundled_layered_front import CAM, NOISE_K, _scene, _spec
from tools import scene_rig as R


def _judge(scene, stage, *, b_through=True, spec=None):
    return br.bundled_candidates(scene, spec or _spec(), stage=stage, b_openings_through=b_through)


def _near(cands, x, y=0.0, tol=0.01):
    return [c for c in cands if math.hypot(c.face_centre_xy[0] - x, c.face_centre_xy[1] - y) <= tol]


@pytest.mark.parametrize("stage, face_x, yaw_deg, y, face", [
    ("C", 0.5, 0.0, 0.0, "a"), ("C", 0.8, 0.0, 0.0, "a"), ("C", 0.8, -10.0, 0.05, "b"), ("C", 1.0, 0.0, 0.0, "a"),
    ("B", 1.5, 0.0, 0.0, "a"), ("B", 1.5, 10.0, 0.0, "a"), ("B", 2.0, 0.0, 0.0, "a"), ("B", 2.0, 0.0, 0.0, "b"),
])
def test_the_pallet_is_confirmed_under_its_stage(stage, face_x, yaw_deg, y, face):
    for seed in range(2):
        cands = _judge(_scene(_spec(), face_x=face_x, y=y, yaw_deg=yaw_deg, face=face, seed=seed), stage)
        hit = _near(cands, face_x, y, tol=0.02)
        assert len(hit) == 1 and hit[0].identity == "confirmed_shape", [(c.reasons, c.face_centre_xy) for c in cands]
        if stage == "B":
            assert hit[0].openings_through  # what C inherits
        if stage == "C" and face_x <= 0.8:
            assert hit[0].fit.face == face  # the setbacks tell the faces apart near


def test_c_without_b_opening_evidence_is_not_registrable_but_its_shape_passes():
    (c,) = _near(_judge(_scene(_spec(), face_x=0.8), "C", b_through=None), 0.8)
    assert c.identity == "unconfirmed" and c.reasons == ("b_openings_unverified",) and c.shape_reasons == ()


def test_c_beyond_its_reach_is_not_registrable():
    (c,) = _near(_judge(_scene(_spec(), face_x=1.5), "C"), 1.5, tol=0.02)
    assert "c_too_far" in c.reasons


def _stand_boxes(*, width=0.42, legs=(-0.19, 0.0, 0.19), setback=0.0, x=1.5):
    boxes = [R.Box((x + 0.15, 0.0, 0.075), (0.30, width, 0.02))]
    for yy in legs:
        for row in (setback + 0.02, 0.15, 0.30 - setback - 0.02):
            boxes.append(R.Box((x + row, yy, 0.0325), (0.04, 0.0425, 0.065)))
    return boxes


def _stand(*, width=0.42, legs=(-0.19, 0.0, 0.19), setback=0.0, plate=None, plate_width=None, x=1.5, seed=0):
    """A stand like the pallet's front: deck 2 cm on legs 6.5 cm, legs set back ``setback``; ``plate`` m behind the
    deck's front edge a plate closes the whole opening, or only ``plate_width`` of it at the right blade's centre."""
    boxes = _stand_boxes(width=width, legs=legs, setback=setback, x=x)
    if plate is not None and plate_width is None:
        boxes.append(R.Box((x + plate + 0.005, 0.0, 0.0325), (0.01, width - 0.01, 0.065)))
    elif plate is not None:
        boxes.append(R.Box((x + plate + 0.005, -0.095, 0.0325), (0.01, plate_width, 0.065)))
    return R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28)


@pytest.mark.parametrize("plate", [0.03, 0.06, 0.12, 0.17])
@pytest.mark.parametrize("x", [1.5, 2.0])
def test_a_closed_opening_is_refused_at_b(plate, x):
    cands = _judge(_stand(setback=0.0125, plate=plate, x=x), "B")
    assert not [c for c in cands if c.identity == "confirmed_shape"]
    assert not any(c.openings_through for c in cands)


@pytest.mark.parametrize("x", [1.5, 2.0])
def test_a_narrow_plate_where_the_blade_goes_is_refused_at_b(x):
    # Codex round 5 P1: 18 mm wide, 170 mm in, at one blade's centre -- small against the whole opening
    for seed in range(3):
        cands = _judge(_stand(setback=0.0125, plate=0.17, plate_width=0.018, x=x, seed=seed), "B")
        assert not [c for c in cands if c.identity == "confirmed_shape" or c.openings_through]


@pytest.mark.parametrize("x", [1.5, 2.0])
def test_a_bar_at_the_blades_height_is_refused_where_b_can_see_it(x):
    # Codex rounds 6 P1-1 / 7 P1: 55 mm wide, 10 mm tall, 35-45 mm up, 170 mm in -- dense where it stands. At 1.5 m
    # only rays entering 60-63 mm up (just under the deck) reach it: the blocking band goes up to 63 mm
    from tools.bundled_scenes import INTRINSICS_848
    for seed in range(3):
        boxes = _stand_boxes(setback=0.0125, x=x) + [R.Box((x + 0.175, -0.095, 0.040), (0.01, 0.055, 0.010))]
        scene = R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28,
                         intrinsics=INTRINSICS_848)
        assert not [c for c in _judge(scene, "B") if c.identity == "confirmed_shape" or c.openings_through]


@pytest.mark.parametrize("dy", [-0.015, 0.015])
def test_the_b_judgement_does_not_depend_on_where_the_interior_rows_are_guessed(dy, monkeypatch):
    # Codex round 7 P2-1: the same frame and pose, the judge's middle and back rows 15 mm sideways -> still confirmed
    from tools.bundled_scenes import INTRINSICS_848
    spec = _spec()
    scene = R.render(R.place([R.Box(b.centre_m, b.size_m) for b in bp.bundled_boxes(spec)],
                             x_m=1.5 + 0.15 * math.cos(math.radians(10)), y_m=0.15 * math.sin(math.radians(10)),
                             yaw_rad=math.radians(10)), camera=CAM, noise_k=0.0, noise_seed=0, min_range_m=0.28,
                     intrinsics=INTRINSICS_848)
    (c,) = _near(_judge(scene, "B"), 1.5, tol=0.02)
    assert c.identity == "confirmed_shape" and c.openings_through
    real = br.model_boxes

    def shifted(spec_, fit, **kw):
        out = real(spec_, fit, **kw)
        left = np.array([-math.sin(fit.yaw_rad), math.cos(fit.yaw_rad), 0.0])
        return [(role, centre + dy * left if role == "leg_inner" else centre, size, yaw)
                for role, centre, size, yaw in out]

    monkeypatch.setattr(br, "model_boxes", shifted)
    rays, cam = pixel_rays(scene), camera_xyz(scene)
    ev = br.bundled_evidence(scene.depth_m, rays, cam, c.fit, spec)
    reasons, _, through = br.judge_evidence("B", c.fit, ev, spec, br.BundledParams(), b_openings_through=None)
    assert [r for r in reasons if r != "spec_provisional"] == [] and through


@pytest.mark.parametrize("x", [1.5, 2.0])
def test_a_plate_whose_returns_are_lost_is_not_through(x):
    # Codex round 6 P1-2: the 18 mm plate's returns dropped -- the bins the model lets rays reach still need them
    plate = _stand(setback=0.0125, plate=0.17, plate_width=0.018, x=x)
    clean = _stand(setback=0.0125, x=x)
    depth = plate.depth_m.copy()
    depth[np.abs(plate.depth_m - clean.depth_m) > 0.02] = np.nan
    cands = _judge(dataclasses.replace(plate, depth_m=depth), "B")
    assert not [c for c in cands if c.identity == "confirmed_shape" or c.openings_through]


def test_the_through_reading_does_not_depend_on_the_interior_model():
    # Codex round 5 P2-2: the same frame and pose, the judge's interior rows thicker -> the same through counts
    spec = _spec()
    scene = _scene(spec, face_x=2.0, seed=1)
    (c,) = _near(_judge(scene, "B"), 2.0, tol=0.02)
    other = dataclasses.replace(spec, row_width_top_m=spec.row_width_top_m + 0.02,
                                row_width_bottom_m=spec.row_width_bottom_m + 0.02)
    rays, cam = pixel_rays(scene), camera_xyz(scene)
    a = br.bundled_evidence(scene.depth_m, rays, cam, c.fit, spec)
    b = br.bundled_evidence(scene.depth_m, rays, cam, c.fit, other)
    for oa, ob in zip(a["openings"], b["openings"], strict=True):
        assert oa["through_px"] == ob["through_px"] and [t for *_, t in oa["lane"]] == [t for *_, t in ob["lane"]]


def test_the_tuned_params_reach_the_proposers_fallback():
    # Codex round 5 P2-3: near, only the fallback keeps the pallet; a stricter deck count there drops it
    scene = _scene(_spec(), face_x=0.8)
    assert _near(_judge(scene, "C"), 0.8)
    strict = dataclasses.replace(br.BundledParams(), deck_min_points=10**6)
    assert not br.bundled_candidates(scene, _spec(), stage="C", b_openings_through=True, params=strict)


def test_a_flat_front_passes_b_and_is_refused_at_c():
    # B cannot see a 12 mm setback through 2 m noise (3.3): it only approaches; C refuses
    assert [c.identity for c in _near(_judge(_stand(x=1.5), "B"), 1.5, tol=0.02)] == ["confirmed_shape"]
    (c,) = _near(_judge(_stand(x=0.8), "C"), 0.8, tol=0.02)
    assert c.identity == "unconfirmed" and "setback_mismatch" in c.shape_reasons


@pytest.mark.parametrize("stage, x", [("B", 1.5), ("C", 0.8)])
def test_a_wider_thing_with_the_same_legs_is_refused(stage, x):
    assert not [c for c in _judge(_stand(width=0.60, setback=0.0125, x=x), stage) if c.identity == "confirmed_shape"]


def test_two_legs_are_refused_at_c():
    cands = _judge(_stand(legs=(-0.19, 0.19), setback=0.0125, x=0.8), "C")
    assert not [c for c in cands if c.shape_reasons == ()]


def test_unmeasured_interior_rows_do_not_decide():
    # the middle and back rows stand elsewhere than the model's estimate: the pallet is still confirmed
    spec = _spec()
    boxes = []
    for b in bp.bundled_boxes(spec):
        cx, cy, cz = b.centre_m
        sx, sy, sz = b.size_m
        if b.name.startswith("leg_x1"):
            cx += 0.03
        if b.name.startswith("leg_x2"):
            sx += 0.015
            cx += 0.0075
        boxes.append(R.Box((cx, cy, cz), (sx, sy, sz)))
    for stage, x in (("B", 1.5), ("B", 2.0), ("C", 0.8)):
        scene = R.render(R.place(boxes, x_m=x + 0.15), camera=CAM, noise_k=NOISE_K, noise_seed=0, min_range_m=0.28)
        hit = _near(_judge(scene, stage), x, tol=0.02)
        assert [c.identity for c in hit] == ["confirmed_shape"], [c.reasons for c in hit]


@pytest.mark.parametrize("dz, dpitch, expected", [
    # a camera higher than stated and pitched less down both lower the floor seen at the site: they add up
    (0.0, 0.0, ()), (0.005, -0.5, ()), (-0.005, 0.5, ()),
    (0.010, -1.0, ("floor_mismatch",)), (-0.010, 1.0, ("floor_mismatch",)),
])
def test_mount_errors_at_the_candidate_site(dz, dpitch, expected):
    # rendered from the true mount, judged with the stated one (CAM): the shape survives; past 15 mm at the
    # candidate site the frame is not registrable (3.5)
    true_cam = R.Camera((0.0, 0.0, 0.27 + dz), CAM.tilt_rad + math.radians(dpitch))
    spec = _spec()
    boxes = [R.Box(b.centre_m, b.size_m) for b in bp.bundled_boxes(spec)]
    seen = R.render(R.place(boxes, x_m=0.8 + 0.15), camera=true_cam, noise_k=NOISE_K, noise_seed=0, min_range_m=0.28)
    stated = dataclasses.replace(seen, base_from_optical=CAM.base_from_optical())
    cands = _judge(stated, "C")
    near = [c for c in cands if abs(c.face_centre_xy[1]) < 0.05 and 0.7 < c.face_centre_xy[0] < 0.9]
    if not expected:
        assert len(near) == 1 and near[0].reasons == (), [(c.reasons, c.face_centre_xy) for c in cands]
    else:
        # never registrable: either the shape fits and the floor check refuses, or (floor seen 24 mm high) the
        # proposer's floor removal already merges the pallet into the floor
        assert not [c for c in cands if c.identity == "confirmed_shape"]
        assert all(set(expected) <= set(c.reasons) for c in near)


def test_an_unmeasured_field_blocks_registration_not_the_shape():
    spec = _spec()
    est = dataclasses.replace(spec, provenance={**spec.provenance, "setback_b_m": "estimate"})
    for stage, x in (("B", 1.5), ("C", 0.8)):
        (c,) = _near(_judge(_scene(spec, face_x=x), stage, spec=est), x, tol=0.02)
        assert c.identity == "unconfirmed" and c.reasons[-1] == "spec_provisional" and c.shape_reasons == ()
