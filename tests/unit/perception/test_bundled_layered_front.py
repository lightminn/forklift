"""Design docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md 3.2: the two-layer front of the bundled pallet."""
import dataclasses
import math

import numpy as np
import pytest

from forklift_core.perception import bundled_pallet as bp
from forklift_core.perception import bundled_recognition as br
from forklift_core.perception.instance_fit import camera_xyz, pixel_rays
from tools import scene_rig as R

SB_A = [0.014, 0.012, 0.016]  # [centre, left end, right end] of face a
SB_B = [0.013, 0.015, 0.011]
CAM = R.Camera(xyz_m=(0.0, 0.0, 0.27), tilt_rad=0.10)
NOISE_K = 0.0060  # team D435i 848 noise scale (config/depth_noise_d435i_team.yaml)


def _spec(sb_a=SB_A, sb_b=SB_B):
    m = lambda v: {"value": v, "provenance": "measured"}  # noqa: E731
    model = {"face_42": {"leg_width_top_m": m(0.045), "leg_width_bottom_m": m(0.040), "leg_spacing_m": m(0.19),
                         "leg_setback_m": m(sb_a)},
             "face_30": {"leg_width_top_m": m(0.035), "leg_width_bottom_m": m(0.030), "leg_spacing_m": m(0.12)},
             "entry_height_m": m(0.065), "deck_thickness_m": m(0.02), "deck_outline_m": m([0.42, 0.30])}
    return bp.spec_from_model(model, setback_b=m(sb_b))


def _scene(spec, *, face_x=0.5, y=0.0, yaw_deg=0.0, seed=0, face="a", cam=CAM):
    """The pallet with ``face`` toward the camera, its front deck edge centre at (face_x, y), the insertion yaw."""
    yaw = math.radians(yaw_deg) + (math.pi if face == "b" else 0.0)
    boxes = [R.Box(b.centre_m, b.size_m) for b in bp.bundled_boxes(spec)]
    ins = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
    centre = np.array([face_x, y]) + ins * spec.deck_depth_m / 2
    placed = R.place(boxes, x_m=float(centre[0]), y_m=float(centre[1]), yaw_rad=yaw)
    return R.render(placed, camera=cam, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28)


def _points(scene):
    rays = pixel_rays(scene)
    ok = np.isfinite(scene.depth_m)
    return camera_xyz(scene) + scene.depth_m[ok, None] * rays[ok]


def _pallet_points(pts, spec, face_x, y, yaw_deg, height_m=0.0):
    """An oracle mask: points above the floor inside the pallet's footprint (+2 cm)."""
    ins = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
    left = np.array([-ins[1], ins[0]])
    rel = pts[:, :2] - np.array([face_x, y])
    s, u = rel @ ins, rel @ left
    return pts[(pts[:, 2] > 0.006 + height_m) & (s > -0.02) & (s < spec.deck_depth_m + 0.02)
               & (np.abs(u) < spec.deck_width_m / 2 + 0.02)]


@pytest.mark.parametrize("face_x, yaw_deg, y, face", [
    (0.5, 0.0, 0.0, "a"), (0.8, 0.0, 0.0, "a"), (0.8, 10.0, 0.0, "a"), (0.8, -10.0, 0.05, "b"), (1.0, 0.0, -0.1, "a"),
])
def test_deck_front_recovered_not_the_legs_nor_the_top(face_x, yaw_deg, y, face):
    spec = _spec()
    scene = _scene(spec, face_x=face_x, y=y, yaw_deg=yaw_deg, face=face)
    pts = _points(scene)
    got = br.fit_layered_front(_pallet_points(pts, spec, face_x, y, yaw_deg), pts, camera_xyz(scene), spec)
    assert got.ok, got.reason
    ins = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
    err = np.asarray(got.face_centre_xy) - np.array([face_x, y])
    assert abs(err @ ins) <= 0.005           # along the insertion: the deck edge, not 12-16 mm back at the legs
    assert abs(err @ np.array([-ins[1], ins[0]])) <= 0.015
    assert abs(math.degrees(got.yaw_rad) - yaw_deg) <= 1.0
    assert got.face == face
    seen = (SB_A if face == "a" else SB_B)
    assert np.allclose(got.setbacks_seen_m, (seen[2], seen[0], seen[1]), atol=0.005)


def test_extrinsic_height_and_tilt_errors_do_not_empty_the_bands():
    spec = _spec()
    scene = _scene(spec, face_x=0.8)
    pts = _points(scene)
    # the stated mount is 10 mm low and 1 deg pitched: every point moves the same way (the floor with it)
    c, s = math.cos(math.radians(1.0)), math.sin(math.radians(1.0))
    tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    cam = camera_xyz(scene)
    moved = (pts - cam) @ tilt.T + cam - np.array([0, 0, 0.010])
    got = br.fit_layered_front(_pallet_points(moved, spec, 0.8, 0.0, 0.0, height_m=-0.03), moved, cam, spec)
    assert got.ok, got.reason
    assert abs(got.face_centre_xy[0] - 0.8) <= 0.008


@pytest.mark.parametrize("change, reason", [
    (dict(sb_a=[0.0, 0.0, 0.0], sb_b=[0.0, 0.0, 0.0]), "setback"),   # a flat front: no layering
    (dict(sb_a=[0.030, 0.030, 0.030], sb_b=[0.030, 0.030, 0.030]), "setback"),  # legs much deeper than measured
])
def test_a_front_unlike_the_measured_one_is_refused(change, reason):
    shown = _spec(**change)  # what stands in the scene
    scene = _scene(shown, face_x=0.8)
    pts = _points(scene)
    got = br.fit_layered_front(_pallet_points(pts, shown, 0.8, 0.0, 0.0), pts, camera_xyz(scene), _spec())
    assert not got.ok and reason in got.reason


def test_a_missing_leg_is_refused():
    spec = _spec()
    boxes = [R.Box(b.centre_m, b.size_m) for b in bp.bundled_boxes(spec) if b.name != "leg_x0_y2"]
    placed = R.place(boxes, x_m=0.8 + 0.15)
    scene = R.render(placed, camera=CAM, noise_k=NOISE_K, noise_seed=0, min_range_m=0.28)
    pts = _points(scene)
    got = br.fit_layered_front(_pallet_points(pts, spec, 0.8, 0.0, 0.0), pts, camera_xyz(scene), spec)
    assert not got.ok and got.reason in ("leg_missing", "setback_mismatch")  # the middle leg behind shows through


def test_no_local_floor_is_not_judged():
    spec = _spec()
    scene = _scene(spec, face_x=0.8)
    pts = _points(scene)
    pallet = _pallet_points(pts, spec, 0.8, 0.0, 0.0)
    got = br.fit_layered_front(pallet, pallet, camera_xyz(scene), spec)
    assert not got.ok and got.reason == "no_local_floor"


def test_params_are_frozen_defaults():
    p = br.BundledParams()
    with pytest.raises(dataclasses.FrozenInstanceError):
        p.yaw_half_deg = 1.0


def test_the_binned_envelope_is_the_per_bin_envelope_bit_for_bit():
    """Read-speed plan (a)-1: one stable sort and one percentile per bin length give, bin by bin, exactly the
    support the per-bin loop gave -- ties, single-point bins and values on the quantile included."""
    g = np.random.default_rng(7)
    params = br.BundledParams()
    for trial in range(300):
        n = int(g.integers(0, 500))
        s = g.normal(1.5, 0.04, n)
        if trial % 3 == 0:
            s = np.round(s, 3)  # the depth grid: many ties
        bins = g.integers(-6, 7, n) if trial % 5 else np.zeros(n, int)
        tol = float(g.uniform(0.0, 0.02))
        want = np.zeros(n, bool)
        for b in np.unique(bins):
            idx = np.nonzero(bins == b)[0]
            want[idx] = br._envelope(s[idx], tol, params.env_quantile)  # noqa: SLF001
        got = br._binned_envelope(s, bins, tol, params.env_quantile)  # noqa: SLF001
        assert got.dtype == want.dtype and got.tobytes() == want.tobytes()
    # a one-element quantile list (the config loader passes it through) reads as the per-bin loop did
    s = g.normal(1.5, 0.04, 40)
    bins = np.repeat(np.arange(8), 5)
    want = np.zeros(40, bool)
    for b in range(8):
        want[bins == b] = br._envelope(s[bins == b], 0.01, [10.0])  # noqa: SLF001
    assert br._binned_envelope(s, bins, 0.01, [10.0]).tobytes() == want.tobytes()  # noqa: SLF001
    # the stacked percentile itself, row by row, is the 1-D one to the bit (the plan's premise, checked here)
    rows = np.round(g.normal(1.5, 0.04, (40, 17)), 3)
    stacked = np.percentile(rows, params.env_quantile, axis=1)
    assert stacked.tobytes() == np.array([np.percentile(r, params.env_quantile) for r in rows]).tobytes()
