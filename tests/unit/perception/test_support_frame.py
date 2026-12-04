"""A raised job's near detection in support coordinates (docs/plans/2026-12-04-lift-height-a2b-perception.md 2.6).

The detector's every height (floor filter, opening band, ray classification, lower-band clipping) is measured from
z = 0 of the base frame its input carries. Lowering the camera by the support height s in that input puts the
support at z = 0; raising the result's pocket centres by s puts them back in the base frame. Test 3 of the plan:
synthetic detection on a 0.13 m support and the s = 0 regression.
"""

import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest

from forklift_core.perception import support_frame
from forklift_core.perception.pallet_geometry import load_pallet_geometry
from forklift_core.perception.pallet_prior import load_pallet_prior
from forklift_core.perception.pocket_detector import DetectorParams, detect_pockets
from tools import scene_rig

ROOT = Path(__file__).resolve().parents[3]
GEOMETRY = load_pallet_geometry(ROOT / "config/pallet_geometry_epal6.yaml")
PRIOR = load_pallet_prior(ROOT / "config/pallet_prior_epal6.yaml")
PARAMS = DetectorParams.derived_for(PRIOR)
CAMERA = scene_rig.Camera((0.75, 0.0, 0.27))  # the lift-0 perception camera height of the A2b scenes
SUPPORT_M = 0.13


T11 = load_pallet_geometry(ROOT / "config/pallet_geometry_t11_06.yaml")
T11_PRIOR = load_pallet_prior(ROOT / "config/pallet_prior_t11_06.yaml")


def _scene(x_m, support_m, geometry=GEOMETRY):
    """A pallet (EPAL 6 unless given) at x on a box support whose front edge is 0.10 m behind the entry face
    (SUPPORT_SETBACK_M)."""
    boxes = [scene_rig.Box((b.centre_m[0], b.centre_m[1], b.centre_m[2] + support_m), b.size_m, b.yaw_rad)
             for b in scene_rig.place(scene_rig.pallet(geometry), x_m=x_m)]
    if support_m > 0:
        half = geometry.overall_depth_m / 2
        x0, x1 = x_m - half + 0.10, x_m + half + 0.3
        boxes.append(scene_rig.Box(((x0 + x1) / 2, 0.0, support_m / 2), (x1 - x0, 1.4, support_m)))
    return scene_rig.render(boxes, camera=CAMERA, quantize=False)


def test_lowering_moves_only_the_camera_height():
    scene = _scene(2.2, SUPPORT_M)
    low = support_frame.lowered(scene, SUPPORT_M)
    t, u = scene.base_from_optical, low.base_from_optical
    assert np.array_equal(np.asarray(u.rotation), np.asarray(t.rotation))
    assert np.allclose(np.subtract(u.translation_m, t.translation_m), (0.0, 0.0, -SUPPORT_M), atol=0, rtol=0)
    assert (u.source_frame, u.target_frame) == (t.source_frame, t.target_frame)
    assert low.depth_m is scene.depth_m and low.intrinsics == scene.intrinsics and low.stamp_ns == scene.stamp_ns


@pytest.mark.parametrize("s", [float("nan"), -0.001, float("inf")])
def test_a_support_height_must_be_finite_and_nonnegative(s):
    scene = _scene(2.2, 0.0)
    with pytest.raises(ValueError):
        support_frame.lowered(scene, s)
    detection = detect_pockets(scene, PRIOR, PARAMS)
    with pytest.raises(ValueError):
        support_frame.raised(detection, s)


def test_zero_is_the_floor_input_and_result_unchanged():
    scene = _scene(2.2, 0.0)
    assert support_frame.lowered(scene, 0.0) is scene
    detection = detect_pockets(scene, PRIOR, PARAMS)
    assert support_frame.raised(detection, 0.0) is detection


@pytest.mark.parametrize("x_m", [2.2, 2.3])
def test_a_pallet_on_a_raised_support_is_detected_only_in_support_coordinates(x_m):
    scene = _scene(x_m, SUPPORT_M)
    assert detect_pockets(scene, PRIOR, PARAMS).observation.status != "valid"
    found = support_frame.raised(detect_pockets(support_frame.lowered(scene, SUPPORT_M), PRIOR, PARAMS), SUPPORT_M)
    obs = found.observation
    assert obs.status == "valid", obs.reason
    truth = scene_rig.true_pockets(GEOMETRY, x_m=x_m) + (0.0, 0.0, SUPPORT_M)
    pockets = sorted((obs.left.center_m, obs.right.center_m), key=lambda p: -p[1])
    for got, want in zip(pockets, truth):
        assert math.dist(got, want) <= 0.02


@pytest.mark.parametrize("x_m", [2.2, 2.3])
def test_the_lowered_reading_matches_the_same_pallet_on_the_floor(x_m):
    """The band, the ray classes, the column grid and the lower-band check all run in support coordinates: the
    raised pallet read through the lowered input gives the floor pallet's pockets."""
    floor = detect_pockets(_scene(x_m, 0.0), PRIOR, PARAMS).observation
    raised = detect_pockets(support_frame.lowered(_scene(x_m, SUPPORT_M), SUPPORT_M), PRIOR, PARAMS).observation
    assert floor.status == raised.status == "valid"
    for a, b in ((floor.left, raised.left), (floor.right, raised.right)):
        assert math.dist(a.center_m, b.center_m) <= 0.002
    assert raised.insertion_yaw_rad == pytest.approx(floor.insertion_yaw_rad, abs=1e-3)


def test_raising_adds_the_support_height_to_both_pocket_centres_only():
    scene = _scene(2.2, 0.0)
    detection = detect_pockets(scene, PRIOR, PARAMS)
    up = support_frame.raised(detection, SUPPORT_M)
    for a, b in ((detection.observation.left, up.observation.left),
                 (detection.observation.right, up.observation.right)):
        assert np.allclose(np.subtract(b.center_m, a.center_m), (0.0, 0.0, SUPPORT_M), atol=1e-12)
        assert dataclasses.replace(b, center_m=a.center_m) == a
    assert dataclasses.replace(up.observation, left=detection.observation.left,
                               right=detection.observation.right) == detection.observation
    assert up.diagnostics == detection.diagnostics


def test_raising_an_observation_without_pockets_passes_it_through():
    scene = _scene(1.7, 0.0)
    detection = detect_pockets(scene, PRIOR, PARAMS)
    assert detection.observation.left is None
    assert support_frame.raised(detection, SUPPORT_M) == detection


@pytest.mark.parametrize("x_m", [2.15, 2.95])
def test_a_t11_on_a_raised_support_is_detected_in_support_coordinates(x_m):
    """Codex A2b-1 review P2-3: the T11 x 0.6 face too. The same rig reads T11 at 4 of x = 1.4-3.2 m (0.05 m steps)
    on the floor and 4 on the support (2.15, 2.9, 2.95, 3.2), none with the plain input; the Isaac scenes are EPAL 6,
    so this is the T11 case's only check."""
    params = DetectorParams.derived_for(T11_PRIOR)
    scene = _scene(x_m, SUPPORT_M, T11)
    assert detect_pockets(scene, T11_PRIOR, params).observation.status != "valid"
    found = support_frame.raised(detect_pockets(support_frame.lowered(scene, SUPPORT_M), T11_PRIOR, params),
                                 SUPPORT_M)
    obs = found.observation
    assert obs.status == "valid", obs.reason
    truth = scene_rig.true_pockets(T11, x_m=x_m) + (0.0, 0.0, SUPPORT_M)
    pockets = sorted((obs.left.center_m, obs.right.center_m), key=lambda p: -p[1])
    for got, want in zip(pockets, truth):
        assert math.dist(got, want) <= 0.02
