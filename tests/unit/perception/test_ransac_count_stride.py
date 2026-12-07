"""#46 2: ``FitParams.ransac_count_stride`` counts each RANSAC candidate's inliers on every k-th point only; the
candidates (same rng draws) and every step after the choice use all points. 1 (the default) is the fit as before."""
import math
import pickle
from dataclasses import replace

import numpy as np

from forklift_core.perception import instance_fit as F

from test_bundled_layered_front import _scene, _spec


def _pts(seed=0, x=1.75):
    scene = _scene(_spec(), face_x=x, seed=seed)
    depth = np.asarray(scene.depth_m, float)
    ok = np.isfinite(depth) & (depth > 0)
    pts = F.camera_xyz(scene) + depth[ok, None] * F.pixel_rays(scene)[ok]
    return pts[pts[:, 2] > 0.02], F.camera_xyz(scene)


def test_stride_one_is_the_fit_as_before():
    pts, cam = _pts()
    a = F.fit_faces(pts, cam, F.FitParams(), np.random.default_rng(0))
    b = F.fit_faces(pts, cam, replace(F.FitParams(), ransac_count_stride=1), np.random.default_rng(0))
    assert a and pickle.dumps(a) == pickle.dumps(b)


def test_a_thinned_count_finds_the_same_face():
    for seed, x in ((0, 1.75), (1, 0.80)):
        pts, cam = _pts(seed, x)
        a = F.fit_faces(pts, cam, F.FitParams(), np.random.default_rng(0))
        b = F.fit_faces(pts, cam, replace(F.FitParams(), ransac_count_stride=4), np.random.default_rng(0))
        assert len(a) == len(b) >= 1
        for fa, fb in zip(a, b):
            assert np.hypot(*(fa.centre_xy - fb.centre_xy)) < 0.01
            assert abs(float(fa.normal_xy @ fb.normal_xy)) > math.cos(math.radians(1.0))


def test_the_face_takes_every_point_in_its_band():
    # the members come from all points, not the thinned set
    pts, cam = _pts()
    b = F.fit_faces(pts, cam, replace(F.FitParams(), ransac_count_stride=8), np.random.default_rng(0))
    a = F.fit_faces(pts, cam, F.FitParams(), np.random.default_rng(0))
    assert abs(len(b[0].index) - len(a[0].index)) <= 0.02 * len(a[0].index)
