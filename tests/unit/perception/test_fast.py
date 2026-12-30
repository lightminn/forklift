"""perception/fast.py: the compiled steps of a pallet's read give what numpy's do."""
import math

import numpy as np
import pytest
from test_bundled_layered_front import _scene, _spec

from forklift_core.perception import blade_way, fast, floor_refit
from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import bundled_recognition as br
from forklift_core.perception import geometric_proposals as gp
from forklift_core.perception import instance_fit as fit
from forklift_core.perception import whole_pallet as wp

pytest.importorskip("numba")


@pytest.fixture
def both():
    """``both(fn)``: what it gives by numpy and by the compiled steps."""
    def run(fn):
        fast.off()
        a = fn()
        assert fast.kernels() is None and fast.warm_up() and fast.kernels() is not None
        return a, fn()
    yield run
    fast.off()


def _told(r):
    return repr((r.entries, r.oversize, r.counts, r.floor)), None if r.low is None else r.low.tobytes(), None if r.ahead is None else r.ahead.tobytes()


@pytest.mark.parametrize("x, y, deg", [(0.7, 0.0, 0.0), (0.75, 0.05, 12.0), (1.0, -0.08, -9.0)])
def test_a_standing_looks_read_is_the_same_bit_for_bit(both, x, y, deg):
    spec = _spec()
    scenes = tuple(_scene(spec, face_x=x, y=y, yaw_deg=deg, seed=s) for s in range(3))
    params = br.BundledParams(whole_frames=3, floor_refit=True, blade_way=True, evidence_ray_subset=True,
                              look_at=(x + 0.05, y - 0.04, math.radians(deg + 5.0), 0.3, 20.0))
    a, b = both(lambda: [_told(r) for r in bd.read_frame(scenes, spec, stage="C", params=params, b_openings_through=True)])
    assert a == b and "confirmed_shape" in a[0][0]


@pytest.mark.parametrize("stage, x", [("B", 1.75), ("C", 0.8)])
def test_a_single_frames_read_is_the_same_bit_for_bit(both, stage, x):
    spec, params = _spec(), br.BundledParams(floor_refit=True, blade_way=True)
    scene = _scene(spec, face_x=x, y=0.03, yaw_deg=4.0, seed=1)
    a, b = both(lambda: _told(bd.read_frame(scene, spec, stage=stage, params=params)))
    assert a == b and "Entry(" in a[0]


def test_the_components_of_a_broken_picture_are_the_same(both):
    rng = np.random.default_rng(3)
    depth = np.round(1.0 + rng.normal(0.0, 0.03, (60, 80)), 3)  # links that hold and links that do not, everywhere
    depth[rng.random(depth.shape) < 0.2] = np.nan
    a, b = both(lambda: gp._components(np.isfinite(depth), depth, gp.GeometricParams()))  # noqa: SLF001
    assert np.array_equal(a, b) and 20 < len(np.unique(a)) < 4000
    a, b = both(lambda: gp._components(np.zeros((4, 5), bool), np.ones((4, 5)), gp.GeometricParams()))  # noqa: SLF001
    assert np.array_equal(a, b) and (a == -1).all()


def test_the_points_on_a_line_are_counted_as_numpy_counts_them_at_the_very_edge_too(both):
    from forklift_core.perception import ransac_gpu as rg

    rng, tol = np.random.default_rng(2), 0.03
    pts = np.column_stack((np.repeat([1.0, 1.0 + tol, 1.0 - tol, 1.2], 300), rng.uniform(-0.4, 0.4, 1200)))
    cen = pts[rng.integers(0, len(pts), 200)]
    turn = np.where(np.arange(200) % 2, 0.0, rng.uniform(-1.0, 1.0, 200))  # every other line along the rows: a row right at its edge
    nor, valid = np.column_stack((np.cos(turn), np.sin(turn))), np.arange(200) % 9 > 0
    assert fast.warm_up()
    got = fast.counter()(pts, cen, nor, valid, tol)
    assert np.array_equal(got, rg.cpu_counts(pts, cen, nor, valid, tol)) and (got[~valid] == -1).all() and got.max() > 300
    y = np.linspace(-0.4, 0.4, 900)
    wall = np.column_stack((1.0 + rng.normal(0.0, 0.001, 900), y, np.tile(np.linspace(0.03, 0.4, 30), 30)))
    a, b = both(lambda: [(f.centre_xy.tobytes(), f.normal_xy.tobytes(), f.scale_m, f.index.tobytes()) for f in
                         fit.fit_faces(wall, np.array([0.0, 0.0, 0.3]), fit.FitParams(), np.random.default_rng(0), counter=fast.counter())])
    assert a == b and a


@pytest.mark.parametrize("what", ["wall", "rows at the edge", "at one place", "far apart", "far off", "a hole"])
def test_many_points_are_counted_by_cells_as_numpy_counts_them(what, monkeypatch):
    from forklift_core.perception import ransac_gpu as rg

    rng, tol, n = np.random.default_rng(5), 0.03, 20_000
    y = rng.uniform(-0.8, 0.8, n)
    pts = {"wall": np.column_stack((1.0 + rng.normal(0.0, 0.01, n) + (rng.random(n) < 0.2) * rng.uniform(0.0, 1.5, n), y)),
           "rows at the edge": np.column_stack((rng.choice([1.0, 1.0 + tol, 1.0 - tol, 1.0 + 0.005], n), np.round(y / 0.005) * 0.005)),
           "at one place": np.full((n, 2), 1.0), "far off": np.column_stack((2.0**24 + rng.choice([0.0, 1 / 64, 1 / 32], n), rng.choice([0.0, 3 / 56], n))),
           "far apart": np.column_stack((rng.uniform(-1e4, 1e4, n), y)),
           "a hole": np.column_stack((np.where(rng.random(n) < 0.01, np.nan, 1.0), y))}[what]
    cen = pts[rng.integers(0, n, 100)]
    turn = np.where(np.arange(100) % 2, 0.0, rng.uniform(-3.2, 3.2, 100))
    nor, valid = np.column_stack((np.cos(turn), np.sin(turn))), np.arange(100) % 9 > 0
    assert fast.warm_up()
    try:
        by, k = [], fast.kernels()
        monkeypatch.setattr(k, "counts_by_cells", lambda *a, f=k.counts_by_cells: by.append(1) or f(*a))
        got = fast.counter()(pts, cen, nor, valid, tol)
    finally:
        fast.off()
    assert np.array_equal(got, rg.cpu_counts(pts, cen, nor, valid, tol)) and bool(by) == (what not in ("far apart", "far off", "a hole"))


def test_rays_beside_a_box_along_it_and_from_inside_it(both):
    rng = np.random.default_rng(1)
    d = rng.normal(size=(4000, 3))
    d[::7, 0], d[::11, 1], d[::13, 2] = 0.0, 0.0, 0.0
    for origin in ((-1.0, 0.0, 0.2), (0.0, 0.0, 0.0), (-1.0, 0.5, 0.0)):
        a, b = both(lambda o=origin: br._slab(o, d, np.zeros(3), (0.6, 1.0, 0.4), 0.0))  # noqa: SLF001
        assert np.array_equal(a[0], b[0]) and np.array_equal(a[1] & np.isfinite(a[0]), b[1] & np.isfinite(b[0]))
        assert np.isfinite(a[0]).any() or origin == (0.0, 0.0, 0.0)


def test_the_floor_and_the_blades_height_of_a_picture_with_holes(both):
    scene = _scene(_spec(), face_x=0.8, y=0.0, yaw_deg=0.0, seed=2)
    scene.depth_m[::5, ::3] = np.nan
    a, b = both(lambda: (repr(floor_refit.refit(scene)[1]), blade_way.low_points(scene).tobytes()))
    assert a == b and "found=True" in a[0]
    scene.depth_m[:] = np.nan
    a, b = both(lambda: (floor_refit.refit(scene)[1].found, len(blade_way.low_points(scene))))
    assert a == b == (False, 0)


def test_a_point_right_at_the_zones_edge_is_on_numpys_side_of_it(both):
    """Codex: its height is 0.2 by one product and 0.19999999999999998 by the other, and the floor had 799 points or 800."""
    base = _scene(_spec(), face_x=0.8, y=0.0, yaw_deg=0.0, seed=2)
    rot, t = np.asarray(base.base_from_optical.rotation, float), np.asarray(base.base_from_optical.translation_m, float)
    k, (rows, cols) = base.intrinsics, base.depth_m.shape
    depth, edges = np.full((rows, cols), np.nan), 0
    v, u = np.mgrid[0:rows, 0:cols]
    ray = np.stack(((u - k.cx) / k.fx, (v - k.cy) / k.fy, np.ones((rows, cols))), -1) @ rot[2]
    down = ray < -0.05
    depth[down] = (0.08 - t[2]) / ray[down]  # every pixel's return at the zone's own height, as near as numbers go
    p = np.column_stack([a[down] for a in ((u - k.cx) / k.fx * depth, (v - k.cy) / k.fy * depth, depth)])

    def kept():
        got = fast.zone(depth, k, rot, t, 0.0, 9.0, 9.0, -0.05, 0.08)
        return got

    assert fast.warm_up()
    edges = int((np.abs(p @ rot[2] + t[2] - 0.08) < 1e-12).sum())
    assert edges > 1000 and kept() is None  # left to numpy
    depth[down] *= 1.001
    assert kept() is not None
    a, b = both(lambda: blade_way.low_points(base).tobytes())
    assert a == b


def test_the_steps_a_read_needs_are_compiled_once(both):
    """A scene's arrays are read-only, which numba takes for another type: the first look compiled ``zone`` again."""
    from forklift_core.perception import fast_numba

    assert fast.warm_up()
    before = len(fast_numba.zone.signatures)
    scene = _scene(_spec(), face_x=0.8, y=0.0, yaw_deg=0.0, seed=2)
    floor_refit.refit(scene)
    blade_way.low_points(scene)
    assert len(fast_numba.zone.signatures) == before


def test_three_frames_become_one_as_any_number_do():
    rng = np.random.default_rng(5)
    z = rng.random((3, 20, 30)).astype(np.float32)
    z[rng.random(z.shape) < 0.4] = np.nan
    want = np.full(z.shape[1:], np.nan)
    enough = np.isfinite(z).sum(axis=0) >= 2
    want[enough] = np.nanmedian(z[:, enough], axis=0)
    assert np.allclose(wp.fused(list(z)), want, equal_nan=True)


def test_one_pictures_rays_are_reckoned_once_and_not_written_to():
    a = _scene(_spec(), face_x=0.8, y=0.0, yaw_deg=0.0, seed=2)
    rays = fit.pixel_rays(a)
    assert fit.pixel_rays(a) is rays and not rays.flags.writeable
    import dataclasses

    c, s = math.cos(0.1), math.sin(0.1)
    turned = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ np.asarray(a.base_from_optical.rotation)
    b = dataclasses.replace(a, base_from_optical=dataclasses.replace(a.base_from_optical, rotation=turned))
    assert not np.array_equal(fit.pixel_rays(b), rays)
    assert np.array_equal(fit.pixel_rays(a), rays)
