"""Plan docs/plans/2026-12-09-gpu-ransac-count.md: the GPU's RANSAC counts are the CPU's by construction. No GPU here:
the kernel's decision is checked through its numpy twin (``ransac_gpu.band_test``) on residuals rounded the other ways
a two-term dot product can be (separate products and sum, FMA either way; exact via ``Fraction``), at points placed on
the threshold; ``fit_faces`` with a counter built that way gives the faces of the CPU loop; and a process without CuPy
takes the CPU loop, the same read."""
import dataclasses
import sys
from fractions import Fraction

import numpy as np
import pytest

from forklift_core.perception import bundled_recognition as br
from forklift_core.perception import geometric_proposals as G
from forklift_core.perception import instance_fit as F
from forklift_core.perception import ransac_gpu as rg
from test_bundled_layered_front import _scene, _spec


def _fma(a, b, c):
    return float(Fraction(a) * Fraction(b) + Fraction(c))  # correctly rounded, as an FMA


def _ways(dx, dy, nx, ny):
    """The residual as three two-term evaluations: products then sum, fma(dy, ny, dx*nx), fma(dx, nx, dy*ny)."""
    px, py = dx * nx, dy * ny
    return np.array([px + py, _fma(dy, ny, px), _fma(dx, nx, py)]), abs(px) + abs(py)


def _edge_points(rng, c, n, tol, count, spread_m=3.0):
    """Points whose exact residual is within a few ulps of +-tol, far from the line's centre (large, cancelling terms)."""
    t = np.array([-n[1], n[0]])
    along = rng.uniform(-spread_m, spread_m, count)
    side = rng.choice([-1.0, 1.0], count)
    nudge = rng.integers(-6, 7, count) * np.spacing(tol)
    return c + (side * (tol + nudge))[:, None] * n + along[:, None] * t


def _line(rng):
    c = rng.uniform(-2, 2, 2) + np.array([1.5, 0.0])
    a = rng.uniform(0, 2 * np.pi)
    return c, np.array([-np.sin(a), np.cos(a)])


def test_outside_the_band_every_evaluation_decides_alike_and_the_edge_does_differ():
    rng = np.random.default_rng(3)
    tol = 0.0123
    differ = differ_outside = 0
    for _ in range(40):
        c, n = _line(rng)
        pts = _edge_points(rng, c, n, tol, 400)
        d = pts - c
        r_np = d @ n
        for (dx, dy), rn in zip(d, r_np):
            ways, s = _ways(dx, dy, n[0], n[1])
            decided = {bool(abs(x) < tol) for x in np.append(ways, rn)}
            for x in ways:  # the GPU may round any of these ways
                _, band = rg.band_test(x, s, tol)
                if len(decided) > 1:
                    differ += 1
                    differ_outside += int(not band)
    assert differ > 50  # the threshold is really met: evaluations do split there
    assert differ_outside == 0


def _alt_counter(way, band_k=rg.BAND_K):
    """A stand-in GPU: residuals rounded ``way`` (0 sum, 1/2 fma), the kernel's band, then ``settle``."""
    def count(counted, cen, nor, valid, tol):
        inside = np.zeros(len(valid), dtype=np.int64)
        band = np.zeros(len(valid), dtype=np.int64)
        for k in np.flatnonzero(valid):
            d = counted - cen[k]
            px, py = d[:, 0] * nor[k][0], d[:, 1] * nor[k][1]
            if way == 0:
                r = px + py
            else:
                r = np.array([_fma(dx, nor[k][0], q) if way == 2 else _fma(dy, nor[k][1], p)
                              for (dx, dy), p, q in zip(d, px, py)])
            s = np.abs(px) + np.abs(py)
            with np.errstate(invalid="ignore"):
                inside[k] = int((np.abs(r) < tol).sum())
                band[k] = int((~(np.abs(np.abs(r) - tol) > band_k * rg.U * s)).sum())
        return rg.settle(counted, cen, nor, valid, tol, inside, band)
    return count


@pytest.mark.parametrize("way", [0, 1, 2])
def test_settled_counts_are_the_cpu_counts_on_edge_points(way):
    rng = np.random.default_rng(10 + way)
    tol = 0.0123
    c, n = _line(rng)
    counted = np.concatenate([_edge_points(rng, c, n, tol, 300), rng.uniform(-1, 3, (200, 2))])
    m = 30  # the edge's own line, and lines through it at small angles
    cen = np.repeat(c[None], m, axis=0)
    ang = np.concatenate([[0.0], rng.normal(0, 1e-3, m - 1)])
    nor = np.stack([n[0] * np.cos(ang) - n[1] * np.sin(ang), n[0] * np.sin(ang) + n[1] * np.cos(ang)], axis=1)
    valid = np.ones(m, dtype=bool)
    valid[[3, 7]] = False
    want = rg.cpu_counts(counted, cen, nor, valid, tol)
    assert (_alt_counter(way)(counted, cen, nor, valid, tol) == want).all()
    assert (want[[3, 7]] == -1).all()


def test_without_the_band_the_stand_in_gpu_count_can_be_wrong():
    """What the band stops: the same stand-in with no band (nothing counted again) misses the CPU count."""
    rng = np.random.default_rng(21)
    tol = 0.0123
    wrong = 0
    for _ in range(20):
        c, n = _line(rng)
        counted = _edge_points(rng, c, n, tol, 400)
        cen, nor, valid = c[None], n[None], np.ones(1, dtype=bool)
        want = rg.cpu_counts(counted, cen, nor, valid, tol)
        wrong += int(any((_alt_counter(w, band_k=-1.0)(counted, cen, nor, valid, tol) != want).any()
                         for w in (1, 2)))
    assert wrong > 0


def test_non_finite_residuals_are_in_the_band():
    inside, band = rg.band_test([np.nan, np.inf, -np.inf, 0.0], [1.0, np.inf, np.inf, 0.0], 0.01)
    assert inside.tolist() == [False, False, False, True]
    assert band.tolist() == [True, True, True, False]


def _box_points(rng, n=3000):
    """Two faces of a box at an angle, a lane wall behind, noise: fit_faces's own kind of component."""
    a = np.deg2rad(20)
    u, v = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
    o = np.array([1.2, 0.1])
    f1 = o + rng.uniform(-0.4, 0.4, (n, 1)) * v + rng.normal(0, 0.003, (n, 1)) * u
    f2 = o + 0.4 * v + rng.uniform(0, 0.6, (n // 2, 1)) * u + rng.normal(0, 0.003, (n // 2, 1)) * v
    lane = o + 0.15 * u + rng.uniform(-0.1, 0.1, (n // 4, 1)) * v
    xy = np.concatenate([f1, f2, lane])
    z = rng.uniform(0.0, 0.14, (len(xy), 1))
    return np.hstack([xy, z])


def _same_faces(a, b):
    assert len(a) == len(b)
    for x, y in zip(a, b):
        for f in ("centre_xy", "normal_xy", "scale_m", "index"):
            assert np.array_equal(np.asarray(getattr(x, f)), np.asarray(getattr(y, f))), f


@pytest.mark.parametrize("stride", [1, 3])
def test_fit_faces_with_a_counter_is_the_cpu_loop(stride):
    rng = np.random.default_rng(5)
    pts = _box_points(rng)
    cam = np.array([0.0, 0.0, 0.3])
    params = dataclasses.replace(F.FitParams(), ransac_count_stride=stride)
    cpu = F.fit_faces(pts, cam, params, np.random.default_rng(0))
    assert cpu  # the scene has faces to find
    _same_faces(cpu, F.fit_faces(pts, cam, params, np.random.default_rng(0), counter=_alt_counter(0)))
    _same_faces(cpu, F.fit_faces(pts, cam, params, np.random.default_rng(0), counter=rg.cpu_counts))


def test_draws_follow_the_loop_and_ties_go_to_the_first():
    sub = np.random.default_rng(1).uniform(0, 1, (50, 2))
    sub[:30] = sub[0] + np.random.default_rng(4).uniform(0, 0.01, (30, 2))  # short pairs: drawn, not counted
    cen, nor, valid = F._draws(sub, 300, np.random.default_rng(2))  # noqa: SLF001
    assert 0 < valid.sum() < 300
    flat = lambda counted, c, n, v, tol: np.where(v, 7, -1)  # noqa: E731 -- every drawn line ties
    best = F._counted_best(sub, sub, 300, np.random.default_rng(2), 0.01, flat)  # noqa: SLF001
    k = int(np.flatnonzero(valid)[0])
    assert best[0] == 7 and np.array_equal(best[2], cen[k]) and np.array_equal(best[3], nor[k])


@pytest.fixture
def no_cupy(monkeypatch):
    monkeypatch.setitem(sys.modules, "cupy", None)  # import cupy -> ImportError
    monkeypatch.setattr(rg, "_state", {"status": "unused", "kernel": None, "cp": None})
    return rg


def test_without_cupy_the_option_reads_as_off(no_cupy):
    spec = _spec()
    scene = _scene(spec, face_x=1.5, y=0.0, yaw_deg=10.0, face="a", seed=1)
    off = br.BundledParams()
    on = dataclasses.replace(off, ransac_count_gpu=True)
    a = G.propose(scene, bundled=spec, bundled_params=off)
    b = G.propose(scene, bundled=spec, bundled_params=on)
    assert no_cupy.status().startswith("unavailable:ModuleNotFoundError")
    assert no_cupy.counter() is None
    assert len(a.proposals) == len(b.proposals) > 0
    for x, y in zip(a.proposals, b.proposals):
        assert repr(x) == repr(y)


def test_the_option_is_off_by_default_and_not_in_the_site_file():
    assert br.BundledParams().ransac_count_gpu is False
    from tools import bundled_scenes as S

    assert br.load_recognition_config(S.CONFIG)["params"].ransac_count_gpu is False


def test_propose_with_a_stand_in_gpu_reads_as_off(monkeypatch):
    calls = []
    alt = _alt_counter(0)

    def counting(*a):
        calls.append(1)
        return alt(*a)

    monkeypatch.setattr(rg, "counter", lambda: counting)
    spec = _spec()
    scene = _scene(spec, face_x=1.5, y=0.0, yaw_deg=10.0, face="a", seed=1)
    off = br.BundledParams()
    a = G.propose(scene, bundled=spec, bundled_params=off)
    assert not calls
    b = G.propose(scene, bundled=spec, bundled_params=dataclasses.replace(off, ransac_count_gpu=True))
    assert calls
    assert len(a.proposals) == len(b.proposals) > 0
    for x, y in zip(a.proposals, b.proposals):
        assert repr(x) == repr(y)


def test_subnormal_residuals_are_in_the_band():
    """Codex plan round 1 P2-1: dx = dy = ETA, n = (0.5, sqrt(3)/2), tol = 2 ETA -- the products and sum give ETA,
    fma(dx, nx, dy*ny) gives 2 ETA: the evaluations split, so the point must be counted again."""
    eta, n = rg.ETA, (0.5, 3 ** 0.5 / 2)
    ways, s = _ways(eta, eta, *n)
    tol = 2 * eta
    assert len({bool(abs(x) < tol) for x in ways}) == 2  # the counterexample holds
    for x in ways:
        assert rg.band_test(x, s, tol)[1]


def test_raising_float_errors_keep_the_cpu_loop(monkeypatch):
    monkeypatch.setattr(rg, "_state", {"status": "ready", "kernel": None, "cp": None})
    assert rg.counter() is not None
    with np.errstate(under="raise"):
        assert rg.counter() is None
