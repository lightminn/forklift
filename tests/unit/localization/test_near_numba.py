"""The compiled nearest search of the standing look against the plain one (truck day 2026-12-22)."""

import numpy as np
import pytest

pytest.importorskip("numba")

from forklift_core.localization import near_numba, scan_match  # noqa: E402


def room(n=600, seed=0):
    rng = np.random.default_rng(seed)
    t = rng.uniform(0, 6, n)
    walls = [np.column_stack((t, 0 * t)), np.column_stack((0 * t, t)), np.column_stack((t, 4 + 0.3 * t))]
    return np.vstack(walls) + rng.normal(0, 0.004, (3 * n, 2)) - (2.0, 3.0)


def test_within_reach_the_nearest_is_the_plain_searchs_and_beyond_it_reads_inf():
    ref = room()
    q = np.vstack((np.random.default_rng(1).uniform(-9, 9, (4000, 2)), [[np.nan, 0.0], [1e9, 0.0]]))
    d, j = near_numba.nearest(ref, 0.3)(q)
    j0, d0 = scan_match._nearest(ref, q[:-2])
    near = d0 <= 0.3
    assert near.sum() > 100 and np.allclose(d[:-2][near], d0[near], rtol=0, atol=1e-12)
    assert np.allclose(ref[j[:-2][near]], ref[j0[near]])
    assert np.isinf(d[:-2][~near]).all() and np.isinf(d[-2:]).all()


def test_the_normals_are_the_plain_ones():
    ref = room()
    a, b = near_numba.normals(ref), scan_match._normals(ref)
    assert (np.abs((a * b).sum(1)) > 1 - 1e-9).all()


def test_a_match_is_the_same_either_way():
    ref = room()
    live = scan_match.transform_points(ref[::3], (0.05, -0.04, 0.03))
    slow = scan_match.match_scans(ref, live)
    fast = scan_match.match_scans(ref, live, normals=near_numba.normals(ref), nearest=near_numba.nearest(ref, 0.3))
    assert slow.accepted and (fast.reason, fast.iterations) == (slow.reason, slow.iterations)
    assert np.allclose(fast.pose, slow.pose, atol=1e-9)


def test_with_far_a_point_out_of_reach_has_its_nearest_too():
    ref = room()
    q = np.vstack((np.random.default_rng(2).uniform(-9, 9, (1000, 2)), [[np.nan, 0.0], [1e9, 0.0]]))
    d, j = near_numba.nearest(ref, 0.3, far=True)(q)
    j0, d0 = scan_match._nearest(ref, q[:-2])
    assert (d0 > 0.3).sum() > 100
    assert np.allclose(d[:-2], d0, rtol=0, atol=1e-12) and np.allclose(ref[j[:-2]], ref[j0])
    assert np.isinf(d[-2]) and d[-1] > 9e8


def test_of_points_equally_near_the_first_is_taken_as_the_brute_force_does():
    """Codex review of test/jetson-runtime-env: on exact ties another point of the two changed an insert check's
    verdict. scipy's tree promises neither; the compiled search is the brute force's, point for point."""
    rng = np.random.default_rng(3)
    ref = rng.permutation(np.stack(np.meshgrid(np.arange(-2, 2, 0.125), np.arange(-2, 2, 0.125)), -1).reshape(-1, 2))
    q = np.vstack((rng.permutation(ref)[:300] + (0.0625, 0.0), ref[:300] + 0.0625, [[5.0, 0.0], [0.0, -6.0625]]))
    d, j = near_numba.nearest(ref, 0.3, far=True)(q)
    j0, d0 = scan_match._nearest(ref, q)
    assert np.array_equal(j, j0) and np.array_equal(d, d0)


def test_the_neighbours_are_the_trees():
    spatial = pytest.importorskip("scipy.spatial")
    ref = room()
    d, j = near_numba.neighbours(ref, 7)
    d0, j0 = spatial.cKDTree(ref).query(ref, k=7)
    assert np.array_equal(j, j0) and np.allclose(d, d0, rtol=0, atol=1e-12)
