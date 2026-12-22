"""The numba walk's checks found over arrays (drive-to-spot (a), 2026-12-22): the bits of the checks found one by one."""

import math

import numpy as np

from forklift_core.control.drive_permission import DrivePermission, PermissionConfig, arc_poses, resample_path
from forklift_core.planning.geometry import Footprint

SHAPES = [Footprint(1.29, 0.17, 0.36), [(Footprint(0.94, 0.17, 0.36), 0.0, 0.0), (Footprint(0.2, 0.1, 0.05), 0.13, 1.0)]]


def bits(v):
    return np.asarray(v, dtype=float).tobytes()


def test_the_checks_and_margins_over_arrays_are_the_ones_found_one_by_one():
    rng = np.random.default_rng(3)
    for k in range(300):
        cfg = PermissionConfig(stopping=None, envelope_offset_m=0.03, evidence_max_age_s=0.35,
                               envelope_ramp_m=0.0 if k % 5 == 0 else 0.3)
        p = DrivePermission(cfg)
        pose = (*rng.normal(0, 5, 2), rng.uniform(-math.pi, math.pi))
        if k % 3:
            samples, arc = arc_poses(pose, float(rng.uniform(-0.6, 0.6)), 1 if k % 2 else -1,
                                     float(rng.uniform(0.0, 2.0)), cfg.step_m)
        else:  # a planned path: cusps, a heading wrapped at pi
            n = int(rng.integers(1, 30))
            samples = np.column_stack((np.cumsum(rng.normal(0, 0.04, n)), np.cumsum(rng.normal(0, 0.04, n)),
                                       np.mod(pose[2] + np.cumsum(rng.normal(0, 0.3, n)) + math.pi, 2 * math.pi)
                                       - math.pi))
            arc = np.cumsum(np.abs(rng.normal(0, 0.05, n)))
        shape = SHAPES[k % 2]
        one, (poses, svals, pads) = p._checks(samples, arc, shape), p._checks_flat(samples, arc, shape)
        assert bits([c[0] for c in one]) == bits(poses) and bits([c[1] for c in one]) == bits(svals)
        assert bits([c[2] for c in one]) == bits(pads), k
        for extra, ramp in ((0.0, None), (0.07, None), (0.07, 0.4), (0.07, math.nan), (0.07, np.float32(0.2))):
            assert bits([p._margin(s, pad, extra, ramp) for _, s, pad in one]) == bits(
                p._margins_flat(svals, pads, extra, ramp)), (k, extra, ramp)


def test_a_path_is_resampled_as_with_its_heading_unwrapped():
    rng = np.random.default_rng(4)
    for k in range(300):
        n = int(rng.integers(1, 40))
        turn = np.cumsum(rng.normal(0, 0.2 if k % 2 else 2.0, n)) + rng.uniform(-4, 4)
        path = np.column_stack((np.cumsum(rng.normal(0, 0.1, n)), np.cumsum(rng.normal(0, 0.1, n)),
                                np.mod(turn + math.pi, 2 * math.pi) - math.pi))
        got, targets, _ = resample_path(path, 0.05, 3.0)
        s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(path[:, :2], axis=0).T)))) if n > 1 else np.zeros(1)
        assert bits(got[:, 2]) == bits(np.interp(targets, s, np.unwrap(path[:, 2]))), k
