"""Line faces of a laser scan (forklift_core.localization.scan_faces): one wall stays one face under the
bench-measured A2 noise (sigma = 3 mm + 0.5 % of the range), two walls are two."""
import math

import numpy as np

from forklift_core.localization.scan_faces import surfaces


def _wall_scan(x_wall, beams=1440, seed=4):
    rng = np.random.default_rng(seed)
    a = np.linspace(-1.2, 1.2, beams // 4)
    r = x_wall / np.cos(a)
    sg = 0.003 + 0.005 * r
    r = r + np.clip(rng.normal(0.0, sg), -np.maximum(0.02, 3 * sg), np.maximum(0.02, 3 * sg))
    return np.column_stack((r * np.cos(a), r * np.sin(a)))


def test_a_noisy_wall_stays_one_face():
    labels = surfaces(_wall_scan(2.0))
    assert np.mean(labels >= 0) > 0.9 and len(set(labels[labels >= 0])) == 1


def test_two_walls_at_a_corner_are_two_faces():
    a = np.linspace(-math.pi / 4 + 0.05, math.pi / 4 - 0.05, 300)
    front = np.column_stack((2.0 * np.ones_like(a), 2.0 * np.tan(a)))
    side = np.column_stack((np.linspace(1.9, 0.5, 100), 2.0 * np.ones(100)))
    labels = surfaces(np.vstack((front, side[::-1][::-1])))
    assert len(set(labels[labels >= 0])) == 2
