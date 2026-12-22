"""One collision check costs no pass over the whole grid and the composite one does the shared part once (a plan makes
millions of them, 2026-12-22), with the answers and the errors of the two checks on their own."""

import dataclasses
import math
import random

import numpy as np
import pytest

from forklift_core.planning.geometry import Bounds, Footprint, FootprintCollisionChecker, Rectangle
from forklift_core.planning.grid_collision import CompositeChecker, GridFootprintChecker, OccupancyGrid

FOOT, ZONE = Footprint(1.29, 0.17, 0.36), Bounds(-2.0, 6.0, -3.0, 3.0)


def grid(filled, seed=0):
    cells = np.zeros((140, 100), bool)
    rng = random.Random(seed)
    for _ in range(filled):
        i, j = rng.randrange(138), rng.randrange(98)
        cells[i:i + 2, j:j + 2] = True
    return OccupancyGrid(-1.5, -2.5, 0.05, cells)


@pytest.mark.parametrize("filled", [0, 1, 25])
def test_the_composite_check_answers_as_the_two_alone(filled):
    rng, g = random.Random(filled), grid(filled, filled)
    boxes = [Rectangle(3.0, 1.0, 0.6, 0.4, 0.4)]
    both = CompositeChecker(boxes, g, FOOT, ZONE)
    alone = FootprintCollisionChecker(boxes, FOOT, ZONE), GridFootprintChecker(g, FOOT, ZONE)
    seen = set()
    for _ in range(4000):
        pose = (rng.uniform(-3, 7), rng.uniform(-3.5, 3.5), rng.uniform(-math.pi, math.pi))
        m = rng.choice((0.0, 0.1, 0.16))
        want = alone[0].free(pose, m) and alone[1].free(pose, m)
        assert both.free(pose, m) is want
        seen.add(want)
    assert seen == {True, False}
    assert (both.grid.exact_checks, both.grid.skipped_checks) == (alone[1].exact_checks, alone[1].skipped_checks)


@pytest.mark.parametrize("pose,margin", [((math.nan, 0, 0), 0.0), ((0, math.inf, 0), 0.0), ((0, 0, math.nan), 0.0),
                                         ((0, 0, 0), math.nan), ((0, 0, 0), -0.1)])
def test_a_pose_or_margin_that_is_no_number_is_refused_by_each(pose, margin):
    for checker in (CompositeChecker([], grid(1), FOOT, ZONE), GridFootprintChecker(grid(1), FOOT, ZONE),
                    FootprintCollisionChecker([], FOOT, ZONE)):
        with pytest.raises(ValueError, match="finite"):
            checker.free(pose, margin)


def test_a_check_does_not_read_the_whole_grid(monkeypatch):
    g = grid(0)
    whole = []

    class Watched(np.ndarray):
        def any(self, *a, **k):
            whole.append(self.shape)
            return super().any(*a, **k)
    object.__setattr__(g, "occupied", g.occupied.view(Watched))
    assert g.centre_distance_lower_m(0.0, 0.0) == math.inf and GridFootprintChecker(g, FOOT, ZONE).free((0, 0, 0), 0.1)
    assert whole == []


def test_the_views_of_a_grid_keep_whether_it_is_empty():
    g, near = grid(3), np.zeros((140, 100), bool)
    assert g.with_near(near).centre_distance_lower_m(0.0, 0.0) == g.centre_distance_lower_m(0.0, 0.0) < math.inf
    assert g.with_near(near).near_grid().centre_distance_lower_m(0.0, 0.0) == math.inf
    assert dataclasses.replace(grid(0), occupied=g.occupied).centre_distance_lower_m(0.0, 0.0) < math.inf
