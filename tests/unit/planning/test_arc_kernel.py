"""The compiled check of a motion's swept footprint answers as the Python one, and a search with it returns the same path."""

import math

import numpy as np
import pytest

from forklift_core import kernels
from forklift_core.planning import Bounds, Footprint, PlannerConfig, Pose2D, Rectangle
from forklift_core.planning import hybrid_astar as ha
from forklift_core.planning.grid_collision import CompositeChecker, make_checker, rasterize

pytest.importorskip("numba")
UNLOADED = Footprint(1.29, 0.17, 0.36)
BOUNDS = Bounds(-4, 4, -4, 4)


@pytest.fixture
def compiled():
    from forklift_core.planning import arc_numba

    before = kernels.set_mode("numba")
    arc_numba.warm()
    yield
    kernels.set_mode(before)


def world(seed, cells=6, boxes=2):
    rng = np.random.default_rng(seed)

    def some(n):
        return [Rectangle(*rng.uniform(-3, 3, 2), *rng.uniform(0.05, 0.6, 2), rng.uniform(-math.pi, math.pi)) for _ in range(n)]
    return rasterize(some(cells), BOUNDS, 0.05), some(boxes), rng


@pytest.mark.parametrize("seed", range(6))
def test_every_arc_is_judged_as_the_python_check_judges_it(compiled, seed):
    grid, boxes, rng = world(seed, cells=3 + seed)
    slow, fast = CompositeChecker(boxes, grid, UNLOADED, BOUNDS), make_checker(boxes, UNLOADED, BOUNDS, grid)
    assert not hasattr(slow, "arc_free") and hasattr(fast, "arc_free")
    config, seen = PlannerConfig(curvature_limit_inv_m=0.3), set()
    for _ in range(1500):
        pose = (*rng.uniform(-3.8, 3.8, 2), rng.uniform(-math.pi, math.pi))
        curvature = float(rng.choice([0.0, -0.3, 0.3, rng.uniform(-0.3, 0.3)]))
        asked = (pose, float(rng.uniform(0.02, 0.8)), int(rng.choice([1, -1])), curvature)
        a, b = ha._sample_arc(*asked, slow, config), ha._sample_arc(*asked, fast, config)  # noqa: SLF001
        assert a == b, asked
        seen.add(a is None)
    assert seen == {True, False}


def test_a_search_finds_the_same_path_with_as_many_nodes(compiled):
    grid = rasterize([Rectangle(0.2, 2.0, 0.4, 2.0, 0.0), Rectangle(0.2, -2.6, 0.4, 1.6, 0.2)], BOUNDS, 0.05)
    asked = (Pose2D(-2.8, 1.0, 0.0), Pose2D(2.2, 0.6, 0.3), [], UNLOADED, BOUNDS, PlannerConfig(curvature_limit_inv_m=0.6))
    fast = ha.plan_hybrid_astar(*asked, occupancy=grid)
    kernels.set_mode("reference")
    slow = ha.plan_hybrid_astar(*asked, occupancy=grid)
    assert slow.success and slow.expanded_nodes == fast.expanded_nodes and slow.expanded_nodes > 1
    assert np.array_equal(slow.poses, fast.poses) and np.array_equal(slow.directions, fast.directions)


def test_a_process_that_did_not_compile_it_searches_as_before(compiled, monkeypatch):
    """Its first search would wait for the compiler: seconds here, tens on the truck."""
    from forklift_core.planning import arc_numba

    monkeypatch.setattr(arc_numba, "ready", False)
    grid, boxes, _ = world(0)
    assert type(make_checker(boxes, UNLOADED, BOUNDS, grid)) is CompositeChecker


def test_the_kernel_is_one_that_is_compiled_before_a_run():
    assert "planning/arc_numba.py" in kernels.NUMBA_MODULES
