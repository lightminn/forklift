"""``other_pallets.meets_steps``: the check of a next leg on the control thread (Codex 2026-12-23 r2 P2-1)."""

import time

import numpy as np
import pytest

from forklift_core.planning.other_pallets import OtherPallet, judged, meets_steps

EMPTY = ((0.3, 0.5, 0.3, 0.0), (0.7, 0.0, 0.05, 0.12), (0.7, 0.0, 0.05, -0.12))
LOADED = (*EMPTY, (1.56, 0.0, 0.4, 0.0))


def arc(n=64, step=0.024, kappa=0.36):
    s = step * np.arange(n)
    return np.column_stack((np.sin(kappa * s) / kappa, (1 - np.cos(kappa * s)) / kappa, kappa * s))


def run(steps):
    n = 0
    while True:
        try:
            next(steps)
            n += 1
        except StopIteration as done:
            return done.value, n


def test_one_pose_a_step_and_never_long():
    other = OtherPallet("P9", 1.8, 1.0755, 0.0, 0.6, 0.8, error_m=0.21, error_deg=15.0)
    steps, worst = meets_steps(arc(), LOADED, (other,)), 0.0
    with pytest.raises(StopIteration):
        while True:
            t = time.perf_counter()
            next(steps)
            worst = max(worst, time.perf_counter() - t)
    assert worst < 0.02


@pytest.mark.parametrize("parts", [EMPTY, LOADED])
def test_whatever_the_plans_judge_calls_blocking_is_met(parts):
    way, rng, blocked = arc(), np.random.default_rng(3), 0
    for _ in range(120):
        o = OtherPallet("P", *rng.uniform((0.3, -1.2), (3.2, 2.0)), rng.uniform(-3, 3), 0.6, 0.8)
        if judged(way, parts, (o,)).get("blocking"):
            blocked += 1
            assert run(meets_steps(way, parts, (o,)))[0] == "P"
    assert blocked > 20


@pytest.mark.parametrize("gap, met", [(0.03, None), (0.004, "P")])
def test_a_contact_between_the_samples_cannot_be_ruled_out_nearer_than_half_a_step(gap, met):
    beside = OtherPallet("P", 0.8, 0.3 + 0.4 + gap, 0.0, 0.6, 0.8)
    assert run(meets_steps(arc(kappa=1e-6), EMPTY, (beside,)))[0] == met


def test_a_way_that_touches_the_loads_corner_after_the_turn_is_met():
    """Codex r3 P1-1: 1 mm in, found by ``judged``."""
    way = arc(kappa=-0.36)
    corner = max(1.56 * np.sin(y) + 0.4 * np.cos(y) + p for _, p, y in way)
    x = next(px + 1.56 * np.cos(y) - 0.4 * np.sin(y) for px, p, y in way
             if 1.56 * np.sin(y) + 0.4 * np.cos(y) + p == corner)
    other = OtherPallet("P9", x + 0.3 - 0.002, corner + 0.4 - 0.001, 0.0, 0.6, 0.8)
    assert run(meets_steps(way, LOADED, (other,)))[0] == "P9"
