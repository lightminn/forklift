"""The held way asked for again is known as the same one, however tight it turns (2.35 m aisle, 2026-12-31)."""
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.planning.path_compare import same_path

STEP = 0.05


def _arc(curvature, n=40, gear=1):
    yaw = np.arange(n) * STEP * curvature * gear
    x, y = np.zeros(n), np.zeros(n)
    for i in range(1, n):
        mid = (yaw[i - 1] + yaw[i]) / 2
        x[i], y[i] = x[i - 1] + gear * STEP * np.cos(mid), y[i - 1] + gear * STEP * np.sin(mid)
    return SimpleNamespace(poses=np.column_stack((x, y, yaw)))


def _length(p):
    return float(np.hypot(*np.diff(p.poses[:, :2], axis=0).T).sum())


@pytest.mark.parametrize("curvature", [0.0, 0.3, 0.589, 1.2, -1.2])
@pytest.mark.parametrize("gear", [1, -1])
def test_a_way_is_the_same_as_itself(curvature, gear):
    way = _arc(curvature, gear=gear)
    assert same_path(way, way, _length(way))
    rest = SimpleNamespace(poses=way.poses[10:])
    assert same_path(rest, way, _length(rest))


def test_a_way_with_a_turn_on_the_spot_is_the_same_as_itself_and_not_as_the_other_way_round():
    def way(turn):
        spot = np.column_stack((np.full(11, 1.0), np.zeros(11), np.linspace(0.0, turn, 11)))
        there = np.column_stack((np.linspace(0.0, 1.0, 21), np.zeros(21), np.zeros(21)))
        return SimpleNamespace(poses=np.vstack((there, spot[1:])))
    assert same_path(way(1.5), way(1.5), 1.0)
    assert not same_path(way(-1.5), way(1.5), 1.0)


def test_another_way_is_not_the_same():
    way = _arc(0.8)
    aside = SimpleNamespace(poses=way.poses + [0.0, 0.025, 0.0])
    turned = SimpleNamespace(poses=way.poses + [0.0, 0.0, 0.05])
    for other in (aside, turned, _arc(0.75), _arc(0.8, n=42)):
        assert not same_path(other, way, _length(way))
