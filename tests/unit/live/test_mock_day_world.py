"""The mock day's fork-to-pallet gap (tests/integration/mock_day/world.py): what its judge calls a collision."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration" / "mock_day"))
import world  # noqa: E402


def _rel(truck, pallet):
    c, s, dx, dy = math.cos(truck[2]), math.sin(truck[2]), pallet[0] - truck[0], pallet[1] - truck[1]
    return dx * c + dy * s, -dx * s + dy * c, math.remainder(pallet[2] - truck[2], 2 * math.pi)


def test_a_pallet_passed_beside_is_no_touch():
    """ws1 29774: the return passed the put-down pallet 32 cm away, level with the carriage, and was told a collision."""
    assert world.fork_gap(_rel((4.27739, -0.03595, -1.08948), (3.97077, -1.50563, -1.58077))) is None


@pytest.mark.parametrize("rel, touch", [((1.25, 0.0, 0.0), False), ((1.20, 0.0, 0.0), True), ((1.25, 0.10, 0.0), True),
                                        ((1.20, 0.55, 0.0), True)])
def test_the_forks_in_and_the_carriage_on_the_pallet_still_count(rel, touch):
    """1.20: the carriage past the entry face; 0.10 m aside: a fork on a block; 0.55 aside: the body's corner on it."""
    gap = world.fork_gap(rel)
    assert gap is not None and (gap < 0) is touch
