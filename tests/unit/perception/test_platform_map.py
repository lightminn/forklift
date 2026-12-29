"""perception/platform_map.py on drawn looks: a camera at each stand, the boards lower than the LiDAR, the truck's place a little off."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.perception.platform_map import PlatformMap
from forklift_core.perception.platform_outline import cells

sys.path.insert(0, str(Path(__file__).parents[2] / "integration"))
from platform_looks import BOARD, LENS_X, look, stand, turned  # noqa: E402


def together(boards, ways, off=0.0, at=(4.0, 1.0, math.radians(11.0)), **f):
    m, r = PlatformMap((at[0] + 0.1, at[1] - 0.1)), np.random.default_rng(3)
    for k, (deg, dist) in enumerate(ways):
        s = stand(at, deg, dist)
        got = cells(look(s, boards, at, seed=k, **f), (LENS_X, 0.0, f.get("lens", 0.33)))
        m.add(got[0], tuple(q + off * r.normal() * e for q, e in zip(s, (0.02, 0.02, math.radians(0.8)), strict=True)), (LENS_X, 0.0), *got[1:])
    return m, at


def as_drawn(parts, at):
    """(x, y, along x, along y, sides not seen) of each in the platform's own frame, the largest first."""
    got = []
    for p in parts:
        x, y = turned(p.x - at[0], p.y - at[1], -at[2])
        q = round(math.remainder(p.yaw - at[2], 2 * math.pi) / (math.pi / 2))
        assert abs(math.remainder(p.yaw - at[2] - q * math.pi / 2, 2 * math.pi)) < math.radians(2.5)
        got.append((x, y, *((p.width, p.depth) if q % 2 else (p.depth, p.width)), p.unseen))
    return sorted(got, key=lambda q: -q[2] * q[3])


@pytest.mark.parametrize("off", [0.0, 1.0])
def test_a_board_seen_from_two_sides_is_whole(off):
    m, at = together([(0.0, 0.0, 1.0, 0.8)], [(0.0, 1.4), (180.0, 1.4)], off)
    (x, y, d, w, unseen), = as_drawn(m.parts(), at)  # the truck's own place at the first look is in it
    assert math.hypot(x, y) < 0.03 + 0.03 * off and abs(d - 1.0) < 0.04 + 0.04 * off and abs(w - 0.8) < 0.03 + 0.03 * off and unseen == ()


@pytest.mark.parametrize("off", [0.0, 1.0])
def test_the_board_of_two_widths_is_two(off):
    m, at = together(BOARD, [(0.0, 1.4), (180.0, 1.5), (90.0, 1.3)], off)
    big, small = as_drawn(m.parts(), at)
    area = lambda q: q[2] * q[3]  # noqa: E731
    assert big[4] == small[4] == () and abs(area(big) + area(small) - 0.90 * 0.81 - 0.41 * 0.41) < 0.05


def test_what_nobody_saw_is_said():
    m, at = together([(0.0, 0.0, 1.6, 0.8)], [(0.0, 1.5)])
    (_, _, d, w, unseen), = as_drawn(m.parts(), at)
    assert unseen in (("front",), ("back",)) and abs(w - 0.8) < 0.04 and 0.5 < d < 1.65


def test_a_look_at_the_bare_floor_is_no_platform():
    m, _ = together([(9.0, 9.0, 0.1, 0.1)], [(0.0, 1.4), (90.0, 1.4)])
    assert m.parts() == [] and m.seen.any()


def test_the_one_near_the_point_touched():
    at = (4.0, 1.0, 0.0)
    m, _ = together([(0.0, 0.5, 0.5, 0.5), (0.0, -0.5, 0.5, 0.5)], [(0.0, 1.4)], at=at)
    p, = m.parts((4.0, 1.4))
    assert abs(p.y - 1.5) < 0.03
