"""perception/platform_map.py on drawn looks: a camera at each stand, the boards lower than the LiDAR, the truck's place a little off."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.perception.platform_map import PlatformMap, _all_along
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


@pytest.mark.parametrize("off", [0.0, 1.0])
def test_a_step_is_drawn_where_it_is_and_not_at_the_next_strip(off):
    """The two edges where the board's second part begins, at every cm across: from strip to strip they were up to 7.5 cm off (HIL 2026-12-31)."""
    got = []
    for cm in range(-8, 9):
        step = cm / 100
        m, at = together([(0.0, 0.0, 0.9, 0.81), (0.655, (step + 0.405) / 2, 0.41, 0.405 - step)], [(-3.0, 1.2), (3.0, 1.4), (-90.0, 1.4)], off)
        parts = m.parts()

        def on(x, y):
            x, y = turned(x, y, at[2])
            return np.any([(abs(u) < p.depth / 2) & (abs(v) < p.width / 2) for p in parts  # noqa: B023
                           for u, v in [turned(x + at[0] - p.x, y + at[1] - p.y, -p.yaw)]], axis=0)  # noqa: B023
        across, along = np.arange(-0.4, 0.4, 0.005), np.arange(0.3, 0.9, 0.005)
        got.append((float(across[on(0.65, across)].min()) - step, float(along[on(along, -0.25)].max()) - 0.45))
    assert np.abs(got).max() < 0.035, got


def test_a_step_with_nothing_seen_about_it_is_not_drawn_nearer():
    """Codex 2026-12-31: the wide part unseen from 0.3 m before its end on, but for one column that shows where that is; the border went 11 cm in."""
    x, y = (g.ravel() for g in np.meshgrid(np.arange(-0.99, 1.0, 0.02), np.arange(-0.99, 1.0, 0.02), indexing="ij"))
    on = (abs(x) < 0.6) & (y > -0.48) & (y < 0.0) | (x > -0.6) & (x < -0.18) & (y >= 0.0) & (y < 0.4)
    seen = ~((x > -0.18) & (x < 0.58) & (y > -0.3) & (y < 0.0))
    m = PlatformMap((0.0, 0.0))
    m.add(np.column_stack((x, y, on))[seen], (0.0, 0.0, 0.0), (0.0, -1.3), 0.03, 0.33)
    ends = [max(v for u in (-1, 1) for v in [p.y + u * (p.width if abs(math.sin(p.yaw)) < 0.7 else p.depth) / 2])
            for p in m.parts() if abs(0.35 - p.x) < (p.depth if abs(math.sin(p.yaw)) < 0.7 else p.width) / 2]
    assert ends and max(ends) > -0.03, m.parts()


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


@pytest.mark.parametrize("boards, way, dist, off", [([(0.0, 0.0, 1.7, 0.8)], 0.0, 1.85, 0.0), ([(0.0, 0.0, 0.8, 1.2)], 40.0, 1.5, 0.0),
                                                    ([(0.0, 0.0, 0.8, 1.2)], 40.0, 1.5, 0.45)])
def test_a_height_not_known_yet_is_read_where_the_map_was_touched(boards, way, dist, off):
    """Long, or on its corner: its front with both sides is in no picture (the HIL of 2026-12-30)."""
    at = (4.0, 1.0, 0.0)
    s = stand(at, way, dist)
    p = look(s, boards, at)
    near = turned(at[0] + off - s[0], at[1] - s[1], -s[2])
    assert cells(p, (LENS_X, 0.0, 0.33), near=near)[1] == pytest.approx(0.03, abs=0.002)
    side = turned(at[0] - s[0], at[1] + 1.1 - s[1], -s[2])
    assert cells(p, (LENS_X, 0.0, 0.33), near=side)[1] is None  # bare floor there


def test_the_platform_is_meant_and_not_what_stands_on_it():
    at, s = (4.0, 1.0, 0.0), stand((4.0, 1.0, 0.0), 0.0, 1.4)
    p, on_it = look(s, BOARD, at), look(s, [(0.1, 0.0, 0.3, 0.42)], at, top=0.121)
    p = np.concatenate((p, on_it[on_it[:, 2] > 0.09]))
    assert cells(p, (LENS_X, 0.0, 0.33), near=turned(at[0] - s[0], at[1] - s[1], -s[2]))[1] == pytest.approx(0.03, abs=0.002)


def test_a_piece_seen_by_itself_keeps_the_side_towards_it_open():
    """Its end of two widths past the picture's edge, all its other edges seen: 42 cm of the truck day's board were left out."""
    at = (4.0, 1.0, 0.0)
    m, _ = together(BOARD, [(40.0, 1.3)], at=at)
    assert any(p.unseen for p in m.parts())
    m, _ = together([(0.0, 0.5, 0.5, 0.5), (0.0, -0.5, 0.5, 0.5)], [(0.0, 1.4)], at=at)
    assert all(not {"left", "right"} & set(p.unseen) for p in m.parts())  # the floor was seen between those


def test_whether_it_is_the_one_touched():
    """Two boards one behind the other, the far one touched: the near one is not it."""
    at = (4.0, 1.0, 0.0)
    two = [(-1.1, 0.0, 0.8, 0.8), (0.0, 0.0, 0.8, 0.8)]
    for boards, dist, there in ((two, 2.3, False), (two, 1.3, True), ([(0.0, 0.0, 0.8, 0.8)], 1.3, True)):
        s = stand(at, 0.0, dist)
        got = cells(look(s, boards, at), (LENS_X, 0.0, 0.33))
        m = PlatformMap(at[:2])
        m.add(got[0], s, (LENS_X, 0.0), *got[1:])
        assert m.parts() and m.is_there(m.parts()) == there, dist
    beside = PlatformMap((at[0], at[1] + 0.6))  # the floor beside it touched
    beside.add(got[0], s, (LENS_X, 0.0), *got[1:])
    assert beside.is_there(beside.parts()) and not beside.is_there([])


@pytest.mark.parametrize("seed", [1, 3, 4, 7])
def test_crumbs_of_an_edge_seen_do_not_open_that_side_again(seed):
    """On its corner behind the truck (the HIL of 2026-12-30): a dozen cells along an edge drawn already kept its side open."""
    at, lens = (-2.4, -0.6, math.radians(-30.0)), 0.959
    r, m = np.random.default_rng(seed), PlatformMap((-2.35, -0.513))
    for i, s in enumerate(((-0.024, -0.040, -2.920), (0.161, -0.560, -3.112), (-1.142, 1.640, -2.079))):
        was = s[0] + r.normal(0, 0.01), s[1] + r.normal(0, 0.01), s[2] + r.normal(0, 0.005)
        got = cells(look(was, [(0.0, 0.0, 0.8, 1.2)], at, seed=i, lens_x=lens), (lens, 0.0, 0.33), surface_m=0.03)
        m.add(got[0], s, (lens, 0.0), *got[1:])
    p, = m.parts()
    assert p.unseen == ()


@pytest.mark.parametrize("seed", range(6))
@pytest.mark.parametrize("back", [0.0, 0.12])
def test_a_board_on_its_corner_keeps_its_heading_in_one_look(back, seed):
    """The HIL of 2026-12-30: 32 of 40 such looks drew it along the map's rows, in three steps, 8 of them with every side seen."""
    at, lens, r = (-2.4, -0.6, math.radians(-30.0)), 0.959, np.random.default_rng(seed)
    s = (-0.124 + back + r.uniform(-0.02, 0.02), -0.038 + r.uniform(-0.02, 0.02), -2.924 + r.uniform(-0.02, 0.02))
    m = PlatformMap((-2.35, -0.513))
    got = cells(look(s, [(0.0, 0.0, 0.8, 1.2)], at, seed=seed, lens_x=lens), (lens, 0.0, 0.33))
    m.add(got[0], s, (lens, 0.0), *got[1:])
    p, = m.parts()
    assert abs(math.remainder(p.yaw - at[2], math.pi / 2)) < math.radians(2.5)
    assert p.unseen or sorted((p.depth, p.width)) == pytest.approx([0.8, 1.2], abs=0.06)


@pytest.mark.parametrize("ways, off", [([(0.0, 1.85)], 0.0), ([(0.0, 1.85), (2.0, 1.85)], 0.0), ([(0.0, 1.85), (2.0, 1.85)], 1.0)])
def test_a_long_board_goes_on_as_far_as_its_top_was_seen(ways, off):
    """One or two looks from its front, 1.3 m of its 1.7 m in view: it ended at the first gap between two pixel rows, 0.94 to 1.10 m."""
    m, at = together([(0.0, 0.0, 1.7, 0.8)], ways, off)
    (x, _, d, w, unseen), = as_drawn(m.parts(), at)
    assert unseen in (("front",), ("back",)) and 1.2 < d < 1.4 and abs(w - 0.8) < 0.06
    assert abs(x - d / 2 + 0.85) < 0.06  # its front stays


def slope(ends_at, seen_to, clean):
    """A board 0.8 m wide from x = 1, its top turning into floor over 0.3 m about ``ends_at`` as on the truck's own pictures; what is
    farther than ``seen_to`` is in no picture. ``clean``: floor beyond the slope."""
    x, y = np.meshgrid(np.arange(0.61, seen_to, 0.02), np.arange(-0.69, 0.7, 0.02), indexing="ij")
    on = np.where((x > 1.0) & (abs(y) < 0.4), np.clip(0.5 - (x - ends_at) / 0.3, 0.0 if clean else 0.38, 1.0), 0.0)
    m = PlatformMap((1.4, 0.0))
    m.add(np.column_stack((x.ravel(), y.ravel(), on.ravel())), (0.0, 0.0, 0.0), (0.2, 0.0), 0.03, 0.33)
    return m.parts()


def test_a_far_end_is_seen_where_clean_floor_lies_behind_it():
    """One look of the truck day drew the far end where its slope was half way down, the floor behind it in no picture."""
    p, = slope(1.9, 2.3, True)
    assert p.unseen == () and p.depth * p.width == pytest.approx(0.9 * 0.8, abs=0.05)
    p, = slope(1.9, 1.96, False)
    assert len(p.unseen) == 1


def test_a_stretch_nobody_saw_keeps_a_side_open():
    assert _all_along(np.arange(20), 20, 0.04) and _all_along(np.r_[0:8, 12:20], 20, 0.04)
    assert not _all_along(np.arange(14), 20, 0.04) and not _all_along(np.r_[0:7, 13:20], 20, 0.04)
    assert not _all_along(np.array([], int), 20, 0.04) and not _all_along(np.arange(0, 20, 3), 20, 0.04)
    assert _all_along(np.arange(0, 20, 3), 20, 0.04, 0.0)  # far off the camera's rows leave every other piece out


@pytest.mark.parametrize("wide, floor_beside, unseen", [(0.26, False, 3), (0.60, False, 3), (0.40, True, 1)])
def test_what_an_open_side_is_moved_out_to_has_sides_of_its_own(wide, floor_beside, unseen):
    """The top goes on behind a gap with no floor seen beside it there: it may be narrower or wider, so those sides are not seen either."""
    x, y = (q.ravel() for q in np.meshgrid(np.arange(-0.85, 1.16, 0.02), np.arange(-0.79, 0.8, 0.02), indexing="ij"))
    near, far = (abs(x) < 0.46) & (abs(y) < 0.4), (x > 0.5) & (abs(y) < wide)
    seen = near | far | (x < 0.46) | (floor_beside & (x > 0.5) & (abs(y) > 0.4))
    m = PlatformMap((0.0, 0.0))
    m.add(np.column_stack((x, y, near | far))[seen], (0.0, 0.0, 0.0), (-1.45, 0.0), 0.03, 0.33)
    p = max(m.parts(), key=lambda q: q.depth * q.width)
    assert max(p.depth, p.width) > 1.5 and len(p.unseen) == unseen
