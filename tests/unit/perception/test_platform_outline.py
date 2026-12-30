"""perception/platform_outline.py on drawn depth: a camera over the floor, a board before it, what the truck's camera adds."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.perception.platform_outline import outline

F, CX, CY, W, H = 388.8, 318.7, 238.6, 640, 480
REPO = Path(__file__).resolve().parents[3]


def picture(front=(0.9, 0.05), yaw=0.1, width=0.83, depth=0.9, top=0.03, lens=0.44, pitch=2.0, noise=True, load=False, seed=0, step=None):
    """(depth in m, 0 where there is none; each pixel's ray), the camera really ``pitch`` deg down."""
    v, u = np.mgrid[:H, :W]
    ray = np.stack((np.ones((H, W)), -(u - CX) / F, -(v - CY) / F), -1)
    c, s = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    level = np.stack((c * ray[..., 0] + s * ray[..., 2], ray[..., 1], -s * ray[..., 0] + c * ray[..., 2]), -1)
    cw, sw = math.cos(yaw), math.sin(yaw)
    ahead, aside = level[..., 0] * cw + level[..., 1] * sw, level[..., 1] * cw - level[..., 0] * sw
    f0, f1 = front[0] * cw + front[1] * sw, front[1] * cw - front[0] * sw
    with np.errstate(divide="ignore", invalid="ignore"):
        down = np.where(level[..., 2] < 0, -1.0 / level[..., 2], 1e3)
        d, t, face = lens * down, (lens - top) * down, f0 / ahead
        deep = depth if step is None else np.where(aside * t - f1 > 0, depth, step)  # its left half may go farther back
        d = np.where((ahead * t > f0) & (ahead * t < f0 + deep) & (np.abs(aside * t - f1) < width / 2), t, d)
        up = lens + face * level[..., 2]  # where the ray meets the front's upright
        d = np.where((face > 0) & (up > 0) & (up < top) & (np.abs(aside * face - f1) < width / 2), face, d)
        if load:  # the pallet on the forks, before the lens and lower
            d = np.where((v > 440) & (np.abs(u - CX) < 200), 0.35, d)
    r = np.random.default_rng(seed)
    if noise:
        d = np.round((d + r.normal(0, 0.0015, d.shape) * d**2) * 1000) / 1000
    return np.where((d > 0.3) & (d < 2.6), d, 0.0), ray


def seen(lens=0.44, **f):
    """Points in the truck's frame as the nominal (level) mount puts them."""
    d, ray = picture(lens=lens, **f)
    good = d > 0.0
    return ray[good] * d[good][:, None] + np.array([0.96, 0.0, lens])


@pytest.mark.parametrize("yaw", (-0.35, -0.08, 0.0, 0.2))
@pytest.mark.parametrize(("lens", "load"), ((0.33, False), (0.44, True)))
def test_the_front_and_the_sides_are_read(yaw, lens, load):
    got = outline(seen(yaw=yaw, lens=lens, load=load), (0.96, 0.0, lens))
    assert math.dist(got.front, (0.96 + 0.9, 0.05)) < 0.008 and abs(got.yaw - yaw) < math.radians(0.6)
    assert abs(got.width_m - 0.83) < 0.01 and abs(got.surface_m - 0.03) < 0.003 and "front" in got.edges and len(got.edges) >= 2
    (x, y, w, depth, width), = got.parts
    assert abs(depth - 0.9) < 0.04 and width == pytest.approx(got.width_m) and w == got.yaw
    assert math.dist((x - depth / 2 * math.cos(w), y - depth / 2 * math.sin(w)), got.front) < 1e-6


@pytest.mark.parametrize("top", (0.018, 0.06, 0.15))
def test_boards_of_other_heights(top):
    got = outline(seen(top=top, lens=0.5), (0.96, 0.0, 0.5), surface_m=top)
    assert math.dist(got.front, (0.96 + 0.9, 0.05)) < 0.012 and abs(got.surface_m - top) < 0.003


def test_a_board_with_a_step_at_its_far_end_is_two_rectangles():
    """The platform of 2026-12-29: 0.81 m wide, 0.90 deep, its left half 0.41 more."""
    got = outline(seen(depth=1.2, step=0.8, lens=0.55), (0.96, 0.0, 0.55))
    (_, _, _, d0, w0), (x, y, _, d1, w1) = got.parts
    assert abs(d0 - 0.8) < 0.04 and w0 == pytest.approx(got.width_m) and abs(d1 - 0.4) < 0.06 and abs(w1 - got.width_m / 2) < 0.05
    assert (y - got.front[1]) * math.cos(got.yaw) - (x - got.front[0]) * math.sin(got.yaw) > 0.15


def test_no_board_is_none():
    assert outline(seen(width=0.0), (0.96, 0.0, 0.44)) is None
    assert outline(np.zeros((0, 3)), (0.96, 0.0, 0.44)) is None


def test_an_edge_out_of_the_picture_is_not_one():
    got = outline(seen(front=(0.9, 0.6), yaw=0.0), (0.96, 0.0, 0.44))
    assert "front" in got.edges and "right" in got.edges and "left" not in got.edges
    got = outline(seen(front=(0.3, 0.0), yaw=0.0), (0.96, 0.0, 0.44))  # the truck right at it
    assert got is None or "front" not in got.edges


@pytest.mark.parametrize("taught", (0.0, 0.02))
def test_the_cameras_answer_is_from_the_rear_axle(taught):
    """tools/hwday/pallet_look.py's, which the round tool puts a pallet down by; one frame without a depth here and there is made up for."""
    sys.path.insert(0, str(REPO / "tools" / "hwday"))
    import pallet_look as pl

    frames = [np.round(picture(front=(0.8, -0.04), yaw=-0.12, seed=k)[0] * 1000).astype(np.uint16) for k in range(5)]
    frames[2][100:300] = 0
    s = pl.setup(REPO)
    ask = (str(REPO), frames, 0.001, (F, F, CX, CY), 0.03, (0.0, taught, 0.0))
    got = pl.platform(ask)
    x, y, w = got["front"]
    assert math.dist((x, y), (s["lens_x"] + s["rear_x"] + 0.8, -0.04 + taught)) < 0.01 and abs(w + 0.12) < math.radians(0.6)
    assert abs(got["width_m"] - 0.83) < 0.01 and "front" in got["edges"]
    assert pl.platform((str(REPO), [np.zeros((H, W), np.uint16)] * 5, *ask[2:])) is None


def test_with_nothing_drawn_only_one_seen_whole_is_told(monkeypatch):
    """The page's button. On the truck's looks of 2026-12-29 a pallet standing by (0.45 m wide, 88 mm high) was the larger layer in three."""
    sys.path.insert(0, str(REPO / "tools" / "hwday"))
    import pallet_look as pl

    from forklift_core.perception import platform_outline as po

    def ask(**f):
        z = np.round(picture(yaw=0.0, **f)[0] * 1000).astype(np.uint16)
        return pl.platform((str(REPO), [z] * 3, 0.001, (F, F, CX, CY), None, (0.0, 0.0, 0.0)))

    got = ask(lens=0.59)
    (x, _, _, depth, width), = got["parts"]
    assert set(got["edges"]) == {"front", "left", "right"} and abs(depth - 0.9) < 0.04 and width == pytest.approx(got["width_m"])
    assert x == pytest.approx(got["front"][0] + depth / 2, abs=0.01)
    assert ask(front=(0.9, 0.6)) is None  # one side is out of the picture: where its middle is nobody knows

    whole, asked = ("front", "left", "right"), []

    def reads(points, lens, *, surface_m=None):
        asked.append(surface_m)
        if surface_m is None:
            return po.Outline((1.8, 0.0), 0.0, 0.45, 0.088, whole, 0.115)
        return po.Outline((1.8, 0.0), 0.0, 0.8, 0.03, whole, 0.05) if surface_m < 0.03 else None

    monkeypatch.setattr(po, "outline", reads)
    assert ask()["surface_m"] == 0.03 and asked == [None, *pl.HEIGHTS]


def test_a_far_board_shows_its_sides_though_the_camera_blurs_them():
    """The truck 2026-12-30, 1.75 m before the platform: its front and width were right, but fewer than 100 points of the floor lay
    beside a side, and the farther the more of its edges is blur: it was not found, look after look."""
    d, ray = picture(front=(1.75, 0.03), yaw=0.02, width=0.8, depth=0.94, top=0.027, lens=0.336)
    c = np.cumsum(np.pad(d, ((0, 0), (9, 8)), mode="edge"), 1)
    d = (c[:, 17:] - c[:, :-17]) / 17  # over 17 pixels, about 8 cm there
    good = (d > 0.3) & (d < 2.6)
    p = ray[good] * d[good][:, None] + np.array([0.96, 0.0, 0.336])
    got = outline(p, (0.96, 0.0, 0.336))
    assert got.edges == ("front", "left", "right") and got.misfit < 0.07
    assert abs(got.front[0] - 0.96 - 1.75) < 0.02 and abs(got.width_m - 0.8) < 0.03
    # what the picture's end cuts off is still no side
    p = p[p[:, 1] > got.front[1] - got.width_m / 2 - 0.005]
    assert "right" not in outline(p, (0.96, 0.0, 0.336)).edges


@pytest.mark.parametrize(("front", "yaw", "width"), (((1.2, -0.41), -0.83, 0.12), ((0.66, -0.17), 0.74, 0.13), ((1.58, 0.16), -0.32, 0.17)))
def test_a_narrow_thing_on_the_floor_ends_the_search(front, yaw, width):
    """One side went past the other and on without end: on the truck's pictures the reading process was never heard of again."""
    got = outline(seen(front=front, yaw=yaw, width=width, depth=0.5, lens=0.336), (0.96, 0.0, 0.336))
    assert got is None or got.width_m >= 0.09


def test_a_box_against_the_front_does_not_make_the_platform_two_centimetres_deep():
    """A box as high as the board and narrower, against its front (Codex 2026-12-31): the floor to its sides is not the board's far end."""
    lens = np.array([0.96, 0.0, 0.336])
    board, ray = picture(front=(1.9, 0.0), yaw=0.0, width=0.8, depth=0.94, lens=0.336)
    box, _ = picture(front=(1.75, 0.0), yaw=0.0, width=0.5, depth=0.15, lens=0.336, seed=1)
    bare, _ = picture(width=0.0, lens=0.336, noise=False)
    d = np.where((box > 0) & (np.abs(box - bare) > 0.02), box, board)
    good = d > 0.0
    got = outline(ray[good] * d[good][:, None] + lens, lens)
    assert got is not None and all(q[3] > 0.5 for q in got.parts), got
