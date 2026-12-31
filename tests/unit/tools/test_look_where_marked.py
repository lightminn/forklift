"""Neither read finds the pallet from afar: looked for about its mark (tools/hwday/pallet_cam.py ``about``), on drawn looks with the
truck camera's errors (tests/integration/made_camera.py)."""

import json
import math
import sys
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "tests" / "integration"), str(REPO / "tools" / "hwday")]
import made_camera as mc  # noqa: E402
import pallet_cam as pc  # noqa: E402

pl = pc.pl


class Here:
    """The reading processes' work done at once, in this one."""

    def __init__(self):
        self.asked = []

    def submit(self, fn, *a):
        self.asked.append(fn.__name__)
        job = Future()
        job.set_result(fn(*a))
        return job


def look(tmp_path, stands, lens_m, aside_m=0.0, deg=0.0, mark=(0.0, 0.0, 0.0), n=3):
    """(the answer, what was read) of a look at ``stands`` with its front ``lens_m`` before the lens; ``mark``: wrong by so much (m on, m left, deg)."""
    s = pl.setup(REPO)
    w, half = math.radians(deg), s["spec"].deck_depth_m / 2
    x = s["lens_x"] + lens_m
    mid = (x + half * math.cos(w), aside_m + half * math.sin(w), w)
    things = [mc.block(x + 3.0, 0.0, 0.05, 4.0, 0.0)]
    if stands == "pallet":
        things.append(mc.standing(s["spec"], mid))
    elif stands == "box":  # as large as the pallet, closed all round
        things.append(mc.block(*mid[:2], half, s["spec"].deck_width_m / 2, w, 0.0, s["spec"].deck_top_m if hasattr(s["spec"], "deck_top_m") else 0.14))
    frames = mc.frames(mc.camera(s["mount"][:2, 3]), things, n, stand=(1,), seed=(1,))
    asked = {"id": "me", "teach": None, "far": True, "expect": None if mark is None else [x + mark[0], aside_m + mark[1], w + math.radians(mark[2])]}
    dev, pool = {"depth_scale_m": frames[0]["depth_scale"], "intrinsics": frames[0]["intrinsics"]}, Here()
    pc.judge_asked(SimpleNamespace(out=tmp_path, repo=REPO, setup=s), asked, [(f["z16"], None) for f in frames], 0.0, None, dev, pool)
    return json.loads((tmp_path / "latest.json").read_text()), pool.asked, (x, aside_m, w)


@pytest.mark.parametrize("mark", [(0.0, 0.3, -15.0), (0.2, -0.2, 10.0)])
def test_found_where_the_mark_is_wrong_and_neither_read_finds_it(tmp_path, mark):
    g, asked, face = look(tmp_path, "pallet", 1.15, 0.15, -15.0, mark)
    assert asked[-1] == "about" and not g.get("face") and not g["ok"] and g["rough"]["about"] and g["about_s"] > 0.0
    at = g["rough"]["face"]
    assert math.dist(at[:2], face[:2]) < 0.05 and abs(math.degrees(at[2] - face[2])) < 5.0


def test_nothing_found_on_bare_ground(tmp_path):
    g, asked, _ = look(tmp_path, None, 1.15, 0.15, -15.0)
    assert asked[-1] == "about" and not g["rough"] and not g.get("face")


def test_not_asked_where_it_is_read_nor_without_a_mark(tmp_path):
    g, asked, _ = look(tmp_path, "pallet", 0.7)
    assert (g.get("face") or g["rough"]) and "about" not in asked and "about_s" not in g
    g, asked, _ = look(tmp_path, "pallet", 1.15, 0.15, -15.0, None)
    assert not g["rough"] and "about" not in asked


def test_a_closed_box_is_never_gone_in_on(tmp_path):
    """Taken for a pallet from afar, as a rough place only; from near, where the way in begins, it is never read."""
    g, asked, _ = look(tmp_path, "box", 1.15, 0.15, -15.0)
    assert asked[-1] == "about" and g["rough"]["about"] and not g["ok"] and not g.get("face")
    for lens in (0.75, 0.61, 0.46):
        g, asked, _ = look(tmp_path, "box", lens)
        assert "about" not in asked and not g["ok"] and not g.get("face"), lens


def test_how_far_off_its_mark_it_is_told_as_seen_from_the_truck(capsys):
    import pallet_go as pg

    rows = []
    c = SimpleNamespace(put=lambda t, **v: rows.append((t, v)))
    pg.told_off(c, (1.12, 0.08, math.radians(3.0)), (1.0, 0.0, 0.0))
    assert "찍은 자리와 찾은 자리: 12 cm 멀리 · 왼쪽 8 cm · 왼쪽으로 3° 돌아가 있음" in capsys.readouterr().out
    pg.told_off(c, (0.95, -0.02, math.radians(-4.0)), (1.0, 0.0, 0.0))
    assert "5 cm 가까이 · 오른쪽 2 cm · 오른쪽으로 4°" in capsys.readouterr().out
    pg.told_off(c, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0))  # told already where it was first read
    assert not capsys.readouterr().out and [t for t, _ in rows] == ["mark_off"] * 3


def test_the_lens_is_so_high_by_one_file_and_the_forks_go_in_as_high_as_they_did():
    """The truck went in with the lens 336 to 344 mm over the platform (2026-12-29): the middle of it is aimed at yet."""
    import pallet_go as pg
    from forklift_core.perception.fork_height import load_settings

    assert pl.LENS_DOWN_M == load_settings().lens_down_m
    rows = [{"level": (0.340, True, True, 0.440)}] * 5
    assert pl.over(rows) == pytest.approx(pg.OVER_M, abs=0.0005)
