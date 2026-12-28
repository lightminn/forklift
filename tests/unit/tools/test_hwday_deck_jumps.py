"""tools/hwday/deck_jumps.py on the rows both paths write of a read (``DeckFollow.took``)."""

import json
import math

import pytest

from forklift_core.perception.deck_tracking import DeckFollow, DeckRead
from tools.hwday import deck_jumps as dj

TIP_X = 0.95


def rows(wrong=(), *, operating=False, way="a", n=12):
    """A way in, the truck drifting 1 mm a read to one side as the wheels tell too; the reads ``wrong`` 40 mm off."""
    follow, out = DeckFollow(TIP_X), []
    for i in range(n):
        x, y = TIP_X + 0.10 - 0.02 * i, 0.005 + 0.001 * i
        got = follow.took(0.2 * i, DeckRead((x, y + 0.04 * (i in wrong), 0.01), "", ("left", "right"), 4000, 0.001, 0.455))
        wheels = [x, y - 0.003, 0.01]
        out.append({"t": "deck_track", "by_map": wheels, **got} if operating else {"e": "tracked", "id": way, "wheels_face": wheels, **got})
    return out


def lines(*got):
    return [json.dumps(r) for r in got]


@pytest.mark.parametrize("operating", [False, True])
@pytest.mark.parametrize("wrong, row, step", [((), 0, 0.0), ((5,), 1, 0.04), ((4, 5, 6), 3, 0.04), ((4, 5, 6, 7), 4, 0.04)])
def test_the_jumps_are_the_reads_own_and_not_the_trucks_moving(operating, wrong, row, step):
    (way,) = dj.ways_of(lines(*rows(wrong, operating=operating)))
    got = dj.jumps(way)
    assert (got["n"], got["row"]) == (12, row) and got["step"] == pytest.approx(step, abs=1e-5)
    assert ("켜지 않는다" in dj.told(way)) is (row > 3)


def test_the_whole_pallets_say_on_the_depth_changes_nothing_here():
    follow, out = DeckFollow(TIP_X), []
    for i in range(12):
        x, y = TIP_X + 0.10 - 0.02 * i, 0.005 + 0.001 * i
        read = DeckRead((x, y, 0.01) if i < 10 else None, "", ("left", "right"), 4000, 0.001, 0.455, whole=(x + 0.02, y, 0.03))
        out.append({"t": "deck_track", "by_map": [x, y - 0.003, 0.01], **follow.took(0.2 * i, read)})
    (way,) = dj.ways_of(lines(*out))
    assert len(way) == 10 and all(tip == pytest.approx(TIP_X) for _, _, tip in way)  # the deck's reads alone, the tips where they are


@pytest.mark.parametrize("side_mm, good", [
    ([24, 24, 24, 24, 0, 0, 0, 0], False),  # the first ones wrong: the middle of them all is neither (Codex)
    ([0] * 7 + [40, 40, 0, 40, 40] + [0] * 7, False),  # four of seven, not in a row (Codex)
    ([0] * 7 + [40, 40, 40] + [0] * 7, True),
    ([1.5 * i for i in range(20)], True),  # the wheels' turn counted wrong: a drift, no jump
    ([0] * 7 + [(14, 6)] * 4 + [0] * 7, False),  # carried on, their turn swings the place on aside (Codex)
    ([0] * 6, False)])
def test_what_moves_the_steerings_place_says_no(side_mm, good):
    """``side_mm``: at the tips, or that and the turn in deg."""
    way = []
    for i, s in enumerate(side_mm):
        mm, deg = s if isinstance(s, tuple) else (s, 0.0)
        x, w = TIP_X + 0.10 - 0.02 * i, math.radians(deg)
        way.append(((x, mm / 1e3 - (TIP_X - x) * math.tan(w), w), (x, 0.0, 0.0), TIP_X))
    assert ("켜지 않는다" not in dj.told(way)) is good


def test_the_ways_in_of_a_folder_are_told_apart(tmp_path, capsys):
    missed = {"e": "tracked", "id": "b", "face": None, "why": "no_plane"}
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs" / "go.jsonl").write_text("\n".join(lines(*rows(), *rows((3,), way="b"), missed)) + '\n{"e": "tracked", "id": "b", "fa')
    end = {"t": "deck_track_end", "reads": 12}
    (tmp_path / "run.jsonl").write_text("\n".join(lines(*rows(operating=True), end, *rows(operating=True, n=2), end)))
    assert dj.main([str(tmp_path)]) == 0
    said = capsys.readouterr().out.splitlines()
    assert len(said) == 4 and "개수 1" in said[1] and "판단 못 함" in said[3]
    (tmp_path / "none.jsonl").write_text('{"e": "say"}\n')
    assert dj.main([str(tmp_path / "none.jsonl")]) == 1
