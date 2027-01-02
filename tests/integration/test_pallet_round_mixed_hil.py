"""The round tool with everything a person may choose drawn at once, where the other rounds change one thing at a time: where the pallet
stands and how it is turned, how far off it is marked, where it goes and which way it faces there, the blocks in the room, the turn the
wheels do not tell and the friction of the drive wheels. Each number is a room of its own; ``ROUND_MIXES`` ("0-59") says which are run.

Drawn until what is asked for can be done at all: the floor before the pallet and round where it goes is free, and a truck's width leads
from the start to both. Whether the truck can turn there is not looked at. None of it is run with the others."""

import math
import os
import random

import numpy as np
import pytest
import test_pallet_round_hil as rounds
from test_goto_drive_hil import STALL, bscan_t, mcu_model, run  # noqa: F401
from test_pallet_go_map_hil import ROOM, before, cleared, off, on, seen_from

STEP = 0.1  # m, the grid the free floor is looked at on
WIDE = 0.55  # m, from the truck's middle line to what it passes: the half width 0.36 and what the drive over the map keeps
(_, _, TOP, _), (*_, LOW), (RIGHT, *_), (_, LEFT, *_) = bscan_t.WALLS
WHOLE = [LEFT - 0.6, RIGHT + 0.6, LOW - 0.6, TOP + 0.6]  # the map to its edges, as the truck drives it (``drive_area``): walls are what ends the room
LEFT_RIGHT = (LEFT, RIGHT)
LAST = os.environ.get("ROUND_MIXES", "0-59").split("-")


def _free(walls, by):
    """The room's grid (x, y) and where nothing stands within ``by``."""
    x, y = np.meshgrid(np.arange(-7.0, 9.0, STEP), np.arange(-6.0, 6.0, STEP), indexing="ij")
    near = np.zeros(x.shape, bool)
    for a0, a1, b0, b1 in walls:
        near |= np.hypot(np.maximum(np.maximum(a0 - x, x - a1), 0.0), np.maximum(np.maximum(b0 - y, y - b1), 0.0)) < by
    return x, y, ~near


def _reached(x, y, free):
    """The free floor joined to the start."""
    got = np.zeros(free.shape, bool)
    got[np.unravel_index(np.argmin(np.hypot(x, y)), x.shape)] = True
    while True:
        more = got.copy()
        more[1:] |= got[:-1]
        more[:-1] |= got[1:]
        more[:, 1:] |= got[:, :-1]
        more[:, :-1] |= got[:, 1:]
        more &= free
        if (more == got).all():
            return got
        got = more


def _holds(x, y, where, frame, box):
    """Whether all of ``box`` (ahead, ahead, left, left) in ``frame`` is ``where``."""
    c, s = math.cos(frame[2]), math.sin(frame[2])
    u, v = (x - frame[0]) * c + (y - frame[1]) * s, (y - frame[1]) * c - (x - frame[0]) * s
    own = (box[0] <= u) & (u <= box[1]) & (box[2] <= v) & (v <= box[3])
    return own.any() and where[own].all()


def _can_be_done(face, mark, goes, room):
    """Whether the truck has floor to stand on at the start, before the pallet and where it goes, and a way from one to the next."""
    walls = bscan_t.WALLS + cleared(face, mark, goes, room=room)
    x, y, clear = _free(walls, 0.15)
    *_, wide = _free(walls, WIDE)
    way = _reached(x, y, wide)
    # the pallet itself (0.8 x 0.6 m and some floor round it), and the lane the truck comes in and backs out by
    return bool(wide[np.hypot(x, y) < 1.0].all() and all(_holds(x, y, clear, f, (-2.5, 1.0, -0.55, 0.55)) for f in (face, goes))
                and all(way[np.unravel_index(np.argmin(np.hypot(x - p[0], y - p[1])), x.shape)] for p in (on(face, (-2.0, 0.0, 0.0)), on(goes, (-1.9, 0.0, 0.0)))))


def drawn(number):
    """(the round's case, its drop place, its blocks) of a mixed round."""
    rng = random.Random(f"mixed {number}")
    while True:
        goal = (rng.uniform(0.5, 3.2), rng.uniform(-1.8, 1.8), rng.uniform(-40.0, 40.0))
        wrong = (rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2), rng.uniform(-12.0, 12.0))
        drop = (rng.uniform(-3.5, 6.5), rng.uniform(-3.5, 3.5), rng.uniform(-180.0, 180.0))
        more = []
        for _ in range(rng.randrange(4)):
            a, b, w, d = rng.uniform(-5.0, 7.0), rng.uniform(-4.0, 4.0), rng.uniform(0.3, 0.9), rng.uniform(0.3, 0.9)
            more.append((a, a + w, b, b + d))
        face, goes = before(goal), (drop[0], drop[1], math.radians(drop[2]))
        mark = off(face, *wrong)
        room = [*ROOM, *more]
        if not _can_be_done(face, mark, goes, room):
            continue
        if math.dist(goes[:2], face[:2]) < 1.0 or math.dist(on(goes, (0.3, 0.0, 0.0))[:2], (0.5, 0.0)) < 1.6:
            continue  # put down where the truck is to end, or where it was picked up
        name = f"mixed {number}"
        return (goal, wrong, rng.uniform(-1.0, 1.0) * rounds.BEND, rng.choice((None, STALL)), name), drop, room


@pytest.mark.slow
@pytest.mark.parametrize("number", range(int(LAST[0]), int(LAST[-1]) + 1))
def test_a_mixed_round(run, tmp_path, monkeypatch, number):  # noqa: F811
    case, drop, room = drawn(number)
    monkeypatch.setitem(rounds.DROPS, case[4], drop)
    print("MIXED", number, [[round(v, 2) for v in p] for p in (*case[:2], drop)], "blocks", len(room), flush=True)
    a, cam, ev = rounds.round_(run, tmp_path, case, room=room, seed=number, zone=WHOLE)
    rounds.judge(a, cam, ev)


def test_the_mixed_rounds_differ():
    some = [drawn(n) for n in range(6)]
    assert len({d for _, d, _ in some}) == 6 and len({len(r) for *_, r in some}) > 1
    for (goal, *_), drop, _ in some:
        assert abs(goal[2]) <= 40.0 and seen_from(before(goal), drop)[:2] != (0.0, 0.0)
