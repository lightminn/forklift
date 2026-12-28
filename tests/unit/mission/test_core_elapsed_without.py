"""The working time without the stands (steering, a covered LiDAR, something in the way): one pass over them."""

import random
from types import SimpleNamespace

import pytest

from forklift_core.mission.commands import MissionCommands
from forklift_core.mission.core import MissionCore


def commands(pauses=(), waits=()):
    c = MissionCommands.__new__(MissionCommands)
    c.pauses, c.waits = [list(p) for p in pauses], [list(w) for w in waits]
    return c


def one_by_one(cmds, stands, since, now):
    """The rule as it was asked before 2026-12-28: one question for each stand."""
    out, end = cmds.work_elapsed(since, now), float(since)
    for a, b in sorted(stands):
        a, b = max(a, end), min(b, now)
        if b > a:
            out, end = out - cmds.work_elapsed(a, b), b
    return out


@pytest.mark.parametrize("seed", range(20))
def test_the_time_without_the_stands_is_the_same_as_asked_one_by_one(seed):
    rng = random.Random(seed)

    def spans(n, length):
        return [(a, a + rng.uniform(0.0, length)) for a in sorted(rng.uniform(0.0, 100.0) for _ in range(n))]

    pauses, at = [], 0.0
    for _ in range(rng.randrange(4)):  # pauses follow each other; the last may still be open
        at += rng.uniform(1.0, 20.0)
        pauses.append([at, at + 3.0])
        at += 3.0
    if pauses and rng.random() < 0.5:
        pauses[-1][1] = None
    cmds, stands = commands(pauses, spans(rng.randrange(3), 5.0)), spans(30, 4.0)
    core = SimpleNamespace(commands=cmds)
    for since, now in ((0.0, 104.0), (30.0, 80.0), (99.0, 99.5)):
        assert MissionCore._elapsed_without(core, stands, since, now) == pytest.approx(one_by_one(cmds, stands, since, now))


def test_many_stands_are_one_question():
    """600 stands before the same thing took the truck's held tick from 13 to 33 ms."""
    asked = []
    core = SimpleNamespace(commands=SimpleNamespace(work_elapsed=lambda *a, **kw: asked.append(a) or 0.0))
    MissionCore._elapsed_without(core, [(i, i + 0.5) for i in range(600)], 0.0, 700.0)
    assert len(asked) == 1
