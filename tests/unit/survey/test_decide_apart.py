"""The explorer's decisions in a process of their own (2026-12-22: in a thread of the client its planning held the
client's own loop up to 0.5 s at a time on a slow node, twice past the lease's 1 s: the survey ended ``left_teleop``)."""

from __future__ import annotations

import time

import numpy as np
import pytest
from test_explore import ROOMS, _looked

from forklift_core.survey import decide_apart as da


def wait(apart, limit_s=60.0):
    end = time.monotonic() + limit_s
    while time.monotonic() < end:
        got = apart.poll()
        if got is not None:
            return got
        time.sleep(0.01)
    raise AssertionError("no decision")


@pytest.fixture
def apart():
    a = da.DecideApart()
    yield a
    a.close()
    assert not a.process.is_alive()


def test_the_decision_and_what_it_leaves_are_those_of_the_same_call_here(apart):
    room, start = ROOMS["dead_end"]
    ex, here = _looked(room, start), _looked(room, start)
    events = ex.events  # the report's own list
    apart.ask(ex, start, 0.0, 0.0)
    got, want = wait(apart), here.decide(start, 0.0, 0.0)
    assert got.kind == want.kind == "goto" and np.array_equal(got.plan.poses, want.plan.poses)
    assert ex.events is events and events == here.events and ex.pending.keys() == here.pending.keys()
    ex.report("arrived", 1.0)  # it goes on from there, and a second decision too
    here.report("arrived", 1.0)
    apart.ask(ex, start, 1.0, 1.0)
    assert wait(apart).kind == here.decide(start, 1.0, 1.0).kind and events == here.events


def test_a_decision_that_raises_says_so_and_a_lost_process_is_told(apart):
    apart.ask(object(), (0.0, 0.0, 0.0), 0.0, 0.0)
    with pytest.raises(RuntimeError, match="decide"):
        wait(apart)
    room, start = ROOMS["dead_end"]
    apart.process.kill()
    apart.process.join()
    apart.ask(_looked(room, start), start, 0.0, 0.0)
    with pytest.raises(da.Lost):
        wait(apart)
