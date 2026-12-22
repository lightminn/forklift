"""The explorer's decisions in a process of their own (2026-12-22: in a thread of the client its planning held the
client's own loop up to 0.5 s at a time on a slow node, twice past the lease's 1 s: the survey ended ``left_teleop``)."""

from __future__ import annotations

import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest
from test_explore import ROOMS, _looked

from forklift_core.survey import decide_apart as da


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
    got, want = apart.decide(ex, start, 0.0, 0.0), here.decide(start, 0.0, 0.0)
    assert got.kind == want.kind == "goto" and np.array_equal(got.plan.poses, want.plan.poses)
    assert ex.events is events and events == here.events and ex.pending.keys() == here.pending.keys()
    ex.report("arrived", 1.0)  # it goes on from there, and a second decision too
    here.report("arrived", 1.0)
    assert apart.decide(ex, start, 1.0, 1.0).kind == here.decide(start, 1.0, 1.0).kind and events == here.events


def test_a_decision_that_raises_says_so_and_a_lost_process_is_told(apart):
    with pytest.raises(RuntimeError, match="decide"):
        apart.decide(object(), (0.0, 0.0, 0.0), 0.0, 0.0)
    room, start = ROOMS["dead_end"]
    apart.process.kill()
    apart.process.join()
    with pytest.raises(da.Lost):
        apart.decide(_looked(room, start), start, 0.0, 0.0)


class Slow:
    def decide(self, s):
        time.sleep(s)


def test_one_that_says_nothing_is_ended_and_a_close_ends_the_wait(apart):
    apart.decide(Kept(), 0.0)
    with pytest.raises(da.Lost, match="said nothing"):
        apart.decide(Slow(), 60.0, limit_s=0.2)
    other = da.DecideApart()
    with ThreadPoolExecutor(1) as pool:
        job = pool.submit(other.decide, Slow(), 60.0)
        time.sleep(0.5)
        other.close()
        with pytest.raises(da.Lost):
            job.result(timeout=5.0)


class Kept:
    def __init__(self):
        self.events = []

    def decide(self, _s):
        return "ok"


def test_the_process_ends_with_a_client_that_was_killed():
    code = ("import os\nfrom forklift_core.survey.decide_apart import DecideApart\n"
            "if __name__ == '__main__':\n    a = DecideApart()\n    print(a.process.pid, flush=True)\n    os._exit(9)\n")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=30.0)  # its pipe too: ends
    pid, end = int(out.stdout), time.monotonic() + 15.0
    while Path(f"/proc/{pid}").exists() and time.monotonic() < end:
        time.sleep(0.05)
    assert not Path(f"/proc/{pid}").exists()
