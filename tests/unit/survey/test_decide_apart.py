"""The explorer's decisions in a process of their own (2026-12-22: in a thread of the client its planning held the
client's own loop up to 0.5 s at a time on a slow node, twice past the lease's 1 s: the survey ended ``left_teleop``)."""

from __future__ import annotations

import os
import signal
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


class Asked:
    def __init__(self):
        self.events = []

    def decide(self):
        from forklift_core import kernels

        return kernels.route_search()


def test_its_ways_are_searched_compiled(monkeypatch):
    pytest.importorskip("numba")
    for name in ("FORKLIFT_KERNELS", "NUMBA_DISABLE_JIT"):
        monkeypatch.delenv(name, raising=False)
    a = da.DecideApart()
    try:  # without the warm-up the searches went on in Python, several times slower (found 2027-01-02)
        assert a.decide(Asked()) == "compiled"
    finally:
        a.close()


class Slow:
    def decide(self, s):
        time.sleep(s)


def test_one_that_says_nothing_is_ended_and_a_close_ends_the_wait(apart):
    apart.decide(Kept(), 0.0)
    with pytest.raises(da.Lost):
        apart.decide(Slow(), 60.0, limit_s=0.2)
    stopped = da.DecideApart()
    stopped.decide(Kept(), 0.0)
    os.kill(stopped.process.pid, signal.SIGSTOP)  # it reads nothing: the sending itself waits
    room, start = ROOMS["dead_end"]
    t0 = time.monotonic()
    with pytest.raises(da.Lost):
        stopped.decide(_looked(room, start), start, 0.0, 0.0, limit_s=0.2)
    assert time.monotonic() - t0 < 5.0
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


def test_the_process_ends_with_a_client_that_was_killed_in_a_decision(tmp_path):
    (tmp_path / "slow_decider.py").write_text(
        "import os, sys, time\n\n\nclass Slow:\n    events = []\n\n    def decide(self):\n"
        "        print(os.getpid(), flush=True)\n        time.sleep(2.0)\n        return 'late'\n")
    code = ("from slow_decider import Slow\nfrom forklift_core.survey.decide_apart import DecideApart\n"
            "if __name__ == '__main__':\n    DecideApart().decide(Slow())\n")
    env = {**os.environ, "PYTHONPATH": os.pathsep.join([str(tmp_path), *sys.path])}
    client = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
    pid = int(client.stdout.readline())  # it is deciding
    client.kill()
    _, err = client.communicate(timeout=20.0)  # the pipes it was given end with it
    end = time.monotonic() + 5.0
    while Path(f"/proc/{pid}").exists() and time.monotonic() < end:
        time.sleep(0.05)
    assert not Path(f"/proc/{pid}").exists() and "Traceback" not in err, err


def test_without_the_compiled_search_it_goes_on_in_python_and_says_so(monkeypatch, capfd):
    monkeypatch.delenv("FORKLIFT_KERNELS", raising=False)
    monkeypatch.setenv("NUMBA_DISABLE_JIT", "1")
    a = da.DecideApart()
    try:
        assert a.decide(Asked()) == "python"
    finally:
        a.close()
    assert "the ways are searched python" in capfd.readouterr().err
