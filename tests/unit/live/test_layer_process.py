"""The maps drawn in a process of their own (2026-12-28, the first operating runs: the control thread shared one core with
the maps, 131 ms each, and stood half of its driving ticks)."""

import copy
import os
import pickle
import signal
import time

import numpy as np
import pytest
from test_real_loop_operator_wait import at

from forklift_core.live import real_layer as rl
from forklift_core.live.layer_process import ProcessWorker


def answers(w, n=1, within=20.0):
    out, end = [], time.monotonic() + within
    while len(out) < n and time.monotonic() < end:
        out += w.take()
        time.sleep(0.002)
    return out


def ready(told=None, **kw):
    w = ProcessWorker(told=told, **kw)
    end = time.monotonic() + 30
    while w.state == "starting" and time.monotonic() < end:
        time.sleep(0.01)
    assert w.state == "ready", w.state
    return w


@pytest.fixture
def worker():
    told = []
    w = ready(told.append)
    w.told_rows = told
    yield w
    w.close()


def pid(_job):
    return os.getpid()


def fails(_job):
    raise ValueError("no map")


def dies(_job):
    if os.getppid() == _job["parent"]:
        os.kill(os.getpid(), signal.SIGKILL)
    return "here"


def test_a_map_from_the_process_is_the_map_the_thread_draws(worker):
    r = at("approach")
    jobs, submit = [], r.loop.real_layer.worker.submit
    r.loop.real_layer.worker.submit = lambda job, fn: (jobs.append(copy.deepcopy(job)), submit(job, fn))
    r.tick(20)
    job = jobs[-1]
    here = rl._compute(copy.deepcopy(job))  # noqa: SLF001
    worker.submit(job, rl._compute)  # noqa: SLF001
    ((of, there),) = answers(worker)
    assert of is job and of["compute_s"] > 0.0
    for name in ("state", "free_stamp"):
        assert np.array_equal(getattr(here["snapshot"], name), getattr(there["snapshot"], name), equal_nan=True), name
    assert pickle.dumps(here["check"]) == pickle.dumps(there["check"])
    assert here["planning"][0] == there["planning"][0]
    assert np.array_equal(here["planning"][1].occupied, there["planning"][1].occupied)


def test_it_is_drawn_in_another_process_with_the_runs_own_choices(worker):
    worker.submit({}, pid)
    ((_, where),) = answers(worker)
    assert where not in (None, os.getpid())
    (row,) = worker.told_rows
    from forklift_core import kernels
    from forklift_core.perception import obstacle_grid as og

    assert row["t"] == "layer_process" and row["state"] == "ready" and row["pid"] == where
    assert row["kernels"] == kernels.mode() and row["map_cells"] == og.WINDOWS


def test_a_map_asked_before_the_process_is_ready_is_drawn_here():
    w = ProcessWorker()
    w.submit({}, pid)
    ((_, where),) = answers(w)
    assert where == os.getpid() and w.alive
    w.close()


def test_a_process_that_goes_away_leaves_the_maps_to_the_thread(worker):
    worker.submit({"parent": os.getpid()}, dies)
    ((_, got),) = answers(worker)
    assert got == "here" and worker.alive and worker.state.startswith("gone")
    assert worker.told_rows[-1]["state"] == worker.state
    worker.submit({}, pid)
    assert answers(worker)[0][1] == os.getpid()


@pytest.mark.filterwarnings("ignore::pytest.PytestUnhandledThreadExceptionWarning")
def test_a_map_that_fails_ends_the_worker_as_the_threads_does(worker):
    worker.submit({}, fails)
    end = time.monotonic() + 10
    while worker.alive and time.monotonic() < end:
        time.sleep(0.01)
    assert not worker.alive  # the layer's watchdog says layer_worker_dead


def test_a_process_that_cannot_start_leaves_the_maps_to_the_thread(monkeypatch):
    from forklift_core.live import layer_process as lp

    def no(*_a, **_k):
        raise OSError("no process")

    monkeypatch.setattr(lp.subprocess, "Popen", no)
    w = ProcessWorker()
    w.submit({}, pid)
    assert answers(w)[0][1] == os.getpid() and w.alive
    w.close()


def test_closing_ends_the_process():
    w = ready()
    proc = w._proc  # noqa: SLF001
    w.close()
    assert proc.wait(5) is not None
    w._thread.join(5)  # noqa: SLF001
    assert not w.alive
