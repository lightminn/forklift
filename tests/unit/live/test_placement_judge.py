"""live/placement_judge (docs/plans/2026-12-17-map-placement.md PR-4): when what is placed is judged, off the loop."""

from __future__ import annotations

import threading
from types import SimpleNamespace

import pytest

from forklift_core.live.placement_judge import PlacementJudge

SPOTS = {"pallet": [3.0, 0.0, 0.0], "drop": [4.0, -1.5, -1.57]}
OK = {"item": None, "state": "ok", "reason": None, "move": None, "path": [[0.0, 0.0, 1], [1.0, 0.0, 1]]}


class Worker:
    def __init__(self):
        self.asked, self.answers = [], {}

    def submit(self, name, payload):
        assert name == "placement_check"
        self.asked.append(payload)
        return len(self.asked)

    def poll(self, job):
        return self.answers.pop(job, None)


def judge(ready=True, error=None):
    w, done = Worker(), threading.Event()
    if ready:
        done.set()
    hand = SimpleNamespace(done=done, error=error, worker=None if error else w, cancelled=0)
    hand.cancel = lambda: setattr(hand, "cancelled", hand.cancelled + 1)
    starts = []
    j = PlacementJudge(scene={"bounds": "B"}, home=(0, 0, 0), start=lambda prepare: starts.append(1) or prepare() or hand)
    return j, w, hand, starts


def tick(j, rev=1, spots=SPOTS, truck=(0.0, 0.0, 0.0), idle=True, standing=True, first="pallet"):
    j.tick(rev=rev, first=first, spots=spots, truck=truck, idle=idle, standing=standing)


def test_nothing_placed_starts_no_process():
    j, _w, _hand, starts = judge()
    tick(j, spots={"pallet": None, "drop": None})
    assert j.check is None and not starts
    j.close()


def test_a_placement_is_judged_once_and_its_answer_shown():
    j, w, hand, starts = judge(ready=False)
    tick(j)
    tick(j)
    assert j.check["state"] == "checking" and starts == [1] and not w.asked  # its process is still starting
    hand.done.set()
    tick(j)
    tick(j)
    assert len(w.asked) == 1 and w.asked[0]["truck"] == (0.0, 0.0, 0.0) and w.asked[0]["first"] == "pallet"
    w.answers[1] = (True, {"result": OK})
    tick(j)
    tick(j)
    assert j.check["state"] == "ok" and j.check["rev"] == 1 and len(j.check["path"]) == 2 and len(w.asked) == 1
    j.close()
    assert hand.cancelled == 1


def test_an_answer_for_an_older_placing_is_not_shown_and_the_new_one_is_judged():
    j, w, *_ = judge()
    tick(j)
    tick(j, rev=2)  # placed again while it is judged: no second job beside it
    assert len(w.asked) == 1 and j.check["state"] == "checking" and j.check["rev"] == 2
    w.answers[1] = (True, {"result": OK})
    tick(j, rev=2)
    assert j.check["state"] == "checking" and len(w.asked) == 2
    j.close()


@pytest.mark.parametrize("truck, standing, again", [
    ((0.05, 0.0, 0.0), True, False), ((0.5, 0.0, 0.0), False, False), ((0.5, 0.0, 0.0), True, True),
    ((0.0, 0.0, 0.2), True, True)])
def test_the_path_is_drawn_again_where_the_truck_stands_now(truck, standing, again):
    j, w, *_ = judge()
    tick(j)
    w.answers[1] = (True, {"result": OK})
    tick(j, truck=truck, standing=standing)
    assert (len(w.asked) == 2) == again
    assert j.check["state"] == "ok"  # the last answer stays until the new one
    j.close()


def test_the_route_follows_once_the_trucks_place_is_known():
    j, w, *_ = judge()
    tick(j, truck=None)
    w.answers[1] = (True, {"result": {**OK, "path": []}})
    tick(j, truck=None)
    assert len(w.asked) == 1
    tick(j, standing=False)
    assert len(w.asked) == 2 and w.asked[1]["truck"] == (0.0, 0.0, 0.0)
    assert j.check["state"] == "ok"  # the spots' own answer holds meanwhile
    j.close()


def test_a_path_from_a_place_that_is_lost_goes_and_is_drawn_again_once_found():
    """Codex PR-4 round 1 P2-2: shown or still being computed, and found again within the moved-distance too."""
    j, w, *_ = judge()
    tick(j)
    w.answers[1] = (True, {"result": OK})
    tick(j)
    tick(j, truck=None)
    assert j.check["state"] == "checking" and j.check["path"] == [] and w.asked[1]["truck"] is None
    tick(j, truck=(0.05, 0.0, 0.0))
    w.answers[2] = (True, {"result": {**OK, "path": []}})
    tick(j, truck=(0.05, 0.0, 0.0))
    assert w.asked[2]["truck"] == (0.05, 0.0, 0.0) and j.check["state"] == "checking"
    w.answers[3] = (True, {"result": OK})
    tick(j, truck=None)  # lost as the answer comes
    assert j.check["path"] == []
    j.close()


def test_nothing_is_asked_during_a_mission():
    j, w, *_ = judge()
    tick(j, idle=False)
    assert not w.asked


def test_a_failure_is_told_once_for_its_own_placing_and_the_next_gets_a_new_process():
    """Codex PR-4 round 1 P2-3, P2-5."""
    j, w, hand, starts = judge()
    tick(j, truck=None)
    w.answers[1] = (False, "died")
    tick(j, truck=None)
    assert j.check["state"] == "failed" and j.failure == (1, "died")
    j.failure = None
    for truck in ((0.0, 0.0, 0.0), (0.5, 0.0, 0.0), None):  # found, moved, lost: still this placing
        tick(j, truck=truck)
    assert j.failure is None and j.check["state"] == "failed" and len(w.asked) == 1
    tick(j, rev=2)
    assert len(w.asked) == 2 and starts == [1, 1]
    tick(j, rev=3)
    w.answers[2] = (False, "the one before")
    tick(j, rev=3)
    assert j.failure is None and j.check["state"] == "checking" and len(w.asked) == 3
    j.close()


@pytest.mark.parametrize("where", ["process", "thread", "submit"])
def test_a_process_that_cannot_start_or_take_the_job_is_one_failure(where):
    """Codex PR-4 round 1 P2-4."""
    j, w, _hand, starts = judge(error=RuntimeError("none to be had") if where == "process" else None)

    def refuse(*_a):
        starts.append(1)
        raise RuntimeError("none to be had")

    if where == "thread":
        j._start = refuse
    if where == "submit":
        w.submit = refuse
    tick(j)
    assert j.check["state"] == "failed" and "none to be had" in j.failure[1]
    n, j.failure = len(starts), None
    for _ in range(50):
        tick(j)
    assert j.failure is None and len(starts) == n
    tick(j, rev=2)
    assert j.failure[0] == 2 and len(starts) > n
    j.close()


def test_the_map_goes_to_the_process_once_and_its_file_goes_with_the_run(monkeypatch):
    """Codex PR-4 round 1 P2-1: a job carries the poses and the map's file, never the map."""
    import pickle
    from pathlib import Path

    from forklift_core.planning import placement_check, plan_worker

    j, w, *_ = judge()
    j.scene = {"occupancy": bytes(10_000_000)}
    tick(j)
    path = Path(w.asked[0]["scene"])
    assert len(pickle.dumps(w.asked[0])) < 2000 and path.exists()
    seen = []
    monkeypatch.setattr(placement_check, "judge", lambda **kw: seen.append(kw) or OK)
    monkeypatch.setattr(plan_worker.os, "setpriority", lambda *a: None)
    assert plan_worker._run("placement_check", w.asked[0]) == {"result": OK} and seen[0]["scene"] == j.scene
    j.close()
    assert not path.exists()
