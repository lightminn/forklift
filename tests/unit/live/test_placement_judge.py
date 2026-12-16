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
    j = PlacementJudge(scene={"bounds": "B"}, home=(0, 0, 0), start=lambda: starts.append(1) or hand)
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


@pytest.mark.parametrize("truck, standing, again", [
    ((0.05, 0.0, 0.0), True, False), ((0.5, 0.0, 0.0), False, False), ((0.5, 0.0, 0.0), True, True),
    ((0.0, 0.0, 0.2), True, True), (None, True, False)])
def test_the_path_is_drawn_again_where_the_truck_stands_now(truck, standing, again):
    j, w, *_ = judge()
    tick(j)
    w.answers[1] = (True, {"result": OK})
    tick(j, truck=truck, standing=standing)
    assert (len(w.asked) == 2) == again
    assert j.check["state"] == "ok"  # the last answer stays until the new one


def test_the_route_follows_once_the_trucks_place_is_known():
    j, w, *_ = judge()
    tick(j, truck=None)
    w.answers[1] = (True, {"result": {**OK, "path": []}})
    tick(j, truck=None)
    assert len(w.asked) == 1
    tick(j, standing=False)
    assert len(w.asked) == 2 and w.asked[1]["truck"] == (0.0, 0.0, 0.0)


def test_nothing_is_asked_during_a_mission():
    j, w, *_ = judge()
    tick(j, idle=False)
    assert not w.asked


def test_a_failed_job_or_process_is_told_once_and_never_retried_for_that_placing():
    j, w, *_ = judge()
    tick(j)
    w.answers[1] = (False, "died")
    tick(j)
    assert j.check["state"] == "failed" and j.failure == "died" and len(w.asked) == 1
    j.failure = None
    tick(j)
    assert j.failure is None and len(w.asked) == 1
    tick(j, rev=2)
    assert len(w.asked) == 2  # placed again: tried again
    k, _w, _hand, starts = judge(error=RuntimeError("no process"))
    tick(k)
    assert k.check["state"] == "failed" and "no process" in k.failure
    k.failure = None
    tick(k)
    assert k.failure is None and starts == [1]
