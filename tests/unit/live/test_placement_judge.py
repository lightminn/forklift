"""live/placement_judge (docs/plans/2026-12-17-map-placement.md PR-4): when what is placed is judged, off the loop."""

from __future__ import annotations

import threading
import time
from pathlib import Path

import pytest

from forklift_core.live.placement_judge import PlacementJudge

SPOTS = {"pallet": [3.0, 0.0, 0.0], "drop": [4.0, -1.5, -1.57]}
OK = {"item": None, "state": "ok", "reason": None, "move": None, "path": [[0.0, 0.0, 1], [1.0, 0.0, 1]]}
HERE = (0.0, 0.0, 0.0)


class World:
    """The judge on made-up processes: each question waits until it is answered here."""

    def __init__(self, scene=None):
        self.asked, self.answers, self.made, self.closed = [], {}, 0, 0
        self.start_error = self.submit_error = None
        self.ready = threading.Event()
        self.ready.set()
        self.j = PlacementJudge(scene=scene or {"bounds": "B"}, make=self.make)

    def make(self):
        self.made += 1
        self.ready.wait(5)
        if self.start_error is not None:
            raise self.start_error
        return self

    def submit(self, name, payload):
        assert name == "placement_check"
        if self.submit_error is not None:
            raise self.submit_error
        self.asked.append(payload)
        return len(self.asked)

    def poll(self, job):
        return self.answers.pop(job, None)

    def close(self):
        self.closed += 1

    def tick(self, rev=1, spots=SPOTS, truck=HERE, idle=True, standing=True, first="pallet", put=()):
        self.j.tick(put=put, rev=rev, first=first, spots=spots, truck=truck, idle=idle, standing=standing)

    def until(self, cond, **kw):
        """Ticks until ``cond``."""
        end = time.monotonic() + 5
        while not cond():
            assert time.monotonic() < end, (self.j.check, len(self.asked), self.made)
            self.tick(**kw)
            time.sleep(0.002)

    def settle(self, **kw):
        for _ in range(15):
            self.tick(**kw)
            time.sleep(0.005)

    def answer(self, n, ok=True, value=None, **kw):
        """The n-th question answered, its answer read by the tick."""
        self.until(lambda: len(self.asked) >= n, **kw)
        was = self.j._answer  # noqa: SLF001
        self.answers[n] = (ok, {"result": value or OK} if ok else value)
        self.until(lambda: self.j._read is not was and self.j._read is self.j._answer, **kw)  # noqa: SLF001


@pytest.fixture
def w():
    world = World()
    yield world
    world.ready.set()
    world.j.close()
    assert not world.j._thread.is_alive()  # noqa: SLF001


def test_nothing_placed_starts_no_process(w):
    w.settle(spots={"pallet": None, "drop": None})
    assert w.j.check is None and w.made == 0


def test_a_placement_is_judged_once_and_its_answer_shown(w):
    w.ready.clear()
    w.settle()
    assert w.j.check["state"] == "checking" and w.made == 1 and not w.asked  # its process is still starting
    w.ready.set()
    w.answer(1)
    w.settle()
    assert len(w.asked) == 1 and w.asked[0]["truck"] == HERE and w.asked[0]["first"] == "pallet"
    assert w.j.check["state"] == "ok" and w.j.check["rev"] == 1 and len(w.j.check["path"]) == 2
    w.j.close()
    assert w.closed == 1


def test_the_ways_of_the_answer_are_kept_for_its_own_two_spots_and_not_shown(w):
    """docs/plans/2026-12-25-start-with-found-way.md."""
    ways = {"approach": "a", "transport": "t", "straight_m": 0.8}
    assert w.j.ways(SPOTS["pallet"], SPOTS["drop"]) is None
    w.answer(1, value={**OK, "ways": ways})
    assert "ways" not in w.j.check and w.j.ways(SPOTS["pallet"], SPOTS["drop"]) == ways
    assert w.j.ways((3.1, 0.0, 0.0), SPOTS["drop"]) is None
    w.settle(idle=False)  # the start itself
    assert w.j.ways(SPOTS["pallet"], SPOTS["drop"]) == ways
    moved = {**SPOTS, "drop": [4.2, -1.5, -1.57]}
    w.answer(2, value=OK, rev=2, spots=moved)
    assert w.j.ways(SPOTS["pallet"], moved["drop"]) is None


def test_an_answer_for_an_older_placing_is_not_shown_and_the_new_one_is_judged(w):
    w.until(lambda: len(w.asked) == 1)
    w.settle(rev=2)  # placed again while it is judged: no second job beside it
    assert len(w.asked) == 1 and w.j.check["state"] == "checking" and w.j.check["rev"] == 2
    w.answer(1, rev=2)
    assert w.j.check["state"] == "checking"
    w.answer(2, rev=2)
    assert w.j.check["state"] == "ok" and w.j.check["rev"] == 2


@pytest.mark.parametrize("truck, standing, again", [
    ((0.003, 0.0, 0.002), True, False), ((0.008, 0.0, 0.0), True, True), ((0.5, 0.0, 0.0), False, False), ((0.5, 0.0, 0.0), True, True),
    ((0.0, 0.0, 0.2), True, True)])
def test_the_path_is_drawn_again_where_the_truck_stands_now(w, truck, standing, again):
    w.answer(1)
    w.settle(truck=truck, standing=standing)
    assert (len(w.asked) == 2) == again
    assert w.j.check["state"] == "ok"  # the last answer stays until the new one


def test_a_judgement_goes_when_the_trucks_place_is_lost_or_found_and_is_made_anew(w):
    """Codex PR-4 rounds 1-2: a path from a place no longer known, a suggestion the truck may stand on -- shown or
    still being computed, and found again within the moved-distance too."""
    w.answer(1, truck=None, value={**OK, "state": "bad", "item": "pallet", "move": [-0.15, 0.0], "path": []})
    assert w.j.check["move"] == [-0.15, 0.0]
    w.tick(standing=False)
    assert w.j.check["state"] == "checking" and w.j.check["move"] is None
    w.answer(2)
    assert w.asked[1]["truck"] == HERE and w.j.check["path"]
    w.tick(truck=None)
    assert w.j.check["state"] == "checking" and w.j.check["path"] == []
    w.until(lambda: len(w.asked) == 3, truck=None)
    w.tick(truck=(0.05, 0.0, 0.0))
    w.answer(3, truck=(0.05, 0.0, 0.0))
    assert w.j.check["state"] == "checking"  # of the place before
    w.until(lambda: len(w.asked) == 4, truck=(0.05, 0.0, 0.0))
    assert w.asked[3]["truck"] == (0.05, 0.0, 0.0)


def test_nothing_is_asked_during_a_mission(w):
    w.settle(idle=False)
    assert not w.asked and w.made == 0


def test_a_failure_is_told_once_for_its_own_placing_and_the_next_gets_a_new_process(w):
    w.answer(1, ok=False, value="died", truck=None)
    assert w.j.check["state"] == "failed" and w.j.failure[0] == 1 and "died" in w.j.failure[1]
    w.j.failure = None
    for truck in (HERE, (0.5, 0.0, 0.0), None):  # found, moved, lost: still this placing
        w.settle(truck=truck)
    assert w.j.failure is None and w.j.check["state"] == "failed" and len(w.asked) == 1 and w.closed == 1
    w.until(lambda: len(w.asked) == 2, rev=2)
    assert w.made == 2
    w.answer(2, ok=False, value="the one before", rev=3)
    assert w.j.failure is None and w.j.check["state"] == "checking"
    w.until(lambda: len(w.asked) == 3, rev=3)  # on a process of its own again, not the one that died
    assert w.made == 3 and w.closed == 2


def test_a_start_that_fails_after_the_pallet_was_placed_again_is_not_the_new_placings(w):
    """Codex PR-4 round 2 P2-2."""
    w.ready.clear()
    w.start_error = RuntimeError("none to be had")
    w.until(lambda: w.made == 1)
    w.settle(rev=2)
    w.ready.set()
    w.until(lambda: w.made == 2, rev=2)  # tried again for it
    w.until(lambda: w.j.failure is not None, rev=2)
    assert w.j.failure[0] == 2


@pytest.mark.parametrize("where", ["start_error", "submit_error"])
def test_a_process_that_cannot_start_or_take_the_job_is_one_failure(w, where):
    setattr(w, where, RuntimeError("none to be had"))
    w.until(lambda: w.j.check and w.j.check["state"] == "failed")
    assert "none to be had" in w.j.failure[1]
    n, w.j.failure = w.made, None
    w.settle()
    assert w.j.failure is None and w.made == n
    w.until(lambda: w.j.failure is not None, rev=2)
    assert w.j.failure[0] == 2 and w.made == n + 1


def test_one_not_begun_yet_is_withdrawn_by_a_mission_and_asked_after_it(w):
    """Codex PR-4 round 3 P2-2."""
    w.ready.clear()
    w.until(lambda: w.made == 1)
    w.tick(idle=False)
    w.ready.set()
    w.settle(idle=False)
    assert not w.asked
    w.answer(1)
    assert w.j.check["state"] == "ok" and w.made == 1


def test_the_pallet_where_the_camera_found_it_is_judged_anew(w):
    """Codex PR-4 round 3 P2-3: the same placing, another spot."""
    w.answer(1, value={**OK, "state": "bad", "item": "pallet", "move": [0.05, 0.0]})
    found = {**SPOTS, "pallet": [3.1, 0.0, 0.0]}
    w.tick(spots=found)
    assert w.j.check["state"] == "checking" and w.j.check["rev"] == 1
    w.answer(2, spots=found)
    assert w.asked[1]["spots"]["pallet"] == (3.1, 0.0, 0.0) and w.j.check["state"] == "ok"


def test_no_thread_to_be_had_is_a_warning_and_the_run_goes_on(monkeypatch):
    """Codex PR-4 round 3 P2-1."""
    def none(self):
        raise RuntimeError("can't start new thread")

    monkeypatch.setattr(threading.Thread, "start", none)
    w = World()
    for rev in (1, 1, 2):
        w.tick(rev=rev)
        assert w.j.check["state"] == "failed" and w.j.failure == (rev, "RuntimeError: can't start new thread")
    w.j.close()


def test_the_tick_waits_for_nothing_the_thread_does(w):
    """Codex PR-4 rounds 2-3: a slow start, then a slow answer, then a slow end, each really under way."""
    slow = 0.15
    made, closed = w.make, w.close
    w.j._make = lambda: time.sleep(slow) or made()  # noqa: SLF001
    w.poll = lambda job: time.sleep(slow) or (False, "died")
    w.close = lambda: time.sleep(slow) or closed()
    worst, end = 0.0, time.monotonic() + 5
    while w.closed < 2:
        assert time.monotonic() < end
        t0 = time.perf_counter()
        w.tick(rev=1 + w.closed)
        worst = max(worst, time.perf_counter() - t0)
        time.sleep(0.002)
    assert w.made == 2 and len(w.asked) == 2 and worst < slow / 3


def test_the_map_goes_to_the_process_once_and_its_file_goes_with_the_run(monkeypatch):
    """Codex PR-4 round 1 P2-1: a job carries the poses and the map's file, never the map."""
    import pickle

    from forklift_core.planning import placement_check, plan_worker

    w = World(scene={"occupancy": bytes(10_000_000)})
    w.until(lambda: len(w.asked) == 1)
    path = Path(w.asked[0]["scene"])
    assert len(pickle.dumps(w.asked[0])) < 2000 and path.exists()
    seen = []
    monkeypatch.setattr(placement_check, "judge", lambda **kw: seen.append(kw) or OK)
    monkeypatch.setattr(plan_worker.os, "setpriority", lambda *a: None)
    assert plan_worker._run("placement_check", w.asked[0]) == {"result": OK} and seen[0]["scene"] == w.j.scene
    w.j.close()
    assert not path.exists() and w.closed == 1


def test_a_map_that_cannot_be_written_leaves_no_file(monkeypatch, tmp_path):
    monkeypatch.setattr("tempfile.tempdir", str(tmp_path))
    w = World(scene={"occupancy": lambda: None})  # not picklable
    w.until(lambda: w.j.failure is not None)
    w.j.close()
    assert list(tmp_path.iterdir()) == [] and w.made == 0


def test_a_pallet_taken_off_the_way_is_judged_anew(w):
    put = [("P-2", [2.0, 0.0, 0.0])]
    w.until(lambda: len(w.asked) == 1, put=put)
    assert w.asked[0]["put"] == (("P-2", (2.0, 0.0, 0.0)),)
    w.answer(1, put=put)
    w.until(lambda: len(w.asked) == 2, put=[])
    assert w.asked[1]["put"] == ()


def test_the_seconds_are_of_this_questions_own_route_search(w, monkeypatch):
    now = [100.0]
    monkeypatch.setattr("forklift_core.live.placement_judge.time", type("T", (), {"monotonic": staticmethod(lambda: now[0])}))
    monkeypatch.setattr("forklift_core.live.placement_judge.DROP_AFTER_S", 60.0)  # the first is not given up here
    w.until(lambda: "for_s" in (w.j.check or {}))
    now[0] += 30.5
    w.tick()
    assert w.j.check["for_s"] == 30
    w.settle(rev=2)  # placed again: the first is still finished, so the second has not begun
    assert w.j.check["state"] == "checking" and "for_s" not in w.j.check
    w.answers[1] = (True, {"result": OK})
    w.until(lambda: w.j.check.get("for_s") == 0, rev=2)
    w.answer(2, rev=2)
    assert "for_s" not in w.j.check
    w.until(lambda: len(w.asked) == 3, rev=3, truck=None)  # no route is looked for without the truck's place
    w.settle(rev=3, truck=None)
    assert w.j.check["state"] == "checking" and "for_s" not in w.j.check
    w.answers[3] = (True, {"result": OK})
    w.until(lambda: "for_s" in w.j.check, rev=4)
    w.settle(rev=4, idle=False)  # a mission: withdrawn, and not counted on afterwards
    assert "for_s" not in w.j.check


LATE = {"item": None, "state": "bad", "reason": "no_time", "move": None, "path": [], "late": True}


def test_a_search_whose_time_ran_out_goes_on_longer_and_is_never_told_as_no_way(w):
    """The slowed mock of 2026-12-25: 19 s of search ended with its time and the page said a pallet was in the way."""
    from forklift_core.planning.placement_check import JUDGE_DETOUR_S

    w.until(lambda: len(w.asked) == 1)
    assert "detour_s" not in w.asked[0]
    for n in (1, 2, 3):
        w.answers[n] = (True, {"result": LATE})
        w.until(lambda: len(w.asked) == n + 1)
        w.settle()
        assert w.j.check["state"] == "checking" and "for_s" in w.j.check
    assert [a["detour_s"] / JUDGE_DETOUR_S for a in w.asked[1:]] == [2, 4, 8]
    assert all({**a, "detour_s": 0} == {**w.asked[0], "detour_s": 0} for a in w.asked)
    w.answer(4)
    assert w.j.check["state"] == "ok" and w.made == 1 and w.closed == 0


@pytest.mark.parametrize("then", [{"rev": 2}, {"idle": False}])
def test_a_longer_search_is_dropped_for_the_next_question_or_a_mission(w, then):
    w.until(lambda: len(w.asked) == 1)
    w.answers[1] = (True, {"result": LATE})
    w.until(lambda: len(w.asked) == 2)
    w.until(lambda: w.closed == 1, **then)  # not waited for: it could be minutes
    if "rev" in then:
        w.until(lambda: len(w.asked) == 3, **then)
        assert w.made == 2 and "detour_s" not in w.asked[2]  # the new question begins short again
    assert w.j.failure is None


def test_a_longer_search_ends_when_what_was_placed_is_taken_off(w):
    w.until(lambda: len(w.asked) == 1)
    w.answers[1] = (True, {"result": LATE})
    w.until(lambda: len(w.asked) == 2)
    w.until(lambda: w.closed == 1, spots={"pallet": None, "drop": None})
    assert w.j.check is None


def test_a_place_put_down_anew_does_not_wait_for_the_first_search_either(w, monkeypatch):
    """The lead, 2026-12-25: on the truck's computer the first try alone may take a minute, and the operator has moved the drop."""
    import time

    from forklift_core.live import placement_judge as pj

    w.until(lambda: len(w.asked) == 1)
    w.settle(rev=2)
    assert len(w.asked) == 1 and w.closed == 0  # an easy one is about to answer: a new process would take longer
    monkeypatch.setattr(pj, "DROP_AFTER_S", 0.0)
    began = time.monotonic()
    w.until(lambda: len(w.asked) == 2, rev=2)
    assert w.closed == 1 and w.made == 2 and time.monotonic() - began < 1.0
    w.answer(2, rev=2)
    assert w.j.check["state"] == "ok" and w.j.failure is None
