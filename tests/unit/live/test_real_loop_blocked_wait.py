"""docs/plans/2026-12-31-blocked-way-waits.md: with one press, something before the pallet is waited for as long as it is there;
the person is told to clear it, and the job goes on by itself once it is gone."""

import dataclasses

import pytest
from test_real_loop_b_mission import run_until
from test_real_loop_one_press import arrived_again, camera_at_the_stand, goes_in, notes, press_rig, pressed, put
from test_real_loop_operator_wait import back, cut

from forklift_core.live import real_loop as rl_mod
from forklift_core.live import real_recognition as rr

SHUT_S, HIDDEN_S = 1.0, 3.0


@pytest.fixture(autouse=True)
def short(monkeypatch):
    monkeypatch.setattr(rl_mod, "RELOOK_SHUT_S", SHUT_S)
    monkeypatch.setattr(rl_mod, "RELOOK_HIDDEN_S", HIDDEN_S)
    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)  # no nearer stand to look from


def before_the_pallet(r, sees):
    """What each C look has before it, by the seconds since the first: "blocked", "hidden" (nothing read) or None."""
    read, first, looks = r.loop.recognition.worker._read, [], []  # noqa: SLF001

    def seen(frames, spec, stage, params, through):
        got = read(frames, spec, stage, params, through)
        if stage != "C":
            return got
        first.append(r.now)
        what = sees((r.now - first[0]) / 1e9)
        looks.append(what)
        if what is None:
            return got
        return [dataclasses.replace(f, entries=() if what == "hidden" else tuple(
            dataclasses.replace(e, identity="unconfirmed", reasons=("opening_blocked",), blocked=True) for e in f.entries)) for f in got]

    r.loop.recognition.worker = rr.SyncWorker(read=seen)
    return looks


def at_the_stand(sees):
    r = press_rig({"reloc": True})
    r.arbiter.config = dataclasses.replace(r.arbiter.config, auto_lease_loss="wait")
    put(r)
    pressed(r)
    arrived_again(r, 1)
    looks = before_the_pallet(r, sees)
    camera_at_the_stand(r)
    return r, looks


def last(r):
    return r.loop.relook_last or {}


def until_over(r, limit=8000):
    run_until(r, lambda: last(r).get("state") in ("gone_in", "person"), limit=limit)
    return last(r)


@pytest.mark.parametrize("there_s", [0.5 * SHUT_S, 1.5 * SHUT_S, 10.0 * SHUT_S])
def test_what_stands_before_the_pallet_is_waited_for_and_then_it_goes_in_by_itself(there_s):
    r, looks = at_the_stand(lambda s: "blocked" if s < there_s else None)
    end = until_over(r)
    assert end["state"] == "gone_in" and "person" not in notes(r), end
    assert looks[-2:] == [None, None]
    told = [e for e in r.got if e.get("t") == "c_relook" and e.get("called")]
    assert bool(told) == (there_s > SHUT_S)
    assert goes_in(r, 2) == "complete"


def test_the_person_is_told_after_a_while_and_the_job_stays():
    r, _ = at_the_stand(lambda s: "blocked")
    run_until(r, lambda: last(r).get("called"), limit=4000)
    assert last(r)["state"] == "observing" and last(r)["shut"] == "opening_blocked" and last(r)["shut_s"] >= SHUT_S
    r.tick(1000)
    assert last(r)["state"] == "observing" and last(r)["shut_s"] > 10.0 * SHUT_S
    assert len(r.loop.session.results) == 1  # nothing moved for it


def test_a_stop_ends_the_wait():
    r, _ = at_the_stand(lambda s: "blocked")
    run_until(r, lambda: last(r).get("called"), limit=4000)
    r.say("stop")
    r.tick(150)
    assert (last(r)["state"], last(r)["why"].split(":")[-1]) == ("person", "stopped")


def test_the_page_gone_for_a_moment_does_not_end_the_wait():
    r, _ = at_the_stand(lambda s: "blocked" if s < 6.0 * SHUT_S else None)
    run_until(r, lambda: last(r).get("called"), limit=4000)
    cut(r)
    r.tick(80)
    assert last(r)["state"] == "observing"
    back(r)
    assert until_over(r)["state"] == "gone_in"


def test_hidden_whole_for_a_moment_is_waited_for_and_for_good_it_is_a_pallet_not_read():
    """A hand over the lens or a camera that reads nothing any more: the looks end as they do where nothing is read."""
    r, _ = at_the_stand(lambda s: "blocked" if s < SHUT_S else "hidden" if s < SHUT_S + 0.6 * HIDDEN_S else None)
    assert until_over(r)["state"] == "gone_in"
    r, _ = at_the_stand(lambda s: "blocked" if s < SHUT_S else "hidden")
    run_until(r, lambda: last(r).get("state") in ("waiting", "person"), limit=4000)
    assert last(r).get("why") != "opening_blocked", last(r)
