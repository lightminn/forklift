"""docs/plans/2026-12-31-blocked-way-waits.md: with one press, something before the pallet is waited for as long as it is there;
the person is told to clear it, and the job goes on by itself once it is gone."""

import dataclasses

import numpy as np
import pytest
from test_real_loop_b_mission import run_until
from test_real_loop_one_press import arrived_again, camera_at_the_stand, goes_in, notes, press_rig, pressed, put
from test_real_loop_operator_wait import back, cut

from forklift_core.live import fork_trial as ft
from forklift_core.live import real_loop as rl_mod
from forklift_core.live import real_recognition as rr

LENS_M = rl_mod.RELOOK_LENS_M
SHUT_S, HIDDEN_S = 1.0, 3.0


@pytest.fixture(autouse=True)
def short(monkeypatch):
    monkeypatch.setattr(rl_mod, "RELOOK_SHUT_S", SHUT_S)
    monkeypatch.setattr(rl_mod, "RELOOK_HIDDEN_S", HIDDEN_S)
    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)  # no nearer stand to look from


def before_the_pallet(r, sees):
    """What each C look has before it, by the seconds since the first: "blocked", "hidden" (nothing read), "unseen" (read,
    its openings not looked into), "few" (read in one frame) or None."""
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
        if what == "few":
            return [f if i == 0 else dataclasses.replace(f, entries=()) for i, f in enumerate(got)]
        says = ({"reasons": ("opening_unobserved",), "openings_through": False} if what == "unseen"
                else {"identity": "unconfirmed", "reasons": ("opening_blocked",), "blocked": True})
        return [dataclasses.replace(f, entries=() if what == "hidden" else tuple(dataclasses.replace(e, **says) for e in f.entries))
                for f in got]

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


def test_openings_seen_blocked_and_then_not_looked_into_are_not_gone_into():
    """Codex: the face read on, its openings without depth: after a minute it went in on nobody's having seen them free."""
    r, _ = at_the_stand(lambda s: "blocked" if s < SHUT_S else "unseen" if s < SHUT_S + 3.0 * HIDDEN_S else None)
    run_until(r, lambda: last(r).get("called"), limit=4000)
    r.tick(int(2.0 * HIDDEN_S / 0.02))
    assert last(r)["state"] == "observing", last(r)
    assert until_over(r)["state"] == "gone_in"


def test_the_time_the_page_was_away_is_not_time_hidden():
    r, _ = at_the_stand(lambda s: "blocked" if s < SHUT_S else "hidden" if s < SHUT_S + 1.8 * HIDDEN_S else None)
    run_until(r, lambda: r.loop._relook["shut"].get("hidden_ns") if (r.loop._relook or {}).get("shut") else None, limit=4000)  # noqa: SLF001
    cut(r)
    r.tick(int(1.2 * HIDDEN_S / 0.02))
    back(r)
    end = until_over(r)
    assert end["state"] == "gone_in", end


def test_a_clear_look_that_read_too_few_frames_is_taken_again():
    r, looks = at_the_stand(lambda s: None)
    r.loop.recognition.worker = rr.SyncWorker(read=in_turn(r, looks, ["blocked", None, "few", None, None]))
    end = until_over(r)
    assert end["state"] == "gone_in", (looks, end)


def in_turn(r, looks, says):
    left, now = list(says), []
    before_the_pallet(r, lambda s: now[0])
    seen = r.loop.recognition.worker._read  # noqa: SLF001

    def read(frames, spec, stage, params, through):
        if stage == "C":
            now[:] = [left.pop(0) if left else None]
            looks.append(now[0])
        return seen(frames, spec, stage, params, through)
    return read


@pytest.fixture
def nearer(monkeypatch):
    """A stand nearer is there: what lies on the blades' way to it is asked for."""
    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", LENS_M)


def low_things(r, there):
    """Points low before the pallet in every look: in the left blade's way where ``there(k)`` (k looks before it), else beside."""
    read, at, k = r.loop.recognition.worker._read, np.random.default_rng(0).uniform(-0.004, 0.004, (150, 2)), []  # noqa: SLF001
    tip = r.core.geometry.axle_to_fork_tip_m - r.loop.recognition.s.rear_offset_m

    def seen(frames, spec, stage, params, through):
        got = read(frames, spec, stage, params, through)
        if stage != "C":
            return got
        k.append(1)
        side = ft.NOMINAL_REAL_FORK["blades"][0][0] if there(len(k) - 1) else 0.0  # before the middle leg no blade goes
        return [dataclasses.replace(f, low=at + (tip + 0.06, side)) for f in got]

    r.loop.recognition.worker = rr.SyncWorker(read=seen)
    return k


def test_both_blocked_the_openings_are_seen_free_too_before_it_goes_on(nearer):
    """Codex: the thing in the blades' way alone was remembered; the openings, not looked into since, were gone into."""
    r, _ = at_the_stand(lambda s: "blocked" if s < 0.1 else "unseen" if s < 5.0 * SHUT_S else None)
    low_things(r, lambda k: k == 0)
    run_until(r, lambda: last(r).get("called"), limit=4000)
    r.tick(100)
    assert last(r)["state"] == "observing", last(r)
    assert until_over(r)["state"] == "gone_in"


def test_the_way_free_again_a_face_read_by_fits_and_starts_does_not_wait_for_ever(nearer):
    r, looks = at_the_stand(lambda s: None)
    r.loop.recognition.worker = rr.SyncWorker(read=in_turn(r, looks, ["few"] + ["hidden", "few"] * 200))
    low_things(r, lambda k: k == 0)
    run_until(r, lambda: last(r).get("state") in ("waiting", "person"), limit=2000)
    assert len(looks) < 16, looks


def test_a_thing_still_in_the_blades_way_is_waited_for_though_the_face_reads_well_by_now(nearer):
    r, looks = at_the_stand(lambda s: None)
    r.loop.recognition.worker = rr.SyncWorker(read=in_turn(r, looks, ["few"]))
    k = low_things(r, lambda n: n < 40)
    end = until_over(r)
    assert end["state"] == "gone_in" and len(k) >= 42 and len(r.loop.session.results) == 1, (len(k), end)


def test_what_each_look_saw_low_is_not_kept_for_ever():
    r, _ = at_the_stand(lambda s: "blocked")
    read, floor = r.loop.recognition.worker._read, np.full((40, 2), 0.01)  # noqa: SLF001 -- points in nobody's way
    r.loop.recognition.worker = rr.SyncWorker(read=lambda *a: [dataclasses.replace(f, low=floor) for f in read(*a)])
    run_until(r, lambda: last(r).get("looks", 0) > 30, limit=8000)
    assert r.loop._relook["low"][1]  # noqa: SLF001
    assert len(r.loop._relook["low"][1]) <= 10  # noqa: SLF001
