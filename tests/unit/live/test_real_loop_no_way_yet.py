"""docs/plans/2026-12-29-goes-on-when-cleared.md: something stands where the truck is to stand before the pallet. It is said at once,
the mission stays, and it goes by itself once that is gone."""

from types import SimpleNamespace

import pytest
from real_loop_rig import Plan
from test_real_loop_b_mission import run_until
from test_real_loop_one_press import arrived_again, notes, press_rig, pressed, put

SHUT = {"end": [2.0, 0.0, 0.0], "back_m": 0.8, "truck": [1.29, 0.17, 0.36], "clearance_m": 0.1, "at": [1.5, 0.1]}


def chair_rig(monkeypatch, answer_s=0.0, status="approach:invalid_goal", shut=SHUT):
    """The worker's answers while the chair stands (``r.chair``): what is in the way at once (``tells``), and ``answer_s`` later that
    nothing tried had a way; with it gone, the way."""
    monkeypatch.setattr(Plan, "success", property(lambda self: self.status == "success"))
    r = press_rig()
    r.asks, r.chair, r.missed, plain, way = [], True, False, r.jobs.submit, r.plan  # ``missed``: the looks do not see it
    none = SimpleNamespace(success=False, status=status, approach=None)

    def submit(name, payload):
        job = plain(name, payload)
        if name == "plan_approach":
            r.asks.append((r.loop._t(r.now), bool(payload.get("tells")), job, r.chair))  # noqa: SLF001
        return job

    r.jobs.submit = submit
    tick = r.tick

    def ticks(n=1):
        for _ in range(n):
            pend = r.core.pending
            if pend is not None and r.asks and r.asks[-1][2] == pend.job and r.core.commands.status == "preparing":
                at, tells, job, chair = r.asks[-1]  # answered by the map it was asked on
                r.plan = way
                if chair and not (tells and shut is not None) and r.loop._t(r.now) - at < answer_s:  # noqa: SLF001
                    r.jobs.answers[job] = None  # the rig answers what has no answer yet
                elif chair:
                    b = {"straight_m": 0.8, **({} if shut is None else {"shut": {**shut}})}
                    r.jobs.answers[job] = (True, {"result": none, "trace": [], "b": b, **({"more": True} if tells and shut else {})})
            got = tick()
        return got

    r.tick = ticks
    from forklift_core.planning import b_approach

    monkeypatch.setattr(b_approach, "shut_by", lambda grid, s: tuple(s["at"]) if r.chair and not r.missed else None)
    r.loop._planning_map = object  # noqa: SLF001 -- the rig has no obstacle layer
    put(r)
    pressed(r)
    return r


def wait(r):
    return r.loop.real_status(r.now)["prepare_wait"]


def seconds(r, s):
    until = r.now + int(s * 1e9)
    run_until(r, lambda: r.now >= until, limit=20000)


def test_what_stands_there_is_said_while_the_long_search_goes_on(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=1000.0)
    seconds(r, 6.0)
    assert [tells for _, tells, *_ in r.asks] == [True, False] and r.asks[1][0] - r.asks[0][0] < 0.5
    w = wait(r)
    assert w["on"] == "way" and w["no_way"]["at"] == [1.5, 0.1] and w["no_way"]["status"] == "approach:invalid_goal"
    assert r.core.commands.status == "preparing"


@pytest.mark.parametrize("stood_s", [3.0, 40.0, 300.0])
def test_taken_away_it_goes_by_itself(monkeypatch, stood_s):
    r = chair_rig(monkeypatch, answer_s=136.0)
    seconds(r, stood_s)
    assert r.core.commands.status == "preparing" and not r.loop.session.results and "person" not in notes(r)
    r.chair, was = False, r.now
    run_until(r, lambda: r.core.commands.status == "running", limit=400)
    assert (r.now - was) / 1e9 < 4.0
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_one_that_seems_gone_for_a_look_does_not_break_off_the_search(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=30.0)
    seconds(r, 5.0)
    n = len(r.asks)
    r.missed = True
    r.tick(20)  # 0.4 s: one look at most
    r.missed = False
    seconds(r, 10.0)
    assert len(r.asks) == n
    # and for longer: broken off once, and the one after it is let try all
    r.missed = True
    run_until(r, lambda: len(r.asks) > n, limit=300)
    seconds(r, 20.0)
    assert [tells for _, tells, *_ in r.asks[n:]] == [True, False]
    r.chair = r.missed = False
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_every_way_tried_it_is_asked_again_ten_seconds_later(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=2.0, status="approach:no_path", shut=None)
    seconds(r, 30.0)
    assert len(r.asks) == 3 and wait(r)["no_way"] == {**wait(r)["no_way"], "status": "approach:no_path", "at": None, "tries": 3}
    r.chair = False
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_a_stop_ends_it(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=2.0)
    seconds(r, 20.0)
    r.say("stop")
    seconds(r, 2.0)
    assert r.core.commands.status not in ("accepted", "preparing", "running") and wait(r) is None
