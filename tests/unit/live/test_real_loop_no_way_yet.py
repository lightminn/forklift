"""docs/plans/2026-12-29-goes-on-when-cleared.md: something stands where the truck is to stand before the pallet. It is said at once,
the mission stays, and it goes by itself once that is gone."""

from types import SimpleNamespace

import pytest
from real_loop_rig import Plan
from test_real_loop_b_mission import run_until
from test_real_loop_one_press import arrived_again, notes, press_rig, pressed, put

SHUT = {"end": [2.0, 0.0, 0.0], "back_m": 0.8, "truck": [1.29, 0.17, 0.36], "clearance_m": 0.1, "at": [1.5, 0.1]}


def chair_rig(monkeypatch, answer_s=0.0, status="approach:invalid_goal", shut=SHUT, pallets=()):
    """The worker's answers while the chair stands (``r.chair``): what is in the way at once (``tells``), and ``answer_s`` later that
    nothing tried had a way; with it gone, the way."""
    monkeypatch.setattr(Plan, "success", property(lambda self: self.status == "success"))
    r = press_rig()
    r.asks, r.steps, r.chair, r.missed, plain, way = [], [], True, False, r.jobs.submit, r.plan  # ``missed``: the looks do not see it
    none = SimpleNamespace(success=False, status=status, approach=None)

    def submit(name, payload):
        job = plain(name, payload)
        if name == "plan_approach":
            r.steps.append(getattr(payload["args"][-1], "ladder_steps", None))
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
                    b = {"straight_m": 0.8, **({} if shut is None else {"shut": {**shut}}),
                         **({"blocking_pallets": list(pallets)} if pallets else {})}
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


@pytest.mark.parametrize("stood_s", [3.0, 150.0])
def test_taken_away_it_goes_by_itself(monkeypatch, stood_s):
    r = chair_rig(monkeypatch, answer_s=136.0)
    seconds(r, stood_s)
    assert r.core.commands.status == "preparing" and not r.loop.session.results and "person" not in notes(r)
    r.chair, was = False, r.now
    run_until(r, lambda: r.core.commands.status == "running", limit=400)
    assert (r.now - was) / 1e9 < 4.0
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_marks_that_come_and_go_do_not_keep_the_long_search_from_ending(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=30.0)
    seconds(r, 5.0)
    n = len(r.asks)
    r.missed = True
    r.tick(20)  # 0.4 s: one look at most
    r.missed = False
    seconds(r, 10.0)
    assert len(r.asks) == n
    for _ in range(12):  # gone from the map for three seconds in eight
        r.missed = True
        seconds(r, 3.0)
        r.missed = False
        seconds(r, 5.0)
    assert wait(r)["no_way"]["tries"] >= 2  # each time it was wrong it is looked at twice as long
    r.chair = False
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_seen_gone_the_page_no_longer_points_at_it(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=1000.0)
    seconds(r, 5.0)
    assert wait(r)["no_way"]["at"] and not wait(r)["no_way"]["opened"]
    seen, tick = [], r.tick
    r.missed = True
    monkeypatch.setattr(r, "tick", lambda n=1: [tick() for _ in range(n)] and seen.append((wait(r) or {}).get("no_way")))
    n = len(r.asks)
    run_until(r, lambda: len(r.asks) > n, limit=300)
    assert seen[-1]["opened"] and seen[-1]["at"] is None


def test_really_cleared_again_and_again_each_is_seen_as_soon(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=20.0)
    for _ in range(4):
        seconds(r, 24.0)  # the long search over in between
        assert r.core.no_way["need"] == 2
        r.missed, n = True, len(r.asks)
        run_until(r, lambda n=n: len(r.asks) > n, limit=200)
        assert r.core.prepare_attempts <= 1
        r.missed = False


def test_asked_again_many_times_a_changed_input_is_still_asked_again_after(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=2.0)
    seconds(r, 60.0)
    assert r.core.prepare_attempts <= 1


def test_another_pallet_in_the_way_ends_it_as_before(monkeypatch):
    """The LiDAR passes over a pallet: its being taken away would never be seen."""
    r = chair_rig(monkeypatch, answer_s=2.0, status="approach:straight_collision", shut=None, pallets=("P2",))
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=1000)
    assert r.loop.relook_last["why"] == "prepare:known:blocked_by_pallet:P2:approach:straight_collision"


def test_the_runs_time_ends_the_wait(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=2.0)
    seconds(r, 5.0)
    assert r.core.commands.status == "preparing" and not r.loop.mission_to_finish()
    r.chair = False
    run_until(r, lambda: r.core.commands.status == "running", limit=400)
    assert r.loop.mission_to_finish()


def test_the_wait_is_not_counted_as_no_ground_gained(monkeypatch):
    r = chair_rig(monkeypatch, answer_s=2.0)
    seconds(r, 3.0)
    rl = r.loop._relook  # noqa: SLF001
    rl.update(near=(2.0, r.now - int(110e9)), way_ns=r.now - int(50e9))
    seconds(r, 60.0)
    assert (r.now - rl["near"][1]) / 1e9 == pytest.approx(110.0, abs=0.1) and rl["near"][0] == 2.0  # neither run on nor begun anew
    assert (r.now - rl["way_ns"]) / 1e9 == pytest.approx(50.0, abs=0.1)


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


def _narrow(monkeypatch, answer_s, narrow=True, **kw_):
    from dataclasses import replace

    from forklift_core.mission import core as mc

    ask = mc.MissionCore._b_approach_payload  # noqa: SLF001

    def payload(self, *a, **kw):
        out = ask(self, *a, **kw)
        world, config = out["args"]
        return {**out, "args": (world, replace(config, spot_turns=narrow))}

    monkeypatch.setattr(mc.MissionCore, "_b_approach_payload", payload)
    r = chair_rig(monkeypatch, answer_s=answer_s, status="approach:ladder_stopped", shut=None, **kw_)
    return r


def test_in_a_narrow_aisle_the_long_search_comes_once_after_the_short_ones(monkeypatch):
    """docs/plans/2026-12-31-narrow-aisle-approach.md: the same seven minutes were asked for again and again for 25 minutes. First the
    aisle's own searches, then once the long one, at once, and from then on what may have changed meanwhile, by the first alone."""
    r = _narrow(monkeypatch, answer_s=5.0)
    seconds(r, 60.0)
    assert r.steps[:4] == [0, None, 0, 0]
    at = [t for t, *_ in r.asks]
    assert at[1] - at[0] < 5.5 and at[2] - at[1] > 14.0  # the long one at once, the next ones after the usual wait
    assert r.core.commands.status == "preparing"


def test_the_page_is_told_which_search_runs_in_a_narrow_aisle(monkeypatch):
    r = _narrow(monkeypatch, answer_s=10.0)
    seconds(r, 7.0)
    assert wait(r)["search"] == {"narrow": True, "long": False, "n": 1}
    seconds(r, 7.0)
    assert wait(r)["search"] == {"narrow": True, "long": True, "n": 2} and wait(r)["no_way"]["tries"] == 1
    seconds(r, 9.0)
    assert wait(r)["search"] is None and wait(r)["no_way"]["tries"] == 2  # between two of them
    assert wait(r)["no_way"]["narrow"] is True


def test_elsewhere_the_search_goes_as_far_as_before(monkeypatch):
    r = _narrow(monkeypatch, answer_s=5.0, narrow=False)
    seconds(r, 40.0)
    assert len(r.steps) >= 2 and set(r.steps) == {None}
    assert "search" not in wait(r) or not (wait(r)["search"] or {}).get("narrow")


def test_a_pallet_in_the_way_of_the_short_search_is_no_end_before_the_long_one(monkeypatch):
    """Codex 2026-12-31: a way round it may need the long search."""
    r = _narrow(monkeypatch, answer_s=5.0, pallets=("P2",))
    seconds(r, 8.0)
    assert r.steps == [0, None] and r.core.commands.status == "preparing"
    r.core.no_way["long"] = "done"  # the long one had none for something that has gone since; the short one sees the pallet
    r.core.pending.ctx["narrow"] = "short"
    seconds(r, 5.0)
    assert r.core.commands.status == "preparing" and wait(r)["no_way"]["tries"] == 2


def test_the_long_search_comes_again_where_something_may_have_gone(monkeypatch):
    r = _narrow(monkeypatch, answer_s=5.0)
    monkeypatch.setattr(type(r.core), "LONG_AGAIN_S", 40.0)
    seconds(r, 80.0)
    longs = [t for (t, *_), steps in zip(r.asks, r.steps, strict=True) if steps is None]
    assert len(longs) == 2 and longs[1] - longs[0] > 40.0
