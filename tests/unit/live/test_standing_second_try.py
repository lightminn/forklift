"""A standing replan that failed for want of time beside other pallets is asked once more with a longer limit
(docs/plans/2026-12-17-standing-detour-second-try.md): the stop replan and the blocked one, on the real loop."""

from dataclasses import replace

import pytest
from test_real_loop_blocked_replan import blocked_return, first_hold, other_path, rows
from test_real_loop_stop_replan import ENDED, drives_since, no_path, run_until, transport_cusp

from forklift_core.live import real_assembly as asm
from forklift_core.mission.core import MissionCore
from forklift_core.planning import other_pallets as op

BY = {"blocking": ["P-NEXT"]}


def late(pend):
    return replace(no_path(pend), status="timeout", other_pallets={**BY, "out_of_time": True})


def no_way(pend):
    return replace(no_path(pend), other_pallets=dict(BY))


@pytest.fixture
def beside(monkeypatch):
    """One other pallet in every world the core asks on."""
    own = asm.RealHooks.grid_world
    at = op.OthersOnRoute((op.OtherPallet("P-NEXT", 50.0, 50.0, 0.0, 0.3, 0.42),), ())
    monkeypatch.setattr(asm.RealHooks, "grid_world", lambda self, sc: replace(own(self, sc), others=at))


def payloads(r):
    return [p for n, p in r.jobs.submitted if n == "leg" and p["args"][0].others is not None
            and p["args"][0].others.budget_s is not None]


@pytest.mark.parametrize("status", ["timeout", "no_path"])  # a search cut short may still say "no_path"
def test_a_stop_replan_short_of_time_is_asked_once_more_past_the_ten_seconds(beside, status):
    r = transport_cusp()
    r.stop_answers = [lambda pend: replace(late(pend), status=status)]
    run_until(r, lambda rec: r.stop_asked)
    r.stop_hold_ticks = int(25.0 / 0.02)
    t0 = r.core.stop_need["first_s"]
    run_until(r, lambda rec: r.core.stop_need is None or r.core.commands.status in ENDED)
    row = r.core.state["stop_replans"][0]
    assert row["status"] == "success" and len(row["answers"]) == 2 and "blocking_pallets" not in row
    assert row["taken_s"] - t0 > 2 * MissionCore.GRID_WAIT_S  # the long answer came, and was taken, past the ten
    short, long_ = payloads(r)[-2:]
    assert short["args"][0].others.budget_s <= MissionCore.STOP_DETOUR_S < 30.0 < long_["args"][0].others.budget_s
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_the_console_shows_the_long_search_and_its_time(beside):
    r = transport_cusp()
    r.stop_answers = [late]
    run_until(r, lambda rec: r.core.stop_need is not None and r.core.stop_need.get("search_s"))
    r.stop_hold_ticks, t0 = int(25.0 / 0.02), r.core.stop_need["first_s"]
    run_until(r, lambda rec: r.loop._t(r.now) - t0 >= 20.0)  # noqa: SLF001
    got = r.loop.real_status(r.now)["plan_wait"]
    assert got == {"phase": "transport", "since_s": pytest.approx(20.0, abs=0.1), "detour": True, "limit_s": None}
    run_until(r, lambda rec: r.core.stop_need is None)
    assert r.loop.real_status(r.now)["plan_wait"] is None


def test_a_held_stops_search_goes_on_twice_as_long_each_time_until_there_is_a_way(beside):
    """Lead 2026-12-25: out of time is not "no way"."""
    r = transport_cusp()
    r.stop_answers = [late] * 4
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    row = r.loop.session.results[-1]["stop_replans"][0]
    assert row["search_limits_s"] == [op.DETOUR_S * n for n in (1, 2, 4, 8)] and len(row["answers"]) == 5
    given = [p["args"][0].others.budget_s for p in payloads(r)[-4:]]
    assert given == pytest.approx([(op.DETOUR_S * n - MissionCore.STOP_ANSWER_S) * MissionCore.STOP_LONG_DETOUR
                                   for n in (1, 2, 4, 8)], abs=0.5)


def test_the_grid_after_a_longer_search_is_still_waited_for_ten_seconds_only(beside, monkeypatch):
    """Codex 2026-12-25: the search's longer time is not the grid's; then ten seconds as the leg's own wait (2026-12-29)."""
    r = transport_cusp()
    r.stop_answers = [late] * 2
    run_until(r, lambda rec: r.core.stop_need is not None and len(r.core.stop_need["row"].get("answers", ())) == 2)
    t0 = r.loop._t(r.now)  # noqa: SLF001
    monkeypatch.setattr(MissionCore, "_grid_ok", lambda self, newer_than=None: False)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert "grid_wait_timeout:live_leg" in str(r.core.commands.end_reason)
    assert r.loop._t(r.now) - t0 <= 2 * MissionCore.GRID_WAIT_S + 1.5  # noqa: SLF001


def test_no_way_after_a_longer_search_names_the_pallet_and_goes_on_asking(beside):
    r = transport_cusp()
    r.stop_answers = [late, late] + [no_way] * 40
    run_until(r, lambda rec: r.core.stop_need is not None)
    run_until(r, lambda rec: r.core.stop_need is None)
    r.stop_answers = []  # the way is free from here
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    row = r.loop.session.results[-1]["stop_replans"][0]
    assert (row["status"], row["blocking_pallets"]) == ("leg_again", ["P-NEXT"])
    assert r.core.commands.end_reason == "complete"  # the leg's own search had a way


@pytest.mark.parametrize("answer", [no_way, no_path])
def test_no_way_at_all_keeps_the_ten_seconds_and_is_the_legs_to_find_after_them(beside, answer):
    r = transport_cusp()
    r.stop_answers = [answer] * 40
    run_until(r, lambda rec: r.core.stop_need is not None)
    t0 = r.core.stop_need["first_s"]
    run_until(r, lambda rec: r.core.stop_need is None)
    # its searches' own time (some ticks each here) is left out
    assert r.loop._t(r.now) - t0 <= MissionCore.GRID_WAIT_S + 0.5  # noqa: SLF001
    r.stop_answers = []  # the way is free from here
    k = len(r.transport.sent)
    run_until(r, lambda rec: r.core.obstacle["live_replanned"].get("transport") and r.core.pending is None)
    assert all(m.left_wheel_rad_s == m.right_wheel_rad_s == 0.0 for m in drives_since(r, k)[:-1])  # it stood until there was a way
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.end_reason == "complete"


def test_without_other_pallets_a_search_short_of_time_goes_on_too(monkeypatch):
    own = MissionCore._leg_payload  # noqa: SLF001
    monkeypatch.setattr(MissionCore, "_leg_payload",  # as with the truck's permission clearance
                        lambda self, *a, **k: {**(got := own(self, *a, **k)), "permit_kwargs": dict(got["kwargs"])})
    r, given = transport_cusp(), []

    def cut(pend):
        import time
        payload = r.jobs.submitted[-1][1]
        # the first search and the one with no clearance have no time limit; the one between has a share of the need's
        assert payload["kwargs"].get("deadline") is None and payload["tight_kwargs"].get("deadline") is None
        given.append(payload["permit_until"] - time.monotonic())
        return replace(no_path(pend), status="timeout")
    r.stop_answers = [cut] * 3
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert given[1] > 5 * given[0] and given[2] > 1.8 * given[1]
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert r.loop.session.results[-1]["stop_replans"][0]["search_limits_s"] == [op.DETOUR_S, 2 * op.DETOUR_S, 4 * op.DETOUR_S]


def test_a_blocked_return_short_of_time_is_asked_once_more_and_completes(beside):
    r, _ = blocked_return()
    r.stop_answers = [late, other_path]
    first_hold(r)
    run_until(r, lambda rec: r.stop_asked)
    assert r.core.stop_need is not None and rows(r)[0]["status"] == "asked"
    r.stop_hold_ticks = int(25.0 / 0.02)
    run_until(r, lambda rec: rows(r)[0]["status"] != "asked")
    assert rows(r)[0]["status"] == "success" and r.core.blocked_replans_used == 1
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_the_same_blocked_stand_gets_one_longer_try(beside):
    r, _ = blocked_return()
    r.stop_answers = [late] * 12
    first_hold(r)
    run_until(r, lambda rec: len(rows(r)) == 5 and rows(r)[-1]["status"] != "asked", limit=80000)
    assert [len(x["answers"]) for x in rows(r)] == [2, 1, 1, 1, 1]
    assert all(x["status"] == "timeout" and x["blocking_pallets"] == ["P-NEXT"] for x in rows(r))
    assert r.core.commands.status == "running"


def test_a_correction_in_the_second_try_is_asked_again_inside_it(beside, monkeypatch):
    r = transport_cusp()
    r.stop_answers = [late]
    run_until(r, lambda rec: r.core.stop_need is not None and r.core.stop_need.get("search_s"))
    r.stop_hold_ticks, drops = int(12.0 / 0.02), []
    orig = MissionCore._job_invalid  # noqa: SLF001

    def once(self, p, t, rear):
        if p.site == "stop_replan" and not drops:
            drops.append(t)
            return "correction"
        return orig(self, p, t, rear)
    monkeypatch.setattr(MissionCore, "_job_invalid", once)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert drops and (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_cancel_between_an_answer_and_the_next_ask_leaves_no_wait_behind():
    """In the second before a re-ask neither a job nor a grid need is out; the mission's end still clears the wait's
    start, which would put the next mission's first plan past its limit at once (Codex round 1)."""
    r = transport_cusp()
    r.stop_answers = [no_path] * 3
    run_until(r, lambda rec: r.core.stop_need is not None and r.core.stop_need["row"].get("answers"))
    assert r.core.pending is None and r.core.grid_need is None and r.core.grid_since is not None
    r.core.commands.terminate("cancelled", r.loop._t(r.now), "operator")  # noqa: SLF001
    for _ in range(50):
        r.tick()
    assert r.core.stop_need is None and r.core.grid_since is None and not r.core._wait_open()  # noqa: SLF001


def test_the_worker_tells_a_search_its_deadline_ended(beside, monkeypatch):
    """Codex round 2: one cut by the deadline may answer "no_path", and nothing in the plan says so."""
    import time

    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning import plan_worker

    r = transport_cusp()
    r.stop_answers = [no_path]
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    payload = r.jobs.submitted[-1][1]
    monkeypatch.setattr(pm, "plan_transport_leg", lambda *a, **k: no_path(None))
    assert "late" not in plan_worker._run("leg", payload)  # noqa: SLF001
    for kw in ("kwargs", "tight_kwargs"):
        payload[kw]["deadline"] = time.monotonic() - 0.1
    got = plan_worker._run("leg", payload)  # noqa: SLF001
    assert got["late"] is True
    r.jobs.answers[r.core.pending.job] = (True, got)
    run_until(r, lambda rec: r.core.stop_need is None or r.core.stop_need["row"].get("answers"))
    assert r.core.stop_need["search_s"] == op.DETOUR_S
