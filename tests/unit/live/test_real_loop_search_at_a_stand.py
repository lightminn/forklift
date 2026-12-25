"""A way found at a stand is not searched for again and again because the SLAM's place changes (mock day 2026-12-26, sgS2):
on the way home the truck stood 175 s at a gear change. Its wheels did not turn, the answered place went between two values
31 mm apart twelve times -- 1 mm past the stand's width -- and every search that ran across one was dropped at its end."""

from real_loop_rig import CuspPath, Rig
from test_real_loop_stop_replan import ENDED, ON, run_until, stop_of

FLIP_M = 0.0313  # the two places' distance in that run


def transport_cusp():
    """As ``test_real_loop_stop_replan``'s, with the SLAM's answers."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True,
            core_options={**ON, "known_approach_late_hold": True})
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.12)}
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def at_the_search(hold_ticks=150):
    r = transport_cusp()
    r.stop_hold_ticks = hold_ticks
    run_until(r, lambda rec: stop_of(r) is not None)
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    return r


def test_the_record_says_when_a_search_was_asked_how_it_ended_and_why_it_was_thrown_away():
    r = at_the_search()
    tracker0 = r.core.trackers["transport"]
    r.slam.correction = (0.0, 0.10, 0.0)
    run_until(r, lambda rec: r.core.trackers["transport"] is not tracker0)
    rows = [e for e in r.events if e.get("t") == "plan_job" and e["site"] == "stop_replan"]
    assert [x["stage"] for x in rows] == ["asked", "ended", "asked", "ended"]
    first, last = rows[1], rows[3]
    assert rows[0]["job"] == first["job"] != last["job"]
    assert first["dropped"] == "correction" and first["finished_s"] - first["requested_s"] >= 2.9
    assert last["dropped"] is None and last["status"] == "success"
    assert rows[2]["requested_s"] >= first["finished_s"]
    assert not any(k in rows[0] for k in ("finished_s", "taken", "status"))


def test_each_search_is_told_once_over_the_adoption_of_the_first_plan():
    """Codex 2026-12-26: the adoption copies the list, and every row was told again."""
    r = at_the_search()
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    rows = [(e["stage"], e["job"]) for e in r.events if e.get("t") == "plan_job"]
    assert len(rows) == len(set(rows)) >= 6 and rows[0][0] == "asked"


def test_a_way_thrown_away_for_a_changed_place_goes_along_with_the_next_request_to_be_looked_at_only():
    """Whatever keeps changing the place, the truck does not stand for ever (lead 2026-12-26)."""
    r = at_the_search()
    tracker0, first = r.core.trackers["transport"], r.jobs.submitted[-1][1]
    assert "again" not in first
    found = []
    r.stop_answers = [lambda pend: found.append(r.live_leg(pend.phase, pend.rear, stop=True)) or found[-1]]
    r.slam.correction = (0.0, FLIP_M, 0.0)
    run_until(r, lambda rec: r.core.trackers["transport"] is not tracker0)
    asked = [p for name, p in r.jobs.submitted if name == "leg" and "again" in p]
    assert len(asked) == 1 and asked[0]["again"]["result"] is found[0]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert len([p for name, p in r.jobs.submitted if name == "leg" and "again" in p]) == 1  # no later leg was given it
