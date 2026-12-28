"""docs/plans/2026-12-29-drop-place-moves.md: with the pallet on the forks and no way into the drop, the console is told how
near the wall is and the nearest place that works, and one ``place`` of the drop there goes on with the same mission."""

import math

import numpy as np
import pytest
from real_loop_rig import PALLET, CuspPath, Path_, Rig
from test_real_loop_blocked_replan import blocked_return, now, other_path
from test_real_loop_stop_replan import no_path, run_until, transport_cusp
from test_real_placement import DROP, PID, placed, status

from forklift_core.planning.pallet_mission import PlanResult

MOVE = [0.0, -0.2]


class HeldWay(Path_):
    success = True  # as the worker's: the short move with what was left of the way joined to it


def refused(_rear):
    return PlanResult(False, "invalid_goal", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)


def press(r, pose, **fields):
    """The console's ``place`` of the drop, as the loop takes it: (why not, or None; the answer's fields)."""
    return r.loop.placement.request(r.loop, {"item": "drop", "id": DROP, "pose": pose, **fields})


def carrying(answer=refused, move=MOVE, slices=0):
    """The mission stands with its load, every way to the drop answered with ``answer`` until the drop is another one."""
    r = placed(Rig(frames=True, operator="confirm_all", full_transport=True, core_options={"real_transport_core": True}))
    r.start()
    r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": list(PALLET)})
    r.submit()
    r.tries, r.asks, r.was, whole = [], [], list(r.loop.placement.drop["pose"]), type(r).live_leg

    def leg(phase, rear, stop=False):
        if phase != "transport" or stop:
            return whole(r, phase, rear, stop)
        site, out = r.core._drop_scenario().destination, r.core.paths["withdraw"]  # noqa: SLF001
        if not isinstance(out, PlanResult):  # the rig's own is no plan
            r.core.paths["withdraw"] = PlanResult(True, "success", np.asarray(out.poses, float), out.directions, out.curvatures_inv_m,
                                                  out.length_m, 0)
        if [site.x_m, site.y_m] != pytest.approx(r.was[:2]):
            return whole(r, phase, rear, stop)
        ask = r.jobs.submitted[r.core.pending.job - 1][1].get("drop_moves")
        r.tries.append(ask is not None)
        r.asks.append(ask)
        r.answer_extras = [] if ask is None else [{"drop_move": move} if len(r.asks) - r.asks.index({}) > slices else
                                                  {"drop_more": {"next": len(r.asks), "no_way": []}}]
        return answer(rear)
    r.live_leg = leg
    return r


def test_a_drop_refused_twice_is_told_with_the_nearest_place_and_one_press_goes_on_there():
    r = carrying()
    run_until(r, lambda rec: len(r.tries) == 2)
    assert r.tries == [False, False] and "drop" not in (status(r)["live_search"] or {})
    run_until(r, lambda rec: r.core.drop_offer is not None)
    assert r.tries == [False, False, True]
    got = status(r)["live_search"]["drop"]
    to = [r.was[0], r.was[1] - 0.2, r.was[2]]
    assert got["move"] == MOVE and got["pose"] == pytest.approx(to)
    mid, rev = r.core.commands.mission_id, status(r)["placement"]["rev"]
    why, fields = press(r, got["pose"])
    assert why is None and fields["placement_rev"] == rev + 1
    assert status(r)["placement"]["drop"]["pose"] == pytest.approx(to)
    assert vars(r.core.targets.destinations[DROP]) == pytest.approx(dict(zip(("x_m", "y_m", "yaw_rad"), to)))
    run_until(r, lambda rec: r.core.commands.status not in r.loop.MISSION_ACTIVE)
    assert (r.core.commands.mission_id, r.core.commands.end_reason) == (mid, "complete")
    assert len(r.tries) == 3 or r.tries[3:] == [False]  # one asked before the press may still have been on its way
    assert [m["to"] for m in r.core.state["drop_moved"]] == [pytest.approx(to)]


def test_the_place_is_looked_for_again_after_ten_seconds_only():
    r = carrying()
    run_until(r, lambda rec: sum(r.tries) == 2)
    rows = [lp["time_s"] for lp in r.core.obstacle["live_plans"] if lp["phase"] == "transport"]
    first = r.tries.index(True)
    assert rows[-1] - rows[first] >= 9.0 and not any(r.tries[first + 1:-1])


def test_no_place_near_by_is_told_as_none_and_any_other_the_operator_picks_goes():
    r = carrying(move=None)
    run_until(r, lambda rec: r.core.drop_offer is not None)
    got = status(r)["live_search"]["drop"]
    assert got["move"] is None and got["pose"] is None
    assert press(r, [r.was[0], r.was[1] - 1.0, r.was[2]])[0] is None
    run_until(r, lambda rec: r.core.commands.status not in r.loop.MISSION_ACTIVE)
    assert r.core.commands.end_reason == "complete"


def test_a_way_shut_on_the_way_offers_no_place():
    r = carrying(answer=no_path)
    run_until(r, lambda rec: len(r.tries) == 5)
    assert not any(r.tries) and "drop" not in status(r)["live_search"]


@pytest.mark.parametrize("phase", ["approach", "transport", "return_home"])
def test_a_truck_on_its_way_takes_no_other_drop(phase):
    r = carrying()
    r.live_leg = lambda *a, **k: type(r).live_leg(r, *a, **k)  # every way there
    run_until(r, lambda rec: r.core.ms.phase == phase and r.core.obstacle.get("live_replanned", {}).get(phase, phase == "approach")
              and r.core.pending is None)
    assert press(r, [r.was[0], r.was[1] - 0.2, r.was[2]])[0] == "mission_active"
    assert status(r)["placement"]["drop"]["pose"] == pytest.approx(r.was)


@pytest.mark.parametrize("fields", [{"surface_m": 0.1}, {"pose": None}])
def test_only_another_place_on_the_floor_goes_in_a_mission(fields):
    r = carrying()
    run_until(r, lambda rec: r.core.drop_offer is not None)
    assert press(r, **{"pose": [r.was[0], r.was[1] - 0.2, r.was[2]], **fields})[0] == "mission_active"
    assert status(r)["placement"]["drop"]["pose"] == pytest.approx(r.was)


def test_the_search_goes_on_in_the_carrys_next_tries():
    r = carrying(slices=3)
    run_until(r, lambda rec: r.core.drop_offer is not None)
    assert r.tries == [False, False, True, True, True, True]
    assert r.asks[2:] == [{}, *({"so_far": {"next": n, "no_way": []}} for n in (3, 4, 5))]
    rows = [lp["time_s"] for lp in r.core.obstacle["live_plans"] if lp["phase"] == "transport"]
    assert max(b - a for a, b in zip(rows, rows[1:])) < 2.0  # the carry itself is asked as often as ever


def test_a_drop_moved_while_the_grid_is_waited_for_is_the_one_planned_to():
    """Codex 2026-12-29 P1: the request put off for the grid kept the drop of when it was asked."""
    r = carrying()
    run_until(r, lambda rec: r.core.drop_offer is not None)
    ready = r.core.hooks.grid_ready
    r.core.hooks.grid_ready = lambda *a: False
    run_until(r, lambda rec: r.core.grid_need is not None and r.core.grid_need.site == "live_leg")
    to, n = status(r)["live_search"]["drop"]["pose"], len(r.jobs.submitted)
    assert press(r, to)[0] is None
    r.core.hooks.grid_ready = ready
    run_until(r, lambda rec: any(p.get("kind") == "transport" for _, p in r.jobs.submitted[n:]))
    asked = [p for _, p in r.jobs.submitted[n:] if p.get("kind") == "transport"]
    site = asked[0]["args"][0].destination
    assert [site.x_m, site.y_m] == pytest.approx(to[:2])


def test_the_way_out_moves_along_with_the_drop():
    r = carrying()
    run_until(r, lambda rec: r.core.drop_offer is not None)
    was = r.core.paths["withdraw"].poses.copy()
    assert press(r, status(r)["live_search"]["drop"]["pose"])[0] is None
    assert r.core.paths["withdraw"].poses == pytest.approx(was + [0.0, -0.2, 0.0])


def test_a_stop_on_the_way_with_no_way_left_to_the_drop_asks_on_and_the_place_may_be_moved():
    """Scenario round 2, 2026-12-29: near the drop the truck stood off its path, the drop refused by then, and after ten seconds the
    mission ended with the pallet on the forks."""
    r = transport_cusp()
    r.stop_answers = [refused] * 40
    run_until(r, lambda rec: r.core.stop_need is not None)
    r.answer_live = r.live_leg
    r.live_leg = lambda phase, rear, stop=False: refused(rear) if phase == "transport" else r.answer_live(phase, rear, stop)
    run_until(r, lambda rec: r.core.stop_need is None)
    assert r.core.commands.status == "running" and r.core.drop_open()
    run_until(r, lambda rec: sum(lp["status"] == "invalid_goal" for lp in r.core.obstacle["live_plans"]) >= 3)
    assert r.core.commands.status == "running"
    assert r.core.state["stop_replans"][-1]["status"] == "leg_again"
    r.live_leg, r.stop_answers = r.answer_live, []
    run_until(r, lambda rec: r.core.commands.status not in r.loop.MISSION_ACTIVE)
    assert r.core.commands.end_reason == "complete"


@pytest.mark.parametrize("between, opens", [("short move", True), ("way", False), ("short move, then a way", False)])
def test_a_drop_refused_again_from_nearer_may_be_moved_after_the_second_time(between, opens):
    """Scenario round 3, 2026-12-29: a wall seen only from nearer shut the place the drop had been moved to, and the truck went back
    and on again for five minutes before it told. A way into the drop between two refusals starts the count again."""
    r, _ = blocked_return(phase="transport", where=lambda x: True, live_legs={
        "transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.0)})
    r.core.obstacle["layer"].limit = lambda *a, **k: (0.0, "occupied") if r.core.ms.phase == "transport" else (math.inf, "ok")
    refusal, due = r.core._blocked_refusal, r.core._blocked_due  # noqa: SLF001
    r.core._blocked_refusal = lambda: None if refusal() == "slam_hold" else refusal()  # noqa: SLF001

    def asked(*a):  # the rig's carry ends before the SLAM is let go; a real one is past that by here
        due(*a)
        if r.core.stop_need is not None:
            r.core.stop_need["held"] = True
    r.core._blocked_due = asked  # noqa: SLF001
    whole = r.live_leg
    run_until(r, lambda rec: r.core.obstacle.get("live_replanned", {}).get("transport"))
    r.stop_answers = [refused, other_path, refused] + [no_path] * 40
    r.answer_extras = [{"same_path": False}, {"same_path": False, **({"short_move": [-1, 0, 0.2]} if between != "way" else {})}]
    if between == "short move":  # the short move alone: the way it was held on is joined to it
        r.stop_answers[1] = lambda pend: HeldWay(float(pend.rear[0]), -0.03, -1, "held_way")
    r.live_leg = lambda phase, rear, stop=False: refused(rear) if phase == "transport" and not stop else whole(phase, rear, stop)
    said = r.core.state.setdefault("blocked_replans", [])
    run_until(r, lambda rec: len(said) >= 3 and said[2]["status"] != "asked")
    assert [q["status"] for q in said[:3]] == ["invalid_goal", "success", "invalid_goal"]
    assert r.core.drop_open() is opens and r.core.commands.status == "running"
    if opens:
        since = now(r)
        run_until(r, lambda rec: sum(lp["status"] == "invalid_goal" for lp in r.core.obstacle["live_plans"]) >= 2)
        assert now(r) - since < 5.0  # the two refusals after which a place is looked for
        run_until(r, lambda rec: now(r) - since > 12.0)
        assert len(said) == 3  # Codex: no replan from the old way beside the leg's own search -- after the place was moved it was one to the old


@pytest.mark.parametrize("on_m, again", [(0.0, True), (0.25, True), (0.4, False)])
def test_a_refusal_the_truck_has_driven_on_from_is_over(on_m, again):
    """Codex 2026-12-29: a person crosses the last straight, the truck goes on, and one more who passes nearer the drop is no second."""
    r = carrying()
    run_until(r, lambda rec: r.core.ms.phase == "transport")
    site = r.core._drop_scenario().destination  # noqa: SLF001
    r.core._drop_shut = (None, 0, 0.0)  # noqa: SLF001
    assert not r.core._drop_shut_again((site.x_m - 3.0, site.y_m, 0.0))  # noqa: SLF001
    assert r.core._drop_shut_again((site.x_m - 3.0 + on_m, site.y_m, 0.0)) is again  # noqa: SLF001
