"""docs/plans/2026-12-29-drop-place-moves.md: with the pallet on the forks and no way into the drop, the console is told how
near the wall is and the nearest place that works, and one ``place`` of the drop there goes on with the same mission."""

import numpy as np
import pytest
from real_loop_rig import PALLET, Rig
from test_real_loop_stop_replan import no_path, run_until
from test_real_placement import DROP, PID, placed, status

from forklift_core.planning.pallet_mission import PlanResult

MOVE = [0.0, -0.2]


def refused(_rear):
    return PlanResult(False, "invalid_goal", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)


def press(r, pose, **fields):
    """The console's ``place`` of the drop, as the loop takes it: (why not, or None; the answer's fields)."""
    return r.loop.placement.request(r.loop, {"item": "drop", "id": DROP, "pose": pose, **fields})


def carrying(answer=refused, move=MOVE):
    """The mission stands with its load, every way to the drop answered with ``answer`` until the drop is another one."""
    r = placed(Rig(frames=True, operator="confirm_all", full_transport=True, core_options={"real_transport_core": True}))
    r.start()
    r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": list(PALLET)})
    r.submit()
    r.tries, r.was, whole = [], list(r.loop.placement.drop["pose"]), type(r).live_leg

    def leg(phase, rear, stop=False):
        if phase != "transport" or stop:
            return whole(r, phase, rear, stop)
        site = r.core._drop_scenario().destination  # noqa: SLF001
        if [site.x_m, site.y_m] != pytest.approx(r.was[:2]):
            return whole(r, phase, rear, stop)
        due = bool(r.jobs.submitted[r.core.pending.job - 1][1].get("drop_moves"))
        r.tries.append(due)
        r.answer_extras = [{"drop_move": move}] if due else []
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
