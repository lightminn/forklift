"""Something stands on the way to the pallet: a way round is searched after a second, as while carrying, and none found the
truck waits and looks again -- a person who only walks by ends nothing (lead 2026-12-25; before, a minute there ended the
approach and called the person)."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from forklift_core.live import real_run
from real_loop_rig import CuspPath
from test_real_loop_b_mission import run_until
from test_real_loop_c_mission import _to_check, c_rig, c_submitted
from test_real_loop_one_press import arrived_again, goes_in, pressed, put
from test_real_loop_one_press import press_rig as press_rig_


def held_rig(why="occupied", on=True, left_m=0.9, last_m=None, limit=0.0):
    """The approach of a joined start, held by the layer while ``block["on"]``; the replans' answers in ``block["ways"]``
    (None: the way asked for is there; else the status)."""
    r = press_rig_()
    r.core.options.real_blocked_replans = 5
    r.core.options.real_approach_blocked, r.core.options.known_approach_late_hold = on, True  # as the real run
    r.core.B_HOLD_M = 0.10  # its last stretch on the wheels alone, which only waits, short: the rig's way is 1 m
    end = float(r.plan.approach.poses[-1, 0])
    # ``last_m``: its last gear change this far from the end; ``limit``: what the layer allows while it holds
    r.plan.approach = CuspPath(0.0, -0.4, end, -1)
    if last_m is not None:  # to and fro once more there
        a, b = CuspPath(0.0, end - 0.05, end - last_m, 1), CuspPath(end - last_m, end, end - 0.1, 1)
        n = int(round(last_m / 0.02)) + 1
        for name in ("poses", "directions", "curvatures_inv_m"):
            setattr(a, name, np.concatenate((getattr(a, name), getattr(b, name)[1:n])))
        a.length_m += last_m
        r.plan.approach = a
    put(r)
    pressed(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.core.trackers["approach"].remaining_to_goal_m() < left_m,
              limit=8000)
    obstacle, block = r.core.obstacle, {"on": True, "why": why, "limit": limit}
    obstacle["dumps"] = 99
    obstacle.setdefault("dumped_phases", set()).add("approach")
    obstacle["layer"].limit = lambda *a, **k: (block["limit"], block["why"]) if block["on"] and r.core.ms.phase == "approach" \
        else (math.inf, "ok")
    return r, block


def sticky(r):
    """Its wheels stand under 5 cm/s, as the truck's."""
    advance, radius = r.mcu.advance, r.loop.kin.cfg.wheel_radius_m[0]

    def sticks(dt_us):
        asked = r.mcu.cmd
        if max(abs(v) for v in asked) * radius < 0.05:
            r.mcu.cmd = (0.0, 0.0)
        advance(dt_us)
        r.mcu.cmd = asked

    r.mcu.advance = sticks


def rows(r):
    return r.core.state.get("blocked_replans") or []


def seconds(r, s):
    until = r.now + int(s * 1e9)
    run_until(r, lambda: r.now >= until or r.loop.session.results, limit=20000)


def test_the_real_run_turns_it_on():
    assert real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)["real_approach_blocked"] is True


def test_a_way_round_is_searched_after_a_second_and_driven():
    r, block = held_rig()
    tracker = r.core.trackers["approach"]
    run_until(r, lambda: rows(r), limit=400)
    block["on"] = False  # the way found is clear of it
    run_until(r, lambda: r.core.trackers["approach"] is not tracker, limit=2000)
    assert (rows(r)[0]["phase"], rows(r)[0]["status"]) == ("approach", "success")
    assert arrived_again(r, 1) == ["approach_only_done"]  # the same mission
    assert goes_in(r, 2) == "complete"


def test_standing_on_there_it_asks_for_a_short_move_as_any_leg(monkeypatch):
    """Mocks lkrep4 and dm_rb, 2026-12-27: beside a pillar it asked for the same way every 30 s for 20 min."""
    r, block = held_rig()
    monkeypatch.setattr(r.core, "b_answer_refusal", lambda path: "no_path")
    asked = []
    for n in (1, 2, 3):
        run_until(r, lambda: len(rows(r)) == n and rows(r)[-1]["status"] != "asked", limit=20000)
        job, payload = r.jobs.submitted[-1][:2]
        assert job == "plan_approach"
        asked.append(payload.get("short"))
        if n == 2:
            r.core._shorts_made.append(("approach", tuple(rows(r)[-1]["odom"]), (1, 0, 0.4)))  # noqa: SLF001
    assert asked[0] is None and asked[1]["tried"] == [] and asked[2]["tried"] == [[1, 0, 0.4]]
    assert asked[1]["way"][0][-1] == pytest.approx(r.core.paths["approach"].poses[-1], abs=1e-6)


@pytest.mark.parametrize("narrow", [True, False])
def test_asked_again_there_in_a_narrow_aisle_the_least_clearance_comes_first(monkeypatch, narrow):
    r, block = held_rig()
    monkeypatch.setattr(r.core, "b_answer_refusal", lambda path: "no_path")
    monkeypatch.setattr(r.core, "_narrow_aisle", lambda: narrow)
    asked = []
    for n in (1, 2):
        run_until(r, lambda: len(rows(r)) == n and rows(r)[-1]["status"] != "asked", limit=20000)
        asked.append(bool(r.jobs.submitted[-1][1].get("least_first")))
    assert asked == [False, narrow]


def test_what_is_left_of_the_way_starts_from_this_pass_over_the_place_not_an_earlier_one(monkeypatch):
    """Codex: there and back over its own place, the arc already driven would be joined on again."""
    import numpy as np

    r, block = held_rig()
    monkeypatch.setattr(r.core, "b_answer_refusal", lambda path: "no_path")
    run_until(r, lambda: len(rows(r)) == 1 and rows(r)[-1]["status"] != "asked", limit=20000)
    core = r.core
    x = np.r_[np.linspace(0.0, 0.4, 21), np.linspace(0.38, -1.0, 70)]
    way = core.paths["approach"]
    core.paths["approach"] = type("P", (), {"poses": np.column_stack((x, 0 * x, 0 * x)), "curvatures_inv_m": 0 * x,
                                            "directions": np.where(np.arange(len(x)) < 21, 1, -1)})()
    tracker = core.trackers["approach"]
    monkeypatch.setattr(tracker, "progress_m", lambda: 0.8)
    payload = {"kwargs": {}}
    row = dict(rows(r)[-1])
    row["why"] = "unknown"
    core._ask_short({"phase": "approach", "row": row}, payload, (0.0, 0.0, 0.0), 10.0)  # noqa: SLF001
    left = payload["short"]["way"][0]
    core.paths["approach"] = way
    assert abs(left[0][0]) < 0.02 and (left[:, 0] < 0.03).all()


@pytest.mark.parametrize("why", ["occupied", "unknown"])
def test_no_way_it_waits_says_so_and_goes_on_when_it_is_clear(monkeypatch, why):
    r, block = held_rig(why)
    monkeypatch.setattr(r.core, "b_answer_refusal", lambda path: "no_path")
    seconds(r, 200.0)
    assert not r.loop.session.results and r.core.ms.phase == "approach"
    assert len(rows(r)) >= 5 and {x["status"] for x in rows(r)[:-1]} <= {"no_path", "timeout"}
    said = r.core.blocked_wait(r.loop._t(r.now))  # noqa: SLF001
    assert said["phase"] == "approach" and said["limit_s"] is None and said["since_s"] > 100 and said["why"] == why
    block["on"] = False
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_a_stand_that_long_is_no_lack_of_progress_afterwards(monkeypatch):
    """The clocks that watch for a truck getting nowhere do not count it."""
    r, block = held_rig()
    monkeypatch.setattr(r.core, "b_answer_refusal", lambda path: "no_path")
    seconds(r, 90.0)
    block["on"] = False
    seconds(r, 3.0)
    assert not r.loop.session.results or r.loop.session.results[0]["reason"] == "approach_only_done"


def test_a_mark_that_comes_and_goes_does_not_stop_the_clocks():
    """Codex round 1: only the ticks held are left out, not those between them."""
    r, block = held_rig()
    start, n = r.loop._t(r.now), 0  # noqa: SLF001
    for n in range(400):
        block["on"] = n % 40 == 0  # one tick in 0.8 s
        r.tick()
    t = r.loop._t(r.now)  # noqa: SLF001
    assert r.core.docking_elapsed(start, t) > 0.9 * (t - start)


def test_a_way_round_outside_the_area_drawn_is_taken_by_the_same_press():
    r, block = held_rig()
    tiny, sent = [0.0, 0.0, 0.01, 0.01, 0.0], r.loop.frozen.b  # the sweep check before each output reads its own copy
    assert sent is not r.core.b_request["b"]
    sent["preview_area"] = sent.get("preview_area") or list(sent["area"])
    r.core.b_request["b"]["area"], sent["area"] = list(tiny), list(tiny)
    tracker = r.core.trackers["approach"]
    run_until(r, lambda: rows(r), limit=400)
    block["on"] = False
    run_until(r, lambda: r.core.trackers["approach"] is not tracker or r.loop.session.results, limit=2000)
    assert rows(r)[0]["status"] == "success"
    assert arrived_again(r, 1) == ["approach_only_done"]  # and no check stops it outside the first area


def test_a_plain_b_keeps_to_the_area_the_person_confirmed():
    r, block = held_rig()
    r.core.b_request["b"].update(goes_on=False, area=[0.0, 0.0, 0.01, 0.01, 0.0])
    run_until(r, lambda: rows(r) and rows(r)[0]["status"] != "asked", limit=3000)
    assert rows(r)[0]["status"] == "b_outside_area"


def test_before_a_gear_change_of_the_last_stretch_another_way_is_searched():
    """docs/plans/2026-12-31-cusp-ends.md 5: a narrow aisle's last half metre has gear changes of its own. Held before one
    by a rack, the truck was only warned of (``obstacle_at_goal``) and stood there for the rest of its 25 minutes."""
    r, block = held_rig(left_m=0.45, last_m=0.2)
    assert r.core.slam["tracker"].mode == "holding"
    tracker = r.core.trackers["approach"]
    run_until(r, lambda: rows(r), limit=400)
    block["on"] = False
    run_until(r, lambda: r.core.trackers["approach"] is not tracker, limit=2000)
    assert (rows(r)[0]["phase"], rows(r)[0]["status"]) == ("approach", "success")
    assert arrived_again(r, 1) == ["approach_only_done"]


@pytest.mark.parametrize("limit", [0.02, 0.045])
def test_held_to_less_than_the_wheels_turn_at_is_held(limit):
    """The lead, 2026-12-31: the truck's wheels stand under 5 cm/s, and a start is asked at 0.85 of the limit. Nothing was
    cut, so nothing was counted, and it stood until the wheels' watch called a person."""
    r, block = held_rig(limit=limit)
    sticky(r)
    tracker = r.core.trackers["approach"]
    run_until(r, lambda: rows(r), limit=400)
    block["on"] = False
    run_until(r, lambda: r.core.trackers["approach"] is not tracker, limit=2000)
    assert (rows(r)[0]["phase"], rows(r)[0]["status"], rows(r)[0]["why"]) == ("approach", "success", "occupied")


def test_a_way_round_too_long_for_the_wheels_alone_begins_the_approach_anew():
    r, block = held_rig(left_m=0.45, last_m=0.2)
    tracker = r.core.slam["tracker"]
    tracker.hold_limit_m, tracker.hold_travel_m = 1.5, 1.45
    run_until(r, lambda: rows(r), limit=400)
    (row,), block["on"] = rows(r), False
    assert arrived_again(r, 1) == ["b_off_path"]
    assert row["status"] == "hold_too_short"
    tracker.hold_limit_m = 100.0
    assert arrived_again(r, 2) == ["b_off_path", "approach_only_done"]  # by the same press


def test_only_ways_that_end_elsewhere_begin_the_approach_anew():
    from test_real_loop_b_stop_replan import moved_end

    r, block = held_rig()
    r.stop_answers = [moved_end] * 40
    run_until(r, lambda: rows(r), limit=400)
    row = rows(r)[0]
    assert arrived_again(r, 1) == ["b_off_path"] and row["status"] == "approach_end_moved"


def test_a_plain_b_does_not_take_a_way_longer_than_its_hold():
    """Codex 2026-12-31: nothing begins it anew, and the hold's end ended it; with what stood there gone it goes on."""
    r, block = held_rig(left_m=0.45, last_m=0.2)
    r.core.b_request["b"]["goes_on"] = False
    tracker, way = r.core.slam["tracker"], r.core.trackers["approach"]
    tracker.hold_limit_m, tracker.hold_travel_m = 1.5, 1.45
    run_until(r, lambda: rows(r) and rows(r)[0]["status"] != "asked", limit=600)
    assert rows(r)[0]["status"] == "hold_too_short" and r.core.trackers["approach"] is way
    tracker.hold_limit_m, block["on"] = 100.0, False
    run_until(r, lambda: r.core.ms.phase != "approach" or r.loop.session.results, limit=6000)
    assert r.core.commands.end_reason != "hold_too_long"


@pytest.mark.parametrize("limit", [0.0, 0.02])
def test_a_long_stand_with_no_way_does_not_end_it(monkeypatch, limit):
    """Codex 2026-12-31: under a limit of 2 cm/s the wheels stand and are asked on, and the stop detector never says so: a
    minute of it counted as no progress and ended the approach."""
    r, block = held_rig(limit=limit)
    turns = r.mcu.advance
    sticky(r)
    monkeypatch.setattr(r.core, "b_answer_refusal", lambda path: "no_path")
    seconds(r, 100.0)
    assert not r.loop.session.results and r.core.commands.status == "running"
    block["on"], r.mcu.advance = False, turns  # (this rig's gear changes are crept to, as before 2026-12-31)
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_a_small_limit_and_none_by_turns_is_one_stand():
    """Codex 2026-12-31: 4 s at 2 cm/s and 0.2 s at none, the wheels standing all along: neither came to its own time."""
    r, block = held_rig(limit=0.02)
    sticky(r)
    for _ in range(3):
        block["limit"] = 0.02
        seconds(r, 4.0)
        block["limit"] = 0.0
        seconds(r, 0.2)
    assert rows(r)


def test_wheels_that_turn_now_and_then_under_a_small_limit_are_not_one_stand():
    """Beside a rack the truck creeps to a gear change in starts and stands: no search throws its way away."""
    r, block = held_rig(limit=0.02)
    turns = r.mcu.advance
    sticky(r)
    stands = r.mcu.advance
    for _ in range(4):
        r.mcu.advance = stands
        seconds(r, 3.0)
        r.mcu.advance = turns
        seconds(r, 0.08)
    assert not rows(r) and not r.loop.session.results


def test_on_the_last_stretch_it_waits_ten_seconds_before_it_searches():
    """The SLAM is held there and the pallet's stand is next: someone who goes by is waited out, a rack is not (2026-12-31)."""
    r, block = held_rig(left_m=0.4)
    assert r.core.slam["tracker"].mode == "holding"
    seconds(r, 9.0)
    assert rows(r) == [] and not r.loop.session.results
    tracker = r.core.trackers["approach"]
    run_until(r, lambda: rows(r), limit=200)
    block["on"] = False
    run_until(r, lambda: r.core.trackers["approach"] is not tracker, limit=2000)
    assert arrived_again(r, 1) == ["approach_only_done"]


def test_off_a_minute_there_ends_it_as_before():
    r, block = held_rig(on=False)
    seconds(r, 80.0)
    assert rows(r) == [] and any(
        w in r.loop.session.results[0]["reason"] for w in ("obstacle_no_progress", "Tracking timeout"))


def c_held(on):
    """C's own last straight, something standing on it before the insert."""
    r = c_rig(rig_kw={"real_layer": True, "core_options": {"real_approach_blocked": on, "real_transport_core": True}})
    c_submitted(r)
    _to_check(r)
    cx, cy, length, _, yaw = r.loop.frozen.c["region"]
    r.extra_boxes = ((cx - length / 2 * math.cos(yaw) + 0.03, cy, 0.02, 0.05),)
    return r


def test_the_last_straight_before_the_pallet_waits_too():
    """Codex round 1: a hold of five seconds there ended the job."""
    r = c_held(True)
    seconds(r, 30.0)
    assert r.core.ms.phase == "approach" and not r.loop.session.results, r.core.commands.end_reason
    r.extra_boxes = ()
    run_until(r, lambda: r.core.ms.phase != "approach" or r.loop.session.results, limit=6000)
    assert r.core.ms.phase == "insert", r.core.commands.end_reason


def test_slow_starts_while_something_is_in_the_way_do_not_end_the_wait():
    """The truck, 2026-12-28 (op3): it had stood 85 s before cells not seen when nine slow starts in 11 s, with no way made
    between them, gave the mission to a person as ``computer_too_slow``."""
    r, block = held_rig(why="unknown")
    seconds(r, 3.0)
    loop, ns = r.loop, r.now
    was = (r.core.commands.mission_id, r.core.ms.phase, loop.odom_travel, loop._slow_lift())  # noqa: SLF001
    for k in range(loop.SLOW_HOLDS_MAX):
        loop._slow_times.append(ns - k), loop._slow_at.__setitem__(ns - k, was)  # noqa: SLF001
    assert not loop._slow_stuck()  # noqa: SLF001
    r.core._blocked_since_s = None  # noqa: SLF001 -- the same with nothing in its way
    assert loop._slow_stuck()  # noqa: SLF001


def test_a_long_wait_costs_the_same_at_its_end(monkeypatch):
    """Late SLAM answers cut the stand into hundreds; each held tick asked for the working time of every one."""
    r, block = held_rig(why="unknown")
    seconds(r, 2.0)
    t = r.loop._t(r.now)  # noqa: SLF001
    r.core.blocked_stands = [[t - 700.0 + i, t - 699.5 + i] for i in range(600)]
    asked, was = [], r.core.commands.work_elapsed
    monkeypatch.setattr(r.core.commands, "work_elapsed", lambda *a, **kw: asked.append(1) or was(*a, **kw))
    r.tick(5)
    assert r.core.stands_blocked(r.loop._t(r.now)) and 0 < len(asked) < 5 * 60  # noqa: SLF001


@pytest.mark.parametrize("cells, side", [
    ([(1.2, 0.4), (1.25, 0.35)], "front_left"), ([(1.3, -0.4), (1.3, 0.4)], "front"), ([(-0.3, -0.35)], "rear_right"),
    ([], None)])
def test_the_page_is_told_which_side_holds_the_truck(cells, side):
    """The places the last hold names, seen from the truck in the installed map; without any nothing is said of a side."""
    r, _ = held_rig("unknown")
    loop, (x, y, yaw) = r.loop, (1.0, -2.0, 0.5)
    at = [(x + u * math.cos(yaw) - v * math.sin(yaw), y + u * math.sin(yaw) + v * math.cos(yaw)) for u, v in cells]
    loop._held_side = (9.8, "unknown", "rear")  # noqa: SLF001 -- of the hold before, whose side goes with it
    loop._note_held_side(10.0, "unknown", at, (x, y, yaw), 0.3)  # noqa: SLF001
    wait = {"phase": "approach", "since_s": 12.0, "limit_s": None, "why": "unknown"}
    assert loop._with_side(dict(wait), 10.5).get("side") == side  # noqa: SLF001
    assert "side" not in loop._with_side({**wait, "why": "occupied"}, 10.5)  # noqa: SLF001 -- another hold's
    assert "side" not in loop._with_side(dict(wait), 13.0) and loop._with_side(None, 10.5) is None  # noqa: SLF001


@pytest.mark.parametrize("corrected_m, side", [(0.0, "front_left"), (0.08, "front_left")])
def test_the_side_is_of_the_map_the_cells_are_of(corrected_m, side):
    """A correction of the position not in the map in use yet: the truck is asked for in that map (Codex 2026-12-30)."""
    r, _ = held_rig("unknown")
    body = SimpleNamespace(front_m=0.9, rear_m=0.3)
    r.loop.real_layer = SimpleNamespace(unloaded=body, as_installed=lambda p: (p[0], p[1] - corrected_m, p[2]))
    r.loop._layer_rear = (0.0, corrected_m, 0.0)  # noqa: SLF001
    r.core._held_xy = ("unknown", [(1.125, 0.175)])  # noqa: SLF001
    r.loop._held_side_tick(10.0)  # noqa: SLF001
    assert r.loop._held_side == (10.0, "unknown", side) and r.core._held_xy is None  # noqa: SLF001
    r.loop._held_side_tick(10.5)  # noqa: SLF001 -- nothing asked this tick: it stands as it was
    assert r.loop._held_side == (10.0, "unknown", side)  # noqa: SLF001


def answered(core, branch, **cells):
    core._limit_trace = {"questions": [{"answer": {"branch": branch, **cells}}], "decided_by": 0}  # noqa: SLF001


def test_the_core_names_the_places_of_every_stop_it_makes():
    """The stand for a path that stays occupied is the core's own, after the limit let it go; a thing on no map is stood
    before by its own rule; and not seen is a stop as occupied is (Codex 2026-12-30)."""
    r, _ = held_rig("unknown")
    core = r.core
    snap = SimpleNamespace(origin_x_m=-5.0, origin_y_m=-5.0, resolution_m=0.05)
    core.obstacle["layer"] = SimpleNamespace(permission=SimpleNamespace(snapshot=snap))
    core._note_occupied_cells(0.0, "occupied", SimpleNamespace(blocked_cells=((86, 94),)))  # noqa: SLF001
    assert core._held_xy == ("occupied", [pytest.approx([-0.675, -0.275])])  # noqa: SLF001
    assert core._occupied_cells["source"] == "path_blocked"  # noqa: SLF001
    answered(core, "path", path_cells=[[120, 100]], arc_cells=[[0, 0]])
    core._note_occupied_cells(0.0, "unknown", None)  # noqa: SLF001
    assert core._held_xy == ("unknown", [pytest.approx([1.025, 0.025])]) and core._occupied_cells is None  # noqa: SLF001
    answered(core, "path", path_cells=[[120, 100]], new_thing=[1.6, -0.4])
    core._note_occupied_cells(0.0, "occupied", None)  # noqa: SLF001
    assert core._held_xy == ("occupied", [[1.6, -0.4]])  # noqa: SLF001
    core._note_occupied_cells(0.1, "unknown", None)  # noqa: SLF001
    assert core._held_xy is None and core._occupied_cells is None  # noqa: SLF001


def test_the_side_is_told_while_it_stands():
    r, _ = held_rig("unknown")
    seconds(r, 15.0)
    status = r.loop.real_status(r.now)
    assert status["blocked_wait"]["why"] == "unknown"
