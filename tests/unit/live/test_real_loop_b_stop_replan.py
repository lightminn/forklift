"""3b-1 (docs/design/2026-12-22-b-stop-replan-late-hold.md): a B approach off its path stands as one held stop, 5 s, and
is replanned from the measured pose to the same stand on the first request's inputs -- under the hold it started with,
inside the confirmed area alone; with the option off, an answer that moves the end or leaves the area, or before the
first DRIVE's proof it ends ``b_off_path`` as before."""

from dataclasses import replace

import numpy as np
import pytest
from real_loop_rig import Path_
from test_real_loop_b_mission import b_rig as b_rig_
from test_real_loop_b_mission import b_submitted, ended, run_until
from test_real_loop_stop_replan import ON

from forklift_core.planning.plan_worker import AISLE_LESS_M

B_ON = {**ON, "real_b_stop_replan": True}


def b_rig(options=B_ON):
    r = b_rig_(rig_kw={"core_options": options})
    r.events = []
    r.loop.events = r.events.append
    return r


def pushed_off(r, dy=0.15):
    """B under way, then its path moved ``dy`` beside the truck (as if the truck had slid off it)."""
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and "approach" in r.core.paths
              and r.loop._first_drive is not None and r.loop._first_drive["proven"])  # noqa: SLF001
    r.core.paths["approach"].poses[:, 1] += dy


def put_back(r, dy=0.15):
    r.core.paths["approach"].poses[:, 1] -= dy


def warned(r, kind):
    return [e for e in r.events if e.get("t") == "warning" and e.get("kind") == kind]


def test_b_off_its_path_stands_5_s_and_is_replanned_to_the_same_stand():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    tracker = r.core.trackers["approach"]
    put_back(r)  # the installed end where it was: the answer (the rig's straight to it) ends there
    assert r.core.slam["tracker"].mode == "holding"  # B holds from its start
    holds = len(r.core.slam["holds"])
    run_until(r, lambda: r.core.trackers.get("approach") is not tracker or ended(r))
    assert not ended(r)
    # asked and taken under the same hold (design 2.7): no release for it
    assert r.core.slam["tracker"].mode == "holding"
    assert not any(h.get("reason") == "stop_replan" for h in r.core.slam["holds"][holds:])
    assert [p for p, _, _ in r.stop_asked] == ["approach"]
    assert r.core.b_replanned
    rows = r.core.state["stop_replans"]
    assert [(x["phase"], x["reason"], x["status"]) for x in rows] == [("approach", "b_off_path", "success")]
    w = warned(r, "b_off_path")
    assert len(w) == 1 and w[0]["replan_asked"] is True
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")


def test_the_stop_waits_5_s_of_measured_stand_before_it_asks():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    t0 = r.now
    put_back(r)
    run_until(r, lambda: bool(r.stop_asked) or ended(r))
    assert (r.now - t0) / 1e9 >= r.loop.CUSP_STAND_S


def test_without_the_option_b_off_its_path_ends_at_once():
    r = b_rig(options=ON)
    pushed_off(r)
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "b_off_path")
    assert r.stop_asked == [] and r.loop._b_off_stop is None  # noqa: SLF001


def moved_end(pend):
    return Path_(float(pend.rear[0]), float(pend.rear[0]) + 0.5, 1)  # not the installed stand


def test_an_answer_that_moves_the_stand_is_not_taken_and_the_need_times_out():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)
    r.stop_answers = [moved_end] * 40
    run_until(r, lambda: ended(r))
    assert r.core.commands.status == "cancelled"
    assert "grid_wait_timeout:stop_replan" in r.core.commands.end_reason
    assert {a["status"] for a in r.loop.session.results[-1]["stop_replans"][0]["answers"]} == {"approach_end_moved"}
    assert not r.core.b_replanned


def test_an_answer_outside_the_confirmed_area_is_not_taken():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)

    def wide(pend):  # out 1.5 m to the side and back to the stand: the end kept, the way outside the area
        end = r.core.paths["approach"].poses[-1]
        x0 = float(pend.rear[0])
        xs = np.linspace(x0, float(end[0]), 60)
        p = Path_(x0, float(end[0]), 1)
        p.poses = np.column_stack((xs, 1.5 * np.sin(np.linspace(0, np.pi, 60)), np.zeros(60)))
        p.poses[-1] = end
        p.directions, p.curvatures_inv_m = np.ones(60, int), np.zeros(60)
        return p
    r.stop_answers = [wide] * 40
    run_until(r, lambda: ended(r))
    assert {a["status"] for a in r.loop.session.results[-1]["stop_replans"][0]["answers"]} == {"b_outside_area"}


def test_before_the_first_drives_proof_the_off_path_is_not_held():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    assert r.loop._first_drive["proven"] is False  # noqa: SLF001
    r.loop.book.on_state = lambda state, rx_ns: None  # no STATE names it in these ticks
    r.core.paths["approach"].poses[:, 1] += 0.15
    r.tick(3)
    assert r.loop._b_off_stop is None  # noqa: SLF001


def test_a_replanned_b_sweeps_inside_the_confirmed_area_alone(monkeypatch):
    from types import SimpleNamespace

    from forklift_core.planning import b_approach as ba

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)
    tracker = r.core.trackers["approach"]
    fz = r.loop.frozen
    area = list(fz.b["area"])
    # a preview's grown area far wider than the confirmed one (a B started on a confirmed preview)
    r.loop.frozen = type(fz)(**{**fz.__dict__, "b": {**fz.b, "preview_area": [area[0], area[1], 50.0, 50.0,
                                                                              area[4]]}})
    seen = []
    real = ba.b_sweep_refusal

    def spy(pose, fp, hull, area_, **kw):
        seen.append(float(area_.length_m))
        return real(pose, fp, hull, area_, **kw)
    monkeypatch.setattr(ba, "b_sweep_refusal", spy)
    booked = SimpleNamespace(speed_mps=0.0)
    r.loop._b_sweep_refusal(booked)  # noqa: SLF001
    run_until(r, lambda: r.core.trackers.get("approach") is not tracker or ended(r))
    assert r.core.b_replanned
    r.loop._b_sweep_refusal(booked)  # noqa: SLF001
    assert seen[0] == 50.0 and seen[-1] == float(area[2])


def test_the_gate_opens_for_b_only_with_the_option():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and "approach" in r.core.trackers)
    assert r.core.approach_replan_open() and r.core.b_replan_open()
    r.core.options.real_b_stop_replan = False
    assert not r.core.approach_replan_open()


def test_a_monitor_stop_during_the_off_path_stand_does_not_restart_it(monkeypatch):
    # Codex impl r1 P2-2: the first held stop is the one -- a no_progress declared while B stands off its path
    from test_real_loop_stop_replan import inject

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    t0 = r.now
    put_back(r)
    done = inject(r, monkeypatch, "no_progress", phase="approach", when=lambda r_: (r_.now - t0) > 2e9)
    run_until(r, lambda: bool(r.stop_asked) or ended(r))
    assert done, "the monitor's stop was not injected"
    assert (r.now - t0) / 1e9 < r.loop.CUSP_STAND_S + 1.0  # not 5 s again from the monitor's stop
    assert [x["reason"] for x in r.core.state["stop_replans"]] == ["b_off_path"]


def test_a_monitor_stop_holding_first_is_not_taken_over_by_the_off_path(monkeypatch):
    from test_real_loop_stop_replan import inject

    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.loop._first_drive is not None  # noqa: SLF001
              and r.loop._first_drive["proven"])  # noqa: SLF001
    done = inject(r, monkeypatch, "no_progress", phase="approach")
    run_until(r, lambda: bool(done))
    r.core.paths["approach"].poses[:, 1] += 0.15
    r.tick(3)
    assert r.loop._b_off_stop is None  # noqa: SLF001


def test_the_proof_taken_on_the_off_path_tick_holds_it(monkeypatch):
    # Codex impl r1 P2-1: the first DRIVE's proof is judged before the held stops -- proven on this very tick, the
    # off-path is held and replanned, not ended
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    seen = []
    real = r.loop._first_drive_end  # noqa: SLF001

    def end(now_ns):
        out = real(now_ns)
        if fd["proven"] and not seen:
            seen.append(now_ns)
            r.core.paths["approach"].poses[:, 1] += 0.15  # off on the tick the proof comes in
        return out
    monkeypatch.setattr(r.loop, "_first_drive_end", end)
    run_until(r, lambda: r.loop._b_off_stop is not None or ended(r))  # noqa: SLF001
    assert not ended(r) and r.loop._b_off_stop is not None  # noqa: SLF001


def test_a_monitor_stop_before_the_first_drives_proof_is_held_and_replanned(monkeypatch):
    from test_real_loop_stop_replan import inject

    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    r.loop._first_drive.update(proven=False, superseded=True, superseded_ns=r.now)  # noqa: SLF001
    inject(r, monkeypatch, "no_progress", phase="approach")
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    assert [p for p, _, _ in r.stop_asked] == ["approach"]


def test_a_b_answer_out_of_time_round_other_pallets_is_asked_once_more_longer():
    # Codex impl r1 P2-3: the worker's late answer opens the one longer try, as a transport's
    from forklift_core.planning import PlanResult

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)

    def late(pend):
        return PlanResult(False, "approach:timeout", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)
    r.stop_answers = [late]
    r.answer_extras = [{"late": True}]
    orig = r.core._stop_replan_submit  # noqa: SLF001

    def with_others(t, rear, sn):
        orig(t, rear, sn)
        if r.core.pending is not None:
            r.core.pending.ctx["others"] = True  # as with pallets seen beside the target
    r.core._stop_replan_submit = with_others  # noqa: SLF001
    run_until(r, lambda: len(r.stop_asked) >= 2 or ended(r))
    row = r.core.state["stop_replans"][0]
    assert row.get("second_try_s") is not None
    assert row["answers"][0]["status"] == "timeout"


def test_pallets_on_the_map_alone_give_the_b_replan_its_detour_share(monkeypatch):
    # Codex impl r2 P2-2: the map's other pallets (in the world, none seen beside) -- the budget and deadline all the same
    from types import SimpleNamespace

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)
    monkeypatch.setattr(r.core, "_stop_world",
                        lambda sc, left_s=10.0, long=False: SimpleNamespace(others=SimpleNamespace(budget_s=4.0)))
    run_until(r, lambda: bool(r.stop_asked) or ended(r))
    name, payload = next((n, p) for n, p in reversed(r.jobs.submitted) if n == "plan_approach")
    assert payload["kwargs"]["budget_s"] == r.core.STOP_DETOUR_S and "deadline" in payload["kwargs"]


@pytest.mark.parametrize("narrow", [False, True])
def test_the_way_from_a_stop_is_searched_as_far_as_the_first_one_was(narrow):
    """The mock's aisle of 2.50 m, 2026-12-29: the first plan was found by the last try of a mission that begins, the marks 5 cm
    nearer; every plan from the stop on that way was refused in 0.1 s, never having asked for it, and the truck stood. In a narrow
    aisle's own mode the marks are where the wall is: 2 cm nearer, not 5."""
    r = b_rig()
    if narrow:
        r.core.options.planner_config = replace(r.core.options.planner_config, spot_turns=True)
    pushed_off(r)
    run_until(r, lambda: bool(r.stop_asked) or ended(r))
    name, payload = next((n, p) for n, p in reversed(r.jobs.submitted) if n == "plan_approach")
    assert r.stop_asked and payload["begins"] == (AISLE_LESS_M if narrow else True)


@pytest.mark.parametrize("narrow", [False, True])
def test_off_its_way_in_a_narrow_aisle_what_is_left_of_it_is_asked_for_first(narrow):
    """docs/plans/2026-12-31-rejoin-the-way.md: from where the truck is on the way to the way's end; elsewhere as before."""
    r = b_rig()
    if narrow:
        r.core.options.planner_config = replace(r.core.options.planner_config, spot_turns=True)
    pushed_off(r)
    r.core.b_plan = {**(r.core.b_plan or {}), "straight_m": 0.3}
    run_until(r, lambda: bool(r.stop_asked) or ended(r))
    payload = next(p for n, p in reversed(r.jobs.submitted) if n == "plan_approach")
    assert ("rejoin" in payload) is narrow
    if narrow:
        *way, straight = payload["rejoin"]["way"]
        rear = payload["kwargs"]["start_rear"]
        assert np.hypot(way[0][0][0] - rear.x_m, way[0][0][1] - rear.y_m) < 0.5 and len(set(map(len, way))) == 1 and straight == 0.3
        core, at = r.core, (rear.x_m, rear.y_m, rear.yaw_rad)

        def asks(sn):
            core._ask_rejoin(sn, again := {}, at, 10.0)  # noqa: SLF001
            return "rejoin" in again
        sn = {"phase": "approach", "row": {}}
        assert asks(sn) and not asks(sn)  # once a stop: a second one of it has the time for the search (Codex q115)
        core._rejoins_made.append(("approach", tuple(sn["row"]["odom"])))  # noqa: SLF001
        assert not asks({"phase": "approach", "row": {}})  # joined there already and missed again: a whole search


def test_the_truck_plans_on_from_a_gear_change_missed_by_4_cm(monkeypatch):
    """The mock's aisle of 2.45 m, 2026-12-31: a B stood 3.7 and 4.0 cm off a gear change, over the 3 cm the next leg may start from,
    and each time the mission ended there, five minutes of searching for its first way with it."""
    from test_real_loop_stop_replan import inject

    from forklift_core.live import real_run

    truck = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0, narrow_aisle=True)
    r = b_rig({**ON, **{k: truck[k] for k in ("real_b_stop_replan", "real_cusp_stand_release", "real_stop_replans") if k in truck}})
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None and r.loop._first_drive["proven"])  # noqa: SLF001
    inject(r, monkeypatch, "no_progress", phase="approach")
    monkeypatch.setattr(r.core, "stand_release_open", lambda phase: False)  # over the 3 cm: the next leg does not start from there
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    assert [p for p, _, _ in r.stop_asked] == ["approach"]


def one_press(r):
    """The job given with the console's one press: it goes on by itself."""
    r.core.b_request["b"]["goes_on"] = True


def test_with_no_way_from_where_it_stands_the_one_press_job_looks_on_and_from_a_little_farther_too(monkeypatch):
    """HIL 2.45 m aisle, 2026-12-31: ten searches in ten seconds had no way from the same spot, and the job was at its end
    (docs/plans/2026-12-31-narrow-aisle-approach.md)."""
    from forklift_core.planning import PlanResult

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    one_press(r)
    put_back(r)

    def none(pend):
        return PlanResult(False, "approach:no_path", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)
    r.stop_answers = [none] * 400
    asked_at, submit = [], r.jobs.submit

    def seen(name, payload):
        if name == "plan_approach":
            asked_at.append((r.now / 1e9, "short" in payload))
        return submit(name, payload)
    r.jobs.submit = seen
    start = r.now
    run_until(r, lambda: ended(r) or r.now - start > 90e9, limit=40000)
    assert not ended(r), r.core.commands.end_reason
    late = [a for a in asked_at if a[0] - asked_at[0][0] > r.core.GRID_WAIT_S + 1.0]
    assert late and all(short for _, short in late) and not asked_at[0][1]
    assert all(b[0] - a[0] > 5.0 for a, b in zip(late, late[1:], strict=False))  # no longer one a second
    wait_ = r.loop.real_status(r.now)["plan_wait"]
    assert wait_["since_s"] > 60.0 and wait_["tries"] >= 3  # from when it stopped, not from the last round
    # the page offers the round in a narrow aisle alone, and the mission goes on
    assert r.loop.real_status(r.now)["approach_again"] is None and r.core.approach_searches >= 4
    r.core._narrow_aisle = lambda: True  # noqa: SLF001
    assert r.loop.real_status(r.now)["approach_again"] == {"n": r.core.approach_searches}
    assert warned(r, "stop_replan_goes_on")
    r.stop_answers = []
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    assert r.core.approach_searches == 0 and r.loop.real_status(r.now)["approach_again"] is None


@pytest.mark.parametrize("why", ["hold_too_short", "approach_end_moved", "back_to_the_camera"])
def test_with_no_way_on_the_same_press_begins_the_approach_anew_from_there(why):
    """Codex 2026-12-31: a new way longer than the hold is good for, or only ones that end elsewhere: no end of the job. Run to
    the next approach's own end: the stop has to be the press's, or nothing is armed again."""
    from test_real_loop_one_press import arrived_again, press_rig, pressed, put

    r = press_rig(rig_kw={"core_options": {**B_ON, "real_c_relook": True}})
    put(r)
    pressed(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and "approach" in r.core.paths
              and r.loop._first_drive is not None and r.loop._first_drive["proven"])  # noqa: SLF001
    r.core.paths["approach"].poses[:, 1] += 0.15
    if why == "back_to_the_camera":
        r.core.b_plan = {**(r.core.b_plan or {}), "back_off": {"reads": True}}
    else:
        run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
        r.core.paths["approach"].poses[:, 1] -= 0.15
    if why == "hold_too_short":
        tracker = r.core.slam["tracker"]
        tracker.hold_limit_m, tracker.hold_travel_m = 1.5, 1.45
    elif why == "approach_end_moved":
        r.stop_answers = [moved_end] * 40
    assert arrived_again(r, 1) == ["b_off_path"]
    asked = r.core.approach_searches  # the same press's: its searches are counted on
    assert (asked >= 1) == (why != "back_to_the_camera")  # there none was searched for
    if why == "hold_too_short":
        tracker.hold_limit_m = 100.0
    elif why == "back_to_the_camera":
        r.core.paths["approach"].poses[:, 1] -= 0.15  # the rig's one way
    assert arrived_again(r, 2) == ["b_off_path", "approach_only_done"]
    assert r.core.approach_searches == 0


def test_the_short_moves_share_stays_with_other_pallets_on_the_map(monkeypatch):
    """Codex 2026-12-31: the deadline for the ways round other pallets took the short moves' time as well."""
    import time as time_
    from types import SimpleNamespace

    from forklift_core.planning import PlanResult

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    one_press(r)
    put_back(r)
    monkeypatch.setattr(r.core, "_stop_world",
                        lambda sc, left_s=10.0, long=False: SimpleNamespace(others=SimpleNamespace(budget_s=4.0)))
    r.stop_answers = [lambda pend: PlanResult(False, "approach:no_path", np.empty((0, 3)), np.empty(0, dtype=np.int8),
                                              np.empty(0), 0.0, 0)] * 400
    r.answer_extras = [{"short_looked": [[1, 0, 0.4]]}] * 400
    seen, submit = [], r.jobs.submit

    def spy(name, payload):
        if name == "plan_approach" and "short" in payload:
            now = time_.monotonic()
            seen.append((payload["kwargs"]["deadline"] - now, payload["short"]["until"] - now, payload["short"]["looked"]))
        return submit(name, payload)
    r.jobs.submit = spy
    run_until(r, lambda: len(seen) >= 2 or ended(r), limit=20000)
    assert not ended(r) and all(own < 0.55 * whole for own, whole, _ in seen)
    assert [looked for *_, looked in seen] == [[[1, 0, 0.4]], [[1, 0, 0.4]]] or seen[1][2] == [[1, 0, 0.4]]


def test_in_a_narrow_aisle_the_stop_asks_the_aisles_own_searches_first_and_the_long_ones_later(monkeypatch):
    """HIL 2.35 m, 2026-12-31: 303 s each for two stops on the way, where the preparation had found its way in 78 s."""
    from forklift_core.planning import PlanResult

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    one_press(r)
    put_back(r)
    ask = r.core._b_approach_payload  # noqa: SLF001

    def narrow(*a, **kw):
        out = ask(*a, **kw)
        return {**out, "args": (*out["args"][:-1], replace(out["args"][-1], spot_turns=True))}
    r.core._b_approach_payload = narrow  # noqa: SLF001
    r.stop_answers = [lambda pend: PlanResult(False, "approach:ladder_stopped", np.empty((0, 3)), np.empty(0, dtype=np.int8),
                                              np.empty(0), 0.0, 0)] * 400
    steps, submit = [], r.jobs.submit

    def spy(name, payload):
        if name == "plan_approach":
            steps.append(payload["args"][-1].ladder_steps)
        return submit(name, payload)
    r.jobs.submit = spy
    run_until(r, lambda: None in steps or ended(r), limit=40000)
    assert not ended(r) and set(steps[:-1]) == {0} and r.core.stop_need["again"] == 3
