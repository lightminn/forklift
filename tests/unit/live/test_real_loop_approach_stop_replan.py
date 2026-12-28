"""The real truck's approach replanned after a held stop (docs/plans/2026-12-18-approach-stop-replan.md): an A
mission's approach that stops on a cusp before the D5 lead (the alignment straight and KNOWN_FRAME_LEAD_M) stands 5 s,
is warned and replanned from the measured pose to the same approach end, under the transport's counts; on the straight
or its lead, with the option off, or with an answer that moves the end or reverses inside the lead, it ends as before."""

import numpy as np
from real_loop_rig import CuspPath, Path_, Plan, Rig
from test_real_loop_stop_replan import ENDED, ON, run_until, warnings

APPROACH_ON = {**ON, "real_approach_stop_replan": True}


def approach_cusp(path, options=APPROACH_ON):
    """An S10 mission whose approach is ``path`` (the cusp sample yawed: a heading miss at the reversal)."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=options)
    plan = Plan()
    plan.approach = path
    r.plan = plan
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def backs_up_first():
    return CuspPath(0.0, -0.6, 2.0, -1, yaw_c=0.12)  # 0.6 m back, then 2.6 m forward: the cusp 2.6 m from the end


def test_an_approach_cusp_miss_before_the_lead_is_replanned_and_the_mission_completes():
    r = approach_cusp(backs_up_first())
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [p for p, _, _ in r.stop_asked] == ["approach"]
    rows = r.loop.session.results[-1]["stop_replans"]
    assert [(x["phase"], x["status"]) for x in rows] == [("approach", "success")]
    w = warnings(r, "cusp_off_tolerance")
    assert len(w) == 1 and w[0]["replan_asked"] is True and w[0]["phase"] == "approach"


def test_without_the_option_the_approach_miss_ends_the_mission_as_before():
    r = approach_cusp(backs_up_first(), options=ON)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert r.stop_asked == [] and not r.loop.session.results[-1].get("stop_replans")


def test_a_miss_inside_the_lead_ends_the_mission_as_before():
    # forward to 2.4, back to 2.0: the cusp 0.4 m from the end, inside alignment_straight_m + KNOWN_FRAME_LEAD_M
    r = approach_cusp(CuspPath(0.0, 2.4, 2.0, 1, yaw_c=0.12))
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert r.stop_asked == []


def moved_end(pend):
    return Path_(float(pend.rear[0]), 2.05, 1)  # the approach end 5 cm further on


def reverses_in_lead(pend):
    return CuspPath(float(pend.rear[0]), 2.3, 2.0, 1)  # forward past the end, then back into it: a reverse at the end


def test_an_answer_that_moves_the_approach_end_is_not_taken():
    r = approach_cusp(backs_up_first())
    r.stop_answers = [moved_end] * 40
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    # the need's limit, as a transport's (the same end: grid_wait_timeout:stop_replan)
    assert (r.core.commands.status, r.core.commands.end_reason) == (
        "cancelled", "real:exception:RealRequireFailed:grid_wait_timeout:stop_replan")
    rows = r.loop.session.results[-1]["stop_replans"]
    assert rows[0]["phase"] == "approach" and rows[0]["status"] == "timeout"
    assert {a["status"] for a in rows[0]["answers"]} == {"approach_end_moved"}
    assert float(r.core.paths["approach"].poses[-1][0]) == 2.0


def test_an_answer_that_reverses_inside_the_lead_is_not_taken():
    r = approach_cusp(backs_up_first())
    r.stop_answers = [reverses_in_lead] * 40
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.status == "cancelled"
    assert {a["status"] for a in r.loop.session.results[-1]["stop_replans"][0]["answers"]} == {
        "approach_reverse_in_lead"}


def test_the_real_core_options_open_the_approach_replan():
    from forklift_core.live import real_run

    opts = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)
    assert opts["real_approach_stop_replan"] is True
    assert real_run.REAL_REPLAN_PHASES == ("transport", "return_home")  # the monitor's own phases stay


def test_the_approach_counts_its_own_replans():
    # #1009's counts, kept per stage: the approach's charge neither uses nor is limited by the transport's
    r = approach_cusp(backs_up_first())
    run_until(r, lambda rec: any(p == "approach" for p, _, _ in r.stop_asked) and r.core.ms.phase == "insert")
    at = [(p, x, y) for p, x, y in r.core.stop_replans_at]
    assert [p for p, _, _ in at] == ["approach"]
    here = np.array([at[0][1], at[0][2], 0.0])
    assert r.core.stop_replans_left("approach", here)  # one of two at this place
    r.core.stop_replans_at.append(at[0])
    assert not r.core.stop_replans_left("approach", here)  # a third at the same place: no
    assert not r.core.stop_replans_left("approach", here + [0.30, 0.0, 0.0])  # 0.30 m: still the same place
    assert r.core.stop_replans_left("approach", here + [0.31, 0.0, 0.0])  # 0.31 m away: another place
    assert r.core.stop_replans_left("transport", here)  # the transport's two are its own
    r.core.stop_replans_at.extend([("approach", 10.0 * k, 0.0) for k in range(1, 5)])
    assert not r.core.stop_replans_left("approach", np.array([100.0, 0.0, 0.0]))  # six in the stage: no seventh


def test_a_cusp_no_progress_in_the_approach_as_ws1_30116_is_replanned(monkeypatch):
    # ws1 30116: the monitor stood leg 2's end out (no_progress, 4.3 cm / 0.058 rad), 5 s, then the mission ended
    from test_real_loop_stop_replan import inject

    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=APPROACH_ON)
    plan = Plan()
    plan.approach = CuspPath(0.0, -0.6, 2.0, -1)
    r.plan = plan
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    inject(r, monkeypatch, "no_progress", phase="approach",
           when=lambda r_: r_.core.trackers["approach"].remaining_to_goal_m() > 2.0
           and int(r_.core.trackers["approach"].leg_index) == 1)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [p for p, _, _ in r.stop_asked] == ["approach"]
    w = warnings(r, "cusp_off_tolerance")
    assert len(w) == 1 and w[0]["reason"] == "no_progress" and w[0]["replan_asked"] is True


def gate_at_the_cusp(mutate):
    """The A approach stopped on its cusp (2.6 m before its end), ``mutate`` applied to the core: whether the stop
    replan is open."""
    r = approach_cusp(CuspPath(0.0, -0.6, 2.0, -1))  # no miss: past the cusp, 2.6 m of forward leg ahead
    run_until(r, lambda rec: r.core.ms.phase == "approach" and int(r.core.trackers["approach"].leg_index) == 1)
    assert r.core.approach_replan_open()  # on the forward leg, before the lead
    mutate(r.core)
    return r.core.approach_replan_open()


def test_the_replan_is_closed_for_b_and_c_and_once_d5_has_begun():
    assert not gate_at_the_cusp(lambda c: setattr(c, "mission_kind", "B"))
    assert not gate_at_the_cusp(lambda c: setattr(c, "mission_kind", "C"))
    assert not gate_at_the_cusp(lambda c: c.pocket.__setitem__("first_frame_since", 1.0))
    assert not gate_at_the_cusp(lambda c: c.pocket.__setitem__("check", object()))
    assert not gate_at_the_cusp(lambda c: c.state.__setitem__("near_capture", {"status": "done"}))
    assert not gate_at_the_cusp(lambda c: c.state.__setitem__("near_capture", {"second": {"status": "pending"}}))
    assert not gate_at_the_cusp(lambda c: setattr(c.options, "real_approach_stop_replan", False))


def test_the_approachs_known_waits_are_no_stall_for_b_and_c_either():
    """UBAI 1174084: a B approach the loop itself held 1.6 s for slow ticks was called stuck the moment it went on."""
    r = approach_cusp(CuspPath(0.0, -0.6, 2.0, -1))
    run_until(r, lambda rec: r.core.ms.phase == "approach" and int(r.core.trackers["approach"].leg_index) == 1)
    monitor = r.core.hooks.cusp_monitor()
    for kind in ("A", "B", "C"):
        r.core.mission_kind = kind
        assert monitor._windowed("approach"), kind  # noqa: SLF001
    r.core.mission_kind = "A"
    r.core.pocket["first_frame_since"] = 1.0
    assert not monitor._windowed("approach")  # noqa: SLF001 -- A in its D5 lead, as before


def test_a_replanned_way_that_starts_backwards_is_shown_without_a_wait():
    # lead 2026-12-18: no new notice wait or confirmation (as transport / return); one line saying it starts in reverse
    r = approach_cusp(backs_up_first())
    r.stop_answers = [lambda pend: CuspPath(float(pend.rear[0]), float(pend.rear[0]) - 0.3, 2.0, -1)]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    w = warnings(r, "stop_replan_reverse")
    assert len(w) == 1 and w[0]["phase"] == "approach" and abs(w[0]["reverse_m"] - 0.3) < 0.02
    # no hold of its own: no wait opens in the 5 s after the install (the later ones are D5's and the lift's)
    at = w[0]["time_s"]
    assert not [x for x in r.loop.session.results[-1]["clock"]["waits"] if at + 1e-6 < x[0] < at + 5.0]


def test_a_replanned_way_that_starts_forward_shows_no_reverse_line():
    r = approach_cusp(backs_up_first())
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert warnings(r, "stop_replan_reverse") == []


def test_in_a_narrow_aisle_the_replanned_way_ends_with_the_straight_alone():
    """The block opposite stands where the first frame's lead would begin: asked there, every answer was invalid_goal
    (ws1 33635, 2026-12-27, an aisle of 1.98 m)."""
    from types import SimpleNamespace as NS

    from forklift_core.mission.core import MissionCore

    def line(narrow):
        core = NS(options=NS(planner_config=NS(spot_turns=narrow)), mission_kind="A", geometry=NS(alignment_straight_m=0.25),
                  KNOWN_FRAME_LEAD_M=MissionCore.KNOWN_FRAME_LEAD_M, LEAD_RETRY_MARGIN_M=0.01, paths={"approach": Path_(0.0, 2.0, 1)})
        core.approach_lead_m = lambda: MissionCore.approach_lead_m(core)
        begin, end = MissionCore.approach_line(core)
        return round(end.x_m - begin.x_m, 3)
    assert line(True) == 0.26 and line(False) == 0.46


def test_in_a_narrow_aisle_the_approach_goes_on_from_a_small_heading_miss_without_a_new_plan():
    """ws1 33646: 1.3-1.9 cm and 3.1-3.2 deg off at a gear change, planned again each time, and at the fifth ended after 12 min."""
    from forklift_core.live import real_run

    opts = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0, narrow_aisle=True)
    assert opts["real_stop_replans"] == 6
    r = approach_cusp(backs_up_first(), options={**APPROACH_ON, **{k: opts[k] for k in ("real_cusp_release_rad", "real_cusp_release_phases")}})
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete") and r.stop_asked == []
    rows = r.loop.session.results[-1]["cusp_releases"]
    assert [(x["phase"], x["decision"]) for x in rows] == [("approach", "released")]
    assert [w.get("continued") for w in warnings(r, "cusp_off_tolerance")] == [True]


def aisle_cusp():
    """The aisle's own options, whole: A's approach backs up first and misses the heading at its gear change by 0.06 rad and more."""
    from forklift_core.live import real_run

    opts = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0, narrow_aisle=True)
    keep = ("real_cusp_release_rad", "real_cusp_release_phases", "real_cusp_stand_release")
    return approach_cusp(backs_up_first(), options={**APPROACH_ON, **{k: opts[k] for k in keep}})


def test_in_a_narrow_aisle_the_next_leg_is_checked_before_it_goes_on_from_a_gear_change():
    """Lead 2026-12-28: the walls are nearer there, and it went on from 3 cm and 4 deg off without a look at the next leg."""
    r = aisle_cusp()
    seen = []
    run_until(r, lambda rec: getattr(r.core, "real_cusp_ready", None) is not None)
    free = r.core.obstacle["layer"].next_leg_blocked
    r.core.obstacle["layer"].next_leg_blocked = lambda way, **k: seen.append(len(way)) or free(way, **k)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete") and r.stop_asked == []
    rows = r.loop.session.results[-1]["cusp_releases"]
    assert [(x["phase"], x["decision"], x["why"]) for x in rows] == [("approach", "released", None)] and len(seen) == 1


def test_in_a_narrow_aisle_a_next_leg_that_meets_a_wall_is_drawn_anew_and_the_mission_goes_on():
    r = aisle_cusp()
    run_until(r, lambda rec: getattr(r.core, "real_cusp_ready", None) is not None)
    layer, free = r.core.obstacle["layer"], r.core.obstacle["layer"].next_leg_blocked
    layer.next_leg_blocked = lambda way, **k: "occupied"
    run_until(r, lambda rec: r.stop_asked)
    layer.next_leg_blocked = free
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    out = r.loop.session.results[-1]
    assert [(x["decision"], x["why"]) for x in out["cusp_releases"]][:1] == [("refused", "obstacle:occupied")]
    assert [(x["phase"], x["status"]) for x in out["stop_replans"]] == [("approach", "success")]


def test_in_a_narrow_aisle_the_first_frame_is_waited_for_past_the_last_gear_change():
    """Codex 2026-12-27: the last gear change 26-45 cm before the end lay inside the stand's 45 cm, which closed the replans there."""
    from types import SimpleNamespace as NS

    from forklift_core.mission.core import MissionCore

    def stands(narrow, leg_end_m):
        way = np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        tracker = NS(remaining_to_goal_m=lambda: 0.40, path_arrays=lambda: (way, None, None), leg_ahead=lambda: (np.array([[1.5, 0.0, 0.0], [leg_end_m, 0.0, 0.0]]), -1))
        core = NS(ms=NS(phase="approach"), pocket={}, slam={"stop_now": False}, hooks=NS(require=lambda ok, why: None), mission_kind="A",
                  options=NS(pocket_check=True, planner_config=NS(spot_turns=narrow)), operator_target=lambda: True,
                  trackers={"approach": tracker}, geometry=NS(alignment_straight_m=0.25), KNOWN_FRAME_LEAD_M=0.20, KNOWN_FRAME_WAIT_S=5.0,
                  commands=NS(work_elapsed=lambda a, b: b - a))
        MissionCore._known_first_frame(core, 1.0, (1.5, 0.0, 0.0), 0.1)  # noqa: SLF001
        return "first_frame_since" in core.pocket
    assert not stands(True, 1.7) and stands(True, 2.0)  # a gear change ahead; the last straight
    assert stands(False, 1.7)  # as it was
