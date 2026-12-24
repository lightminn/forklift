"""The survey build's reading and choosing (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 1-4, 2.3-6; PR-C2a) on
synthetic survey records (TEST ONLY, ``tests/fixtures/survey/make_survey.py``): a straight drive from the start mark
out to three marks and back, its STATEs made from the wheel counts of that drive."""

from __future__ import annotations

import math
import sys
from itertools import pairwise
from pathlib import Path

import pytest

from forklift_core.live import survey_build as sb

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "survey"))
import make_survey as ms  # noqa: E402

ORIGIN = (1.0, 2.0, 0.0)  # the site start (rear axle) the build places the main record on
REAR = 0.34


@pytest.fixture(scope="module")
def env():
    v = ms.vehicle()
    return {"vehicle": v, "params": ms.encoder_params(v), "lidar_cfg": ms.mr.lidar_config()}


def _inputs(env, paths, **kw):
    return sb.SurveyInputs(paths, vehicle=env["vehicle"], params=env["params"], lidar_cfg=env["lidar_cfg"],
                           origin_rear=ORIGIN, rear_offset_m=REAR, **kw)


def _run(env, paths, **kw):
    inp = _inputs(env, paths, **kw)
    sends = list(inp.sends())
    return inp, sends


def _roles(sends, role):
    return [s for s in sends if role in s.roles]


def test_a_clean_drive_sends_the_start_up_the_marks_and_the_end_last(tmp_path, env):
    rec = ms.write_survey(tmp_path / "survey.jsonl", scan_lead_s=1.5)  # past the feed's 9 establishing frames
    inp, sends = _run(env, [rec["path"]])
    assert inp.problems == []
    assert inp.counts["scan_before_start"] >= 2  # recorded before the button: no survey
    assert [s.roles[0] for s in sends[:5]] == ["startup"] * 5 and "start" in sends[0].roles
    assert [s.expect_pose for s in sends[:5]] == [True, False, False, False, True]  # slam_toolbox keeps 1 and 5
    for k, x in ((1, 1.5), (2, 3.0), (3, 2.0)):
        (m,) = _roles(sends, f"mark_{k}")
        assert m.candidate.rear == pytest.approx((ORIGIN[0] + x, ORIGIN[1], 0.0), abs=2e-3)
        assert inp.plans[0].marks[k].holds(m.candidate.stamp_ns)
    (end,) = _roles(sends, "end")
    assert end is sends[-1] and end.candidate.rear == pytest.approx(ORIGIN, abs=2e-3)
    assert [s.scan.scan_id for s in sends] == list(range(1, len(sends) + 1))
    stamps = [s.candidate.stamp_ns for s in sends]
    assert all(b > a for a, b in pairwise(stamps))
    # the gate between: 6 m driven, a keyframe about every 0.447 m (a forced mark node restarts the count)
    assert len(_roles(sends, "keyframe")) >= 10
    base = sends[0].candidate.base
    assert base == pytest.approx((ORIGIN[0] + REAR, ORIGIN[1], 0.0), abs=1e-9)  # base_link ahead of the rear axle
    assert inp.counts["measured"] > 0 and inp.counts.get("diagnostic", 0) == 0
    assert inp.plans[0].end_pose == pytest.approx(ORIGIN, abs=2e-3)


def test_the_supplement_is_placed_on_the_main_records_end(tmp_path, env):
    """Plan 2.3-6: ``O_main_end o O_sup_start^-1 o O_sup(t)`` -- the main drive stopped 0.05 m short of the start mark,
    the supplement's odometry starts from there, not from the site start."""
    legs = [*ms.LEGS[:-2], (7.8, -0.25), (5.0, 0.0)]
    main = ms.write_survey(tmp_path / "survey.jsonl", legs=legs, buttons={"survey_end": 36.8})
    sup_legs = [(3.0, 0.0), (4.0, 0.25), (3.0, 0.0), (4.0, -0.25), (5.0, 0.0)]
    sup = ms.write_survey(tmp_path / "survey_sup1.jsonl", legs=sup_legs, supplement=True,
                          t0_ns=ms.T0 + 60 * 10**9, buttons={"survey_end": 16.0})
    inp, sends = _run(env, [main["path"], sup["path"]])
    assert inp.problems == []
    end_main = inp.plans[0].end_pose
    assert end_main == pytest.approx((ORIGIN[0] + 0.05, ORIGIN[1], 0.0), abs=2e-3)
    sup_sends = [s for s in sends if s.candidate.n == 1]
    assert sup_sends[0].roles == ("start",) and sup_sends[0].candidate.rear == pytest.approx(end_main, abs=2e-3)
    assert not [s for s in sup_sends if any(r.startswith("mark") for r in s.roles)]
    assert "end" in sends[-1].roles and sends[-1].candidate.n == 1
    assert sends[-1].candidate.rear == pytest.approx(end_main, abs=2e-3)
    assert _roles([s for s in sends if s.candidate.n == 0], "end")  # the main's end node too
    stamps = [s.candidate.stamp_ns for s in sends]
    assert all(b > a for a, b in pairwise(stamps))


def test_send_all_takes_every_supplement_scan_it_names(tmp_path, env):
    main = ms.write_survey(tmp_path / "survey.jsonl")
    sup = ms.write_survey(tmp_path / "survey_sup1.jsonl", legs=[(3.0, 0.0), (4.0, 0.25), (5.0, 0.0)], supplement=True,
                          t0_ns=ms.T0 + 60 * 10**9, buttons={"survey_end": 9.0})
    _, plain = _run(env, [main["path"], sup["path"]])
    _, every = _run(env, [main["path"], sup["path"]], send_all=lambda c: True)
    n_plain = sum(1 for s in plain if s.candidate.n == 1)
    n_every = [s for s in every if s.candidate.n == 1]
    assert len(n_every) > n_plain and "send_all" in {r for s in n_every for r in s.roles}
    assert [s.candidate.stamp_ns for s in every if s.candidate.n == 0] == \
        [s.candidate.stamp_ns for s in plain if s.candidate.n == 0]


def test_a_start_that_moved_is_reported(tmp_path, env):
    """Plan 2.1: the odometry must not move for 2 s after [survey start] (``start_moved``); the start-up scans then
    fall outside the still, and open the map all the same (keep-going audit B1)."""
    rec = ms.write_survey(tmp_path / "survey.jsonl", legs=[(1.0, 0.0), (2.0, 0.3), *ms.LEGS[1:]],
                          buttons={k: None for k in ("mark_1", "mark_2", "mark_3")} | {"survey_end": 36.0})
    inp, sends = _run(env, [rec["path"]])
    assert (0, "start_moved") in inp.problems and (0, "startup_not_still") in inp.problems
    first = _roles(sends, "startup")
    assert len(first) == 5 and len(_roles(sends, "start")) == 1 and len(sends) > 15 and _roles(sends, "end")
    assert first[0].candidate.stamp_ns == next(iter(inp.candidates())).stamp_ns  # the first there is: the map's start node


@pytest.mark.parametrize("silent_s", [0.3, 1.0, 5.0])
def test_a_silence_of_the_states_at_the_start_still_leaves_a_map(tmp_path, env, silent_s):
    """Keep-going audit B1: a STATE gap inside the first 2 s (``start_unmeasured``) left no start still, no scan was
    taken and the whole survey had no map."""
    import json

    rec = ms.write_survey(tmp_path / "survey.jsonl")
    lo = ms.T0 + int(0.8e9)  # the button at 0.5 s
    rows = [json.loads(x) for x in rec["path"].read_text().splitlines()]
    rows = [r for r in rows if not (r.get("t") == "state" and lo <= int(r["read_ns"]) < lo + int(silent_s * 1e9))]
    rec["path"].write_text("".join(json.dumps(r) + "\n" for r in rows))
    inp, sends = _run(env, [rec["path"]])
    assert {why for _, why in inp.problems} & {"start_unmeasured", "startup_not_still"}, inp.problems
    assert len(_roles(sends, "startup")) == 5 and len(_roles(sends, "start")) == 1 and _roles(sends, "end")
    assert len(sends) > 15 and all(_roles(sends, f"mark_{k}") for k in (1, 2, 3))


def test_a_break_inside_the_window_is_odometry_break(tmp_path, env):
    """Plan 2.2-3: an encoder cut while surveying -- the map is not stitched across it; the scans over it are
    dropped."""
    from forklift_core.mcu_link.messages import FaultFlag

    def cut(k, t, row):
        if 12.0 <= t < 12.05:
            row["fault_flags"] = [FaultFlag.ENCODER_GAP.name]
        return row

    rec = ms.write_survey(tmp_path / "survey.jsonl", state_edit=cut)
    inp, _sends = _run(env, [rec["path"]])
    assert (0, "odometry_break") in inp.problems
    assert inp.tracks[0].breaks and inp.counts["odom_broken"] >= 1


def test_another_connection_inside_the_window_is_a_break(tmp_path, env):
    def reconnect(k, t, row):
        row["conn"] = 1 if t < 20.0 else 2
        return row

    rec = ms.write_survey(tmp_path / "survey.jsonl", state_edit=reconnect)
    inp = _inputs(env, [rec["path"]])
    assert (0, "odometry_break") in inp.problems
    assert inp.tracks[0].breaks[0][1] == "new_connection"


@pytest.mark.parametrize("over, why", [
    (dict(buttons={"survey_end": 32.0}), "end_not_still"),  # pressed while driving back
    (dict(after_end=False), "end_unmeasured"),  # no STATE measured after the button
    (dict(state_edit="cut_after"), "end_break"),  # the evidence STATE carries an encoder cut
])
def test_an_end_that_is_not_still_blocks_only_the_supplement(tmp_path, env, over, why):
    """Plan 2.1/2.2-4: the end still runs to the button and through the first STATE measured after it."""
    from forklift_core.mcu_link.messages import FaultFlag

    if over.get("state_edit") == "cut_after":
        def cut(k, t, row):
            if row.get("after_end"):
                row["fault_flags"] = [FaultFlag.ENCODER_GAP.name]
            return row
        over = {"state_edit": cut}
    rec = ms.write_survey(tmp_path / "survey.jsonl", **over)
    inp, sends = _run(env, [rec["path"]])
    assert [p for p in inp.problems if p[1] != "startup_not_still"] == [(0, why)]
    assert why in sb.END_PROBLEMS and inp.plans[0].end is None and not _roles(sends, "end")
    sup = ms.write_survey(tmp_path / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9)
    inp = _inputs(env, [rec["path"], sup["path"]])
    assert (1, "supplement_unjoinable") in inp.problems and len(inp.tracks) == 1


def test_a_mark_pressed_far_from_any_still_is_not_still(tmp_path, env):
    rec = ms.write_survey(tmp_path / "survey.jsonl", legs=[(3.0, 0.0), (15.0, 0.2), (5.0, 0.0)],
                          buttons={"mark_1": 10.0, "mark_2": None, "mark_3": None, "survey_end": 20.0})
    inp = _inputs(env, [rec["path"]])
    assert (0, "mark_1_not_still") in inp.problems and 1 not in inp.plans[0].marks


def test_two_marks_in_one_still_are_refused(tmp_path, env):
    rec = ms.write_survey(tmp_path / "survey.jsonl", buttons={"mark_2": 10.0})
    inp = _inputs(env, [rec["path"]])
    assert (0, "marks_share_a_still") in inp.problems


def test_a_late_mark_press_still_finds_its_still(tmp_path, env):
    """Plan 2.2-4: the still within 5 s of the button -- pressed 2 s after driving off, the stop before is found."""
    rec = ms.write_survey(tmp_path / "survey.jsonl", buttons={"mark_1": 13.0})
    inp = _inputs(env, [rec["path"]])
    s = inp.plans[0].marks[1]
    assert inp.problems == [] and s.pose[0] == pytest.approx(1.5, abs=2e-3)


def test_the_still_runs():
    p = [(0.0, (0, 0, 0), True), (0.5, (0.005, 0, 0), True), (1.0, (0.02, 0, 0), True), (1.5, (0.02, 0, 0), False),
         (2.0, (0.02, 0, math.radians(0.4)), True), (2.5, (0.02, 0, math.radians(0.6)), True)]
    assert sb.still_runs(p, max_gap_s=0.5) == [(0, 1), (2, 2), (3, 4), (5, 5)]
    # a receipt gap past the bound is unmeasured time: it starts the next run (Codex C2a re-review 2 P2)
    assert sb.still_runs(p[:2], max_gap_s=0.4) == [(0, 0), (1, 1)]


def test_a_start_still_not_measured_for_two_seconds_is_not_a_start(tmp_path, env):
    """Codex C2a review P2: the 2 s after [survey start] must be measured to their end -- a record that ended 0.8 s
    after its start has no start still (and no scan is both its start and its end node)."""
    rec = ms.write_survey(tmp_path / "survey.jsonl", legs=[(5.0, 0.0)],
                          buttons={"mark_1": None, "mark_2": None, "mark_3": None, "survey_end": 1.3})
    inp, sends = _run(env, [rec["path"]])
    assert (0, "start_unmeasured") in inp.problems and inp.plans[0].start is None
    assert not [s for s in sends if "start" in s.roles and "end" in s.roles]


def test_an_encoder_cut_on_the_windows_first_state_is_a_break(tmp_path, env):
    """Codex C2a review P2: ``RealOdometry`` reports a cut on a boot's first sample too."""
    from forklift_core.mcu_link.messages import FaultFlag

    def cut(k, t, row):
        if k == 0:
            row["fault_flags"] = [FaultFlag.ENCODER_GAP.name]
        return row

    rec = ms.write_survey(tmp_path / "survey.jsonl", buttons={"survey_start": 0.0}, state_edit=cut)
    inp = _inputs(env, [rec["path"]])
    assert (0, "odometry_break") in inp.problems
    assert inp.tracks[0].breaks[0] == (ms.T0, "odometry_encoder_continuity")


def test_no_supplement_scan_goes_before_the_main_records_end_node(tmp_path, env):
    """Codex C2a review P2 (plan 2.2-4, 2.3-6): the main record has an end still but the lidar was quiet through it --
    no end node, so nothing of the supplement is sent (it is placed on that node)."""
    import json

    main = ms.write_survey(tmp_path / "survey.jsonl")
    lo, hi = ms.T0 + 31 * 10**9, ms.T0 + 38 * 10**9
    rows = [json.loads(x) for x in main["path"].read_text().splitlines()]
    rows = [r for r in rows if not (r.get("t") == "survey_scan" and lo <= r["host_recv_ns"] <= hi)]
    main["path"].write_text("".join(json.dumps(r) + "\n" for r in rows))
    sup = ms.write_survey(tmp_path / "survey_sup1.jsonl", legs=[(3.0, 0.0), (4.0, 0.25), (5.0, 0.0)], supplement=True,
                          t0_ns=ms.T0 + 60 * 10**9, buttons={"survey_end": 9.0})
    inp, sends = _run(env, [main["path"], sup["path"]])
    assert inp.plans[0].end is not None and not _roles(sends, "end")
    assert not [s for s in sends if s.candidate.n == 1]
    assert (0, "end_no_scan") in inp.problems and (1, "supplement_unjoinable") in inp.problems
    assert inp.counts["supplement_without_main_end"] > 0


def test_the_choice_is_the_same_when_run_again(tmp_path, env):
    """Codex C2a review P2: ``sends()`` keeps nothing from an earlier run (the forced nodes, the problems, the
    counts)."""
    main = ms.write_survey(tmp_path / "survey.jsonl", scan_lead_s=1.5)
    inp = _inputs(env, [main["path"]])
    a = [(s.roles, s.candidate.stamp_ns) for s in inp.sends()]
    pa, ca = list(inp.problems), dict(inp.counts)
    b = [(s.roles, s.candidate.stamp_ns) for s in inp.sends()]
    assert a == b and inp.problems == pa and dict(inp.counts) == ca
    assert {"start", "mark_1", "mark_2", "mark_3", "end"} <= {r for roles, _ in b for r in roles}


def test_a_start_still_is_measured_from_the_button_on(tmp_path, env):
    """Codex C2a re-review 2 P2: the first STATE 1.36 s after the button -- what the truck did before it is not
    measured, so there is no start still."""
    import json

    rec = ms.write_survey(tmp_path / "survey.jsonl", buttons={"mark_1": None, "mark_2": None, "mark_3": None})
    first = ms.T0 + int(1.86e9)
    rows = [json.loads(x) for x in rec["path"].read_text().splitlines()]
    rows = [r for r in rows if not (r.get("t") == "state" and int(r["read_ns"]) < first)]
    rec["path"].write_text("".join(json.dumps(r) + "\n" for r in rows))
    inp, sends = _run(env, [rec["path"]])
    assert (0, "start_unmeasured") in inp.problems and inp.plans[0].start is None
    assert _roles(sends, "start")[0].candidate.stamp_ns >= first - int(0.2e9)  # the first scan with a pose, not judged still


def test_a_forced_node_is_never_a_scan_slam_toolbox_drops(tmp_path, env):
    """Codex C2a re-review 2 P2: the end still begins between the 1st and 2nd start-up scans -- the end node goes on
    the 5th (processed), not on the 2nd (one of slam_toolbox's start-up drops)."""
    legs = [(0.52, 0.0), (0.06, 0.1), (2.42, 0.0), (0.06, 0.1), (1.0, 0.0)]
    rec = ms.write_survey(tmp_path / "survey.jsonl", legs=legs, scan_lead_s=1.5,
                          buttons={"mark_1": None, "mark_2": None, "mark_3": None, "survey_end": 4.0})
    inp, sends = _run(env, [rec["path"]])
    end = inp.plans[0].end
    assert end is not None and end.lo_ns > sends[0].candidate.stamp_ns and end.holds(sends[1].candidate.stamp_ns)
    forced = [s for s in sends if {"start", "end"} & set(s.roles) or any(r.startswith("mark_") for r in s.roles)]
    assert "start" in sends[0].roles and all(s.expect_pose for s in forced)
    assert inp.problems == []
    (e,) = _roles(sends, "end")
    assert e is sends[4] and e is sends[-1]


def test_the_start_stills_end_is_judged_on_the_measurement_not_the_receipt(tmp_path, env):
    """Codex C2a re-review 3 P2: STATEs measured up to 45 ms before their receipt -- the one received at the 2 s mark
    may have been measured before it, so the evidence is the first measured at or after it (the truck moved off
    30 ms before the 2 s: start_moved)."""
    rec = ms.write_survey(tmp_path / "survey.jsonl", legs=[(2.47, 0.0), (1.0, 0.3), (5.0, 0.0)], delay_bound_s=0.045,
                          buttons={"mark_1": None, "mark_2": None, "mark_3": None, "survey_end": 8.0})
    inp = _inputs(env, [rec["path"]])
    assert (0, "start_moved") in inp.problems


def test_the_start_up_five_are_the_main_records_even_when_its_start_and_end_stills_meet(tmp_path, env):
    """Codex C2a re-review 3 P2 (plan 2.2-4): a main record that never moved -- its end node waits for the start-up
    five, so the supplement never stands in for them."""
    main = ms.write_survey(tmp_path / "survey.jsonl", legs=[(6.0, 0.0)], scan_lead_s=1.5,
                           buttons={"mark_1": None, "mark_2": None, "mark_3": None, "survey_end": 4.0})
    sup = ms.write_survey(tmp_path / "survey_sup1.jsonl", legs=[(3.0, 0.0), (4.0, 0.25), (5.0, 0.0)], supplement=True,
                          t0_ns=ms.T0 + 60 * 10**9, buttons={"survey_end": 9.0})
    inp, sends = _run(env, [main["path"], sup["path"]])
    assert [s.candidate.n for s in sends[:5]] == [0] * 5
    assert [s for s in sends if s.candidate.n == 0 and "end" in s.roles] == [sends[4]]
    assert not [p for p in inp.problems if p[0] == 0]


def _track(xs, *, start_s, end_s=None, bound=lambda hi: 0.004):
    """TEST ONLY: a ``Track`` from ``xs(hi)`` -- x at each 20 ms receipt in [0, 30] s; ``bound(hi)`` the STATE's
    delay bound (None: unbounded, ``odom_entry`` then puts ``lo`` 50 ms back and leaves it out)."""
    entries = []
    for k in range(1501):
        hi = k * 0.02
        d = bound(hi)
        entries.append((hi - (0.05 if d is None else d), hi, (xs(hi), 0.0, 0.0), True, d is not None, True, True))
    return sb.Track(0, int(start_s * 1e9), None if end_s is None else int(end_s * 1e9), (), tuple(entries), (), ())


def test_an_unbounded_state_is_no_evidence_for_the_start_still():
    """Codex C2a re-review 4 P2: a STATE without a delay bound may have been measured any time before its receipt --
    it cannot show the truck still at the 2 s mark."""
    tr = _track(lambda hi: 0.0, start_s=0.5, bound=lambda hi: None if hi >= 2.4 else 0.004)
    assert sb.start_still(tr) == (None, "start_unmeasured")
    still, why = sb.start_still(_track(lambda hi: 0.0, start_s=0.5))
    assert why is None and still.hi_ns == int(2.5e9)


def test_a_mark_still_ends_at_its_last_states_earliest_measurement():
    """Codex C2a re-review 4 P2: still from 10.0 s to the STATE received at 12.08 s (measured from 12.032 s on); the
    window a forced node may fall in ends there, not at the receipt."""
    def xs(hi):
        if hi < 10.0:
            return -0.02 - 0.3 * (10.0 - hi)
        return 0.0 if hi <= 12.08 else 0.02 + 0.3 * (hi - 12.08)

    tr = _track(xs, start_s=0.5, bound=lambda hi: 0.048)
    s = sb.mark_still(tr, int(11e9))
    assert s is not None and s.lo_ns == int(10e9) and s.hi_ns == pytest.approx(12.032e9, abs=1e3)
    unbounded = _track(xs, start_s=0.5, bound=lambda hi: None if hi > 10.5 else 0.048)
    assert sb.mark_still(unbounded, int(11e9)) is None  # 0.452 s measured still: short of 1 s


def test_an_encoder_cut_just_before_the_button_is_no_start_reference(tmp_path, env):
    """Codex C2a re-review 5 P2: the last STATE before the button carries a cut, the next only re-references -- the
    18 mm driven between them is not measured: no start still, and the step inside the window is a break."""
    from forklift_core.mcu_link.messages import FaultFlag

    def cut(k, t, row):
        if abs(t - 0.48) < 1e-9:
            row["fault_flags"] = [FaultFlag.ENCODER_GAP.name]
        return row

    rec = ms.write_survey(tmp_path / "survey.jsonl", legs=[(0.48, 0.0), (0.02, 0.9), (2.5, 0.0), *ms.LEGS[1:]],
                          buttons={"survey_start": 0.49}, state_edit=cut)
    inp = _inputs(env, [rec["path"]])
    assert (0, "start_moved") in inp.problems and (0, "odometry_break") in inp.problems
    assert inp.tracks[0].breaks[0][1] == "odometry_rereference"


def test_a_forced_node_lies_in_its_still_over_its_first_beams_whole_interval(tmp_path, env):
    """Codex C2a re-review 5 P2: the still ends at the scan's nominal stamp; its first beam may be up to the frame
    bound later -- not a mark node."""
    import dataclasses

    rec = ms.write_survey(tmp_path / "survey.jsonl", scan_lead_s=1.5)
    inp = _inputs(env, [rec["path"]])
    (m,) = _roles(list(inp.sends()), "mark_1")
    c = m.candidate
    assert c.flo_ns < c.stamp_ns < c.fhi_ns  # a measured scan's first-beam interval
    for s in inp.sends():
        for r in s.roles:
            w = {"start": inp.plans[0].start, "end": inp.plans[0].end}.get(r) or inp.plans[0].marks.get(
                int(r[5:]) if r.startswith("mark_") else None)
            assert w is None or w.lo_ns <= s.candidate.flo_ns and s.candidate.fhi_ns <= w.hi_ns
    narrow = sb.Still(c.stamp_ns - 1, c.stamp_ns, inp.plans[0].marks[1].pose)
    inp.plans[0] = dataclasses.replace(inp.plans[0], marks={**inp.plans[0].marks, 1: narrow})
    assert not _roles(list(inp.sends()), "mark_1") and (0, "mark_1_no_scan") in inp.problems


def test_the_start_up_five_are_the_first_five_inside_the_start_still(tmp_path, env):
    """Codex C2a re-review 6 P2 (plan 2.2-4): the truck stopped right at the button, so the first scan's first beam may
    precede the still -- it is passed over and the next five in the still are the start-up scans."""
    rec = ms.write_survey(tmp_path / "survey.jsonl", legs=[(0.5, 1.0), (2.5, 0.0), *ms.LEGS[1:]], scan_lead_s=1.5)
    inp, sends = _run(env, [rec["path"]])
    start = inp.plans[0].start
    assert inp.problems == [] and start.lo_ns == rec["buttons"]["survey_start"]
    assert inp.counts["startup_outside_still"] >= 1
    assert all(start.covers(s.candidate.flo_ns, s.candidate.fhi_ns) for s in sends[:5])
    assert [s.roles[0] for s in sends[:5]] == ["startup"] * 5 and "start" in sends[0].roles


def test_the_start_up_verdict_waits_for_the_scans_received_out_of_order(tmp_path, env):
    """Codex C2a re-review 7 P2: four start-up scans sent, then one acquired after the start still arrives before the
    last one inside it -- the late one is still the fifth, and no failure is left behind."""
    import dataclasses

    rec = ms.write_survey(tmp_path / "survey.jsonl", scan_lead_s=1.5)
    inp = _inputs(env, [rec["path"]])
    cands = list(inp.candidates())
    start = sb.Still(cands[0].flo_ns - 1, cands[4].fhi_ns, inp.plans[0].start.pose)
    assert not start.covers(cands[5].flo_ns, cands[5].fhi_ns)
    inp.plans[0] = dataclasses.replace(inp.plans[0], start=start)
    swapped = [*cands[:4], cands[5], cands[4], *cands[6:]]
    inp.candidates = lambda: iter(swapped)
    sends = list(inp.sends())
    assert [s.candidate for s in sends[:5]] == cands[:5]
    assert not [p for p in inp.problems if p[1].startswith("startup")]
    assert inp.counts["startup_outside_still"] == 1


def test_a_scan_with_other_range_limits_than_the_first_sent_is_dropped(tmp_path, env):
    """Codex C3c-2 round 1 P2-3: slam_toolbox makes its Karto laser from the first LaserScan (range limits included)
    and keeps it, so a later scan with another ``range_max`` would be counted under the first's limits while the erase
    check's model differs -- it is dropped like a beam-format change (``format_changed``)."""
    import dataclasses

    rec = ms.write_survey(tmp_path / "survey.jsonl", scan_lead_s=1.5)
    inp = _inputs(env, [rec["path"]])
    plain = inp.candidates

    def candidates():
        for k, c in enumerate(plain()):
            # from the 40th candidate on, the scans claim a 6 m range_max (the first ones, 12 m, were sent)
            yield c if k < 40 else dataclasses.replace(c, scan=dataclasses.replace(c.scan, range_max_m=6.0))

    inp.candidates = candidates
    sends = list(inp.sends())
    assert {s.scan.range_max_m for s in sends} == {sends[0].scan.range_max_m}
    assert inp.counts["format_changed"] > 0


def test_the_tracks_odometry_turns_on_the_table_its_header_names(tmp_path, env):
    """Plan 2026-12-22-explore-steer-link: the bridge drove on the steering table's wheel; built on the motor's angle the
    same record turned more than twice as far (Codex r1)."""
    from forklift_core.live.survey_scans import iter_rows
    from forklift_core.plant import steer_link as sl

    q = math.radians(13.4)
    link, steering = sl.load(use="loose"), env["vehicle"].steering

    def per_m(header):
        rec = ms.write_survey(tmp_path / f"{len(header)}.jsonl", header=header,
                              state_edit=lambda k, t, row: {**row, "steering_rad": q})
        track = sb.read_track(iter_rows(rec["path"]), vehicle=env["vehicle"], params=env["params"])
        poses = [e[2] for e in track.entries]
        out = max(range(len(poses)), key=lambda i: abs(poses[i][2]))
        return poses[out][2] / sum(math.dist(a[:2], b[:2]) for a, b in pairwise(poses[:out + 1]))

    assert per_m({}) == pytest.approx(steering.curvature(q), rel=0.02)
    by_table = math.tan(sl.middle(link, q)) / steering.wheelbase_m
    assert per_m({"steer_link": link.spec()}) == pytest.approx(by_table, rel=0.02)
    # a survey driven by hand: half by the rear wheels, which rolled this record straight
    assert per_m({"steer_link": link.spec(), "turn_wheels": True}) == pytest.approx(by_table / 2.0, rel=0.05)
