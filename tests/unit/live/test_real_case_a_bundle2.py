"""Refusal bundle 2 (docs/plans/2026-12-07-refusal-bundle2-start-placement.md 1.3, 2.3): case A's placement and path
checks return their figures, and the path check reads every driven stage to its end -- a structural refusal
(a missing stage, an insert reverse, a reverse inside the D5 lead) is never hidden behind a warning (a corridor
breach, an approach reverse)."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import real_case_a as rca

SEG = rca.corridor((0.0, 0.0, 0.0), (3.0, 0.0, 0.0), 1.0)  # start (0, 0) -> insert end (2, 0)
LEAD = 0.30  # an alignment straight plus the first-frame lead, as the adoption passes them


def _stage(xy, dirs=None):
    poses = np.array([[x, y, 0.0] for x, y in xy])
    return SimpleNamespace(poses=poses, directions=np.array(dirs if dirs is not None else [1] * len(xy)))


def _plan(approach, insert, adirs=None, idirs=None):
    return SimpleNamespace(approach=None if approach is None else _stage(approach, adirs),
                           insert=None if insert is None else _stage(insert, idirs))


INSERT = [(1.0, 0.0), (2.0, 0.0)]


# --- placement ------------------------------------------------------------------------------------------------------
def test_the_placement_check_gives_its_figures():
    why, fig = rca.placement_check((3.12, 0.0, math.radians(2.0)), (3.0, 0.0, 0.0))
    assert why == "case_a:placement"
    assert fig["d_m"] == pytest.approx(0.12) and fig["yaw_deg"] == pytest.approx(2.0)
    assert fig["tol_m"] == pytest.approx(rca.PLACE_TOL_M) and fig["tol_deg"] == pytest.approx(5.0)
    assert rca.placement_check((3.05, 0.0, 0.0), (3.0, 0.0, 0.0))[0] is None
    assert rca.placement_check(None, (3.0, 0.0, 0.0)) == ("case_a:placement_unset", {})
    assert rca.placement_check((3.0, 0.0, 0.0), None) == ("case_a:placement_unset", {})


def test_the_old_placement_refusal_keeps_its_answer():
    assert rca.placement_refusal((3.12, 0.0, 0.0), (3.0, 0.0, 0.0)) == "case_a:placement"
    assert rca.placement_refusal(None, (3.0, 0.0, 0.0)) == "case_a:placement_unset"


# --- path -----------------------------------------------------------------------------------------------------------
def test_a_straight_forward_plan_has_nothing():
    got = rca.path_check(_plan([(0.0, 0.0), (1.0, 0.05)], INSERT), SEG, d5_lead_m=LEAD)
    assert got.refusals == [] and got.warnings == []
    assert got.figures["reverse_m"] == 0.0 and got.figures["half_m"] == pytest.approx(rca.CORRIDOR_HALF_M)
    assert got.figures["max_off_m"] == pytest.approx(0.05)


def test_a_corridor_breach_is_a_warning_with_its_largest_offset():
    got = rca.path_check(_plan([(0.0, 0.0), (0.5, 0.25), (1.0, 0.11)], INSERT), SEG, d5_lead_m=LEAD)
    assert got.refusals == [] and got.warnings == ["case_a:approach_outside_corridor"]
    assert got.figures["max_off_m"] == pytest.approx(0.25) and got.figures["stage"] == "approach"


def test_an_approach_reverse_is_a_warning_with_its_length():
    # a 0.4 m reverse ending 1.3 m before the approach's end (far outside the lead)
    approach = [(0.0, 0.0), (0.6, 0.0), (0.2, 0.0), (1.5, 0.0)]
    got = rca.path_check(_plan(approach, INSERT, adirs=[-1, 1, -1, 1]), SEG, d5_lead_m=LEAD)
    assert got.refusals == [] and got.warnings == ["case_a:approach_reverse"]
    # directions[0] is a copy and never counts; only the 0.6 -> 0.2 piece does
    assert got.figures["reverse_m"] == pytest.approx(0.4)


def test_a_breach_and_a_reverse_are_both_warned():
    approach = [(0.0, 0.0), (0.6, 0.3), (0.2, 0.0), (1.5, 0.0)]
    got = rca.path_check(_plan(approach, INSERT, adirs=[1, 1, -1, 1]), SEG, d5_lead_m=LEAD)
    assert got.refusals == []
    assert got.warnings == ["case_a:approach_outside_corridor", "case_a:approach_reverse"]


def test_an_insert_reverse_is_refused():
    got = rca.path_check(_plan([(0.0, 0.0), (1.0, 0.0)], [(1.0, 0.0), (1.8, 0.0), (1.6, 0.0)], idirs=[1, 1, -1]),
                         SEG, d5_lead_m=LEAD)
    assert got.refusals == ["case_a:insert_reverse"]


@pytest.mark.parametrize("approach, insert", [(None, INSERT), ([(0.0, 0.0), (1.0, 0.0)], None)])
def test_a_missing_stage_is_refused(approach, insert):
    got = rca.path_check(_plan(approach, insert), SEG, d5_lead_m=LEAD)
    assert got.refusals == [f"case_a:{'approach' if approach is None else 'insert'}_missing"]


def test_a_warning_never_hides_a_later_structural_refusal():
    """Codex plan round 1 P2-2: an approach breach and reverse before a missing insert -- the refusal is still read."""
    approach = [(0.0, 0.0), (0.6, 0.3), (0.2, 0.0), (1.5, 0.0)]
    got = rca.path_check(_plan(approach, None, adirs=[1, 1, -1, 1]), SEG, d5_lead_m=LEAD)
    assert got.refusals == ["case_a:insert_missing"]
    assert got.warnings == ["case_a:approach_outside_corridor", "case_a:approach_reverse"]


def _arc_approach(tail_m):
    """A forward piece, a reverse piece, then a forward curve whose sample-to-sample length after the reverse's end
    sample is exactly ``tail_m`` (the tracker's ``remaining_to_goal_m`` measure, not an arc length)."""
    head = [(0.0, 0.0), (0.4, 0.0), (0.8, 0.0)]
    back = (0.5, 0.0)  # the reverse piece 0.8 -> 0.5 ends at this sample
    n, ang, x, y, tail = 6, 0.0, back[0], back[1], []
    for _ in range(n):
        ang += 0.04  # a gentle curve: each step exactly tail_m / n long
        x, y = x + tail_m / n * math.cos(ang), y + tail_m / n * math.sin(ang)
        tail.append((x, y))
    return head + [back] + tail, [1, 1, 1, -1] + [1] * n


@pytest.mark.parametrize("tail, refused", [(LEAD - 1e-6, True), (LEAD, True), (LEAD + 1e-3, False)])
def test_a_reverse_ending_inside_the_d5_lead_is_refused_on_a_curve(tail, refused):
    """Plan 1.3 (Codex plan rounds 3-4): the sample-to-sample length from the reverse piece's end sample to the
    approach's end, at most ``d5_lead_m`` (equal included) -- the D5 exemption could open before the reverse is done."""
    xy, dirs = _arc_approach(tail)
    got = rca.path_check(_plan(xy, INSERT, adirs=dirs), ((0.0, 0.0), (2.0, 0.0)), d5_lead_m=LEAD)
    assert ("case_a:approach_reverse_in_d5_lead" in got.refusals) is refused
    assert "case_a:approach_reverse" in got.warnings and got.figures["reverse_m"] == pytest.approx(0.3)


def test_the_old_path_refusal_keeps_its_first_reason():
    plan = _plan([(0.0, 0.0), (0.5, 0.0), (0.4, 0.0)], INSERT, adirs=[1, 1, -1])
    assert rca.path_refusal(plan, SEG) == "case_a:approach_reverse"


def test_the_figures_say_how_far_the_truck_goes_before_its_first_reverse():
    xy, dirs = _arc_approach(LEAD + 0.1)
    assert rca.path_check(_plan(xy, INSERT, adirs=dirs), SEG, d5_lead_m=LEAD).figures["reverse_after_m"] \
        == pytest.approx(0.8)
    back = _plan([(0.5, 0.0), (0.0, 0.0), (1.5, 0.0)], INSERT, adirs=[-1, -1, 1])
    assert rca.path_check(back, SEG, d5_lead_m=LEAD).figures["reverse_after_m"] == 0.0
    ahead = _plan([(0.0, 0.0), (1.5, 0.0)], INSERT)
    assert rca.path_check(ahead, SEG, d5_lead_m=LEAD).figures["reverse_after_m"] is None


def test_the_figures_give_each_reverse_run_of_the_approach_on_its_own():
    """ws1 30229: a plan's reverse_m of 1.0 m and a truck that backed 0.73 m before driving ahead -- the sum does not
    say whether the approach backs up once or twice. ``reverse_runs_m``: each run of consecutive reverse pieces, in
    the order driven ([] without one)."""
    approach = [(0.0, 0.0), (0.25, 0.0), (-0.48, 0.0), (-0.3, 0.0), (-0.57, 0.0), (1.5, 0.0)]
    got = rca.path_check(_plan(approach, INSERT, adirs=[1, 1, -1, 1, -1, 1]), SEG, d5_lead_m=LEAD)
    assert got.figures["reverse_m"] == pytest.approx(1.0)
    assert got.figures["reverse_runs_m"] == pytest.approx([0.73, 0.27])
    once = _plan([(0.0, 0.0), (0.6, 0.0), (0.2, 0.0), (0.1, 0.0), (1.5, 0.0)], INSERT, adirs=[1, 1, -1, -1, 1])
    assert rca.path_check(once, SEG, d5_lead_m=LEAD).figures["reverse_runs_m"] == pytest.approx([0.5])
    ahead = _plan([(0.0, 0.0), (1.5, 0.0)], INSERT)
    assert rca.path_check(ahead, SEG, d5_lead_m=LEAD).figures["reverse_runs_m"] == []
