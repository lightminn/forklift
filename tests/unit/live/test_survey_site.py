"""The real survey's site fit and mark check (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 6-7, PR-C2c): one rigid
transform fitted on the three marks' positions places the first map on the taped site frame; the final map's marks are
judged leave-one-out and directly, each at the rear axle; the final start is held to the operating start tolerance.

The start node is the frame's definition, never an observation: slam_toolbox fixes its first node on the odometry it
was placed with (Codex C2c review 1 P2) -- so a graph here keeps the start on the tape and moves the marks."""

from __future__ import annotations

import math

import pytest

from forklift_core.live import survey_site as ss
from forklift_core.live.real_loop import START_TOL_M, START_TOL_RAD

TAPE = {"start": (0.0, 0.0, 0.0), "m1": (3.0, 0.0, 0.0), "m2": (3.0, 2.0, math.pi / 2), "m3": (0.0, 2.5, math.pi)}


def _apply(t, p):
    c, s = math.cos(t[2]), math.sin(t[2])
    return (t[0] + c * p[0] - s * p[1], t[1] + s * p[0] + c * p[1], math.remainder(t[2] + p[2], math.tau))


def _inv(t):
    c, s = math.cos(t[2]), math.sin(t[2])
    return (-(c * t[0] + s * t[1]), s * t[0] - c * t[1], -t[2])


def _first_map(placement, tape=TAPE):
    """The truck set down at ``placement`` off the start mark, the odometry placed on the taped start: the graph's
    start is the tape's, each mark (reached exactly) is the tape's moved by the placement's inverse."""
    return {k: (p if k == "start" else _apply(_inv(placement), p)) for k, p in tape.items()}


def test_the_fit_recovers_a_placement_from_the_marks_alone():
    """A start set down 2 deg and 4 cm off: the fit on the three marks' positions returns the placement exactly; the
    start pair, were it fitted, would pull it toward none (Codex C2c review 1: 5 cm / 4 deg read as 3.6 cm / 4.4)."""
    placement = (0.03, -0.04, math.radians(2.0))
    fit = ss.site_fit(_first_map(placement), TAPE)
    assert fit["transform"] == pytest.approx(placement, abs=1e-9)
    assert set(fit["residual_m"]) == {"m1", "m2", "m3"} and max(fit["residual_m"].values()) < 1e-9


def test_marks_in_a_line_fix_the_fit_and_check_it():
    """The field sheet's preset (three marks on the reference line, 1 / 2.5 / 4 m): the line's direction fixes the
    rotation -- the placement is recovered, a 2 cm tape error reads 4.0 cm leave-one-out (2.0 cm direct), a map turned
    1 deg about the start reads 7 cm directly."""
    line = {"start": (0.0, 0.0, 0.0), "M1": (1.0, 0.0, 0.0), "M2": (2.5, 0.0, 0.0), "M3": (4.0, 0.0, 0.0)}
    placement = (0.05, 0.0, math.radians(3.0))
    assert ss.site_fit(_first_map(placement, line), line)["transform"] == pytest.approx(placement, abs=1e-9)
    off = dict(line, M2=(2.5, 0.02, 0.0))
    assert ss.mark_check_loo(off, line)["position_max_m"] == pytest.approx(0.04, abs=1e-4)
    assert ss.direct_check(off, line)["position_max_m"] == pytest.approx(0.02)
    turned = {k: _apply((0.0, 0.0, math.radians(1.0)), p) for k, p in line.items()}
    assert ss.direct_check(turned, line)["position_max_m"] == pytest.approx(4.0 * 2 * math.sin(math.radians(0.5)))


def test_the_start_pair_does_not_move_the_fit():
    graph = _first_map((0.05, 0.05, math.radians(4.0)))
    moved = dict(graph, start=(1.0, -1.0, 0.3))
    assert ss.site_fit(moved, TAPE)["transform"] == pytest.approx(ss.site_fit(graph, TAPE)["transform"])


def test_the_fit_needs_two_distinct_points():
    with pytest.raises(ValueError):
        ss.fit_rigid_xy([(0.0, 0.0)], [(1.0, 1.0)])
    with pytest.raises(ValueError):
        ss.fit_rigid_xy([(0.0, 0.0), (0.0, 0.0)], [(1.0, 1.0), (1.0, 1.0)])


def test_the_mark_pose_is_the_node_carried_by_the_odometry_to_the_mark_at_the_rear_axle():
    """``G_node ∘ O_node⁻¹ ∘ O_mark``, then base_link back to the rear axle by the chassis offset."""
    g_node, o_node, o_mark = (1.0, 2.0, 0.5), (0.9, 2.1, 0.4), (1.0, 2.1, 0.45)
    rear = ss.mark_rear(g_node, o_node, o_mark, rear_offset_m=0.34)
    base = _apply(g_node, _apply(_inv(o_node), o_mark))
    assert rear == pytest.approx((base[0] - 0.34 * math.cos(base[2]), base[1] - 0.34 * math.sin(base[2]), base[2]))


def test_the_placement_is_judged_at_the_operating_start_tolerance():
    """Plan 2.2-6: the fitted transform (the start's placement estimate) past 0.10 m or 5 deg fails -- the operating
    start tolerance (real_loop START_TOL_*). A start 12 cm off reads 12 cm (Codex C2c review 1: the four-point fit
    read 8.99 cm and passed)."""
    assert (ss.PLACE_TOL_M, ss.PLACE_TOL_RAD) == (START_TOL_M, START_TOL_RAD)
    for placement, ok in [((0.03, -0.04, math.radians(2.0)), True), ((0.12, 0.0, 0.0), False),
                          ((0.08, 0.07, 0.0), False), ((0.0, 0.0, math.radians(5.5)), False)]:
        fit = ss.site_fit(_first_map(placement), TAPE)
        assert fit["ok"] is ok, placement


def test_a_mark_off_by_twelve_centimetres_fails_leave_one_out():
    """Codex plan review 2 P2: a fit on the same points absorbs part of one mark's error; the leave-one-out check fits
    the two others and measures the one left out. With three marks each fit has two points, so one mark's error also
    moves the others' checks (here m3 reads 0.235 m): the check fails, ``worst`` does not name the culprit."""
    graph = dict(TAPE)
    graph["m2"] = (TAPE["m2"][0] + 0.12, TAPE["m2"][1], TAPE["m2"][2])
    check = ss.mark_check_loo(graph, TAPE)
    assert check["method"] == "graph_pose_loo" and not check["ok"]
    assert check["marks"]["m2"]["position_m"] == pytest.approx(0.12) and check["position_max_m"] > 0.12
    assert set(check["marks"]) == {"m1", "m2", "m3"} and check["points"] == 3


def test_a_placed_start_costs_the_leave_one_out_nothing():
    """The final map placed on a start 5 cm / 4 deg off the tape: its marks are where the tape says, the start is not
    a fitted point, so the leave-one-out reads no error (with the start fitted it read 5.4 cm)."""
    final = dict(TAPE, start=(0.05, 0.05, math.radians(4.0)))
    assert ss.mark_check_loo(final, TAPE)["position_max_m"] == pytest.approx(0.0, abs=1e-9)
    assert ss.direct_check(final, TAPE)["position_max_m"] == pytest.approx(0.0, abs=1e-9)


def test_a_rotated_final_map_fails_the_direct_check_though_leave_one_out_passes():
    """Codex plan review 3 P2: the final map turned 2 deg about the start passes every leave-one-out fit (each fit
    takes the turn) -- the direct comparison catches it (5 m from the start: 0.17 m)."""
    turn = (0.0, 0.0, math.radians(2.0))
    tape = dict(TAPE, m1=(5.0, 0.0, 0.0))
    graph = {k: _apply(turn, p) for k, p in tape.items()}
    assert ss.mark_check_loo(graph, tape)["ok"]
    direct = ss.direct_check(graph, tape)
    assert not direct["ok"] and direct["position_max_m"] == pytest.approx(5.0 * 2 * math.sin(math.radians(1.0)))
    assert set(direct["marks"]) == {"m1", "m2", "m3"}


def test_yaw_is_compared_wrapped():
    graph = dict(TAPE, m3=(0.0, 2.5, -math.pi + 0.01))
    assert ss.direct_check(graph, TAPE)["yaw_max_rad"] == pytest.approx(0.01)
    assert ss.direct_check(graph, TAPE)["ok"]


def test_the_final_start_is_held_to_the_operating_start_tolerance():
    """Codex C2c review 1 P2: the final graph's start (rear axle) against the site record's start at C6's limits --
    what the registration and the operating check will read."""
    ok = ss.start_check((0.05, 0.05, math.radians(4.0)), (0.0, 0.0, 0.0))
    assert ok["ok"] and ok["position_m"] == pytest.approx(math.hypot(0.05, 0.05))
    assert ok["limits"] == {"position_m": START_TOL_M, "yaw_rad": START_TOL_RAD}
    assert not ss.start_check((0.0, 0.0, math.radians(5.5)), (0.0, 0.0, 0.0))["ok"]
    assert not ss.start_check((0.11, 0.0, 0.0), (0.0, 0.0, 0.0))["ok"]


def test_a_survey_without_marks_is_placed_as_driven_and_never_passes():
    graph, tape = {ss.START: (0.1, 0.0, 0.01)}, {ss.START: (0.0, 0.0, 0.0)}
    fit = ss.site_fit(graph, tape)
    assert fit["transform"] == [0.0, 0.0, 0.0] and fit["ok"] is False and fit["why"] == "no_marks"
    for check in (ss.mark_check_loo(graph, tape), ss.direct_check(graph, tape)):
        assert check["ok"] is False and check["points"] == 0
