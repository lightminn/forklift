"""The real survey's site fit and mark check (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 6-7, PR-C2c): one rigid
transform fitted on positions only (start + three marks) places the first map on the taped site frame; the final map's
marks are judged leave-one-out and directly, each at the rear axle."""

from __future__ import annotations

import math

import pytest

from forklift_core.live import survey_site as ss

TAPE = {"start": (0.0, 0.0, 0.0), "m1": (3.0, 0.0, 0.0), "m2": (3.0, 2.0, math.pi / 2), "m3": (0.0, 2.5, math.pi)}


def _apply(t, p):
    c, s = math.cos(t[2]), math.sin(t[2])
    return (t[0] + c * p[0] - s * p[1], t[1] + s * p[0] + c * p[1], math.remainder(t[2] + p[2], math.tau))


def _inv(t):
    c, s = math.cos(t[2]), math.sin(t[2])
    return (-(c * t[0] + s * t[1]), s * t[0] - c * t[1], -t[2])


def test_the_fit_recovers_a_placement_from_positions_alone():
    """A start set down 2 deg and 4 cm off: the graph (odometry from that start) is the taped frame moved by the
    inverse; the fit on positions returns the placement, its yaw from the points' layout."""
    placement = (0.03, -0.04, math.radians(2.0))
    graph = {k: _apply(_inv(placement), p) for k, p in TAPE.items()}
    t = ss.fit_rigid_xy([graph[k][:2] for k in TAPE], [TAPE[k][:2] for k in TAPE])
    assert t == pytest.approx(placement, abs=1e-9)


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


def test_the_placement_is_judged_at_its_limits():
    """Plan 2.2-6: the fitted transform itself (the start's placement error) past 0.10 m or 5 deg fails."""
    for placement, ok in [((0.03, -0.04, math.radians(2.0)), True), ((0.08, 0.07, 0.0), False),
                          ((0.0, 0.0, math.radians(5.5)), False)]:
        graph = {k: _apply(_inv(placement), p) for k, p in TAPE.items()}
        assert ss.site_fit(graph, TAPE)["ok"] is ok


def test_a_mark_off_by_twelve_centimetres_fails_leave_one_out_but_not_a_same_point_fit():
    """Codex plan review 2 P2: a fit on the same points absorbs one mark's 0.12 m into a residual under 0.10 m; the
    leave-one-out check fits the others and measures the one left out."""
    graph = dict(TAPE)
    graph["m2"] = (TAPE["m2"][0] + 0.12, TAPE["m2"][1], TAPE["m2"][2])
    t = ss.fit_rigid_xy([graph[k][:2] for k in TAPE], [TAPE[k][:2] for k in TAPE])
    same = max(math.dist(_apply(t, graph[k])[:2], TAPE[k][:2]) for k in TAPE)
    assert same < 0.10
    check = ss.mark_check_loo(graph, TAPE)
    assert check["method"] == "graph_pose_loo" and not check["ok"]
    assert check["position_max_m"] >= 0.10 and check["worst"] == "m2"
    assert set(check["marks"]) == {"m1", "m2", "m3"}


def test_a_rotated_final_map_fails_the_direct_check_though_leave_one_out_passes():
    """Codex plan review 3 P2: the final map turned 2 deg about the start passes every leave-one-out fit (each fit
    takes the turn) -- the direct comparison catches it (5 m from the start: 0.17 m)."""
    turn = (0.0, 0.0, math.radians(2.0))
    tape = dict(TAPE, m1=(5.0, 0.0, 0.0))
    graph = {k: _apply(turn, p) for k, p in tape.items()}
    assert ss.mark_check_loo(graph, tape)["ok"]
    direct = ss.direct_check(graph, tape)
    assert not direct["ok"] and direct["position_max_m"] == pytest.approx(5.0 * 2 * math.sin(math.radians(1.0)))


def test_yaw_is_compared_wrapped():
    graph = dict(TAPE, m3=(0.0, 2.5, -math.pi + 0.01))
    assert ss.direct_check(graph, TAPE)["yaw_max_rad"] == pytest.approx(0.01)
    assert ss.direct_check(graph, TAPE)["ok"]
