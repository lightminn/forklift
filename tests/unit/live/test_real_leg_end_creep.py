"""8.1 (docs/plans/2026-12-08-real-leg-end-creep.md): near a leg end the real transport core's new command is capped
under what the leg end's slack allows its measured reading -- the slack's limit one response lag ahead, less the
reading's width (the largest over half a second), never under a creep floor -- so the follower slows ahead instead of
running into the possible-motion hold (HIL 2026-12-08: hold, zero frame, ramp, hold again at each leg end). The hold
itself is unchanged. An end-slack hold is marked for the loop (``end_hold_t``)."""

from __future__ import annotations

import pytest
from test_real_path_end_hold import LEFT, T, standing_speed, transport_core  # noqa: F401

from forklift_core.mission.core import MissionCore
from forklift_core.safety.truth_access import SafetySpeed


def slack_limit(layer, ahead, cap=0.07):
    a, _ = layer.limit(T, current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=cap,
                       path_end_slack_m=MissionCore.POCKET_END_SLACK_M, path_end_ahead_m=ahead)
    return a


@pytest.mark.parametrize("phase", ["transport", "return_home"])
def test_near_a_leg_end_the_new_command_is_capped_under_the_slack_less_the_width(phase):
    speed = SafetySpeed(0.05, 0.07, (1,))  # width 0.02
    c, layer, _ = transport_core(speed, phase=phase, left=0.06)
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.07, False, None)
    look = 0.06 - 0.07 * MissionCore.LEG_END_LOOK_S
    expected = max(slack_limit(layer, look) - 0.02, MissionCore.LEG_END_FLOOR_MPS)
    assert not out.obstacle_hold and out.why == "leg_end_cap", out
    assert out.allowed == pytest.approx(expected, abs=1e-9) and out.requested_speed <= expected + 1e-12, out
    assert c.end_hold_t is None


def test_the_cap_does_not_go_under_the_floor():
    c, layer, _ = transport_core(SafetySpeed(0.0, 0.03, (1,)), left=0.012)
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.03, False, None)
    assert slack_limit(layer, 0.012 - 0.03 * MissionCore.LEG_END_LOOK_S) - 0.03 < MissionCore.LEG_END_FLOOR_MPS
    assert not out.obstacle_hold and out.allowed == pytest.approx(MissionCore.LEG_END_FLOOR_MPS), out


def test_far_from_the_end_and_in_the_simulation_nothing_is_capped():
    speed = SafetySpeed(0.05, 0.07, (1,))
    c, _, _ = transport_core(speed, left=0.5)
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.07, False, None)
    assert out.why != "leg_end_cap", out
    c, _, _ = transport_core(speed, left=0.06, on=False)
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.07, False, None)
    assert out.why != "leg_end_cap", out


@pytest.mark.parametrize("phase", ["transport", "return_home"])
def test_a_hold_decided_by_the_leg_ends_slack_is_marked_for_the_loop(phase):
    c, _, _ = transport_core(SafetySpeed(0.04, 0.06, (1,)), phase=phase, left=0.02)
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.05, False, None)
    assert out.obstacle_hold and out.why == "measured_over_allowed", out
    assert c.end_hold_t == T and c.state["motion_hold_diag"]["leg_end"]["end_hold"] is True


def test_an_obstacle_hold_is_not_an_end_hold():
    c, _, _ = transport_core(standing_speed(), (-0.20, 0.0), left=0.04)  # behind the rear, in the reverse stop arc
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.04, False, None)
    assert out.obstacle_hold and out.requested_speed == 0.0, out
    assert c.end_hold_t is None


def test_obstacle_evidence_is_a_blocked_arc_or_path_or_stale_evidence_in_any_question():
    """Codex 8.1 impl round 1 P2-1: the end watch's own zero request is not withdrawn by its unsure hold unless the
    permission met an obstacle."""
    c, _, _ = transport_core(standing_speed(), left=0.04)
    def q(asked=0.0209, **a):
        return {"asked_mps": asked, "answer": {"branch": "clear_end", "arc_blocked": None, "path_blocked": None,
                                               "arc_limit": 0.0, "path_limit": 0.0, **a}}
    for questions, expected in (([q(), q()], False), ([q(), q(arc_blocked="occupied")], True),
                                ([q(path_blocked="unknown")], True), ([q(branch="evidence_stale")], True),
                                # Codex 8.1 impl round 2 P2-1: an occupied cell at the end of a stop arc that still lets
                                # the asked speed through (52.41 > 20.85 mm/s) stops nothing
                                ([q(arc_blocked="occupied", arc_limit=0.05241)], False),
                                ([q(path_blocked="occupied", path_limit=0.05)], False)):
        c._limit_trace = {"questions": questions, "decided_by": 0, "hold": True}  # noqa: SLF001
        assert c.obstacle_evidence() is expected, questions
    c._limit_trace = None  # noqa: SLF001
    assert c.obstacle_evidence() is False
