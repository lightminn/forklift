"""8.1 record (docs/plans/2026-12-08-real-leg-end-creep.md): each motion_hold row of the real transport core carries
``leg_end`` -- the leg end's distance, the measured reading's width (its bound less its magnitude, the largest over
half a second) and whether the leg end's slack decided the hold -- so a stall on the real truck tells width, distance
and arrival apart. Record only: the permission is unchanged."""

from __future__ import annotations

import pytest
from test_real_path_end_hold import T, standing_speed, transport_core  # noqa: F401

from forklift_core.safety.truth_access import SafetySpeed


def test_the_width_is_the_largest_over_half_a_second():
    c, _, _ = transport_core(SafetySpeed(0.05, 0.078, (1,)), left=0.06)
    assert c._leg_end_width(T, SafetySpeed(0.05, 0.078, (1,))) == pytest.approx(0.028)  # noqa: SLF001
    assert c._leg_end_width(T + 0.2, SafetySpeed(0.05, 0.065, (1,))) == pytest.approx(0.028)  # noqa: SLF001
    assert c._leg_end_width(T + 0.8, SafetySpeed(0.05, 0.065, (1,))) == pytest.approx(0.015)  # noqa: SLF001
    assert c._leg_end_width(T + 0.9, SafetySpeed(-0.05, 0.07, (-1,))) == pytest.approx(0.02)  # noqa: SLF001


@pytest.mark.parametrize("phase", ["transport", "return_home"])
def test_a_hold_decided_by_the_leg_ends_slack_is_recorded_as_one(phase):
    c, _, _ = transport_core(SafetySpeed(0.04, 0.06, (1,)), phase=phase, left=0.02)
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.05, False, None)
    assert out.obstacle_hold and out.why == "measured_over_allowed", out
    leg_end = c.state["motion_hold_diag"]["leg_end"]
    assert leg_end["end_hold"] is True and leg_end["width_mps"] == pytest.approx(0.02)
    assert leg_end["ahead_m"] == pytest.approx(0.02)


def test_an_obstacle_hold_is_not_recorded_as_the_slacks():
    c, _, _ = transport_core(standing_speed(), (-0.20, 0.0), left=0.04)  # behind the rear, in the reverse stop arc
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.04, False, None)
    assert out.obstacle_hold and out.requested_speed == 0.0, out
    leg_end = (c.state.get("motion_hold_diag") or {}).get("leg_end")
    assert leg_end is None or leg_end["end_hold"] is False


def test_the_permission_is_unchanged_near_the_end():
    c, _, _ = transport_core(SafetySpeed(0.05, 0.07, (1,)), left=0.06)
    out = c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.07, False, None)
    assert out.why != "leg_end_cap", out
