"""DEGRADE manual teleop: a judged obstacle is shown, not obeyed (user 2026-12-08, the person's judgement first).
The stops above the cap and the board's own stops stay; outside DEGRADE, or with the switch off, the obstacle stops
the truck as before (plan 2.6, 2.8)."""

import pytest

from test_teleop_bridge_cycle import Rig
from test_teleop_bridge_degrade import FWD, KFF, DegradeMcu, Floor, armed, parts, top_wheel


def rig(floor, *, advisory, duty_cap=0.10):
    return Rig(mcu=DegradeMcu(), floor=floor, arbiter_kw={"speed_unmeasured_ok": True},
               bridge_kw={"parts": parts(), "kff": KFF, "duty_cap": duty_cap, "obstacle_advisory": advisory})


def test_a_judged_obstacle_keeps_the_operators_cap_in_degrade():
    r = armed(rig(Floor("occupied", 0.0), advisory=True))
    n = len(r.sent)
    r.run(40, teleop=FWD)
    assert top_wheel(r, n) > 0.5 * 0.10 / KFF + 1e-3  # the full cap, not zero, not halved
    v = r.bridge.permit_view()
    assert v["reason"] == "advisory:occupied" and v["latched"] == {}
    assert r.bridge.advisory_now() == "occupied"


def test_an_obstacle_below_the_cap_but_above_zero_is_shown_too():
    r = armed(rig(Floor("limit", 0.01), advisory=True))
    r.run(40, teleop=FWD)
    assert r.bridge.permit_view()["reason"] == "advisory:limit"


def test_with_the_switch_off_the_obstacle_still_stops_in_degrade():
    r = armed(rig(Floor("occupied", 0.0), advisory=False))
    r.run(10, teleop=FWD)
    n = len(r.sent)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.permit_view()["reason"] == "occupied"


@pytest.mark.parametrize("why", ["layer_pending", "evidence_stale", "synthetic_permit_lost", "direction_unsure"])
def test_a_zero_that_is_not_a_judged_obstacle_still_holds(why):
    """Codex truck-night P2: only the layer's judged obstacles are advisory; a scan in work, stale evidence, a lost
    rehearsal check or an unsure direction hold at 0 as before."""
    r = armed(rig(Floor(why, 0.0), advisory=True))
    r.run(10, teleop=FWD)
    n = len(r.sent)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.advisory_now() is None


def test_the_advisory_of_one_direction_is_kept_when_the_other_is_checked_too():
    """Codex truck-night P2: a check of the other direction in the same cycle (slow, both directions possible) ends
    on its own reason; the obstacle ahead stays on the top line."""
    r = armed(rig(lambda c, d, v: (0.0, "occupied") if d > 0 else (1.0, "ok"), advisory=True))
    r.run(5, teleop=FWD)
    core = r.bridge
    core._permit([0.0], 1, 0.1)  # noqa: SLF001 -- ahead: an obstacle, shown
    core._permit([0.0], -1, 0.1)  # noqa: SLF001 -- behind: clear, checked after it
    assert core.advisory_now() == "occupied" and core.permit_view()["reason"] == "ok"


def test_without_degrade_the_obstacle_still_stops():
    r = Rig(floor=Floor("occupied", 0.0), bridge_kw={"obstacle_advisory": True})
    r.to_teleop()
    r.arm()
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent() and not r.bridge.obstacle_advisory


def survey_rig(floor, advisory=True):
    r = Rig(floor=floor, bridge_kw={"survey_advisory": advisory})
    r.to_teleop()
    r.arm()
    return r


@pytest.mark.parametrize("why", ["unknown", "occupied", "limit", "evidence_stale"])
def test_a_survey_driven_by_hand_shows_the_obstacle_and_goes_on(why):
    """Truck day 2026-12-21: unseen cells held a non-DEGRADE survey at 0 both ways."""
    r = survey_rig(Floor(why, 0.0))
    r.run(40, teleop=FWD)
    assert r.nonzero_sent() and r.bridge.advisory_now() == why
    assert r.bridge.permit_view()["reason"] == f"advisory:{why}"
    r = survey_rig(Floor(why, 0.0), advisory=False)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent() and r.bridge.advisory_now() is None


def test_a_survey_driven_by_hand_answers_a_motion_check_at_its_own_speed():
    """Codex survey-advisory r1 P2-4: a judged limit over the command cap but under a residual motion's bound cut the
    change of direction, while one under the cap did not."""
    core = survey_rig(Floor("unknown", 0.0)).bridge
    cap = core._teleop_cap_mps(1)  # noqa: SLF001
    core.floor_permit = lambda c, d, v: (cap + 0.01, "unknown")
    assert core._permit([0.0], 1, cap + 0.03) == (pytest.approx(cap + 0.03), "advisory:unknown")  # noqa: SLF001
    assert core._permit([0.0], 1, cap) == (pytest.approx(cap + 0.01), "unknown")  # noqa: SLF001 -- enough already


@pytest.mark.parametrize("why", ["scan_stale", "no_scan", "sensor_silent:lidar", "state_delay_over_budget",
                                 "synthetic_scan", "layer_pending"])
def test_a_survey_driven_by_hand_still_holds_without_a_judgement(why):
    r = survey_rig(Floor(why, 0.0))
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent() and r.bridge.advisory_now() is None


@pytest.mark.parametrize("above", ["state_delay_over_budget", "synthetic_scan"])
def test_the_stops_above_the_cap_stay(above):
    r = armed(rig(Floor(above, 0.0), advisory=True))
    r.run(10, teleop=FWD)
    n = len(r.sent)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.permit_view()["reason"] == above


@pytest.mark.parametrize("why", ["motion_uncovered", "moving_fast", "turning_fast"])
def test_a_live_lidars_refused_scans_are_advisory_in_degrade_and_stop_with_the_switch_off(why):
    """Lead 2026-12-09: scans a live lidar delivers but the permit refuses to place (bridge_scan.REFUSALS) are shown,
    not obeyed, in DEGRADE as unknown is; with --obstacle-stop they hold the truck."""
    r = armed(rig(Floor(why, 0.0), advisory=True))
    n = len(r.sent)
    r.run(40, teleop=FWD)
    assert top_wheel(r, n) > 0.5 * 0.10 / KFF + 1e-3 and r.bridge.permit_view()["reason"] == f"advisory:{why}"
    r = armed(rig(Floor(why, 0.0), advisory=False))
    r.run(10, teleop=FWD)
    n = len(r.sent)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.permit_view()["reason"] == why


def test_a_clear_layers_slow_down_keeps_the_operators_cap_in_degrade_and_shows_nothing():
    """Lead 2026-12-09 (DEGRADE keeps 0.5 m/s, Codex #869 r6 P2-2): an "ok" whose limit is under the cap does not
    slow the operator; there is no obstacle to show. Outside the advisory it slows as before."""
    r = armed(rig(Floor("ok", 0.01), advisory=True))
    n = len(r.sent)
    r.run(40, teleop=FWD)
    assert top_wheel(r, n) > 0.5 * 0.10 / KFF + 1e-3
    assert r.bridge.permit_view()["reason"] == "ok" and r.bridge.advisory_now() is None
    r = armed(rig(Floor("ok", 0.01), advisory=False))
    n = len(r.sent)
    r.run(40, teleop=FWD)
    assert top_wheel(r, n) < 0.5 * 0.10 / KFF
