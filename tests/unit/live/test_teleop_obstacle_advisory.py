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
    r = armed(rig(Floor("blocked", 0.0), advisory=True))
    n = len(r.sent)
    r.run(40, teleop=FWD)
    assert top_wheel(r, n) > 0.5 * 0.10 / KFF + 1e-3  # the full cap, not zero, not halved
    v = r.bridge.permit_view()
    assert v["reason"] == "advisory:blocked" and v["latched"] == {}


def test_an_obstacle_below_the_cap_but_above_zero_is_shown_too():
    r = armed(rig(Floor("slow_zone", 0.01), advisory=True))
    r.run(40, teleop=FWD)
    assert r.bridge.permit_view()["reason"] == "advisory:slow_zone"


def test_with_the_switch_off_the_obstacle_still_stops_in_degrade():
    r = armed(rig(Floor("blocked", 0.0), advisory=False))
    r.run(10, teleop=FWD)
    n = len(r.sent)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.permit_view()["reason"] == "blocked"


def test_without_degrade_the_obstacle_still_stops():
    r = Rig(floor=Floor("blocked", 0.0), bridge_kw={"obstacle_advisory": True})
    r.to_teleop()
    r.arm()
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent() and not r.bridge.obstacle_advisory


@pytest.mark.parametrize("above", ["state_delay_over_budget", "synthetic_scan"])
def test_the_stops_above_the_cap_stay(above):
    r = armed(rig(Floor(above, 0.0), advisory=True))
    r.run(10, teleop=FWD)
    n = len(r.sent)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.permit_view()["reason"] == above
