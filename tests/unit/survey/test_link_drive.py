"""The autonomous survey's drive through the loose steering link (docs/plans/2026-12-22-explore-steer-link.md)."""

import math
from pathlib import Path

import pytest

from forklift_core.plant import steer_link as sl
from forklift_core.plant.real_vehicle import load_real_vehicle
from forklift_core.survey.link_drive import STEER_REACHED_RAD, LinkDrive

STEER = load_real_vehicle(Path(__file__).resolve().parents[3] / "config" / "real" / "vehicle.yaml").steering
LIMITS = {"curvature_inv_m": 1.5151, "forward_mps": 0.5, "reverse_mps": 0.25}


def drive():
    return LinkDrive(sl.load(use="loose"), STEER)


def state(q_deg, **kw):
    return {"steering_rad": [math.radians(q_deg)] * 2, "armed": True, "rear_axle_speed_mps": 0.0, "limits": LIMITS,
            "applied": {"speed_mps": 0.0, "curvature_inv_m": 9.9}, **kw}


def sent_deg(ratio):
    return math.degrees(STEER.angle(ratio * LIMITS["curvature_inv_m"]))


@pytest.mark.parametrize("share", [-1.0, -0.4, 0.3, 1.0])
def test_the_motor_is_sent_where_the_wheels_hold_the_wanted_curvature(share):
    d, link = drive(), sl.load(use="loose")
    d.seen(state(0.0))
    _, ratio = d.command(state(0.0), 0.5, share, now=0.0)
    q = math.radians(sent_deg(ratio))
    wheel = link.step(link.step(sl.middle(link, 0.0), 0.0), q)
    assert math.tan(wheel) / STEER.wheelbase_m == pytest.approx(share * d.track_k, abs=0.004)
    # on the rigid reading the wheels would have stood degrees off
    rigid = link.step(sl.middle(link, 0.0), STEER.angle(share * d.track_k))
    assert abs(math.degrees(rigid - wheel)) > 1.0


def test_the_wheels_surely_reach_what_is_planned_on_both_sides():
    d, link = drive(), sl.load(use="loose")
    assert d.plan_k < d.track_k
    for side, branch in ((1, 0), (-1, 1)):
        assert math.tan(side * link.branch(branch, side * d.steer.q_max)) / STEER.wheelbase_m > d.track_k


def test_a_leg_waits_for_its_steering_and_goes_when_the_motor_is_there():
    d = drive()
    d.seen(state(0.0))
    assert d.seen(state(0.0))["applied"]["curvature_inv_m"] == math.inf  # nothing sent yet: not settled
    speed, _ = d.command(state(0.0), 0.5, 0.8, now=0.0)
    assert speed == 0.0
    there = state(math.degrees(d.q_sent) - math.degrees(STEER_REACHED_RAD) / 2)
    assert d.seen(there)["applied"]["curvature_inv_m"] == pytest.approx(0.8 * d.track_k, abs=0.02)
    speed, _ = d.command(there, 0.5, 0.8, now=0.1)
    assert speed == 0.5
    d.leg()
    assert d.seen(there)["applied"]["curvature_inv_m"] == math.inf  # a new leg settles on its own target


def test_a_motor_that_stops_short_is_pushed_and_then_driven_as_it_stands():
    d, short, now, speed = drive(), 4.0, 0.0, 0.0
    d.seen(state(0.0))
    d.command(state(0.0), 0.5, 0.5, now=0.0)
    stood = state(math.degrees(d.q_sent) - short)
    ratios = []
    while speed == 0.0 and now < 10.0:
        now += 0.05
        d.seen(stood)
        speed, ratio = d.command(stood, 0.5, 0.5, now=now)
        ratios.append(sent_deg(ratio))
    assert speed == 0.5 and 2.0 < now < 6.0 and d.as_is
    assert max(ratios) - math.degrees(d.q_sent) == pytest.approx(6.0, abs=0.1)
    assert d.short["stood_deg"] == pytest.approx(math.degrees(d.q_sent) - short, abs=0.02)


def test_a_turn_slows_to_where_a_scan_is_still_placed():
    turn = {"yaw_rate_max_rad_s": 0.05, "lag_mps": 0.0, "margin_rad": 0.0, "kappa_map_inv_m": 10.0}
    d = drive()
    d.seen(state(0.0))
    d.command(state(0.0), 0.5, 1.0, now=0.0)
    there = state(math.degrees(d.q_sent), scan_turn=turn)
    d.seen(there)
    speed, _ = d.command(there, 0.5, 1.0, now=0.1)
    assert speed * LIMITS["forward_mps"] == pytest.approx(0.9 * 0.05 / d.track_k, rel=0.05)
    assert d.command(state(math.degrees(d.q_sent)), 0.5, 1.0, now=0.2)[0] == 0.5


def test_a_stand_after_a_lost_state_settles_within_3_degrees_again():
    # Codex r1: the stop left the rolling's 6 deg open, and the truck went off 4.5 deg short
    d = drive()
    d.seen(state(0.0))
    d.command(state(0.0), 0.5, 0.5, now=0.0)
    there = state(math.degrees(d.q_sent))
    d.seen(there)
    assert d.command(there, 0.5, 0.5, now=0.1)[0] == 0.5
    d.stop()
    short = state(math.degrees(d.q_sent) - 4.5)
    d.seen(short)
    assert d.command(short, 0.5, 0.5, now=0.7)[0] == 0.0


def test_the_wheel_an_odometry_turns_on_is_the_bridges():
    """``LinkOdometry`` (the map build) and the bridge's permit run one play operator: the same steering at every STATE."""
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    from types import SimpleNamespace

    import bridge_scan as bs

    link = sl.from_spec(sl.load(use="loose").spec())
    permit = SimpleNamespace(steer_link=sl.load(use="loose"), _link_base=STEER.wheelbase_m, _link_wheel=None,
                             odo=SimpleNamespace(cfg=SimpleNamespace(steering=STEER)))
    odo = sl.LinkOdometry(link, STEER)
    for deg in (0.0, 5.0, 13.4, 9.0, -2.0, -16.0, -10.0, 3.0):
        q = math.radians(deg)
        odo.measured(q)
        want, permit._link_wheel = bs.ScanPermit._through_link(permit, q)
        assert odo.odometry_angle(q) == pytest.approx(want)
    assert not odo.valid(math.nan) and math.isnan(odo.odometry_angle(math.nan))


def test_an_old_state_leaves_the_odometrys_wheel_where_it_was():
    """A reconnect's old STATE (Codex r2 P2-4): the bridge drops it before the link's history, the build does too."""
    from types import SimpleNamespace

    from forklift_core.live.odom_history import odometry_step

    odo = sl.LinkOdometry(sl.load(use="loose"), STEER)
    reasons = iter(["ok", "ok", "time_not_increasing", "ok"])
    base = SimpleNamespace(update=lambda *a, **k: SimpleNamespace(reason=next(reasons), continuity_broken=False))
    seen = []
    for deg in (0.0, -9.0, -16.08, -9.0):
        odometry_step(base, SimpleNamespace(fault_flags=0, steering_rad=math.radians(deg), mcu_time_us=0, boot_id=1,
                                            wheel_count_left=0, wheel_count_right=0), odo)
        seen.append(math.degrees(odo.wheel))
    assert seen[2] == pytest.approx(seen[1]) and seen[3] == pytest.approx(seen[1])


@pytest.mark.parametrize(("ratio", "mps"), [(0.02, 0.09), (-0.02, -0.09), (0.0, 0.0), (0.5, 0.25), (-1.0, -0.25)])
def test_a_command_to_move_is_never_slower_than_the_truck_rolls(ratio, mps):
    """Truck day 2026-12-22: at 0.042 m/s the wheels never turned (goto_run5)."""
    d = drive()
    d.seen(state(0.0))
    d.command(state(0.0), ratio, 0.0, now=0.0)
    there = state(math.degrees(d.q_sent))
    d.seen(there)
    speed, _ = d.command(there, ratio, 0.0, now=0.1)
    assert speed * (LIMITS["forward_mps"] if ratio >= 0 else LIMITS["reverse_mps"]) == pytest.approx(mps)
