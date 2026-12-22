"""The measured steering play in the place of ``RealKinematics.play`` (docs/plans/2026-12-22-operating-link-play.md 1)."""

import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live.odom_history import odometry_step
from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.plant import steer_link as sl
from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.link_play import LinkPlay
from forklift_core.plant.real_vehicle import load_real_vehicle

VEHICLE = load_real_vehicle(Path(__file__).resolve().parents[3] / "config/real/vehicle.yaml")
LINK, MAP = sl.load(use="loose"), VEHICLE.steering
rad = math.radians


def mapped(wheel):
    """The steering-map angle of a table wheel angle."""
    return MAP.angle(math.tan(wheel) / MAP.wheelbase_m)


def play(*readings):
    p = LinkPlay(LINK, MAP)
    for q in readings:
        p.measured(rad(q))
    return p


def test_the_first_reading_is_the_middle_of_the_band_with_the_side_unknown():
    p = play(-9.0)
    assert p.wheel(rad(-9.0)) == pytest.approx(mapped(sl.middle(LINK, rad(-9.0))))
    assert p.contact_known and not p.side_known  # the estimate steers from the first reading on (Codex r2 P1-A)


def test_before_any_reading_the_wheel_is_the_middle_at_the_angle_asked_about():
    p = play()
    assert p.wheel(rad(-9.0)) == pytest.approx(mapped(sl.middle(LINK, rad(-9.0))))
    assert not p.side_known
    p.measured(rad(9.0))  # what was asked about left no trace
    assert p.wheel(rad(9.0)) == pytest.approx(mapped(sl.middle(LINK, rad(9.0))))


def test_the_side_is_known_once_the_motor_has_turned_past_the_band():
    p = play(-9.0, -7.0)
    assert not p.side_known
    for q in range(-6, 13):
        p.measured(rad(q))
    assert p.side_known and p.wheel(rad(12.0)) == pytest.approx(mapped(LINK.branch(0, rad(12.0))))
    p.measured(rad(11.5))  # a small way back: the wheel stays, and is still known
    assert p.side_known and p.wheel(rad(11.5)) == pytest.approx(
        mapped(LINK.step(LINK.branch(0, rad(12.0)), rad(11.5))))


def test_the_wheel_range_is_every_wheel_the_history_allows():
    """The standing steer ends when all of them are within its tolerance (Codex impl r1 P2): first reading 0 deg, asked
    straight -- the estimate is within 0.02 rad, the lower end is not."""
    lo, hi = play(0.0).wheel_range(0.0)
    assert (lo, hi) == pytest.approx((mapped(LINK.branch(0, 0.0)), mapped(LINK.branch(1, 0.0))))
    assert lo < -0.02 < play(0.0).wheel(0.0)
    p = play(*range(-9, 13))
    assert p.wheel_range(rad(12.0)) == pytest.approx((p.wheel(rad(12.0)),) * 2)
    p.lost()
    assert p.wheel_range(rad(-9.0)) == pytest.approx((mapped(LINK.branch(0, rad(-9.0))), mapped(LINK.branch(1, rad(-9.0)))))
    assert all(math.isnan(w) for w in p.wheel_range(math.nan))


def test_a_gap_keeps_the_wheel_and_forgets_the_side():
    p = play(*range(-9, 13))
    before = p.wheel(rad(12.0))
    p.lost()
    p.measured(rad(12.0))
    assert p.wheel(rad(12.0)) == pytest.approx(before) and not p.side_known


def test_undo_takes_back_the_reading_with_the_wheel_and_the_side():
    p = play(*range(-9, 13))
    before = p.wheel(rad(12.0))
    p.measured(rad(-12.0))
    p.undo()
    assert p.wheel(rad(12.0)) == pytest.approx(before) and p.side_known
    p.lost()  # an old STATE without its steering
    p.undo()
    assert p.wheel(rad(12.0)) == pytest.approx(before) and p.side_known
    p = play(-9.0)
    p.undo()
    assert not p.side_known and p.wheel(rad(5.0)) == pytest.approx(mapped(sl.middle(LINK, rad(5.0))))


def test_asking_changes_nothing():
    p = play(-9.0, 9.0)
    before = p.wheel(rad(9.0))
    p.motor_target(rad(-10.0), rad(9.0)), p.command_wheel(rad(-25.0)), p.wheel_range(rad(-20.0)), p.wheel(rad(-20.0))
    assert p.wheel(rad(9.0)) == before


@pytest.mark.parametrize("k", [0.3616, 0.300, 0.05, -0.05, -0.300, -0.3616])
@pytest.mark.parametrize("start", [-20.0, 0.0, 20.0])
def test_the_motor_target_puts_the_wheels_on_the_asked_curvature(k, start):
    p = play(start)
    m = p.motor_target(MAP.angle(k), rad(start))
    assert abs(m) <= rad(30.0)
    assert MAP.curvature(p.command_wheel(m)) == pytest.approx(k, abs=math.tan(sl.ClientSteer.HOLD_RAD) / 0.66 * 1.1)


def test_new_targets_stay_within_30_degrees():
    """A hold past them never comes here: the core keeps its steering command (test_core_real_play)."""
    assert play(0.0).motor_target(rad(35.0), 0.0) == pytest.approx(rad(30.0))
    p = play(0.0, 35.7)
    assert p.motor_target(MAP.angle(0.30), rad(35.7)) < rad(30.0)  # back into the range


@pytest.mark.parametrize("q", [35.7, -35.0])
def test_past_the_crossing_of_the_branches_the_wheel_stays_between_them(q):
    """Past +30.9 / -31.5 deg the end slopes cross (0.04 deg apart at +35.7, where goto_run5's motor went; 0.7 at -35)."""
    lo, hi = sorted((LINK.branch(0, rad(q)), LINK.branch(1, rad(q))))
    for start in (-30.0, 30.0):
        assert mapped(lo) - 1e-9 <= play(start, q).wheel(rad(q)) <= mapped(hi) + 1e-9


@pytest.mark.parametrize("q", [math.nan, math.inf, rad(46.0), rad(-46.0)])
def test_an_unreadable_angle_is_invalid_through_the_table_not_straight(q):
    """Lead, 2026-12-22."""
    p = play(9.0)
    kin = RealKinematics(VEHICLE, link=LINK)
    kin.play.measured(rad(9.0))
    assert not p.valid(q)
    assert math.isnan(p.wheel(q)) and math.isnan(p.command_wheel(q))
    assert kin.held_wheel_curvature((q,)) is None
    drive = kin.finalize(kin.command(0.1, 0.1), (q,))
    assert (drive.speed_mps, drive.wheel_rates_rad_s) == (0.0, (0.0, 0.0))
    assert not p.valid(p.odometry_angle(q))


def test_the_odometry_step_feeds_it():
    class Odo:
        def __init__(self):
            self.angles, self.reason, self.broken = [], None, False

        def update(self, _t, _boot, _left, _right, angle, encoder_cut):
            self.angles.append(angle)
            return SimpleNamespace(reason=self.reason, continuity_broken=self.broken)

    def state(q, flags=0):
        return SimpleNamespace(fault_flags=flags, steering_rad=rad(q), mcu_time_us=1, boot_id=1, wheel_count_left=0,
                               wheel_count_right=0)

    odo, p = Odo(), play(*range(-9, 13))
    odometry_step(odo, state(12.0), p)
    assert odo.angles[-1] == pytest.approx(mapped(LINK.branch(0, rad(12.0))))
    odo.reason = "time_not_increasing"
    odometry_step(odo, state(-12.0), p)
    assert p.side_known and p.wheel(rad(12.0)) == pytest.approx(mapped(LINK.branch(0, rad(12.0))))
    odo.reason, odo.broken = None, True
    odometry_step(odo, state(12.0), p)
    p.measured(rad(12.0))
    assert not p.side_known
    odometry_step(odo, state(12.0, int(FaultFlag.STEER_SENSOR_INVALID)), p)
    assert math.isnan(odo.angles[-1])


def test_the_kinematics_take_the_table_only_when_given():
    assert RealKinematics(VEHICLE).play is None
    kin = RealKinematics(VEHICLE, link=LINK)
    q = rad(-9.0)
    kin.play.measured(q)
    want = math.tan(sl.middle(LINK, q)) / 0.66
    assert kin.held_wheel_curvature((q,)) == pytest.approx(want)
    assert kin.held_curvature((q,)) == pytest.approx(MAP.curvature(q))
    drive = kin.finalize(kin.command(0.1, -0.1), (q,))
    assert drive.steering_rad == (q,) and drive.curvature_inv_m == pytest.approx(want)


# --- how far the wheels may really be from the estimate (2b) ----------------------------------------------------------
def test_the_curvature_band_is_the_whole_play_whatever_the_history():
    """Codex 2b r1 P1: the side is known from the motor's way, but the floor may push the standing wheel across the play
    with the motor held: -9 deg reached from above estimates -0.090 1/m, the other branch is -0.215."""
    p = play(0.0)
    for q in range(-1, -10, -1):
        p.measured(rad(q))
    assert p.side_known
    lo, hi = p.curvature_band(rad(-9.0))
    assert (lo, hi) == pytest.approx(sl.wheel_curvature_band(LINK, rad(-9.0), MAP.wheelbase_m))
    for b in (0, 1):
        assert lo < math.tan(LINK.branch(b, rad(-9.0))) / MAP.wheelbase_m < hi


def test_the_curvature_band_spans_the_angles_the_motor_may_be_at():
    """Codex 2b r1 P2: measured +12.5 deg with +14.2 still being turned to."""
    p, L = play(12.5), MAP.wheelbase_m
    lo, hi = p.curvature_band(rad(12.5), rad(14.2))
    assert lo == pytest.approx(sl.wheel_curvature_band(LINK, rad(12.5), L)[0])
    assert hi == pytest.approx(sl.wheel_curvature_band(LINK, rad(14.2), L)[1])
    assert p.curvature_band(rad(12.5), math.nan) == pytest.approx(p.curvature_band(math.nan))


def test_an_angle_not_read_may_be_any_the_motor_is_sent_to():
    lo, hi = play(-9.0).curvature_band(math.nan)
    ends = [sl.wheel_curvature_band(LINK, q, MAP.wheelbase_m) for q in (rad(-30.0), rad(30.0))]
    assert (lo, hi) == pytest.approx((min(b[0] for b in ends), max(b[1] for b in ends)))


def test_the_strongest_curvature_behind_a_cap_is_the_strong_trucks_at_the_farthest_motor_target():
    """+-0.3616 asked: the motor goes to +28.2, or to -16.5 / -19.9 deg; the strong truck turns 0.528 1/m there."""
    p = LinkPlay(LINK, MAP)
    assert p.curvature_max(0.3616) == pytest.approx(0.528, abs=2e-3)
    q = min(sl.inverse(LINK.up, -math.atan(0.3616 * MAP.wheelbase_m)),
            sl.inverse(LINK.down, -math.atan(0.3616 * MAP.wheelbase_m)))
    assert p.curvature_max(0.3616) == pytest.approx(-sl.wheel_curvature_band(LINK, q, MAP.wheelbase_m)[0])
    assert p.curvature_max(5.0) == pytest.approx(-sl.wheel_curvature_band(LINK, rad(-30.0), MAP.wheelbase_m)[0])  # cut


def test_the_widest_slack_is_never_under_any_asks():
    p, worst = LinkPlay(LINK, MAP), LinkPlay(LINK, MAP).slack_max()
    for start in (-30, -9, 0, 9, 30):
        for step in (-3, 3):
            q = start
            while -30 <= q <= 30:
                p.measured(rad(q))
                lo, hi = p.curvature_band(rad(q))
                k = MAP.curvature(p.wheel(rad(q)))
                assert lo <= k <= hi and max(hi - k, k - lo) <= worst + 1e-9
                q += step
        p.lost()
    assert 0.1 < worst < 0.25
