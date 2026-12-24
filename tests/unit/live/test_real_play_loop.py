"""The real loop's side of the fixed play compensation (docs/plans/2026-12-12-real-play-compensation.md section 6,
PR-1b): the odometry turning with the wheel side, lost readings, the wheel-side curvature the drive permission reads,
the standstill hook."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live.odom_history import odometry_step
from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.real_play import RealPlayModel, play_for_vehicle
from forklift_core.plant.real_vehicle import RealOdometry, load_real_vehicle

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tests/unit/plant"))
from test_real_play import entry  # noqa: E402

CFG = load_real_vehicle(ROOT / "config/real/vehicle.yaml")
UP, DOWN = 0.040, 0.030


class _Odo:
    def __init__(self, broken=False):
        self.calls, self.broken = [], broken

    def update(self, t, boot, left, right, q, *, encoder_cut):
        self.calls.append(q)
        return SimpleNamespace(pose=(0.0, 0.0, 0.0), continuity_broken=self.broken, reason=None)


def _state(q, flags=0, t=1000, counts=(0, 0)):
    return SimpleNamespace(mcu_time_us=t, boot_id=7, wheel_count_left=counts[0], wheel_count_right=counts[1],
                           steering_rad=q, fault_flags=int(flags))


def known_play():
    p = RealPlayModel(play_for_vehicle(entry(), CFG))
    p.segment(direction=1, loaded=False)
    q = 0.0
    p.measured(q)
    while q < p.comp.full_play_upper_rad + 0.005:
        q += 0.005
        p.measured(q)
    return p, q


def test_without_play_the_odometry_reads_the_motor_q():
    o = _Odo()
    odometry_step(o, _state(0.2))
    assert o.calls == [0.2]


def test_with_play_on_and_contact_known_the_odometry_turns_with_the_wheel():
    p, q = known_play()
    o = _Odo()
    odometry_step(o, _state(q), play=p)
    assert o.calls[-1] == pytest.approx(q - UP)


def test_with_play_off_or_contact_unknown_the_odometry_reads_the_motor_q():
    p, q = known_play()
    p.segment(direction=1, loaded=True)  # not listed: off
    o = _Odo()
    odometry_step(o, _state(q), play=p)
    assert o.calls[-1] == pytest.approx(q)
    p2 = RealPlayModel(play_for_vehicle(entry(), CFG))
    p2.segment(direction=1, loaded=False)
    odometry_step(o, _state(0.1), play=p2)
    assert o.calls[-1] == pytest.approx(0.1)


def test_every_state_feeds_the_model():
    p, q = known_play()
    o = _Odo()
    odometry_step(o, _state(q - 0.1), play=p)  # down past the play: the wheel pushed down
    assert p.wheel(q - 0.1) == pytest.approx(q - 0.1 + DOWN)
    assert o.calls[-1] == pytest.approx(q - 0.1 + DOWN)


def test_an_invalid_steering_or_a_broken_step_makes_the_contact_unknown():
    p, q = known_play()
    odometry_step(_Odo(), _state(q, flags=FaultFlag.STEER_SENSOR_INVALID), play=p)
    assert not p.contact_known
    p, q = known_play()
    odometry_step(_Odo(broken=True), _state(q), play=p)  # a gap, a new boot, an encoder cut
    assert not p.contact_known


def test_the_real_odometry_turns_less_with_the_wheel_side():
    p, q = known_play()
    motor, wheel = RealOdometry(CFG, max_gap_s=0.5), RealOdometry(CFG, max_gap_s=0.5)
    counts = 0
    for i in range(50):
        counts += 40
        st = _state(q, t=1000 + i * 10000, counts=(counts, counts))
        odometry_step(motor, st)
        odometry_step(wheel, st, play=p)
    assert 0.0 < wheel.pose[2] < motor.pose[2]
    ratio = CFG.steering.curvature(q - UP) / CFG.steering.curvature(q)
    assert wheel.pose[2] / motor.pose[2] == pytest.approx(ratio, rel=1e-6)


def test_the_held_wheel_curvature():
    kin = RealKinematics(CFG)
    assert kin.held_wheel_curvature((0.2,)) == pytest.approx(kin.held_curvature((0.2,)))
    p, q = known_play()
    kin.play = p
    assert kin.held_wheel_curvature((q,)) == pytest.approx(CFG.steering.curvature(q - UP))
    p.segment(direction=1, loaded=True)  # off
    assert kin.held_wheel_curvature((q,)) == pytest.approx(kin.held_curvature((q,)))
    assert kin.held_wheel_curvature((float("nan"),)) is None


def _yaw_oks(q_motor, v, v_scan, kappa_max, *, dt=0.05, n=6, steering_rad=None, curvature=None):
    from forklift_core.live.odom_history import odom_entry
    from forklift_core.live.real_teleop import EncoderSpeedParams

    kin = RealKinematics(CFG)
    params = EncoderSpeedParams(radius_m=CFG.wheel_radius_m, counts_per_rev=CFG.counts_per_wheel_rev,
                                track_m=CFG.track_m, kappa_max=max(abs(k) for k in CFG.steering.curvature_range),
                                steering=CFG.steering,
                                steering_rate_rad_s=float(CFG.steering_control["steering_rate_rad_s"]),
                                axle_accel_mps2=0.5, max_age_s=0.1, dt_min_s=0.02, dt_max_s=0.2)  # real_run's
    cap = CFG.auto_command_curvature_range[1]
    left, right = kin.command(v, cap if curvature is None else curvature).wheel_rates_rad_s  # AUTO's cap, or given
    cpr, cl, prev, oks = CFG.counts_per_wheel_rev, [0.0, 0.0], None, []
    for i in range(n):
        cl = [cl[0] + left * dt * cpr[0] / (2 * math.pi), cl[1] + right * dt * cpr[1] / (2 * math.pi)]
        st = _state(q_motor, t=1000 + i * int(dt * 1e6), counts=(int(round(cl[0])), int(round(cl[1]))))
        e, prev = odom_entry(st, SimpleNamespace(pose=(0.0, 0.0, 0.0), continuity_broken=False, reason=None), hi_s=i * dt,
                             delay_b=0.005, state_delay_s=0.02, prev=prev, has_history=i > 0, params=params,
                             v_scan_mps=v_scan, kappa_max=kappa_max, steering_rad=steering_rad)
        oks.append((e[5], e[6]))
    return oks[1:]


@pytest.mark.parametrize("dt", [0.01, 0.05])
@pytest.mark.parametrize("v_max,v", [(0.15, 0.115), (0.15, 0.15), (0.2, 0.1), (0.2, 0.2), (0.3, 0.1), (0.3, 0.3),
                                     (0.4, 0.2), (0.4, 0.3)])
def test_scan_acceptance_at_the_full_turn_is_todays_with_the_wheel_estimate(v_max, v, dt):
    """odom_entry's bounds at the operating kappa_max (the AUTO cap) and v_scan (1.5 x max speed): a batch at the
    cap's wheel curvature with the motor q past the cap's angle by the half, the bound widened around the wheel
    estimate (the real loop passes it), is accepted or refused exactly as today with the motor at the cap's angle --
    the motor q alone refused 6 of 50 at 0.115 m/s, 10 ms (Codex PR-1b r2 P2)."""
    cap = CFG.auto_command_curvature_range[1]
    q_auto = CFG.steering.angle(cap)
    today = _yaw_oks(q_auto, v, 1.5 * v_max, cap, dt=dt, n=50)
    assert _yaw_oks(q_auto + 0.0585, v, 1.5 * v_max, cap, dt=dt, n=50, steering_rad=q_auto) == today


def test_the_b_and_c_stop_bounds_cover_the_wheel_range():
    """B and C widen the measured and commanded q by STEERING_BACKLASH_RAD (plus the response): the wheel range
    [q - h_up, q + h_down] lies inside it whatever entry the parser takes (halves <= backlash / 2), so neither bound
    changes for the compensation (plan D2b)."""
    from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD

    for up, down in ((0.0585, 0.0585), (0.0585, 0.0), (0.01, 0.05)):
        c = play_for_vehicle(entry(half_up_rad=up, half_down_rad=down, full_play_upper_rad=max(up + down, 0.01)), CFG)
        p = RealPlayModel(c)
        lo, hi = p.wheel_range(0.2)
        assert 0.2 - STEERING_BACKLASH_RAD <= lo and hi <= 0.2 + STEERING_BACKLASH_RAD


def test_a_reading_outside_the_map_still_breaks_the_odometry():
    """Codex PR-1b r3 P2: q past the steering map's end is steering_invalid with or without the play -- the wheel
    estimate (inside the map) must not hide it -- and the contact side becomes unknown."""
    p, q = known_play()
    end = CFG.steering.angle_range[1]
    motor, wheel = RealOdometry(CFG, max_gap_s=0.5), RealOdometry(CFG, max_gap_s=0.5)
    for i, qq in enumerate((q, q, end + 0.005)):
        st = _state(qq, t=1000 + i * 10000, counts=(i * 10, i * 10))
        a, b = odometry_step(motor, st), odometry_step(wheel, st, play=p)
    assert a.continuity_broken and b.continuity_broken
    assert not p.contact_known


def test_the_loop_waits_on_wait_frames_for_a_new_segment(monkeypatch):
    """Codex PR-1b r2-r3 P2: a request for another segment than the gate holds, before the standstill is confirmed,
    goes out as the wait frame (wheels 0 at once), not a DRIVE decaying from the old speed; once the gate holds the
    segment the AUTO DRIVE comes back."""
    from dataclasses import replace

    from forklift_core.live import real_autonomy as ra
    from forklift_core.mcu_link.messages import Drive
    from forklift_core.plant.real_play import PlayCompensation

    import real_loop_rig as rig

    r = rig.Rig(frames=True)
    r.start()
    r.submit()
    for _ in range(4000):
        r.tick()
        if r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None and r.loop.book.confirmed.speed_mps:
            break
    else:
        raise AssertionError("not driving")
    comp = PlayCompensation(0.0, 0.0, 0.01, 1.0, frozenset(), (-1.0, 1.0))  # every condition off: the gate only
    play = RealPlayModel(comp)
    monkeypatch.setattr(rig.KIN, "play", play)
    monkeypatch.setattr(r.core.hooks, "play_standing", lambda: False, raising=False)
    play.condition = "unloaded_reverse"  # the truck drives forward: another segment, not confirmed standing
    k = len(r.transport.sent)
    recs = [r.tick() for _ in range(5)]
    assert all((x.branch, x.reason) == ("wait", "play_segment") for x in recs)
    assert not [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive) and m.left_wheel_rad_s]
    play.condition = "unloaded_forward"
    for _ in range(200):
        if r.tick().branch == "auto":
            break
    else:
        raise AssertionError("no AUTO DRIVE after the gate holds the segment")
