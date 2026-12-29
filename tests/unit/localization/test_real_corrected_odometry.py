"""The real odometry's corrected pose (real odometry plan 2026-12-09 v5.1 3.0-3.2, 5.1; PR-2a)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from forklift_core.localization.real_corrected_odometry import CorrectedTurn, CorrectedTurnConfig
from forklift_core.localization.real_gyro_yaw import RealGyroYaw
from forklift_core.plant.real_vehicle import RealOdometry, load_real_vehicle

VEHICLE = Path(__file__).resolve().parents[3] / "config" / "real" / "vehicle.yaml"
G = 9.80665
NS = 1_000_000_000
BIAS = np.array([0.002, -0.001, 0.003])


class Truck:
    """A truck on the real config: STATE at 100 Hz, gyro and accelerometer at 200 Hz; ``rx_delay_s`` is the STATE's
    receipt delay and ``gyro_delay_s`` how late the gyro samples are handed over."""

    def __init__(self, *, corrected: bool, gyro_delay_s: float = 0.0, cfg: CorrectedTurnConfig | None = None,
                 tau_b_s: float | None = None):
        self.cfg = load_real_vehicle(VEHICLE)
        from forklift_core.localization.real_gyro_yaw import GyroYawConfig
        self.gyro = RealGyroYaw(GyroYawConfig() if tau_b_s is None else GyroYawConfig(tau_b_s=tau_b_s))
        self.turn = CorrectedTurn(self.gyro, cfg) if corrected else None
        self.odo = RealOdometry(self.cfg, max_gap_s=0.2, corrected=self.turn)
        self.t = 0.0
        self.counts = [0.0, 0.0]
        self.yaw = 0.0
        self.gyro_delay = gyro_delay_s
        self.pending: list[tuple[float, np.ndarray]] = []
        self.gyro_bias = BIAS.copy()

    def run(self, seconds: float, *, speed=0.0, q=0.0, yaw_rate=None, drive_zero=None, wheel_scale=(1.0, 1.0),
            rx_batch=1, q_path=None, gyro_extra=0.0):
        """Drive ``seconds``: wheel speed (m/s), steering q (or ``q_path(t)``), true yaw rate (default: the
        steering's curvature x speed)."""
        r = self.cfg.wheel_radius_m[0]
        cpr = self.cfg.counts_per_wheel_rev[0]
        steps = int(round(seconds / 0.01))
        batch = []
        for _ in range(steps):
            for k in range(2):  # two gyro samples per STATE
                tg = self.t + k * 0.005
                q_now = q_path(tg) if q_path else q
                rate = yaw_rate if yaw_rate is not None else (self.cfg.steering.curvature(q_now) or 0.0) * speed
                self.pending.append((tg + self.gyro_delay, np.array([0, 0, rate + gyro_extra]) + self.gyro_bias, tg))
            self.t += 0.01
            q_now = q_path(self.t) if q_path else q
            rate = yaw_rate if yaw_rate is not None else (self.cfg.steering.curvature(q_now) or 0.0) * speed
            self.yaw += rate * 0.01
            for i in range(2):
                self.counts[i] += speed * wheel_scale[i] * 0.01 / r * cpr / (2 * math.pi)
            batch.append((self.t, q_now, int(self.counts[0]) % 2**32, int(self.counts[1]) % 2**32))
            if len(batch) >= rx_batch:
                rx = self.t + 0.002
                self._hand_gyro(rx)
                for t_s, qq, cl, cr in batch:  # each STATE with its own counts (Codex r2 P3)
                    dz = drive_zero if drive_zero is not None else speed == 0.0
                    self.odo.update(int(round(t_s * 1e6)), 1, cl, cr, qq, rx_ns=int(rx * NS), drive_zero=dz)
                batch = []

    def _hand_gyro(self, now_s: float):
        keep = []
        for arrive, w, acq in self.pending:
            if arrive <= now_s:
                if self.turn is not None:
                    self.gyro.push_gyro(int(round(acq * NS)), w, rx_ns=int(round(arrive * NS)))
                    self.gyro.push_accel(int(round(acq * NS)), (0.0, 0.0, G))
            else:
                keep.append((arrive, w, acq))
        self.pending = keep


def test_the_legacy_pose_is_the_same_with_and_without_the_corrected_turn():
    a, b = Truck(corrected=False), Truck(corrected=True)
    for tr in (a, b):
        tr.run(2.0)
        tr.run(5.0, speed=0.3, q=0.2)
        tr.run(3.0, speed=-0.2, q=-0.1)
    assert a.odo.pose == b.odo.pose  # byte for byte: the travel judgements read this one
    assert a.odo.corrected_pose == a.odo.pose


def test_before_the_first_bias_the_corrected_pose_turns_with_the_steering():
    tr = Truck(corrected=True)
    tr.run(1.0, speed=0.3, q=0.2)  # moving from the start: no still block yet
    assert tr.turn.counts["gyro"] == 0 and tr.turn.steer_reasons.get("no_bias")
    assert tr.odo.corrected_pose == pytest.approx(tr.odo.pose)


def test_with_the_gyro_the_corrected_heading_follows_the_true_yaw_when_the_steering_lies():
    # the steering reads 0.2 rad but the truck turns at half its curvature (play, table error): the gyro is right
    tr = Truck(corrected=True)
    tr.run(2.0)  # a still block
    k = tr.cfg.steering.curvature(0.2)
    tr.run(5.0, speed=0.3, q=0.2, yaw_rate=0.5 * k * 0.3)
    tr.run(0.3)  # let the last intervals finalize
    assert tr.odo.corrected_pose[2] == pytest.approx(tr.yaw, abs=0.003)
    assert abs(tr.odo.pose[2] - tr.yaw) > 0.1  # the legacy pose believes the steering


def test_when_gyro_and_steering_agree_no_turn_is_added():
    # Codex round 4 P2-3: the same turn from both sources is not doubled
    tr = Truck(corrected=True)
    tr.run(2.0)
    tr.run(4.0, speed=0.3, q=0.3)
    tr.run(0.3)
    assert tr.odo.corrected_pose[2] == pytest.approx(tr.odo.pose[2], abs=0.003)


def test_batched_states_keep_their_mcu_spacing():
    tr = Truck(corrected=True)
    tr.run(0.05, rx_batch=5)  # the very first ones: each newer one shows the offset later than need be
    tr.turn.steer_reasons.pop("boundary", None)
    tr.run(1.95, rx_batch=5)  # five STATEs read together share a receipt time
    tr.run(3.0, speed=0.3, q=0.25, rx_batch=5)
    tr.run(0.3, rx_batch=5)
    assert tr.turn.steer_reasons.get("boundary", 0) == 0
    assert tr.odo.corrected_pose[2] == pytest.approx(tr.yaw, abs=0.003)


def test_a_late_gyro_waits_and_then_turns_a_gyro_that_stays_away_hands_over_to_the_steering():
    late = Truck(corrected=True, gyro_delay_s=0.05)
    late.run(2.0)
    late.run(2.0, speed=0.3, q=0.2)
    late.run(0.3)
    # the first 1.5 s stand before the block turn with the steering (no_bias); every later interval waits for the gyro
    assert late.turn.steer_reasons.get("timeout", 0) == 0 and late.turn.counts["gyro"] > 250
    gone = Truck(corrected=True)
    gone.run(3.0)  # the block forms on time
    gone.gyro_delay = 0.5  # then the gyro falls later than the 0.1 s timeout
    gone.run(1.0, speed=0.3, q=0.2)
    assert gone.turn.steer_reasons.get("timeout", 0) > 0


def test_the_steering_crossing_its_play_while_the_wheels_stand_is_marked():
    # plan 5.1: the KTH moves through the play with the wheels still, then the truck drives again
    tr = Truck(corrected=True, cfg=CorrectedTurnConfig(backlash_rad=0.117))
    tr.run(1.0, speed=0.2, q_path=lambda t: min(0.3, 0.3 * t))  # a turn left: the contact side becomes known
    assert not tr.turn.in_play
    t0 = tr.t
    tr.run(0.5, q_path=lambda t: 0.3 - 0.4 * (t - t0))  # standing; the KTH swings back right 0.2 rad
    assert tr.turn.seconds["in_play"] > 0.25  # the first 0.117 rad of the swing, at 0.4 rad/s
    assert not tr.turn.in_play  # past the play now


def test_a_break_makes_the_contact_side_unknown_again():
    tr = Truck(corrected=True)
    tr.run(1.0, speed=0.2, q_path=lambda t: min(0.3, 0.3 * t))
    assert not tr.turn.in_play
    tr.turn.note_break(False)
    assert tr.turn.in_play


def test_one_wheel_spinning_raises_the_differential_mark_and_keeps_the_distance():
    tr = Truck(corrected=True)
    tr.run(2.0)
    clean = Truck(corrected=True)
    clean.run(2.0)
    tr.run(2.0, speed=0.3, wheel_scale=(1.5, 1.0))
    clean.run(2.0, speed=0.3)
    assert tr.turn.slip_marks["differential"] > 50
    assert clean.turn.slip_marks["differential"] == 0
    # the distance is not clamped: the mean counted distance went into both poses
    assert tr.odo.pose[0] == pytest.approx(clean.odo.pose[0] * 1.25, rel=0.02)


def test_the_straight_correction_pulls_a_bias_step_back_only_with_a_measured_zero():
    def run(q0):
        # a truck without play (the test truck turns exactly with q): the zero of either side is q0
        tr = Truck(corrected=True, cfg=CorrectedTurnConfig(q0_rad=q0, backlash_rad=0.0), tau_b_s=20.0)
        tr.run(2.0)
        t0 = tr.t  # standing, the steering swings 0 -> 0.15 -> 0: the contact side is known, and past the play at 0
        tr.run(1.0, q_path=lambda t: 0.15 - abs(0.3 * (t - t0) - 0.15))
        tr.run(2.0)
        tr.gyro_bias = BIAS + np.array([0, 0, 0.005])  # the bias steps after the block
        tr.run(60.0, speed=0.3, q=0.0)
        return abs(tr.gyro.bias[2] - (BIAS[2] + 0.005))
    assert run(0.0) < 0.0005  # corrected towards the new bias
    assert run(None) == pytest.approx(0.005, abs=1e-9)  # no measured zero: stops only


def test_an_error_in_the_corrected_path_leaves_the_legacy_update_and_keeps_the_distance(monkeypatch):
    a, b = Truck(corrected=False), Truck(corrected=True)
    for tr in (a, b):
        tr.run(2.0)
    def boom(*args, **kwargs):
        raise RuntimeError("injected")
    monkeypatch.setattr(b.turn, "interval", boom)
    for tr in (a, b):
        tr.run(1.0, speed=0.3, q=0.1)
    assert a.odo.pose == b.odo.pose
    assert b.turn.errors == 100 and b.odo.corrected_pose == pytest.approx(b.odo.pose)


def test_adjacent_intervals_share_their_host_boundary():
    tr = Truck(corrected=True)
    tr.run(2.0, rx_batch=4)
    spans = []
    real = tr.gyro.yaw
    def spy(t0, t1, snap=None, **kw):
        spans.append((t0, t1))
        return real(t0, t1, snap, **kw)
    tr.gyro.yaw = spy
    tr.run(1.0, speed=0.3, q=0.2, rx_batch=4)
    tr.run(0.3, rx_batch=4)
    done = sorted(set(spans))
    assert len(done) > 90 and tr.turn.errors == 0
    assert all(done[i][1] == done[i + 1][0] for i in range(len(done) - 1))


@pytest.mark.parametrize("waited_s", [0.03, 0.3, 1.0])
def test_the_first_states_having_waited_to_be_read_does_not_keep_the_gyro_out(waited_s):
    """The truck, 2026-12-28, 13 of 13 runs: the first STATE the program read was 0.93 to 1.05 s old. At 1 ms per s the offset was
    still 0.34 to 0.42 s late ten minutes on, no sample ever covered an interval in time, and the wheels turned the truck."""
    tr = Truck(corrected=True)
    n = int(round(waited_s / 0.01))
    tr.run(n * 0.01, rx_batch=n)  # read at once, the oldest first
    tr.run(2.0)
    k = tr.cfg.steering.curvature(0.2)
    tr.run(3.0, speed=0.3, q=0.2, yaw_rate=0.5 * k * 0.3)
    tr.run(0.3)
    assert tr.turn.steer_reasons.get("timeout", 0) == 0
    assert tr.odo.corrected_pose[2] == pytest.approx(tr.yaw, abs=0.003)


def test_the_board_s_clock_is_the_soonest_read_state_of_the_last_ten_seconds():
    """A STATE is never read before it was sent: one read sooner after its MCU time than any shows the offset too late; one read
    later shows nothing until the sooner ones are 10 s old."""
    turn = CorrectedTurn(RealGyroYaw())
    late = [0.300, 0.290, 0.002, 0.002]
    for k, d in enumerate(late):
        turn.observe(10_000 * (k + 1), int(10_000_000 * (k + 1) + d * NS))
    assert turn._offset == pytest.approx(0.002 * NS)  # noqa: SLF001
    for k in range(4, 1504):
        turn.observe(10_000 * (k + 1), int(10_000_000 * (k + 1) + 0.022 * NS))
        assert turn._offset == pytest.approx((0.002 if k < 1004 else 0.022) * NS, abs=1e3)  # noqa: SLF001


@pytest.mark.parametrize("step_s", [-0.5, -0.05, -0.008, 0.008, 0.05, 0.5])
def test_the_clock_put_right_on_the_way_turns_the_truck_once(step_s):
    """Whichever way it goes and however far: the host times never go back, and no turn is lost or counted twice beyond the
    wheels' own over the step."""
    tr = Truck(corrected=True)
    tr.run(2.0)
    k = tr.cfg.steering.curvature(0.2)
    rate = 0.8 * k * 0.3  # the wheels say a quarter more
    tr.run(2.0, speed=0.3, q=0.2, yaw_rate=rate)
    # the board's clock against this computer's, by ``step_s`` at once (the window emptied: as if its 10 s had gone by)
    seen, real = [], tr.turn.observe

    def observe(mcu_us, rx_ns):
        real(mcu_us, rx_ns)
        tr.turn._offset += step_s * NS * max(0.0, 1.0 - max(0.0, tr.t - 4.2) / 1e-9)  # noqa: SLF001 -- wrong until 4.2 s
        tr.turn._obs[-1] = (tr.turn._obs[-1][0], tr.turn.host_ns(mcu_us))  # noqa: SLF001
        seen.append(tr.turn._last_host_ns)  # noqa: SLF001
    tr.turn.observe = observe
    tr.run(4.0, speed=0.3, q=0.2, yaw_rate=rate)
    tr.run(0.5)
    told = [s for s in seen if s is not None]
    assert told == sorted(told) and tr.turn.errors == 0
    assert tr.odo.corrected_pose[2] == pytest.approx(tr.yaw, abs=0.25 * rate * (0.2 + abs(step_s) + 0.3) + 0.003)


def test_an_interval_past_its_deadline_turns_with_the_steering_even_if_covered_later():
    tr = Truck(corrected=True)
    tr.run(2.0)
    # the interval ends 13 ms before its STATE's receipt on the host axis (offset 2 ms - half the 30 ms bound); a sample
    # 130 ms late covers it 117 ms after the receipt, past the 0.1 s deadline
    tr.gyro_delay = 0.13
    tr.run(1.0, speed=0.3, q=0.2)
    assert tr.turn.steer_reasons.get("timeout", 0) > 50


def test_intervals_queued_before_a_lift_motion_keep_the_gyro():
    tr = Truck(corrected=True, gyro_delay_s=0.04)
    tr.run(2.0)
    tr.run(0.5, speed=0.3, q=0.2)
    before = tr.turn.counts["gyro"]
    queued = len(tr.turn._queue)
    assert queued > 0
    r = tr.cfg.wheel_radius_m[0]
    tr.t += 0.01  # one STATE that reports the lift moving
    tr.odo.update(int(round(tr.t * 1e6)), 1, int(tr.counts[0]) % 2**32, int(tr.counts[1]) % 2**32, 0.2,
                  rx_ns=int((tr.t + 0.002) * NS), lift_moving=True)
    tr.run(0.3)
    assert tr.turn.counts["gyro"] >= before + queued - 1
    assert tr.turn.steer_reasons.get("axis_stale", 0) >= 1


def test_wheels_turning_opposite_ways_are_not_a_stand():
    tr = Truck(corrected=True)
    cpr, r = tr.cfg.counts_per_wheel_rev[0], tr.cfg.wheel_radius_m[0]
    one = 2 * math.pi * r / cpr
    tr.gyro_bias = BIAS + np.array([0, 0, 0.12])  # a constant turn on the spot
    for i in range(300):
        tr.t += 0.01
        tr._hand_gyro(tr.t + 0.002)
        for k in range(2):
            tr.pending.append((tr.t + k * 0.005, tr.gyro_bias.copy(), tr.t + k * 0.005))
        d = 1 if i % 2 else -1
        tr.counts[0] -= d
        tr.counts[1] += d
        tr.odo.update(int(round(tr.t * 1e6)), 1, int(tr.counts[0]) % 2**32, int(tr.counts[1]) % 2**32, 0.0,
                      rx_ns=int((tr.t + 0.002) * NS), drive_zero=True)
    assert tr.gyro.bias is None and one > 0


def test_a_re_reference_steering_point_feeds_the_play_detector():
    tr = Truck(corrected=True, cfg=CorrectedTurnConfig(backlash_rad=0.117))
    tr.run(1.0, speed=0.2, q_path=lambda t: min(0.3, 0.3 * t))
    assert not tr.turn.in_play
    tr.odo.update(int(round((tr.t + 0.01) * 1e6)), 1, int(tr.counts[0]) % 2**32, int(tr.counts[1]) % 2**32, 0.24,
                  rx_ns=int((tr.t + 0.012) * NS), reference_only=True)
    tr.t += 0.01
    assert tr.turn.in_play  # the steering reversed 0.06 rad (inside the play) on the re-reference sample


def test_a_straight_needs_both_ends_inside_the_band_not_their_mean():
    def straight_s(q_path):
        tr = Truck(corrected=True, cfg=CorrectedTurnConfig(q0_rad=0.0, backlash_rad=0.0))
        tr.run(2.0)
        tr.run(5.0, speed=0.3, q_path=q_path)
        tr.run(0.3)
        return tr.gyro.straight_s
    assert straight_s(lambda t: 0.0) > 4.5
    assert straight_s(lambda t: 0.03 if int(round(t * 100)) % 2 else -0.03) == 0.0  # ends at -0.03 / +0.03, mean 0


def test_with_play_the_straight_is_the_resting_sides_zero():
    # steering plan 3's q0 is the mean of the two approach directions; arriving from below (the motor turning +), the
    # wheels run straight at q0 + b/2, and arriving from above at q0 - b/2
    def straight_s(start, stop):
        tr = Truck(corrected=True, cfg=CorrectedTurnConfig(q0_rad=0.0, backlash_rad=0.1))
        tr.run(1.0, q=start)
        tr.run(2.0, q_path=lambda t: start + (stop - start) * min(1.0, max(0.0, t - 1.0)))  # standing, past the play
        tr.run(2.0, q=stop)  # the steering at rest: a bias block
        tr.run(3.0, speed=0.3, q=stop, yaw_rate=0.0)
        return tr.gyro.straight_s
    assert straight_s(-0.15, 0.05) > 2.0
    assert straight_s(0.15, -0.05) > 2.0
    assert straight_s(0.15, 0.05) == 0.0  # from above, 0.05 is not that side's straight


def test_an_error_while_applying_an_interval_loses_no_distance(monkeypatch):
    import forklift_core.localization.real_corrected_odometry as M
    tr = Truck(corrected=True)
    tr.run(2.0)
    real, calls = M.advance_arc, {"n": 0}
    def flaky(*args):
        calls["n"] += 1
        if calls["n"] == 3:
            raise RuntimeError("injected")
        return real(*args)
    monkeypatch.setattr(M, "advance_arc", flaky)
    tr.run(1.0, speed=0.3, q=0.0)
    monkeypatch.setattr(M, "advance_arc", real)
    tr.run(0.3)
    assert tr.turn.errors == 1
    assert tr.odo.corrected_pose[0] == pytest.approx(tr.odo.pose[0], abs=1e-9)


def test_a_reboot_does_not_integrate_the_same_host_time_twice():
    tr = Truck(corrected=True)
    tr.run(2.0)
    tr.run(0.5, speed=0.3, q=0.1)
    spans = []
    real = tr.gyro.yaw
    def spy(t0, t1, snap=None, **kw):
        spans.append((t0, t1))
        return real(t0, t1, snap, **kw)
    tr.gyro.yaw = spy
    rx = int((tr.t + 0.002) * NS)  # the last STATE of boot 1 and the first two of boot 2, read together
    tr.odo.update(int(round(tr.t * 1e6)), 1, int(tr.counts[0]) % 2**32, int(tr.counts[1]) % 2**32, 0.1, rx_ns=rx)
    for k, mcu in enumerate((5_000, 15_000)):
        tr.odo.update(mcu, 2, 100 + k, 100 + k, 0.1, rx_ns=rx)
    tr.run(0.3)
    done = sorted(set(spans))
    assert len(done) > 20 and tr.turn.errors == 0
    assert all(done[i][1] <= done[i + 1][0] for i in range(len(done) - 1))


def test_a_stopped_imu_does_not_feed_the_same_block_again():
    from forklift_core.localization.real_gyro_yaw import RealGyroYaw
    src = RealGyroYaw()
    for t in np.arange(0, 2.0, 0.005):
        src.push_gyro(int(round(t * NS)), BIAS)
        src.push_accel(int(round(t * NS)), (0, 0, G))
    for t in np.arange(0, 10.0, 0.01):  # the IMU stops at 2 s, the stand goes on
        src.note_still(int(round(t * NS)))
    assert len(src.blocks) == 1


def test_an_invalid_steering_reading_does_not_move_the_play_detector():
    tr = Truck(corrected=True, cfg=CorrectedTurnConfig(backlash_rad=0.117))
    tr.run(1.0, q=-0.0585)
    assert tr.turn.in_play
    tr.t += 0.01
    tr.odo.update(int(round(tr.t * 1e6)), 1, int(tr.counts[0]) % 2**32, int(tr.counts[1]) % 2**32, 5.0,
                  rx_ns=int((tr.t + 0.002) * NS))  # outside the steering map: steering_invalid
    tr.run(0.5, q=-0.0585)
    assert tr.turn.in_play


def test_batched_and_one_by_one_states_give_the_same_corrected_pose_and_bias():
    def run(batch):
        tr = Truck(corrected=True, cfg=CorrectedTurnConfig(q0_rad=0.0, backlash_rad=0.0), tau_b_s=5.0)
        tr.run(2.0, rx_batch=batch)
        tr.gyro_bias = BIAS + np.array([0, 0, 0.004])
        tr.run(5.0, speed=0.3, q=0.0, rx_batch=batch)
        tr.run(0.3, rx_batch=batch)
        return tr.odo.corrected_pose, tr.gyro.bias
    (p1, b1), (p4, b4) = run(1), run(4)
    # not bit-equal: a batch's earlier STATEs arrive later, so the host offset starts higher and slews down (1 ms/s),
    # shifting the integration windows by milliseconds; an interval using a bias without the corrections finalized
    # before it would differ by ~1.6e-3 rad/s here (Codex r2 P2-4)
    np.testing.assert_allclose(b1, b4, atol=1e-5)
    assert p1[2] == pytest.approx(p4[2], abs=1e-3)


def test_an_error_in_the_recovery_too_leaves_the_interval_queued_and_loses_no_distance(monkeypatch):
    import forklift_core.localization.real_corrected_odometry as M
    tr = Truck(corrected=True)
    tr.run(2.0)
    real, calls = M.advance_arc, {"n": 0}
    def flaky(*args):
        calls["n"] += 1
        if calls["n"] in (3, 4):  # the normal application, then the recovery's first step
            raise RuntimeError("injected")
        return real(*args)
    monkeypatch.setattr(M, "advance_arc", flaky)
    tr.run(1.0, speed=0.3, q=0.0)
    monkeypatch.setattr(M, "advance_arc", real)
    tr.run(0.3)
    assert tr.turn.errors >= 1
    assert tr.odo.corrected_pose[0] == pytest.approx(tr.odo.pose[0], abs=1e-9)


def test_axis_mixing_after_an_interval_does_not_take_its_gyro_away():
    from forklift_core.localization.real_gyro_yaw import GyroSnapshot
    tr = Truck(corrected=True)
    tr.run(2.0)
    snap = tr.gyro.snapshot()
    end = int(1.5 * NS)
    tr.gyro._mix_crossed_ns = end + 1  # crossed by a sample acquired after the interval's end
    assert tr.gyro.unavailable_since(snap, end) is None
    tr.gyro._mix_crossed_ns = end
    assert tr.gyro.unavailable_since(snap, end) == "axis_suspect"
