"""Online pose estimation pieces (docs/plans/2026-10-04-online-slam-closed-loop.md)."""

import math

import numpy as np
import pytest

from forklift_core.localization.slam_pose import (
    IncrementalWheelOdometry,
    LocalizationStale,
    SlamPoseEstimator,
    compose,
    invert,
)
from forklift_core.localization.wheel_odometry import (
    AckermannOdometryGeometry,
    integrate_wheel_odometry,
)

GEOMETRY = AckermannOdometryGeometry(0.64, 0.51, 0.135)


def _drive(n=600, seed=0):
    rng = np.random.default_rng(seed)
    stamps = np.arange(n) / 120.0
    rates = np.column_stack([np.full(n, 3.0), np.full(n, 3.1)]) + rng.normal(0, 0.1, (n, 2))
    steer = np.column_stack([np.linspace(0, 0.3, n), np.linspace(0, 0.25, n)])
    return stamps, rates, steer


def test_incremental_odometry_matches_the_batch_integrator_exactly():
    stamps, rates, steer = _drive()
    batch = integrate_wheel_odometry(stamps, rates, steer, GEOMETRY, initial_pose=(0.34, 0.0, 0.1))
    odometry = IncrementalWheelOdometry(GEOMETRY, initial_pose=(0.34, 0.0, 0.1))
    poses = [odometry.update(t, r, s) for t, r, s in zip(stamps, rates, steer)]
    np.testing.assert_array_equal(np.array(poses), batch)


def test_incremental_odometry_rejects_time_going_backwards():
    odometry = IncrementalWheelOdometry(GEOMETRY)
    odometry.update(1.0, (1, 1), (0, 0))
    with pytest.raises(ValueError):
        odometry.update(1.0, (1, 1), (0, 0))


def test_compose_and_invert_are_consistent():
    a, b = (1.0, 2.0, 0.3), (-0.5, 0.25, -1.1)
    ab = compose(a, b)
    np.testing.assert_allclose(compose(invert(a), ab), b, atol=1e-12)
    np.testing.assert_allclose(compose(a, invert(a)), (0, 0, 0), atol=1e-12)


def test_the_estimate_is_map_from_odom_times_odom_from_base():
    estimator = SlamPoseEstimator(max_age_s=0.3)
    estimator.set_map_from_odom(10.0, (0.5, -0.2, 0.05))
    pose = estimator.map_from_base(10.05, (1.0, 0.0, 0.0))
    expected = (0.5 + math.cos(0.05), -0.2 + math.sin(0.05), 0.05)
    np.testing.assert_allclose(pose, expected, atol=1e-12)


def test_a_stale_correction_stops_the_estimate():
    estimator = SlamPoseEstimator(max_age_s=0.3)
    with pytest.raises(LocalizationStale):
        estimator.map_from_base(0.0, (0, 0, 0))  # nothing received yet
    estimator.set_map_from_odom(10.0, (0, 0, 0))
    estimator.map_from_base(10.3, (0, 0, 0))  # exactly at the limit is fine
    with pytest.raises(LocalizationStale):
        estimator.map_from_base(10.31, (0, 0, 0))


def test_corrections_must_not_go_back_in_time():
    estimator = SlamPoseEstimator(max_age_s=0.3)
    estimator.set_map_from_odom(10.0, (0, 0, 0))
    with pytest.raises(ValueError):
        estimator.set_map_from_odom(9.9, (0, 0, 0))


# --- v3 state machine, stop detector, noise ---------------------------------
from forklift_core.localization.slam_pose import (  # noqa: E402
    OdometryNoise,
    SlamPoseTracker,
    StopDetector,
)


def test_warming_up_holds_the_drive_through_the_five_start_up_scans():
    tracker = SlamPoseTracker(max_age_s=0.25, hold_limit_m=1.5)
    assert tracker.mode == "warming_up" and not tracker.may_drive()
    with pytest.raises(ValueError):
        tracker.receive(0, 0.0, "skipped", (0, 0, 0))  # nothing to confirm yet
    tracker.receive(0, 0.0, "processed", (0, 0, 0))
    for k in (1, 2, 3):
        tracker.receive(k, 0.1 * k, "skipped", (0, 0, 0))  # dropped at start-up
        assert not tracker.may_drive()
    tracker.receive(4, 0.4, "processed", (0.001, 0, 0))
    assert tracker.mode == "tracking" and tracker.may_drive()


def test_skipped_replies_keep_the_correction_and_prove_slam_is_alive():
    tracker = SlamPoseTracker(max_age_s=0.25, hold_limit_m=1.5)
    tracker.receive(0, 0.0, "processed", (0.1, 0, 0))
    tracker.receive(4, 0.0, "processed", (0.1, 0, 0))
    for k in range(1, 20):
        # The bridge repeats the last correction; the tracker keeps its own.
        tracker.receive(k, 0.1 * k, "skipped", (9.9, 9.9, 9.9))
        np.testing.assert_allclose(tracker.map_from_base(0.1 * k + 0.05, (1, 0, 0)), (1.1, 0, 0))
    assert tracker.version == 2 and tracker.skipped_replies == 19
    with pytest.raises(LocalizationStale):
        tracker.map_from_base(1.9 + 0.26, (1, 0, 0))  # no reply at all for 0.26 s


def _tracking():
    tracker = SlamPoseTracker(max_age_s=0.25, hold_limit_m=1.5)
    tracker.receive(0, 0.0, "processed", (0, 0, 0))
    tracker.receive(4, 0.4, "processed", (0, 0, 0))
    return tracker


def test_tracking_applies_every_correction_and_goes_stale_after_the_limit():
    tracker = _tracking()
    tracker.receive(5, 0.5, "processed", (0.2, 0.0, 0.0))
    np.testing.assert_allclose(tracker.map_from_base(0.55, (1, 0, 0)), (1.2, 0, 0))
    tracker.map_from_base(0.75, (1, 0, 0))
    with pytest.raises(LocalizationStale):
        tracker.map_from_base(0.76, (1, 0, 0))


def test_holding_keeps_the_applied_correction_and_checks_freshness_on_the_received():
    tracker = _tracking()
    tracker.hold(odom_from_base=(0, 0, 0))
    tracker.receive(5, 0.5, "processed", (0.3, 0.0, 0.0))
    np.testing.assert_allclose(tracker.map_from_base(0.6, (0.1, 0, 0)), (0.1, 0, 0))  # still the old one
    with pytest.raises(LocalizationStale):
        tracker.map_from_base(0.76, (0.2, 0, 0))  # nothing received since 0.5
    tracker.receive(6, 0.7, "processed", (0.3, 0.0, 0.0))
    tracker.map_from_base(0.76, (0.2, 0, 0))


def test_holding_fails_after_too_much_dead_reckoning():
    tracker = _tracking()
    tracker.hold(odom_from_base=(0, 0, 0))
    tracker.receive(5, 0.5, "processed", (0, 0, 0))
    tracker.map_from_base(0.5, (1.4, 0, 0))
    with pytest.raises(LocalizationStale):
        tracker.map_from_base(0.5, (1.6, 0, 0))


def test_release_applies_the_received_correction_and_reports_the_jump():
    tracker = _tracking()
    tracker.hold(odom_from_base=(0, 0, 0))
    tracker.receive(5, 0.5, "processed", (0.03, 0.0, 0.01))
    jump_m, jump_rad = tracker.release(odom_from_base=(1.0, 0, 0))
    # The odometry position (1, 0) rotates with the 0.01 rad correction too.
    expected = math.hypot(0.03 + math.cos(0.01) - 1.0, math.sin(0.01))
    assert jump_m == pytest.approx(expected, abs=1e-12)
    assert jump_rad == pytest.approx(0.01)
    assert tracker.mode == "tracking"


def test_stop_detector_passes_true_rest_quickly_despite_wheel_noise():
    noise = OdometryNoise(seed=0)
    detector = StopDetector(tick_s=1 / 120)
    passes = []
    for k in range(240):
        rates = noise.wheel_rates((0.0, 0.0))
        speed = float(np.mean(rates)) * 0.135
        passes.append(detector.update(commanded_speed=0.0, speed=speed, yaw_rate=0.0))
    first = passes.index(True)
    assert first / 120 < 0.6  # 0.2 s command hold + 0.1 s window + 0.1 s run, with margin


def test_stop_detector_rejects_a_slow_creep():
    detector = StopDetector(tick_s=1 / 120)
    assert not any(
        detector.update(commanded_speed=0.0, speed=0.02, yaw_rate=0.0) for _ in range(240)
    )


def test_stop_detector_requires_a_zero_command():
    detector = StopDetector(tick_s=1 / 120)
    assert not any(
        detector.update(commanded_speed=0.05, speed=0.0, yaw_rate=0.0) for _ in range(240)
    )


def test_noise_streams_are_independent_and_reproducible():
    a, b = OdometryNoise(seed=3), OdometryNoise(seed=3)
    np.testing.assert_array_equal(a.wheel_rates((1.0, 1.0)), b.wheel_rates((1.0, 1.0)))
    np.testing.assert_array_equal(a.steering((0.1, 0.1)), b.steering((0.1, 0.1)))
    ranges = np.array([1.0, 5.0, np.inf, 11.99])
    noisy = a.ranges(ranges, range_min_m=0.2, range_max_m=12.0)
    assert np.isinf(noisy[2])
    assert np.all(noisy[np.isfinite(noisy)] <= 12.0)
    assert OdometryNoise(seed=3, enabled=False).wheel_rates((1.0, 1.0)) == pytest.approx((1.0, 1.0))


@pytest.mark.parametrize("speed, yaw_rate", [(-0.02, 0.0), (0.02, 0.0), (0.0, 0.03), (0.0, -0.03)])
def test_stop_detector_rejects_reversing_and_turning_in_either_sign(speed, yaw_rate):
    detector = StopDetector(tick_s=1 / 120)
    assert not any(
        detector.update(commanded_speed=0.0, speed=speed, yaw_rate=yaw_rate) for _ in range(240)
    )


def test_holding_counts_distance_travelled_not_displacement():
    # Insert 0.8 m forward, then back out 0.8 m: displacement 0, travel 1.6 m.
    tracker = _tracking()
    tracker.hold(odom_from_base=(0, 0, 0))
    tracker.receive(5, 0.5, "processed", (0, 0, 0))
    tracker.map_from_base(0.5, (0.8, 0, 0))
    with pytest.raises(LocalizationStale):
        tracker.map_from_base(0.5, (0.0, 0, 0))
    assert tracker.hold_travel_m == pytest.approx(1.6)


def _holding_at_limit(limit_m=15.0):
    # Persistent console plan D15: freshness is not what these tests judge.
    tracker = SlamPoseTracker(max_age_s=1e9, hold_limit_m=limit_m)
    tracker.receive(0, 0.0, "processed", (0, 0, 0))
    tracker.receive(4, 0.0, "processed", (0, 0, 0))
    tracker.hold(odom_from_base=(0, 0, 0))
    return tracker


def _stand(tracker, seconds, *, creep_mps=0.0, seed=0):
    """The wheels applied zero for ``seconds`` at 120 Hz through the runner's odometry noise (OdometryNoise ->
    IncrementalWheelOdometry), the rear wheels turning at ``creep_mps``; standing from the 24th step as the live
    runner says (LIVE_STAND_STEPS)."""
    noise = OdometryNoise(seed=seed)
    odometry = IncrementalWheelOdometry(GEOMETRY)
    rate = creep_mps / GEOMETRY.wheel_radius_m
    for k in range(int(seconds * 120)):
        pose = odometry.update(k / 120, noise.wheel_rates((rate, rate)), noise.steering((0.0, 0.0)))
        tracker.map_from_base(k / 120, pose, standing=k + 1 >= 24)
    return pose


def test_a_long_stand_while_holding_does_not_add_up_the_odometry_noise():
    # U30: 1,228 s STOPPED in the insertion filled the 15 m limit with noise (the step sum grows linearly at rest).
    tracker = _holding_at_limit()
    _stand(tracker, 1500.0)
    assert tracker.hold_travel_m < 0.5


def test_a_creep_while_standing_still_counts():
    tracker = _holding_at_limit()
    _stand(tracker, 600.0, creep_mps=0.005)
    assert tracker.hold_travel_m >= 0.9 * 0.005 * 600.0


def test_moving_after_a_stand_goes_back_to_the_step_sum():
    tracker = _holding_at_limit()
    tracker.map_from_base(0.0, (0.25, 0, 0))
    tracker.map_from_base(0.0, (0.5, 0, 0))
    for k in range(1, 11):
        tracker.map_from_base(0.0, (0.5 + 0.01 * k, 0.0, 0.0), standing=True)
        tracker.map_from_base(0.0, (0.5 + 0.01 * k, 0.0, 0.0), standing=True)  # twice in a tick: nothing more
    tracker.map_from_base(0.0, (0.6, 0.25, 0.0))
    tracker.map_from_base(0.0, (0.6, 0.5, 0.0))
    assert tracker.hold_travel_m == pytest.approx(1.1)


def test_a_stand_from_the_hold_itself_and_after_a_re_hold():
    # Codex D15 round 1 P2-4: the hold's start pose has a yaw; a stand from the first call must not trip on it.
    tracker = _holding_at_limit()
    tracker.map_from_base(0.0, (0.0, 0.0, 0.0), standing=True)
    tracker.map_from_base(0.0, (0.03, 0.04, 0.1), standing=True)
    assert tracker.hold_travel_m == pytest.approx(0.05)
    tracker.release(odom_from_base=(0.03, 0.04, 0.1))
    tracker.hold(odom_from_base=(1.0, 0.0, 0.0))  # a new hold forgets the old stand
    tracker.map_from_base(0.0, (1.0, 0.3, 0.0), standing=True)
    assert tracker.hold_travel_m == pytest.approx(0.3)


def test_a_stand_counts_net_so_motion_that_comes_back_is_not_counted():
    # The narrower guard the plan accepts (Codex D15 round 1 P2-3): out and back with the wheels at zero counts 0.
    tracker = _holding_at_limit()
    tracker.map_from_base(0.0, (0.2, 0.0, 0.0), standing=True)
    tracker.map_from_base(0.0, (0.0, 0.0, 0.0), standing=True)
    assert tracker.hold_travel_m == pytest.approx(0.0)


def test_without_standing_the_hold_sums_every_step_as_before():
    # The batch path calls without the keyword; at rest its noise still adds up (the replayed arithmetic).
    tracker = _holding_at_limit(limit_m=100.0)
    noise, odometry = OdometryNoise(seed=0), IncrementalWheelOdometry(GEOMETRY)
    for k in range(120 * 60):
        tracker.map_from_base(k / 120, odometry.update(k / 120, noise.wheel_rates((0.0, 0.0)), noise.steering((0, 0))))
    assert tracker.hold_travel_m > 0.4


def test_tracker_speed_waits_for_the_stop_detector():
    detector = StopDetector(tick_s=1 / 120)
    detector.update(commanded_speed=0.0, speed=0.004, yaw_rate=0.0)
    # A lucky slow sample is not a stop: the tracker sees just over its threshold.
    assert abs(detector.tracker_speed(0.012)) > 0.012
    for _ in range(240):
        detector.update(commanded_speed=0.0, speed=0.0, yaw_rate=0.0)
    assert detector.stopped and detector.tracker_speed(0.012) == 0.0
    moving = StopDetector(tick_s=1 / 120)
    for _ in range(12):
        moving.update(commanded_speed=-0.2, speed=-0.2, yaw_rate=0.0)
    assert moving.tracker_speed(0.012) == pytest.approx(-0.2)


def test_tracker_speed_from_rest_follows_the_command_sign_not_the_noise():
    detector = StopDetector(tick_s=1 / 120)
    for _ in range(240):
        detector.update(commanded_speed=0.0, speed=0.0, yaw_rate=0.0)
    # Start a reverse leg; the noisy mean is still slightly positive.
    detector.update(commanded_speed=-0.003, speed=0.002, yaw_rate=0.0)
    assert not detector.stopped
    assert detector.tracker_speed(0.012) < 0


def test_spec_range_noise_follows_the_a2m12_maximum_error_row():
    near = OdometryNoise(seed=4, range_model="a2m12").ranges(np.full(20000, 2.0), range_min_m=0.2, range_max_m=12.0)
    far = OdometryNoise(seed=4, range_model="a2m12").ranges(np.full(20000, 8.0), range_min_m=0.2, range_max_m=12.0)
    assert np.std(near - 2.0) == pytest.approx(0.02, rel=0.05)
    assert np.std(far - 8.0) == pytest.approx(0.20, rel=0.05)
    with pytest.raises(ValueError):
        OdometryNoise(seed=0, range_model="other")


def test_spec_range_noise_read_as_three_sigma_is_a_third():
    noise = OdometryNoise(seed=4, range_model="a2m12", range_spec_scale=1 / 3)
    far = noise.ranges(np.full(20000, 8.0), range_min_m=0.2, range_max_m=12.0)
    assert np.std(far - 8.0) == pytest.approx(0.20 / 3, rel=0.05)


def test_a_localization_tracker_warms_up_until_the_seventh_start_up_scan():
    """SLAM localization plan L4: tracking only once the bridge's map checks (answered on scan id 6) passed."""
    from forklift_core.localization.slam_pose import SlamPoseTracker

    tracker = SlamPoseTracker(max_age_s=0.5, hold_limit_m=15.0, bootstrap_scan_id=6)
    for scan_id in (0, 4, 5):
        tracker.receive(scan_id, 0.1 * scan_id, "processed", (0.0, 0.0, 0.0))
        assert tracker.mode == "warming_up"
    tracker.receive(6, 0.6, "processed", (0.0, 0.0, 0.0))
    assert tracker.mode == "tracking"
    default = SlamPoseTracker(max_age_s=0.5, hold_limit_m=15.0)
    default.receive(4, 0.4, "processed", (0.0, 0.0, 0.0))
    assert default.mode == "tracking"  # mapping keeps today's rule


def test_an_injected_offset_moves_every_correction_from_then_on():
    # the revision plan 2 D, test only: the applied pose follows it, as a real jump would
    tracker = SlamPoseTracker(bootstrap_scan_id=0, max_age_s=1.0, hold_limit_m=1.0)
    tracker.receive(0, 0.0, "processed", (1.0, 0.0, 0.0))
    tracker.inject_offset((0.0, 0.35, 0.0))
    tracker.receive(1, 0.1, "processed", (1.0, 0.0, 0.0))
    assert tracker.applied[0] == pytest.approx((1.0, 0.35, 0.0))
    tracker.receive(2, 0.2, "processed", (1.1, 0.0, 0.0))
    assert tracker.applied[0] == pytest.approx((1.1, 0.35, 0.0))


def test_each_release_is_logged_with_the_correction_either_side_and_its_odometry():
    tracker = SlamPoseTracker(bootstrap_scan_id=0, max_age_s=1.0, hold_limit_m=1.0)
    tracker.receive(0, 0.0, "processed", (1.0, 0.0, 0.0))
    tracker.hold(odom_from_base=(0.0, 0.0, 0.0))
    tracker.receive(1, 0.1, "processed", (1.1, 0.0, 0.0))
    tracker.release(odom_from_base=(0.5, 0.0, 0.0))
    assert tracker.release_log == [((1.0, 0.0, 0.0), (1.1, 0.0, 0.0), (0.5, 0.0, 0.0))]


def test_a_tracker_restored_from_an_older_record_can_release():
    tracker = SlamPoseTracker(bootstrap_scan_id=0, max_age_s=1.0, hold_limit_m=1.0)
    tracker.receive(0, 0.0, "processed", (1.0, 0.0, 0.0))
    tracker.hold(odom_from_base=(0.0, 0.0, 0.0))
    del tracker.release_log
    tracker.release(odom_from_base=(0.0, 0.0, 0.0))
    assert tracker.mode == "tracking" and len(tracker.release_log) == 1


def test_an_injected_offset_comes_by_the_next_reply_or_the_release():
    # the ordinary way: one tick does not mix two corrections, and a skipped reply before a release leaves nothing for after it
    tracker = SlamPoseTracker(bootstrap_scan_id=0, max_age_s=1.0, hold_limit_m=1.0)
    tracker.receive(0, 0.0, "processed", (1.0, 0.0, 0.0))
    tracker.inject_offset((0.0, 0.35, 0.0))
    assert tracker.applied[0] == pytest.approx((1.0, 0.0, 0.0))
    tracker.receive(1, 0.1, "skipped", (9.0, 9.0, 0.0))
    assert tracker.applied[0] == pytest.approx((1.0, 0.35, 0.0))
    held = SlamPoseTracker(bootstrap_scan_id=0, max_age_s=1.0, hold_limit_m=1.0)
    held.receive(0, 0.0, "processed", (1.0, 0.0, 0.0))
    held.hold(odom_from_base=(0.0, 0.0, 0.0))
    held.inject_offset((0.0, 0.35, 0.0))
    assert held.applied[0] == pytest.approx((1.0, 0.0, 0.0))
    held.receive(1, 0.1, "skipped", (9.0, 9.0, 0.0))
    assert held.release(odom_from_base=(0.0, 0.0, 0.0))[0] == pytest.approx(0.35)
    held.receive(2, 0.2, "processed", (1.0, 0.0, 0.0))
    assert held.applied[0] == pytest.approx((1.0, 0.35, 0.0))  # once, not twice


def _noisy_tracker(**kwargs):
    tracker = SlamPoseTracker(max_age_s=0.5, hold_limit_m=1.0, bootstrap_scan_id=0, **kwargs)
    tracker.receive(0, 0.0, "processed", (0.01, -8.2e-16, 0.0))
    return tracker


def test_a_correction_that_moved_only_by_rounding_keeps_the_applied_one_and_its_freshness_goes_on():
    """Mock day 2026-12-17: the real bridge's correction differs in its last bits on every scan of a standing truck,
    and each was a new grid generation -- the preparation never got its planning grid."""
    tracker = _noisy_tracker(same_correction=1e-6)
    tracker.receive(1, 0.1, "processed", (0.01 - 5e-17, -8.4e-16, 1e-16))
    assert tracker.applied == ((0.01, -8.2e-16, 0.0), 0.1, 1)
    assert tracker.received == ((0.01 - 5e-17, -8.4e-16, 1e-16), 0.1, 1)
    tracker.receive(2, 0.2, "skipped", (0.0, 0.0, 0.0))
    assert tracker.applied == ((0.01, -8.2e-16, 0.0), 0.2, 2)
    tracker.map_from_base(0.7, (0.0, 0.0, 0.0))  # fresh on the last reply's stamp


def test_small_steps_add_up_to_a_new_correction():
    tracker = _noisy_tracker(same_correction=1e-6)
    for i in range(1, 4):
        tracker.receive(i, 0.1 * i, "processed", (0.01 + 4e-7 * i, 0.0, 0.0))
    assert tracker.applied[0] == (0.01 + 4e-7 * 3, 0.0, 0.0)  # compared with the applied one, not the last received


@pytest.mark.parametrize("pose", [(0.0101, 0.0, 0.0), (0.01, 0.0001, 0.0), (0.01, 0.0, 1e-5)])
def test_a_real_change_of_the_correction_is_applied(pose):
    tracker = _noisy_tracker(same_correction=1e-6)
    tracker.receive(1, 0.1, "processed", pose)
    assert tracker.applied == (pose, 0.1, 1)


def test_the_yaw_is_compared_across_the_turn():
    tracker = SlamPoseTracker(max_age_s=0.5, hold_limit_m=1.0, bootstrap_scan_id=0, same_correction=1e-6)
    tracker.receive(0, 0.0, "processed", (0.0, 0.0, np.pi))
    tracker.receive(1, 0.1, "processed", (0.0, 0.0, -np.pi + 1e-9))
    assert tracker.applied[0] == (0.0, 0.0, np.pi)


def test_a_release_and_a_relocalization_apply_the_received_correction_as_it_is():
    tracker = _noisy_tracker(same_correction=1e-6)
    tracker.hold(odom_from_base=(0.0, 0.0, 0.0))
    tracker.receive(1, 0.1, "processed", (0.01 + 1e-9, 0.0, 0.0))
    tracker.release(odom_from_base=(0.0, 0.0, 0.0))
    assert tracker.applied[0] == (0.01 + 1e-9, 0.0, 0.0)
    tracker.reset_for_relocalization()
    tracker.receive(2, 0.2, "processed", (0.01 + 2e-9, 0.0, 0.0))
    assert tracker.applied[0] == (0.01 + 2e-9, 0.0, 0.0)


def test_without_the_option_every_correction_is_applied_to_the_last_bit():
    tracker = _noisy_tracker()
    tracker.receive(1, 0.1, "processed", (0.01, -8.4e-16, 0.0))
    assert tracker.applied[0] == (0.01, -8.4e-16, 0.0)
    del tracker.__dict__["same_correction"]  # a tracker restored from an older record has none
    tracker.receive(2, 0.2, "processed", (0.01, -8.6e-16, 0.0))
    assert tracker.applied[0] == (0.01, -8.6e-16, 0.0)


STAND = (0.03, np.radians(0.5))


def _standing_tracker(**kwargs):
    tracker = _noisy_tracker(same_correction=1e-6, stand_correction=STAND, **kwargs)
    assert tracker.set_stand((0.0, 0.0, 0.0)) is False
    return tracker


@pytest.mark.parametrize("pose", [(0.039, 0.0, 0.0), (0.01, -0.029, 0.0), (0.01, 0.0, np.radians(0.49))])
def test_a_standing_trucks_correction_inside_the_stand_width_keeps_the_applied_one(pose):
    """Mock day 2026-12-17 (md4): a standing truck's correction moved up to 14 mm a scan, 22 mm in all, and each was a
    new grid generation; the simulation's bridge sends no scan of a standing truck at all."""
    tracker = _standing_tracker()
    tracker.receive(1, 0.1, "processed", pose)
    assert tracker.applied == ((0.01, -8.2e-16, 0.0), 0.1, 1) and tracker.received[0] == pose
    assert tracker.set_stand(None) is True  # it moves: the received correction is applied, no reply waited for
    assert tracker.applied == (pose, 0.1, 1)
    assert tracker.set_stand(None) is False


@pytest.mark.parametrize("pose", [(0.0401, 0.0, 0.0), (0.01, 0.0, np.radians(0.51))])
def test_a_standing_trucks_larger_change_is_applied(pose):
    tracker = _standing_tracker()
    tracker.receive(1, 0.1, "processed", pose)
    assert tracker.applied == (pose, 0.1, 1)


SEARCH = (0.06, np.radians(1.0))


def test_the_width_is_the_searchs_while_a_way_is_searched_for_at_the_stand():
    """Mock day 2026-12-26: a standing truck's place went between two 31 mm apart for 175 s, and each change threw the
    search under way away."""
    tracker = _noisy_tracker(same_correction=1e-6, stand_correction=STAND, search_correction=SEARCH)
    first, other = tracker.applied[0], (0.0413, 0.0, 0.0)
    tracker.set_stand((0.0, 0.0, 0.0), searching=True)
    for k in range(1, 7):
        tracker.receive(k, 0.1 * k, "processed", other if k % 2 else first)
        assert tracker.applied[0] == first
    tracker.receive(7, 0.7, "processed", other)
    tracker.set_stand((0.0, 0.0, 0.0))  # the search is over, the truck still stands: the stand's own width again
    assert tracker.applied[0] == first
    tracker.receive(8, 0.8, "processed", other)
    assert tracker.applied == (other, 0.8, 8)
    tracker.set_stand((0.0, 0.0, 0.0), searching=True)
    tracker.receive(9, 0.9, "processed", first)
    assert tracker.set_stand(None) is True and tracker.applied[0] == first  # it moves: as any stand's


@pytest.mark.parametrize("pose", [(0.0701, 0.0, 0.0), (0.01, 0.0, np.radians(1.01))])
def test_a_place_that_changed_by_more_than_the_searchs_width_is_applied(pose):
    tracker = _noisy_tracker(same_correction=1e-6, stand_correction=STAND, search_correction=SEARCH)
    tracker.set_stand((0.0, 0.0, 0.0), searching=True)
    tracker.receive(1, 0.1, "processed", pose)
    assert tracker.applied == (pose, 0.1, 1)


@pytest.mark.parametrize("wrong", [(0.02, np.radians(1.0)), (0.06, np.radians(0.4)), (0.06,)])
def test_the_searchs_width_is_never_under_the_stands(wrong):
    with pytest.raises(ValueError):
        _noisy_tracker(stand_correction=STAND, search_correction=wrong)


def test_a_slow_drift_of_a_standing_truck_is_applied_once_past_the_width():
    tracker, changes = _standing_tracker(), 0
    for i in range(1, 41):
        before = tracker.applied[0]
        tracker.receive(i, 0.1 * i, "processed", (0.01 + 0.002 * i, 0.0, 0.0))
        changes += tracker.applied[0] != before
        assert abs(tracker.applied[0][0] - tracker.received[0][0]) <= 0.03 + 1e-9  # against the applied, not the last
    assert changes == 2


def test_a_release_applies_the_received_correction_of_a_standing_truck():
    tracker = _standing_tracker()
    tracker.hold(odom_from_base=(0.0, 0.0, 0.0))
    tracker.receive(1, 0.1, "processed", (0.02, 0.0, 0.0))
    tracker.release(odom_from_base=(0.0, 0.0, 0.0))
    assert tracker.applied[0] == (0.02, 0.0, 0.0)


def test_a_tracker_without_the_stand_width_applies_a_standing_trucks_correction():
    tracker = _noisy_tracker(same_correction=1e-6)
    tracker.set_stand((0.0, 0.0, 0.0))
    tracker.receive(1, 0.1, "processed", (0.012, 0.0, 0.0))
    assert tracker.applied[0] == (0.012, 0.0, 0.0)


def test_the_stand_width_is_of_the_trucks_place_not_of_the_corrections_numbers():
    """Codex on #948: the correction turns about the odometry's origin -- 4.6 m from it 0.4 deg alone moves its numbers
    by 32 mm while the truck's place stays."""
    odom, tracker = (4.608, 0.0, 0.0), _standing_tracker()
    tracker.set_stand(odom)
    here = compose(tracker.applied[0], odom)
    turned = compose((here[0], here[1], here[2] + np.radians(0.4)), invert(odom))
    assert np.hypot(turned[0] - 0.01, turned[1]) > 0.03
    tracker.receive(1, 0.1, "processed", turned)
    assert tracker.applied[0] == (0.01, -8.2e-16, 0.0)
    tracker.receive(2, 0.2, "processed", (0.01, 0.0, np.radians(0.4)))  # small numbers, the truck 32 mm aside
    assert tracker.applied[0] == (0.01, 0.0, np.radians(0.4))


def test_a_hold_begun_at_the_stand_keeps_the_applied_correction_when_the_truck_moves():
    tracker = _standing_tracker()
    tracker.receive(1, 0.1, "processed", (0.02, 0.0, 0.0))
    tracker.hold(odom_from_base=(0.0, 0.0, 0.0))  # a capture's pallet was measured under the applied one
    assert tracker.set_stand(None) is False
    assert tracker.applied[0] == (0.01, -8.2e-16, 0.0)
