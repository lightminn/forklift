"""Insert-depth check, stage B2a (docs/plans/2026-12-10-insert-depth-lidar-check.md, "Stage B2a"): the observe-only
verdict from the two scans, the odometry at each, the planned goal and the laser mount. Synthetic ray-cast scans; the
rear axle is the truck's pose, the laser sits on it at ``MOUNT``."""
import math

import numpy as np
import pytest

from forklift_core.localization.insert_depth import measure_insertion, observe_insertion

from test_insert_depth import RACK, scan

MOUNT = (1.0, 0.0, 0.0)  # laser 1.0 m ahead of the rear axle


def laser(rear, mount=MOUNT):
    x, y, t = rear
    ax, ay, my = mount
    return (x + ax * math.cos(t) - ay * math.sin(t), y + ax * math.sin(t) + ay * math.cos(t), t + my)


def observe(true_p0, true_end, *, odom_p0=None, odom_end=None, arrival=None, goal=(0.40, 0.0, 0.0), mount=MOUNT,
            p0_tilt=(0.0, 0.0), end_tilt=(0.0, 0.0), candidate=True, world=RACK):
    odom_p0 = true_p0 if odom_p0 is None else odom_p0
    odom_end = true_end if odom_end is None else odom_end
    arrival = odom_end if arrival is None else arrival
    return observe_insertion(scan(world, laser(true_p0, mount)), scan(world, laser(true_end, mount)),
                             p0_odom=odom_p0, end_odom=odom_end, arrival_odom=arrival, p0_map_rear=true_p0,
                             goal=goal, mount=mount, p0_tilt=p0_tilt, end_tilt=end_tilt, candidate=candidate,
                             truth={"p0_rear": true_p0, "end_rear": true_end})


def test_a_full_insertion_is_ok():
    r = observe((0.0, 0.0, 0.0), (0.40, 0.0, 0.0))
    assert r["verdict"] == "ok" and r["remaining_m"] == pytest.approx(0.0, abs=0.005)
    assert r["truth_travel_m"] == pytest.approx(0.40, abs=1e-9)


def test_an_over_counting_odometry_is_seen_as_a_shortfall():
    """S3: the encoders count 40 mm the truck did not move -- the tracker stops 40 mm short of the goal."""
    r = observe((0.0, 0.0, 0.0), (0.36, 0.0, 0.0), odom_end=(0.40, 0.0, 0.0))
    assert r["verdict"] == "would_redrive" and r["remaining_m"] == pytest.approx(0.04, abs=0.005)
    assert r["segment_m"] == pytest.approx(0.04, abs=0.005)


def test_an_approach_that_stopped_past_its_goal_is_not_read_short():
    """Codex B2 design review P1-1: P0 24 mm past the approach goal, the truck drives the 376 mm left to the insert
    goal -- the path length (400 mm) would call it 24 mm short; the distance to the goal does not."""
    r = observe((0.024, 0.0, 0.0), (0.40, 0.0, 0.0))
    assert r["verdict"] == "ok" and r["remaining_m"] == pytest.approx(0.0, abs=0.005)


def test_the_motion_after_the_end_scan_counts():
    """The end scan is the last one at or before the arrival; the odometry's last 10 mm after it are added."""
    r = observe((0.0, 0.0, 0.0), (0.39, 0.0, 0.0), arrival=(0.40, 0.0, 0.0))
    assert r["remaining_m"] == pytest.approx(0.0, abs=0.005)


def test_laser_travel_is_turned_into_rear_axle_travel():
    """A laser 0.3 m to the side and a 0.02 rad turn: the laser moves 6 mm less along the axis than the rear axle."""
    mount = (1.0, 0.3, 0.0)
    r = observe((0.0, 0.0, 0.0), (0.40, 0.0, 0.02), mount=mount)
    assert r["remaining_m"] == pytest.approx(0.0, abs=0.003)


def test_a_tilt_change_over_the_bound_is_unmeasured():
    """Codex B2a review P2-2: 0.15 deg at 1.05 m moves the laser origin 2.7 mm; past it the check refuses."""
    r = observe((0.0, 0.0, 0.0), (0.40, 0.0, 0.0), end_tilt=(0.0, math.radians(0.3)))
    assert (r["verdict"], r["reason"]) == ("unmeasured", "tilt")


def test_a_protection_stop_is_recorded_but_never_would_redrive():
    """Codex B2a review P2-4: a carriage-edge or pocket stop is not a re-drive candidate."""
    r = observe((0.0, 0.0, 0.0), (0.36, 0.0, 0.0), candidate=False)
    assert r["verdict"] == "not_candidate" and r["remaining_m"] == pytest.approx(0.04, abs=0.005)


def test_every_match_pose_is_returned_for_the_two_ends():
    """Codex B2a review P2-3: the rear-axle ends need each match's pose, not the full match's alone."""
    m = measure_insertion(scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0)), 0.40)
    assert m.verdict == "measured" and len(m.trial_poses) >= 2
    along = [p[0] for p in m.trial_poses]
    assert min(along) == pytest.approx(m.matched_m) and max(along) == pytest.approx(m.highest_m)
    assert np.allclose(m.trial_poses[0], m.pose)
