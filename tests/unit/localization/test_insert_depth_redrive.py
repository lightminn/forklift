"""Insert-depth check, stage B2b (docs/plans/2026-12-10-insert-depth-lidar-check.md, "Stage B2b"): the re-drive
verdict -- the segment under the highest match less the match uncertainty, the second check's guess from the previous
matched laser transform, the cap on the travel from P0, the last re-drive."""
import pytest

from forklift_core.localization.insert_depth import MATCH_UNCERTAINTY_M, observe_insertion

from test_insert_depth import RACK, scan
from test_insert_depth_observe import MOUNT, laser


def check(true_p0, true_end, *, odom_end, redrives=0, prior=None, goal=(0.40, 0.0, 0.0)):
    return observe_insertion(scan(RACK, laser(true_p0)), scan(RACK, laser(true_end)),
                             p0_odom=true_p0, end_odom=odom_end, arrival_odom=odom_end, p0_map_rear=true_p0,
                             goal=goal, mount=MOUNT, p0_tilt=(0.0, 0.0), end_tilt=(0.0, 0.0), candidate=True,
                             redrives=redrives, prior=prior)


def test_a_shortfall_asks_for_a_redrive_of_the_least_remaining_less_the_uncertainty():
    r = check((0.0, 0.0, 0.0), (0.33, 0.0, 0.0), odom_end=(0.40, 0.0, 0.0))
    assert r["verdict"] == "redrive"
    assert r["segment_m"] == pytest.approx(r["remaining_least_m"] - MATCH_UNCERTAINTY_M, abs=1e-9)
    assert r["segment_m"] == pytest.approx(0.065, abs=0.005)
    assert len(r["laser_rel"]) == 3 and r["laser_rel"][0] == pytest.approx(0.33, abs=0.005)


def test_the_second_check_guesses_from_the_previous_match_not_the_encoders():
    """Seed 42: the encoders 86 mm over at the first arrival; a second leg over-counts again. The guess band is
    +-0.1 m around the odometry's laser travel: from P0 the encoders now say 0.53 m for a true 0.39 m (outside it);
    the previous match (0.33 m) plus the encoders' leg since that scan (0.07 m) lands within 10 mm."""
    first = check((0.0, 0.0, 0.0), (0.33, 0.0, 0.0), odom_end=(0.46, 0.0, 0.0))
    prior = {"end_odom": (0.46, 0.0, 0.0), "laser_rel": first["laser_rel"]}
    r = check((0.0, 0.0, 0.0), (0.39, 0.0, 0.0), odom_end=(0.53, 0.0, 0.0), redrives=1, prior=prior)
    assert r["odom_travel_m"] == pytest.approx(0.40, abs=0.01)
    assert r["verdict"] == "ok" and r["remaining_m"] == pytest.approx(0.01, abs=0.005)


def test_after_the_last_redrive_a_shortfall_is_short():
    r = check((0.0, 0.0, 0.0), (0.36, 0.0, 0.0), odom_end=(0.40, 0.0, 0.0), redrives=2)
    assert (r["verdict"], r["segment_m"]) == ("short", 0.0)


def test_observe_mode_still_says_would_redrive():
    r = observe_insertion(scan(RACK, laser((0.0, 0.0, 0.0))), scan(RACK, laser((0.33, 0.0, 0.0))),
                          p0_odom=(0.0, 0.0, 0.0), end_odom=(0.40, 0.0, 0.0), arrival_odom=(0.40, 0.0, 0.0),
                          p0_map_rear=(0.0, 0.0, 0.0), goal=(0.40, 0.0, 0.0), mount=MOUNT, p0_tilt=(0.0, 0.0),
                          end_tilt=(0.0, 0.0), candidate=True)
    assert r["verdict"] == "would_redrive"
