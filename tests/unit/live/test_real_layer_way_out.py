"""docs/plans/2026-12-29-unseen-way-out.md: backing the forks out, the ground the truck came in over passes unseen; what
is seen there still stops it, and so does unseen ground the truck was never on."""

import math

import numpy as np
import pytest

from forklift_core.live.real_layer import WAY_IN_KEPT_M, ManualWorker, RealLayer, RealScan
from forklift_core.localization.slam_pose import invert
from forklift_core.perception.obstacle_grid import compose
from forklift_core.planning.geometry import Footprint

from test_real_layer import ANGLES, B, BODY, PERIOD, configs

HERE = (0.0, 0.0, 0.0)
LOADED = Footprint(0.60, 0.20, 0.25)


def room(first_s, *, dark=30.0, at_m=None):
    """Walls 2 m away all round; no reading within ``dark`` degrees of straight back -- or a return there at ``at_m``."""
    back = np.abs(np.abs(ANGLES) - math.pi) < math.radians(dark)
    r, valid = np.full(len(ANGLES), 2.0), ~back
    if at_m is not None:
        narrow = np.abs(np.abs(ANGLES) - math.pi) < math.radians(6)
        r[narrow], valid[narrow] = at_m, True
    return RealScan("lidar", first_s, first_s + PERIOD, ANGLES, r, valid, np.zeros(len(ANGLES), bool),
                    np.full(len(ANGLES), np.inf))


def backing(*, came_m=0.6, backs_out=True, open_m=0.0, at_m=None, reach_m=0.4, correction=HERE, noted=HERE):
    """The path check of a loaded truck at the origin that came in over ``came_m`` and backs ``reach_m`` out."""
    grid, perm = configs()
    lay = RealLayer(grid, perm, sensors={"lidar": (HERE, True, {"measured": False})}, unloaded=BODY, loaded=LOADED,
                    body=BODY, placer=lambda a, b: HERE, budget_s=B, overdue_end_s=1.0, scan_period_s=PERIOD,
                    scan_max_age_s=0.35, worker=ManualWorker())
    for x in np.arange(-came_m, 1e-9, 0.05):
        lay.note_way(compose(noted, (float(x), 0.0, 0.0)), noted, False)
    lay.note_way(compose(noted, HERE), noted, True)
    lay.backs_out, lay.open_ahead_m = backs_out, open_m
    lay.add_scan(room(1.0, at_m=at_m), 1.1)
    path = np.array([compose(correction, (-x, 0.0, 0.0)) for x in np.linspace(0.0, reach_m, 9)])
    lay.refresh(1.11, correction, 0, current_pose=compose(correction, HERE), path_ahead=path, loaded=True, direction=-1)
    lay.worker.step()
    lay.install_ready(1.12)
    return lay.permission.path_check, lay


def test_unseen_ground_behind_holds_a_truck_that_did_not_come_over_it():
    for check, _ in (backing(came_m=0.0), backing(backs_out=False)):
        assert check.blocked == "unknown"


def test_the_way_it_came_in_by_lets_it_out_again():
    check, lay = backing()
    assert check.blocked is None
    allowed, why = lay.limit(1.13, current_pose=HERE, curvature_inv_m=0.0, direction=-1, loaded=True, cap_mps=0.06)
    assert allowed > 0.0 and why == "ok"


def test_something_seen_on_the_way_it_came_in_by_still_stops_it():
    check, _ = backing(at_m=0.45)
    assert check.blocked == "occupied"


def test_further_back_than_it_came_is_unseen_ground_again():
    check, _ = backing(came_m=0.3, reach_m=0.9)
    assert check.blocked == "unknown" and 0.1 < check.verified_m < 0.6


def test_one_move_or_a_persons_word_opens_so_much_of_the_way_ahead():
    assert backing(came_m=0.0, reach_m=0.1, open_m=0.1)[0].blocked is None
    assert backing(came_m=0.0, reach_m=0.9, open_m=0.1)[0].blocked == "unknown"
    assert backing(came_m=0.0, reach_m=0.9, open_m=1.0)[0].blocked is None
    assert backing(came_m=0.0, reach_m=0.9, open_m=1.0, at_m=0.6)[0].blocked == "occupied"


def test_a_persons_word_opens_the_stop_past_the_ways_end_too():
    """2 cm of the way left and the ground dark just behind the truck: the stop is asked past the end."""
    def allowed(open_m):
        _, lay = backing(came_m=0.0, reach_m=0.02, open_m=open_m)
        return lay.limit(1.13, current_pose=HERE, curvature_inv_m=0.0, direction=-1, loaded=True, cap_mps=0.06)

    assert allowed(0.0)[0] == 0.0
    assert allowed(1.0)[0] > 0.0


@pytest.mark.parametrize("noted", [HERE, (0.4, -0.3, math.radians(20.0))])
def test_the_way_in_moves_with_the_correction_as_the_scans_do(noted):
    assert backing(correction=(0.2, 0.1, math.radians(10.0)), noted=noted)[0].blocked is None


def test_only_the_last_of_the_way_is_kept():
    _, lay = backing()
    for x in np.arange(0.0, 5.0, 0.02):
        lay.note_way((float(x), 0.0, 0.0), HERE, False)
    kept = [p[0] for p, _ in lay._way_in]
    assert max(kept) - min(kept) <= WAY_IN_KEPT_M + 0.15 and min(kept) > 3.5
    assert compose(HERE, invert(HERE)) == pytest.approx(HERE)
