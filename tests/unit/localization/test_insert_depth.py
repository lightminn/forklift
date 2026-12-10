"""Insert-depth check, stage B core (docs/plans/2026-12-10-insert-depth-lidar-check.md 3, stage B): the entry-axis
information with the other directions freed, the measurement with its leave-one-face-out test, the remaining depth,
the candidate rule and the verdicts. Synthetic ray-cast scans, laser frame, entry axis = +x."""
import math

import numpy as np
import pytest

from forklift_core.localization.insert_depth import (
    AXIS_MIN,
    Decision,
    axis_information,
    confirm_shortfall,
    decide,
    is_candidate,
    measure_insertion,
    remaining_depth,
)


def scan(world, pose, beams=1440, max_range=8.0):
    x, y, yaw = pose
    out = []
    for a in np.linspace(-math.pi, math.pi, beams, endpoint=False):
        dx, dy = math.cos(yaw + a), math.sin(yaw + a)
        best = max_range
        for (ax, ay), (bx, by) in world:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - x) * ey - (ay - y) * ex) / den
            u = ((ax - x) * dy - (ay - y) * dx) / den
            if 0.05 < t < best and 0.0 <= u <= 1.0:
                best = t
        if best < max_range:
            out.append((best * math.cos(a), best * math.sin(a)))
    return np.asarray(out)


CORRIDOR = [((-4.0, -1.5), (6.0, -1.5)), ((-4.0, 1.5), (6.0, 1.5))]
FRONT = [((3.0, -1.5), (3.0, 1.5))]
RACK = CORRIDOR + FRONT + [((-4.0, -1.5), (-4.0, 1.5)), ((1.0, -1.5), (1.0, -0.9)), ((2.0, 1.5), (2.0, 0.8))]


def test_a_corridor_along_the_axis_has_no_entry_axis_information():
    p0, p1 = scan(CORRIDOR, (0, 0, 0)), scan(CORRIDOR, (0.3, 0, 0))
    assert axis_information(p0, p1, (0.3, 0.0, 0.0)) < 1.0


def test_a_wall_square_to_the_axis_has_it_with_lateral_unobserved():
    wall = [((3.0, -3.0), (3.0, 3.0))]
    p0, p1 = scan(wall, (0, 0, 0)), scan(wall, (0.3, 0, 0))
    assert axis_information(p0, p1, (0.3, 0.0, 0.0)) > AXIS_MIN


def test_a_normal_insertion_is_measured():
    m = measure_insertion(scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0)), 0.40)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.40, abs=0.005)


def test_an_over_counted_insertion_measures_the_real_travel():
    """S3: the encoders counted 0.047 m more than the truck drove."""
    m = measure_insertion(scan(RACK, (0, 0, 0)), scan(RACK, (0.362, 0, 0)), 0.409)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.362, abs=0.005)


def test_a_degenerate_refusal_is_re_judged_on_the_entry_axis():
    """Conveyor insertions: the general check refused (smallest eigenvalue) though the entry axis was well seen."""
    world = CORRIDOR + FRONT
    m = measure_insertion(scan(world, (0, 0, 0)), scan(world, (0.40, 0, 0)), 0.40)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.40, abs=0.005)


def test_a_face_that_moved_with_the_truck_is_caught_by_leaving_one_face_out():
    """Plan review 3: a face moved 40 mm gave a 40 mm false shortfall at full inliers; with it left out the entry
    axis is no longer seen, so the shortfall is not confirmed (unmeasured, no re-drive)."""
    lone = [((3.0, -1.4), (3.0, 1.4))]  # the only face across the axis
    p0 = scan(CORRIDOR + lone, (0, 0, 0))
    p1 = scan(CORRIDOR + [((3.04, -1.4), (3.04, 1.4))], (0.40, 0, 0))
    m = measure_insertion(p0, p1, 0.40)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.36, abs=0.005)  # the false shortfall
    assert not confirm_shortfall(p0, p1, m)


def test_a_real_shortfall_survives_every_face_left_out():
    p0, p1 = scan(RACK, (0, 0, 0)), scan(RACK, (0.362, 0, 0))
    m = measure_insertion(p0, p1, 0.409)
    assert confirm_shortfall(p0, p1, m)


def test_the_remaining_depth_counts_the_depth_at_p0():
    # target 330 mm, matched 383 mm, the tips 100 mm before the face at P0 -> 283 mm in, 47 mm left
    assert remaining_depth(0.330, -0.100, 0.383) == pytest.approx(0.047)


@pytest.mark.parametrize("end, ok", [("path_end", True), ("carriage_edge", False), ("pocket", False),
                                     ("obstacle", False), ("forward_limit", False)])
def test_only_an_insertion_that_ended_at_its_path_end_is_a_candidate(end, ok):
    assert is_candidate(end) is ok


def test_within_the_trigger_is_ok():
    assert decide(0.012, redrives=0, drivable_m=0.2) == Decision("done", "ok", 0.0)


def test_a_shortfall_gets_a_re_drive_less_the_stopping_allowance_capped_by_the_limit():
    d = decide(0.047, redrives=0, drivable_m=0.2, stopping_allowance_m=0.005)
    assert d.action == "redrive" and d.segment_m == pytest.approx(0.042)
    assert decide(0.047, redrives=0, drivable_m=0.03).segment_m == pytest.approx(0.03)


def test_after_two_re_drives_a_shortfall_is_short_and_a_confirmed_depth_ok():
    assert decide(0.047, redrives=2, drivable_m=0.2) == Decision("done", "short", 0.0)
    assert decide(0.0, redrives=2, drivable_m=0.2) == Decision("done", "ok", 0.0)


def test_no_drivable_segment_under_the_forward_limit_is_short_without_a_re_drive():
    assert decide(0.047, redrives=0, drivable_m=0.0) == Decision("done", "short", 0.0)


def test_an_unmeasured_check_lifts_as_today():
    assert decide(None, redrives=0, drivable_m=0.2) == Decision("done", "unmeasured", 0.0)
