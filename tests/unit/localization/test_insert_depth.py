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
    decide,
    is_candidate,
    match_insertion,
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
    """Conveyor insertions: the general check refused (smallest eigenvalue: here lateral, a lone wall) though the
    entry axis was well seen."""
    from forklift_core.localization.scan_match import match_scans

    wall = [((3.0, -3.0), (3.0, 3.0))]
    p0, p1 = scan(wall, (0, 0, 0)), scan(wall, (0.40, 0, 0))
    assert match_scans(p0, p1, initial=(0.40, 0.0, 0.0)).reason == "degenerate"
    m = match_insertion(p0, p1, 0.40)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.40, abs=0.005)


def test_repeated_structure_that_captures_each_guess_is_unmeasured():
    """Codex B1 review P2: with repeated parallel faces each guess converged on its own value. Rack-like stubs every
    0.24 m along both walls: a guess one period off converges one period off, so the guesses disagree."""
    stubs = [((x, -1.5), (x, -1.2)) for x in np.arange(-3, 5, 0.24)] + [((x, 1.5), (x, 1.2)) for x in np.arange(-3, 5, 0.24)]
    world = CORRIDOR + stubs
    p0, p1 = scan(world, (0, 0, 0), beams=2880), scan(world, (0.40, 0, 0), beams=2880)
    assert match_insertion(p0, p1, 0.40, guess_offsets_m=(0.0, 0.24)).verdict == "unmeasured"


def test_a_face_that_moved_away_with_the_truck_is_unmeasured():
    """Plan review 3: a face moved 40 mm gave a 40 mm false shortfall at full inliers; with it left out the entry
    axis is no longer seen."""
    p0 = scan(CORRIDOR + [((3.0, -1.4), (3.0, 1.4))], (0, 0, 0))
    p1 = scan(CORRIDOR + [((3.04, -1.4), (3.04, 1.4))], (0.40, 0, 0))
    assert match_insertion(p0, p1, 0.40).matched_m == pytest.approx(0.36, abs=0.005)  # the false shortfall
    assert measure_insertion(p0, p1, 0.40).verdict == "unmeasured"


def test_a_face_that_moved_towards_the_truck_is_not_a_false_ok():
    """Codex B1 review P2: moved 40 mm towards the truck, 360 mm driven read 400 mm -- a 40 mm shortfall called ok."""
    p0 = scan(CORRIDOR + [((3.0, -1.4), (3.0, 1.4))], (0, 0, 0))
    p1 = scan(CORRIDOR + [((2.96, -1.4), (2.96, 1.4))], (0.36, 0, 0))
    assert measure_insertion(p0, p1, 0.36).verdict == "unmeasured"


def test_a_real_shortfall_survives_every_face_left_out():
    m = measure_insertion(scan(RACK, (0, 0, 0)), scan(RACK, (0.362, 0, 0)), 0.409)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.362, abs=0.005)


def test_a_check_over_its_time_limit_is_unmeasured():
    """Lead 2026-12-10: 0.5-2.9 s per check on ws1, perhaps 3-4x on the Jetson; over the limit the check is
    unmeasured (warned, the insertion lifts as today) instead of holding the truck."""
    m = measure_insertion(scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0)), 0.40, time_limit_s=0.0)
    assert (m.verdict, m.reason) == ("unmeasured", "time_limit")


def test_a_scan_without_line_faces_cannot_be_checked():
    """Codex B1 review P2: an end scan of unlabelled pieces gave a shortfall confirmed without one re-match."""
    pts = np.random.default_rng(0).uniform(-3, 3, (400, 2))
    assert measure_insertion(pts, pts.copy(), 0.0).verdict == "unmeasured"


def test_the_remaining_depth_counts_the_depth_at_p0():
    # target 330 mm, matched 383 mm, the tips 100 mm before the face at P0 -> 283 mm in, 47 mm left
    assert remaining_depth(0.330, -0.100, 0.383) == pytest.approx(0.047)


@pytest.mark.parametrize("end, ok", [("path_end", True), ("carriage_edge", False), ("pocket", False),
                                     ("obstacle", False), ("forward_limit", False)])
def test_only_an_insertion_that_ended_at_its_path_end_is_a_candidate(end, ok):
    assert is_candidate(end) is ok


def test_within_the_trigger_is_ok():
    assert decide(0.012, redrives=0, drivable_m=0.2) == Decision("done", "ok", 0.0)


def test_a_remaining_depth_whose_bound_is_over_the_trigger_is_re_driven():
    """Codex B1 review P2: 18 mm left, 23 mm with the match's uncertainty -- re-driven, never ended unconfirmed."""
    d = decide(0.018, redrives=0, drivable_m=0.2)
    assert d.action == "redrive" and d.segment_m == pytest.approx(0.018)


def test_a_shortfall_gets_a_re_drive_less_the_stopping_allowance_capped_by_the_limit():
    d = decide(0.047, redrives=0, drivable_m=0.2, stopping_allowance_m=0.005)
    assert d.action == "redrive" and d.segment_m == pytest.approx(0.042)
    assert decide(0.047, redrives=0, drivable_m=0.03).segment_m == pytest.approx(0.03)


def test_after_two_re_drives_a_shortfall_is_short_and_a_confirmed_depth_ok():
    assert decide(0.047, redrives=2, drivable_m=0.2) == Decision("done", "short", 0.0)
    assert decide(0.0, redrives=2, drivable_m=0.2) == Decision("done", "ok", 0.0)


def test_no_drivable_segment_under_the_forward_limit_is_short_without_a_re_drive():
    assert decide(0.047, redrives=0, drivable_m=0.0) == Decision("done", "short", 0.0)


def test_matches_whose_spread_crosses_a_verdict_are_unmeasured():
    """Codex B1 review 3 P2: 10 mm truly left, the full match ok, the lowest leave-out 7 mm less gave a 12 mm
    re-drive. Each end of the matches' spread decides; when they differ the check lifts as today."""
    assert decide(0.0193, remaining_least_m=0.0120, redrives=0, drivable_m=0.2) == Decision("done", "unmeasured", 0.0)
    assert decide(0.012, remaining_least_m=0.005, redrives=0, drivable_m=0.2) == Decision("done", "ok", 0.0)


def test_a_re_drive_both_ends_agree_on_takes_the_least_remaining():
    d = decide(0.047, remaining_least_m=0.040, redrives=0, drivable_m=0.2)
    assert d.action == "redrive" and d.segment_m == pytest.approx(0.040)


def test_an_unmeasured_check_lifts_as_today():
    assert decide(None, redrives=0, drivable_m=0.2) == Decision("done", "unmeasured", 0.0)


def test_a_long_structure_carrying_the_axis_alone_is_measured():
    """Stage A's recorded insertions: one face ahead 10.6-13.3 m long (hall wall, rack front, conveyor) carried nearly
    all the entry-axis information; a face longer than OBJECT_M is structure, not a thing that moves with the truck,
    and is not left out."""
    wide = [((-4.0, -5.0), (6.0, -5.0)), ((-4.0, 5.0), (6.0, 5.0)), ((3.0, -5.0), (3.0, 5.0))]
    m = measure_insertion(scan(wide, (0, 0, 0)), scan(wide, (0.40, 0, 0)), 0.40)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.40, abs=0.005)


WIDE_SIDES = [((-4.0, -3.75), (6.0, -3.75)), ((-4.0, 3.75), (6.0, 3.75))]


def _no_false_depth(m, truth):
    return m.verdict == "unmeasured" or m.matched_m <= truth + 0.005


def test_a_short_thing_in_line_with_a_long_wall_is_still_left_out():
    """Codex B1 review 2 P2: a 1.6 m face moved 40 mm towards the truck, in line with the fixed wall either side, was
    merged into one 7.5 m surface and never left out -- 360 mm read 372 mm. The length rule is per line piece."""
    def front(dm):  # the moving part split from the wall by a 0.25 m gap either side, then merged with it
        return [((3.0, -3.75), (3.0, -1.05)), ((3.0 + dm, -0.8), (3.0 + dm, 0.8)), ((3.0, 1.05), (3.0, 3.75))]
    m = measure_insertion(scan(WIDE_SIDES + front(0.0), (0, 0, 0)), scan(WIDE_SIDES + front(-0.04), (0.36, 0, 0)), 0.36)
    assert _no_false_depth(m, 0.36)


def test_a_leave_out_within_the_agreement_bound_still_lowers_the_depth():
    """Codex B1 review 2 P2: 378 mm driven, the full match 387 mm, the moved face left out 378 mm -- 9 mm, inside the
    agreement bound, turned a 22 mm shortfall into ok. The depth reached is the lowest of the matches."""
    def world(dm):
        return WIDE_SIDES + [((3.0, -3.75), (3.0, 3.75)), ((2.0 + dm, -0.35), (2.0 + dm, 0.35))]
    m = measure_insertion(scan(world(0.0), (0, 0, 0)), scan(world(-0.04), (0.378, 0, 0)), 0.378)
    # Codex B1 review 3 P3: measured, so the lowest-of path is what holds the value
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.378, abs=0.005)
    assert m.highest_m - m.matched_m > 0.004


@pytest.mark.parametrize("dm", [0.04, -0.04])
def test_two_faces_of_one_object_moved_together_are_left_out_together(dm):
    """Codex B1 review 3 P2: in a corridor along the axis, two faces within 2.8 m moved 40 mm together -- each left out
    alone, the other still carried the axis and agreed: 360 mm read 400 mm (ok for a 40 mm shortfall), or the
    opposite way a re-drive at the target. Short units within OBJECT_M of each other go out together as well."""
    def world(d):
        return CORRIDOR + [((1.5 + d, -1.4), (1.5 + d, -0.1)), ((2.3 + d, 0.1), (2.3 + d, 1.4))]
    m = measure_insertion(scan(world(0.0), (0, 0, 0)), scan(world(dm), (0.36, 0, 0)), 0.36)
    assert m.verdict == "unmeasured" or m.matched_m == pytest.approx(0.36, abs=0.005)


def test_faces_eighty_millimetres_apart_disagree_from_the_default_guesses():
    """Codex B1 review 2 P3: the review-1 case on the real call path (guesses 0 and +-0.1 m)."""
    stubs = [((x, -1.5), (x, -1.2)) for x in np.arange(-3, 5, 0.08)] + [((x, 1.5), (x, 1.2)) for x in np.arange(-3, 5, 0.08)]
    world = CORRIDOR + stubs
    m = match_insertion(scan(world, (0, 0, 0), beams=2880), scan(world, (0.40, 0, 0), beams=2880), 0.40)
    assert m.verdict == "unmeasured" or m.matched_m == pytest.approx(0.40, abs=0.005)


def _matcher_that_never_meets_its_step_rule(monkeypatch, drift_m):
    """match_scans as a noisy scan made it in the B2a Isaac run (s3_s40): the real match, reported not_converged
    (pairings flipping in a cycle longer than two, the pose still); a second run from its end moves ``drift_m``."""
    import dataclasses

    from forklift_core.localization import insert_depth, scan_match

    calls = {"n": 0}

    def fake(reference, live, initial=(0.0, 0.0, 0.0), **kw):
        real = scan_match.match_scans(reference, live, initial=initial, **kw)
        calls["n"] += 1
        settled = initial if calls["n"] % 2 == 0 else real.pose
        pose = (settled[0] + (drift_m if calls["n"] % 2 == 0 else 0.0), settled[1], settled[2])
        return dataclasses.replace(real, accepted=False, reason="not_converged", pose=tuple(pose))

    monkeypatch.setattr(insert_depth, "match_scans", fake)
    return calls


def test_a_match_that_settles_without_meeting_the_step_rule_is_taken(monkeypatch):
    """Stage B2a Isaac s3_s40: 4 of 6 noise draws refused a leave-out as not_converged though two runs ended within
    0.1 mm of each other; the check then said unmeasured on a 24 mm shortfall."""
    p0, end = scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0))
    _matcher_that_never_meets_its_step_rule(monkeypatch, 0.0)
    m = measure_insertion(p0, end, 0.40)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.40, abs=0.005)


def test_a_match_still_moving_on_its_second_run_is_not_taken(monkeypatch):
    p0, end = scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0))
    _matcher_that_never_meets_its_step_rule(monkeypatch, 0.005)
    m = measure_insertion(p0, end, 0.40)
    assert m.verdict == "unmeasured"


def test_a_given_reference_index_and_normals_give_the_default_match():
    """Insert depth cost (lead 2026-12-11, ws1 about 2 s): match_scans and the information rows take the reference's
    normals and a nearest-neighbour query precomputed; given the defaults' own values they match the same."""
    from scipy.spatial import cKDTree

    from forklift_core.localization.scan_match import _information_rows, _nearest, _normals, match_scans

    p0, end = scan(RACK, (0, 0, 0)), scan(RACK, (0.37, 0.02, 0.01))
    tree = cKDTree(p0)
    a = match_scans(p0, end, initial=(0.4, 0.0, 0.0))
    b = match_scans(p0, end, initial=(0.4, 0.0, 0.0), normals=_normals(p0), nearest=tree.query)
    assert a.reason == b.reason and np.allclose(a.pose, b.pose, atol=1e-9)
    ja = _information_rows(p0, _normals(p0), end, a.pose, 0.05)[0]
    jb = _information_rows(p0, _normals(p0), end, a.pose, 0.05, nearest=tree.query)[0]
    assert np.allclose(ja, jb)
    assert np.array_equal(_nearest(p0, end)[0], tree.query(end)[1])


def test_each_reference_has_its_own_normals_as_the_brute_force_gives():
    """Codex B2c review P2: a P0 leave-out kept the full scan's normals at its remaining points -- a moved face's
    neighbours kept its pull and a synthetic case's least remaining crossed 15 mm. Each reference's normals are its
    own, from the tree's neighbours, equal to the brute force's up to sign."""
    from forklift_core.localization.insert_depth import _reference
    from forklift_core.localization.scan_match import _normals

    p0 = scan(RACK, (0, 0, 0))
    keep = np.ones(len(p0), bool)
    keep[::7] = False
    for points in (p0, p0[keep]):
        mine, brute = _reference(points)[1], _normals(points)
        assert np.allclose(np.abs((mine * brute).sum(1)), 1.0, atol=1e-6)


@pytest.mark.parametrize("missing,search", [(("scipy",), "numba"), (("scipy", "numba"), "brute")])
def test_without_scipy_the_check_measures_the_same(monkeypatch, missing, search):
    """Codex B2c review P2: scipy is not a declared dependency (the Jetson's extras); without it the check measured
    nothing (error -> unmeasured). It takes the compiled search (8-12 s a check on the Jetson before, 2026-12-22), and
    without numba either the brute force, slower but the same."""
    import builtins

    from forklift_core.localization import insert_depth

    real_import = builtins.__import__

    if "numba" not in missing:
        pytest.importorskip("numba")
        from forklift_core.localization import near_numba  # noqa: F401 -- loaded: only scipy is asked for below

    def without(name, *a, **k):
        if name.partition(".")[0] in missing:
            raise ModuleNotFoundError(name)
        return real_import(name, *a, **k)

    monkeypatch.setattr(builtins, "__import__", without)
    if "numba" in missing:
        monkeypatch.setattr(insert_depth, "_compiled", lambda: None)  # it may be loaded here already
    assert insert_depth.search_name() == search
    m = measure_insertion(scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0)), 0.40)
    assert m.verdict == "measured" and m.matched_m == pytest.approx(0.40, abs=0.005)


def test_the_check_computes_no_brute_force_normals(monkeypatch):
    """The profile of seed 40's check (9 s): the brute-force normals of the reference were recomputed in every match
    and every information row (97 calls, 3.6 s). Now each reference's once, from its tree."""
    from forklift_core.localization import insert_depth, scan_match

    calls = {"n": 0}
    real = scan_match._normals

    def counted(points, *a, **k):
        calls["n"] += 1
        return real(points, *a, **k)

    monkeypatch.setattr(scan_match, "_normals", counted)
    monkeypatch.setattr(insert_depth, "_normals", counted)
    m = measure_insertion(scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0)), 0.40)
    assert m.verdict == "measured" and calls["n"] == 0


def test_an_end_leave_out_still_needs_30_reference_points(monkeypatch):
    """Codex B2c review 2 P2: with the full P0 as a shared reference the 30-point floor was checked on the live side
    only; a 29-point P0 passed where it was one_face before."""
    from forklift_core.localization import insert_depth

    p0, end = scan(RACK, (0, 0, 0)), scan(RACK, (0.40, 0, 0))
    full = insert_depth._reference(p0)
    monkeypatch.setattr(insert_depth, "_reference", lambda pts: (full[0][:29], full[1][:29], full[2])
                        if len(np.asarray(pts).reshape(-1, 2)) == len(p0) else full)
    monkeypatch.setattr(insert_depth, "match_insertion", lambda *a, **k: insert_depth.InsertMeasure(
        "measured", "ok", 0.40, 500.0, (0.40, 0.0, 0.0)))
    assert measure_insertion(p0, end, 0.40).reason == "one_face"


def test_a_sixth_neighbour_tie_takes_the_brute_force_neighbours():
    """Codex B2c review 2-3 P2: under the A2M12 driver's 0.25 mm range quantisation a row's sixth and seventh
    neighbours can be at exactly the same distance; the tree and the full sort then picked different ones and a least
    remaining crossed 15 mm. A tied row takes the full sort's neighbours: the normals equal the brute force's."""
    from forklift_core.localization.insert_depth import _reference
    from forklift_core.localization.scan_match import _normals

    rng = np.random.default_rng(0)
    for _ in range(48):  # scan-like rings on 720 slots on the 0.25 mm grid; draws 36 and 47 have a changed tie
        angle = np.arange(720) * 2 * math.pi / 720
        r = np.round((2 + 0.5 * np.sin(3 * angle) + rng.normal(0, 0.01, 720)) / 0.00025) * 0.00025
        points = np.round(np.column_stack((r * np.cos(angle), r * np.sin(angle))) / 0.00025) * 0.00025
        mine, brute = _reference(points)[1], _normals(points)
        assert np.allclose(np.abs((mine * brute).sum(1)), 1.0, atol=1e-9)
