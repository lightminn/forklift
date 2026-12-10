"""The two-scan travel check against the encoders (docs/plans/2026-12-10-insert-depth-lidar-check.md 3b): the spin
guard's verdicts on synthetic ray-cast scans, and the guard's reference / candidate / commit / offset life cycle."""
import math

import numpy as np
import pytest

from forklift_core.localization.travel_check import SpinGuard, check_travel

MOUNT = (0.0, 0.0, 0.0)  # laser at the rear axle in these scenes


def box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


ROOM = box(-3.0, -2.0, 4.0, 2.5) + [((1.0, -2.0), (1.0, -1.2)), ((2.5, 2.5), (2.5, 1.6)), ((-1.5, 2.5), (-1.0, 1.8))]


def scan(world, pose, beams=720, max_range=8.0):
    """Laser-frame points of the first hits from ``pose`` (x, y, yaw) against line segments."""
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


def test_a_start_spin_is_caught_and_measured():
    """Learner run b117all3: 0.46 m counted, 0.03 m driven."""
    v = check_travel(scan(ROOM, (0, 0, 0)), scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), mount=MOUNT)
    assert v.verdict == "over" and v.over_m == pytest.approx(0.43, abs=0.01) and v.matched_m == pytest.approx(0.03, abs=0.01)


def test_a_normal_drive_is_not_flagged():
    v = check_travel(scan(ROOM, (0, 0, 0)), scan(ROOM, (0.30, 0.02, 0.03)), (0.30, 0.02, 0.03), mount=MOUNT)
    assert v.verdict == "ok" and abs(v.over_m) < 0.01


def test_only_the_travel_axis_is_compared():
    """Conveyor runs: accepted matches off 0.12-0.14 m sideways were right along the travel."""
    v = check_travel(scan(ROOM, (0, 0, 0)), scan(ROOM, (0.30, 0.0, 0.0)), (0.30, 0.12, 0.0), mount=MOUNT)
    assert v.verdict == "ok"


@pytest.mark.parametrize("kwargs, step", [({}, (0.05, 0.0, 0.0)), ({"mixed": True}, (0.30, 0.0, 0.0)),
                                          ({"turn_rate": 0.3}, (0.30, 0.0, 0.0))])
def test_a_pair_that_cannot_fix_a_direction_is_held(kwargs, step):
    v = check_travel(scan(ROOM, (0, 0, 0)), scan(ROOM, (0.03, 0, 0)), step, mount=MOUNT, **kwargs)
    assert v.verdict == "held"


def test_too_few_points_is_unmeasured():
    far = [((7.5, -0.2), (7.5, 0.2))]
    v = check_travel(scan(far, (0, 0, 0)), scan(far, (0.03, 0, 0)), (0.46, 0.0, 0.0), mount=MOUNT)
    assert v.verdict == "unmeasured"


def test_a_repeated_structure_at_the_step_length_is_never_a_spin():
    """Codex plan review 6 P1: posts every 0.46 m, a normal 0.46 m drive -- the odometry guess and the zero guess both
    match, 0.46 apart; the lower residual would have taken 0.46 m off."""
    posts = [seg for x in np.arange(-3.0, 6.0, 0.46) for y in (-1.0, 1.0) for seg in box(x - 0.05, y - 0.05, x + 0.05, y + 0.05)]
    v = check_travel(scan(posts, (0, 0, 0)), scan(posts, (0.46, 0, 0)), (0.46, 0.0, 0.0), mount=MOUNT)
    assert v.verdict == "ok"  # the odometry guess agrees: no correction, the zero guess is not run
    # and where the odometry guess does not settle it (counted 0.40, the posts' period 0.46), the two guesses
    # land on different posts: unmeasured, never a correction
    v = check_travel(scan(posts, (0, 0, 0)), scan(posts, (0.46, 0, 0)), (0.40, 0.0, 0.0), mount=MOUNT)
    assert v.verdict != "over"


def test_one_structure_alone_on_the_travel_axis_is_not_enough():
    """Codex plan review 6 P1: corridor walls along the travel carry nothing on its axis; the only structure across it
    (a box whose face is cut by a 0.5 m gap) moves 0.08 m with the truck while it drives 0.30 m -- the match says 0.22
    with plenty of axis information, all of it from the box: no offset from that."""
    walls = [((-3.0, -1.5), (6.0, -1.5)), ((-3.0, 1.5), (6.0, 1.5))]
    def boxed(dx):
        return walls + [((2.0 + dx, -1.2), (2.0 + dx, -0.25)), ((2.0 + dx, 0.25), (2.0 + dx, 1.2)),
                        ((2.0 + dx, -1.2), (2.6 + dx, -1.2)), ((2.0 + dx, 1.2), (2.6 + dx, 1.2))]
    v = check_travel(scan(boxed(0.0), (0, 0, 0)), scan(boxed(0.08), (0.30, 0, 0)), (0.30, 0.0, 0.0), mount=MOUNT)
    assert (v.verdict, v.reason) == ("unmeasured", "one_structure")
    assert v.matched_m == pytest.approx(0.22, abs=0.01)  # the match itself was fooled


def test_a_door_across_two_bearing_sectors_is_one_surface():
    """Codex impl review 1 P1: corridor walls along the travel, one door face ahead-left (bearings 17-56 degrees,
    across the 45-degree sector line) moving 0.08 m with the truck while it drives 0.30 m -- leaving out a sector
    left part of the same face; leaving out the surface leaves nothing on the axis."""
    walls = [((-3.0, -1.6), (6.0, -1.6)), ((-3.0, 1.6), (6.0, 1.6))]
    door = lambda dx: [((1.0 + dx, 0.3), (1.0 + dx, 1.5))]  # noqa: E731
    v = check_travel(scan(walls + door(0.0), (0, 0, 0)), scan(walls + door(0.08), (0.30, 0, 0)), (0.30, 0.0, 0.0),
                     mount=MOUNT)
    assert v.verdict != "over"


def test_a_box_whose_two_faces_both_move_is_not_a_correction():
    """Codex impl review 2 P1 (its scene): corridor walls along the travel, a diamond box across the corridor ahead
    showing two faces, moving 0.08 m with the truck while it drives 0.45 m -- leaving out either face kept the other
    (over, 0.37); the two faces meet at a corner and go out together."""
    walls = [((-10.0, -2.5), (10.0, -2.5)), ((-10.0, 2.5), (10.0, 2.5))]
    def diamond(x):
        return [((x, 0.0), (x + 1.3, 1.3)), ((x, 0.0), (x + 1.3, -1.3)), ((x + 2.6, 0.0), (x + 1.3, 1.3)),
                ((x + 2.6, 0.0), (x + 1.3, -1.3))]
    v = check_travel(scan(walls + diamond(1.0), (0, 0, 0), beams=1600), scan(walls + diamond(1.08), (0.45, 0, 0), beams=1600),
                     (0.45, 0.0, 0.0), mount=MOUNT)
    assert v.verdict == "unmeasured"


def test_an_object_whose_faces_a_gap_separates_goes_out_whole():
    """Codex impl review 3 P1 (its scene): an open frame 1.9 m across whose two faces are 0.43 m apart in the scan
    (two runs at the 0.2 m gap) moving 0.08 m with the truck -- leaving out either run kept the other face."""
    walls = [((-10.0, -2.5), (10.0, -2.5)), ((-10.0, 2.5), (10.0, 2.5))]
    frame = lambda dx: [((1.0 + dx, -0.95), (1.0 + dx, -0.23)), ((1.14 + dx, 0.20), (1.14 + dx, 0.95))]  # noqa: E731
    v = check_travel(scan(walls + frame(0.0), (0, 0, 0), beams=1600), scan(walls + frame(0.08), (0.45, 0, 0), beams=1600),
                     (0.45, 0.0, 0.0), mount=MOUNT)
    assert v.verdict == "unmeasured"


def test_points_on_no_surface_never_corroborate_a_correction():
    """Codex impl review 2 P1: an object of short faces (each under the line length, so on no surface) moving 0.08 m
    with the truck -- left in every leave-out, it carried every one of them; only surface points corroborate."""
    walls = [((-3.0, -1.6), (7.0, -1.6)), ((-3.0, 1.6), (7.0, 1.6))]
    def crate(dx):  # a zigzag of 0.1 m faces across the corridor, ahead
        xs = [2.5 + dx + (0.07 if k % 2 else 0.0) for k in range(13)]
        ys = np.linspace(-1.2, 1.2, 13)
        return walls + [((xs[k], ys[k]), (xs[k + 1], ys[k + 1])) for k in range(12)]
    v = check_travel(scan(crate(0.0), (0, 0, 0), beams=1600), scan(crate(0.08), (0.45, 0, 0), beams=1600),
                     (0.45, 0.0, 0.0), mount=MOUNT)
    assert v.verdict == "unmeasured"


def test_a_check_past_its_time_budget_publishes_unmeasured():
    """Codex impl review 2 P2: the check precedes the scan within the link's 1 s reply limit; past its budget it
    stops at the next match and the scan goes out with the offset it had."""
    v = check_travel(scan(ROOM, (0, 0, 0)), scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), mount=MOUNT, budget_s=0.0)
    assert (v.verdict, v.reason) == ("unmeasured", "budget")
    g = SpinGuard(mount=MOUNT, budget_s=0.0)
    g.ready()
    g.on_scan(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0, processed=True)
    prior = g.on_scan(2, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), 0.5, processed=True)
    assert prior == pytest.approx((0.46, 0.0, 0.0)) and g.events[-1]["reason"] == "budget"
    assert g.events[-1]["check_s"] >= 0.0


def test_a_last_match_that_ends_past_the_budget_commits_nothing(monkeypatch):
    """Codex impl review 3 P2: the last match started at 0.49 s and ended at 0.51 s -- the offset was still taken."""
    import types

    import forklift_core.localization.travel_check as tc

    a, b = scan(ROOM, (0, 0, 0)), scan(ROOM, (0.03, 0, 0))
    clock = {"t": 0.0}
    real = tc.match_scans

    def timed(*args, **kwargs):
        clock["t"] += 0.05
        return real(*args, **kwargs)

    monkeypatch.setattr(tc, "match_scans", timed)
    monkeypatch.setattr(tc, "time", types.SimpleNamespace(monotonic=lambda: clock["t"]))
    v = check_travel(a, b, (0.46, 0.0, 0.0), mount=MOUNT, budget_s=10.0)
    assert v.verdict == "over"
    used = clock["t"]  # the whole check's matches at 0.05 s each
    clock["t"] = 0.0
    v = check_travel(a, b, (0.46, 0.0, 0.0), mount=MOUNT, budget_s=used - 0.01)  # the last match ends past it
    assert (v.verdict, v.reason) == ("unmeasured", "budget")


def test_a_check_that_finds_nothing_wrong_needs_one_match():
    """An ok from the odometry guess changes nothing, so no zero guess and no leave-out are run for it."""
    import forklift_core.localization.travel_check as tc

    calls = []
    real = tc.match_scans
    tc.match_scans = lambda *a, **k: calls.append(1) or real(*a, **k)
    try:
        v = check_travel(scan(ROOM, (0, 0, 0)), scan(ROOM, (0.30, 0, 0)), (0.30, 0.0, 0.0), mount=MOUNT)
    finally:
        tc.match_scans = real
    assert v.verdict == "ok" and len(calls) == 1


def test_the_guard_corrects_each_processed_pair_before_its_scan_goes_out():
    """Plan 3b after Codex impl review 1 P1: the check runs on consecutive scans SLAM processes, before the scan is
    published, so the prior's change between two processed scans is exactly that pair's over-count (slam_toolbox
    starts from its last corrected pose plus the prior's change: nothing it absorbed is counted again). Scans SLAM does
    not process go with the current prior and are not checked."""
    g = SpinGuard(mount=MOUNT, budget_s=30.0)  # the budget is tested on its own
    g.ready()
    assert g.on_scan(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0, processed=True) == (0.0, 0.0, 0.0)
    assert g.on_scan(2, scan(ROOM, (0.02, 0, 0)), (0.30, 0.0, 0.0), 0.5, processed=False) == (0.30, 0.0, 0.0)
    p3 = g.on_scan(3, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), 1.0, processed=True)
    assert p3[0] == pytest.approx(0.03, abs=0.01)  # this scan's own prior already corrected
    ev = g.record()["events"][-1]
    assert (ev["verdict"], ev["ref_id"], ev["scan_id"]) == ("over", 1, 3)
    p4 = g.on_scan(4, scan(ROOM, (0.50, 0, 0)), (0.93, 0.0, 0.0), 2.0, processed=True)  # a normal 0.47 m
    assert p4[0] == pytest.approx(0.50, abs=0.01) and g.record()["events"][-1]["verdict"] == "ok"
    assert g.record()["events"][-1]["ref_id"] == 3
    g.ready()  # a new instance: raw again
    assert g.on_scan(5, scan(ROOM, (0.5, 0, 0)), (0.93, 0.0, 0.0), 3.0, processed=True) == (0.93, 0.0, 0.0)


def test_before_ready_the_prior_is_the_raw_pose_and_nothing_is_checked():
    g = SpinGuard(mount=MOUNT, budget_s=30.0)  # the budget is tested on its own
    g.on_scan(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0, processed=True)
    assert g.on_scan(2, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), 1.0, processed=True) == (0.46, 0.0, 0.0)
    assert g.record()["events"] == []


def test_a_reversal_inside_the_pair_moves_the_reference_to_the_first_scan_going_back():
    """Learner run b117all3: the spins came as the truck began to reverse. The pair is checked from the first scan
    going back (one SLAM did not process: still inside the pair, so the prior's change stays this pair's)."""
    g = SpinGuard(mount=MOUNT, budget_s=30.0)  # the budget is tested on its own
    g.ready()
    g.on_scan(1, scan(ROOM, (0.0, 0, 0)), (0.0, 0.0, 0.0), 0.0, processed=True)
    g.on_scan(2, scan(ROOM, (0.25, 0, 0)), (0.25, 0.0, 0.0), 1.0, processed=False)
    g.on_scan(3, scan(ROOM, (0.23, 0, 0)), (0.23, 0.0, 0.0), 1.2, processed=False)  # the first scan going back
    p = g.on_scan(4, scan(ROOM, (0.20, 0, 0)), (-0.23, 0.0, 0.0), 2.0, processed=True)  # 0.46 counted back, 0.03 driven
    ev = g.record()["events"][-1]
    assert (ev["verdict"], ev["ref_id"]) == ("over", 3) and p[0] == pytest.approx(0.20, abs=0.01)


def test_a_fast_turn_inside_the_pair_holds_it():
    g = SpinGuard(mount=MOUNT, budget_s=30.0)  # the budget is tested on its own
    g.ready()
    g.on_scan(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0, processed=True)
    p = g.on_scan(2, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.06), 0.1, processed=True)  # 0.6 rad/s
    assert g.record()["events"][-1]["verdict"] == "held" and p == (0.46, 0.0, 0.06)


def _noisy(points, seed, s0=0.003, k=0.005):
    """The bench-measured A2 spread (a2_bench): sigma = 3 mm + 0.5 % of the range along each beam, cut at 3 sigma."""
    rng = np.random.default_rng(seed)
    r = np.hypot(points[:, 0], points[:, 1])
    sg = s0 + k * r
    r2 = r + np.clip(rng.normal(0.0, sg), -np.maximum(0.02, 3 * sg), np.maximum(0.02, 3 * sg))
    return points * (r2 / r)[:, None]


def test_a_noisy_wall_stays_one_surface():
    """Plan 3b (2026-12-10): with the bench noise a 3 cm split broke walls into pieces too short to be lines; the
    split reads a 5-beam range median and splits over 6 cm, the labels stay on the raw points."""
    from forklift_core.localization.travel_check import surfaces

    wall = [((2.0, -3.0), (2.0, 3.0))]
    pts = _noisy(scan(wall, (0, 0, 0), beams=1440), seed=4)
    labels = surfaces(pts)
    assert len(labels) == len(pts)
    assert np.mean(labels >= 0) > 0.9 and len(set(labels[labels >= 0])) == 1


def test_most_start_spins_are_caught_under_the_bench_noise():
    """Plan 3b time box (lead 2026-12-10): at least half the large spins caught under the bench noise. A miss is never
    a wrong correction: the match is right, the leave-outs find no second structure to corroborate it (unmeasured)."""
    verdicts = [check_travel(_noisy(scan(ROOM, (0, 0, 0), beams=1440), seed),
                             _noisy(scan(ROOM, (0.03, 0, 0), beams=1440), seed + 10), (0.46, 0.0, 0.0), mount=MOUNT)
                for seed in range(1, 11)]
    caught = [v for v in verdicts if v.verdict == "over"]
    assert len(caught) >= 5 and all(v.over_m == pytest.approx(0.43, abs=0.02) for v in caught)
    assert all(v.verdict == "unmeasured" for v in verdicts if v.verdict != "over")


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_a_normal_drive_is_not_flagged_under_the_bench_noise(seed):
    v = check_travel(_noisy(scan(ROOM, (0, 0, 0), beams=1440), seed),
                     _noisy(scan(ROOM, (0.30, 0.02, 0.03), beams=1440), seed + 10), (0.30, 0.02, 0.03), mount=MOUNT)
    assert v.verdict != "over"
