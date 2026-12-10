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
    assert (v.verdict, v.reason) == ("unmeasured", "guesses_disagree")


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


def test_the_guard_moves_only_the_prior_and_acts_on_scans_that_reached_the_bridge():
    """The reference is held until 0.3 m of raw travel; only a scan that reached the bridge (``sent``) is checked or
    becomes the reference; the raw pose is never changed; after a flag every later prior carries the offset."""
    g = SpinGuard(mount=MOUNT)
    g.ready()
    assert g.prior((0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)
    g.sent(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0)
    g.sent(2, scan(ROOM, (0.01, 0, 0)), (0.20, 0.0, 0.0), 0.5)  # under 0.3 m of raw travel: no check
    assert g.record()["events"] == [] and g.prior((0.20, 0.0, 0.0)) == (0.20, 0.0, 0.0)
    g.prior((0.46, 0.0, 0.0))  # a prior for a scan that never reached the bridge changes nothing
    assert g.record()["offset_m"] == (0.0, 0.0)
    g.sent(3, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), 1.0)
    ev = g.record()["events"][-1]
    assert ev["verdict"] == "over" and ev["ref_id"] == 1
    assert g.record()["offset_m"][0] == pytest.approx(-0.43, abs=0.01)
    assert g.prior((0.53, 0.0, 0.0))[0] == pytest.approx(0.10, abs=0.015)  # carried, flag or not
    g.sent(4, scan(ROOM, (0.10, 0, 0)), (0.53, 0.0, 0.0), 1.5)  # the flagged scan is the new reference
    assert len(g.record()["events"]) == 1
    g.ready()  # a new instance: start again from the raw pose
    assert g.prior((0.53, 0.0, 0.0)) == (0.53, 0.0, 0.0)


def test_before_ready_the_prior_is_the_raw_pose_and_nothing_is_checked():
    g = SpinGuard(mount=MOUNT)
    g.sent(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0)
    g.sent(2, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), 1.0)
    assert g.prior((0.46, 0.0, 0.0)) == (0.46, 0.0, 0.0) and g.record()["events"] == []


def test_a_reversal_moves_the_reference_so_the_spin_after_it_is_caught():
    """Learner run b117all3 at the real cadence: the spins came as the truck began to reverse; holding the pair that
    straddled the reversal threw them away. The first scan going back becomes the reference instead."""
    g = SpinGuard(mount=MOUNT)
    g.ready()
    g.sent(1, scan(ROOM, (0.0, 0, 0)), (0.0, 0.0, 0.0), 0.0)
    g.sent(2, scan(ROOM, (0.25, 0, 0)), (0.25, 0.0, 0.0), 1.0)
    g.sent(3, scan(ROOM, (0.23, 0, 0)), (0.23, 0.0, 0.0), 1.2)  # the first scan going back (2 cm)
    g.sent(4, scan(ROOM, (0.20, 0, 0)), (-0.23, 0.0, 0.0), 2.0)  # 0.46 counted backwards, 0.03 driven
    assert g.record()["events"][-1]["verdict"] == "over" and g.record()["events"][-1]["ref_id"] == 3
    assert g.prior((-0.23, 0.0, 0.0))[0] == pytest.approx(0.20, abs=0.01)


def test_a_fast_turn_during_the_check_holds_it():
    g = SpinGuard(mount=MOUNT)
    g.ready()
    g.sent(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0)
    g.sent(2, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.06), 0.1)  # 0.6 rad/s since the last scan
    assert g.record()["events"][-1]["verdict"] == "held" and g.record()["offset_m"] == (0.0, 0.0)


def test_a_check_run_by_an_executor_moves_the_offset_when_it_lands():
    """Off the tick: the check runs on the executor; until it lands the prior keeps the old offset."""
    jobs = []

    class Later:
        def submit(self, fn, *a, **k):
            jobs.append((fn, a, k))

    g = SpinGuard(mount=MOUNT, executor=Later())
    g.ready()
    g.sent(1, scan(ROOM, (0, 0, 0)), (0.0, 0.0, 0.0), 0.0)
    g.sent(2, scan(ROOM, (0.03, 0, 0)), (0.46, 0.0, 0.0), 1.0)
    g.sent(3, scan(ROOM, (0.04, 0, 0)), (0.47, 0.0, 0.0), 1.1)  # a check is running: no second one
    assert len(jobs) == 1 and g.prior((0.47, 0.0, 0.0)) == (0.47, 0.0, 0.0)
    fn, a, k = jobs.pop()
    fn(*a, **k)
    assert g.prior((0.47, 0.0, 0.0))[0] == pytest.approx(0.04, abs=0.01)


def ranges(world, laser_pose, beams=720):
    """Ranges (NaN for no return) of the same ray cast, beam k at -pi + k * 2 pi / beams."""
    x, y, yaw = laser_pose
    out = np.full(beams, np.nan)
    for k, a in enumerate(np.linspace(-math.pi, math.pi, beams, endpoint=False)):
        dx, dy = math.cos(yaw + a), math.sin(yaw + a)
        for (ax, ay), (bx, by) in world:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - x) * ey - (ay - y) * ex) / den
            u = ((ax - x) * dy - (ay - y) * dx) / den
            if 0.05 < t < 8.0 and 0.0 <= u <= 1.0 and not t > np.nan_to_num(out[k], nan=np.inf):
                out[k] = t
    return out


def test_the_runner_guard_starts_once_the_tracker_is_ready_and_works_in_the_base_frame():
    """LinkGuard: raw until the SLAM tracker leaves warming up (the start scans go raw); then a spin seen through the
    laser 0.22 m ahead of the rear axle (base 0.34 ahead, laser 0.12 behind base) moves the base prior back."""
    from forklift_core.localization.travel_check import LinkGuard

    g = LinkGuard(rear_offset_m=0.34, laser_x_m=-0.12)
    inc = 2 * math.pi / 720

    def send(k, base_true, base_odom, t):
        lx = base_true[0] - 0.12  # laser in the world, heading 0
        g.sent(k, t, ranges(ROOM, (lx, base_true[1], 0.0)), -math.pi, inc, 0.2, 12.0, base_odom)

    g.update("warming_up")
    send(1, (0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
    send(2, (0.03, 0.0), (0.46, 0.0, 0.0), 1.0)
    assert g.prior((0.46, 0.0, 0.0)) == (0.46, 0.0, 0.0) and g.record()["events"] == []
    g.update("tracking")
    send(3, (0.03, 0.0), (0.46, 0.0, 0.0), 2.0)
    send(4, (0.06, 0.0), (0.92, 0.0, 0.0), 3.0)  # another 0.46 counted, 0.03 driven
    assert g.record()["events"][-1]["verdict"] == "over"
    assert g.prior((0.92, 0.0, 0.0))[0] == pytest.approx(0.49, abs=0.01)
    g.update("warming_up")  # a new instance: raw again until it is ready
    assert g.prior((0.92, 0.0, 0.0)) == (0.92, 0.0, 0.0)
