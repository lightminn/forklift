"""Drive-to-spot plan D3: the loose steering link file and its play operator."""

import math

import numpy as np
import pytest

from forklift_core.plant import steer_link as sl

# the 2026-12-21 rolls (kth deg, approach, wheel deg; rolls.json of steer_yaw-mainb/-mainc), part of the file's fit:
# "below" approached turning up, "above" turning down, "stood" stood and then reversed (either branch or between)
ROLLS = [(-0.18, "above", -0.43), (0.35, "above", -0.41), (-0.53, "below", -1.96), (9.05, "below", 3.02),
         (-8.44, "above", -3.53), (8.96, "above", 4.30), (-9.58, "below", -9.26), (8.96, "below", 3.36),
         (-9.14, "above", -3.99), (8.88, "above", 3.68), (-8.88, "below", -7.75), (15.29, "below", 6.49),
         (-15.03, "above", -9.63)]
STOOD = [(-0.44, -0.63), (0.26, -0.66), (9.05, 3.72), (-8.70, -4.70), (8.79, 3.51), (-8.79, -7.99), (15.21, 7.16),
         (-15.03, -11.04)]


def test_the_file_loads_and_keeps_up_below_down_over_the_mechanism():
    link = sl.load(use="loose")
    for q in np.radians(np.linspace(-30.3, 30.3, 121)):
        assert link.branch(0, q) <= link.branch(1, q) + 1e-12
    assert link.measured_q["up"] == pytest.approx((math.radians(-10.55), math.radians(15.38)))
    assert link.measured_q["down"] == pytest.approx((math.radians(-16.08), math.radians(15.38)))
    assert sl.measured(link, math.radians(-5.0)) and not sl.measured(link, math.radians(-12.0))


@pytest.mark.parametrize("kth,side,wheel", ROLLS)
def test_each_approached_roll_lies_on_its_branch(kth, side, wheel):
    """Within 0.9 deg: two rolls at the same approach were averaged into one point, and those pairs differ by up to
    1.5 deg (-9.58/-9.26 and -8.88/-7.75)."""
    link = sl.load(use="loose")
    got = math.degrees(link.branch(0 if side == "below" else 1, math.radians(kth)))
    assert got == pytest.approx(wheel, abs=0.9)


@pytest.mark.parametrize("kth,wheel", STOOD)
def test_each_stood_roll_lies_between_the_branches(kth, wheel):
    """Within the repeat measured over both days (0.47 deg, one sigma; the table is their one fit since 12-22)."""
    link = sl.load(use="loose")
    q = math.radians(kth)
    assert math.degrees(link.branch(0, q)) - 0.47 <= wheel <= math.degrees(link.branch(1, q)) + 0.47


def test_the_operator_holds_inside_the_band_and_follows_the_branch_outside():
    link = sl.load(use="loose")
    w = link.branch(1, 0.0)
    assert link.step(w, math.radians(1.0)) == w  # up 1 deg from straight: inside the band, the wheel stays
    w = link.step(w, math.radians(12.0))
    assert w == pytest.approx(link.branch(0, math.radians(12.0)))
    assert link.step(w, math.radians(11.0)) == w  # back 1 deg: inside again


def test_model_arg_is_the_mcu_models_two_tables_in_rad():
    link = sl.load(use="loose")
    up, down = link.model_arg().split("/")
    pts = [tuple(map(float, p.split(":"))) for p in up.split(",")]
    assert len(pts) == len(link.up) and pts[0] == pytest.approx(tuple(link.up[0]), abs=1e-6)
    assert len(down.split(",")) == len(link.down)


def test_a_branch_above_the_other_refuses():
    with pytest.raises(ValueError):
        sl.SteerLink(np.array([[0.0, 0.1], [0.1, 0.2]]), np.array([[0.0, 0.0], [0.1, 0.1]]), {})


def test_branches_crossing_beyond_their_knots_refuse():
    """Codex A P2-3: 0:0,0.1:0.1 / 0:0.05,0.1:0.11 is fine at the knots and crosses by q = 0.2 rad."""
    with pytest.raises(ValueError):
        sl.SteerLink(np.array([[0.0, 0.0], [0.1, 0.1]]), np.array([[0.0, 0.05], [0.1, 0.11]]), {})


# up above down only between q = 0 and 0.001 rad (0.0006 > 0.0005 at its knot q = 0.0005), at or below it at every
# multiple of 0.001 rad and along both end slopes' continuations (Codex A r3 P2: a sampled check passes it)
UP_SPIKE = np.array([[-0.1, -0.1], [-0.05, -0.05], [0.0, -0.0001], [0.0005, 0.0006], [0.001, 0.0009], [0.1, 0.0999]])


def test_the_spike_is_up_above_down_only_between_samples():
    down = np.array([[-0.1, -0.1], [0.1, 0.1]])
    link = sl.SteerLink.__new__(sl.SteerLink)
    object.__setattr__(link, "up", UP_SPIKE)
    object.__setattr__(link, "down", down)
    qs = np.linspace(-sl.RANGE_RAD, sl.RANGE_RAD, 1081)
    assert all(link.branch(0, q) <= link.branch(1, q) + 1e-12 for q in qs)
    assert link.branch(0, 0.0005) > link.branch(1, 0.0005)


def test_a_crossing_between_any_samples_refuses():
    """Codex A r2 P2-3: up above down only around q = 0.0005 rad, between two 0.001 rad samples."""
    with pytest.raises(ValueError):
        sl.SteerLink(UP_SPIKE, np.array([[-0.1, -0.1], [0.1, 0.1]]), {})


def test_reach_curvature_is_the_weaker_side_shrunk_by_the_uncertainty():
    link = sl.load(use="loose")
    q = math.radians(15.0)
    left = link.branch(0, q)  # 6.3 deg on the up branch: the weaker side
    want = math.tan(left * 0.85 - math.radians(1.0)) / 0.66
    assert sl.reach_curvature(link, q, 0.66) == pytest.approx(want)
    assert sl.reach_curvature(link, math.radians(30.0), 0.66) > sl.reach_curvature(link, q, 0.66)


def test_inverse_gives_the_motor_angle_back_on_each_branch():
    link = sl.load(use="loose")
    for b, pts in ((0, link.up), (1, link.down)):
        for q in np.radians([-20.0, -9.0, 0.0, 9.0, 14.0, 25.0]):
            assert sl.inverse(pts, link.branch(b, q)) == pytest.approx(q, abs=1e-9)



def test_the_client_steer_holds_inside_the_band_and_takes_the_branch_it_turns_on():
    """Drive-to-spot D3: the client's own wheel estimate on the measured motor angle; a wanted curvature above it is
    reached on the up branch, below it on the down branch; one already held keeps the motor where it is."""
    link = sl.load(use="loose")
    c = sl.ClientSteer(link, wheelbase_m=0.66, q_max_rad=math.radians(30.0))
    c.observe(0.0)
    w0 = c.wheel
    assert w0 == pytest.approx(sl.middle(link, 0.0))  # unknown side at the start: the band's middle (Codex BC r1)
    k = math.tan(math.radians(5.0)) / 0.66
    q = c.motor_for(k)
    assert q == pytest.approx(sl.inverse(link.up, math.radians(5.0)))
    c.observe(q)
    assert c.curvature() == pytest.approx(k, rel=1e-6)
    assert c.motor_for(k) == q  # held
    q2 = c.motor_for(0.0)
    assert q2 == pytest.approx(sl.inverse(link.down, 0.0))
    assert c.motor_for(10.0) == pytest.approx(math.radians(30.0))  # clipped to the command limit
    assert not c.estimate_only(math.radians(10.0)) and c.estimate_only(math.radians(20.0))


def test_the_wheel_band_covers_both_branches_and_the_uncertainty():
    """Codex BC r1 P1-4: the strict permit's arcs cover the wheels both branches allow at q, widened by the table's
    uncertainty -- at 15.29 deg the band holds 0.172-0.191 1/m (both branches) and more, well under the motor's."""
    link = sl.load(use="loose")
    q = math.radians(15.29)
    lo, hi = sl.wheel_curvature_band(link, q, 0.66)
    for b in (0, 1):
        k = math.tan(link.branch(b, q)) / 0.66
        assert lo < k < hi
    assert hi < 0.3


def test_one_line_turns_the_table_to_a_rigid_link(tmp_path):
    """After the repair ``use: rigid``: straight on is motor 0 from either side and the wheel is the motor's angle."""
    text = sl.DEFAULT_PATH.read_text()
    line = next(ln for ln in text.splitlines() if ln.startswith("use:"))  # whichever is in use now
    assert sl.load(use="loose").label == "12-21·12-22 측정"
    p = tmp_path / "steer_link.yaml"
    p.write_text(text.replace(line, "use: rigid"))
    link = sl.load(p)
    assert link.label == "유격 없음" and sl.load(p, use="loose").label == "12-21·12-22 측정"
    for start in (-5.3, 0.0, 8.0):
        c = sl.ClientSteer(link, wheelbase_m=0.66, q_max_rad=math.radians(30.0))
        c.observe(math.radians(start))
        assert c.motor_for(0.0) == pytest.approx(0.0, abs=1e-9)
        assert c.motor_for(0.3) == pytest.approx(math.atan(0.3 * 0.66))
        assert not c.estimate_only(math.radians(20.0))
    p.write_text(text.replace(line, "use: fixed"))
    with pytest.raises(ValueError):
        sl.load(p)


@pytest.mark.parametrize("bad", (math.inf, math.nan))
def test_a_table_with_a_point_that_is_no_number_is_refused(bad):
    """Codex 2a r1 P2: an infinite last wheel angle is "increasing", and only shows at the first reading near it."""
    for branch in ("up", "down"):
        for col in (0, 1):
            pts = {"up": sl.load(use="loose").up.copy(), "down": sl.load(use="loose").down.copy()}
            pts[branch][-1, col] = bad
            with pytest.raises(ValueError):
                sl.SteerLink(pts["up"], pts["down"], {"up": (-0.1, 0.1), "down": (-0.1, 0.1)})


# (motor deg, curvature by the wheel counts of the open-loop drives of 2026-12-22, 1/m; medians of 0.6 s windows)
COUNTED = [(-36, -0.51), (-36, -0.62), (-15, -0.28), (-9, -0.20), (-9, -0.18), (0, -0.05), (0, -0.01), (9, 0.10), (9, 0.12),
           (36, 0.53)]


@pytest.mark.parametrize("q,k", COUNTED)
def test_the_wheel_split_is_near_what_the_wheels_rolled(q, k):
    """Within 0.08 1/m everywhere; the motor angle's own curvature is 0.12-0.57 off from 9 deg left and 15 right on
    (at 9 deg right both are within 0.06)."""
    split = sl.WheelSplit(sl.load(use="loose"), 0.66).curvature(math.radians(q))
    assert abs(split - k) < 0.08
    if q > 0 or q <= -15:
        assert abs(math.tan(math.radians(q)) / 0.66 - k) > 0.11
