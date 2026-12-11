"""The steering play inverse with the play learned from the measured turn (docs/plans/2026-12-10-sim-real-defects.md
3.1): the motor target is the steering target plus the learned half-play on the side the motor pushes from."""
import math

import numpy as np
import pytest

from forklift_core.control.steering_play import SteeringPlayLearner

L = 0.66
CAP = 0.0585  # the provisional half-play (real_vehicle.STEERING_BACKLASH_RAD / 2), a bound only


class Truck:
    """A rear-axle bicycle whose wheel side lags the motor side by up to half the play; the motor reaches its target."""

    def __init__(self, play, zero=0.0):
        self.play, self.zero, self.motor, self.mech = play, zero, 0.0, 0.0

    def command(self, motor):
        self.motor = float(np.mean(motor))
        self.mech = min(max(self.mech, self.motor - self.play / 2), self.motor + self.play / 2)

    @property
    def wheel(self):
        return self.mech + self.zero  # a zero offset between the steering table and the wheels

    def curvature(self):
        return math.tan(self.wheel) / L


def run(learner, truck, targets, *, step=0.005, direction=1.0, limit=None, scale=1.0, follow_first=False):
    """Each target (a steering angle, both joints alike) for one ``step`` of travel; returns the wheel errors."""
    errors = []
    for d in targets:
        if follow_first:
            learner.follow([truck.motor, truck.motor])  # the assembly's tick, then the TELEOP target below
        motor = learner.target(np.array([d, d]), np.array([truck.motor, truck.motor]), limit_rad=limit)
        truck.command(motor)
        ds = direction * step
        learner.observe(ds * scale, ds * truck.curvature())  # scale: the encoders' distance error
        errors.append(truck.wheel - d)
    return np.asarray(errors)


def weave(n_legs, metres=2.0, amp=0.04, step=0.005):
    per = int(metres / step)
    return [amp if (i // per) % 2 == 0 else -amp for i in range(n_legs * per)]


def test_it_starts_at_zero_or_at_a_verified_value():
    p = SteeringPlayLearner(L, CAP)
    assert p.half_up == p.half_down == 0.0 and p.record()["start_half_rad"] == 0.0
    q = SteeringPlayLearner(L, CAP, start_half_rad=0.04)  # learned on an earlier run
    assert q.half_up == q.half_down == 0.04


def test_no_play_learns_none_and_steers_as_asked():
    """The learning law from 0 (open loop: from the provisional start the overdriven wheel sits past the near-straight
    gate until a path follower steers it back -- the CPU tour's closed loop, plan 3.1)."""
    p, t = SteeringPlayLearner(L, CAP, start_half_rad=0.0), Truck(0.0)
    err = run(p, t, weave(8))
    assert max(p.half_up, p.half_down) < 0.005 and np.max(np.abs(err[-100:])) < 0.006


@pytest.mark.parametrize("play", [0.08, 0.117])
def test_a_play_is_learned_under_its_true_half_and_the_wheel_error_shrinks(play):
    p, t = SteeringPlayLearner(L, CAP, start_half_rad=0.0), Truck(play)
    err = run(p, t, weave(16))
    h = min(play / 2, CAP)
    assert p.half_up == pytest.approx(h, abs=0.006) and p.half_down == pytest.approx(h, abs=0.006)
    late = err[-400:]  # the last two legs
    assert np.max(np.abs(late[50:])) < 0.012 < play / 2


def test_the_offset_follows_the_side_the_motor_pushes_from():
    p = SteeringPlayLearner(L, CAP)
    p.half_up = p.half_down = 0.05
    up = p.target(np.array([0.1, 0.1]), np.array([0.0, 0.0]))
    assert np.allclose(up, 0.15)  # target above the modelled wheel: pushed from below
    down = p.target(np.array([-0.1, -0.1]), np.array([0.15, 0.15]))
    assert np.allclose(down, -0.15)
    p2 = SteeringPlayLearner(L, CAP, start_half_rad=0.0)
    assert np.allclose(p2.target(np.array([0.1, 0.12]), np.array([0.0, 0.0])), [0.1, 0.12])  # no play: as asked
    p3 = SteeringPlayLearner(L, CAP, start_half_rad=CAP)
    assert np.allclose(p3.preview(np.array([0.1, 0.12]), np.array([0.0, 0.0])), [0.1 + CAP, 0.12 + CAP])
    assert p3.side == 0  # a preview changes nothing


def test_nothing_is_learned_while_settling_standing_or_at_the_steering_limit():
    p, t = SteeringPlayLearner(L, CAP, settle_m=0.2, window_m=0.1), Truck(0.117)
    run(p, t, [0.04] * 55)  # 0.275 m: the settle (0.2) and a fresh window (0.1) not yet both behind
    assert p.half_up == p.half_down == 0.0
    p, t = SteeringPlayLearner(L, CAP), Truck(0.117)
    run(p, t, weave(8), limit=0.01)  # every target cut at the limit
    assert p.half_up == p.half_down == 0.0
    p, t = SteeringPlayLearner(L, CAP), Truck(0.117)
    run(p, t, weave(8))
    kept = (p.half_up, p.half_down)
    for _ in range(50):
        p.target(np.array([0.1, 0.1]), np.array([t.motor, t.motor]))
        p.observe(0.0, 0.0)  # standing
    assert (p.half_up, p.half_down) == kept


def test_a_direction_change_restarts_the_reading():
    p, t = SteeringPlayLearner(L, CAP), Truck(0.117)
    run(p, t, weave(8))
    kept = (p.half_up, p.half_down)
    run(p, t, [-0.04] * 55, direction=-1.0)  # under settle + window after the cusp
    assert (p.half_up, p.half_down) == kept


def test_reset_returns_to_the_start():
    p, t = SteeringPlayLearner(L, CAP, start_half_rad=0.0), Truck(0.117)
    run(p, t, weave(8))
    assert p.half_up > 0.0
    p.reset()
    assert p.half_up == p.half_down == 0.0 and p.record()["half_up_rad"] == 0.0
    assert SteeringPlayLearner(L, CAP).record()["half_up_rad"] == 0.0


def test_a_zero_offset_is_learned_as_unequal_sides():
    p, t = SteeringPlayLearner(L, CAP, start_half_rad=0.0), Truck(0.06, zero=0.01)
    err = run(p, t, weave(16))
    assert p.half_up == pytest.approx(0.02, abs=0.006) and p.half_down == pytest.approx(0.04, abs=0.006)
    assert np.max(np.abs(err[-350:])) < 0.012


def test_a_slip_off_straight_teaches_nothing_and_near_straight_little():
    """Codex fix round 3 P1: no play, the encoders reading 1.3 x the travel on a 0.28 1/m curve."""
    p, t = SteeringPlayLearner(L, CAP, start_half_rad=0.0), Truck(0.0)
    run(p, t, [math.atan(L * 0.28)] * 2000, scale=1.3)
    assert p.half_up == p.half_down == 0.0  # off straight: never raised
    p, t = SteeringPlayLearner(L, CAP, start_half_rad=0.0), Truck(0.0)
    run(p, t, weave(16, amp=0.045), scale=1.3)
    assert max(p.half_up, p.half_down) <= 0.015  # about 0.3 x the near-straight bound


@pytest.mark.parametrize("kw", [{"wheelbase_m": 0.0}, {"gain_per_m": -1.0}, {"start_half_rad": 0.1}, {"max_half_rad": float("nan")},
                                {"window_m": 0.0}, {"settle_m": -0.1}])
def test_bad_settings_are_refused(kw):
    args = {"wheelbase_m": L, "max_half_rad": CAP, **kw}
    with pytest.raises(ValueError):
        SteeringPlayLearner(**args)


def test_following_without_commanding_keeps_the_wheel_model_and_breaks_the_reading():
    """Ticks the inverse does not command (an insert, a hold): the wheel model still follows the motor, and no reading
    spans a step that ended on one; a tick that follows and then commands (the assembly, then a TELEOP target) counts
    as commanded."""
    p = SteeringPlayLearner(L, CAP)
    p.half_up = p.half_down = 0.05
    p.target([0.1, 0.1], [0.0, 0.0])
    p.follow([0.2, 0.2])
    p.follow([0.0, 0.0])  # the wheel left at 0.05: pulled down by the motor's return
    assert np.allclose(p.target([0.03, 0.03], [0.0, 0.0]), -0.02)  # below the wheel: pushed from the down side
    q, t = SteeringPlayLearner(L, CAP), Truck(0.117)
    run(q, t, weave(8))
    kept = (q.half_up, q.half_down)
    q.follow([t.motor, t.motor])
    q.observe(0.005, 0.005 * t.curvature())  # a step that ended uncommanded
    run(q, t, [0.04] * 15)  # 0.075 m: under one window after the break
    assert (q.half_up, q.half_down) == kept
    a, ta = SteeringPlayLearner(L, CAP), Truck(0.117)
    b, tb = SteeringPlayLearner(L, CAP), Truck(0.117)
    run(a, ta, weave(8))
    run(b, tb, weave(8), follow_first=True)
    assert (b.half_up, b.half_down) == (a.half_up, a.half_down)


def _spin_run(spin_after_m, spin):
    """No play, 0.03 1/m; for 1.5 s at 0.5 m/s the encoders count with the truck standing (no turn) when ``spin``."""
    p, t = SteeringPlayLearner(L, CAP, start_half_rad=0.0), Truck(0.0)  # from 0: the side a spin can push up
    d = math.atan(L * 0.03)
    run(p, t, [d] * int(spin_after_m / 0.005))
    for _ in range(int(1.5 * 120)):
        t.command(p.target([d, d], [t.motor, t.motor]))
        if spin:
            p.observe(0.5 / 120, 0.0)
        else:
            p.observe(0.5 / 120, 0.5 / 120 * t.curvature())
    run(p, t, [d] * 200)
    return max(p.half_up, p.half_down)


@pytest.mark.parametrize("after_m", [0.4, 3.0])
def test_a_wheel_spin_on_a_slight_curve_moves_the_play_little_wherever_it_falls(after_m):
    """Codex fix rounds 4-5 P1: the wheel reads 0 and the motor's whole lead reads as play, through the lead's
    feedback; in the first metre (round 5) as later -- at most 0.01 rad more than the same drive without it."""
    assert _spin_run(after_m, True) - _spin_run(after_m, False) <= 0.01


def test_a_reversal_inside_the_settle_restarts_it():
    """Codex fix round 4 P2: 0.19 m forward, then back -- the settle starts again at the reversal."""
    p, t = SteeringPlayLearner(L, CAP), Truck(0.117)
    run(p, t, [0.04] * 38)  # 0.19 m, inside the settle: nothing in the window
    run(p, t, [-0.04] * 55, direction=-1.0)  # 0.275 m back: under settle + window
    assert p.half_up == p.half_down == 0.0


def test_from_the_provisional_start_a_play_free_truck_comes_down_under_a_constant_request():
    """Codex fix round 6 P1: no play, a constant 0.03 1/m (TELEOP, no follower to steer the wheel back) -- the
    start's overdrive must not keep it out of learning."""
    p, t = SteeringPlayLearner(L, CAP), Truck(0.0)
    d = math.atan(L * 0.03)
    run(p, t, [d] * 1000)  # 5 m
    assert p.record()["learned_m_up"] > 4.0
    assert p.half_up < 0.01 and abs(t.curvature() - 0.03) < 0.01


def test_a_spin_off_straight_never_raises_the_value():
    """Codex fix rounds 3-8: off straight nothing is read (a slip or a spin reads the gap long)."""
    q, tq = SteeringPlayLearner(L, CAP, start_half_rad=0.02), Truck(0.04)
    d = math.atan(L * 0.08)
    for _ in range(int(1.5 * 120) * 4):
        tq.command(q.target([d, d], [tq.motor, tq.motor]))
        q.observe(0.5 / 120, 0.0)  # a spin: the encoders count, no turn
    assert q.half_up == q.half_down == 0.02


def test_a_noisy_reading_never_reverses_the_motor_while_the_target_holds():
    """Isaac learner run b117all (2026-12-10): the measured motor side moved by the steering joint's error under load
    (the real KTH: 0.117 rad / 76 counts, 1.5 mrad a count) more than the 1e-4 side band, the wheel model clamped to it
    went past an unchanged target and the motor swung across the whole play mid-leg (cmd -0.056 -> -0.023 at a held
    target -0.040). A target that holds keeps its side through a reading's noise and its count."""
    rng = np.random.default_rng(3)
    COUNT = 0.117 / 76
    p, truck = SteeringPlayLearner(L, CAP), Truck(play=0.117)
    step, per = 0.005, 100  # 0.5 m legs, as the warm-up's flips
    sigma = 0.003 * 0.1 / L / math.sqrt(0.1 / step)  # a wheel reading of +-0.003 rad over the 0.1 m window
    reversals = 0
    for leg in range(40):
        d = 0.045 if leg % 2 == 0 else -0.045
        start = None
        for i in range(per):
            read = round((truck.motor + rng.normal(0.0, 0.0005)) / COUNT) * COUNT  # the KTH's count
            motor = float(np.mean(p.target(np.array([d, d]), np.array([read, read]))))
            if i >= 5:  # past the leg's own reversal
                start = motor if start is None else start
                if (motor - start) * np.sign(d) < -0.01:
                    reversals += 1
                    start = motor
            truck.command([motor, motor])
            p.observe(step, step * truck.curvature() + rng.normal(0.0, sigma))
    assert reversals == 0
    assert p.half_up == pytest.approx(0.0585, abs=0.006) and p.half_down == pytest.approx(0.0585, abs=0.006)


def test_a_side_learned_for_its_metres_holds_through_a_spin():
    """Codex round 10 P1: a spin counts distance the heading does not turn, so its window reads the wheel straight and
    the gap as the whole motor angle; mid-tour that drove a play-free truck's value to 28.7 mrad. A side stops learning
    once it has its metres (the warm-up's), so a later spin moves nothing."""
    p, truck = SteeringPlayLearner(L, CAP), Truck(play=0.0)
    run(p, truck, weave(12, metres=1.0, amp=0.045))  # 12 m of weave, as the warm-up: each side past its metres
    before = (p.half_up, p.half_down)
    assert p.record()["learned_m_up"] >= p.learn_m and p.record()["learned_m_down"] >= p.learn_m
    for _ in range(300):  # a 1.5 m spin at a held 0.045: encoders count, the heading does not turn
        motor = p.target(np.array([0.045, 0.045]), np.array([truck.motor, truck.motor]))
        truck.command(motor)
        p.observe(0.005, 0.0)
    assert (p.half_up, p.half_down) == before


def test_the_first_side_is_taken_from_a_slow_ramp():
    """Codex round 10 P2: from 0 the wheel model follows the motor, and a TELEOP ramp (2.75 mrad a tick) never passed
    it by the 5 mrad band, so no side was taken and nothing was learned. The band only guards a reversal."""
    p, truck = SteeringPlayLearner(L, CAP), Truck(play=0.117)
    targets = []
    for leg in range(12):
        goal = 0.045 if leg % 2 == 0 else -0.045
        d = targets[-1] if targets else 0.0
        for _ in range(200):  # 1 m legs
            d = d + max(-0.00275, min(0.00275, goal - d))
            targets.append(d)
    run(p, truck, targets)
    assert p.record()["learned_m_up"] > 1.0 and p.record()["learned_m_down"] > 1.0


def test_nothing_is_learned_past_the_warm_up_travel():
    """Codex round 11 P1: a side short of its metres after the warm-up (a play-free truck's down side, 3.56 m) learned
    on in the tour, a 1.5 s spin filled its remaining metres and held 18.3 mrad (0.376 1/m for 0.35 asked). Learning
    ends with the warm-up's travel; the tour uses what it learned."""
    p, truck = SteeringPlayLearner(L, CAP, learn_travel_m=6.0), Truck(play=0.0)
    run(p, truck, weave(6, metres=1.0, amp=0.045))  # 6 m: the travel is used up, a side may be short of its metres
    before = (p.half_up, p.half_down)
    for d in (0.045, -0.045):
        for _ in range(300):  # a 1.5 m spin each way at a held target
            motor = p.target(np.array([d, d]), np.array([truck.motor, truck.motor]))
            truck.command(motor)
            p.observe(0.005, 0.0)
    assert (p.half_up, p.half_down) == before and p.record()["learn_travel_m"] == 6.0


def test_the_curvature_scale_is_what_the_wheels_reach_short_of_the_half_play():
    """Plan 3.4: kappa(d) = tan d / (L + tan d * T / 2); the scale kappa(limit - h) / kappa(limit), exactly 1 at h 0."""
    from forklift_core.control.steering_play import play_curvature_scale

    assert play_curvature_scale(0.66, 0.53, 0.2617993878, 0.0) == 1.0
    k = lambda d: math.tan(d) / (0.66 + math.tan(d) * 0.53 / 2)  # noqa: E731
    assert play_curvature_scale(0.66, 0.53, 0.2617993878, 0.0585) == pytest.approx(k(0.2617993878 - 0.0585) / k(0.2617993878))
    assert play_curvature_scale(0.66, 0.53, 0.2617993878, 0.0585) == pytest.approx(0.7872, abs=5e-4)
    for bad in (-0.01, 0.2617993878, 0.3, float("nan")):
        with pytest.raises(ValueError):
            play_curvature_scale(0.66, 0.53, 0.2617993878, bad)


def test_last_reading_keeps_the_gap_before_the_cap_and_changes_nothing():
    # record-only (docs/plans/2026-12-11-play-learner-record-only.md 2): a play past the cap is read at its own size
    # in ``last_reading`` while the learned value stays under the cap, exactly as without the attribute
    a, b = SteeringPlayLearner(L, CAP), SteeringPlayLearner(L, CAP)
    gaps = []
    t1, t2 = Truck(0.2), Truck(0.2)
    legs = ([-0.15] * 100 + [0.0] * 300 + [0.15] * 100 + [0.0] * 300) * 3  # each leg from past the play
    for d in legs:
        m1 = a.target(np.array([d, d]), np.array([t1.motor, t1.motor]))
        t1.command(m1)
        a.observe(0.005, 0.005 * t1.curvature())
        if a.last_reading is not None:
            gaps.append(a.last_reading)
        m2 = b.target(np.array([d, d]), np.array([t2.motor, t2.motor]))
        t2.command(m2)
        b.observe(0.005, 0.005 * t2.curvature())
    assert a.record() == b.record()
    assert max(g for _s, g in gaps) > CAP and {s for s, _g in gaps} == {1, -1}
    a.observe(0.0, 0.0)
    assert a.last_reading is None  # standing: no reading this step


def test_the_measured_reach_ratio_is_the_survey_tours_and_the_runner_keeps_the_plain_scale():
    """2026-12-11 (lead, pre-registered seed pairs 98 and 20): at full command the truck realized 0.84 of the play
    rule's curvature; a played survey tour plans at that share. The runner's mission planner does not scale its limit
    by it (the A-D cases C, D and B0 lost their paths at it) -- its half-play branch uses the plain scale; the share is
    only the mission ladder's first attempt (docs/plans/2026-12-11-mission-curvature-ladder.md), the full limit after."""
    from pathlib import Path

    from forklift_core.control.steering_play import PLAY_REACH_RATIO

    assert PLAY_REACH_RATIO == 0.84
    runner = (Path(__file__).resolve().parents[3] / "sim/isaac/run_transport.py").read_text()
    assert runner.count("PLAY_REACH_RATIO") == 2  # its import and the ladder's margin, nothing else
    assert '**({"margin_ratio": PLAY_REACH_RATIO} if getattr(args, "curvature_play", None) else {}),' in runner
    assert 'settings = {**settings, "planner_curvature_inv_m": settings["planner_curvature_inv_m"] * scale_,' in runner
