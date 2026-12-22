"""A goto's start from a stand with something in the way on the other side (HIL 2026-12-22: a corner 0.33-0.39 m
beyond the nose let no reverse start). The permit's answers are that run's: back 0.051 m/s, ahead 0 or 0.019, the
speed reading's width 0.017 or 0.044 m/s."""

import math
from types import SimpleNamespace

import pytest
from test_teleop_bridge_cycle import PARAMS, VEH
from test_teleop_bridge_degrade import DegradeMcu, armed, drig

from forklift_core.live import real_teleop as rt
from forklift_core.safety.truth_access import SafetySpeed

BACK = {"speed_ratio": -1.0, "curvature_ratio": 0.0}
FWD = {"speed_ratio": 1.0, "curvature_ratio": 0.0}
COUNTS_PER_M = VEH.counts_per_wheel_rev[0] / (2 * math.pi * VEH.wheel_radius_m[0])


STAND = {"speed_ratio": 0.0, "curvature_ratio": 0.0}


def goto_rig(blocked=1, allows=0.0, mcu=None):
    """A truck standing, its encoders seen turning (a goto drives on measured wheels alone), then something in the way
    on the ``blocked`` side."""
    way = [None]

    def floor(c, d, v):
        return (1.0, "ok") if way[0] is None else (allows, "occupied") if d == way[0] else (0.051, "ok")
    r = armed(drig(floor=floor, mcu=mcu))
    r.run(40, teleop=FWD)
    r.run(40, teleop=STAND)
    way[0] = blocked
    r.zero = list(r.mcu.counts)
    assert r.bridge.mt.measured(), r.recs[-1]
    return r


def drive(r, n, teleop):
    for _ in range(n):
        r.bridge.strict = True
        r.cycle(teleop=teleop)


# --- the rule ------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("bound", [0.017, 0.044])
@pytest.mark.parametrize("ahead", [0.0, 0.019])
def test_from_a_stand_only_the_asked_way_is_asked(bound, ahead):
    fn = lambda d, v: (ahead, "occupied") if d > 0 else (0.051, "ok")  # noqa: E731
    still = SafetySpeed(0.0, bound, (1, -1))
    cut = ahead < bound
    assert rt.output_direction_check(fn, still, -0.016, -0.016, 0.0) == ((0.0, "occupied") if cut else (-0.016, None))
    assert rt.output_direction_check(fn, still, -0.016, -0.016, 0.0, from_stand=True) == (-0.016, None)


def test_the_asked_ways_own_permit_still_cuts():
    fn = lambda d, v: (0.0, "occupied")  # noqa: E731
    assert rt.output_direction_check(fn, SafetySpeed(0.0, 0.017, (1, -1)), -0.016, -0.016, 0.0, from_stand=True)[0] == 0.0


def test_a_reading_or_a_command_the_other_way_is_asked_whatever_the_stand():
    fn = lambda d, v: (0.0, "occupied") if d > 0 else (0.051, "ok")  # noqa: E731
    for speed, commanded in ((SafetySpeed(0.05, 0.07, (1,)), 0.0), (SafetySpeed(0.0, 0.017, (1, -1)), 0.05)):
        assert rt.output_direction_check(fn, speed, -0.016, -0.016, commanded, from_stand=True) == (0.0, "occupied")


# --- the counts' track --------------------------------------------------------------------------------------------
def sample(left_m, right_m, boot=7):
    return SimpleNamespace(state=SimpleNamespace(boot_id=boot, wheel_count_left=int(left_m * COUNTS_PER_M),
                                                 wheel_count_right=int(right_m * COUNTS_PER_M)))


def feed(t, d, *moves, standing=False, gen=1, commanded=0.0, boot=7):
    out = None
    for m in moves:
        out = t.ok(d, new_samples=[sample(*(m if isinstance(m, tuple) else (m, m)), boot=boot)], rx=0,
                   standing=standing, arm_gen=gen, commanded_mps=commanded)
    return out


def test_it_begins_only_at_a_stand_and_follows_the_wheels_the_asked_way():
    t = rt.FromStand(PARAMS)
    assert not feed(t, -1, 0.0)
    assert feed(t, -1, 0.0, standing=True)
    assert feed(t, -1, -0.002, -0.01, -0.0095, -0.2, commanded=-0.05)


@pytest.mark.parametrize("move", [0.0015, (0.0015, -0.02), (-0.02, 0.0015)])
def test_a_wheel_turning_back_ends_it_until_the_next_stand(move):
    t = rt.FromStand(PARAMS)
    feed(t, -1, 0.0, standing=True)
    assert not feed(t, -1, move, commanded=-0.05)
    assert not feed(t, -1, -0.03)  # back the asked way: still not known to have stood
    assert feed(t, -1, -0.03, standing=True)


def test_repeated_backs_add_up_to_the_total():
    t = rt.FromStand(PARAMS)
    x, starts = 0.0, 0
    while feed(t, -1, x, standing=True):
        starts += 1
        x += 0.0015
        assert not feed(t, -1, x)
        assert starts < 20
    assert 6 <= starts <= 7 and x <= rt.START_BACK_TOTAL_M + 0.002
    assert feed(t, -1, x, standing=True, gen=2)  # a new arming starts over


def test_another_direction_boot_or_command_starts_over():
    for kw in ({"d": 1}, {"boot": 8}, {"gen": 2}, {"commanded": 0.05}):
        t = rt.FromStand(PARAMS)
        feed(t, -1, 0.0, standing=True)
        d = kw.pop("d", -1)
        assert not feed(t, d, 0.0, **kw), kw


# --- the bridge's cycle ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("ahead", [0.0, 0.019])
def test_a_goto_backs_off_the_corner_and_keeps_going(ahead):
    r = goto_rig(allows=ahead)
    drive(r, 40, BACK)
    n = len(r.recs)
    drive(r, 100, BACK)
    assert not [x for x in r.recs[n:] if x.get("direction_cut")], r.recs[-1]
    assert max(c - z for c, z in zip(r.mcu.counts, r.zero)) < -0.02 * COUNTS_PER_M


def test_rolling_forward_the_corner_ahead_still_holds_a_reverse():
    """The lead's condition: a truck not known to stand is asked both ways. Pushed forward at 0.01 m/s -- under the
    reading's width, so its direction is not known -- no reverse goes out."""

    class Pushed(DegradeMcu):
        push = 0.0

        def advance(self, dt_us):
            super().advance(dt_us)
            for w in (0, 1):
                self.counts[w] += self.push * dt_us / 1e6 * COUNTS_PER_M

    mcu = Pushed()
    r = goto_rig(mcu=mcu)
    drive(r, 40, STAND)
    mcu.push = 0.01
    drive(r, 15, STAND)
    n = len(r.sent)
    drive(r, 40, BACK)
    assert not r.nonzero_sent(n)
    assert r.recs[-1]["direction_cut"] == "occupied"


def test_by_hand_nothing_changes():
    r = goto_rig()
    for _ in range(40):
        r.cycle(teleop=BACK)
    assert not any(x.get("from_stand") for x in r.recs) and r.bridge.from_stand.track is None


def test_forward_with_something_behind_starts_too():
    r = goto_rig(blocked=-1)
    drive(r, 120, FWD)
    assert min(c - z for c, z in zip(r.mcu.counts, r.zero)) > 0.02 * COUNTS_PER_M
