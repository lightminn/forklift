"""A goto's start from a stand with something in the way on the other side (HIL 2026-12-22: a corner 0.33-0.39 m
beyond the nose let no reverse start). The permit's answers are that run's: back 0.051 m/s, ahead 0 or 0.019, the
speed reading's width 0.017 or 0.044 m/s."""

import math
from types import SimpleNamespace

import pytest
from test_teleop_bridge_cycle import PARAMS, VEH, Rig
from test_teleop_bridge_degrade import DegradeMcu, armed, drig

from forklift_core.live import real_teleop as rt
from forklift_core.mcu_link.messages import FaultFlag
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
class Wheels:
    """``FromStand`` fed STATEs 10 ms apart, the wheels at given places (m)."""

    def __init__(self):
        self.f, self.t_us, self.st = rt.FromStand(PARAMS), 0, None
        self.to(0.0)

    def to(self, *moves, boot=7, step_us=10_000, faults=0):
        for m in moves:
            left, right = m if isinstance(m, tuple) else (m, m)
            self.t_us += step_us
            self.st = SimpleNamespace(boot_id=boot, mcu_time_us=self.t_us, fault_flags=FaultFlag(faults),
                                      wheel_count_left=int(left * COUNTS_PER_M), wheel_count_right=int(right * COUNTS_PER_M))
            self.f.observe(self.st)
        return self

    def ok(self, d=-1, standing=False, gen=1, commanded=0.0):
        return self.f.ok(d, newest=self.st, standing=standing, arm_gen=gen, commanded_mps=commanded)


def test_it_begins_only_at_a_stand_and_follows_the_wheels_the_asked_way():
    w = Wheels()
    assert not w.ok()
    assert w.ok(standing=True)
    assert w.to(-0.002, -0.01, -0.0095, -0.2).ok(commanded=-0.05)


@pytest.mark.parametrize("move", [0.0015, (0.0015, -0.02), (-0.02, 0.0015)])
def test_a_wheel_turning_back_ends_it_until_the_next_stand(move):
    w = Wheels()
    w.ok(standing=True)
    assert not w.to(move).ok(commanded=-0.05)
    assert not w.to(-0.03).ok()  # back the asked way: still not known to have stood
    assert w.ok(standing=True)


def test_a_back_between_two_cycles_that_do_not_drive_is_seen():
    """Codex: with the output 0 (the steering settles) for over 64 STATEs, a best place gone from the kept ones."""
    w = Wheels()
    w.ok(standing=True)
    w.to(*[-0.0001 * i for i in range(40)], *[-0.004 + 0.0001 * i for i in range(24)], *[-0.0016 + 1e-5 * i for i in range(70)])
    assert not w.ok()


@pytest.mark.parametrize("kw", [{"step_us": int(PARAMS.dt_max_s * 1e6) + 1000}, {"faults": FaultFlag.ENCODER_JUMP_L}])
def test_a_gap_or_an_encoder_fault_ends_it_until_the_next_stand(kw):
    w = Wheels()
    w.ok(standing=True)
    assert not w.to(-0.001, **kw).ok()
    assert w.ok(standing=True)


@pytest.mark.parametrize("between", ["stays", "returns", "forward_asked", "by_hand"])
def test_the_backs_add_up_to_the_total_over_one_arming(between):
    w, x, starts = Wheels(), 0.0, 0
    while w.ok(standing=True):
        starts += 1
        assert starts < 20
        assert not w.to(x + 0.002).ok()
        if between == "returns":
            w.to(x)
        else:
            x += 0.002
        if between == "forward_asked":
            w.ok(1, standing=True)
        if between == "by_hand":
            w.f.end()
    assert starts == 5 or starts == 6, starts
    assert w.ok(standing=True, gen=2)  # the next arming starts over


@pytest.mark.parametrize("settles", [0.0026, 0.0056])
@pytest.mark.parametrize("leg", [0.02, 0.5])
def test_a_long_drive_on_one_arming_starts_every_time(settles, leg):
    """The survey of 2026-12-25: each stop gave 2.6 mm back in reverse and 5.5 mm ahead, summed from the arming on, and
    the fifth start back was held for good. The way made pays it back."""
    w, x = Wheels(), 0.0
    for k in range(40):
        d = 1 if k % 4 < 2 else -1
        assert w.ok(d, standing=True), (k, w.f.used)
        w.to(x, *[x + d * leg * i / 20 for i in range(21)])
        assert w.ok(d, commanded=0.1 * d)
        x += d * (leg - settles)
        w.to(x)
    assert max(map(max, w.f.used.values())) < 0.001


def test_a_turn_on_one_wheel_pays_each_wheels_own_back():
    """Codex: 1 mm on one wheel, 20 on the other, which gives 5 back: both got on, and three of them ended it."""
    w, left, right = Wheels(), 0.0, 0.0
    for k in range(12):
        assert w.ok(standing=True), (k, w.f.used)
        w.to((left - 0.001, right - 0.020), (left - 0.001, right - 0.015))
        left, right = left - 0.001, right - 0.015


def test_little_ways_that_end_farther_back_than_they_got_on_still_add_up():
    w, x, starts = Wheels(), 0.0, 0
    while w.ok(standing=True):
        starts += 1
        assert starts < 20
        w.to(x - 0.001, x + 0.002)  # 1 mm on, then 3 mm back
        x += 0.002
    assert starts in (5, 6), starts


def test_another_direction_boot_arming_or_command_starts_over():
    for change in ("direction", "boot", "arming", "command"):
        w = Wheels()
        w.ok(standing=True)
        if change == "boot":
            w.to(0.0, boot=8)
        assert not w.ok(d=1 if change == "direction" else -1, gen=2 if change == "arming" else 1,
                        commanded=0.05 if change == "command" else 0.0), change


# --- the bridge's cycle ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("ahead", [0.0, 0.019])
def test_a_goto_backs_off_the_corner_and_keeps_going(ahead):
    r = goto_rig(allows=ahead)
    drive(r, 40, BACK)
    n = len(r.recs)
    drive(r, 100, BACK)
    assert not [x for x in r.recs[n:] if x.get("direction_cut")], r.recs[-1]
    assert max(c - z for c, z in zip(r.mcu.counts, r.zero, strict=True)) < -0.02 * COUNTS_PER_M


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


@pytest.mark.parametrize("ahead", [0.0, 0.019])
@pytest.mark.parametrize("unattended", [True, False])
def test_the_explorer_backs_away_from_a_wall_ahead(ahead, unattended):
    """The survey of 2026-12-25's repeats: full reverse asked, its permit at 0.23 m/s, the output 0 for as long as the
    truck stood before the wall -- three ways home given up. By hand (not ``unattended``) it stays the escape's."""
    way = [False]
    r = armed(Rig(floor=lambda c, d, v: (ahead, "occupied") if way[0] and d > 0 else (0.23, "ok")))  # a survey's session
    was = list(r.mcu.counts)
    r.run(40, teleop=FWD)
    r.run(40, teleop=STAND)
    way[0], zero, n = True, list(r.mcu.counts), len(r.recs)
    ahead_ = [math.copysign(1.0, z - w) for z, w in zip(zero, was, strict=True)]  # each wheel's counts going forward
    r.bridge.unattended = unattended
    r.run(140, teleop=BACK)
    back = [(z - c) * s for c, z, s in zip(r.mcu.counts, zero, ahead_, strict=True)]
    assert (min(back) > 0.02 * COUNTS_PER_M) if unattended else (max(map(abs, back)) < 0.001 * COUNTS_PER_M), r.recs[-1]
    assert any(x.get("direction_cut") for x in r.recs[n:]) is not unattended


def test_by_hand_where_an_obstacle_holds_and_no_escape_is_offered():
    """A DEGRADE session with --obstacle-stop: it stood before a wall for good, whatever was asked."""
    r = goto_rig()
    for _ in range(140):
        r.cycle(teleop=BACK)
    assert not any(x.get("escape_offer") for x in r.recs)
    assert max(c - z for c, z in zip(r.mcu.counts, r.zero, strict=True)) < -0.02 * COUNTS_PER_M


class Settles(DegradeMcu):
    """The gears let go as it stops: the motor's counts turn back by ``MM`` within 0.1 s, the truck does not."""

    MM = 5.0
    way, left = 0, 0.0

    def advance(self, dt_us):
        was = list(self.counts)
        super().advance(dt_us)
        went = sum(self.counts) - sum(was)
        if went:
            self.way, self.left = (1 if went > 0 else -1), self.MM / 1e3 * COUNTS_PER_M
        elif self.left > 0.0:
            step = min(self.left, self.MM / 1e3 * COUNTS_PER_M * dt_us / 1e5)
            self.left -= step
            for w in (0, 1):
                self.counts[w] -= self.way * step


@pytest.mark.parametrize("who", ["goto", "explorer"])
def test_the_fortieth_start_of_one_arming_goes_as_the_first(who):
    """A corner ahead all the while: a survey, or a goto of many looks, starts over thirty times on one arming."""
    r = goto_rig(mcu=Settles())
    gen, went = r.arbiter.arm_gen, []
    for _ in range(40):
        zero = list(r.mcu.counts)
        for n, teleop in ((60, BACK), (40, STAND)):
            for _ in range(n):
                r.bridge.strict, r.bridge.unattended = who == "goto", who == "explorer"
                r.cycle(teleop=teleop)
        went.append(max(c - z for c, z in zip(r.mcu.counts, zero, strict=True)) / COUNTS_PER_M)
    assert r.arbiter.arm_gen == gen and max(went) < -0.01, went


def test_forward_with_something_behind_starts_too():
    r = goto_rig(blocked=-1)
    drive(r, 120, FWD)
    assert min(c - z for c, z in zip(r.mcu.counts, r.zero, strict=True)) > 0.02 * COUNTS_PER_M


def test_a_reversal_asked_before_the_next_state_is_no_crash():
    """Codex: the total used up, the truck standing, the other way asked in a cycle no new STATE came in."""
    r = goto_rig()
    drive(r, 40, BACK)
    r.bridge.from_stand.used[-1] = [1.0, 0.0]
    drive(r, 40, STAND)
    r.bridge.strict = True
    st = r.bridge.samples[-1].state
    assert r.bridge.from_stand.ok(1, newest=st, standing=True, arm_gen=r.arbiter.arm_gen, commanded_mps=0.0)
    assert not r.bridge.from_stand.ok(-1, newest=st, standing=True, arm_gen=r.arbiter.arm_gen, commanded_mps=0.0)
