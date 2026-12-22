"""The truck's place corrected while it drives (plan 2026-12-22-goto-live-fix.md)."""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))

from room_sim import FOOTPRINT, MOUNT, Room  # noqa: E402

from forklift_core.survey import live_fix as lf  # noqa: E402
from forklift_core.survey.standing_match import StandingMatchConfig, compose  # noqa: E402

ROOM = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.4, 1.5, 2.5), (1.5, 2.5, -2.5, -1.7)])
ZERO = (0.0, 0.0, 0.0)


def test_the_encoders_are_read_at_the_scans_time_and_not_across_a_gap_or_a_restart():
    t = lf.WheelTrail()
    t.add(1.0, (0.0, 0.0, 3.1, 0, 0.0))
    t.add(1.1, (0.02, 0.0, -3.1, 0, 0.02))
    x, _y, yaw, rs, driven = t.at(1.05)
    assert (x, rs, driven) == (pytest.approx(0.01), 0, pytest.approx(0.01))
    assert abs(math.remainder(yaw - math.pi, 2 * math.pi)) < 1e-9
    assert t.at(1.2) is None and t.at(0.9) is None
    t.add(1.6, (0.1, 0.0, 3.1, 0, 0.1))
    t.add(1.7, (0.0, 0.0, 0.0, 1, 0.0))
    assert t.at(1.3) is None and t.at(1.65) is None


class Says:
    """A matcher that answers what it is told to, ``late`` s after."""

    def __init__(self):
        self.ready, self.asked, self.out, self.closed, self.say = True, [], None, False, None

    def ask(self, tag, believed, scan, since):
        self.asked.append((believed, since))
        self.out = (tag, believed)

    def poll(self):
        if self.out is None or self.say is None:
            return None
        (tag, believed), say = self.out, self.say
        self.out = None
        if say == "refused":
            return tag, False, "bound", believed, {}, 1.0
        return tag, True, "ok", say(believed), {}, 1.0

    def close(self):
        self.closed = True


class Drive:
    """0.2 m/s along x, a state every 50 ms, ``off`` added to what the encoders say is the truth."""

    def __init__(self, off=(0.0, 0.0, 0.0)):
        self.m = Says()
        self.fix, self.t, self.corr, self.off = lf.LiveFix(self.m), 100.0, ZERO, off
        self.m.say = lambda b: compose(b, self.off)
        self.said = []
        self.fix.stood(ZERO, 0, 0.0)
        self.fix.trail.add(self.t, self.wheel())

    def wheel(self, t=None):
        d = 0.2 * ((self.t if t is None else t) - 100.0)
        return (d, 0.0, 0.0, 0, d)

    def run(self, s):
        for _ in range(round(s / 0.05)):
            self.t += 0.05
            self.fix.trail.add(self.t, self.wheel())
            got = self.fix.step(self.t, self.corr, 0, [(self.t - 0.15, lambda: (np.full(100, 3.0), 0.0, 0.06))])
            if got is not None:
                self.said.append(got)
                self.corr = got.get("corr", self.corr)
        return self


def test_a_small_correction_is_taken_by_halves_once_a_second():
    d = Drive()
    d.m.say = lambda b: (b[0], 0.04, 0.0)  # the truth: 4 cm to the left of what the encoders say
    d.run(5.0)
    assert len(d.said) == 5
    ys = [g["corr"][1] for g in d.said]
    assert ys == pytest.approx([0.02, 0.03, 0.035, 0.0375, 0.03875])
    assert all(since <= 0.2 + 0.05 for _b, since in d.m.asked[1:])  # the matcher's bound starts again each time


def test_a_late_answer_corrects_the_same_as_one_at_once():
    def once(hold):
        d = Drive()
        say, d.m.say = (lambda b: (b[0] + 0.03, b[1] + 0.05, 0.02)), None
        d.run(hold)
        d.m.say = say
        d.run(0.1)
        return d.said[0]["corr"]

    assert once(2.5) == pytest.approx(once(0.1), abs=1e-9)


def test_an_answer_past_its_time_or_of_a_leg_that_is_over_changes_nothing():
    d = Drive()
    say, d.m.say = d.m.say, None
    d.run(3.2)
    d.m.say = say
    d.run(0.05)
    assert d.said == [] and d.fix.rows[-1]["taken"] == "late"
    d = Drive((0.0, 0.05, 0.0))
    d.m.say = None
    d.run(0.2)
    d.fix.drop()  # the leg ended: the truck stands and looks
    d.m.say = lambda b: compose(b, d.off)
    d.run(0.05)
    assert d.said == [] and d.fix.rows[-1]["taken"] == "leg_over"


@pytest.mark.parametrize(("off", "taken"), [(0.099, "yes"), (0.101, "waits")])
def test_a_large_correction_waits_for_the_next_match(off, taken):
    d = Drive()
    d.m.say = lambda b: (b[0], off, 0.0)
    d.run(0.2)
    assert d.fix.rows[0]["taken"] == taken and len(d.said) == (taken == "yes")


def test_a_large_correction_said_twice_while_driving_on_stands_the_truck():
    d = Drive()
    d.m.say = lambda b: (b[0], 0.12, 0.0)
    d.run(1.3)  # 0.2 m further on: the same correction, not the same place
    assert d.said == [{"look": "large_correction"}] and d.corr == ZERO


def test_a_large_correction_that_does_not_come_again_is_forgotten():
    d = Drive()
    says = iter([0.15, 0.0, 0.15, -0.15, 0.0])
    d.m.say = lambda b: (b[0], next(says), 0.0)
    d.run(4.6)
    assert [r["taken"] for r in d.fix.rows] == ["waits", "yes", "waits", "waits", "yes"]


@pytest.mark.parametrize("then", ["matches", "silent", "dead"])
def test_matches_that_pull_the_same_way_stand_the_truck_where_a_look_can_still_bring_it_back(then):
    """Codex r1-r3: 0.04 m to the same side a second was followed 0.58 m off in 6 m, and on without an end; with 0.4 deg
    too the place went on out by itself, 0.84 m by the next stand."""
    d = Drive((0.0, 0.02, math.radians(0.4)))
    while not (d.said and "look" in d.said[-1]):
        d.run(0.05)
        assert d.t < 300.0
        if any(r["taken"] == "far_from_look" for r in d.fix.rows):  # Codex r4, r5: 0.69 m by the 2.5 m stand
            if then == "silent":
                d.m.say = None
            elif then == "dead":
                d.m.poll = _gone
    assert d.said[-1] == {"look": "far_from_look"}
    b, w = StandingMatchConfig(), d.wheel()
    d_m, d_rad = lf.apart(compose(d.corr, w[:3]), w[:3])  # the encoders' place, the truth here
    assert d_m <= min(b.bound_max_m, b.bound_m + b.bound_per_m * w[4])
    assert d_rad <= min(b.bound_max_rad, b.bound_rad + b.bound_rad_per_m * w[4])


@pytest.mark.parametrize("pull", [0.04, 0.08])
def test_matches_that_pull_the_place_alone_the_same_way_are_not_followed_past_the_limit(pull):
    d = Drive((0.0, pull, 0.0)).run(120.0)
    assert 0.3 < d.corr[1] <= lf.FAR_M and not any("look" in g for g in d.said)


def _gone():
    raise EOFError


def test_a_refused_look_at_that_place_does_not_stand_the_truck_again_before_it_drove_on():
    """Codex r5 P2: the next leg ended where it began, and three such stands were lost."""
    d = Drive((0.0, 0.02, math.radians(0.4)))
    while not (d.said and "look" in d.said[-1]):
        d.run(0.05)
    at, d.m.say = d.wheel()[4], None
    d.fix.drop()  # refused: the leg over, no new look
    d.said.clear()
    d.run(0.5)
    assert d.said == []
    while not d.said:
        d.run(0.05)
    assert d.said == [{"look": "far_from_look"}] and d.wheel()[4] - at >= lf.FAR_AGAIN_M


def test_a_correction_the_truck_does_not_drive_by_is_not_recorded_as_taken():
    """Codex r5 P2: 0.47 m and 6 deg off, a match at 0.499 m answered 0.8 s late: over the limit by then."""
    d = Drive()
    d.t = 125.0
    d.corr = (0.0 + 5.0 - 5.0 * math.cos(math.radians(6.0)), 0.47 - 5.0 * math.sin(math.radians(6.0)), math.radians(6.0))
    d.fix.trail = lf.WheelTrail()
    d.fix._look = (ZERO, 0, 0.0)
    d.m.say, before = None, d.fix._since
    d.run(0.95)
    d.m.say = lambda b: (b[0], 0.499, math.radians(6.0))
    kept = d.corr
    d.run(0.05)
    assert [r["taken"] for r in d.fix.rows] == ["far_from_look"] and d.fix.rows[0]["late_s"] >= 0.7
    assert d.fix.rows[0]["from_look_m"] < lf.FAR_M  # the match itself was within it
    assert d.corr == kept and d.fix._since == before and not any("corr" in g for g in d.said)


def test_matches_far_from_the_look_do_not_stand_the_truck_by_themselves():
    d = Drive()
    says = iter([0.0, 0.3, 0.3, 0.3, 0.0])
    d.m.say = lambda b: (b[0], next(says), 0.0)
    d.run(4.6)
    assert [r["taken"] for r in d.fix.rows] == ["yes", "far_from_look", "far_from_look", "far_from_look", "yes"]
    assert not any("look" in g for g in d.said)


def test_a_scan_of_before_the_stand_is_not_asked_about_after_it():
    """Codex r2 P2-4: the client was corrected by it and the bridge, which drops an older one, was not."""
    d = Drive((0.0, 0.05, 0.0)).run(0.05)
    old, asked = d.t, len(d.m.asked)
    d.fix.stood(ZERO, 0, d.wheel()[4])
    for _ in range(60):
        d.t += 0.05
        d.fix.trail.add(d.t, d.wheel())
        assert d.fix.step(d.t, ZERO, 0, [(old - 0.06, lambda: (np.full(100, 3.0), 0.0, 0.06))]) is None
    assert len(d.m.asked) == asked


def test_an_answer_too_late_between_two_large_ones_makes_them_no_two_in_a_row():
    d = Drive()
    d.m.say = lambda b: (b[0], 0.12, 0.0)
    d.run(0.2)
    say, d.m.say = d.m.say, None
    d.run(4.2)
    d.m.say = say
    d.run(0.15)
    assert [r["taken"] for r in d.fix.rows] == ["waits", "late", "waits"] and d.said == []


def test_a_process_that_is_never_ready_is_said_so():
    d = Drive()
    d.m.ready = False
    d.fix.idle(100.0)
    d.fix.idle(100.0 + lf.READY_S + 1.0)
    assert d.fix.off == "not_ready" and d.m.closed


def test_a_refused_match_leaves_the_place_and_the_path_since_grows():
    d = Drive()
    d.m.say = "refused"
    d.run(3.6)
    assert d.said == [] and [round(s, 1) for _b, s in d.m.asked] == [0.0, 0.2, 0.4, 0.6]


def test_no_answer_at_all_ends_the_matching_and_the_client_goes_on():
    d = Drive()
    d.m.say = None
    d.run(lf.DEAD_S + 1.0)
    assert d.fix.off == "no_answer" and d.m.closed and d.said == []


def turning_scan(room, rear, kappa, v, scan_s):
    """A scan whose beams are each cast from where the truck is by then."""
    n, out = None, None
    for k in range(20):
        t = (k + 0.5) / 20 * scan_s
        th = rear[2] + kappa * v * t
        at = (rear[0] + v * t * math.cos(rear[2]), rear[1] + v * t * math.sin(rear[2]), th)
        r, a0, da = room.scan(at)[1:4]
        if out is None:
            n, out = len(r), np.array(r, dtype=float)
        i0, i1 = k * n // 20, (k + 1) * n // 20
        out[i0:i1] = np.asarray(r)[i0:i1]
    return out, a0, da


def test_the_process_brings_a_turning_truck_back_to_where_it_is():
    """The tightest turn of a goto (0.45 1/m at 0.2 m/s): the scan is taken as if from its middle beam."""
    m = lf.MatchApart(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, agree_m=0.06, max_iterations=80),
                      wall_points(ROOM))
    fix = lf.LiveFix(m)
    try:
        kappa, v, drift = 0.45, 0.2, (0.05, -0.04, math.radians(1.0))
        true = lambda t: arc((1.0, -0.5, 0.0), kappa, v * t)  # noqa: E731
        wheel = lambda t: (*arc(ZERO, kappa, v * t), 0, v * t)  # noqa: E731
        corr = start = compose((1.0, -0.5, 0.0), drift)
        fix.stood(start, 0, 0.0)
        t, end = 0.0, time.monotonic() + 60.0
        while not m.ready and time.monotonic() < end:
            assert m.poll() is None
            time.sleep(0.05)
        while t < 6.0:
            t += 0.05
            fix.trail.add(t, wheel(t))
            first = t - 0.15
            got = fix.step(t, corr, 0, [(first, lambda: turning_scan(ROOM, true(first), kappa, v, 0.1))]
                           if first > 0 else [])
            if fix._out is not None:  # the answer is waited for: the truck's time is the test's
                while not m._conn.poll() and time.monotonic() < end:
                    time.sleep(0.002)
            corr = corr if got is None else got["corr"]
        off, turn = lf.apart(compose(corr, wheel(t)[:3]), true(t))
        assert [r["taken"] for r in fix.rows].count("yes") >= 5, fix.rows
        assert off < 0.02 and turn < math.radians(0.4), (off, math.degrees(turn))
        m.process.kill()
        m.process.join()
        for _ in range(40):
            t += 0.05
            fix.trail.add(t, wheel(t))
            fix.step(t, corr, 0, [(t - 0.15, lambda: turning_scan(ROOM, true(t), kappa, v, 0.1))])
        assert fix.off == "process_ended"
    finally:
        fix.close()


def arc(at, kappa, s):
    th = kappa * s
    return compose(at, (math.sin(th) / kappa, (1 - math.cos(th)) / kappa, th))


def wall_points(room):
    pts = []
    for rear in ((1.0, 0.0, 0.0), (4.0, 0.0, 1.0), (2.0, 1.0, 3.0), (4.5, -1.5, 2.0), (0.0, 1.0, 0.0), (6.0, -1.0, 0.5)):
        r, a0, da = room.scan(rear)[1:4]
        laser = compose(rear, MOUNT)
        a = laser[2] + a0 + da * np.arange(len(r))
        r = np.asarray(r, dtype=float)
        ok = np.isfinite(r)
        pts.append(np.column_stack((laser[0] + r[ok] * np.cos(a[ok]), laser[1] + r[ok] * np.sin(a[ok]))))
    return np.concatenate(pts)
