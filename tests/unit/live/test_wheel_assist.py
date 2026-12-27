"""A wheel that falls behind while the goto client drives open loop gets a little more duty
(docs/plans/2026-12-23-wheel-stall-assist.md): the truck's stall of 2026-12-22, on wheels with its friction and motors."""

import gzip
import json
import math
import os
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import real_teleop as rt
from forklift_core.live import stop_why
from forklift_core.live.wheel_assist import AssistConfig, WheelAssist
from forklift_core.mcu_link.messages import FaultFlag, Mode
from test_teleop_bridge_cycle import PARAMS, REPO, VEH
from test_teleop_bridge_degrade import KFF, DegradeMcu, drig

# firmware/plant/plant.h, from the record (fitted on its running and its standing stretches)
BACK_DUTY, A_PER_DUTY, STATIC, TAU_S = 0.065, 35.6, 1.1, 0.05
RUN = (0.044, 0.0204)  # the duty friction took from each wheel before the stall
LOAD = (0.033, 0.0566)  # and more of it: it turns slowly at 0.102 m/s straight and stands at 0.090, as the truck's did
R = VEH.wheel_radius_m[0]


class LoadedMcu(DegradeMcu):
    """The board's open loop on loaded wheels: the duty follows a DRIVE ``lag_ms`` late. ``extra(t)``: more friction (duty) for
    each wheel at the travelled mean angle (rad)."""

    def __init__(self, run=RUN, extra=None, lag_ms=40):
        super().__init__()
        self.run_f, self.extra = run, extra or (lambda travel, t: (0.0, 0.0))
        self.w, self.travel, self.late, self.lag = [0.0, 0.0], 0.0, [], lag_ms * 1000
        self.duty, self.log = (0.0, 0.0), []  # log: (MCU s, w_l, w_r, duty_l, duty_r)
        self.dead = set()  # encoders that do not read
        self.tremble = 0
        self.moved = [0.0, 0.0]

    def advance(self, dt_us):
        before = list(self.counts)
        t0 = self.t_us
        super().advance(dt_us)
        for k in range(dt_us // 1000):
            t = t0 + 1000 * (k + 1)
            cmd = tuple(self.cmd) if self.mode == Mode.ARMED else (0.0, 0.0)
            self.late.append((t, cmd))
            while len(self.late) > 1 and self.late[1][0] <= t - self.lag:
                self.late.pop(0)
            cmd = self.late[0][1] if self.mode == Mode.ARMED else (0.0, 0.0)
            self.duty = tuple(KFF * c for c in cmd)
            more = self.extra(self.travel, t / 1e6)
            for i in (0, 1):
                hold, w, u = self.run_f[i] + more[i], self.w[i], self.duty[i]
                if w == 0.0:
                    w = math.copysign(abs(u) - hold, u) / BACK_DUTY / TAU_S * 1e-3 if abs(u) > hold * STATIC else 0.0
                else:
                    n = w + ((u - math.copysign(hold, w)) / BACK_DUTY - w) / TAU_S * 1e-3
                    w = 0.0 if n * w <= 0.0 else n
                self.w[i] = w
                self.moved[i] += w * 1e-3
            self.travel += abs(sum(self.w)) / 2 * 1e-3
            self.log.append((t / 1e6, *self.w, *self.duty))
        self.tremble = -self.tremble
        for i in (0, 1):
            step = self.moved[i] * VEH.counts_per_wheel_rev[i] / (2 * math.pi)
            self.moved[i] = 0.0
            self.counts[i] = before[i] + (0.0 if i in self.dead else step) + self.tremble

    def state(self):
        amps = [abs(self.duty[i] - BACK_DUTY * self.w[i]) * A_PER_DUTY if self.duty[i] else 0.0 for i in (0, 1)]
        return replace(super().state(), duty_e4=(*(round(1e4 * d) for d in self.duty), 0, 0),
                       current_ma=(*(round(1e3 * a) for a in amps), 0, 0))


def goto(mcu, cap_mps=None, assist=True):
    """An armed DEGRADE rig as the bridge has it while the goto client drives."""
    # as the obstacle layer answers: no more than the speed it is asked about
    r = drig(mcu=mcu, floor=lambda now, d, v, arcs=None: (abs(v) if cap_mps is None else min(cap_mps, abs(v)), "ok"))
    r.to_teleop()
    r.arm()
    assert r.bridge.phase == rt.READY, r.recs[-1]
    if not assist:
        r.bridge.assist.cfg = replace(r.bridge.assist.cfg, max_duty=0.0, start=False)
    return r


def drive(r, mps, s, turn=0.0):
    ratio = mps / r.arbiter.config.teleop_limits.direct_forward_mps
    for _ in range(round(s / 0.02)):
        r.cycle(teleop={"speed_ratio": ratio, "curvature_ratio": turn})
        if r.arbiter.mode != "TELEOP":
            break
    return r


def roll(r, mps, s=1.5, strict=True):
    """Up to a steady speed: by hand until both encoders were seen turning, then as the goto client."""
    drive(r, mps, 0.5)
    r.bridge.strict = r.bridge.mt.goto = strict
    drive(r, mps, s)
    assert r.arbiter.mode == "TELEOP" and min(abs(w) for w in r.mcu.w) > 0.3, r.recs[-1]
    return len(r.mcu.log)


def stretch(at, length, both=LOAD):
    """The heavier stretch from ``at`` to ``at + length`` rad of the wheels' mean travel."""
    return lambda travel, t: both if at <= travel < at + length else (0.0, 0.0)


def test_the_trucks_stall_ends_the_drive_without_the_assist_and_rolls_on_with_it():
    """The record: the friction rises while the duty stays, the command goes from 0.102 to 0.090 m/s, both wheels stand,
    speed invalid 1.5 s later. With the assist the same drive goes on."""
    out = {}
    for assist in (False, True):
        mcu = LoadedMcu()
        r = goto(mcu, assist=assist)
        roll(r, -0.102)
        a = mcu.travel
        mcu.extra = stretch(a, 0.4)
        drive(r, -0.102, 0.2)
        k = len(mcu.log)
        drive(r, -0.090, 4.0)
        out[assist] = (r, mcu, k, a)
    r, mcu, k, _ = out[False]
    assert mcu.w == [0.0, 0.0]
    drive(r, -0.090, 3.0)
    assert [x["wheel_shut"] for x in r.recs if x.get("wheel_shut")] == [-1]  # a start's 5 s, then the goto looks for another way
    r, mcu, k, a = out[True]
    assert r.arbiter.mode == "TELEOP" and mcu.travel > a + 0.4 + 0.5  # through the stretch and on
    assert not [x for x in r.recs if x.get("stop")]
    assert any(x.get("wheel_assist") for x in r.recs)
    assert r.bridge.assist.w[0].duty == r.bridge.assist.w[1].duty == 0.0  # nothing left added


@pytest.mark.parametrize("cap", (None, 0.12))
def test_a_wheel_let_go_at_once_jumps_little(cap):
    """The friction gone in one moment while the most is added: the speed's peak and the way beyond the command's (under a permit
    that was the starting wheel's too: its margin is 5 cm)."""
    worst = (0.0, 0.0)
    for lag in (20, 40, 70):
        mcu = LoadedMcu(lag_ms=lag)
        r = goto(mcu, cap)
        roll(r, -0.09)
        block = (0.2, 0.2)
        mcu.extra = lambda travel, t: block
        drive(r, -0.09, 1.3)
        assert mcu.w == [0.0, 0.0] and r.arbiter.mode == "TELEOP"
        added = [w.duty for w in r.bridge.assist.w]
        assert max(added) > (0.05 if cap is None else 0.01)
        block = (0.0, 0.0)
        k = len(mcu.log)
        drive(r, -0.09, 1.0)
        assert r.arbiter.mode == "TELEOP", r.recs[-1]
        after = mcu.log[k:]
        steady = [abs(after[-1][1 + i]) for i in (0, 1)]
        peak = max(max(abs(x[1]), abs(x[2])) for x in after) * R
        extra = max(sum(max(0.0, abs(x[1 + i]) - steady[i]) for x in after) * 1e-3 * R for i in (0, 1))
        worst = (max(worst[0], peak), max(worst[1], extra))
    print("JUMP", cap, [round(x, 4) for x in worst])
    assert worst[0] < 0.26 and worst[1] < 0.025  # half the permit's 5 cm margin


@pytest.mark.parametrize("way", (1, -1))
@pytest.mark.parametrize("cap", (0.055, 0.07, 0.085, 0.10))
def test_a_wheel_that_starts_under_a_slow_permit(cap, way):
    """2026-12-27: 9-12 cm before a wall the permit is 0.055-0.10 m/s, whose duty starts no wheel: it stood 1.5 s, the drive ended
    and a person was called. The mock's wheels start at 0.107, the truck's at 0.04-0.076. How far past the permit's speed it runs."""
    worst = [0.0, 0.0, 0.0]
    for lag in (20, 40, 70):
        for run in ((0.097, 0.097), (0.076, 0.05)):
            mcu = LoadedMcu(run=(0.02, 0.02), lag_ms=lag)
            r = goto(mcu, cap)
            drive(r, way * 0.10, 1.5)  # both encoders seen turning, by hand
            drive(r, 0.0, 1.5)
            assert mcu.w == [0.0, 0.0]
            r.bridge.strict = r.bridge.mt.goto = True
            mcu.run_f, k = run, len(mcu.log)
            drive(r, way * 0.10, 4.0)
            assert r.arbiter.mode == "TELEOP" and not [x for x in r.recs if x.get("stop")], (lag, run, r.recs[-1])
            after = mcu.log[k:]
            began = next(n for n, x in enumerate(after) if x[1] and x[2]) / 1000
            over, most = 0.0, 0.0
            for x in after:  # the longest way beyond the permit's in one go
                over = max(0.0, over + ((abs(x[1]) + abs(x[2])) / 2 * R - cap) * 1e-3)
                most = max(most, over)
            gone = sum((abs(x[1]) + abs(x[2])) / 2 * R * 1e-3 for x in after)
            worst = [max(worst[0], began), max(worst[1], most), max(worst[2], max((abs(x[1]) + abs(x[2])) / 2 * R for x in after))]
            assert gone > 0.03, (lag, run, gone)  # and it goes on: a few cm in 4 s at the slowest
    print("START", cap, way, [round(x, 4) for x in worst])
    assert worst[0] < 1.2 and worst[1] < 0.01


def from_stand(run, cap, turn, s=5.0, duty_cap=None, mps=0.10):
    mcu = LoadedMcu(run=(0.02, 0.02), lag_ms=70)
    r = goto(mcu, cap)
    drive(r, 0.10, 1.5)
    drive(r, 0.0, 1.5, turn)
    r.bridge.strict = r.bridge.mt.goto = True
    if duty_cap is not None:
        r.bridge.duty_cap = duty_cap
    mcu.run_f, k = run, len(mcu.log)
    drive(r, mps, s, turn)
    return r, mcu, mcu.log[k:]


@pytest.mark.parametrize("cap, run", ((0.05, (0.069, 0.069)), (0.055, (0.097, 0.097)), (0.085, (0.097, 0.097)), (0.055, (0.044, 0.0204))))
def test_both_wheels_start_in_a_turn(cap, run):
    """Codex 2026-12-27 P1: the inner wheel's own duty is under the least one; the outer started alone, 29 mm, and the drive ended."""
    r, mcu, log = from_stand(run, cap, 0.3)
    assert r.arbiter.mode == "TELEOP" and not [x for x in r.recs if x.get("stop")], r.recs[-1]
    gone = [sum(abs(x[i]) * R * 1e-3 for x in log) for i in (1, 2)]
    assert min(gone) > 0.02, gone  # both; that the turn is kept is the front wheel's, which these wheels have not


@pytest.mark.parametrize("load", (0.12, 0.135))
def test_a_loaded_wheel_starts_by_its_current_not_by_a_duty(load):
    """Lead 2026-12-27: with a pallet on, or at a sill, 0.12 may turn no wheel: 1.5 s and a person was called."""
    r, mcu, log = from_stand((load, load), 0.085, 0.0)
    assert r.arbiter.mode == "TELEOP" and not [x for x in r.recs if x.get("stop") or x.get("wheel_shut")], r.recs[-1]
    assert sum(x[1] for x in log) * 1e-3 * R > 0.03
    assert max(abs(x[3] - BACK_DUTY * x[1]) for x in log) * A_PER_DUTY < 6.0  # the current's watch


def test_wheels_that_will_not_turn_shut_the_way_once_and_then_are_a_persons():
    """Lead 2026-12-27: not a person at once -- another way is looked for first. The current's watch (6 A) has no part in it."""
    r, mcu, log = from_stand((0.3, 0.3), 0.085, 0.0, s=5.0)
    assert not [x for x in r.recs if x.get("stop") or x.get("wheel_shut")]  # the 5 s the operating run gives a start
    drive(r, 0.10, 1.0)
    assert [x["wheel_shut"] for x in r.recs if x.get("wheel_shut")] == [1] and r.arbiter.mode == "TELEOP"
    assert r.bridge.permit_view()["reason"] == rt.WHEEL_HELD and mcu.duty == (0.0, 0.0)
    assert max(max(abs(x[3]), abs(x[4])) for x in mcu.log) * A_PER_DUTY < 6.0
    drive(r, 0.10, 3.0)  # kept shut for as long as the same is asked
    assert r.bridge.wheel_shut == 1 and mcu.duty == (0.0, 0.0)
    drive(r, 0.0, 1.2)  # the goto stands and looks
    assert r.bridge.wheel_shut == 0
    drive(r, 0.10, 6.0)  # the same way from the same place
    assert [x["stop"] for x in r.recs if x.get("stop")] == ["wheel_stalled"]


@pytest.mark.parametrize("steer_a", [0.0, 9.0])
def test_a_current_over_its_limit_lets_go_at_once_and_another_way_is_looked_for_too(steer_a):
    """0.2 m/s and more asks for 6 A by itself: 0.5 s of it and the output goes, as ever; the first time no person's."""
    from forklift_core.safety.real_watch import SafetyWatch, load_watch_config

    r, mcu, log = from_stand((0.02, 0.02), None, 0.0, s=1.0, mps=0.25)
    r.bridge.watch = SafetyWatch(load_watch_config(REPO / "config/real/safety_watch.yaml"), wheel_radius_m=PARAMS.radius_m)
    mcu.run_f, k = (0.4, 0.4), len(mcu.log)
    if steer_a:  # Codex 2026-12-27: the steering's current, not watched, may be the largest at its end
        plain = SafetyWatch.step
        r.bridge.watch.step = lambda *a, currents_a=None, **kw: plain(
            r.bridge.watch, *a, currents_a=None if currents_a is None else (*currents_a[:2], steer_a, *currents_a[3:]), **kw)
    drive(r, 0.25, 1.5)
    assert [x["wheel_shut"] for x in r.recs if x.get("wheel_shut")] == [1] and not [x for x in r.recs if x.get("stop")]
    out = next(n for n, x in enumerate(mcu.log[k:]) if x[3] == 0.0) / 1000
    assert out < 0.9 and r.arbiter.mode == "TELEOP" and mcu.duty == (0.0, 0.0), out


def test_a_permit_that_grows_does_not_add_to_what_a_standing_wheel_was_given():
    """Codex 2026-12-27 P1: 0.145 given under a slow permit and 0.04 more by the command were 6.7 A."""
    for seen in (False, True):
        r, mcu, log = from_stand((0.3, 0.3), 0.055, 0.0, s=2.0)
        if seen:
            r.bridge.floor_permit = lambda arcs, d, v: (abs(v), "ok")
        drive(r, 0.14, 1.0)
        assert max(abs(x[3]) for x in mcu.log[-2500:]) * A_PER_DUTY < 5.9 and mcu.w == [0.0, 0.0], seen


def test_one_wheel_stopped_dead_at_speed_has_another_way_looked_for():
    """Codex 2026-12-27 P2: the other wheel is 29 mm ahead before the stand is 0.15 s old; that was "no speed", a person's."""
    r, mcu, log = from_stand((0.02, 0.02), None, 0.0, s=1.5, mps=0.25)
    mcu.run_f = (0.5, 0.02)
    drive(r, 0.25, 1.0)
    assert [x["wheel_shut"] for x in r.recs if x.get("wheel_shut")] == [1] and not [x for x in r.recs if x.get("stop")], r.recs[-1]


def test_the_other_way_is_open_at_once_and_somewhere_else_a_way_is_looked_for_again():
    r, mcu, log = from_stand((0.3, 0.3), 0.085, 0.0, s=6.0)
    assert r.bridge.wheel_shut == 1
    mcu.run_f = (0.03, 0.03)
    drive(r, -0.10, 6.0)
    assert r.bridge.wheel_shut == 0 and sum(x[1] for x in mcu.log[-6000:]) * 1e-3 * R < -0.35
    mcu.run_f = (0.3, 0.3)
    drive(r, -0.10, 7.0)
    assert [x["wheel_shut"] for x in r.recs if x.get("wheel_shut")] == [1, -1] and r.arbiter.mode == "TELEOP"


def test_a_start_keeps_the_operators_duty_cap():
    """Codex 2026-12-27 P2: a frame over the cap was dropped by the gate and the board stopped."""
    r, mcu, log = from_stand((0.07, 0.07), 0.055, 0.0, duty_cap=0.08)
    assert r.arbiter.mode == "TELEOP" and not [x for x in r.recs if x.get("stop")], r.recs[-1]
    assert max(max(abs(x[3]), abs(x[4])) for x in log) <= 0.08 + 1e-4 and sum(x[1] for x in log) * 1e-3 * R > 0.02


@pytest.mark.parametrize("cap", (0.049, 0.0499))
@pytest.mark.parametrize("turn", (0.0, 0.3))
def test_a_permit_that_is_a_hold_starts_nothing(turn, cap):
    """Codex 2026-12-27 P2: under 0.05 m/s the goto plans round after 5 s; the bridge's 1.5 s must not come first."""
    r, mcu, log = from_stand((0.2, 0.2), cap, turn)
    assert r.arbiter.mode == "TELEOP" and not [x for x in r.recs if x.get("stop")], r.recs[-1]


@pytest.mark.parametrize("more, stops", [(0.04, False), (0.05, False), (0.3, True)])
def test_one_wheel_held_gets_the_duty_alone_and_the_truck_turns_little(more, stops):
    """One wheel dragged, stood for a moment, or blocked: the other keeps its command's duty, and the truck -- were the
    front wheel no hold at all -- turns 7 deg at most before the wheel rolls on or the drive ends (the other wheel 29 mm
    ahead of a standing one: PartsConfig.other_counts)."""
    mcu = LoadedMcu(run=(0.03, 0.03))
    r = goto(mcu)
    roll(r, 0.1)
    a = mcu.travel
    mcu.extra = lambda travel, t: (more if travel < a + 0.6 else 0.0, 0.0)
    k = len(mcu.log)
    drive(r, 0.09, 3.0)
    seen = [x["wheel_assist"]["duty"] for x in r.recs if x.get("wheel_assist")]
    assert seen and all(d[1] == 0.0 for d in seen) and max(d[0] for d in seen) > 0.0
    turn, worst = 0.0, 0.0
    for x in mcu.log[k:]:
        turn += (x[2] - x[1]) * 1e-3 * R / VEH.track_m
        worst = max(worst, abs(turn))
    assert math.degrees(worst) < 7.0
    assert [x["wheel_shut"] for x in r.recs if x.get("wheel_shut")] == ([1] if stops else [])
    assert not [x for x in r.recs if x.get("stop")]


def test_both_wheels_let_go_in_a_turn_keep_the_turn_and_run_little_past_the_permit():
    """Codex r1 P1-1: each wheel up to its own rate, not both to the outer one's; they started, so past the permit's for a moment."""
    cap, mcu = 0.12, LoadedMcu(run=(0.022, 0.022))
    r = goto(mcu, cap)
    drive(r, 0.09, 0.5)
    r.bridge.strict = r.bridge.mt.goto = True
    drive(r, 0.09, 2.5, turn=0.3)
    assert r.arbiter.mode == "TELEOP", r.recs[-1]
    steady = [w * R for w in mcu.w]
    assert steady[1] > 1.15 * steady[0]  # a left turn
    block = (0.2, 0.2)
    mcu.extra = lambda travel, t: block
    drive(r, 0.09, 1.2, turn=0.3)
    assert mcu.w == [0.0, 0.0] and all(w.duty > 0.0 for w in r.bridge.assist.w)
    block, k = (0.0, 0.0), len(mcu.log)
    drive(r, 0.09, 0.6, turn=0.3)
    peak = max((x[1] + x[2]) / 2 * R for x in mcu.log[k:])
    over = sum(max(0.0, (x[1] + x[2]) / 2 * R - cap) * 1e-3 for x in mcu.log[k:])
    print("JUMP turn", round(peak, 4), round(over, 4))
    assert peak <= 0.23 and over < 0.01
    way = [sum(x[i] for x in mcu.log[k:]) for i in (1, 2)]
    assert way[0] < way[1]  # the turn is kept, though both started at the same duty


def test_one_wheel_helped_in_a_turn_keeps_the_axle_under_the_permit():
    """Codex r2 P1-1: the outer wheel's own duty already turns it past its share, held by nothing."""
    a = make()
    rates, permitted = (0.0765 / R, 0.1275 / R), (0.09 / R, 0.15 / R)
    most = a.ceilings(rates, permitted, 9.0)
    assert (a.free_rate(max(most[0], rates[0])) + a.free_rate(rates[1])) / 2 * R <= 0.12 + 1e-9
    # Codex r3 P2-1: nor over the permit by the gate's own count, a wheel's target or its free speed, whichever is more
    rates, permitted = (0.0675 / R, 0.1125 / R), (0.0765 / R, 0.1275 / R)
    most = [max(m, w) for m, w in zip(a.ceilings(rates, permitted, 9.0), rates, strict=True)]
    assert sum(max(m, a.free_rate(m)) for m in most) / 2 * R <= 0.102 + 1e-9
    assert a.ceilings((0.09 / R,) * 2, (0.12 / R,) * 2, 9.0) == [pytest.approx(a.free_ceiling(0.12 / R))] * 2


def test_the_duty_cap_does_not_set_the_drives_speed():
    """No cap of ours from the start on (user 2026-12-21, 12-23): the full duty; a goto still drives at the speed it asks."""
    assert rt.DUTY_CAP_DEFAULT == 1.00 == rt.DUTY_CAP_RANGE[1]
    mcu = LoadedMcu()
    r = goto(mcu)
    r.bridge.duty_cap = rt.DUTY_CAP_DEFAULT
    roll(r, 0.20)
    assert r.recs[-1]["applied_mps"] == pytest.approx(0.20, abs=1e-3)


def test_a_permit_that_falls_takes_back_the_frames_with_added_duty():
    """Codex r1 P1-2: a frame is held to the speed its duty may come to with nothing holding the wheel."""
    mcu, cap = LoadedMcu(run=(0.02, 0.02)), [0.12]
    r = drig(mcu=mcu, floor=lambda now, d, v, arcs=None: (cap[0], "ok"))
    r.to_teleop()
    r.arm()
    roll(r, 0.09)
    mcu.extra = lambda travel, t: (0.2, 0.2)
    drive(r, 0.09, 1.2)
    assert min(w.duty for w in r.bridge.assist.w) > 0.01
    reach = r.bridge._made_all[-1][2]
    assert reach == pytest.approx(0.12, abs=2e-3) and r.bridge.last_cmd[0] == reach
    o = r.bridge._made_all[-1][0]
    r.bridge._perm_lim = 0.11
    assert r.bridge._drive_gate(o) == "permit"


def test_a_command_on_its_way_down_or_a_current_not_read_lets_the_added_duty_go():
    """Codex r1 P2-4, P2-5."""
    for how in ("slower", "stop", "other way", "current"):
        mcu = LoadedMcu()
        r = goto(mcu)
        roll(r, 0.12)
        mcu.extra = lambda travel, t: (0.2, 0.2)
        drive(r, 0.12, 0.8)
        had = [w.duty for w in r.bridge.assist.w]
        assert min(had) > 0.02
        if how == "current":
            mcu.faults |= FaultFlag.CURRENT_SENSE_INVALID
        k = len(r.recs)
        drive(r, {"slower": 0.08, "stop": 0.0, "other way": -0.12, "current": 0.12}[how], 0.04)
        now = [w.duty for w in r.bridge.assist.w]
        assert all(n < h for n, h in zip(now, had, strict=True)) if how == "slower" else now == [0.0, 0.0], (how, now, r.recs[k:][-1])


@pytest.mark.parametrize("mps", (0.075, 0.09, 0.1))
def test_a_heavy_wheel_whose_encoder_dies_gets_no_more_duty_either(mps):
    """Codex r1 P1-3: at 0.09 m/s the left wheel turns at 22 A per duty, over ``held_a_per_duty``."""
    mcu = LoadedMcu()
    r = goto(mcu)
    roll(r, 0.12)
    drive(r, mps, 1.0)
    assert min(mcu.w) > 0.1
    k = len(mcu.log)
    mcu.dead = {0, 1}
    drive(r, mps, 3.0)
    assert [x["stop"] for x in r.recs if x.get("stop")] == ["speed_invalid"]
    most = max(max(abs(x[3]), abs(x[4])) for x in mcu.log[k - 50:k])
    assert max(max(abs(x[3]), abs(x[4])) for x in mcu.log[k:]) <= most + 0.01  # up for the 0.1 s its counts take to read as standing
    assert max(max(abs(x[3]), abs(x[4])) for x in mcu.log[k + 300:]) <= KFF * mps / R + 1e-3  # and that let go


def test_an_encoder_that_does_not_read_never_gets_more_duty_and_is_told_as_that():
    """The wheel turns: its current is a turning motor's. The stop stays the speed's, in its words."""
    mcu = LoadedMcu()
    r = goto(mcu)
    roll(r, 0.1)
    mcu.dead = {0, 1}
    drive(r, 0.1, 3.0)
    assert [x["stop"] for x in r.recs if x.get("stop")] == ["speed_invalid"]
    assert max(max(abs(x[3]), abs(x[4])) for x in mcu.log) <= KFF * 0.1 / R + 1e-3  # the command's own duty
    assert "안 돌아감" in stop_why.stop_text("wheel_stalled") and "안 돌아감" not in stop_why.stop_text("speed_invalid")


def test_counts_that_tremble_do_not_hold_the_still_wheel_stop_off():
    mcu = LoadedMcu()
    r = goto(mcu)
    roll(r, 0.1)
    mcu.extra, mcu.tremble = (lambda travel, t: (0.3, 0.3)), 5
    k = len(mcu.log)
    drive(r, 0.1, 5.6)
    assert [x["wheel_shut"] for x in r.recs if x.get("wheel_shut")] == [1]
    duty = max(max(abs(x[3]), abs(x[4])) for x in mcu.log[k:])
    assert duty * A_PER_DUTY < 6.0  # the current watch's limit is not reached by what is added


def test_by_hand_nothing_is_added():
    mcu = LoadedMcu()
    r = goto(mcu)
    roll(r, 0.1, strict=False)
    mcu.extra = lambda travel, t: (0.3, 0.3)
    drive(r, 0.1, 2.0)
    assert max(max(abs(x[3]), abs(x[4])) for x in mcu.log) <= KFF * 0.1 / R + 1e-3
    assert not any(x.get("wheel_assist") for x in r.recs)


# --- the assist alone ------------------------------------------------------------------------------------------
class S:
    def __init__(self, t, counts, duty, ma, faults=FaultFlag(0), boot=1):
        self.mcu_time_us, self.boot_id, self.fault_flags = round(t * 1e6), boot, faults
        self.wheel_count_left, self.wheel_count_right = (round(c) for c in counts)
        self.duty_e4, self.current_ma = (*(round(1e4 * d) for d in duty), 0, 0), (*ma, 0, 0)


def standing(a, t0, s, duty=0.08, ma=2800, **kw):
    for k in range(round(s / 0.01)):
        a.on_state(S(t0 + 0.01 * k, (0, 0), (duty, -duty), (ma, ma), **kw))
    return t0 + s


def make(**cfg):
    return WheelAssist(kff=0.1, radius_m=PARAMS.radius_m, counts_per_rev=PARAMS.counts_per_rev, duty_sign=(1, -1),
                       cfg=AssistConfig(**cfg))


def ramp(a, t0, n=10, rates=(0.8, 0.8), ceiling=3.0, ma=2800, easing=False, **kw):
    out = None
    for k in range(n):
        standing(a, t0 + 0.02 * k, 0.02, ma=ma, **kw)
        out = a.step(round((t0 + 0.02 * k) * 1e9), rates, (ceiling, ceiling), easing)
    return out


def test_it_starts_after_slow_s_and_climbs_at_its_rate_to_its_most():
    a = make()
    assert a.step(0, (0.8, 0.8), (3.0, 3.0)) == (0.8, 0.8)  # no STATE yet
    t = standing(a, 0.0, 0.1)
    assert ramp(a, t, 2) == (0.8, 0.8)
    out = ramp(a, t + 0.1, 25)
    assert 0.8 + 0.2 < out[0] == out[1] < 0.8 + 0.6
    assert ramp(a, t + 0.6, 60)[0] > 0.8 + 1.0  # one that stands: no duty is its bound
    a = make(start=False)
    t = standing(a, 0.0, 0.3)
    assert ramp(a, t, 80)[0] == pytest.approx(0.8 + 0.6)  # one that turns: max_duty 0.06 over kff


@pytest.mark.parametrize("why", ("ceiling", "current", "sense", "low duty", "other way", "turning motor"))
def test_what_keeps_it_from_adding(why):
    a, kw = make(), {}
    if why == "current":
        kw = {"ma": 5600}
    if why == "sense":
        kw = {"faults": FaultFlag.CURRENT_SENSE_INVALID}
    if why == "turning motor":
        kw = {"ma": 1500}
    rates = (0.35, 0.35) if why == "low duty" else (-0.8, -0.8) if why == "other way" else (0.8, 0.8)
    t = standing(a, 0.0, 0.3, **kw)
    if why == "ceiling":  # for one that turns, slowly: a standing one starts
        a = make(start=False)
        t, rates, n = standing(a, 0.0, 0.3), (1.2, 1.2), [0.0]
        for k in range(130):
            n[0] += 0.2 * 0.01 / (2 * math.pi) * PARAMS.counts_per_rev[0]
            a.on_state(S(t + 0.01 * k, (n[0], -n[0]), (0.12, -0.12), (3000, 3000)))
            out = a.step(round((t + 0.01 * k) * 1e9), rates, (1.2, 1.2))
        assert out == rates
        return
    assert ramp(a, t, 50, rates, **kw) == rates


# (s the permit is open, s it is shut) over and over; "record": as they came in teleop_20261224_224243, 78 s of it
COMES_AND_GOES = {"a cycle": [(0.3, 0.02)], "short": [(0.4, 0.06)], "0.3 s": [(0.5, 0.3)], "0.9 s": [(0.6, 0.9)],
                  "record": [(0.08, 0.04), (0.06, 0.02), (0.16, 0.06), (0.07, 0.04), (0.28, 0.02), (0.05, 0.04), (0.08, 0.08),
                             (0.5, 0.02), (0.07, 0.06), (0.18, 0.04), (0.09, 0.02), (0.35, 0.04)]}


def comes_and_goes(r, spans):
    t0, whole, ok = r.now, sum(a + b for a, b in spans), r.bridge.floor_permit

    def floor(arcs, d, v):
        t = ((r.now - t0) / 1e9) % whole
        for a, b in spans:
            if t < a + b:
                break
            t -= a + b
        return ok(arcs, d, v) if t < a else (0.0, "evidence_stale")

    r.bridge.floor_permit = floor


@pytest.mark.parametrize("lag", (20, 60))
@pytest.mark.parametrize("how", list(COMES_AND_GOES))
def test_a_permit_that_comes_and_goes_does_not_begin_the_start_anew(how, lag):
    """A scan late for a moment, over and over: 80 s of it on the mock truck, the wheels never got going. Each time the command
    is zero and climbs again, but what was added goes on."""
    mcu = LoadedMcu(run=(0.03, 0.03), lag_ms=lag)
    r = goto(mcu)
    roll(r, 0.1)
    drive(r, 0.0, 1.5)
    assert mcu.w == [0.0, 0.0]
    mcu.extra, at = (lambda travel, t: (0.055, 0.055)), mcu.travel
    comes_and_goes(r, COMES_AND_GOES[how])
    drive(r, 0.09, 8.0)
    assert not [x["stop"] for x in r.recs if x.get("stop")], r.recs[-1]
    assert (mcu.travel - at) * R > 0.05, (mcu.travel - at) * R


@pytest.mark.parametrize("cap", (None, 0.12))
@pytest.mark.parametrize("shut", (0.02, 0.06, 0.3, 0.9))
def test_a_wheel_come_loose_while_the_permit_was_shut_gets_nothing_of_what_was_added(shut, cap):
    worst, alone = 0.0, 0.0
    for lag in (20, 40, 70):
        for loose in (False, True):
            mcu = LoadedMcu(lag_ms=lag)
            r = goto(mcu, cap)
            roll(r, 0.09)
            block = (0.2, 0.2)
            mcu.extra = lambda travel, t: block
            drive(r, 0.09, 1.3)
            assert max(w.duty for w in r.bridge.assist.w) > (0.05 if cap is None else 0.01)
            if not loose:  # without a shut permit: what the wheel let go of does anyway
                block = (0.0, 0.0)
            ok = r.bridge.floor_permit
            if loose:
                r.bridge.floor_permit = lambda arcs, d, v: (0.0, "evidence_stale")
                drive(r, 0.09, shut)
                block, r.bridge.floor_permit = (0.0, 0.0), ok
            k = len(mcu.log)
            drive(r, 0.09, 1.5)
            peak = max(max(abs(x[1]), abs(x[2])) for x in mcu.log[k:]) * R
            steady = max(abs(w) for w in mcu.w) * R
            alone, worst = (alone, max(worst, peak - steady)) if loose else (max(alone, peak - steady), worst)
    print("LOOSE", shut, cap, "over the steady speed:", round(worst, 4), "without the pause:", round(alone, 4))
    # one cycle's stop is over before the board lets go; 0.06 s is shorter than its slowest answer (70 ms)
    assert worst <= (alone + 1e-6 if shut < 0.03 else 0.03 if shut < 0.07 else 0.002)


@pytest.mark.parametrize("stood, way, kept", [(0.3, 1, True), (0.9, 1, True), (1.2, 1, False), (0.3, -1, False)])
def test_what_was_added_outlives_a_short_stand_the_same_way_only(stood, way, kept):
    a = make()
    t = standing(a, 0.0, 0.3)
    ramp(a, t, 20)
    had, t = a.w[0].duty, t + 0.4
    assert had > 0.01
    for k in range(round(stood / 0.02)):
        a.on_state(S(t + 0.02 * k, (0, 0), (0.0, 0.0), (0, 0)))
        a.pause(round((t + 0.02 * k) * 1e9))
    t += stood
    small = (0.2 * way, 0.2 * way)
    assert a.step(round(t * 1e9), small, (3.0, 3.0)) == small  # climbing
    rates = (0.8 * way, 0.8 * way)
    for k in range(6):  # seen to stand first
        assert a.step(round((t + 0.02 * k) * 1e9), rates, (3.0, 3.0)) == rates, k
        standing(a, t + 0.02 * k, 0.02, duty=0.08 * way)
        if a.stood_s(0) >= a.cfg.still_s:
            break
    out = a.step(round((t + 0.02 * k + 0.02) * 1e9), rates, (3.0, 3.0))
    assert out[0] == pytest.approx(way * (0.8 + (had / 0.1 if kept else 0.0)), abs=0.05)


def test_a_gap_a_reset_and_a_boot_begin_anew():
    for how in ("gap", "reset", "boot"):
        a = make()
        ramp(a, standing(a, 0.0, 0.3), 20)
        assert a.w[0].duty > 0.0
        if how == "reset":
            a.reset()
        elif how == "gap":
            assert a.step(round(5e9), (0.8, 0.8), (3.0, 3.0)) == (0.8, 0.8)
        else:
            a.on_state(S(9.0, (0, 0), (0.08, -0.08), (2800, 2800), boot=2))
        assert a.w[0].duty == a.w[1].duty == 0.0


# --- the truck's own record (git-ignored: the room is on it) -----------------------------------------------------
RECORD = Path(os.environ.get("FORKLIFT_RECORDS", REPO / "data" / "jetson_check")) / "2026-12-22/speed_inv/tail.jsonl.gz"


@pytest.mark.skipif(not RECORD.is_file(), reason="the record of the truck's stall is not on this machine")
def test_on_the_trucks_record_it_helps_in_the_stall_and_nowhere_else():
    """The record's STATEs, the command read back from the duty: more duty is asked for before the wheels stood, and not
    once in the rest of its driving."""
    a = WheelAssist(kff=KFF, radius_m=PARAMS.radius_m, counts_per_rev=PARAMS.counts_per_rev, duty_sign=VEH.wheel_duty_sign)
    first, held, driven, last = None, None, 0.0, None
    with gzip.open(RECORD, "rt") as f:
        next(f)  # cut
        for line in f:
            row = json.loads(line)
            if row.get("t") != "state":
                continue
            s = SimpleNamespace(**{**row, "fault_flags": 0})  # names in the record, none of them the current sense
            a.on_state(s)
            t = s.mcu_time_us / 1e6
            rates = tuple(d / 1e4 * g / KFF for d, g in zip(s.duty_e4, VEH.wheel_duty_sign, strict=False))
            if last is not None and t - last < 0.018:
                continue
            driven += 0.02 if all(rates) else 0.0
            last = t
            out = a.step(round(t * 1e9), rates, (3.0, 3.0)) if all(rates) else a.reset()
            if out is not None and out != rates:
                first = t if first is None else first
                assert 6843.2 < t < 6845.0, t
            if held is None and len(a.stalled()) == 2:
                held = t
    assert driven > 15.0 and 6843.2 < first < 6843.45, (driven, first)  # both wheels stood from 6843.5 on
    assert held is not None and held < 6845.0
