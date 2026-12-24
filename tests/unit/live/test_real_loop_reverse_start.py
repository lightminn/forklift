"""The real loop's reverse start beside an obstacle ahead (2026-12-22): a standing truck's speed reading names both ways,
0.017 m/s each; with a corner 0.22-0.30 m beyond the nose the way ahead allows less, so the core held a leg that begins
in reverse until ``obstacle_no_progress`` after 60 s. ``FromStand`` (PR #1078) on the loop's STATEs, asked by
``MissionCore._direction_limits`` alone. The bench and its control (the reading's opposite way left out: a start at
0.54 s from 0.22 m on, none at 0.20 m) are the pipeline session's."""

import math
from unittest import mock

import pytest

from real_loop_rig import CuspPath, Plan, Rig
from test_teleop_bridge_cycle import VEH

from forklift_core.mission.core import MissionCore
from forklift_core.safety.truth_access import SafetySpeed

COUNTS_PER_M = VEH.counts_per_wheel_rev[0] / (2 * math.pi * VEH.wheel_radius_m[0])
CORNER_IN_M = 0.05  # the corner stands this far inside the outline's side


def rig(**kw):
    return Rig(frames=True, operator="confirm_all", full_transport=True, real_layer=True, direction_evidence=False, **kw)


def corner(r, outline, gap):
    """A 0.30 m box whose near face is ``gap`` beyond ``outline``'s front, where the truck stands now (heading 0)."""
    x, y, _ = r.loop.odom_pose
    return ((x + outline.front_m + gap + 0.15, y + outline.half_width_m - CORNER_IN_M + 0.15, 0.15, 0.15),)


def reverse_first(gap, **kw):
    r = rig(**kw)
    r.plan = Plan()
    r.plan.approach = CuspPath(0.0, -0.6, 2.0, -1)
    r.extra_boxes = corner(r, r.layer.unloaded, gap)
    r.start()
    r.submit()
    return r


def back_m(r, x0):
    return x0 - r.loop.odom_pose[0]


def started(r, x0=0.0, ticks=300):
    """The tick the truck was 2 cm back, or None."""
    return next((i for i in range(ticks) if r.tick() is not None and back_m(r, x0) > 0.02), None)


# --- the leg that begins in reverse ---------------------------------------------------------------------------------
@pytest.mark.parametrize("gap", [0.22, 0.25, 0.30, 0.33, 0.36, 0.40])
def test_a_leg_that_begins_in_reverse_starts_beside_a_corner_ahead(gap):
    r = reverse_first(gap)
    at = started(r)
    assert at is not None and at <= 40
    while r.core.ms.phase == "approach" and back_m(r, 0.0) < 0.5 and at < 700:
        r.tick()
        at += 1
    assert back_m(r, 0.0) >= 0.5  # and goes on


@pytest.mark.parametrize("gap", [0.02, 0.10, 0.15, 0.20])
def test_the_asked_ways_own_permit_still_holds_it(gap):
    r = reverse_first(gap)
    assert started(r) is None and back_m(r, 0.0) == pytest.approx(0.0, abs=1e-6)
    assert r.tick().reason == "hold:occupied"  # and says why, as before


def test_without_the_loops_word_both_ways_are_asked_as_before():
    r = reverse_first(0.30)
    r.core.from_stand = None
    assert started(r) is None


# --- rolling ahead --------------------------------------------------------------------------------------------------
def creep(r, mps):
    """The wheels turn at ``mps`` whatever is asked (each MCU step), over the drive's own."""
    advance = r.mcu.advance

    def moved(dt_us):
        advance(dt_us)
        for w in (0, 1):
            r.mcu.counts[w] += mps * dt_us / 1e6 * COUNTS_PER_M
    r.mcu.advance = moved
    return lambda: setattr(r.mcu, "advance", advance)


def moving_back(r, since):
    return [m for m in r.loop_drives(since) if m.left_wheel_rad_s < 0.0 or m.right_wheel_rad_s < 0.0]


@pytest.mark.parametrize("mps", [0.004, 0.01, 0.05])
def test_a_truck_still_rolling_ahead_is_not_told_to_reverse_until_it_stands(mps):
    r = reverse_first(0.30)
    while r.core.ms.phase != "approach":
        r.tick()
    k, stop = len(r.transport.sent), creep(r, mps)
    r.tick(int(min(60, 0.05 / mps / 0.02)))  # at most 5 cm on
    assert r.loop.speed.signed_mps > 0.0 and not moving_back(r, k)
    stop()
    x0 = r.loop.odom_pose[0]
    if mps < 0.05:  # 5 cm nearer, the way back is still open from 0.25 m
        assert started(r, x0) is not None


def test_wheels_that_turn_ahead_after_a_reverse_start_bring_the_other_way_back():
    r = reverse_first(0.30)
    assert started(r) is not None
    assert r.loop.from_stand.good
    for w in (0, 1):
        r.mcu.counts[w] += 0.006 * COUNTS_PER_M  # 6 mm the wrong way, less what the next cycles drive back (2 mm each)
    r.tick(2)
    assert not r.loop.from_stand.good


# --- the rule -------------------------------------------------------------------------------------------------------
BOTH = SafetySpeed(0.0, 0.017, (1, -1))


def ask(r, speed, word=True, state=(), direction=-1, applies=True, back=0.151):
    asked = []

    def limit(d_, v_, **kw):
        asked.append((d_, round(float(v_), 3)))
        return (0.0, "occupied") if d_ > 0 else (back, "ok" if back else "unknown")
    r.core.state.update({"command_speed": 0.0, "outstanding_motion": {}, **dict(state)})
    r.core.from_stand = lambda d_: word
    with mock.patch.object(MissionCore, "_limit_applies", lambda self, measured_kw: applies):
        out = r.core._direction_limits(limit, speed, direction, 0.1)  # noqa: SLF001
    return out, [q for q in asked if q[0] != direction]


@pytest.fixture(scope="module")
def core_rig():
    return rig()


def test_only_the_readings_opposite_share_is_left_out(core_rig):
    (allowed, why, hold, driving, unsure), other = ask(core_rig, BOTH)
    assert (allowed, why, hold, driving, other) == (0.151, "ok", False, [-1], [])
    assert unsure  # the pocket check's word is as before


@pytest.mark.parametrize("state, asked", [({"command_speed": 0.05}, 0.05), ({"outstanding_motion": {1: 0.03}}, 0.03)])
def test_a_command_or_an_output_the_other_way_is_still_asked_at_its_own_speed(core_rig, state, asked):
    (allowed, why, hold, _, _), other = ask(core_rig, BOTH, state=state)
    assert (allowed, why, hold) == (0.0, "occupied", True) and other == [(1, asked)]


def test_the_other_way_alone_no_word_no_asked_way_a_refused_one_or_an_unapplied_limit_is_as_before(core_rig):
    for args in ({"speed": SafetySpeed(0.05, 0.07, (1,))}, {"speed": BOTH, "word": False},
                 {"speed": BOTH, "direction": None}, {"speed": BOTH, "applies": False},
                 {"speed": BOTH, "back": 0.0}):
        out, _ = ask(core_rig, **args)
        assert out[0] == 0.0 and out[2]


def test_the_pocket_checks_motion_is_unchanged(core_rig):
    core_rig.core.from_stand = lambda d_: True
    core_rig.core.state.update({"command_speed": 0.0, "outstanding_motion": {}})
    assert core_rig.core._possible_motion(BOTH)[0] == {1: 0.017, -1: 0.017}  # noqa: SLF001


def test_the_simulation_never_asks_it():
    core = MissionCore.__new__(MissionCore)
    core._real_vehicle = lambda: False
    core.from_stand = lambda d_: pytest.fail("asked in the simulation")
    got = core._direction_limits(lambda d_, v_: (v_, "ok"), BOTH, -1, 0.1)  # noqa: SLF001
    assert got == (0.1, "ok", False, [-1], False)


# --- loaded, and backing out of a pallet put down ---------------------------------------------------------------------
TRANSPORT_CORE = {"real_transport_core": True}  # the operating run's


@pytest.mark.parametrize("phase, loaded", [("transport", True), ("withdraw", False)])
def test_a_loaded_leg_and_the_withdraw_start_in_reverse_beside_a_corner_ahead(phase, loaded):
    r = rig(core_options=TRANSPORT_CORE)
    r.live_leg_hold_ticks = r.withdraw_hold_ticks = 60  # the truck stands while the scans see the corner
    r.start()
    r.submit()
    before = {"transport": "transport", "withdraw": "lower"}[phase]
    for _ in range(6000):
        r.tick()
        if r.core.ms.phase == before:
            break
    outline = r.layer.loaded if loaded else r.layer.unloaded
    r.extra_boxes = corner(r, outline, 0.27)
    x0 = r.loop.odom_pose[0]
    for _ in range(1500):
        r.tick()
        if r.core.ms.phase == phase and back_m(r, x0) > 0.1:
            break
    assert r.core.ms.phase == phase and r.loop.loaded() is loaded and back_m(r, x0) > 0.1


@pytest.mark.parametrize("core", [{}, TRANSPORT_CORE])
@pytest.mark.parametrize("phase", ["extract", "withdraw"])
def test_with_both_ways_refused_no_reverse_goes_out_where_the_permission_does_not_act(phase, core):
    """Codex round 1 P2: without the real transport core the extract and the withdraw apply no limit of the asked way --
    the hold of the opposite way is their only stop, and it stays."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, direction_evidence=False, core_options=core)
    r.start()
    r.submit()
    for _ in range(6000):
        r.tick()
        if r.core.ms.phase == {"extract": "lift", "withdraw": "lower"}[phase]:
            break
    r.core.obstacle["layer"].limit = lambda *a, **k: (0.0, "occupied")
    for _ in range(1500):
        if r.core.ms.phase == phase:
            break
        r.tick()
    assert r.core.ms.phase == phase
    k = len(r.transport.sent)
    r.tick(80)
    assert r.core.ms.phase == phase and not moving_back(r, k)


@pytest.mark.parametrize("core", [{}, TRANSPORT_CORE])
def test_the_ways_driven_before_do_not_count_against_the_next_start(core):
    """Codex round 2 P2: the reverse legs before it (some where the asked way's limit is not applied) leave the return's
    forward start its whole allowance -- the way behind refused, it starts."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, direction_evidence=False, core_options=core)
    r.live_legs = {"return_home": lambda rear: CuspPath(float(rear[0]), float(rear[0]) + 0.6, 0.0, 1)}
    r.start()
    r.submit()
    for _ in range(8000):
        r.tick()
        if r.core.ms.phase == "settle":
            break
    assert r.core.ms.phase == "settle"
    r.core.obstacle["layer"].limit = lambda t, *a, direction, **k: (0.15, "ok") if direction > 0 else (0.0, "occupied")
    x0 = r.loop.odom_pose[0]
    for _ in range(400):
        r.tick()
        if r.loop.odom_pose[0] - x0 > 0.1:
            break
    assert r.core.ms.phase == "return_home" and r.loop.odom_pose[0] - x0 > 0.1
    f = r.loop.from_stand
    assert max(map(max, f.used.values())) + max(f._m(w, f.back[w]) for w in (0, 1)) < 0.001
