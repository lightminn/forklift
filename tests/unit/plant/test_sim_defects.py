"""Real-truck defects for the Isaac runner (docs/plans/2026-12-10-sim-real-defects.md): the plant-side steering play
and the counted wheel rotation (PR-1's slip events made causal, a wheel radius error)."""
import math

import numpy as np
import pytest

from forklift_core.localization.odom_faults import EVENT_SPACING_S
from forklift_core.plant.sim_defects import CountedWheels, SteeringPlay

B = 0.117


def test_the_wheel_stays_until_the_play_is_taken_up_and_the_offset_is_the_motor_lead():
    play = SteeringPlay(B)
    assert np.allclose(play.offset(), 0.0)  # before any command
    assert np.allclose(play.wheel_target([0.0, 0.0]), 0.0)  # the first command centres the wheel
    assert np.allclose(play.wheel_target([0.05, 0.05]), 0.0)  # inside +-B/2: the wheel does not move
    assert np.allclose(play.offset(), 0.05)
    w = play.wheel_target([0.20, 0.10])
    assert np.allclose(w, [0.20 - B / 2, 0.10 - B / 2])  # past it: dragged at the play's edge
    assert np.allclose(play.offset(), B / 2)
    # a reversal crosses the whole play before the wheel moves the other way
    assert np.allclose(play.wheel_target([0.20 - B, 0.10 - B]), w)
    assert np.allclose(play.wheel_target([0.0, -0.1]), [0.0 + B / 2, -0.1 + B / 2])
    assert np.allclose(play.offset(), -B / 2)


def test_no_play_is_the_command_itself():
    play = SteeringPlay(0.0)
    for m in ([0.1, 0.2], [-0.3, 0.0], [0.05, 0.05]):
        assert np.allclose(play.wheel_target(m), m) and np.allclose(play.offset(), 0.0)


def test_a_negative_or_nonfinite_play_is_refused():
    for b in (-0.01, math.nan, math.inf):
        with pytest.raises(ValueError):
            SteeringPlay(b)


def drive(wheels, speeds, commands, dt=1 / 120, radius=0.125):
    """Feed a speed profile (m/s per tick) as true rear wheel angles; returns (true angles, counted angles)."""
    true = np.zeros(2)
    t, out_true, out_counted = 0.0, [], []
    for v, c in zip(speeds, commands, strict=True):
        t += dt
        true = true + v * dt / radius
        out_true.append(true.copy())
        out_counted.append(wheels.counted(t, true, speed_mps=v, command_mps=c))
    return np.array(out_true), np.array(out_counted)


def test_without_slip_or_radius_error_the_counted_rotation_is_the_true_one():
    wheels = CountedWheels(slip_seed=None, radius_error=0.0)
    true, counted = drive(wheels, [0.3] * 600, [0.3] * 600)
    assert np.allclose(counted, true) and wheels.events == []


def test_a_radius_error_scales_every_increment():
    wheels = CountedWheels(slip_seed=None, radius_error=0.01)
    true, counted = drive(wheels, [0.3] * 600, [0.3] * 600)
    assert np.allclose(counted - counted[0], 1.01 * (true - true[0]), rtol=1e-9)


def test_a_steady_drive_gets_pr1_moving_events_spaced_and_the_counts_never_come_back():
    wheels = CountedWheels(slip_seed=3, radius_error=0.0)
    n = int(90 / (1 / 120))
    true, counted = drive(wheels, [0.3] * n, [0.3] * n)
    kinds = [e.kind for e in wheels.events]
    assert kinds and set(kinds) <= {"sustained", "one_wheel"}  # moving, never standing or braking
    for a, b in zip(wheels.events, wheels.events[1:]):
        assert b.t0_s >= a.t1_s + EVENT_SPACING_S - 1e-9
    e = wheels.events[0]
    ratio = {"sustained": 1.3, "one_wheel": 1.3}[e.kind]
    assert e.ratio == ratio and math.isclose(e.t1_s - e.t0_s, {"sustained": 2.0, "one_wheel": 1.5}[e.kind])
    gained = (counted[-1] - true[-1])
    assert all(g >= 0 for g in gained) and max(gained) > 0  # the extra rotation stays counted


def test_a_start_from_standing_spins_the_way_the_command_goes_and_braking_locks():
    wheels = CountedWheels(slip_seed=0, radius_error=0.0)
    speeds = [0.0] * 120 + [0.0] * 30 + [-0.2] * 240  # standing, reverse command while still standing, reversing
    commands = [0.0] * 120 + [-0.2] * 30 + [-0.2] * 240
    drive(wheels, speeds, commands)
    start = [e for e in wheels.events if e.kind == "start_spin"]
    assert start and start[0].extra_rad_s == -3.0 and math.isclose(start[0].t1_s - start[0].t0_s, 0.4)
    # braking (the command under half the speed) is still moving: lock is one of the three kinds drawn, never a start
    first = []
    for seed in range(12):
        lock = CountedWheels(slip_seed=seed, radius_error=0.0)
        drive(lock, [0.3] * 60, [0.0] * 60)
        first.append(lock.events[0])
    assert {e.kind for e in first} == {"sustained", "one_wheel", "lock"}
    assert all(e.ratio == 0.5 and math.isclose(e.t1_s - e.t0_s, 0.8) for e in first if e.kind == "lock")


def test_the_same_seed_gives_the_same_events_and_another_seed_may_differ():
    runs = []
    for seed in (5, 5, 6):
        w = CountedWheels(slip_seed=seed, radius_error=0.0)
        n = int(200 / (1 / 120))
        drive(w, [0.3] * n, [0.3] * n)
        runs.append([(e.kind, round(e.t0_s, 6)) for e in w.events])
    assert runs[0] == runs[1]


def test_the_record_names_the_options_and_the_events():
    w = CountedWheels(slip_seed=1, radius_error=0.01)
    n = int(30 / (1 / 120))
    drive(w, [0.3] * n, [0.3] * n)
    rec = w.record()
    assert rec["slip_seed"] == 1 and rec["radius_error"] == 0.01
    assert rec["events"] and set(rec["events"][0]) >= {"kind", "t0_s", "t1_s", "wheels", "ratio", "extra_rad_s"}


def test_the_least_used_eligible_kind_is_drawn_so_a_long_drive_alternates_the_moving_kinds():
    w = CountedWheels(slip_seed=11, radius_error=0.0)
    n = int(200 / (1 / 120))
    drive(w, [0.3] * n, [0.3] * n)
    kinds = [e.kind for e in w.events]
    assert len(kinds) >= 6
    for a, b in zip(kinds[0::2], kinds[1::2]):
        assert {a, b} == {"sustained", "one_wheel"}


def test_a_wheel_spin_starts_at_a_start_or_while_moving_and_holds_its_length_and_spacing():
    """Plan 3.3: the wheels turn, the truck does not go -- events of SPIN_S, one per SPIN_SPACING_S at most."""
    from forklift_core.plant.sim_defects import SPIN_S, SPIN_SPACING_S, WheelSpin

    spin = WheelSpin(seed=4)
    dt, t, active = 1 / 120, 0.0, []
    for i in range(int(200 / dt)):
        t += dt
        active.append(spin.step(t, speed_mps=0.3, command_mps=0.3))
    assert len(spin.events) >= 4
    for a, b in zip(spin.events, spin.events[1:]):
        assert b["t0_s"] - a["t1_s"] >= SPIN_SPACING_S - 1e-9
    assert all(math.isclose(e["t1_s"] - e["t0_s"], SPIN_S) for e in spin.events)
    assert sum(active) * dt == pytest.approx(len(spin.events) * SPIN_S, abs=2 * dt * len(spin.events))
    standing = WheelSpin(seed=4)
    assert not any(standing.step(1.0 + k, speed_mps=0.0, command_mps=0.0) for k in range(100))  # nothing asked
    starts = WheelSpin(seed=4)
    assert any(starts.step(1.0 + 0.1 * k, speed_mps=0.0, command_mps=0.2) for k in range(400))  # a start, in time
    assert starts.record()["events"][0]["kind"] == "start"


def test_the_seed_moves_the_spin_schedule():
    """Codex fix round 4 P2: the kind has one candidate at a time, so the seed must move the times."""
    from forklift_core.plant.sim_defects import WheelSpin

    def times(seed):
        spin = WheelSpin(seed=seed)
        for k in range(int(300 * 120)):
            spin.step(k / 120, speed_mps=0.3, command_mps=0.3)
        return [round(e["t0_s"], 2) for e in spin.events]

    assert len({tuple(times(s)) for s in (1, 98, 180)}) == 3


def test_during_a_spin_the_encoders_count_the_commanded_rotation():
    wheels = CountedWheels(slip_seed=None, radius_error=0.01)
    wheels.counted(0.0, np.zeros(2), speed_mps=0.0, command_mps=0.0)
    out = wheels.counted(0.1, np.zeros(2), speed_mps=0.0, command_mps=0.3, spin_rates=np.array([2.4, 2.4]))
    assert np.allclose(out, 2.4 * 0.1 * 1.01)  # the truck stood, the wheels turned as commanded


def test_a_zeroed_spin_count_is_not_topped_up_by_a_start_spin():
    """Codex fix round 5 P2: both spin options -- the runner's zero for a stopped command stays zero."""
    wheels = CountedWheels(slip_seed=1, radius_error=0.0)
    true, t = np.zeros(2), 0.0
    for _ in range(40 * 120):  # until a start_spin event is on
        t += 1 / 120
        wheels.counted(t, true, speed_mps=0.0, command_mps=0.2)
        if wheels.events and wheels.events[-1].kind == "start_spin" and t < wheels.events[-1].t1_s:
            break
    before = wheels.counted(t, true, speed_mps=0.0, command_mps=0.2)
    after = wheels.counted(t + 1 / 120, true, speed_mps=0.0, command_mps=0.0, spin_rates=np.zeros(2))
    assert np.allclose(after, before)
