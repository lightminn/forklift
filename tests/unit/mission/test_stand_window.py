"""The stand window for lifting while standing (docs/plans/2026-12-03-lift-height-surfaces.md 2.3): the wheel output
actually sent is zero, the windowed mean speed and yaw rate are small (StopDetector's thresholds), every sample has its
own time, a gap or a new odometry generation empties the window, and a cumulative move past 5 mm / 0.3 deg since the
window opened closes it."""
from __future__ import annotations

import math

import pytest

from forklift_core.mission.stand_window import StandSample, StandWindow


def sample(t, *, v=0.0, w=0.0, zero=True, pose=(0.0, 0.0, 0.0), gen=0):
    return StandSample(stamp_s=t, speed_mps=v, yaw_rate_radps=w, wheels_zero=zero, pose=pose, generation=gen)


def feed(win, t0, seconds, dt=0.01, **kw):
    t, opened = t0, None
    for _ in range(int(round(seconds / dt))):
        t += dt
        opened = win.update(sample(t, **kw))
    return t, opened


def test_it_opens_once_the_wheels_have_been_zero_and_the_means_are_small():
    win = StandWindow()
    t, opened = feed(win, 0.0, 0.15)
    assert not opened  # zero output held 0.15 s < 0.2 s
    t, opened = feed(win, t, 0.1)
    assert opened


def test_a_nonzero_wheel_output_or_a_fast_mean_closes_it():
    win = StandWindow()
    t, _ = feed(win, 0.0, 0.3)
    assert win.open
    assert not win.update(sample(t + 0.01, zero=False))
    t, opened = feed(win, t + 0.01, 0.3, v=0.03)
    assert not opened


def test_noise_around_zero_passes_on_the_mean():
    win = StandWindow()
    t, opened = 0.0, False
    for i in range(40):
        t += 0.01
        opened = win.update(sample(t, v=0.019 if i % 2 else -0.019, w=0.03 if i % 2 else -0.03))
    assert opened


def test_a_repeated_stamp_is_not_a_new_sample():
    win = StandWindow()
    t = 0.0
    for _ in range(40):
        win.update(sample(0.01))
    assert not win.open  # one time, however often it is fed


def test_a_gap_or_a_new_generation_empties_the_window():
    win = StandWindow()
    t, _ = feed(win, 0.0, 0.3)
    assert win.open
    assert not win.update(sample(t + 0.08))  # a 80 ms hole in the samples
    t, _ = feed(win, t + 0.08, 0.3)
    assert win.open
    assert not win.update(sample(t + 0.01, gen=1))


@pytest.mark.parametrize("pose", [(0.006, 0.0, 0.0), (0.0, 0.0, math.radians(0.35))])
def test_a_cumulative_move_past_the_limit_closes_it_and_reanchors(pose):
    win = StandWindow()
    t, _ = feed(win, 0.0, 0.3)
    assert win.open
    assert not win.update(sample(t + 0.01, pose=pose))
    assert win.moved_out == 1
    t, opened = feed(win, t + 0.01, 0.3, pose=pose)
    assert opened  # a new window anchored at the new pose


def test_a_repeated_stamp_still_carries_a_wheel_output_or_a_generation_change():
    win = StandWindow()
    t, _ = feed(win, 0.0, 0.3)
    assert win.open
    assert not win.update(sample(t, zero=False))  # same odometry time, the wheels commanded again
    win = StandWindow()
    t, _ = feed(win, 0.0, 0.3)
    assert not win.update(sample(t, gen=1))  # same time, a new odometry generation


def test_a_sample_older_than_the_gap_at_the_control_time_empties_the_window():
    win = StandWindow()
    t, _ = feed(win, 0.0, 0.3)
    assert win.open
    assert win.update(sample(t), now_s=t + 0.04)  # the same sample, still within the gap: no change
    assert not win.update(sample(t), now_s=t + 0.06)  # older than 50 ms at this control time


@pytest.mark.parametrize("hz", [50, 100, 120])
def test_it_opens_at_the_usual_odometry_rates(hz):
    win = StandWindow()
    _, opened = feed(win, 0.0, 0.4, dt=1.0 / hz)
    assert opened


@pytest.mark.parametrize("field", ["x", "speed", "stamp"])
def test_a_non_finite_sample_is_never_the_anchor(field):
    win = StandWindow()
    t, opened = feed(win, 0.0, 0.3)
    assert opened
    nan = float("nan")
    bad = {"x": sample(t + 0.01, pose=(nan, 0.0, 0.0)), "speed": sample(t + 0.01, v=nan),
           "stamp": sample(nan)}[field]
    assert not win.update(bad)
    t, opened = feed(win, t + 0.01, 0.3)  # reopens on finite samples, anchored at a finite pose
    assert opened
    t, opened = feed(win, t, 0.02, pose=(0.025, 0.0, 0.0))
    assert not opened and win.moved_out == 1
