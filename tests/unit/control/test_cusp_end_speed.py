"""docs/plans/2026-12-31-cusp-ends.md: a gear change is come to at a speed the wheels still turn at, and stood at there."""

import math
from collections import deque

import pytest

from forklift_core.control import RearAxlePathTracker, TrackerConfig

BASE = dict(cruise_speed_mps=0.2, max_curvature_inv_m=0.3616, max_acceleration_mps2=0.3, lookahead_m=0.28,
            position_tolerance_m=0.008, yaw_tolerance_rad=0.05, stop_speed_mps=0.012, max_cross_track_error_m=0.35,
            cusp_position_tolerance_m=0.03, cusp_yaw_tolerance_rad=0.05, cusp_brake_window_m=0.008, overshoot_tolerance_m=0.03)
DT = 0.02


def zigzag(legs, length, bend, **kw):
    """``legs`` strokes of ``length`` turning on the spot, then a straight metre."""
    poses, ways, bends = [(0.0, 0.0, 0.0)], [], []
    for k in range(legs + 1):
        way, b, long = (1 if k % 2 == 0 else -1), bend * (-1) ** k, length
        if k == legs:
            b, long = 0.0, 1.0
        n = round(long / 0.01)
        for _ in range(n):
            x, y, a = poses[-1]
            d, turn = way * long / n, way * long / n * b
            poses.append((x + d * math.cos(a + turn / 2), y + d * math.sin(a + turn / 2), a + turn))
            ways.append(way)
            bends.append(b)
    return RearAxlePathTracker(poses, [ways[0], *ways], [bends[0], *bends], TrackerConfig(**{**BASE, **kw}))


def truck(tracker, stands_under=0.045, late_s=0.1, limit_s=300.0):
    """The truck of 2026-12-28: what is asked comes ``late_s`` later, and under ``stands_under`` the wheels stand. Returns
    the seconds in the last 3 cm before each gear change, where it stood from each, the time and the last answer."""
    pose, speed, queue = (0.0, 0.0, 0.0), 0.0, deque([(0.0, 0.0)] * round(late_s / DT))
    ends, near, off, t, leg, out = tracker.path_arrays()[0], [0.0], [], 0.0, 0, None
    while t < limit_s:
        goal = ends[tracker.leg_end_index]
        out = tracker.update(pose, speed, DT)
        if tracker.leg_index != leg:
            off.append(math.hypot(goal[0] - pose[0], goal[1] - pose[1]))
            leg = tracker.leg_index
            near.append(0.0)
        if out.status in ("arrived", "failed"):
            break
        if tracker.leg_remaining_m() <= 0.03:
            near[-1] += DT
        queue.append((out.speed_mps, out.curvature_inv_m))
        v, k = queue.popleft()
        speed = v if abs(v) >= stands_under else 0.0
        a = pose[2] + speed * DT * k
        pose = (pose[0] + speed * DT * math.cos((a + pose[2]) / 2), pose[1] + speed * DT * math.sin((a + pose[2]) / 2), a)
        t += DT
    return near[:-1], off, t, out


def test_a_truck_that_stands_under_four_and_a_half_centimetres_a_second_gets_past_its_gear_changes():
    """Before, it stood short of the first for good: 1.5 times what is left is under what its wheels turn at."""
    before = truck(zigzag(6, 0.12, 0.34), limit_s=60.0)
    assert before[3].status == "tracking" and not before[1]
    near, off, _, out = truck(zigzag(6, 0.12, 0.34, cusp_end_mps=0.06), limit_s=120.0)
    assert len(off) == 6 and max(near) < 1.0 and max(off) < 0.014, (near, off, out)


@pytest.mark.parametrize("late_s", [0.04, 0.1, 0.2])
@pytest.mark.parametrize("length", [0.08, 0.12, 0.3, 0.6])
def test_it_stands_at_them_and_turns_all_the_way(length, late_s):
    """The end of its way asks for 0.05 rad: what the strokes leave out must not add up."""
    legs = 6
    near, off, _, out = truck(zigzag(legs, length, 0.34, cusp_end_mps=0.06), stands_under=0.0, late_s=late_s)
    assert out.status == "arrived" and abs(out.yaw_error_rad) < math.radians(0.5), out
    assert len(off) == legs and max(off) < 0.014 and max(near) < 1.0, (near, off)


def test_the_last_end_is_come_to_as_before():
    """Only gear changes: the pallet's stand and the place it is put at keep their way in."""
    for kw in ({}, {"cusp_end_mps": 0.06}):
        t = zigzag(0, 0.0, 0.0, **kw)
        for k in range(99):
            out = t.update((k / 100, 0.0, 0.0), 0.1, DT)
        for _ in range(50):
            out = t.update((0.985, 0.0, 0.0), 0.02, DT)
        assert out.speed_mps == pytest.approx(0.0225, abs=1e-6), kw


def test_beside_the_gear_change_it_is_judged_as_before():
    """More than its 3 cm beside it is no arrival, however fast it came; and it is not driven on past it (Codex q114)."""
    asked = []
    for kw in ({}, {"cusp_end_mps": 0.06}):
        t = zigzag(1, 1.0, 0.0, **kw)
        for k in range(101):
            out = t.update((k / 100, 0.04, 0.0), 0.05, DT)
        for _ in range(50):
            out = t.update((1.0, 0.04, 0.0), 0.0, DT)
        assert t.leg_index == 0 and out.status != "arrived"
        asked.append(out.speed_mps)
    assert asked[1] == asked[0] <= 0.01


def test_missed_beside_and_before_it_the_speed_falls_as_before():
    """Codex q114: 4 cm beside it, the last centimetre is not driven at 6 cm/s: there is no arriving at its end."""
    asked = []
    for kw in ({}, {"cusp_end_mps": 0.06}):
        t = zigzag(1, 1.0, 0.0, **kw)
        for k in range(99):
            t.update((k / 100, 0.04, 0.0), 0.05, DT)
        for _ in range(50):
            out = t.update((0.993, 0.04, 0.0), 0.0, DT)
        asked.append(out.speed_mps)
    assert asked[1] == pytest.approx(asked[0], abs=1e-9) and asked[0] < 0.012


def test_a_heading_only_the_short_end_took_is_judged_again_while_it_brakes():
    """Codex q114: standing 2 cm short is for a leg that is turned all the way (0.0125 rad). Turned off by 0.02 rad as it brakes,
    it drives the rest of the leg; the 12 mm of the braking alone are kept."""
    t = zigzag(1, 1.0, 0.0, cusp_end_mps=0.06, short_end_m=0.02)
    for k in range(98):
        t.update((k / 100, 0.0, 0.0), 0.06, DT)
    out = t.update((0.981, 0.0, 0.010), 0.06, DT)
    assert out.status == "braking"
    for _ in range(40):
        out = t.update((0.983, 0.0, 0.020), 0.0, DT)
    assert t.leg_index == 0 and out.speed_mps > 0.0


def test_a_heading_that_is_not_there_yet_is_judged_where_it_was():
    """Codex q114: at 11 mm before the end 0.051 rad is not refused yet: the last 3 mm turn it."""
    t = zigzag(1, 1.0, 0.0, cusp_end_mps=0.06, cusp_heading_pending_rad=0.2)
    for k in range(98):
        t.update((k / 100, 0.0, 0.051), 0.06, DT)
    out = t.update((0.989, 0.0, 0.051), 0.06, DT)
    assert out.status == "tracking" and out.speed_mps > 0.03 and not t._pending
    t.update((0.9925, 0.0, 0.0495), 0.06, DT)
    for _ in range(30):
        t.update((0.995, 0.0, 0.0495), 0.0, DT)
    assert t.leg_index == 1


def test_a_slower_way_stays_slower():
    t = zigzag(1, 1.0, 0.0, cusp_end_mps=0.06, cruise_speed_mps=0.03)
    for k in range(98):
        out = t.update((k / 100, 0.0, 0.0), 0.03, DT)
    assert abs(out.speed_mps) <= 0.03 + 1e-9


def test_a_record_from_before_still_replays():
    from forklift_core.mission.core import settings_record
    from forklift_core.mission.replay_codec import recorded_fields

    assert "cusp_end_mps" not in {f.name for f in recorded_fields(TrackerConfig(**BASE))}
    assert "cusp_end_mps" not in settings_record(TrackerConfig(**BASE))
    assert settings_record(TrackerConfig(**BASE, cusp_end_mps=0.06))["cusp_end_mps"] == 0.06
