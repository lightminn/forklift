"""docs/plans/2026-12-29-leg-ends.md: a leg taken as driven a little before its end, where the truck's wheels hardly turn."""

import math

import numpy as np
import pytest

from forklift_core.control import RearAxlePathTracker, TrackerConfig
from forklift_core.control.rollout import bicycle_rollout

BASE = dict(cruise_speed_mps=0.2, max_curvature_inv_m=0.6, max_acceleration_mps2=0.3, lookahead_m=0.28, position_tolerance_m=0.008,
            yaw_tolerance_rad=0.05, stop_speed_mps=0.012, max_cross_track_error_m=0.35, cusp_position_tolerance_m=0.03,
            cusp_yaw_tolerance_rad=0.05, cusp_brake_window_m=0.008, overshoot_tolerance_m=0.03)


def there_and_back(length=1.0, back=0.5, **kw):
    a, b = np.linspace(0, length, 51), np.linspace(length, length - back, 26)[1:]
    x = np.r_[a, b]
    return RearAxlePathTracker(np.c_[x, 0 * x, 0 * x], np.r_[np.ones(51), -np.ones(25)].astype(np.int8), 0 * x,
                               TrackerConfig(**{**BASE, **kw}))


def drive(tracker, to, y=0.0, yaw=0.0, x0=0.0):
    """Driven from x0 to ``to`` at 0.1 m/s, then stood there for a second: the last answer."""
    out, dt = None, 0.02
    n = max(1, int(abs(to - x0) / 0.002))
    for x in np.linspace(x0, to, n):
        out = tracker.update((x, y, yaw), 0.1 if to > x0 else -0.1, dt)
    for _ in range(50):
        out = tracker.update((to, y, yaw), 0.0, dt)
    return out


def test_a_gear_change_is_taken_two_centimetres_before_it():
    assert drive(there_and_back(), 0.982).speed_mps > 0.0  # before: it creeps on
    t = there_and_back(short_end_m=0.02)
    out = drive(t, 0.982)
    assert t.leg_index == 1 and out.speed_mps < 0.0 and t.leg_switches[0]["position_error_m"] == pytest.approx(0.018, abs=1e-6)


def test_not_yet_there_it_drives_on():
    assert drive(there_and_back(short_end_m=0.02), 0.975).speed_mps > 0.0


def test_the_end_of_the_way_keeps_its_own_window_unless_asked():
    for final, ends in ((False, False), (True, True)):
        t = there_and_back(short_end_m=0.02, short_final=final)
        drive(t, 1.0)
        assert t.leg_index == 1
        out = drive(t, 0.518, x0=1.0)
        assert (out.status == "arrived") is ends, (final, out)


def test_beside_the_end_or_turned_it_is_no_arrival():
    """The end's own limits across it: 8 mm at a way's end, and turned too much for it, driven on to where it is judged as before."""
    for y, yaw, arrives in ((0.007, 0.0, True), (0.012, 0.0, False), (0.0, 0.07, False)):
        t = there_and_back(short_end_m=0.02, short_final=True)
        drive(t, 1.0)
        assert drive(t, 0.518, x0=1.0, y=y, yaw=yaw).status == ("arrived" if arrives else "tracking"), (y, yaw)


def test_a_short_leg_still_moves():
    """A 4 cm way back is not over before it began: at most a quarter of the leg is left out."""
    t = there_and_back(back=0.04, short_end_m=0.02, short_final=True)
    drive(t, 1.0)
    assert drive(t, 0.985, x0=1.0).status == "tracking" and drive(t, 0.9695, x0=0.985).status == "arrived"


def test_the_window_others_ask_for_is_the_one_used():
    t = there_and_back(short_end_m=0.02)
    assert t.leg_end_window_m() == pytest.approx(0.02) and there_and_back().leg_end_window_m() == 0.008


@pytest.mark.parametrize("legs", [6, 10])
@pytest.mark.parametrize("length", [0.08, 0.12, 0.2, 0.3, 0.4])
def test_turning_on_the_spot_by_short_legs_still_turns_all_the_way(legs, length):
    """Codex 2026-12-29 P2: what each curved leg leaves out is not turned, and it added up to 3 degrees and a refused end."""
    poses, ways, bends = [(0.0, 0.0, 0.0)], [], []
    for k in range(legs + 1):
        way, bend, long = (1 if k % 2 == 0 else -1), 0.34 * (-1) ** k, length
        if k == legs:
            bend, long = 0.0, 1.2
        n = round(long / 0.01)
        for _ in range(n):
            x, y, a = poses[-1]
            d, turn = way * long / n, way * long / n * bend
            poses.append((x + d * math.cos(a + turn / 2), y + d * math.sin(a + turn / 2), a + turn))
            ways.append(way)
            bends.append(bend)
    config = TrackerConfig(**{**BASE, "max_curvature_inv_m": 0.3616}, short_end_m=0.02)
    end = bicycle_rollout(poses, [ways[0], *ways], [bends[0], *bends], config, poses[0], dt_s=0.02, max_time_s=200.0)
    assert end.status == "arrived" and abs(end.yaw_error_rad) < math.radians(0.1), end


def test_a_record_from_before_still_replays():
    """Off, the two fields are no part of a boundary record; on, they are."""
    from forklift_core.mission.replay_codec import recorded_fields

    kept = {f.name for f in recorded_fields(TrackerConfig(**BASE))}
    assert not kept & {"short_end_m", "short_final"} and "stop_speed_mps" in kept
    assert "short_end_m" in {f.name for f in recorded_fields(TrackerConfig(**BASE, short_end_m=0.02))}


def test_the_settings_the_mission_notes_are_those_of_before_while_it_is_off():
    from forklift_core.mission.core import settings_record

    assert not settings_record(TrackerConfig(**BASE)).keys() & {"short_end_m", "short_final"}
    assert settings_record(TrackerConfig(**BASE, short_end_m=0.02))["short_end_m"] == 0.02
