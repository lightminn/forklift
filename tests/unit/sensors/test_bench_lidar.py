"""The benches' one LiDAR: its place and its hidden directions are config/real/lidar.yaml's, read through the loader the
truck uses."""

import dataclasses
import math

import numpy as np
import pytest

from forklift_core.sensors import bench_lidar as bl
from forklift_core.sensors.lidar_cfg import load_lidar_config

ROOM = [(-6.0, 7.0, 5.0, 5.4), (-6.0, 7.0, -5.4, -5.0), (6.6, 7.0, -5.0, 5.0), (-6.4, -6.0, -5.0, 5.0)]


def _toward(angles, ranges, mount, bearing_deg):
    """The range of the beam nearest a bearing seen from the truck."""
    off = np.abs(np.remainder(angles + mount[3] - math.radians(bearing_deg) + math.pi, 2 * math.pi) - math.pi)
    return ranges[int(np.argmin(off))]


def test_the_lidar_stands_where_the_truck_has_it_and_sees_all_round():
    lid = load_lidar_config()
    angles, ranges = bl.scan((0.0, 0.0, 0.0), ROOM)
    x = lid.mount[0]
    for bearing, want in ((0.0, 6.6 - x), (90.0, 5.0), (180.0, 6.0 + x), (-90.0, 5.0)):
        assert _toward(angles, ranges, lid.mount, bearing) == pytest.approx(want, abs=0.01), bearing
    assert np.isfinite(ranges).all()


def test_the_scan_follows_the_trucks_pose():
    lid = load_lidar_config()
    angles, ranges = bl.scan((1.0, 0.5, math.pi / 2), ROOM)
    assert _toward(angles, ranges, lid.mount, 0.0) == pytest.approx(5.0 - 0.5 - lid.mount[0], abs=0.01)


def test_a_hidden_direction_of_the_config_gives_no_reading():
    lid = dataclasses.replace(load_lidar_config(), mask_rad=((math.radians(-20.0), math.radians(20.0)),))
    angles, ranges = bl.scan((0.0, 0.0, 0.0), ROOM, lid)  # sensor 0 deg: the truck's rear
    hidden = np.abs(angles) <= math.radians(20.0)
    assert np.isnan(ranges[hidden]).all() and np.isfinite(ranges[~hidden]).all()


def test_nothing_within_range_is_no_reading():
    _angles, ranges = bl.scan((0.0, 0.0, 0.0), ROOM, rmax=4.0)
    assert np.isnan(ranges).all()


def test_the_gaps_of_the_truck_day_lie_where_the_truck_saw_them():
    lid = load_lidar_config()
    angles, ranges = bl.scan((0.0, 0.0, 0.0), ROOM, blank_deg=bl.GAPS_2026_12_21)
    seen = {b: bool(np.isfinite(_toward(angles, ranges, lid.mount, b)))
            for b in (0, 28, 32, 45, 63, 67, 90, 153, 157, 180, -170, -152, -148, -90, -45)}
    assert [b for b, ok in seen.items() if not ok] == [32, 45, 63, 157, 180, -170, -152]


def test_a_moving_scan_takes_each_beam_from_its_own_place():
    r = bl.cast(np.array([0.0, 1.0]), np.zeros(2), np.zeros(2), [(3.0, 4.0, -1.0, 1.0)], 12.0)
    assert r == pytest.approx([3.0, 2.0])


def test_the_gaps_are_asked_for_by_name_and_off_otherwise(monkeypatch):
    monkeypatch.delenv("BENCH_LIDAR_GAPS", raising=False)
    assert bl.place_gaps() == ()
    monkeypatch.setenv("BENCH_LIDAR_GAPS", "2026-12-21")
    assert bl.place_gaps() == bl.GAPS_2026_12_21
    monkeypatch.setenv("BENCH_LIDAR_GAPS", "1")
    with pytest.raises(ValueError, match="not a known set"):
        bl.place_gaps()
