"""The scenario rounds' own rig (tests/integration/truck_scene.py): what the LiDAR is told, and the room judged, by hand."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "integration"))
import truck_scene as ts  # noqa: E402


class Path_:
    """A truck that is where it is told, ns by ns."""

    def __init__(self, at):
        self.where, self.ns, self.poses = at, [0], [at(0)]

    def at(self, ns):
        self.ns.append(ns)
        self.poses.append(self.where(ns))
        return self.poses[-1]


def bearing(k, n=800):
    return math.remainder(-math.pi + 2 * math.pi / n * k + math.radians(178.8), 2 * math.pi)


def test_a_beam_comes_back_from_the_wall_it_points_at():
    w = ts.World(Path_(lambda ns: (1.0, 0.5, math.radians(90.0))), room=(-2.0, 6.0, -3.0, 4.0))
    ts_, r = [bearing(k) for k in range(800)], w(0, 98_000_000, 800, 12.0)
    ahead, left = int(np.argmin(np.abs(ts_))), int(np.argmin(np.abs(np.asarray(ts_) - math.pi / 2)))
    assert r[ahead] == pytest.approx(4.0 - 0.5 - 0.21, abs=0.03)  # faces +y
    assert r[left] == pytest.approx(1.0 + 2.0, abs=0.03)


def test_the_room_left_is_from_the_nearest_sides_and_nothing_where_they_touch():
    assert ts.least_room((0.0, 0.0, 0.0), [[2.0, 0.0, 0.2, 0.2, 0.0]]) == pytest.approx(2.0 - 0.2 - 1.29)
    assert ts.least_room((0.0, 0.0, 0.0), [[0.5, 1.0, 0.3, 0.2, 0.0]]) == pytest.approx(1.0 - 0.2 - 0.36)
    assert ts.least_room((0.0, 0.0, 0.0), [[2.0, 1.0, 0.3, 0.3, math.pi / 4]]) == pytest.approx(
        math.hypot(2.0 - 1.29, 1.0 - 0.36) - 0.3, abs=0.01)
    assert ts.least_room((0.0, 0.0, 0.0), [[1.3, 0.3, 0.1, 0.1, 0.0]]) == 0.0


def test_a_person_steps_out_before_the_truck_and_goes_again():
    w = ts.World(Path_(lambda ns: (ns / 1e9 * 0.2, 0.0, 0.0)), room=(-5.0, 20.0, -5.0, 5.0), people=[(1.0, 0.8, 4.0)])
    k = int(np.argmin(np.abs([bearing(k) for k in range(800)])))
    seen = [w(int(t * 1e9), 98_000_000, 800, 12.0)[k] for t in np.arange(0.0, 14.0, 0.1)]
    near = [t for t, r in zip(np.arange(0.0, 14.0, 0.1), seen) if r < 3.0]
    assert near[0] == pytest.approx(5.0, abs=0.3) and near[-1] == pytest.approx(9.0, abs=0.3)
    assert len(w.stood) == 1 and w.room_left()["people_m"] < 0.1  # this truck does not stop for them


def test_the_seconds_stood_for_a_person_and_those_until_it_goes_on():
    def at(ns):  # drives at 0.2 m/s, stands from 6 s to 11 s: a person was there from 5 s to 9 s
        t = ns / 1e9
        return (0.2 * (t if t < 6.0 else 6.0 if t < 11.0 else t - 5.0), 0.0, 0.0)

    w = ts.World(Path_(at), room=(-5.0, 20.0, -5.0, 5.0), people=[(1.0, 2.0, 4.0)])
    for t in np.arange(0.0, 14.0, 0.05):
        w(int(t * 1e9), 0, 8, 12.0)
    got = w.room_left()
    assert got["stood_for_people_s"] == [pytest.approx(3.0, abs=0.4)] and got["off_again_s"] == [pytest.approx(2.1, abs=0.3)]


def test_what_the_forks_carry_touches_too_and_a_step_of_millimetres_counts():
    w = ts.World(Path_(lambda ns: ((0.0, 0.006, 0.0)[min(ns, 2)], 0.0, 0.0)), room=(-9.0, 9.0, -9.0, 9.0), boxes=[[1.30 + 0.004 + 0.1, 0.0, 0.1, 0.5, 0.0]])
    w.truth.at(1), w.truth.at(2)
    assert w.room_left()["things_m"] == pytest.approx(0.008)
    assert w.room_left(load=(0, 2, (1.1625, 0.0, 0.0), 0.1475, 0.2275))["things_m"] == 0.0  # its far side is at 1.310 m


def test_standing_sooner_asks_only_before_what_is_on_no_map(monkeypatch, tmp_path):
    from types import SimpleNamespace as N

    from forklift_core.control import drive_permission as dp

    monkeypatch.setattr(dp.DrivePermission, "allowed_speed", lambda self, *a, **k: (0.2, "ok"))
    tell = tmp_path / "world.json"
    ts.stands_off(0.22, str(tell))
    stopping = dp.StoppingModel(latency_s=0.1, decel_mps2=0.5, margin_m=0.02)
    snap = N(origin_x_m=0.0, origin_y_m=0.0, resolution_m=0.05)
    path = N(blocked="occupied", blocked_cells=((30, 0),), verified_m=0.2)  # 1.525, 0.025 m ahead of the odometry's own place
    me = N(path_check=path, snapshot=snap, last_estop=N(blocked=None, blocked_cells=(), verified_m=0.3), _driven_since_m=0.0, config=N(stopping=stopping))
    ask = lambda: dp.DrivePermission.allowed_speed(me, 0.0, {}, current_pose=(0.0, 0.0, 0.0))  # noqa: E731
    w = ts.World(Path_(lambda ns: (5.0, 0.0, 0.0)), room=(-9.0, 9.0, -9.0, 9.0), people=())
    w.tell = str(tell)
    assert ask() == (0.2, "ok")  # nothing told yet
    w(0, 98_000_000, 8, 12.0)
    assert ask() == (0.0, "occupied")  # 6.5 m on the truth's own ground: nothing is there on the map
    w.known = [[6.6, 0.0, 0.1, 0.1, 0.0]]
    w(0, 98_000_000, 8, 12.0)
    assert ask() == (0.2, "ok")
    w.there = [[6.5, 0.0, 0.2, 0.2, 0.0], 0, 10**19]  # a person before it
    w(0, 98_000_000, 8, 12.0)
    assert ask() == (0.0, "occupied")
    assert len((tmp_path / "world.json.held").read_text().splitlines()) == 2


def test_the_forks_room_is_taken_where_they_went_in_and_not_where_the_truck_passed_beside():
    pallet, tips = (3.0, 0.0, 0.0), ts.TIPS
    into = lambda y: [(3.0 - tips - 0.30 + 0.05 * k, y, 0.0) for k in range(10)]  # noqa: E731
    beside = [(3.0 - tips + 0.1 * k, 2.0, 0.0) for k in range(8)] + [(3.0, 1.5, math.radians(-120.0))]
    assert ts.aside_in(pallet, beside + into(0.005), 0.30, 0.455) == pytest.approx(0.005)
    assert ts.aside_in(pallet, into(0.060) + into(0.060)[::-1] + into(0.005), 0.30, 0.455) == pytest.approx(0.060)  # backed out of
    assert ts.aside_in(pallet, into(0.30), 0.30, 0.455) == pytest.approx(0.30)  # a blade through the outer leg
