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


def _in(y=0.0, deep=0.275, deg=0.0, steps=12):
    """The rear axle's places on a straight way in, the tips from 10 cm before the deck's edge to ``deep`` past it, ``y`` aside there."""
    a = math.radians(deg)
    ends = [(3.0 - 0.1475 + d, y + (d - deep) * math.tan(a)) for d in np.linspace(-0.10, deep, steps)]
    return [(x - ts.TIPS * math.cos(a), w - ts.TIPS * math.sin(a), a) for x, w in ends]


def test_the_forks_room_is_that_of_the_two_blades_to_the_legs():
    pallet, room = (3.0, 0.0, 0.0), lambda way: ts.in_pockets(pallet, way)[0]
    assert room(_in()) == pytest.approx(0.04625, abs=1e-6)
    assert room(_in(y=0.005)) == pytest.approx(0.04125, abs=1e-6) == room(_in(y=-0.005))
    assert room(_in(y=0.060)) < 0.0 and room(_in(y=0.060) + _in(y=0.005)) < 0.0  # one backed out of counts too
    assert room(_in(deg=2.0)) == pytest.approx(0.04625 - 0.0075 * math.tan(math.radians(2.0)) - 0.2615 * math.tan(math.radians(2.0)), abs=0.004)
    assert room(_in(y=0.050, deep=0.005)) is None  # 5 mm in: the legs stand 14 mm behind the deck's edge
    assert room(_in(y=0.0, deep=0.012, deg=10.0)) is not None  # turned, one blade's corner is in before the tips' middle
    assert room([(3.0 - ts.TIPS + 0.1 * k, 2.0, 0.0) for k in range(8)] + [(3.0, 1.5, math.radians(-120.0))]) is None  # passed beside
    assert ts.in_pockets(pallet, _in(deep=-0.010))[1] == pytest.approx(-0.010, abs=1e-6)  # never in
    turned = lambda way: [ts.comp((1.0, 2.0, 0.7), p) for p in way]  # noqa: E731
    assert ts.in_pockets(ts.comp((1.0, 2.0, 0.7), pallet), turned(_in(y=0.01)))[0] == pytest.approx(0.03625, abs=1e-6)
