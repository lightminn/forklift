"""docs/plans/2026-12-24-far-empty-front.md: a beam without a value in a direction the registered map has nothing in is
cleared as a no-return is, NaN or +inf; where the map has a wall, a sector without any return stays closed and is named
while the truck stands before it."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live.map_view import MapView
from forklift_core.live.real_layer import ManualWorker, RealLayer, RealScan
from forklift_core.perception.obstacle_grid import FREE
from forklift_core.planning.grid_collision import OccupancyGrid

from test_real_layer import B, BODY, PERIOD, ask, configs

POLICY = SimpleNamespace(mount_xy_yaw=(0.2, 0.0, math.pi), sector_deg=20.0, sector_base_deg=-180.0)
N = 720
ANGLES = -math.pi + np.arange(N) * 2 * math.pi / N  # the LiDAR's own, mounted turned by 180 degrees
BEARING = np.degrees((ANGLES + math.pi + math.pi) % (2 * math.pi) - math.pi)


def hall(front_m, *, post=None):
    """Walls at |y| = 3 m, 4 m behind and ``front_m`` ahead of the origin; ``post``: (x, y) of one mapped cell."""
    occ = np.zeros((500, 200), dtype=bool)  # x -5..20 m, y -5..5 m
    i, j = (lambda x: int((x + 5.0) / 0.05)), (lambda y: int((y + 5.0) / 0.05))
    occ[i(-4.0):i(front_m), [j(-3.0), j(3.0)]] = True
    occ[i(-4.0), j(-3.0):j(3.0)] = True
    occ[i(front_m), j(-3.0):j(3.0)] = True
    if post is not None:
        occ[i(post[0]), j(post[1])] = True
    return OccupancyGrid(-5.0, -5.0, 0.05, occ)


def test_a_direction_is_empty_when_its_wall_is_past_the_reach():
    ahead, left = math.radians(0.5), math.radians(90.0)
    far, near = MapView(hall(13.5), POLICY, 12.0), MapView(hall(11.0), POLICY, 12.0)
    assert list(far.empty((0.0, 0.0, 0.0), [ahead, left])) == [True, False]
    assert list(near.empty((0.0, 0.0, 0.0), [ahead, left])) == [False, False]
    assert list(far.empty((2.0, 0.0, 0.0), [ahead])) == [False]  # nearer now
    assert list(far.empty((0.0, 0.0, math.pi / 2), [ahead])) == [False]  # turned to the side wall
    assert list(far.empty((0.0, 0.0, 0.0), [ahead])) == [True]  # and back: nothing kept from another place


def test_a_direction_off_the_map_is_empty():
    assert MapView(hall(13.5), POLICY, 12.0).empty((19.5, 0.0, 0.0), [0.01]).all()


def test_a_sector_is_expected_to_answer_only_when_enough_of_it_is_mapped():
    rear = (0.0, 0.0, 0.0)
    assert MapView(hall(11.0), POLICY, 12.0).expected(rear, (8, 9)) == {8, 9}  # the two either side of ahead
    assert MapView(hall(13.5), POLICY, 12.0).expected(rear, (8, 4)) == {8, 4}  # their outer part meets the side walls
    wide = OccupancyGrid(-5.0, -5.0, 0.05, np.zeros((500, 200), dtype=bool))
    assert MapView(wide, POLICY, 12.0).expected(rear, tuple(range(18))) == frozenset()
    post = OccupancyGrid(-5.0, -5.0, 0.05, hall(13.5, post=(8.0, 0.7)).occupied & ~hall(13.5).occupied)
    assert MapView(post, POLICY, 12.0).expected(rear, (9,)) == frozenset()  # one far post: a miss is no wonder


def layer(view):
    grid, perm = configs(v_scan_mps=0.05)
    lay = RealLayer(grid, perm, sensors={"lidar": (POLICY.mount_xy_yaw, True, {"measured": False})}, unloaded=BODY,
                    loaded=BODY, body=BODY, placer=lambda a, b: (0.0, 0.0, 0.0), budget_s=B, overdue_end_s=1.0,
                    scan_period_s=PERIOD, scan_max_age_s=0.35, worker=ManualWorker())
    lay.map_view = view
    return lay


def scan(first_s, silent_deg, value=np.nan, *, shut=(), r=3.0):
    """Returns at ``r`` all round but none within ``silent_deg`` of ahead: ``value`` there, as the truck's scans have it."""
    off = np.abs(BEARING) < silent_deg
    ranges = np.where(off, np.inf, r)
    return RealScan("lidar", first_s, first_s + PERIOD, ANGLES, ranges, ~off, np.zeros(N, bool), np.full(N, np.inf),
                    origin="real", no_return=np.zeros(N, bool), no_return_mode="nr1",
                    no_return_closed=tuple(shut) if np.isinf(value) else (),
                    silent_rad=np.where(off, np.radians(BEARING), np.nan), no_return_limit_m=1.5, shut_sectors=tuple(shut))


def looked(lay, *scans, t_end):
    for s in scans:
        lay.add_scan(s, s.last_s + 0.01)
    ask(lay, t_end)
    lay.worker.step()
    lay.install_ready(t_end + 0.02)
    snap = lay.snapshot
    return snap.state[int((1.0 - snap.origin_x_m) / snap.resolution_m), int((0.02 - snap.origin_y_m) / snap.resolution_m)]


@pytest.mark.parametrize("value", [np.nan, np.inf])
def test_the_way_ahead_is_known_free_where_the_map_is_empty_that_way(value):
    s = scan(1.0, 13.0, value, shut=())
    assert looked(layer(None), s, t_end=1.15) != FREE  # the scan alone
    assert looked(layer(MapView(hall(11.0), POLICY, 12.0)), s, t_end=1.15) != FREE  # a mapped wall that gave nothing
    assert looked(layer(MapView(hall(30.0 - 11.0), POLICY, 12.0)), s, t_end=1.15) == FREE


def test_a_thing_seen_in_an_empty_direction_is_still_an_obstacle():
    lay = layer(MapView(hall(19.0), POLICY, 12.0))
    s = scan(1.0, 13.0)
    at = np.abs(BEARING) < 6.0  # somebody stands a metre ahead
    s = replace(s, ranges_m=np.where(at, 0.8, s.ranges_m), valid=s.valid | at, silent_rad=np.where(at, np.nan, s.silent_rad))
    assert looked(lay, s, t_end=1.15) not in (FREE,)


def test_a_covered_sector_is_named_only_while_it_holds_the_way_and_the_map_has_something_there():
    held = {"branch": "stop_arc", "arc_blocked": "unknown", "arc_cells": None}

    def hold(view, s):
        lay = layer(view)
        looked(lay, s, t_end=1.15)
        snap = lay.snapshot
        cell = int((1.0 - snap.origin_x_m) / snap.resolution_m), int((0.1 - snap.origin_y_m) / snap.resolution_m)
        lay.permission.last_answer = {**held, "arc_cells": [cell]}
        first = lay.shut_hold()
        lay.permission.last_answer = {**held, "arc_cells": [cell], "arc_blocked": "occupied"}
        assert lay.shut_hold() == ()
        lay.permission.last_answer = {**held, "arc_cells": [(cell[0], 0)]}  # far to the right: another sector
        assert lay.shut_hold() == ()
        return first

    covered = scan(1.0, 21.0, shut=(8, 9))
    assert hold(MapView(hall(11.0), POLICY, 12.0), covered) == (9,)
    assert hold(MapView(OccupancyGrid(-5.0, -5.0, 0.05, np.zeros((500, 200), bool)), POLICY, 12.0), covered) == ()
    assert hold(MapView(hall(11.0), POLICY, 12.0), scan(1.0, 5.0)) == ()  # uncovered: returns either side


def test_the_closed_warning_leaves_out_what_the_map_opened():
    s = scan(1.0, 21.0, np.inf, shut=(8, 9))
    lay = layer(MapView(OccupancyGrid(-5.0, -5.0, 0.05, np.zeros((500, 200), bool)), POLICY, 12.0))
    lay.add_scan(s, s.last_s + 0.01)
    assert lay.no_return_state["lidar"]["closed"] == ()
    lay = layer(MapView(hall(11.0), POLICY, 12.0))
    lay.add_scan(s, s.last_s + 0.01)
    assert lay.no_return_state["lidar"]["closed"] == (8, 9)
