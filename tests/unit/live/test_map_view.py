"""docs/plans/2026-12-24-far-empty-front.md: a beam without a value in a direction the registered map has nothing in is
cleared as a no-return is, NaN or +inf, and since 2026-12-28 where the map has something farther off than the length it
clears too; the whole way the truck looks into without any return stays closed and is named while the truck stands."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live.map_view import MapView
from forklift_core.live.real_layer import ManualWorker, RealLayer, RealScan
from forklift_core.perception.obstacle_grid import FREE, UNKNOWN, compose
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
    assert looked(layer(MapView(hall(11.0), POLICY, 12.0)), s, t_end=1.15) == FREE  # a mapped wall that gave nothing
    assert looked(layer(MapView(hall(1.6), POLICY, 12.0)), s, t_end=1.15) != FREE  # nearer than a beam clears (1.5 m)
    assert looked(layer(MapView(hall(30.0 - 11.0), POLICY, 12.0)), s, t_end=1.15) == FREE


def test_a_thing_seen_in_an_empty_direction_is_still_an_obstacle():
    lay = layer(MapView(hall(19.0), POLICY, 12.0))
    s = scan(1.0, 13.0)
    at = np.abs(BEARING) < 6.0  # somebody stands a metre ahead
    s = replace(s, ranges_m=np.where(at, 0.8, s.ranges_m), valid=s.valid | at, silent_rad=np.where(at, np.nan, s.silent_rad))
    assert looked(lay, s, t_end=1.15) not in (FREE,)


EMPTY = OccupancyGrid(-5.0, -5.0, 0.05, np.zeros((500, 200), dtype=bool))


def test_a_covered_sector_is_named_on_the_way_driven_where_the_map_has_something():
    def hold(view, s, way=1):
        lay = layer(view)
        looked(lay, s, t_end=1.15)
        return lay.shut_hold(way)

    covered, near = scan(1.0, 41.0, shut=(7, 8, 9, 10)), MapView(hall(11.0), POLICY, 12.0)
    assert hold(near, covered) == (7, 8, 9, 10)
    assert hold(near, covered, way=-1) == ()  # backing out: what is covered is behind the way
    assert hold(MapView(EMPTY, POLICY, 12.0), covered) == ()
    assert hold(near, scan(1.0, 5.0)) == ()  # uncovered: returns either side


@pytest.mark.parametrize("value", [np.nan, np.inf])
def test_two_sectors_that_never_answer_hold_nothing_and_are_still_told(value):
    """The truck, 2026-12-28 (op3): two sectors ahead gave nothing for a whole run, the map had a mark in them and no scan
    of the day anything within 12 m. It stood before their cells for 85 s, 0.22 m short of its goal."""
    lay = layer(MapView(hall(11.0), POLICY, 12.0))
    s = scan(1.0, 21.0, value, shut=(8, 9))
    assert looked(lay, s, t_end=1.15) == FREE and lay.shut_hold() == ()
    if np.isinf(value):  # warned and recorded as before
        assert lay.no_return_state["lidar"]["closed"] == (8, 9)


def test_what_was_seen_in_a_silent_direction_stays_an_obstacle():
    lay = layer(MapView(hall(11.0), POLICY, 12.0))
    s = scan(1.0, 21.0, shut=())
    at = np.abs(BEARING) < 6.0  # seen a metre ahead, and then nothing comes back from there
    seen = replace(s, ranges_m=np.where(at, 0.8, s.ranges_m), valid=s.valid | at, silent_rad=np.where(at, np.nan, s.silent_rad))
    assert looked(lay, seen, scan(1.0 + PERIOD, 21.0, shut=(8, 9)), t_end=1.15 + PERIOD) != FREE


WALL_X, WALL_Y = 1.60, 0.65  # a wall along the truck's left, ending here


def beside_a_wall(*, seen=True, further=None, also=(), on_map=True):
    """A wall on the left that ends 1.4 m ahead of the LiDAR, on the map and (``seen``) in the scan, and nothing past it:
    no return from there to 30 deg right of ahead. ``further``: (x, y) of a thing on the map nothing comes back from;
    ``also``: the middles of more such cells. ``on_map`` False: an empty map."""
    occ = np.zeros((500, 200), dtype=bool)
    i, j = (lambda x: int(round((x + 5.0) / 0.05))), (lambda y: int(round((y + 5.0) / 0.05)))
    occ[i(-2.0):i(WALL_X) + 2, j(WALL_Y):j(WALL_Y) + 2] = True  # drawn 0.10 m past its end: the place is that far off
    if further is not None:
        occ[i(further[0]), j(further[1])] = True
    for x, y in also:
        occ[int((x + 5.0) / 0.05), int((y + 5.0) / 0.05)] = True
    occ &= on_map
    b = np.radians(BEARING)
    with np.errstate(divide="ignore"):
        r = np.where(b > 0.0, WALL_Y / np.sin(np.clip(b, 1e-6, None)), np.inf)
    at_x = 0.2 + r * np.cos(b)
    wall = (b > 0.0) & (at_x <= WALL_X) & (at_x > -2.0)
    off = ~wall & (BEARING > -30.0) & (BEARING < 90.0)
    ranges = np.where(wall, r, 3.0)
    if not seen:
        off |= wall
    s = scan(1.0, 0.0, shut=(8, 9) if seen else (8, 9, 10, 11, 12))
    s = replace(s, ranges_m=np.where(off, np.inf, ranges), valid=~off, no_return_limit_m=2.0,
                silent_rad=np.where(off, b, np.nan))
    return layer(MapView(OccupancyGrid(-5.0, -5.0, 0.05, occ), POLICY, 12.0)), s


def cell(lay, x, y):
    snap = lay.snapshot
    return snap.state[int((x - snap.origin_x_m) / snap.resolution_m), int((y - snap.origin_y_m) / snap.resolution_m)]


def test_the_ground_beside_the_end_of_a_wall_in_sight_is_known_free():
    """docs/plans/2026-12-30-wall-end-beams.md: the map draws the wall a cell or two past its end; the beams just past the
    end were taken for ones the wall kept, and the cells at the fork tips held the truck 25 minutes."""
    lay, s = beside_a_wall()
    looked(lay, s, t_end=1.15)
    assert cell(lay, 1.10, 0.32) == FREE


def test_a_wall_nothing_comes_back_from_still_closes_its_beams():
    lay, s = beside_a_wall(seen=False)
    looked(lay, s, t_end=1.15)
    assert cell(lay, 1.10, 0.32) != FREE


def test_a_thing_past_the_walls_end_nothing_comes_back_from_still_closes_its_beams():
    """20 deg off, 1.8 m from the LiDAR: 0.4 m past the wall's end, and no return near it."""
    lay, s = beside_a_wall(further=(1.85, 0.55))
    looked(lay, s, t_end=1.15)
    assert cell(lay, 1.10, 0.32) != FREE


def mapped(lay, *cells):
    """What the installed snapshot says of the mapped ``cells`` ((x, y) of their middles)."""
    return [cell(lay, x, y) for x, y in cells]


@pytest.mark.parametrize("silent", ["glass", "black"])
def test_a_mapped_thing_joined_to_the_walls_end_nothing_comes_back_from_is_not_cleared(silent):
    """A glass door in the wall's own line, or something black standing at its end, both on the map: neither answers. The
    ground this side of it may be known free, never its own cells or what is past it (lead 2026-12-30)."""
    own = [(WALL_X + 0.025 + 0.05 * k, WALL_Y + 0.025) for k in range(18)] if silent == "glass" else \
        [(WALL_X + 0.075 + 0.05 * k, WALL_Y - 0.025 - 0.05 * m) for k in range(4) for m in range(3)]
    lay, s = beside_a_wall(also=own)
    looked(lay, s, t_end=1.15)
    assert FREE not in mapped(lay, *own)
    assert FREE not in mapped(lay, *((x + 0.15, y + 0.15) for x, y in own))


def test_beams_past_the_walls_end_are_cleared_no_farther_than_the_mapped_thing():
    """A post 10 cm wide wholly within ``END_M`` of the wall's last return, black: the ground this side of it, not it."""
    own = [(WALL_X + 0.025, WALL_Y - 0.075 - 0.05 * m) for m in range(2)]
    lay, s = beside_a_wall(also=own)
    opened, take, _ = lay._open_far(s, (0.0, 0.0, 0.0))  # noqa: SLF001
    on_it = 0
    for x, y in own:
        toward = np.abs(np.radians(BEARING) - math.atan2(y, x - 0.2)) < math.radians(0.6)
        on_it += int((take & toward).sum())
        assert (opened.limit_m[take & toward] < math.hypot(x - 0.2, y) - 0.025).all()
    assert on_it  # the scene does ask it


def test_a_beam_that_only_brushes_past_a_mapped_thing_stays_shut_as_its_degree_does():
    """The map is asked by whole degrees first, then by the beam itself: one the degree says no to and that itself meets
    nothing mapped was cleared 2 m through a glass pane (Codex 2026-12-30)."""
    occ = np.zeros((500, 200), dtype=bool)
    occ[int(6.5 / 0.05), int(5.15 / 0.05):int(5.60 / 0.05)] = True  # a pane at x 1.50, y 0.15 .. 0.60
    view = MapView(OccupancyGrid(-5.0, -5.0, 0.05, occ), POLICY, 12.0)
    ways = np.radians(np.arange(0.0, 8.0, 0.05))
    returns = np.radians([20.0, 21.0]), np.array([3.0, 3.0])
    free = view.beside_seen((0.0, 0.0, 0.0), ways, returns, 2.0)
    assert not free[~view.clear((0.0, 0.0, 0.0), ways, 2.0)].any()


def test_a_leg_beside_the_wall_is_an_obstacle_where_it_answers_and_nothing_more_is_cleared_where_it_does_not():
    """A person's leg, not on the map, by the wall's end. One beam of it that comes back marks it. One that sends nothing back
    is not told from open floor on this side of the mapped wall -- as on any empty part of the map since 2026-12-24."""
    x, y = 1.10, 0.32
    lay, s = beside_a_wall()
    at, r = math.atan2(y, x - 0.2), math.hypot(x - 0.2, y)
    hit = np.abs(np.radians(BEARING) - at) < 0.05 / r
    legged = replace(s, ranges_m=np.where(hit, r, s.ranges_m), valid=s.valid | hit, silent_rad=np.where(hit, np.nan, s.silent_rad))
    looked(lay, legged, t_end=1.15)
    assert cell(lay, x, y) not in (FREE, UNKNOWN)
    before, _ = beside_a_wall(on_map=False)
    looked(before, s, t_end=1.15)
    lay, _ = beside_a_wall()
    looked(lay, s, t_end=1.15)
    assert not ((lay.snapshot.state == FREE) & (before.snapshot.state != FREE)).any()  # no more than without the wall mapped


def test_covered_is_the_whole_way_one_looks_into():
    view = MapView(EMPTY, POLICY, 12.0)
    assert view.covered((7, 8, 9, 10, 13)) == {7, 8, 9, 10} and view.covered((8, 9, 10)) == frozenset()
    assert view.covered((16, 17, 0, 1)) == {16, 17, 0, 1} and view.covered(range(18)) == frozenset(range(18))


def test_which_sectors_are_on_the_way():
    view = MapView(EMPTY, POLICY, 12.0)  # sector 0 begins straight behind, 20 degrees each
    assert view.toward(frozenset(range(18)), 1) == (7, 8, 9, 10)
    assert view.toward(frozenset(range(18)), -1) == (0, 1, 16, 17)
    assert view.toward(frozenset(), 1) == ()


def test_the_cover_is_told_of_the_snapshot_in_use_not_of_a_scan_only_placed():
    """Codex 2026-12-24 P2-5: the next scan sees again, but the permission still judges on the covered one."""
    lay = layer(MapView(hall(11.0), POLICY, 12.0))
    looked(lay, scan(1.0, 41.0, shut=(7, 8, 9, 10)), t_end=1.15)
    s = scan(1.1, 0.0)
    lay.add_scan(s, s.last_s + 0.01)
    lay.place_pending(1.25)
    assert lay.shut_hold() == (7, 8, 9, 10)
    ask(lay, 1.25)
    lay.worker.step()
    lay.install_ready(1.27)
    assert lay.shut_hold() == ()


def test_beams_opened_at_a_place_the_truck_was_not_at_are_dropped():
    """Codex 2026-12-24 P1-1: the correction moves the truck to where the mapped wall is within the reach."""
    lay = layer(MapView(hall(12.5), POLICY, 12.0))
    s = scan(1.0, 13.0)
    assert looked(lay, s, t_end=1.15) == FREE

    def after(dx):
        lay.refresh(1.17, (dx, 0.0, 0.0), 2, current_pose=(dx, 0.0, 0.0), path_ahead=None, loaded=False)
        lay.worker.step()
        lay.install_ready(1.19)
        snap = lay.snapshot
        return snap.state[int((1.0 + dx - snap.origin_x_m) / snap.resolution_m), int((0.02 - snap.origin_y_m) / snap.resolution_m)]

    assert after(0.05) == FREE  # an ordinary correction keeps them
    assert after(1.0) != FREE


REAL_B = 0.2  # config/real/obstacle_layer.yaml


def on_the_trucks_files():
    """The truck's own files, three scans in: nothing answers 60 deg either side of ahead, and the map is empty there."""
    import json
    from pathlib import Path

    import yaml

    from forklift_core.live import real_layer as rl
    from forklift_core.live.real_run import layer_max_age_s
    from forklift_core.perception.obstacle_grid import AgeErrorTable
    from forklift_core.planning.geometry import Footprint
    from forklift_core.sensors import lidar_cfg as lc

    root = Path(__file__).resolve().parents[3]
    files = yaml.safe_load((root / "config/real/obstacle_layer_real.yaml").read_text())
    cfg = lc.run_no_return_policy(
        lc.load_lidar_config(root / "config/real/lidar.yaml"), layer_cfg=files,
        chassis=yaml.safe_load((root / "sim/models/dls08_measured/parameters.yaml").read_text()))
    age = json.loads((root / files["odometry_age"]).read_text())
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    grid, perm = rl.real_layer_configs(files, error_table=table, budget_s=REAL_B, scan_period_s=0.1, state_delay_s=0.045,
                                       v_scan_mps=0.225, kappa_max_inv_m=0.3616,
                                       hall=SimpleNamespace(x_min_m=-3.0, x_max_m=5.0, y_min_m=-3.5, y_max_m=3.5))
    empty, body, load = Footprint(1.29, 0.17, 0.36), Footprint(0.94, 0.17, 0.36), Footprint(1.56, 0.17, 0.40)
    lay = RealLayer(grid, perm, sensors={"lidar": (cfg.no_return.mount_xy_yaw, True, {"measured": False})},
                    unloaded=empty, loaded=load, body=body, placer=lambda a, b: (0.0, 0.0, 0.0), budget_s=REAL_B,
                    overdue_end_s=1.0, scan_period_s=0.1, scan_max_age_s=layer_max_age_s(files),
                    late_maps=True, worker=ManualWorker())
    lay.map_view = MapView(EMPTY, cfg.no_return, 12.0)
    clear = cfg.no_return.clear_m
    for k in range(3):
        s = replace(scan(1.0 + 0.1 * k, 60.0), no_return_limit_m=clear)
        lay.add_scan(s, s.last_s + 0.01)
    return lay


def go(lay, t, correction=(0.0, 0.0, 0.0), version=1, loaded=False):
    """The truck at its odometry's origin, 1 m of way ahead; its pose in the map under ``correction``."""
    way = np.array([compose(correction, (x, 0.0, 0.0)) for x in np.arange(0.0, 1.01, 0.05)])
    pose = compose(correction, (0.0, 0.0, 0.0))
    lay.refresh(t, correction, version, current_pose=pose, path_ahead=way, loaded=loaded, direction=1)
    lay.track(pose, way, 1)
    return pose


def asked(lay, t, pose, loaded=False, cap=0.2):
    return lay.limit(t, current_pose=pose, curvature_inv_m=0.0, direction=1, loaded=loaded, cap_mps=cap)


@pytest.mark.parametrize("loaded", [False, True])
def test_a_truck_starts_where_nothing_ahead_answers(loaded):
    """The truck's own files: the clearing distance covers the stop of a loaded truck too (the 12-22 scans: at 1.5 m an
    empty one started in 51 of 61 stands and a loaded one in none)."""
    lay = on_the_trucks_files()
    pose = go(lay, 1.32, loaded=loaded)
    lay.worker.step()
    lay.install_ready(1.33)
    allowed, why = asked(lay, 1.33, pose, loaded)
    assert allowed >= 0.2, (allowed, why)


def test_a_small_correction_goes_on_with_the_map_in_use_and_keeps_its_distance_to_what_was_seen():
    """The lead 2026-12-24: each SLAM correction stood the truck until the map was drawn anew (139 s of an 836 s round,
    four times as long a wait on the Jetson). The map in use answers instead, asked where the truck was in it."""
    lay = on_the_trucks_files()
    pose = go(lay, 1.32)
    lay.worker.step()
    lay.install_ready(1.33)
    before = asked(lay, 1.34, pose, cap=5.0)
    assert 0.2 < before[0] < 5.0  # what lies past the cleared ground holds it
    shift = (0.08, -0.03, math.radians(1.0))
    pose = go(lay, 1.34, shift, 2)
    assert lay.carried() and not lay.installing() and lay.installing(ignore_correction=False)
    assert lay.carried(shift) and not lay.carried((0.0, 0.0, 0.0))
    got = asked(lay, 1.34, pose, cap=5.0)
    assert got[1] == before[1] and got[0] == pytest.approx(before[0], abs=1e-6)
    # asked in the old map at its new pose it would stand 8 cm further on there, where it is not
    lay._as_installed = lambda p: p  # noqa: SLF001
    assert abs(asked(lay, 1.34, pose, cap=5.0)[0] - before[0]) > 0.01


def test_no_map_is_gone_on_with_past_the_place_its_beams_were_opened_at():
    """Codex 2026-12-24 P1-2: two small corrections, the second within the limit of the map in use but not of the place
    the registered map was asked at: those beams clear nothing any more."""
    lay = on_the_trucks_files()
    go(lay, 1.32, (0.06, 0.0, 0.0))
    lay.worker.step()
    lay.install_ready(1.33)
    pose = go(lay, 1.34, (0.12, 0.0, 0.0), 2)
    assert not lay.carried() and asked(lay, 1.34, pose) == (0.0, "snapshot_installing")


def test_an_older_map_costs_its_age_in_distance_not_a_stand():
    """The lead 2026-12-24: with a map five times as slow the truck stood 109 s of 405 for maps past their 0.20 s. What
    came since the newest scan's first beam is unseen: 0.30 s of it is in the stop already, each 0.1 s more is that much
    longer a stop, up to the limit; a map that comes late is driven on from at once."""
    lay = on_the_trucks_files()
    pose = go(lay, 1.32)
    lay.worker.step()
    lay.install_ready(1.33)
    newest, stop = lay.installed_newest_s(), lay.permission.config.stopping
    assert lay.scan_age_in_stop_s == pytest.approx(0.30) and lay.scan_max_age_s == pytest.approx(0.60)
    young = asked(lay, newest + 0.30, pose, cap=5.0)[0]
    for age in (0.40, 0.50, 0.59):
        old = asked(lay, newest + age, pose, cap=5.0)[0]
        longer = replace(stop, latency_s=stop.latency_s + age - 0.30)
        assert 0.2 < old < young and longer.distance_m(old) == pytest.approx(stop.distance_m(young), abs=1e-6)
    assert lay.permission.config.stopping is stop
    assert asked(lay, newest + 0.61, pose) == (0.0, "scan_stale")
    assert lay.watchdog(newest + 0.61) == "layer_overdue"


def test_the_stop_keeps_the_age_the_maps_have_lately_reached():
    """Codex 2026-12-24 P1: what comes in after the map in use is in no longer stop asked in that map. The next map is as
    late as the last ones were, so the stop holds the largest age of the last 2 s, on a young map too."""
    lay = on_the_trucks_files()
    pose = go(lay, 1.32)
    lay.worker.step()
    lay.install_ready(1.33)
    newest = lay.installed_newest_s()
    old = asked(lay, newest + 0.50, pose, cap=5.0)[0]
    s = replace(scan(1.4, 60.0), no_return_limit_m=2.0)
    lay.add_scan(s, s.last_s + 0.01)
    go(lay, newest + 0.51)
    lay.worker.step()
    lay.install_ready(newest + 0.52)
    fresh = lay.installed_newest_s()
    assert fresh > newest and fresh + 0.33 < newest + 0.55  # a young map now
    assert asked(lay, newest + 0.52, pose, cap=5.0)[0] == pytest.approx(old, abs=0.02)
    lay.AGE_HELD_S = 0.0
    assert asked(lay, newest + 0.52, pose, cap=5.0)[0] > old + 0.05


def test_a_map_past_its_deadline_is_driven_on_from():
    lay = on_the_trucks_files()
    pose = go(lay, 1.32)
    lay.worker.step()  # the map of the scan of 1.20-1.30 s, handed over 0.28 s after its last beam
    lay.install_ready(1.58)
    assert lay.watchdog(1.58) is None
    assert asked(lay, 1.58, pose)[0] > 0.0


def test_the_ways_end_is_no_farther_off_for_an_older_map():
    """What an older map does not show is what stands in the way: the way's own end does not move meanwhile."""
    lay = on_the_trucks_files()
    pose = go(lay, 1.32)
    lay.worker.step()
    lay.install_ready(1.33)
    newest, perm = lay.installed_newest_s(), lay.permission
    path = perm.path_check
    path.reached_end, path.blocked, path.first_unknown_m = True, None, None
    path.verified_m = perm._driven_since_m + 0.05
    kw = dict(current_pose=pose, curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.2, path_end_slack_m=0.02,
              against_path_arc_only=False)
    young, old = (lay.limit(newest + a, **kw)[0] for a in (0.30, 0.55))
    assert 0.0 < young == pytest.approx(old)


def test_the_closed_warning_leaves_out_what_the_map_opened():
    s = scan(1.0, 21.0, np.inf, shut=(8, 9))
    lay = layer(MapView(OccupancyGrid(-5.0, -5.0, 0.05, np.zeros((500, 200), bool)), POLICY, 12.0))
    lay.add_scan(s, s.last_s + 0.01)
    assert lay.no_return_state["lidar"]["closed"] == ()
    lay = layer(MapView(hall(11.0), POLICY, 12.0))
    lay.add_scan(s, s.last_s + 0.01)
    assert lay.no_return_state["lidar"]["closed"] == (8, 9)
