"""A goal between walls (``Goal.narrow``): the permit goes by the LiDAR's points, not by the marks grown round them
(perception.point_marks, docs/plans/2026-12-27-scaled-aisle-trailer.md)."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest
from test_bridge_scan import World
from test_bridge_scan_fallback import CFG, fix, survey

from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, GridSnapshot
from forklift_core.perception.point_marks import point_marks

SHOWN = replace(CFG, unseen_blocks=False)
# a trailer 1.35 m wide inside, the truck's axis 0.43 m from its left wall and 0.92 m from the other (columns gathered)
LEFT, RIGHT = (-1.0, 3.5, 0.43, 0.6), (-1.0, 3.5, -1.1, -0.92)


def world(boxes, *, narrow, walls=()):
    w = World(boxes)
    w.permit.set_fallback(SHOWN, survey(walls))
    if narrow:
        w.permit.want_points()
    w.step(5)
    w.permit.set_narrow(0.06 if narrow is True else narrow or 0.0)
    w.permit.set_strict(True)
    w.step(35)
    return w


def straight(w, direction=1):
    return w.permit([0.0], direction, 0.1)


@pytest.mark.parametrize("direction", [1, -1])
def test_the_way_beside_a_wall_seven_centimetres_off_is_open_to_a_narrow_goal_alone(direction):
    assert straight(world([LEFT, RIGHT], narrow=False), direction)[0] == 0.0
    assert straight(world([LEFT, RIGHT], narrow=True), direction)[0] >= 0.1


def test_it_goes_on_beside_the_wall():
    w = world([LEFT, RIGHT], narrow=True)
    for _ in range(100):
        w.step(1, speed=0.1)
        assert straight(w)[0] >= 0.1


@pytest.mark.parametrize("box", [(1.4, 1.45, -0.05, 0.05), (1.4, 1.5, 0.33, 0.43), (1.4, 1.5, -0.92, -0.34)])
def test_what_stands_in_the_way_holds_it(box):
    """A post before the forks, one on the near wall reaching 3 cm into the truck's way, one from the far wall."""
    v, why = straight(world([LEFT, RIGHT, box], narrow=True))
    assert v < 0.1 and why == "occupied"


def test_the_next_goal_is_held_as_ever():
    w = world([LEFT, RIGHT], narrow=True)
    w.permit.set_strict(False)
    w.permit.set_narrow(0.0)
    w.permit.set_strict(True)
    w.step(35)
    assert straight(w)[0] == 0.0


def test_the_surveys_wall_that_no_beam_sees_still_holds_it():
    behind = (-0.45, -0.25, -0.3, 0.3)
    w = world([], narrow=True, walls=[behind])
    w.override = lambda a, r: np.where(np.abs(a) > 2.0, np.nan, r)
    w.permit.put_fix(fix(w.permit))
    w.step(40)
    assert straight(w, 1)[0] > 0.0
    v, why = straight(w, -1)
    assert v < 0.1 and why == "occupied" and w.permit.permit_block(why)["map_cells"] > 0


def test_the_surveys_wall_under_another_things_mark_is_not_lost_with_the_mark():
    """Codex 2026-12-27: the mark of a post 20 cm from it lay over the wall, and went where the post's own points are."""
    from forklift_core.survey import permit_fallback as pf

    w = world([], narrow=True, walls=[(-0.45, -0.25, -0.3, 0.3)])
    w.override = lambda a, r: np.where(np.abs(a) > 2.0, np.nan, r)
    w.permit.put_fix(fix(w.permit))
    w.step(40)
    snap, pose, *rest = w.permit._fb_walls
    alone = pf.map_walls(snap, pose, *rest)
    state = snap.state.copy()
    state[alone] = OCCUPIED  # grown over it by something beside it
    under = replace(snap, state=state)
    assert alone.any() and not pf.map_walls(under, pose, *rest).any()
    assert (pf.map_walls(under, pose, *rest, marked=True) >= alone).all()
    w.permit._fb_walls = (under, pose, *rest)
    post = [(snap.origin_x_m + 0.05 * i, snap.origin_y_m + 0.05 * j + 0.25) for i, j in np.argwhere(alone)[-1:]]
    got = point_marks(under, post, pose, pf.map_walls(under, pose, *rest, marked=True))
    assert got.occupied.sum() >= 4 * alone.sum()


def test_a_wall_remembered_where_no_beam_looks_now_is_where_its_points_were():
    """HIL 2026-12-27: the loaded truck stood with the rack's wall in the LiDAR's blind sector, and the wall's marks, 44 cm out of it,
    under the pallet: it never got away. The wall itself, remembered, still ends the way."""
    wall = (1.50, 1.8, -1.0, 1.0)  # 0.08 m beyond a load's front (1.42)
    w = World([LEFT, RIGHT, wall])
    w.permit.set_fallback(SHOWN, survey())
    w.permit.want_points()
    w.step(40)
    w.permit.mask = [(-1.2, 1.2)]  # the truck's own from here on: nothing ahead is looked at
    for narrow in (False, True):
        w.permit.set_strict(False)
        w.permit.set_outline([1.42, 0.17, 0.36])
        w.permit.set_narrow(0.06 if narrow is True else narrow or 0.0)
        w.permit.set_strict(True)
        w.step(200)
        assert straight(w)[0] < 0.1 and (straight(w, -1)[0] >= 0.1) == narrow


def test_a_point_looked_through_for_three_seconds_goes():
    from types import SimpleNamespace

    from forklift_core.perception.point_marks import SeenPoints

    m, a = SeenPoints(0.025), np.linspace(-0.1, 0.1, 81)

    def scan(t, r):
        return SimpleNamespace(stamp_s=t, odom_rear=(0.0, 0.0, 0.0), laser_in_rear=(0.0, 0.0, 0.0), angles_rad=a, ranges_m=np.full(81, r),
                               self_hit=np.zeros(81, bool), limit_m=np.full(81, 10.0))

    m.look(0, scan(0.0, 1.0), 0.15, 5.0)
    near = lambda: int((np.hypot(*m.points().T) < 1.1).sum())  # noqa: E731
    began = near()
    for k in range(1, 30):
        m.look(0, scan(0.1 * k, 1.2), 0.15, 5.0)
    assert near() == began > 0  # the wall 0.2 m behind it is seen, the point is not gone yet
    for k in range(30, 40):
        m.look(0, scan(0.1 * k, 1.2), 0.15, 5.0)
    assert near() == 0 and len(m.points()) > 0
    m.look(1, scan(4.1, np.inf), 0.15, 5.0)
    assert len(m.points()) == 0  # another frame


def test_a_mark_with_no_point_near_it_stays_and_a_grown_one_gives_way():
    state = np.full((200, 200), FREE, dtype=np.uint8)
    state[100:105, 100:110] = OCCUPIED  # x 5.00-5.25, y 5.0-5.5: a wall at x = 5.24 grown towards the truck
    state[60, 60] = OCCUPIED
    snap = GridSnapshot(state, np.zeros(state.shape), 1.0, (0.0, 0.0, 0.0), 0, 1)
    got = point_marks(snap, [(5.24, y) for y in np.arange(5.0, 5.5, 0.01)], (4.0, 4.0, 0.0))
    ij = np.argwhere(got.occupied)
    x, y = got.origin_x_m + (ij[:, 0] + 0.5) * got.resolution_m, got.origin_y_m + (ij[:, 1] + 0.5) * got.resolution_m
    wall = x > 4.5
    assert got.resolution_m == 0.025 and wall.sum() == 20 and np.allclose(x[wall], 5.2375)
    assert np.allclose(sorted(set(x[~wall])), [3.0125, 3.0375]) and (~wall).sum() == 4
    assert snap.occupied.sum() == 51  # the layer's own is as it was
    walls = np.zeros(state.shape, dtype=bool)
    walls[104, 80:110] = True  # the map's wall there, and where no point is
    got = point_marks(snap, [(5.24, y) for y in np.arange(5.0, 5.5, 0.01)], (4.0, 4.0, 0.0), walls)
    ij = np.argwhere(got.occupied)
    x, y = got.origin_x_m + (ij[:, 0] + 0.5) * got.resolution_m, got.origin_y_m + (ij[:, 1] + 0.5) * got.resolution_m
    assert ((x > 4.5) & (y < 4.85)).sum() == 17 * 4 and ((x > 4.5) & (y > 4.85)).sum() == 20


def test_an_ordinary_drive_remembers_no_points():
    """Lead 2026-12-27: its scans cost what they did."""
    w = world([LEFT, RIGHT], narrow=False)
    assert w.permit._points is None
    w.permit.want_points()
    w.step(10)
    assert len(w.permit._points)
    w.permit._points_until = 0  # long after the last narrow goal
    w.step(10)
    assert w.permit._points is None


def held_for(w, s):
    """The truck asked to go on for ``s`` seconds, standing."""
    for _ in range(int(s / 0.1)):
        w.step(5)
        straight(w), straight(w, -1)
        w.permit.note_held(w.host, 0.0, 0.028)


@pytest.mark.parametrize("there", (False, True), ids=("walked on", "still seen"))
def test_a_place_hidden_since_something_stood_there_is_tried_after_ten_seconds(there):
    """Lead 2026-12-27: somebody stood there, and the place cannot be seen again: it held the truck for good."""
    w = world([LEFT, RIGHT, (1.32, 1.37, -0.05, 0.05)], narrow=True)
    assert straight(w)[0] < 0.1
    if not there:
        w.boxes = [LEFT, RIGHT]
        w.permit.mask = [(-0.3, 0.3)]
    held_for(w, 9.0)
    assert straight(w)[0] < 0.1  # not yet
    held_for(w, 2.0)
    assert (straight(w)[0] >= 0.1) == (not there)
    w.permit.set_narrow(0.0)  # an ordinary drive's own memory of the place is as it was
    w.step(5)
    assert straight(w)[0] < 0.1


def test_somebody_who_stood_there_in_sight_for_long_and_is_hidden_then_is_forgotten_too():
    """Codex 2026-12-27: the one try was spent while they were still seen."""
    w = world([LEFT, RIGHT, (1.32, 1.37, -0.05, 0.05)], narrow=True)
    held_for(w, 11.0)
    assert straight(w)[0] < 0.1
    w.boxes = [LEFT, RIGHT]
    w.permit.mask = [(-0.3, 0.3)]
    held_for(w, 21.0)
    assert straight(w)[0] >= 0.1


def test_a_wall_of_the_survey_hidden_so_long_still_holds_it():
    wall = (1.32, 1.8, -0.4, 0.4)
    w = world([LEFT, RIGHT, wall], narrow=True, walls=[wall])
    w.permit.put_fix(fix(w.permit))
    w.permit.mask = [(-0.5, 0.5)]
    held_for(w, 12.0)
    assert straight(w)[0] < 0.1


def test_along_a_trailers_wall_the_truck_goes_on_a_little_nearer_than_in_an_aisle_and_nowhere_else():
    """HIL 2026-12-27: the pallet put in between two walls was held a metre before its place, 0.6 deg off its line."""
    near = (-1.0, 3.5, 0.39, 0.6)

    def goes(wall, narrow, spot, set_out=(0.0, 0.0, 0.0)):
        w = world([wall, RIGHT], narrow=True)
        w.permit.put_fix(fix(w.permit))
        w.permit.set_narrow(narrow, spot)
        w.permit._lines[1] = set_out
        w.step(5)
        return straight(w)[0] >= 0.1

    far = (5.0, 3.0, 1.5)
    assert not goes(near, 0.06, (2.0, 0.0, 0.0)) and goes(near, 0.005, (2.0, 0.0, 0.0), far)
    assert goes(near, 0.005, far) and not goes(near, 0.005, far, far)  # out of where it set out from; on no such line
    assert not goes((-1.0, 3.5, 0.37, 0.6), 0.005, (2.0, 0.0, 0.0))
    w = world([near, RIGHT], narrow=True)
    w.permit.put_fix(fix(w.permit))
    w.permit.set_narrow(0.005, far)
    w.permit._lines[1] = (-3.1, 0.0, 0.0)
    w.permit.put_fix(fix(w.permit, "L2", "refused"))  # Codex 2026-12-27: a look refused where it stands, and planned on from there
    w.step(5)
    assert straight(w)[0] >= 0.1


def test_the_line_is_the_goals_own_and_no_longer_than_a_trailer():
    from forklift_core.planning.spot_turn import along

    line = (2.0, 1.0, math.pi / 2)
    assert along((2.03, -1.5, 1.55), line) and along(line, line)
    assert not along((2.08, -1.5, 1.57), line) and not along((2.0, -1.5, 1.50), line) and along((2.18, -1.5, 1.53), line, True) and not along((2.3, -1.5, 1.53), line, True) and not along((2.0, -2.1, 1.57), line)


def test_a_short_stroke_back_to_a_wall_is_let_go_as_far_as_its_margins_say():
    """Page mock 2026-12-27 (ws1 34240): 15 cm before a wall the arcs' samples, 2 cm apart, left 6 cm of the 9 there were: 0.019 m/s,
    which starts no truck, and the way home stood there to its end. A narrow goal's are 0.5 cm apart; the margins, and an ordinary goal's samples, stay."""
    from forklift_core.safety.teleop_drive import BundlePermit

    w = world([(-0.6, -0.32, -1.5, 1.5)], narrow=True)
    turn = [0.55, 0.65, 0.75]
    v, why = w.permit(turn, -1, 0.15)
    w.permit.bundle = BundlePermit(w.permit.layer.permission.config)
    coarse = w.permit(turn, -1, 0.15)[0]
    assert coarse + 0.015 < v < 0.10 and why == "occupied", (coarse, v)
    w.permit.set_narrow(0.0)
    assert w.permit.bundle.config == w.permit.layer.permission.config and w.permit.bundle.walk_mps == BundlePermit(None).walk_mps
