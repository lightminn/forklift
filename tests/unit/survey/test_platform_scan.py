"""survey/platform_scan.py: where the truck stands to see a platform from all sides, and what it keeps off meanwhile."""
import math

import pytest

from forklift_core.perception.platform_map import Part
from forklift_core.survey import platform_scan as ps

BODY = (1.29, 0.17, 0.36)
LENS = 0.959


def board(*unseen, depth=0.9, width=0.8, yaw=0.0, x=3.0, y=0.0):
    return Part(x, y, yaw, depth, width, unseen)


def test_apart_is_the_gap_and_below_nothing_where_they_meet():
    assert ps.apart((3.0, 0.0, 0.0, 1.0, 1.0), (0.0, 0.0, 0.0), BODY) == pytest.approx(3.0 - 0.5 - 1.29)
    assert ps.apart((1.0, 0.0, 0.3, 1.0, 1.0), (0.0, 0.0, 0.0), BODY) < 0


def test_before_anything_is_seen_a_square_round_the_point_but_not_over_the_truck():
    assert ps.first_box((3.0, 0.5), (0.0, 0.0, 0.2), BODY) == (3.0, 0.5, 0.2, 1.2, 1.2)
    near = ps.first_box((1.7, 0.0), (0.0, 0.0, 0.0), BODY)
    assert 0.3 < near[3] < 0.8 and ps.apart(near, (0.0, 0.0, 0.0), BODY) >= ps.BODY_M - 1e-9


def test_more_is_kept_off_past_a_side_nobody_saw():
    (x, y, _, depth, width), = ps.kept_off([board("back")], (0.0, 0.0, 0.0), BODY)
    assert (x, y, depth, width) == pytest.approx((3.4, 0.0, 1.7, 0.8))
    (x, y, _, depth, width), = ps.kept_off([board("left", yaw=math.pi / 2)], (0.0, 0.0, 0.0), BODY)
    assert (x, y, depth, width) == pytest.approx((2.6, 0.0, 0.9, 1.6))  # its left is the map's -x, towards the truck
    box, = ps.kept_off([board("front", x=2.0)], (0.0, 0.0, 0.0), BODY)
    assert ps.apart(box, (0.0, 0.0, 0.0), BODY) >= ps.BODY_M - 1e-9 and box[3] > 0.9


def test_all_seen_nowhere_to_go():
    assert ps.stands([board()], (3.0, 0.0), (0.0, 0.0, 0.0), LENS) == []


def test_the_side_not_seen_is_looked_at_from_beside_or_from_opposite():
    got = ps.stands([board("back", depth=1.6)], (3.0, 0.0), (1.0, 0.0, 0.0), LENS)
    ways = [round(math.degrees(w)) % 360 for (_, w), _ in got]
    assert sorted(ways) == [90, 180, 270] and ways[-1] == 180  # not from the front again: its far end is too far
    for _, (x, y, w) in got:
        lens = x + LENS * math.cos(w), y + LENS * math.sin(w)
        assert 1.0 <= math.dist(lens, (3.0, 0.0)) and abs(math.remainder(math.atan2(-lens[1], 3.0 - lens[0]) - w, 2 * math.pi)) < 1e-6
        assert ps.apart((3.0, 0.0, 0.0, 1.6, 0.8), (x, y, w), BODY) > 0.3
    left = ps.stands([board("back", depth=1.6)], (3.0, 0.0), (1.0, 0.0, 0.0), LENS, tried=[("side", math.pi / 2), ("side", -math.pi / 2)])
    assert [round(math.degrees(abs(w))) for (_, w), _ in left] == [180]
    assert ps.apart((3.4, 0.0, 0.0, 2.4, 0.8), left[0][1], BODY) >= 0.05  # the way there is planned with it 0.8 m longer


def test_the_name_of_a_stand_holds_while_the_platform_grows_or_its_yaw_is_read_a_quarter_round():
    every = ("back", "left", "right", "front")
    for yaw in (0.0, math.radians(45.0)):
        a = ps.stands([board(*every, yaw=yaw)], (3.0, 0.0), (0.0, 0.0, 0.0), LENS)
        assert len(a) == 4
        for k, _ in a:
            assert len(ps.stands([board(*every, yaw=yaw + math.pi / 2 + 0.02)], (3.0, 0.0), (0.0, 0.0, 0.0), LENS, tried=[k])) == 3


def test_with_nothing_seen_yet_the_point_is_looked_at_from_where_the_truck_comes_first():
    got = ps.stands([], (3.0, 3.0), (0.0, 0.0, 0.0), LENS)
    assert got[0][1][2] == pytest.approx(math.pi / 4) and len(got) == 8
    x, y, w = got[0][1]
    assert math.dist((x + LENS * math.cos(w), y + LENS * math.sin(w)), (3.0, 3.0)) == pytest.approx(ps.SPOT_M)
    assert ps.stands([], (3.0, 3.0), (0.0, 0.0, 0.0), LENS, tried=[k for k, _ in got]) == []


def test_the_eight_ways_to_look_at_the_point_are_the_same_from_wherever_the_truck_stands():
    tried, truck, first = [], (0.0, 0.0, 0.0), math.pi / 4
    while got := ps.stands([], (3.0, 3.0), truck, LENS, tried, first):
        tried.append(got[0][0])
        truck = got[0][1]
    assert len({round(math.degrees(w)) % 360 for _, w in tried}) == len(tried) == 8


def test_a_side_the_truck_stands_at_takes_nothing_from_the_others():
    box, = ps.kept_off([board("front", "back", x=2.0)], (0.0, 0.0, 0.0), BODY)
    assert box[0] + box[3] / 2 == pytest.approx(2.0 + 0.45 + ps.UNSEEN_M)


def test_no_stand_where_the_truck_has_looked_from_already():
    """The HIL of 2026-12-30 drove 17 s to a stand 7 mm from the first look."""
    side = [board("left", "right", depth=1.6)]
    (_, first), *more = ps.stands(side, (3.0, 0.0), (1.0, 0.0, 0.0), LENS)
    near = first[0] + 0.05, first[1] - 0.05, first[2] + 0.05
    assert [q for _, q in ps.stands(side, (3.0, 0.0), (1.0, 0.0, 0.0), LENS, looked=[near])] == [q for _, q in more]
    for other in ((first[0] + 0.3, *first[1:]), (*first[:2], first[2] + 0.4)):
        assert len(ps.stands(side, (3.0, 0.0), (1.0, 0.0, 0.0), LENS, looked=[other])) == 1 + len(more)
