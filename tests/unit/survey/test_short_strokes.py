"""survey/short_strokes.py: lined up with the pallet where there is no room for a planned way."""
import math

import numpy as np
import pytest

from forklift_core.planning.geometry import Bounds, Footprint
from forklift_core.survey import pallet_align as pa
from forklift_core.survey import short_strokes as ss

S, K = pa.BUNDLED, 0.252
AISLE = {"back_m": 1.98, **ss.AISLE}
TRAILER = {"back_m": 4.2, "sides": (0.43, 0.92), **ss.BESIDE}


def corners(p, half):
    c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
    return [(p[:, 0] + c * u - s * v, p[:, 1] + s * u + c * v) for u in (S.axle_tip, -0.17) for v in (half, -half)]


@pytest.mark.parametrize("room", (AISLE, TRAILER), ids=("aisle", "trailer"))
@pytest.mark.parametrize("y, deg", [(0.05, 3.5), (0.03, -2.0), (-0.03, 3.0), (-0.05, 0.0), (0.0, 3.0)])
def test_a_few_strokes_leave_the_way_straight_in_its_room(room, y, deg):
    p = (-(0.68 + S.axle_lens), y, math.radians(deg))
    if room is TRAILER and y + abs(math.radians(deg)) * S.axle_tip > 0.07:
        p = (*p[:2], 0.0)
    poses, gears, bends = ss.line_up(p, K, S, **room)
    assert S.way_in_gap(poses[-1]) >= ss.ENOUGH_M > S.way_in_gap(p)
    assert np.count_nonzero(np.diff(gears)) <= 2 and len(poses) == len(gears) == len(bends) and tuple(poses[0]) == pytest.approx(p)
    assert ss.ENDS_M[0] <= S.tip(poses[-1]) <= ss.ENDS_M[1]
    left, right = room.get("sides", (1.5, 1.5))
    for x, v in corners(poses, room["half_m"]):
        assert (x <= 0.0).all() and (x >= -room["back_m"] + room["clear_m"] - 1e-6).all()
        assert (v <= left - room["clear_m"] + 1e-6).all() and (v >= -right + room["clear_m"] - 1e-6).all()
    # it is driven as it is told: each step the length and the turn its curvature and gear make
    on, turn = np.hypot(*np.diff(poses[:, :2], axis=0).T), np.diff(poses[:, 2])
    assert turn == pytest.approx(gears[1:] * on * bends[1:], abs=1e-4)


def test_the_usual_plan_has_no_way_there():
    p = (-(0.68 + S.axle_lens), 0.05, math.radians(3.5))
    assert isinstance(pa.plan_to_stand(p, True, Bounds(-1.98, 0.8, -1.5, 1.5), Footprint(1.29, 0.17, 0.36), 0.3, plan_s=1.0), str)


def test_a_truck_already_nearer_a_wall_than_asked_still_gets_away_from_it():
    p = (-(1.98 - 0.17 - 0.01), 0.03, 0.0)
    poses, _, _ = ss.line_up(p, K, S, **AISLE)
    assert S.way_in_gap(poses[-1]) > S.way_in_gap(p) and (poses[:, 0] >= p[0] - 1e-6).all()


def test_no_room_at_all_is_said():
    assert ss.line_up((-1.40, 0.10, 0.0), K, S, back_m=1.60, **ss.AISLE) == "no_path:strokes"


def test_a_truck_in_line_already_but_too_far_off_goes_nearer():
    """Codex 2026-12-27: with nothing left to gain by it no way was given, and the usual plan has none there."""
    p = (-(0.79 + S.axle_lens), 0.0, 0.0)
    poses, gears, _ = ss.line_up(p, K, S, **AISLE)
    assert S.way_in_gap(poses[-1]) >= ss.ENOUGH_M and ss.ENDS_M[0] <= S.tip(poses[-1]) <= ss.ENDS_M[1] and set(gears) == {1}


def test_what_is_drawn_beside_the_strokes_is_kept_off():
    from forklift_core.planning.geometry import Rectangle

    truck, way = Footprint(1.29, 0.17, 0.36), [(-1.7 + d, 0.0, 0.0) for d in (0.0, 0.1, 0.2)]
    assert pa.keeps_off(way, [], truck) and pa.keeps_off(way, [Rectangle(-0.2, 1.0, 0.4, 0.4, 0.0)], truck)
    assert not pa.keeps_off(way, [Rectangle(-0.1, 0.3, 0.4, 0.4, 0.0)], truck)
