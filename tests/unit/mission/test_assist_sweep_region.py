"""Hardware-day item 7, lead decision 2026-12-08 (나): the assisted withdraw's exemption is the area the truck sweeps
backing out, inside the put-down pallet's length -- not the pallet outline plus a margin. The HIL records it is built
on (ws1 wd_hil_bt_181222, wd_m20_bt_183449): with the outline + 0.05 m the pallet's own marks 0.10-0.15 m outside
its side faces held the reverse, with + 0.20 m the shadow beside it (UNKNOWN, x 3.60-3.65) still did."""
import math

import numpy as np
import pytest

from forklift_core.live.real_layer import _exempt_inside
from forklift_core.mission.core import MissionCore
from forklift_core.planning.geometry import Footprint

HULL = Footprint(1.29, 0.17, 0.36)  # the unloaded hull the reverse stop arc walks (pallet_mission default)
REAR = (4.000116093672607, -0.23190047760811333, -1.5727028684048532)  # the press, wd_hil_bt_181222 scene 1
PALLET = (3.99771385269938, -1.4918981876212336)  # the put-down pallet there (depth 0.6)


class Snap:
    resolution_m, origin_x_m, origin_y_m = 0.05, -2.0, -3.5  # the HIL layer grid (S10-A bounds - 1 m)
    state = np.zeros((180, 140), dtype=np.uint8)


def test_the_cells_that_held_the_hil_reverse_are_wholly_inside_the_sweep_region():
    region = MissionCore.assist_sweep_region(REAR, PALLET, 0.6, HULL, 0.03, 0.05)
    inside = _exempt_inside(Snap(), region)
    held = [(i, j) for i in (113, 114) for j in range(43, 47)] + [(124, j) for j in range(41, 47)] \
        + [(125, j) for j in range(42, 47)] + [(112, j) for j in range(39, 44)]  # occupied (0.05), unknown (0.20)
    assert all(inside[i, j] for i, j in held), [c for c in held if not inside[c]]


def test_the_region_is_the_hull_width_and_the_pallet_length_up_to_the_hull_front():
    pad = 0.05 * math.sqrt(2)
    cx, cy, length, width, yaw = MissionCore.assist_sweep_region(REAR, PALLET, 0.6, HULL, 0.03, 0.05)
    assert width == pytest.approx(2 * (0.36 + 0.03 + pad))
    c, s = math.cos(REAR[2]), math.sin(REAR[2])
    u_p = (PALLET[0] - REAR[0]) * c + (PALLET[1] - REAR[1]) * s
    near, far = u_p - 0.3 - pad, min(u_p + 0.3, HULL.front_m) + pad  # the hull front ends inside the pallet here
    assert length == pytest.approx(far - near) and yaw == REAR[2]
    u_c = (cx - REAR[0]) * c + (cy - REAR[1]) * s
    assert u_c == pytest.approx((near + far) / 2)
    assert abs(-(cx - REAR[0]) * s + (cy - REAR[1]) * c) < 1e-9  # on the truck's centre line


def test_nothing_between_the_truck_and_the_pallets_near_face_is_exempt():
    """The sweep outside the pallet's length keeps its stop: something standing between the truck and the pallet."""
    region = MissionCore.assist_sweep_region(REAR, PALLET, 0.6, HULL, 0.03, 0.05)
    inside = _exempt_inside(Snap(), region)
    j_near = int(math.floor((-1.19 + 0.0708 - Snap.origin_y_m) / 0.05)) + 1  # the first cell past the near band
    assert not inside[:, j_near:].any()


def test_forks_already_out_of_the_pallet_need_no_exemption():
    rear = (REAR[0], REAR[1] + 1.0, REAR[2])  # backed 1 m out: the hull front no longer reaches the pallet
    assert MissionCore.assist_sweep_region(rear, PALLET, 0.6, HULL, 0.03, 0.05) is None
