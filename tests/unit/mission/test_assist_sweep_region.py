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


def cell_reach(snap, rear, pallet_xy, depth, hull, margin):
    """Each cell's (reaches the pallet length inside the hull's sweep, wholly outside it) by its corners."""
    x, y, yaw = rear
    c, s = math.cos(yaw), math.sin(yaw)
    u_p = (pallet_xy[0] - x) * c + (pallet_xy[1] - y) * s
    face, end = u_p - depth / 2, min(u_p + depth / 2, hull.front_m)
    hw = hull.half_width_m + margin
    n, m = snap.state.shape
    gx = snap.origin_x_m + np.arange(n + 1) * snap.resolution_m
    gy = snap.origin_y_m + np.arange(m + 1) * snap.resolution_m
    cx, cy = np.meshgrid(gx, gy, indexing="ij")
    u, v = (cx - x) * c + (cy - y) * s, -(cx - x) * s + (cy - y) * c
    corners = lambda a: np.stack([a[:-1, :-1], a[1:, :-1], a[:-1, 1:], a[1:, 1:]])  # noqa: E731
    umin, umax, vmin, vmax = corners(u).min(0), corners(u).max(0), corners(v).min(0), corners(v).max(0)
    tol = 1e-5
    reach = (umax > face + tol) & (umin < end - tol) & (vmax > -hw + tol) & (vmin < hw - tol)
    outside = (umax < face - tol) | (umin > end + tol) | (vmax < -hw - tol) | (vmin > hw + tol)
    return reach, outside


@pytest.mark.parametrize("rear", [REAR, (REAR[0] + 0.02, REAR[1] - 0.01, REAR[2] + 0.4),
                                  (REAR[0], REAR[1] + 0.331, REAR[2])],
                         ids=["hil_press", "turned_grid", "backed_0331"])
def test_the_region_frees_exactly_the_cells_reaching_into_the_pallet_length_inside_the_sweep(rear):
    """Codex item 7 impl r4 P1 / P2-1: a cell reaching into the pallet's length (a face cell straddling it too) inside
    the hull's inflated sweep is freed; one wholly before the near face or past the hull front is not -- an obstacle
    there keeps its stop. Backed 0.331 m the hull front is just out of the face, yet the face cell it still covers
    stays freed (a re-press does not drop it)."""
    region = MissionCore.assist_sweep_region(rear, PALLET, 0.6, HULL, 0.03, 0.05)
    assert region is not None
    inside = _exempt_inside(Snap(), region)
    reach, outside = cell_reach(Snap(), rear, PALLET, 0.6, HULL, 0.03)
    assert reach.any()
    assert not (reach & ~inside).any(), np.argwhere(reach & ~inside)[:5]
    assert not (outside & inside).any(), np.argwhere(outside & inside)[:5]


def test_the_codex_cell_before_the_near_face_beside_the_hull_is_not_freed():
    """Codex item 7 impl r4 P1: the pallet's near face 0.96 m ahead of the rear axle; the cell [0.90, 0.95] m along,
    [0.35, 0.40] m across (the hull's side at 0.36 m) keeps its stop."""
    rear = (0.0, 0.0, 0.0)

    class Grid:
        resolution_m, origin_x_m, origin_y_m = 0.05, -1.0, -1.0
        state = np.zeros((60, 40), dtype=np.uint8)
    region = MissionCore.assist_sweep_region(rear, (1.26, 0.0), 0.6, HULL, 0.03, 0.05)
    inside = _exempt_inside(Grid(), region)
    i, j = int(round((0.90 + 1.0) / 0.05)), int(round((0.35 + 1.0) / 0.05))
    assert not inside[i, j] and inside[i + 1, j]  # [0.95, 1.00] straddles the face: freed
    assert not inside[int(round((1.30 + 1.0) / 0.05)), j]  # past the hull front 1.29 m: not freed


def test_forks_already_out_of_the_pallet_need_no_exemption():
    rear = (REAR[0], REAR[1] + 1.0, REAR[2])  # backed 1 m out: the hull front no longer reaches the pallet
    assert MissionCore.assist_sweep_region(rear, PALLET, 0.6, HULL, 0.03, 0.05) is None
