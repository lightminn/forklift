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
    """Each cell's (shares area with the band, wholly apart from it): the band is the pallet's length up to the hull
    front with the margin (at least the near face line) across the hull's width with the margin; the separating-axis test on all four
    axes (the band's two and the grid's two), by corners -- independent of the code under test."""
    x, y, yaw = rear
    c, s = math.cos(yaw), math.sin(yaw)
    u_p = (pallet_xy[0] - x) * c + (pallet_xy[1] - y) * s
    face = u_p - depth / 2
    end = max(u_p + depth / 2, face)
    hw = hull.half_width_m + margin
    bu, bv = np.array([face, end, end, face]), np.array([-hw, -hw, hw, hw])
    bx, by = x + bu * c - bv * s, y + bu * s + bv * c
    n, m = snap.state.shape
    gx = snap.origin_x_m + np.arange(n + 1) * snap.resolution_m
    gy = snap.origin_y_m + np.arange(m + 1) * snap.resolution_m
    cx, cy = np.meshgrid(gx, gy, indexing="ij")
    corners = lambda a: np.stack([a[:-1, :-1], a[1:, :-1], a[:-1, 1:], a[1:, 1:]])  # noqa: E731
    X, Y = corners(cx), corners(cy)
    U, V = (X - x) * c + (Y - y) * s, -(X - x) * s + (Y - y) * c
    tol = 1e-5
    reach = np.ones(X.shape[1:], dtype=bool)
    outside = np.zeros(X.shape[1:], dtype=bool)
    for cell, (lo, hi) in ((U, (face, end)), (V, (-hw, hw)), (X, (bx.min(), bx.max())), (Y, (by.min(), by.max()))):
        reach &= (cell.max(0) > lo + tol) & (cell.min(0) < hi - tol)
        outside |= (cell.max(0) < lo - tol) | (cell.min(0) > hi + tol)
    # lead 2026-12-08: the cells sharing area with the truck's own outline at the press (at most one cell past it),
    # before the near face -- the truck stands there, nothing else can -- but none reaching further than
    # ASSIST_FACE_SPREAD_M before the face (the cap stays a hard bound)
    lo_ = max(face - MissionCore.ASSIST_FACE_SPREAD_M, -hull.rear_m)
    hi_ = min(face, hull.front_m)
    sw = hull.half_width_m
    su, sv = np.array([lo_, hi_, hi_, lo_]), np.array([-sw, -sw, sw, sw])
    sx, sy = x + su * c - sv * s, y + su * s + sv * c
    strip = U.min(0) >= lo_ - tol
    for cell, (lo, hi) in ((U, (lo_, hi_)), (V, (-sw, sw)), (X, (sx.min(), sx.max())), (Y, (sy.min(), sy.max()))):
        strip &= (cell.max(0) > lo + tol) & (cell.min(0) < hi - tol)
    return reach | strip, outside & ~strip


@pytest.mark.parametrize("rear", [REAR, (REAR[0] + 0.02, REAR[1] - 0.01, REAR[2] + 0.4),
                                  (REAR[0] + 0.013, REAR[1] + 0.007, REAR[2] + 0.785398),
                                  (REAR[0], REAR[1] + 0.331, REAR[2])],
                         ids=["hil_press", "turned_grid", "diagonal_grid", "backed_0331"])
def test_the_region_frees_exactly_the_cells_reaching_into_the_pallet_length_inside_the_sweep(rear):
    """Codex item 7 impl r4 P1 / P2-1: a cell reaching into the pallet's length (a face cell straddling it too) inside
    the hull's inflated sweep is freed; one wholly before the near face or past the hull front is not -- an obstacle
    there keeps its stop. Backed 0.331 m the hull front is just out of the face, yet the face cell it still covers
    stays freed (a re-press does not drop it)."""
    c, s = math.cos(rear[2] - REAR[2]), math.sin(rear[2] - REAR[2])  # the pallet turned with the truck
    dx, dy = PALLET[0] - REAR[0], PALLET[1] - REAR[1]
    pallet = (rear[0] + dx * c - dy * s, rear[1] + dx * s + dy * c) if rear[2] != REAR[2] else PALLET
    region = MissionCore.assist_sweep_region(rear, pallet, 0.6, HULL, 0.03, 0.05)
    assert region is not None
    inside = _exempt_inside(Snap(), region)
    reach, outside = cell_reach(Snap(), rear, pallet, 0.6, HULL, 0.03)
    assert reach.any()
    assert not (reach & ~inside).any(), np.argwhere(reach & ~inside)[:5]
    assert not (outside & inside).any(), np.argwhere(outside & inside)[:5]


def test_the_codex_cell_before_the_near_face_beside_the_hull_is_freed_and_one_cell_out_is_not():
    """Codex item 7 impl r4 P1: the pallet's near face 0.96 m ahead of the rear axle; the cell [0.90, 0.95] m along,
    [0.35, 0.40] m across (the hull's side at 0.36 m) kept its stop; the lead's 2026-12-08 decision frees it (the
    truck stands there), one cell further out keeps it."""
    rear = (0.0, 0.0, 0.0)

    class Grid:
        resolution_m, origin_x_m, origin_y_m = 0.05, -1.0, -1.0
        state = np.zeros((60, 40), dtype=np.uint8)
    region = MissionCore.assist_sweep_region(rear, (1.26, 0.0), 0.6, HULL, 0.03, 0.05)
    inside = _exempt_inside(Grid(), region)
    i, j = int(round((0.90 + 1.0) / 0.05)), int(round((0.35 + 1.0) / 0.05))
    # lead 2026-12-08: it shares area with the truck's own outline at the press (the hull's side 0.36 m), so it is the
    # strip's now; one cell further out, [0.40, 0.45] across, is not
    assert inside[i, j] and inside[i + 1, j] and not inside[i, j + 1]  # [0.95, 1.00] straddles the face: freed
    assert inside[int(round((1.50 + 1.0) / 0.05)), j]  # the pallet's whole length: freed up to its far face 1.56 m
    assert not inside[int(round((1.60 + 1.0) / 0.05)), j]  # past it: not freed


def test_the_codex_cell_off_the_bands_corner_on_a_turned_grid_is_not_freed():
    """Codex item 7 impl r5 P1: rear axle (0.005, 0.040, 0.4 rad), near face 0.96 m ahead -- the cell x [1.00, 1.05],
    y [0.00, 0.05] overlaps the band's own two projections yet lies 4.63 mm off its corner: not freed."""
    rear = (0.005, 0.040, 0.4)

    class Grid:
        resolution_m, origin_x_m, origin_y_m = 0.05, -1.0, -1.0
        state = np.zeros((80, 80), dtype=np.uint8)
    pallet = (rear[0] + 1.26 * math.cos(0.4), rear[1] + 1.26 * math.sin(0.4))
    inside = _exempt_inside(Grid(), MissionCore.assist_sweep_region(rear, pallet, 0.6, HULL, 0.03, 0.05))
    reach, outside = cell_reach(Grid(), rear, pallet, 0.6, HULL, 0.03)
    assert outside[40, 20] and not (reach & ~inside).any() and not (outside & inside).any()


def test_forks_already_out_of_the_pallet_need_no_exemption():
    rear = (REAR[0], REAR[1] + 1.0, REAR[2])  # backed 1 m out: the hull front no longer reaches the pallet
    assert MissionCore.assist_sweep_region(rear, PALLET, 0.6, HULL, 0.03, 0.05) is None


def test_the_cores_touch_field_is_the_layers():
    from forklift_core.live.real_layer import EXEMPT_TOUCH

    assert MissionCore.ASSIST_EXEMPT_TOUCH == EXEMPT_TOUCH
    region = MissionCore.assist_sweep_region(REAR, PALLET, 0.6, HULL, 0.03, 0.05)
    assert len(region) == 11 and region[5] == EXEMPT_TOUCH  # the band, then the strip before the near face


def test_the_hil_rows_before_the_face_and_past_the_hull_front_are_freed_and_no_further():
    """HIL 2026-12-08 (ws1 wd_hil_04c4a3f7): backing ~3 cm the reverse stopped on the pallet's own marks spread 4-9 cm
    before its near face, under the truck (y -1.15..-1.10, j=47), and the possible forward creep's arc on the row
    j=37 inside the pallet. Lead: the near face side frees only cells wholly inside the truck's own outline (it
    stands there), at most ASSIST_FACE_SPREAD_M; the far side runs the pallet's whole length, never past it."""
    rear = (3.9997461668027183, -0.2318742978857714, -1.5687486527130177)
    c, s = math.cos(rear[2]), math.sin(rear[2])
    pallet = (rear[0] + 1.26 * c, rear[1] + 1.26 * s)  # near face y -1.19, far face y -1.79
    inside = _exempt_inside(Snap(), MissionCore.assist_sweep_region(rear, pallet, 0.6, HULL, 0.03, 0.05))
    assert all(inside[i, j] for i in range(114, 126) for j in (47, 48, 38, 37))  # 38: the 51db79fd row
    assert not any(inside[i, 49] for i in range(100, 140))  # y -1.05..-1.00 reaches past 0.15 m before the face
    assert not any(inside[i, 33] for i in range(100, 140))  # y -1.85..-1.80 wholly past the far face
    assert not inside[111, 47] and not inside[128, 47]  # before the face, beside the outline (x 3.55, 4.40): not freed


def test_the_hil_b63e83b5_cells_beside_the_outline_are_freed_and_the_cap_still_holds():
    """HIL 2026-12-08 (ws1 wd_hil_b63e83b5): both stories' reverse first stopped on (112, 47)/(112, 48), x 3.60-3.65,
    sharing 1.2 cm with the truck's outline at the press (x 3.638); test 1 later stood on row j=49, 0.14-0.19 m before
    the face. Lead: free the cells touching the outline (at most one cell past it); keep the 0.15 m cap."""
    rear = (4.000116093672607, -0.23190047760811333, -1.5726057422374267)
    pallet = (3.997735065592377 - 0.0, -1.491957538112531)  # the region's band centre there (depth 0.6)
    inside = _exempt_inside(Snap(), MissionCore.assist_sweep_region(rear, pallet, 0.6, HULL, 0.03, 0.05))
    assert inside[112, 47] and inside[112, 48] and inside[127, 47]
    assert not inside[111, 47] and not inside[128, 47]
    assert not any(inside[i, 49] for i in range(100, 140))  # y -1.05..-1.00 reaches past 0.15 m before the face
