"""The real survey's erase check, pure part (docs/plans/2026-12-03-real-survey-map.md 2.3, PR-C3c-1).

The recount is slam_toolbox 2.8.5's Karto occupancy rule redone in Python (Codex C3c rounds 1-3): a beam traces its
cells with Karto's Bresenham (both ends), a valid endpoint adds a pass and a hit, a reading outside the open sensor
interval adds nothing, one at or past the range threshold passes up to the threshold with no hit, and a cell is
occupied when its passes exceed ``min_pass_through`` and its hit ratio exceeds ``occupancy_threshold``."""

from __future__ import annotations

import math

import numpy as np
import pytest

from forklift_core.live import survey_erase as se

RES = 0.05
LASER = se.KartoLaser(range_min=0.2, range_max=12.0, threshold=12.0)


def _grid(w=40, h=20, offset=(0.0, 0.0)):
    return se.KartoGrid(offset=offset, resolution=RES, width=w, height=h)


def _scan(pose, ranges, angle_min=0.0, inc=0.0):
    return se.Scan(pose=pose, ranges=np.asarray(ranges, float), angle_min=angle_min, angle_increment=inc)


@pytest.mark.parametrize("value, expect", [(0.5, 1), (-0.5, -1), (-0.4, 0), (2.5, 3), (-1.5, -2), (1.49, 1)])
def test_karto_round_is_half_away_from_zero(value, expect):
    """Math.h:87 ``Round``: floor(v + 0.5) for v >= 0, ceil(v - 0.5) below -- not floor(v + 0.5) everywhere."""
    assert se.karto_round(value) == expect


def test_world_to_grid_scales_from_the_offset():
    """Karto.h:4421 ``WorldToGrid``: round((x - offset) * (1 / resolution))."""
    g = _grid(offset=(-1.0, 2.0))
    assert se.world_to_grid(g, -1.0, 2.0) == (0, 0)
    assert se.world_to_grid(g, -0.974, 2.026) == (1, 1)  # 0.52 cells
    assert se.world_to_grid(g, -1.024, 1.976) == (0, 0)  # -0.48 cells


@pytest.mark.parametrize("a, b, cells", [
    ((0, 0), (3, 1), [(0, 0), (1, 0), (2, 1), (3, 1)]),
    ((3, 1), (0, 0), [(0, 0), (1, 0), (2, 1), (3, 1)]),  # x0 > x1: swapped, the same cells
    ((0, 0), (1, 3), [(0, 0), (0, 1), (1, 2), (1, 3)]),  # steep
    ((2, 2), (2, 2), [(2, 2)]),
    ((0, 0), (-2, -2), [(-2, -2), (-1, -1), (0, 0)]),
])
def test_trace_line_is_kartos_bresenham_with_both_ends(a, b, cells):
    """Karto.h:4874 ``TraceLine``: steep swap, x0 > x1 swap, error += dy, step when 2 * error >= dx."""
    assert se.trace_line(*a, *b) == cells


def test_a_hit_adds_two_passes_and_one_hit_at_its_end():
    """Karto.h:6202 ``RayTrace``: the trace passes every cell including the end; a valid end adds a pass and a hit."""
    g = _grid()
    c = se.recount(g, [_scan((0.0, 0.0, 0.0), [0.5])], LASER)
    assert c.passes[0, :10].tolist() == [1] * 10 and c.passes[0, 10] == 2 and c.hits[0, 10] == 1
    assert c.hits.sum() == 1 and c.passes[0, 11:].sum() == 0


@pytest.mark.parametrize("passes, hits, expect", [(3, 1, se.OCC), (2, 1, se.UNKNOWN), (2, 2, se.UNKNOWN),
                                                  (10, 1, se.FREE), (11, 2, se.OCC), (0, 0, se.UNKNOWN)])
def test_a_cell_is_occupied_past_min_pass_and_ratio(passes, hits, expect):
    """Karto.h:6244 ``UpdateCell``: passes > min_pass_through, then hits / passes > occupancy_threshold (strict)."""
    c = se.Counts(passes=np.array([[passes]], np.int64), hits=np.array([[hits]], np.int64))
    assert se.occupancy(c, min_pass=2, threshold=0.1)[0, 0] == expect


def test_one_hit_and_one_pass_through_make_an_occupied_cell():
    """Codex C3c round 1 P2: one hit (pass 2, hit 1) is unknown; a second beam passing through: pass 3, occupied."""
    g = _grid()
    hit = _scan((0.0, 0.0, 0.0), [0.5])
    through = _scan((0.0, 0.0, 0.0), [1.0])
    assert se.occupancy(se.recount(g, [hit], LASER), 2, 0.1)[0, 10] == se.UNKNOWN
    assert se.occupancy(se.recount(g, [hit, through], LASER), 2, 0.1)[0, 10] == se.OCC


@pytest.mark.parametrize("r", [float("nan"), 0.2, 0.1, 12.0, 13.0])
def test_a_reading_outside_the_open_sensor_interval_adds_nothing(r):
    """Karto.h:6170: ``r <= range_min || r >= range_max || isnan(r)`` is skipped before the threshold clip."""
    c = se.recount(_grid(), [_scan((0.0, 0.0, 0.0), [r])], LASER)
    assert c.passes.sum() == 0 and c.hits.sum() == 0


def test_a_reading_at_range_max_adds_no_pass_even_when_the_threshold_is_range_max():
    laser = se.KartoLaser(range_min=0.2, range_max=1.0, threshold=1.0)
    c = se.recount(_grid(), [_scan((0.0, 0.0, 0.0), [1.0])], laser)
    assert c.passes.sum() == 0


def test_a_reading_at_or_past_the_threshold_passes_up_to_it_with_no_hit():
    """Karto.h:6175: clipped to the threshold along the beam; the end is not valid (no hit, no extra pass)."""
    laser = se.KartoLaser(range_min=0.2, range_max=12.0, threshold=0.5)
    for r in (0.5, 0.8):
        c = se.recount(_grid(), [_scan((0.0, 0.0, 0.0), [r])], laser)
        assert c.passes[0, :11].tolist() == [1] * 11 and c.passes[0, 11:].sum() == 0 and c.hits.sum() == 0


def test_a_reading_just_under_the_threshold_is_a_hit_only_past_the_tolerance():
    """Karto.h:6167: valid when ``r < threshold - KT_TOLERANCE`` (Math.h:41, 1e-6); between the two it traces to r."""
    laser = se.KartoLaser(range_min=0.2, range_max=12.0, threshold=0.5)
    near = se.recount(_grid(), [_scan((0.0, 0.0, 0.0), [0.5 - 5e-7])], laser)
    assert near.hits.sum() == 0 and near.passes[0, 10] == 1
    far = se.recount(_grid(), [_scan((0.0, 0.0, 0.0), [0.5 - 2e-6])], laser)
    assert far.hits[0, 10] == 1 and far.passes[0, 10] == 2


def test_a_ray_leaving_the_grid_traces_its_unclamped_line():
    """Codex C3c round 2 P2: the endpoint is not clamped into the grid (``karto_cells`` would put it in cell 0); the
    cells inside are those of the full line, and the end outside adds no hit."""
    g = _grid(w=10, h=10)
    pose = (0.2, 0.2, math.atan2(1.0, 3.0))
    r = math.hypot(3.0, 1.0) * 0.5  # end at (1.7, 0.7) -> cell (34, 14), outside
    c = se.recount(g, [_scan(pose, [r])], LASER)
    x0, y0 = se.world_to_grid(g, 0.2, 0.2)
    x1, y1 = se.world_to_grid(g, 0.2 + r * math.cos(pose[2]), 0.2 + r * math.sin(pose[2]))
    inside = [(x, y) for x, y in se.trace_line(x0, y0, x1, y1) if 0 <= x < 10 and 0 <= y < 10]
    expect = np.zeros((10, 10), np.int64)
    for x, y in inside:
        expect[y, x] += 1
    assert (c.passes == expect).all() and c.hits.sum() == 0


def test_beam_angles_are_heading_plus_angle_min_plus_index_times_increment():
    """Karto.h:5663: angle = heading + minimumAngle + beamNum * angularResolution."""
    g = _grid(w=40, h=40, offset=(-1.0, -1.0))
    c = se.recount(g, [_scan((0.0, 0.0, math.pi / 2), [0.5, 0.5], angle_min=-math.pi / 2, inc=math.pi / 2)], LASER)
    assert c.hits[20, 30] == 1  # beam 0: heading 0 -> (0.5, 0)
    assert c.hits[30, 20] == 1  # beam 1: heading pi/2 -> (0, 0.5)
    assert c.hits.sum() == 2


def test_counts_add_across_scans_and_rows_are_y():
    g = _grid()
    scans = [_scan((0.0, 0.0, 0.0), [0.5]), _scan((0.0, 0.0, 0.0), [0.5]), _scan((0.0, 0.25, 0.0), [0.5])]
    c = se.recount(g, scans, LASER)
    assert c.hits[0, 10] == 2 and c.passes[0, 10] == 4 and c.hits[5, 10] == 1


# --- the site lattice, components and the checks on it (plan 2.3-0/1/3/4/6) -----------------------------------------
ZONE = (0.0, 2.0, 0.0, 2.0)  # x_min, x_max, y_min, y_max
LAT = se.Lattice.covering(RES, -1.0, 3.0, -1.0, 3.0)
SHORT = se.KartoLaser(range_min=0.2, range_max=12.0, threshold=1.0)


def _cells(lat, xy):
    """A bool array with the lattice cells of the site points ``xy`` set."""
    out = np.zeros((lat.height, lat.width), bool)
    for x, y in xy:
        out[lat.index(x, y)] = True
    return out


def _blob(cx, cy, n):
    """An n x n square of cells starting at (cx, cy)."""
    return [(cx + i * RES, cy + j * RES) for i in range(n) for j in range(n)]


def _occ(cells_bool):
    return np.where(cells_bool, se.OCC, se.FREE).astype(np.int8)


def _at(lat, cells):
    return [tuple(round(v, 6) for v in lat.centre(r, c)) for r, c in cells]


def test_the_lattice_is_anchored_at_the_site_origin():
    """Codex C3c round 1 D4: cell (i, j) is centred on (i * res, j * res); its Karto grid has that offset."""
    assert LAT.index(0.0, 0.0) == (-LAT.j0, -LAT.i0)
    row, col = LAT.index(0.51, -0.24)
    assert LAT.centre(row, col) == pytest.approx((0.5, -0.25))
    g = LAT.karto_grid()
    assert g.offset == (0.0, 0.0) and g.cell0 == pytest.approx((LAT.i0 * RES, LAT.j0 * RES))
    assert (g.width, g.height) == (LAT.width, LAT.height)
    assert LAT.covers(-1.0, -1.0) and LAT.covers(3.0, 3.0) and not LAT.covers(3.5, 0.0)


def test_a_grid_with_another_origin_goes_onto_the_lattice_by_cell_centre_and_outside_is_unknown():
    g = se.KartoGrid(offset=(0.012, 0.512), resolution=RES, width=3, height=2)
    values = np.array([[se.OCC, se.FREE, se.UNKNOWN], [se.FREE, se.OCC, se.FREE]], np.int8)
    lat = se.on_lattice(values, g, LAT)
    assert lat[LAT.index(0.0, 0.5)] == se.OCC and lat[LAT.index(0.05, 0.55)] == se.OCC
    assert lat[LAT.index(0.10, 0.5)] == se.UNKNOWN and lat[LAT.index(0.10, 0.55)] == se.FREE
    assert (lat != se.UNKNOWN).sum() == 5  # every other lattice cell is outside the grid
    with pytest.raises(ValueError):
        se.on_lattice(values, se.KartoGrid(offset=(0.0, 0.0), resolution=0.1, width=3, height=2), LAT)


def test_zone_cells_are_centres_inside_and_touching_cells_are_squares_meeting_it():
    inside, touch = se.zone_cells(LAT, ZONE), se.touching_zone(LAT, ZONE)
    assert inside[LAT.index(0.0, 0.0)] and inside[LAT.index(2.0, 2.0)] and not inside[LAT.index(-0.05, 1.0)]
    assert touch[LAT.index(0.0, 1.0)] and not touch[LAT.index(-0.05, 1.0)]  # its square ends at -0.025
    assert se.rect_touches_zone((-1.0, 0.0, 0.5, 0.6), ZONE)  # closed: sharing the edge x = 0 touches
    assert not se.rect_touches_zone((-1.0, -0.01, 0.5, 0.6), ZONE)


def test_components_are_eight_connected_and_their_diameter_is_the_farthest_centres_plus_a_cell():
    occ = _cells(LAT, [(-0.5, -0.5), (-0.45, -0.45), (-0.4, -0.4), (1.0, 1.0)])
    comps = se.components(occ)
    assert sorted(len(c) for c in comps) == [1, 3]
    assert se.diameter_m(max(comps, key=len), RES) == pytest.approx(math.hypot(0.1, 0.1) + RES)
    assert se.diameter_m(min(comps, key=len), RES) == pytest.approx(RES)
    ring = _cells(LAT, [(x, y) for x, y in _blob(0.5, 0.5, 5) if not (0.55 <= x <= 0.65 and 0.55 <= y <= 0.65)])
    assert len(se.components(ring)) == 1 and se.diameter_m(se.components(ring)[0], RES) == pytest.approx(
        math.hypot(0.2, 0.2) + RES)


def _counts_on(cells_bool, passes, hits):
    return se.Counts(passes=np.where(cells_bool, passes, 0).astype(np.int64),
                     hits=np.where(cells_bool, hits, 0).astype(np.int64))


@pytest.mark.parametrize("n, passes, hits, where, expect", [
    (6, 12, 2, (-0.6, 0.5), True),     # 0.3 m person outside the zone, seen through often
    (6, 12, 3, (-0.6, 0.5), False),    # hit ratio 0.25 > 0.2
    (6, 9, 1, (-0.6, 0.5), False),     # fewer than 10 passes
    (6, 12, 2, (1.0, 1.0), False),     # inside the zone: never erased
    (2, 12, 2, (-0.6, 0.5), False),    # 0.10 m: below person size
    (18, 12, 2, (-0.95, -0.95), False),  # 0.9 m wide: above person size
])
def test_auto_candidates_are_person_sized_outside_the_zone_and_often_passed(n, passes, hits, where, expect):
    """Plan 2.3-1: occupied in the first map, passes >= 10, hits / passes <= 0.2, components 0.2-0.8 m, outside."""
    blob = _cells(LAT, _blob(*where, n))
    found = se.auto_candidates(_occ(blob), _counts_on(blob, passes, hits), se.zone_cells(LAT, ZONE), RES)
    assert bool(found) is expect
    if expect:
        assert len(found) == 1 and len(found[0]) == n * n


def test_a_dilated_mask_touching_the_zone_is_reported_cell_by_cell():
    """Codex C3c round 2 P2-3: nothing is dropped silently -- the touching cells are named."""
    near = _cells(LAT, _blob(-0.35, 0.5, 6))  # ends at x = -0.10: dilated to -0.05, whose square ends at -0.025
    assert se.mask_touching_zone(se.dilate(near), LAT, ZONE).size == 0
    nearer = _cells(LAT, _blob(-0.30, 0.5, 6))  # ends at -0.05: dilated to 0.0, on the zone's closed edge
    touch = se.mask_touching_zone(se.dilate(nearer), LAT, ZONE)
    assert len(touch) == 8 and all(x == 0.0 for x, _ in _at(LAT, touch))


def test_a_rectangle_takes_every_cell_whose_square_meets_it():
    cells = np.nonzero(se.rect_cells(LAT, (-0.5, -0.4, 0.5, 0.53)))
    pts = _at(LAT, zip(*cells))
    assert sorted({x for x, _ in pts}) == [-0.5, -0.45, -0.4] and sorted({y for _, y in pts}) == [0.5, 0.55]


def _walls():
    zone = se.zone_cells(LAT, ZONE)
    ref = _cells(LAT, [(i * RES, y) for i in range(41) for y in (0.5, 1.0, 1.5)])
    return zone, ref & zone


def test_zone_metrics_count_wall_loss_cell_for_cell_against_the_reference():
    """Plan 2.3-4 / Codex C3c round 1 P2-4: over the reference's zone-occupied cells (123 here, 2 % = 2.46)."""
    zone, ref = _walls()
    final = np.where(zone, se.FREE, se.UNKNOWN).astype(np.int8)
    final[ref] = se.OCC
    m = se.zone_metrics(ref, zone, final, np.zeros_like(ref), zone)
    assert m["reasons"] == [] and m["zone_wall_lost"] == 0 and m["zone_occupied_ref"] == 123
    for cleared, fails in ((2, False), (3, True)):
        f = final.copy()
        for i in range(cleared):
            f[LAT.index(i * RES, 0.5)] = se.FREE
        m = se.zone_metrics(ref, zone, f, np.zeros_like(ref), zone)
        assert m["zone_wall_lost"] == cleared and ("zone_wall_lost" in m["reasons"]) is fails


def test_one_of_two_adjacent_wall_rows_gone_is_wall_loss():
    """Codex C3c-1 code round 1 P2: with a cell of slack the remaining row held the vanished one (0 lost)."""
    zone = se.zone_cells(LAT, ZONE)
    ref = _cells(LAT, [(i * RES, y) for i in range(41) for y in (1.0, 1.05)]) & zone
    final = np.where(zone, se.FREE, se.UNKNOWN).astype(np.int8)
    final[_cells(LAT, [(i * RES, 1.0) for i in range(41)]) & zone] = se.OCC
    final[_cells(LAT, [(i * RES, 1.05) for i in range(41)]) & zone] = se.UNKNOWN
    m = se.zone_metrics(ref, zone, final, np.zeros_like(ref), zone)
    assert m["zone_wall_lost"] == 41 and m["zone_unknown_new"] == 41
    assert m["reasons"] == ["zone_wall_lost", "zone_unknown_new"]


def test_the_first_map_is_carried_by_the_fit_with_its_rotation():
    """Codex C3c-1 code round 1 P2: the first map is in its own frame; F = (x, y, yaw) site <- first moves each cell
    centre (rotation included) onto the lattice; occupied wins over free over unknown where cells land together."""
    g = se.KartoGrid(offset=(0.0, 0.0), resolution=RES, width=4, height=1)
    values = np.array([[se.FREE, se.FREE, se.UNKNOWN, se.OCC]], np.int8)
    out = se.carry(values, g, (1.0, 1.0, math.pi / 2), LAT)  # x along the first map -> +y on the site
    assert out[LAT.index(1.0, 1.0)] == se.FREE and out[LAT.index(1.0, 1.10)] == se.UNKNOWN
    assert out[LAT.index(1.0, 1.15)] == se.OCC and (out != se.UNKNOWN).sum() == 3
    same = se.carry(values, g, (0.0, 0.0, 0.0), LAT)
    assert (same == se.on_lattice(values, g, LAT)).all()
    half = se.KartoGrid(offset=(0.075, 0.0), resolution=RES, width=2, height=1)  # Codex C3c-1 code round 2 P2
    occ2 = np.array([[se.OCC, se.OCC]], np.int8)
    assert (se.carry(occ2, half, (0.0, 0.0, 0.0), LAT) == se.on_lattice(occ2, half, LAT)).all()
    moved = se.carry(occ2, half, (0.1, 0.0, 0.0), LAT)
    assert (moved == se.on_lattice(occ2, se.KartoGrid((0.175, 0.0), RES, 2, 1), LAT)).all()
    assert se.zone_metrics(se.occupied(se.carry(occ2, half, (0.0, 0.0, 0.0), LAT)), LAT.empty(),
                           se.on_lattice(occ2, half, LAT), LAT.empty(), np.ones_like(LAT.empty()))["reasons"] == []
    two = se.KartoGrid(offset=(0.0, 0.0), resolution=RES, width=2, height=1)
    squeezed = se.carry(np.array([[se.FREE, se.OCC]], np.int8), two, (0.0, 0.0, math.radians(30)), LAT)
    assert (squeezed == se.OCC).sum() == 1  # one cell each, none lost to the snap here


def test_zone_metrics_count_new_unknown_over_known_reference_cells():
    zone, ref = _walls()
    f = np.where(zone, se.FREE, se.UNKNOWN).astype(np.int8)
    f[ref] = se.OCC
    for i in range(6):
        f[:, LAT.index(i * RES, 0.0)[1]] = se.UNKNOWN  # x 0 .. 0.25 unknown over the whole zone height
    m = se.zone_metrics(ref, zone, f, np.zeros_like(ref), zone)
    assert m["zone_unknown_new"] == 6 * 41 and m["zone_wall_lost"] == 18
    assert m["reasons"] == ["zone_wall_lost", "zone_unknown_new"]


def test_zone_metrics_run_with_an_empty_mask_and_a_residual_is_any_masked_cell_still_occupied():
    zone = se.zone_cells(LAT, ZONE)
    mask = _cells(LAT, _blob(-0.6, 0.5, 4))
    final = np.where(zone, se.FREE, se.UNKNOWN).astype(np.int8)
    final[LAT.index(-0.55, 0.55)] = se.OCC
    m = se.zone_metrics(np.zeros_like(zone), zone, final, mask, zone)
    assert m["mask_residual"] == 1 and m["reasons"] == ["mask_residual"]
    m = se.zone_metrics(np.zeros_like(zone), zone, final, np.zeros_like(mask), zone)
    assert m["reasons"] == [] and m["mask_residual"] == 0


def test_a_mask_outside_the_zone_that_takes_a_pass_from_a_zone_cell_is_zone_occupancy_lost():
    """Plan 2.3-4 (Codex 8/9th round P2): a zone cell hit once and passed by two more beams (pass 4) is occupied; one
    passing beam masked (pass 3) keeps it; two (pass 2) make it unknown -- the same cell, the same poses."""
    g, zone = LAT.karto_grid(), se.zone_cells(LAT, ZONE)
    hit = _scan((0.0, 1.0, 0.0), [0.5])  # ends in the zone cell (0.5, 1.0)
    through = _scan((0.0, 1.0, 0.0), [1.5])  # past the 1.0 m threshold: passes, no hit
    gone = se.with_nan(through, [0])
    cover = np.ones_like(zone)
    before = se.recount(g, [hit, through, through], SHORT)
    assert se.occupancy(before, 2, 0.1)[LAT.index(0.5, 1.0)] == se.OCC
    assert se.zone_occupancy_lost(before, se.recount(g, [hit, through, gone], SHORT), zone, 2, 0.1, cover).size == 0
    lost = se.zone_occupancy_lost(before, se.recount(g, [hit, gone, gone], SHORT), zone, 2, 0.1, cover)
    assert _at(LAT, lost) == [(0.5, 1.0)]


def test_the_fixed_pose_recount_keeps_the_final_grids_cell_boundaries():
    """Codex C3c-1 code round 2 P2: with the final grid's y origin at 0.012 m, a hit beam at y = 0.024 and a passing
    beam at y = 0.026 are one Karto row; masking the passing beam takes the cell from pass 3 to pass 2. On the
    site-origin lattice the two beams fall in different rows and the loss is not seen."""
    final = se.KartoGrid(offset=(0.0, 0.012), resolution=RES, width=30, height=10)
    hit, through = _scan((0.0, 0.024, 0.0), [0.5]), _scan((0.0, 0.026, 0.0), [1.5])
    gone = se.with_nan(through, [0])
    lat = se.Lattice.around(final, ZONE)
    assert lat.phase == (0.0, 0.012) and lat.covers(*ZONE[::2]) and lat.covers(ZONE[1], ZONE[3])
    g, zone, cover = lat.karto_grid(), se.zone_cells(lat, ZONE), se.grid_cover(final, lat)
    lost = se.zone_occupancy_lost(se.recount(g, [hit, through], SHORT), se.recount(g, [hit, gone], SHORT), zone, 2,
                                  0.1, cover)
    assert _at(lat, lost) == [(0.5, 0.012)]
    site = LAT.karto_grid()  # the same scans on the site-origin lattice: no loss to see
    assert se.zone_occupancy_lost(se.recount(site, [hit, through], SHORT), se.recount(site, [hit, gone], SHORT),
                                  se.zone_cells(LAT, ZONE), 2, 0.1, np.ones_like(LAT.empty())).size == 0


@pytest.mark.parametrize("phase", [(0.0, 0.075), (0.012, -0.0375), (-0.3, 0.6)])
def test_a_widened_lattice_rounds_where_the_final_grid_rounds(phase):
    """Codex C3c-1 code round 3 P2: at a 0.075 m origin, y = 0.700 is 12.5 cells -- Karto rounds it from its own
    origin; a lattice widened below must not round it again from a moved origin. Every point, half-cell ones too,
    lands in the final grid's cell less the widening."""
    final = se.KartoGrid(offset=phase, resolution=RES, width=20, height=20)
    lat = se.Lattice.around(final, ZONE)
    wide = lat.karto_grid()
    assert lat.i0 < 0 or lat.j0 < 0  # widened
    for k in range(-60, 60):
        x, y = phase[0] + k * RES / 2, phase[1] + 0.7 - phase[1] + k * RES / 4
        fx, fy = se.world_to_grid(final, x, y)
        assert se.world_to_grid(wide, x, y) == (fx - lat.i0, fy - lat.j0), (x, y)
    assert wide.cell0 == pytest.approx(lat.centre(0, 0))
    hit, through = _scan((0.0, 0.70, 0.0), [0.5]), _scan((0.0, 0.70, 0.0), [1.5])
    a = se.recount(final, [hit, through], SHORT)
    b = se.recount(wide, [hit, through], SHORT)
    assert (b.passes[-lat.j0:-lat.j0 + 20, -lat.i0:-lat.i0 + 20] == a.passes).all()


def test_a_zone_cell_outside_the_shrunk_final_grid_is_lost():
    """Plan 2.3-4 (Codex 10th round P2, C3c-1 code round 1 P2): the mask took the outer endpoints, Karto's final grid
    ends short of a zone cell the masked recount still finds occupied -- on the final side it is not occupied."""
    g, zone = LAT.karto_grid(), se.zone_cells(LAT, ZONE)
    hits = [_scan((0.0, 1.0, 0.0), [0.94])] * 3  # pass 6, hit 3 at (0.95, 1.0)
    final = se.KartoGrid(offset=(0.0, 0.5), resolution=RES, width=18, height=20)  # x 0 .. 0.85: ends short
    cover = se.grid_cover(final, LAT)
    assert cover[LAT.index(0.85, 1.0)] and not cover[LAT.index(0.90, 1.0)]
    before = se.recount(g, hits, LASER)
    lost = se.zone_occupancy_lost(before, before, zone, 2, 0.1, cover)
    assert _at(LAT, lost) == [(0.95, 1.0)]


def test_with_nan_sets_exactly_the_given_beams_on_a_copy():
    s = _scan((0.0, 0.0, 0.0), [1.0, 2.0, 3.0], inc=0.1)
    out = se.with_nan(s, [0, 2])
    assert np.isnan(out.ranges[[0, 2]]).all() and out.ranges[1] == 2.0 and s.ranges[0] == 1.0


def test_matching_covers_shifts_but_not_two_cells_merged_into_one():
    """Plan 2.3-4 (Codex 11th round P2): one-to-one within one cell; excluded cells need no cover."""
    a, b = (1.0, 1.0), (1.05, 1.0)
    ref = _cells(LAT, [a, b])
    assert se.match_cover(ref, _cells(LAT, [(1.0, 1.05), (1.05, 1.05)]), LAT).size == 0
    assert len(se.match_cover(ref, _cells(LAT, [(1.05, 1.05)]), LAT)) == 1
    assert se.match_cover(ref, _cells(LAT, [(1.05, 1.05)]), LAT, exclude=_cells(LAT, [a])).size == 0
    assert len(se.match_cover(ref, _cells(LAT, [(1.15, 1.0)]), LAT)) == 2  # two cells away holds nothing


def _kuhn_unmatched(ref, final):
    """TEST ONLY: plain augmenting-path matching on the same one-cell graph."""
    left = [tuple(p) for p in np.argwhere(ref)]
    fin = {tuple(p) for p in np.argwhere(final)}
    adj = [[(r + dr, c + dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if (r + dr, c + dc) in fin] for r, c in left]
    owner: dict = {}

    def try_(u, seen):
        for v in adj[u]:
            if v not in seen:
                seen.add(v)
                if v not in owner or try_(owner[v], seen):
                    owner[v] = u
                    return True
        return False

    return len(left) - sum(try_(u, set()) for u in range(len(left)))


@pytest.mark.parametrize("seed", range(20))
def test_hopcroft_karp_finds_a_maximum_matching(seed):
    rng = np.random.default_rng(seed)
    lat = se.Lattice(RES, 0, 0, 12, 12)
    ref, final = rng.random((12, 12)) < 0.4, rng.random((12, 12)) < 0.3
    assert len(se.match_cover(ref, final, lat)) == _kuhn_unmatched(ref, final)


def test_matching_keeps_a_fixed_objects_cells_to_its_own_footprint():
    """Plan 2.3-6 (Codex 12th round P2): a footprint cell pairs only with a cell of the same footprint, both ways."""
    post = se.FixedObjectFootprint("p1", (0.96, 1.0), 0.0)  # radius 0.05: (0.95, 1.0) and (1.0, 1.0), not (1.05, 1.0)
    inside, beside, also = _cells(LAT, [(1.0, 1.0)]), _cells(LAT, [(1.05, 1.0)]), _cells(LAT, [(0.95, 1.0)])
    assert se.match_cover(inside, beside, LAT).size == 0
    assert len(se.match_cover(inside, beside, LAT, objects=[post])) == 1
    assert len(se.match_cover(beside, inside, LAT, objects=[post])) == 1
    assert se.match_cover(inside, also, LAT, objects=[post]).size == 0


def test_a_person_sized_island_in_the_zone_is_suspected_unless_one_fixed_object_covers_it():
    """Plan 2.3-4 (Codex C3c round 1 P2-5): one fixed object must hold every cell centre of the blob."""
    blob, zone = _cells(LAT, _blob(1.0, 1.0, 6)), se.zone_cells(LAT, ZONE)  # 0.30 m
    s = se.suspects(_occ(blob), zone, LAT, [])
    assert len(s) == 1 and s[0]["exempt"] is None and s[0]["diameter_m"] == pytest.approx(math.hypot(.25, .25) + RES)
    assert s[0]["centre"] == pytest.approx([1.125, 1.125]) and len(s[0]["cells"]) == 36
    assert se.suspects(_occ(blob), zone, LAT, [se.FixedObjectFootprint("post", (1.125, 1.125), 0.40)])[0][
        "exempt"] == "post"
    halves = [se.FixedObjectFootprint("a", (1.05, 1.125), 0.30), se.FixedObjectFootprint("b", (1.20, 1.125), 0.30)]
    assert se.suspects(_occ(blob), zone, LAT, halves)[0]["exempt"] is None  # every cell in one, none holds all


def test_a_blob_is_judged_whole_across_the_zone_edge():
    zone = se.zone_cells(LAT, ZONE)
    assert len(se.suspects(_occ(_cells(LAT, _blob(-0.15, 1.0, 8))), zone, LAT, [])) == 1  # 0.4 m, half outside
    wall_end = _cells(LAT, [(-0.95 + i * RES, 1.0) for i in range(24)])  # 1.2 m long, 0.25 m of it in the zone
    assert se.suspects(_occ(wall_end), zone, LAT, []) == []
    assert se.suspects(_occ(_cells(LAT, _blob(-0.6, 1.0, 6))), zone, LAT, []) == []  # outside the zone


def test_the_supplement_may_clear_the_suspect_blob_and_nothing_else():
    """Plan 2.3-6 (Codex 10/11th round P2): allowed = the suspect cells dilated minus fixed-object footprints."""
    person = _cells(LAT, _blob(1.0, 1.0, 6))
    leg = _cells(LAT, [(1.45, 1.1)])  # 0.15 m past the person's dilated edge
    main = person | leg
    assert se.supplement_cleared_other(main, leg, person, LAT, []).size == 0
    assert _at(LAT, se.supplement_cleared_other(main, np.zeros_like(main), person, LAT, [])) == [(1.45, 1.1)]
    post = se.FixedObjectFootprint("post", (0.97, 0.97), 0.0)  # the person's corner cell is a measured post
    assert _at(LAT, se.supplement_cleared_other(main, leg, person, LAT, [post])) == [(1.0, 1.0)]
    allowed = se.allowed_clear(person, LAT, [post])
    assert not allowed[LAT.index(1.0, 1.0)] and allowed[LAT.index(1.05, 1.0)] and allowed[LAT.index(1.30, 1.30)]


# --- the erase block the report accepts (Codex C3c rounds 1-3 P1/P2) ----------------------------------------------
M, F = "d" * 64, "e" * 64
GOOD_EVIDENCE = {"mask_sha256": "a" * 64, "final_map_id": M, "inputs": {"grid.npz": "b" * 64},
                 "two_percent": {"kind": "first_fit", "map_id": F}, "alignment": None, "supplement": None}


@pytest.mark.parametrize("block, problem", [
    ({"verdict": "pass", "reasons": []}, None),
    ({"verdict": "fail", "reasons": ["person_suspected"]}, None),
    ({"verdict": "pass", "reasons": ["person_suspected"]}, "erase_unbound"),
    ({"verdict": "fail", "reasons": []}, "erase_unbound"),
    ({"verdict": "fail", "reasons": ["typo"]}, "erase_unbound"),
    ({"verdict": "typo", "reasons": ["person_suspected"]}, "erase_unbound"),
    ({"verdict": "fail", "reasons": ["person_suspected", "person_suspected"]}, "erase_unbound"),
    ({"verdict": "pass", "reasons": [], "evidence": None}, "erase_unbound"),
    ({"verdict": "pass", "reasons": [], "evidence": {**GOOD_EVIDENCE, "two_percent": None}}, "erase_unbound"),
    ({"verdict": "pass", "reasons": [], "evidence": {k: v for k, v in GOOD_EVIDENCE.items() if k != "alignment"}},
     "erase_unbound"),
    ({"verdict": "pass", "reasons": [], "evidence": {**GOOD_EVIDENCE, "inputs": {}}}, "erase_unbound"),
    ({"verdict": "pass", "reasons": [], "evidence": {**GOOD_EVIDENCE, "two_percent": {"kind": [], "map_id": F}}},
     "erase_unbound"),
    ({"verdict": "pass", "reasons": [], "evidence": {**GOOD_EVIDENCE, "two_percent": {"kind": "first_fit",
                                                                                      "map_id": "f"}}},
     "erase_unbound"),
    ({"verdict": "pass", "reasons": [], "evidence": {**GOOD_EVIDENCE, "final_map_id": F}}, "erase_unbound"),
    ({"verdict": ["pass"], "reasons": []}, "erase_unbound"),
])
def test_an_erase_block_is_consistent_or_unbound(block, problem):
    b = {"map_id": M, "fixed_objects_sha256": "c" * 64, "evidence": GOOD_EVIDENCE, **block}
    assert se.erase_block_problem(b) == problem
    assert se.erase_block_problem({k: v for k, v in b.items() if k != "map_id"}) == "erase_unbound"
    assert se.erase_block_problem({**b, "map_id": "m"}) == "erase_unbound"
    assert se.erase_block_problem({**b, "fixed_objects_sha256": None}) == "erase_unbound"
    assert se.erase_block_problem([b]) == se.erase_block_problem("pass") == "erase_unbound"
