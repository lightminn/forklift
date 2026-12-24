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


@pytest.mark.parametrize("other, expect", [
    ([(-0.65, 0.5 + j * RES) for j in range(-4, 10)], False),  # a wall along the blob's side: a corner, not a person
    ([(-0.65, 0.45)], False),                                     # one cell touching a corner of the blob
    ([(-0.70, 0.5 + j * RES) for j in range(-4, 10)], True),   # the wall one free cell away: isolated
])
def test_an_auto_candidate_must_have_no_other_occupied_cell_in_its_ring(other, expect):
    """Codex C3c-2 round 4 (a): on ws1 the auto mask took a grazing corner wall; a candidate whose 8-neighbour ring
    of one cell in the first map holds any other occupied cell (here a wall seen every pass, never a candidate) is
    not a person standing apart."""
    blob = _cells(LAT, _blob(-0.6, 0.5, 6))
    wall = _cells(LAT, other)
    counts = se.Counts(passes=np.where(blob | wall, 12, 0).astype(np.int64),
                       hits=np.where(blob, 2, np.where(wall, 12, 0)).astype(np.int64))
    found = se.auto_candidates(_occ(blob | wall), counts, se.zone_cells(LAT, ZONE), RES)
    assert bool(found) is expect
    if expect:
        assert len(found) == 1 and len(found[0]) == 36


@pytest.mark.parametrize("edge", ["left", "right", "bottom", "top", None])
def test_an_auto_candidate_on_the_maps_edge_is_not_shown_to_stand_apart(edge):
    """Mock day 2026-12-17: the outer wall lay on a cell boundary, most of its returns fell past the map's last column,
    and six cells of it left in that column (hits 13 % of the passes) were erased as a person. What lies past the edge
    is not in the map, so the ring cannot say that the component stands apart."""
    h, w = 40, 40
    rows, cols = {"left": (slice(10, 16), slice(0, 1)), "right": (slice(10, 16), slice(w - 1, w)),
                  "bottom": (slice(0, 1), slice(10, 16)), "top": (slice(h - 1, h), slice(10, 16)),
                  None: (slice(10, 16), slice(w - 2, w - 1))}[edge]
    wall = np.zeros((h, w), bool)
    wall[rows, cols] = True
    found = se.auto_candidates(_occ(wall), _counts_on(wall, 1200, 160), np.zeros((h, w), bool), RES)
    assert bool(found) is (edge is None)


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


def test_one_to_one_metrics_are_the_cover_with_a_cell_of_slack_and_never_a_reason():
    """Codex C3c-2 round 4 (b), a diagnostic beside the cell-for-cell rule: a whole wall shifted by one cell loses
    every cell cell for cell and none one to one; one of two adjacent rows gone is still lost one to one (the
    remaining row holds one cell each); known cells likewise, with their ratio to the reference's known cells."""
    zone, ref = _walls()
    known_ref = zone.copy()
    shifted = np.where(zone, se.FREE, se.UNKNOWN).astype(np.int8)
    shifted[np.roll(ref, 1, axis=0) & zone] = se.OCC
    cell = se.zone_metrics(ref, known_ref, shifted, np.zeros_like(ref), zone)
    one = se.one_to_one_metrics(ref, known_ref, shifted, np.zeros_like(ref), zone, LAT)
    assert cell["zone_wall_lost"] == 123 and one["zone_wall_uncovered"] == 0
    assert "reasons" not in one and one["zone_known_ref"] == int(zone.sum())
    # a band of known cells gone where every cell was known: a cell of slack cannot cover a count that is missing
    gone = shifted.copy()
    band = _cells(LAT, [(i * RES, y) for i in range(41) for y in (1.2, 1.25, 1.3)]) & zone
    gone[band] = se.UNKNOWN
    one = se.one_to_one_metrics(ref, known_ref, gone, np.zeros_like(ref), zone, LAT)
    assert one["zone_known_uncovered"] == int(band.sum()) == 123
    assert one["zone_known_uncovered_ratio"] == pytest.approx(one["zone_known_uncovered"] / one["zone_known_ref"])
    # adjacent rows: one gone, one kept
    zone2 = se.zone_cells(LAT, ZONE)
    two = _cells(LAT, [(i * RES, y) for i in range(41) for y in (1.0, 1.05)]) & zone2
    final = np.where(zone2, se.FREE, se.UNKNOWN).astype(np.int8)
    final[_cells(LAT, [(i * RES, 1.0) for i in range(41)]) & zone2] = se.OCC
    one = se.one_to_one_metrics(two, zone2, final, np.zeros_like(two), zone2, LAT)
    assert one["zone_wall_uncovered"] == 41
    # masked reference cells need no cover; outside the zone is counted apart
    assert se.one_to_one_metrics(two, zone2, final, two, zone2, LAT)["zone_wall_uncovered"] == 0
    assert one["outside_wall_uncovered"] == 0 and one["outside_known_ref"] == 0


@pytest.mark.parametrize("inside, outside, kept", [
    ((2.0, 1.0), (2.05, 1.0), (2.0, 1.0)),     # right edge, the final cell on the zone's side
    ((2.0, 1.0), (2.05, 1.0), (2.05, 1.0)),    # right edge, the final cell outside
    ((0.0, 1.0), (-0.05, 1.0), (0.0, 1.0)),    # the same mirrored
    ((0.0, 1.0), (-0.05, 1.0), (-0.05, 1.0)),
])
def test_one_to_one_matches_the_zone_first_and_then_everything_in_one_matching(inside, outside, kept):
    """Codex C3c-2 rounds 5-6: two reference cells across the zone's edge over one final cell leave one uncovered
    (matched apart, the final cell held both); of the maximum matchings the one that covers the zone most is taken,
    so the loss is the outside's however the scene is turned (round 6: mirrored, it moved from zone to outside)."""
    zone = se.zone_cells(LAT, ZONE)
    ref = _cells(LAT, [inside, outside])
    assert zone[LAT.index(*inside)] and not zone[LAT.index(*outside)]
    final = np.full(ref.shape, se.UNKNOWN, np.int8)
    final[LAT.index(*kept)] = se.OCC
    one = se.one_to_one_metrics(ref, ref, final, np.zeros_like(ref), zone, LAT)
    assert (one["zone_wall_uncovered"], one["outside_wall_uncovered"]) == (0, 1)
    assert (one["zone_known_uncovered"], one["outside_known_uncovered"]) == (0, 1)


def test_a_zone_first_matching_keeps_the_maximum_size():
    """Covering the zone first costs no match elsewhere: the zone cell (2.0) reaches the final cells 1.95 and 2.05,
    the outside cell (2.10) only 2.05; if the zone took 2.05 first, the augmenting path moves it to 1.95."""
    zone = se.zone_cells(LAT, ZONE)
    ref = _cells(LAT, [(2.0, 1.0), (2.10, 1.0)])
    final = np.full(ref.shape, se.UNKNOWN, np.int8)
    final[LAT.index(1.95, 1.0)] = final[LAT.index(2.05, 1.0)] = se.OCC
    one = se.one_to_one_metrics(ref, ref, final, np.zeros_like(ref), zone, LAT)
    assert (one["zone_wall_uncovered"], one["outside_wall_uncovered"]) == (0, 0)


def test_the_check_lattice_also_spans_the_references_it_is_given():
    """Codex C3c-2 round 5: the final grid's lattice (its phase) widened over the reference maps too, so a reference
    cell beyond a final grid the mask made smaller is counted, not cut."""
    g = _grid(10, 10, offset=(0.013, -0.02))
    lat = se.Lattice.around(g, ZONE, also=[(-3.0, -2.5, 4.0, 4.5)])
    assert lat.phase == g.offset and lat.covers(-3.0, 4.5) and lat.covers(*ZONE[1::2])
    narrow = se.Lattice.around(g, ZONE)
    for p in ((0.013, -0.02), (1.21, 0.37)):  # the same cell boundaries as the grid's own lattice
        assert lat.centre(*lat.index(*p)) == pytest.approx(narrow.centre(*narrow.index(*p)))
    assert lat.centre(*lat.index(0.013, -0.02)) == pytest.approx((0.013, -0.02))
    box = se.carried_box(g, (1.0, 2.0, math.pi / 2))
    x1, y1 = 0.013 + 9 * RES, -0.02 + 9 * RES
    assert box == pytest.approx((1.0 - y1, 1.0 + 0.02, 2.0 + 0.013, 2.0 + x1))
    assert se.grid_box(g) == pytest.approx((0.013, x1, -0.02, y1))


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
    none = np.zeros_like(zone)
    assert se.zone_occupancy_lost(before, se.recount(g, [hit, through, gone], SHORT), zone, 2, 0.1, cover,
                                  none).size == 0
    lost = se.zone_occupancy_lost(before, se.recount(g, [hit, gone, gone], SHORT), zone, 2, 0.1, cover, none)
    assert _at(LAT, lost) == [(0.5, 1.0)]


def test_the_removed_cells_are_the_final_grids_own_wherever_they_lie():
    """docs/plans/2026-12-22-drive-area-whole-map.md: a cell a hit held and only passes are left in, in the final
    grid's own (row, col) -- the zone or not, in a mask or not; one still held, or off the grid, is none."""
    final = se.KartoGrid(offset=(0.0, 0.0), resolution=RES, width=30, height=40)
    lat = se.Lattice.around(final, ZONE)
    g, cover = lat.karto_grid(), se.grid_cover(final, lat)
    hit, off = _scan((0.0, 1.0, 0.0), [0.5]), _scan((-0.4, 1.0, 0.0), [0.2])
    through = _scan((0.0, 1.0, 0.0), [1.5])
    held = se.recount(g, [hit, off, through, through], SHORT)
    gone = se.recount(g, [through, through, through], SHORT)
    row, col = round(1.0 / RES), round(0.5 / RES)
    assert se.removed_cells([held], gone, cover, 2, 0.1).tolist() == [[row, col]]
    assert se.removed_cells([gone, held], gone, cover, 2, 0.1).tolist() == [[row, col]]  # any of them held it
    assert se.removed_cells([held], held, cover, 2, 0.1).size == 0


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
                                  0.1, cover, np.zeros_like(cover))
    assert _at(lat, lost) == [(0.5, 0.012)]
    site = LAT.karto_grid()  # the same scans on the site-origin lattice: no loss to see
    every = np.ones_like(LAT.empty())
    assert se.zone_occupancy_lost(se.recount(site, [hit, through], SHORT), se.recount(site, [hit, gone], SHORT),
                                  se.zone_cells(LAT, ZONE), 2, 0.1, every, ~every).size == 0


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
    far = _scan((0.0, 1.0, 0.0), [1.4, 0.5], inc=math.pi / 2)  # the unmasked grid's far edge (and a reading up)
    final = se.KartoGrid(offset=(0.0, 0.5), resolution=RES, width=18, height=20)  # x 0 .. 0.85: ends short
    cover = se.grid_cover(final, LAT)
    assert cover[LAT.index(0.85, 1.0)] and not cover[LAT.index(0.90, 1.0)]
    before = se.recount(g, hits + [far], LASER)
    own = se.own_grid_occupied(hits + [far], LASER, RES, 2, 0.1, LAT)
    assert own[LAT.index(0.95, 1.0)]
    lost = se.zone_occupancy_lost(before, se.recount(g, hits, LASER), zone, 2, 0.1, cover, own)
    assert (0.95, 1.0) in _at(LAT, lost)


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
    """Plan 2.3-6 (Codex 10/11th round P2, C3c-2b sketch rounds 3-4): allowed = the suspect cells dilated minus
    fixed-object footprints; inside the final grid a cell occupied by the main record's recount and not by both
    records' is cleared, outside it the main record's own Karto cell is lost; allowed cells are not counted."""
    person = _cells(LAT, _blob(1.0, 1.0, 6))
    leg = _cells(LAT, [(1.45, 1.1)])  # 0.15 m past the person's dilated edge
    main = person | leg
    allowed = se.allowed_clear(person, LAT, [])
    everywhere, nowhere = np.ones_like(main), np.zeros_like(main)

    def counts(occ):
        return _counts_on(occ, 10, 10)

    assert se.supplement_cleared_other(counts(main), counts(leg), allowed, 2, 0.1, everywhere, nowhere).size == 0
    assert _at(LAT, se.supplement_cleared_other(counts(main), counts(nowhere), allowed, 2, 0.1, everywhere,
                                                nowhere)) == [(1.45, 1.1)]
    post = se.FixedObjectFootprint("post", (0.97, 0.97), 0.0)  # the person's corner cell is a measured post
    with_post = se.allowed_clear(person, LAT, [post])
    assert _at(LAT, se.supplement_cleared_other(counts(main), counts(leg), with_post, 2, 0.1, everywhere,
                                                nowhere)) == [(1.0, 1.0)]
    assert not with_post[LAT.index(1.0, 1.0)] and with_post[LAT.index(1.05, 1.0)] and \
        with_post[LAT.index(1.30, 1.30)]
    # Codex C3c-2b sketch round 3 P2: the leg's cell cut off the final grid (outside final_cover) is lost when the
    # main record's own Karto grid held it; a cell Karto drops at the edge either way is not
    cover = ~leg
    assert _at(LAT, se.supplement_cleared_other(counts(main), counts(main), allowed, 2, 0.1, cover,
                                                leg)) == [(1.45, 1.1)]
    assert se.supplement_cleared_other(counts(main), counts(main), allowed, 2, 0.1, cover, nowhere).size == 0


@pytest.mark.parametrize("phase_a, phase_b", [((0.173, 0.0), (0.195, 0.0)), ((0.195, 0.0), (0.173, 0.0))])
def test_cells_and_fixed_object_ids_are_carried_from_their_own_lattice(phase_a, phase_b):
    """Codex C3c-2b sketch rounds 2-3 P2-6: two maps' own lattices 0.022 m apart either way -- a cell is carried to
    the cell holding its centre (within half a cell), and the post's cells keep the post's id judged on their own
    lattice, so a post cell pairs only with a post cell."""
    a = se.Lattice.covering(RES, -1.0, 3.0, -1.0, 3.0, phase=phase_a)
    b = se.Lattice.covering(RES, -1.0, 3.0, -1.0, 3.0, phase=phase_b)
    cells = a.empty()
    cells[a.index(1.0, 1.0)] = True
    got = np.argwhere(se.carry_cells(cells, a, b))
    assert len(got) == 1
    (xa, ya), (xb, yb) = a.centre(*a.index(1.0, 1.0)), b.centre(*got[0])
    assert abs(xa - xb) <= RES / 2 + 1e-9 and abs(ya - yb) <= 1e-9
    post = se.FixedObjectFootprint("P2", (1.2, 0.5), 0.3)
    ga, gb = se.carry_groups(a, b, [post]), se.carry_groups(b, b, [post])
    assert ga and all(ids == {"P2"} for ids in ga.values())
    ref = b.empty()
    for r, c in ga:
        ref[r, c] = True
    fin = b.empty()
    for r, c in gb:
        fin[r, c] = True
    assert len(se.match_cover(ref, fin, b, ref_groups=ga, final_groups=gb)) <= abs(len(ga) - len(gb))
    other = b.empty()
    other[b.index(1.2, 0.5)] = True  # an ordinary cell where the post's centre is: not a post cell
    assert len(se.match_cover(ref & other, other, b, ref_groups=ga, final_groups={})) == int((ref & other).sum())


@pytest.mark.parametrize("phase_b", [(0.025, 0.025), (-0.025, 0.0), (0.0249999999, 0.0250000001)])
def test_occupancy_cells_and_ids_take_one_shift_at_a_half_cell(phase_b):
    """Codex C3c-2b-2 code round 1 P2-1: at a half-cell phase difference a map's occupancy (``on_lattice``), cells
    (``carry_cells``) and fixed-object ids (``carry_groups``) all land on the same cells -- one shift, not one
    rounding per cell."""
    grid = se.KartoGrid(offset=(0.0, 0.0), resolution=RES, width=60, height=60)
    a = se.Lattice.around(grid, (0.5, 2.5, 0.5, 2.5))
    b = se.Lattice.covering(RES, -1.0, 4.0, -1.0, 4.0, phase=phase_b)
    post = se.FixedObjectFootprint("P1", (1.5, 1.5), 0.2)
    occ = np.full((60, 60), se.FREE, np.int8)
    fp = se.footprint(a, post)
    cells = np.argwhere(fp)
    for r, c in cells:
        x, y = a.centre(r, c)
        occ[int(round(y / RES)), int(round(x / RES))] = se.OCC
    on = se.occupied(se.on_lattice(occ, grid, b))
    carried = se.carry_cells(fp, a, b)
    groups = se.carry_groups(a, b, [post])
    assert np.array_equal(on, carried) and set(map(tuple, np.argwhere(carried))) == set(groups)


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



# --- the fast recount (C3c-2 D2) ------------------------------------------------------------------------------------
@pytest.mark.parametrize("seed", range(6))
def test_the_vectorized_recount_counts_what_the_reference_loop_counts(seed):
    """``recount`` (numpy, one scan's beams at once: Karto's Bresenham in closed form after its swaps) gives the
    reference loop's counts cell for cell -- origins on and off half-cell points, steep and shallow beams both ways,
    ends past the grid, readings at the sensor limits and past the threshold, NaN, and a shifted (widened) grid."""
    rng = np.random.default_rng(seed)
    laser = se.KartoLaser(range_min=0.2, range_max=6.0, threshold=4.0)
    grid = se.KartoGrid(offset=(-0.0125 * seed, 0.025 * (seed % 3)), resolution=RES, width=61, height=47,
                        shift=(seed - 3, 2 - seed))
    scans = []
    for k in range(5):
        x, y = rng.uniform(-0.3, 3.3), rng.uniform(-0.3, 2.5)
        if k == 0:
            x, y = 1.025, 0.975  # half-cell points: Karto's Round decides
        n = 181
        r = rng.uniform(0.0, 7.0, n)
        r[rng.integers(0, n, 12)] = np.nan
        r[0], r[1], r[2], r[3] = 0.2, 6.0, 4.0, 4.0 - 5e-7  # range_min, range_max, threshold, inside the tolerance
        scans.append(se.Scan(pose=(x, y, rng.uniform(-math.pi, math.pi)), ranges=r,
                             angle_min=-math.pi, angle_increment=2 * math.pi / n))
    fast = se.recount(grid, scans, laser)
    ref = se.recount_reference(grid, scans, laser)
    assert np.array_equal(fast.passes, ref.passes)
    assert np.array_equal(fast.hits, ref.hits)
    assert fast.passes.sum() > 1000  # the scans did cross the grid


@pytest.mark.parametrize("a, b", [((0, 0), (7, 3)), ((7, 3), (0, 0)), ((0, 0), (3, 7)), ((3, 7), (0, 0)),
                                  ((0, 0), (-5, 5)), ((2, -4), (2, 6)), ((-3, 1), (6, 1)), ((4, 4), (4, 4)),
                                  ((0, 0), (8, 4)), ((8, 4), (0, 0)), ((0, 0), (-8, -3))])
def test_the_closed_form_trace_is_trace_line(a, b):
    """The closed form visits Karto's cells in its order, ties (2 * error == dx) included."""
    xs, ys = se.trace_cells(np.array([a[0]]), np.array([a[1]]), np.array([b[0]]), np.array([b[1]]))
    assert list(zip(xs.tolist(), ys.tolist())) == se.trace_line(*a, *b)



# --- Karto's grid dimensions and laser model (C3c-2 round 1 P2-1, P2-3) -------------------------------------------
def test_karto_dims_bound_the_sensor_and_the_readings_from_range_min_to_the_threshold():
    """Karto.h:6090 ``ComputeDimensions`` over ``LocalizedRangeScan::Update``'s box (5644): the sensor position and
    each reading with ``range_min <= r <= threshold`` (``InRange``, both ends in; NaN out); offset = the minimum,
    width / height = Round(size / resolution)."""
    laser = se.KartoLaser(range_min=0.2, range_max=6.0, threshold=4.0)
    a = _scan((1.0, 1.0, 0.0), [0.2, 4.0, 4.1, np.nan, 0.19], angle_min=0.0, inc=math.pi / 2)
    # beam 0 at +x 0.2 (kept), beam 1 at +y 4.0 (kept: the threshold itself), beam 2 at -x 4.1 (out), beam 4 (out)
    g = se.karto_dims([a], laser, RES)
    assert g.offset == pytest.approx((1.0, 1.0)) and g.shift == (0, 0)
    assert (g.width, g.height) == (se.karto_round(0.2 / RES), se.karto_round(4.0 / RES))
    b = _scan((0.0, 0.5, 0.0), [np.nan])  # a scan with no reading still adds its sensor position
    g2 = se.karto_dims([a, b], laser, RES)
    assert g2.offset == pytest.approx((0.0, 0.5))
    assert (g2.width, g2.height) == (se.karto_round(1.2 / RES), se.karto_round(4.5 / RES))


def test_a_cell_karto_drops_at_its_far_edge_is_no_loss_when_the_mask_changes_nothing():
    """Codex C3c-2 round 1 P2-1: Karto's grid is Round(size / res) cells, so endpoints in the last rounding bucket fall
    outside it with or without the mask. With the unmasked scans' own dims on the before side, no loss is counted."""
    laser = se.KartoLaser(range_min=0.2, range_max=12.0, threshold=12.0)
    # hits at (1.0, 0) and (0, 0.5) from the origin: x 0 .. 1.0, y 0 .. 0.5 -- 20 by 10 cells
    scans = [_scan((0.0, 0.0, 0.0), [1.0, 0.5], inc=math.pi / 2)] * 3
    dims = se.karto_dims(scans, laser, RES)
    assert (dims.width, dims.height) == (20, 10)
    zone = (0.5, 1.5, -0.5, 0.5)
    lat = se.Lattice.covering(RES, -0.5, 1.5, -0.5, 0.5)
    g = lat.karto_grid()
    counts = se.recount(g, scans, laser)
    assert se.occupancy(counts, 2, 0.1)[lat.index(1.0, 0.0)] == se.OCC  # the widened recount does see it
    cover = se.grid_cover(dims, lat)
    assert not cover[lat.index(1.0, 0.0)]
    own = se.own_grid_occupied(scans, laser, RES, 2, 0.1, lat)
    lost = se.zone_occupancy_lost(counts, counts, se.zone_cells(lat, zone), 2, 0.1, cover, own)
    assert lost.size == 0


def test_a_masked_outer_endpoint_that_shrinks_the_grid_loses_only_the_newly_cut_cell():
    """The mask takes the farthest readings: Karto's grid ends sooner, and a zone cell the unmasked grid held is lost;
    the cell Karto never held is not."""
    laser = se.KartoLaser(range_min=0.2, range_max=12.0, threshold=12.0)
    hit = _scan((0.0, 0.0, 0.0), [0.8, 0.5], inc=math.pi / 2)  # the zone cell at 0.8 (and a reading up at y 0.5)
    far = _scan((0.0, 0.0, 0.0), [1.6])  # the outermost endpoint, masked below
    lat = se.Lattice.covering(RES, -0.5, 2.0, -0.5, 0.5)
    zone = se.zone_cells(lat, (0.5, 1.9, -0.5, 0.5))
    g = lat.karto_grid()
    unmasked, masked = [hit, hit, hit, far], [hit, hit, hit, se.with_nan(far, [0])]
    d0, d1 = se.karto_dims(unmasked, laser, RES), se.karto_dims(masked, laser, RES)
    assert d0.width == 32 and d1.width == 16  # 1.6 / 0.05 and 0.8 / 0.05
    c1 = se.grid_cover(d1, lat)
    own = se.own_grid_occupied(unmasked, laser, RES, 2, 0.1, lat)
    lost = se.zone_occupancy_lost(se.recount(g, unmasked, laser), se.recount(g, masked, laser), zone, 2, 0.1, c1, own)
    assert _at(lat, lost) == [(0.8, 0.0)]  # held before (cell 16 < 32), cut after (16 >= 16); 1.6 was never held


def test_the_laser_model_is_the_first_scans_float32_limits_and_the_clipped_threshold():
    """laser_utils.cpp ``makeLaser`` (2.8.5): range limits from the first LaserScan (float32); ``max_laser_range`` above
    range_max becomes range_max, then ``SetRangeThreshold`` clips it into [range_min, range_max]."""
    m = se.laser_model(range_min=0.1, range_max=12.0, max_laser_range=25.0)
    assert m.range_min == float(np.float32(0.1)) and m.range_max == 12.0 and m.threshold == 12.0
    assert se.laser_model(range_min=0.1, range_max=12.0, max_laser_range=8.0).threshold == 8.0
    assert se.laser_model(range_min=0.3, range_max=12.0, max_laser_range=0.2).threshold == float(np.float32(0.3))


def test_a_karto_scan_carries_float32_ranges_and_angles():
    """The LaserScan carries float32: a range a double would put just below a half cell lands where Karto puts it."""
    r = 0.0749999999  # float32 -> 0.075 exactly representable? it rounds to the nearest float32
    s_ = se.karto_scan((0.0, 0.0, 0.0), [r], angle_min=0.1, angle_increment=0.01)
    assert s_.ranges[0] == float(np.float32(r)) and s_.angle_min == float(np.float32(0.1))
    assert s_.angle_increment == float(np.float32(0.01)) and s_.ranges.dtype == np.float64



def test_a_mask_moving_the_grid_origin_does_not_lose_a_cell_karto_never_held():
    """Codex C3c-2 round 2 P2-1: unmasked, the grid runs x 0 .. 0.99 (20 cells) and the hit at 0.99 is past its far
    edge; the mask takes the reading at x 0, the origin moves to 0.02 (19 cells) and on the final lattice the 0.99 hit
    lands in the cell at 0.97 -- outside the final grid. It was never in Karto's grid: no loss."""
    laser = se.KartoLaser(range_min=0.2, range_max=12.0, threshold=12.0)
    hit = _scan((0.5, 0.0, 0.0), [0.49, 0.5], inc=math.pi / 2)  # (0.99, 0) and (0.5, 0.5)
    left = _scan((0.5, 0.0, math.pi), [0.5])  # (0, 0): masked
    edge = _scan((0.02, 0.0, 0.0), [np.nan])  # a sensor position at x 0.02
    unmasked, masked = [hit, hit, hit, left, edge], [hit, hit, hit, se.with_nan(left, [0]), edge]
    d0, d1 = se.karto_dims(unmasked, laser, RES), se.karto_dims(masked, laser, RES)
    assert d0.offset[0] == pytest.approx(0.0) and d0.width == 20
    assert d1.offset[0] == pytest.approx(0.02) and d1.width == 19
    lat = se.Lattice.around(d1, (0.9, 1.0, -0.1, 0.1))
    g, zone = lat.karto_grid(), se.zone_cells(lat, (0.9, 1.0, -0.1, 0.1))
    after = se.recount(g, masked, laser)
    assert se.occupancy(after, 2, 0.1)[lat.index(0.97, 0.0)] == se.OCC  # the lattice recount does see it
    own = se.own_grid_occupied(unmasked, laser, RES, 2, 0.1, lat)
    lost = se.zone_occupancy_lost(se.recount(g, unmasked, laser), after, zone, 2, 0.1, se.grid_cover(d1, lat), own)
    assert lost.size == 0


def test_the_resolution_is_the_double_karto_was_given():
    """Codex C3c-2 round 2 P2-2: Karto rounds with the parameter's double 0.05; /map carries it as float32. x 0.125 is
    cell 3 with the double (2.5 rounds away from zero) -- the checks take the parameter, not grid.npz's value."""
    assert se.world_to_grid(se.KartoGrid((0.0, 0.0), 0.05, 10, 10), 0.125, 0.0)[0] == 3
    f32 = float(np.float32(0.05))
    assert se.world_to_grid(se.KartoGrid((0.0, 0.0), f32, 10, 10), 0.125, 0.0)[0] == 2


@pytest.mark.parametrize("max_range", [0.0, -1.0])
def test_a_max_laser_range_at_or_below_zero_is_the_scans_range_max(max_range):
    """laser_utils.cpp 2.8.5: ``max_laser_range <= 0`` becomes the scan's ``range_max`` before the clip."""
    assert se.laser_model(range_min=0.1, range_max=12.0, max_laser_range=max_range).threshold == 12.0


# ws1 24624 (b1, b2): pillar P2 (5.0, -1.8, size 0.4) seen from the drive's side -- its cells, as the final map held
# them on the final grid's lattice; three centres lie past r + 0.05 = 0.25 m (cell quantisation, 2 cm range noise)
P2_GRID = se.KartoGrid(offset=(-2.068870729372165, -4.070608488036478), resolution=RES, width=223, height=163)
P2_CELLS = [(4.881129, -1.970608), (4.831129, -1.920608), (4.831129, -1.870608), (4.781129, -1.820608),
            (4.831129, -1.820608), (4.781129, -1.770608), (4.831129, -1.770608), (4.781129, -1.720608),
            (4.831129, -1.720608), (4.781129, -1.670608), (4.831129, -1.670608), (4.881129, -1.670608),
            (4.931129, -1.670608), (4.831129, -1.620608), (4.881129, -1.620608), (4.931129, -1.620608),
            (4.981129, -1.620608), (5.031129, -1.620608)]
P2 = se.FixedObjectFootprint("P2", (5.0, -1.8), 0.4)


def test_a_fixed_object_exempts_a_blob_whose_every_cell_square_meets_its_circle():
    """Codex C3c-2 code round 1b (ii): exempt when every cell's square meets the object's circle (``footprint``, the
    same test ``match_cover`` groups by) -- the ws1 P2 blob is exempt, a person beside the pillar is not, and a cell
    whose square misses the circle (0.28 m out along an axis: 0.255 m to its nearest point) leaves the blob suspect."""
    lat = se.Lattice.around(P2_GRID, (-1.5, 8.5, -2.5, 2.5))
    zone = se.zone_cells(lat, (-1.5, 8.5, -2.5, 2.5))
    pts = np.array([(x, y) for x, y in P2_CELLS])
    assert np.hypot(pts[:, 0] - 5.0, pts[:, 1] + 1.8).max() > 0.25  # the centre rule refused it
    pillar = _cells(lat, P2_CELLS)
    assert [s["exempt"] for s in se.suspects(_occ(pillar), zone, lat, [P2])] == ["P2"]
    person = _cells(lat, [(5.481129 + 0.05 * i, -1.920608 + 0.05 * j) for i in range(6) for j in range(6)])
    found = se.suspects(_occ(pillar | person), zone, lat, [P2])
    assert sorted((s["exempt"] is None, round(s["centre"][0], 2)) for s in found) == [(False, 4.86), (True, 5.61)]
    past = _cells(lat, [*P2_CELLS, (5.281129, -1.770608), (5.231129, -1.770608), (5.181129, -1.720608),
                        (5.131129, -1.670608), (5.081129, -1.620608)])  # (5.28, -1.77): 0.28 m out along x
    assert se.suspects(_occ(past), zone, lat, [P2])[0]["exempt"] is None
