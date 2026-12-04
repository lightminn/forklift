"""The real survey build's mask (docs/plans/2026-12-03-real-survey-map.md 2.3-1..3, PR-C3c-2): the chains that put a
scan of the current pass on the site, the auto and hand entries, the dilation and its refusal at the zone, and the
masker that sets the beams ending in a masked cell to NaN."""

from __future__ import annotations

import math

import numpy as np
import pytest

from forklift_core.localization.slam_link import Scan as LinkScan
from tools import real_survey_build as rsb

rse = rsb.rse
se = rse.se
RES = 0.05


def _chain(name="first", origin=(0.0, 0.0, 0.0), P=(0.0, 0.0, 0.0), nodes=((1.0, (0, 0, 0), (0, 0, 0)),), record=0):
    """A chain from (stamp, graph pose G, sent odometry O) triples of one record."""
    rows = [{"status": "processed", "record": record, "stamp_s": t, "odom": list(o)} for t, _, o in nodes]
    table = {"unique_id": np.arange(len(nodes), dtype=float), "stamp_s": np.array([t for t, _, _ in nodes]),
             "x": np.array([g[0] for _, g, _ in nodes], float), "y": np.array([g[1] for _, g, _ in nodes], float),
             "yaw": np.array([g[2] for _, g, _ in nodes], float)}
    return rse.Chain.of(name, rows, table, origin=origin, P=P)


def _close(a, b, tol=1e-12):
    return all(abs(x - y) <= tol for x, y in zip(a[:2], b[:2])) and abs(math.remainder(a[2] - b[2], math.tau)) <= tol


# --- the chains (C3c-2 D3) ------------------------------------------------------------------------------------------
def test_a_chain_with_its_own_start_perfect_nodes_and_no_transform_gives_the_pose_sent():
    c = _chain(nodes=[(1.0, (0.2, 0.1, 0.3), (0.2, 0.1, 0.3))])
    assert _close(c.site_base(0, 1.5, (0.7, -0.2, 0.4), (0.0, 0.0, 0.0)), (0.7, -0.2, 0.4))


def test_a_chain_places_the_scan_by_its_node_the_start_and_the_transform():
    """site = P ∘ G ∘ O⁻¹ ∘ compose(origin_chain, origin_cur⁻¹) ∘ base: each factor checked on its own."""
    G, O = (1.0, 2.0, 0.5), (0.9, 2.1, 0.45)
    origin_chain, origin_cur, P = (0.0, 0.0, 0.0), (0.3, -0.1, 0.2), (5.0, -1.0, 0.7)
    base = (1.2, 2.3, 0.6)
    c = _chain(origin=origin_chain, P=P, nodes=[(10.0, G, O)])
    want = rse.compose(P, rse.compose(G, rse.compose(rse.invert(O), rse.compose(
        rse.compose(origin_chain, rse.invert(origin_cur)), base))))
    assert _close(c.site_base(0, 11.0, base, origin_cur), want)
    assert _close(c.map_base(0, 11.0, base, origin_cur), rse.compose(rse.invert(P), want))


def test_a_chain_takes_the_last_node_at_or_before_the_stamp_and_the_first_before_any():
    a, b = (0.0, 0.0, 0.0), (0.1, 0.0, 0.0)  # node b's graph pose is 0.1 off its odometry
    c = _chain(nodes=[(1.0, a, a), (2.0, (2.1, 0.0, 0.0), (2.0, 0.0, 0.0))])
    assert _close(c.site_base(0, 0.5, (0.5, 0.0, 0.0), a), (0.5, 0.0, 0.0))  # before the first: the first
    assert _close(c.site_base(0, 1.9, (1.9, 0.0, 0.0), a), (1.9, 0.0, 0.0))
    assert _close(c.site_base(0, 2.0, (2.0, 0.0, 0.0), a), (2.1, 0.0, 0.0))  # at the node: that node
    assert _close(c.site_base(0, 3.0, (3.0, 0.0, 0.0), a), (3.1, 0.0, 0.0))
    del b


def test_a_chain_has_no_node_for_a_record_it_did_not_map():
    with pytest.raises(rse.Refused) as e:
        _chain().site_base(1, 1.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert e.value.reason == "mask_source_mismatch"


# --- cells on the site lattice ----------------------------------------------------------------------------------------
def test_site_cells_are_global_and_centred_on_multiples_of_the_resolution():
    i, j = rse.site_cell(np.array([0.024, 0.026, -0.026, -0.024]), np.array([0.0, 0.0, 0.0, 0.0]), RES)
    assert i.tolist() == [0, 1, -1, 0] and j.tolist() == [0, 0, 0, 0]


def test_dilation_is_one_cell_of_eight_neighbours():
    d = rse.dilate_cells(np.array([[0, 0]]))
    assert sorted(map(tuple, d.tolist())) == [(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)]
    assert len(rse.dilate_cells(np.array([[0, 0], [1, 0]]))) == 12


def test_a_cell_whose_square_meets_the_closed_zone_touches_it():
    zone = (0.0, 1.0, 0.0, 1.0)
    cells = np.array([[-1, 5], [-2, 5], [21, 5], [20, 5]])  # square -0.075..-0.025 misses; 0.975..1.025 meets
    assert rse.cells_touching_zone(cells, RES, zone).tolist() == [False, False, False, True]
    assert rse.cells_touching_zone(np.array([[0, 0]]), RES, (0.025, 1.0, 0.0, 1.0)).tolist() == [True]  # edge shared


# --- the masker (C3c-2 D5) ---------------------------------------------------------------------------------------------
def _scan(ranges, *, stamp=1.0, base=(0.0, 0.0, 0.0), amin=0.0, inc=math.pi / 2, rmin=0.1, rmax=12.0):
    return LinkScan(scan_id=1, stamp_s=stamp, odom_from_base=base, ranges_m=np.asarray(ranges, float),
                              angle_min_rad=amin, angle_increment_rad=inc, range_min_m=rmin, range_max_m=rmax)


def test_a_beam_is_masked_when_its_karto_end_is_in_its_chains_dilated_cells():
    """Beam 0 ends at (2.0, 0) in a dilated cell; beam 1 at (0, 2.0) does not; beam 2 at the threshold has no end
    (Karto clips it, no hit); beam 3 is NaN."""
    chain = _chain()
    dilated = {"first": rse.dilate_cells(np.array([[40, 0], [140, 0]]))}
    m = rse.Masker({"first": chain}, dilated, RES, laser=(0.0, 0.0, 0.0), max_laser_range=8.0,
                   origin_cur=(0.0, 0.0, 0.0))
    s = _scan([2.0, 2.0, 8.0, np.nan], inc=math.pi / 2)
    assert m.beams(s, 0) == [0]
    assert m.laser == se.KartoLaser(range_min=float(np.float32(0.1)), range_max=12.0, threshold=8.0)
    # the laser model is the first scan's (slam_toolbox's makeLaser): a later scan with range_max 6 is judged on 12
    assert m.beams(_scan([7.0], rmax=6.0), 0) == [0]
    assert m.laser.range_max == 12.0


def test_the_mask_follows_the_laser_mount_and_the_chain():
    """The laser 0.5 m ahead of base_link and a chain whose map is 1 m along x from the site: a 1.5 m beam from base
    (0, 0) ends at site x 3.0."""
    chain = _chain(P=(1.0, 0.0, 0.0))
    m = rse.Masker({"first": chain}, {"first": np.array([[60, 0]])}, RES, laser=(0.5, 0.0, 0.0), max_laser_range=12.0,
                   origin_cur=(0.0, 0.0, 0.0))
    assert m.beams(_scan([1.5]), 0) == [0]
    assert m.beams(_scan([1.4]), 0) == []


def test_a_range_at_the_scans_limits_is_not_masked():
    chain = _chain()
    dilated = {"first": rse.dilate_cells(np.array([[2, 0], [240, 0]]))}
    m = rse.Masker({"first": chain}, dilated, RES, laser=(0.0, 0.0, 0.0), max_laser_range=12.0,
                   origin_cur=(0.0, 0.0, 0.0))
    assert m.beams(_scan([0.1], rmin=0.1), 0) == []  # r <= range_min: Karto skips it
    assert m.beams(_scan([12.0]), 0) == []  # r >= range_max
    assert m.beams(_scan([11.9999995]), 0) == []  # r < threshold - 1e-6 fails: no end


# --- the 0.25 s samples (plan 2.3-1) -----------------------------------------------------------------------------------
def test_the_samples_are_the_first_scan_at_or_after_each_quarter_second():
    times = [0.0, 0.1, 0.24, 0.25, 0.26, 0.9, 0.95, 1.0]
    assert rse.sample_indices(times, start_s=0.0, every_s=0.25) == [0, 3, 5, 7]


# --- auto entries --------------------------------------------------------------------------------------------------------
def _person_map(F=(0.0, 0.0, 0.0)):
    """A 2 x 2 m first map at the origin, a 0.3 m blob of occupied cells at (1.5, 1.5) passed 20 times with 2 hits."""
    grid = se.KartoGrid(offset=(0.0, 0.0), resolution=RES, width=40, height=40)
    values = np.zeros((40, 40), np.int8)
    passes = np.full((40, 40), 20, np.int64)
    hits = np.zeros_like(passes)
    blob = np.zeros((40, 40), bool)
    blob[28:34, 28:34] = True  # 6 cells: 0.3 m (+ one cell)
    values[blob], hits[blob] = 100, 2
    return grid, values, se.Counts(passes=passes, hits=hits), blob


def test_an_auto_entry_is_a_person_sized_component_carried_to_the_site():
    grid, values, counts, blob = _person_map()
    F = (1.0, -0.5, 0.0)
    entries = rse.auto_entries(values, grid, counts, F, zone=(-10.0, -9.0, -10.0, -9.0), res=RES, map_id="m" * 64)
    assert len(entries) == 1
    e = entries[0]
    assert e["source"] == "auto" and e["chain"] == "first" and e["map_id"] == "m" * 64
    got = sorted(map(tuple, e["cells"]))
    want = sorted((int(c) + 20, int(r) - 10) for r, c in np.argwhere(blob))  # x + 1.0 m, y - 0.5 m
    assert got == want
    assert e["centre"] == pytest.approx([1.0 + 30.5 * RES, -0.5 + 30.5 * RES])


def test_an_auto_component_inside_the_zone_is_left_alone():
    grid, values, counts, _ = _person_map()
    F = (1.0, 0.0, 0.0)
    # the zone is in the site frame: the blob is at site (2.4..2.65, 1.4..1.65)
    assert rse.auto_entries(values, grid, counts, F, zone=(2.0, 3.0, 1.0, 2.0), res=RES, map_id="m" * 64) == []
    assert len(rse.auto_entries(values, grid, counts, (0.0, 0.0, 0.0), zone=(2.0, 3.0, 1.0, 2.0), res=RES,
                                map_id="m" * 64)) == 1


def test_an_auto_entry_carried_onto_another_occupied_cell_is_dropped():
    """Codex C3c-2 round 4 (a): isolated on the first map's grid (one free cell around it) is not enough -- carried
    through a turned F, a cell two away can land next to the blob; the dilated entry would then erase it, so the
    entry is dropped. Every outer cell two away is tried; the ones whose carried cell the dilated entry covers drop
    the entry, the rest keep it (and at least one of each happens at this yaw)."""
    grid, values, counts, blob = _person_map()
    F = (0.3, -0.2, 0.37)
    site_of = lambda v: rse.auto_entries(v, grid, counts, F, zone=(-10.0, -9.0, -10.0, -9.0), res=RES,
                                         map_id="m" * 64)
    alone = site_of(values)
    assert len(alone) == 1
    covered = {tuple(c) for c in rse.dilate_cells(alone[0]["cells"])}
    ring2 = [(r, c) for r in range(26, 36) for c in range(26, 36) if r in (26, 35) or c in (26, 35)]
    seen = set()
    for r, c in ring2:
        v = values.copy()
        v[r, c] = 100
        one = np.full(values.shape, se.UNKNOWN, np.int8)
        one[r, c] = se.OCC
        lands = {tuple(x) for x in rse._lattice_cells(alone_site(grid, F), se.occupied(se.carry(one, grid, F,
                                                                                                alone_site(grid, F))))}
        hit = bool(lands & covered)
        seen.add(hit)
        assert (site_of(v) == []) is hit, (r, c)
    assert seen == {True, False}


def alone_site(grid, F):
    """The site lattice ``auto_entries`` builds for the first grid (corners through F, margin 2)."""
    lat = se.Lattice(RES, 0, 0, grid.width, grid.height, phase=grid.offset)
    x, y = lat.centres()
    corners = [rse.compose(tuple(F), (cx, cy, 0.0)) for cx in (x.min(), x.max()) for cy in (y.min(), y.max())]
    return se.Lattice.covering(RES, min(p[0] for p in corners), max(p[0] for p in corners),
                               min(p[1] for p in corners), max(p[1] for p in corners), margin=2)


def test_the_check_lattices_span_the_references_beyond_a_small_final_grid():
    """Codex C3c-2 round 5 P2: a mask can make the final grid smaller than the first map carried by the fit or the
    control; the check's lattice (the final grid's phase) spans both, the refit's (the control's phase) the first."""
    final = se.KartoGrid(offset=(0.0, 0.0), resolution=RES, width=20, height=20)      # 1 x 1 m
    first = se.KartoGrid(offset=(-3.0, -2.0), resolution=RES, width=160, height=100)   # 8 x 5 m
    control = se.KartoGrid(offset=(-1.02, -0.97), resolution=RES, width=80, height=60)
    F = (0.4, -0.3, 0.2)
    zone = (0.2, 0.6, 0.2, 0.6)
    lat, clat = rse.check_lattices(final, zone, first, F, control)
    first_corners = [(x, y) for x in se.carried_box(first, F)[:2] for y in se.carried_box(first, F)[2:]]
    ctl = se.grid_box(control)
    assert all(lat.covers(*p) for p in first_corners + [(x, y) for x in ctl[:2] for y in ctl[2:]])
    assert all(clat.covers(*p) for p in first_corners)
    assert lat.phase == final.offset and clat.phase == control.offset
    lat, clat = rse.check_lattices(final, zone, first, F, None)  # no mask: no control
    assert clat is None and all(lat.covers(*p) for p in first_corners)


# --- hand entries and the assembly ------------------------------------------------------------------------------------
def test_a_hand_rectangle_is_every_site_cell_its_square_meets():
    edit = {"kind": rse.MASK_EDIT_KIND, "rects": [{"build": 1, "rect": [0.0, 0.1, 0.0, 0.05], "at": "2026-12-05T00:00"}]}
    entries = rse.manual_entries(edit, RES, {1: "j" * 64})
    assert len(entries) == 1 and entries[0]["chain"] == "b1" and entries[0]["map_id"] == "j" * 64
    assert sorted(map(tuple, entries[0]["cells"])) == [(i, j) for i in range(0, 3) for j in range(0, 2)]


@pytest.mark.parametrize("raw,why", [
    (b"{", "mask_edit_unreadable"),
    (b'{"kind": "other", "rects": []}', "mask_edit_unreadable"),
    (b'{"kind": "survey_mask_edit/1", "rects": [{"build": 0, "rect": [0, 1, 0, 1], "at": "t"}]}', "mask_edit_unreadable"),
    (b'{"kind": "survey_mask_edit/1", "rects": [{"build": 1, "rect": [1, 0, 0, 1], "at": "t"}]}', "mask_edit_unreadable"),
    (b'{"kind": "survey_mask_edit/1", "rects": [{"build": 1, "rect": [0, 1, 0, "x"], "at": "t"}]}', "mask_edit_unreadable"),
    (b'{"kind": "survey_mask_edit/1", "rects": [{"build": 1, "rect": [-3, -1.5, 0, 1], "at": "t"}]}', "mask_inside_zone"),
])
def test_a_hand_edit_is_refused_before_the_build_is_reserved(raw, why):
    edit, problem = rse.read_mask_edit(raw, zone=(-1.5, 8.5, -2.5, 2.5), k=2)
    assert edit is None and problem.startswith(why)


def test_a_hand_edit_names_only_earlier_builds():
    raw = b'{"kind": "survey_mask_edit/1", "rects": [{"build": 2, "rect": [-3, -2, 3, 4], "at": "t"}]}'
    assert rse.read_mask_edit(raw, zone=(-1.5, 8.5, -2.5, 2.5), k=2)[1].startswith("mask_edit_unreadable")
    edit, problem = rse.read_mask_edit(raw, zone=(-1.5, 8.5, -2.5, 2.5), k=3)
    assert problem is None and edit["rects"][0]["build"] == 2


def test_the_mask_is_dilated_per_chain_and_refused_where_it_touches_the_zone():
    zone = (1.0, 2.0, -1.0, 1.0)
    far = {"source": "auto", "chain": "first", "map_id": "a" * 64, "cells": [[0, 0]]}
    near = {"source": "manual", "chain": "b1", "map_id": "b" * 64, "cells": [[19, 0]], "rect": [0.95, 0.95, 0, 0]}
    mask, refusal = rse.assemble(3, [far], zone=zone, res=RES, chains={"first": {}}, header={})
    assert refusal is None and not mask["empty"] and len(mask["dilated"]["first"]) == 9
    mask, refusal = rse.assemble(3, [far, near], zone=zone, res=RES, chains={"first": {}, "b1": {}}, header={})
    assert mask is None and refusal["build"] == 3
    touching = refusal["touching"]
    assert {t["chain"] for t in touching} == {"b1"} and all(t["sources"] == [{"source": "manual", "map_id": "b" * 64}]
                                                            for t in touching)
    assert sorted(t["xy"][0] for t in touching) == pytest.approx([1.0] * 3)  # the dilated column at i = 20


def test_an_empty_mask_has_no_chains():
    mask, refusal = rse.assemble(1, [], zone=(1.0, 2.0, -1.0, 1.0), res=RES, chains={}, header={"x": 1})
    assert refusal is None and mask["empty"] and mask["dilated"] == {} and mask["chains"] == {} and mask["x"] == 1
    assert mask["kind"] == rse.MASK_KIND and mask["build"] == 1
