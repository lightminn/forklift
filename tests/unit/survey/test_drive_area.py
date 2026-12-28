"""Where the truck may be sent on a survey map (docs/plans/2026-12-22-drive-area-whole-map.md): the whole map, not the
site record's zone, but not where the build erased something outside that zone."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import drive_map_fixture as fx  # noqa: E402

from forklift_core.planning.geometry import Footprint  # noqa: E402
from forklift_core.survey import drive_map_file as dmf  # noqa: E402
from forklift_core.survey import goto  # noqa: E402
from forklift_core.survey import permit_fallback as pf  # noqa: E402

RES = 0.05
ORIGIN = (-3.02, -4.01, 0.0)  # off the site's own cells, as a Karto grid is
DATA = np.zeros((160, 240), np.int8)  # 12 x 8 m, all free: x -3.02..8.98, y -4.01..3.99
BLOB = [(i, j) for i in range(118, 123) for j in range(-2, 3)]  # site cells round (6.0, 0.0), outside fx.ZONE


def area(tmp_path, **kw):
    folder = fx.make_build(tmp_path, **kw)
    r = dmf.judge_build(folder, 1, fx.read_bundle)
    path = tmp_path / dmf.FILE
    meta = dmf.write_drive_map(r, path)
    return r, dmf.drive_area(meta, path, DATA, ORIGIN, RES), meta, path


def at(x, y):
    return int((y - ORIGIN[1]) // RES), int((x - ORIGIN[0]) // RES)


def test_the_whole_map_with_the_erased_place_named_and_the_file_as_it_was(tmp_path):
    r, (zone, erased), meta, path = area(tmp_path, erased=[BLOB])
    assert zone == pytest.approx((-3.02, 8.98, -4.01, 3.99))
    assert meta["zone"] == fx.ZONE and dmf.report_problem(meta, path) is None  # the survey's own zone, bound
    assert erased[at(6.0, 0.0)] and erased[at(5.89, -0.11)] and erased[at(6.11, 0.11)]
    assert not erased[at(5.8, 0.0)] and not erased[at(6.0, 0.25)]
    assert 25 <= erased.sum() <= 36  # every cell an erased one overlaps
    assert r["warnings"] == []


def test_every_chain_of_the_mask_counts_and_one_off_the_grid_is_no_error(tmp_path):
    _r, (_zone, erased), *_ = area(tmp_path, erased=[BLOB, [(100, 60), (-900, 5), (900, 900)]])
    assert erased[at(6.0, 0.0)] and erased[at(5.0, 3.0)]


def test_a_cell_in_the_survey_zone_stays_as_the_map_has_it(tmp_path):
    """Lead 2026-12-22: what is erased inside the site record's zone stays free (the build itself refuses such a mask)."""
    _r, (_zone, erased), *_ = area(tmp_path, erased=[[(70, 0), (71, 0), (20, 0)]])  # x 3.5 is the zone's edge
    assert not erased[at(1.0, 0.0)] and not erased[at(3.47, 0.0)] and erased[at(3.55, 0.0)]


@pytest.mark.parametrize("why", ["no mask", "changed mask", "another build's", "no erase block"])
def test_without_the_builds_own_mask_it_is_the_survey_zone_with_a_warning(tmp_path, why):
    folder = fx.make_build(tmp_path, erased=None if why == "no mask" else [BLOB])
    mask, report = folder / "b1" / "mask.json", folder / "site_survey_b1.json"
    if why == "changed mask":
        mask.write_bytes(mask.read_bytes() + b" ")
    elif why == "another build's":
        raw = mask.read_bytes().replace(b'"build": 1', b'"build": 2')
        mask.write_bytes(raw)
        rep = json.loads(report.read_text())
        rep["erase"]["evidence"]["mask_sha256"] = dmf.hashlib.sha256(raw).hexdigest()
        report.write_text(json.dumps(rep))
    elif why == "no erase block":
        rep = json.loads(report.read_text())
        rep["erase"].pop("evidence")
        report.write_text(json.dumps(rep))
    r = dmf.judge_build(folder, 1, fx.read_bundle)
    if r["drivable"]:
        assert [w["what"] for w in r["warnings"]][-1:] == [dmf.AREA_ZONE_ONLY]
    raw = report.read_bytes()
    meta = {"zone": fx.ZONE, "report": str(report), "report_sha256": dmf.hashlib.sha256(raw).hexdigest()}
    assert dmf.drive_area(meta, tmp_path / dmf.FILE, DATA, ORIGIN, RES) == (tuple(fx.ZONE), None)


def test_a_cell_the_build_emptied_past_its_mask_is_blocked(tmp_path):
    """Codex area r1 P1: the beams are chosen with the mask's chain and mapped with the final graph, and a supplement
    clears what no mask names -- the erase check's own cells of the final grid say where."""
    out, inside = at(7.02, 2.01), at(1.0, 0.0)
    r, (_zone, erased), *_ = area(tmp_path, erased=[BLOB], removed=[out, inside])
    assert erased[out] and erased[at(6.0, 0.0)] and erased.sum() == 1 + area_of_blob(tmp_path)
    assert not erased[inside]  # the survey zone stays as the map has it
    assert r["warnings"] == []


def area_of_blob(tmp_path):
    return area(tmp_path / "blob", erased=[BLOB])[1][1].sum()


@pytest.mark.parametrize("removed", [None, [("a", 1)]])
def test_a_build_that_does_not_say_what_it_emptied_keeps_the_survey_zone_with_a_warning(tmp_path, removed):
    """Codex area r2 P1: a wall it emptied away from its mask would be driven over as free floor."""
    r, (zone, erased), *_ = area(tmp_path, erased=[BLOB], removed=removed)
    assert r["drivable"] and [w["what"] for w in r["warnings"]] == [dmf.AREA_ZONE_ONLY]
    assert zone == tuple(fx.ZONE) and erased is None


def test_a_build_from_before_that_erased_nothing_has_the_whole_map(tmp_path):
    r, (zone, erased), *_ = area(tmp_path, removed=None)
    assert r["warnings"] == [] and zone[1] == pytest.approx(8.98) and not erased.any()


@pytest.mark.parametrize("name", ["suspects_before", "supplement_cleared_other"])
def test_a_build_from_before_with_a_supplement_keeps_the_survey_zone(tmp_path, name):
    rep = fx.report()
    rep["erase"][name] = []
    r, (zone, erased), *_ = area(tmp_path, rep=rep, removed=None)
    assert zone == tuple(fx.ZONE) and erased is None and [w["what"] for w in r["warnings"]] == [dmf.AREA_ZONE_ONLY]


def test_a_cell_emptied_at_the_zones_edge_is_the_zones_as_the_build_counts_it(tmp_path):
    """Codex area r2 P2: a Karto cell's centre is origin + index x res; half a cell more took one just outside the
    zone's near edge for the zone's, and left it free."""
    x0 = fx.ZONE[0]
    col = int(np.ceil((x0 - ORIGIN[0]) / RES)) - 1  # its centre by the build's count is short of the zone's edge
    assert ORIGIN[0] + col * RES < x0 < ORIGIN[0] + (col + 0.5) * RES
    row = at(0.0, 0.0)[0]
    _r, (_zone, erased), *_ = area(tmp_path, erased=[BLOB], removed=[(row, col), (row, col + 1)])
    assert erased[row, col] and not erased[row, col + 1]


def test_the_area_has_one_id_and_any_other_area_another(tmp_path):
    _r, (zone, erased), *_ = area(tmp_path, erased=[BLOB])
    m = goto.DriveMap(DATA, ORIGIN, RES, zone, fx.MAP, erased)
    assert m.area_id == dmf.area_id(fx.MAP, zone, erased) == goto.DriveMap(DATA, ORIGIN, RES, zone, fx.MAP, erased).area_id
    more = erased.copy()
    more[0, 0] = True
    others = [goto.DriveMap(DATA, ORIGIN, RES, tuple(fx.ZONE), fx.MAP), goto.DriveMap(DATA, ORIGIN, RES, zone, fx.MAP),
              goto.DriveMap(DATA, ORIGIN, RES, zone, fx.MAP, more), goto.DriveMap(DATA, ORIGIN, RES, zone, "b", erased),
              goto.DriveMap(DATA, ORIGIN, RES, zone, fx.MAP, np.zeros_like(erased))]
    assert len({m.area_id, *(o.area_id for o in others)}) == 6


def _dmap(tmp_path, blob=BLOB):
    _r, (zone, erased), *_ = area(tmp_path, erased=[blob])
    return goto.DriveMap(DATA, ORIGIN, RES, zone, fx.MAP, erased)


def test_the_planner_goes_past_the_survey_zone_and_round_the_erased_place(tmp_path):
    from test_goto import FP, PLANNER

    m = _dmap(tmp_path)
    row, col = at(6.0, 0.0)
    assert m.grid().occupied[col, row] and not m.grid().occupied[at(7.5, 0.0)[1], at(7.5, 0.0)[0]]
    assert len(m.wall_points()) == 0  # no wall for the match
    s = goto.snap_goal(m, FP, PLANNER, (0.0, 0.0, 0.0), (7.0, 2.0), 0.0)
    assert s.reason == "as_clicked" and s.plan.success  # outside the survey zone (x to 3.5, y to 1.5)
    s = goto.snap_goal(m, FP, PLANNER, (0.0, 0.0, 0.0), (6.0, 0.0), 0.0)
    assert s.pose is None or s.moved_m > 0.2  # not onto the erased place
    zoned = goto.DriveMap(DATA, ORIGIN, RES, tuple(fx.ZONE), fx.MAP)
    s = goto.snap_goal(zoned, FP, PLANNER, (0.0, 0.0, 0.0), (7.0, 2.0), 0.0)
    assert s.reason != "as_clicked"  # as it was


def test_erased_cells_are_the_grids_and_closed(tmp_path):
    with pytest.raises(ValueError, match="erased"):
        goto.DriveMap(DATA, ORIGIN, RES, (0, 1, 0, 1), "", np.zeros((2, 2), bool))
    m = _dmap(tmp_path)
    with pytest.raises(ValueError):
        m.erased[0, 0] = True


def test_the_permits_fallback_does_not_call_an_erased_cell_free():
    from test_permit_fallback import BESIDE, ij, live, run, survey

    from forklift_core.perception.obstacle_grid import FREE, UNKNOWN

    snap, m = live(), survey()
    i, j = ij(snap, *BESIDE)
    assert run(snap, m).snapshot.state[i, j] == FREE
    gone = np.zeros(m.data.shape, bool)
    r, c = int((BESIDE[1] - m.origin[1]) / RES), int((BESIDE[0] - m.origin[0]) / RES)
    gone[r - 1:r + 2, c - 1:c + 2] = True
    e = goto.DriveMap(m.data, m.origin, RES, m.zone, "", gone)
    out = run(snap, e)
    assert out.snapshot.state[i, j] == UNKNOWN and out.occupied == 0  # not a wall either
    assert not pf.map_walls(snap, (0.0, 0.0, 0.0), Footprint(1.29, 0.17, 0.36), e, (0.0, 0.0, 0.0)).any()


def test_a_wall_two_rows_deep_loses_its_near_row_and_one_free_on_both_sides_none():
    data = np.zeros((12, 12), np.int8)
    data[0], data[1:3] = -1, 100  # a face in two rows, nothing known behind it
    data[6:8, 2:10] = 100  # a board, free on both sides
    data[10, 5] = 100  # a pole
    got = goto.DriveMap(data, (0.0, 0.0, 0.0), 0.05, (0.0, 0.6, 0.0, 0.6), "m").thinned().data
    assert (got[1] == 100).all() and (got[2] == 0).all() and (got[0] == -1).all()
    assert (got[6:8, 3:9] == 100).all() and got[10, 5] == 100
