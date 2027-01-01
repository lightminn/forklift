"""The mixed rounds (test_pallet_round_mixed_hil.py) on the map a look round for it leaves, where the others drive on the room as it is:
the explorer is driven through the empty room on paper, and a grid is counted from what its scans met and passed. What it never saw
stays unknown, and the walls are as wide as the places the scans were laid at are out.

How far those are out (``OUT``) is taken so that the match's answers from its several starts lie as far apart as on the truck's own maps
(``spread_m`` of its drives on 2026-12-28 to 30, 3584 looks: half of them under 1 to 5 mm, 90 % under 5 to 19 mm, 99 % under 30 to 36 mm);
here under 0 to 24 mm and 1 to 29 mm in six rooms, a little worse; on the room as it is they all meet. ``ROUND_MAP_OUT`` ("0.015:0.0044") lays them worse. Nothing here bends the map as a whole."""

import hashlib
import io
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest
import test_goto_drive_hil as hil
import test_pallet_round_hil as rounds
import test_pallet_round_mixed_hil as mixed
from test_goto_drive_hil import bscan_t, mcu_model, run  # noqa: F401

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "unit" / "survey"))
from room_sim import FOOTPRINT, Room  # noqa: E402
from room_sim import run as look_round  # noqa: E402

from forklift_core.localization import slam_map  # noqa: E402
from forklift_core.planning.hybrid_astar import PlannerConfig  # noqa: E402
from forklift_core.survey.explore import ExploreConfig, Explorer  # noqa: E402

OUT = tuple(float(v) for v in os.environ.get("ROUND_MAP_OUT", "0.003:0.0005").split(":"))  # m, rad (1 sigma): where a scan is laid on the map from where it was taken
APART = 0.3  # m between the scans the map keeps
MET = 0.1  # of the beams into a cell, those that ended in it: occupied (Karto's)
TWICE = 2  # beams into a cell before it is called either
PLANNER = PlannerConfig(curvature_limit_inv_m=0.252, clearance_m=0.10, max_expansions=20000, primitive_length_m=0.5,
                        obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp")
LOOKS = ExploreConfig(time_budget_s=1e6, path_budget_m=300.0, plan_deadline_s=5.0, home_in_bounds=True, zone_inset_per_m=0.05, zone_inset_max_m=0.6)


def looked_round(walls):
    """(the room without its walls' outsides, the rear axle's places the scans were taken at, the explorer)."""
    edge = 0.04  # the two cells of its own round the room
    room = Room(mixed.LEFT_RIGHT[0] - edge, mixed.LEFT_RIGHT[1] + edge, mixed.LOW - edge, mixed.TOP + edge, boxes=[_cut(b) for b in walls])
    zone = (*mixed.LEFT_RIGHT, mixed.LOW, mixed.TOP)
    ex, path, _ = look_round(room, zone, (0.0, 0.0, 0.0), lambda z, s, h: Explorer(z, s, FOOTPRINT, PLANNER, LOOKS, home_rear=h),
                             max_steps=240, look_every_m=1.0, return_look_every_m=3.0)
    taken = [path[0]]
    for p in path[1:]:
        if math.dist(p[:2], taken[-1][:2]) >= APART or abs(math.remainder(p[2] - taken[-1][2], math.tau)) >= 0.3:
            taken.append(p)
    return room, taken, ex


def _cut(box):
    a0, a1, b0, b1 = box
    (lo, hi), low, top = mixed.LEFT_RIGHT, mixed.LOW, mixed.TOP
    return min(max(a0, lo), hi), max(min(a1, hi), lo), min(max(b0, low), top), max(min(b1, top), low)


def counted(room, taken, seed):
    """(grid, x0, y0): -1 never seen, 0 free, 100 met, from the scans as they are laid."""
    rng, res = np.random.default_rng(seed), hil.RES
    x0, y0 = mixed.LEFT_RIGHT[0] - 0.6 - rng.uniform(0.0, res), mixed.LOW - 0.6 - rng.uniform(0.0, res)  # a wall falls anywhere in its cell
    w, h = (int(round((b - a + 1.2) / res)) for a, b in (mixed.LEFT_RIGHT, (mixed.LOW, mixed.TOP)))
    into, met = np.zeros(h * w, np.int64), np.zeros(h * w, np.int64)
    for pose in taken:
        (lx, ly, yaw), r, a0, da = room.scan(pose)
        dx, dy, dth = rng.normal(0.0, OUT[0]), rng.normal(0.0, OUT[0]), rng.normal(0.0, OUT[1])
        ok = np.isfinite(r)
        a, r = (yaw + dth + a0 + da * np.arange(len(r)))[ok], r[ok]
        t = np.arange(0.0, 12.0, res / 2)
        on = t[None] < r[:, None]
        x, y = lx + dx + np.cos(a)[:, None] * t[None], ly + dy + np.sin(a)[:, None] * t[None]
        cell = np.floor((y - y0) / res).astype(np.int64) * w + np.floor((x - x0) / res).astype(np.int64)
        inside = on & (x >= x0) & (x < x0 + w * res) & (y >= y0) & (y < y0 + h * res)
        beam = np.broadcast_to(np.arange(len(r))[:, None], cell.shape)
        into += np.bincount(np.unique(beam[inside] * (h * w) + cell[inside]) % (h * w), minlength=h * w)
        ex, ey = lx + dx + np.cos(a) * r, ly + dy + np.sin(a) * r
        ends = (np.floor((ey - y0) / res).astype(np.int64) * w + np.floor((ex - x0) / res).astype(np.int64))
        ends = ends[(ex >= x0) & (ex < x0 + w * res) & (ey >= y0) & (ey < y0 + h * res)]
        met += np.bincount(ends, minlength=h * w)
        into += np.bincount(ends, minlength=h * w)
    grid = np.full(h * w, -1, np.int8)
    seen = into >= TWICE
    grid[seen] = np.where(met[seen] > MET * into[seen], 100, 0)
    return grid.reshape(h, w), x0, y0


def bundle_of(grid, x0, y0):
    def write(folder):
        folder.mkdir(parents=True)
        buf = io.BytesIO()
        np.savez(buf, data=grid, origin=np.asarray((x0, y0, 0.0)), resolution_m=np.float64(hil.RES))
        for name, raw in (("grid.npz", buf.getvalue()), ("map.posegraph", b"graph"), ("map.data", b"data")):
            (folder / name).write_bytes(raw)
        hashes = {n: hashlib.sha256((folder / n).read_bytes()).hexdigest() for n in slam_map.BUNDLE_FILES}
        map_id = slam_map.map_id_of(hashes)
        (folder / "manifest.json").write_text(json.dumps({"format": slam_map.FORMAT, "files": hashes, "map_id": map_id}))
        return map_id
    return write


@pytest.mark.slow
@pytest.mark.parametrize("number", range(int(mixed.LAST[0]), int(mixed.LAST[-1]) + 1))
def test_a_mixed_round_on_the_map_a_look_round_left(run, tmp_path, monkeypatch, number):  # noqa: F811
    case, drop, blocks = mixed.drawn(number)
    monkeypatch.setitem(rounds.DROPS, case[4], drop)
    face, mark, goes = mixed.before(case[0]), None, (drop[0], drop[1], math.radians(drop[2]))
    mark = mixed.off(face, *case[1])
    room, taken, ex = looked_round(bscan_t.WALLS + mixed.cleared(face, mark, goes, room=blocks))
    grid, x0, y0 = counted(room, taken, number)
    (tmp_path / "logs").mkdir(exist_ok=True)
    np.savez_compressed(tmp_path / "logs" / "map.npz", grid=grid, x0=x0, y0=y0)
    print("SURVEYED", number, ex.end, len(taken), "scans", "unknown", round(float((grid[12:-12, 12:-12] < 0).mean()), 3), flush=True)
    monkeypatch.setattr(hil, "write_bundle", bundle_of(grid, x0, y0))
    a, cam, ev = rounds.round_(run, tmp_path, case, room=blocks, seed=number, zone=mixed.WHOLE)
    rounds.judge(a, cam, ev)


def test_the_map_of_a_look_round_has_its_walls_and_leaves_what_it_did_not_see():
    """One scan: the floor before the block free, its face met within 10 cm, what stands behind it unknown."""
    room = Room(mixed.LEFT_RIGHT[0] - 0.04, mixed.LEFT_RIGHT[1] + 0.04, mixed.LOW - 0.04, mixed.TOP + 0.04, boxes=[(2.0, 2.6, -0.5, 0.5)])
    grid, x0, y0 = counted(room, [(0.0, 0.0, 0.0)] * 3, 1)

    def at(x, y):
        return grid[int((y - y0) / hil.RES), int((x - x0) / hil.RES)]
    assert at(1.2, 0.0) == 0 and at(3.5, 0.0) == -1
    row = int((0.0 - y0) / hil.RES)
    met = x0 + (np.flatnonzero(grid[row, int((0.5 - x0) / hil.RES):] == 100)[0] + int((0.5 - x0) / hil.RES) + 0.5) * hil.RES
    assert abs(met - 2.0) < 0.1
