"""Drive to a spot (a): the strict permit reads the survey map for the band the LiDAR cannot see
(docs/plans/2026-12-22-goto-permit-survey-fallback.md 2).

While the goto client drives, the bridge's permit is strict: every cell a stop arc sweeps must be freshly FREE on the
live scan. Next to the truck there are always cells no beam cleared -- directions with no return, and the edge the pose
error takes off what was cleared -- so a standing truck was refused on ``unknown`` (2026-12-21: at every place of the
survey). Here an UNKNOWN cell in a band round the outline the permit checks takes the survey map's value:

- OCCUPIED when any survey cell under its square (grown by its error margin) is a wall -- only ever a block more;
- FREE when every survey cell there is free, the square and its margin lie inside the survey zone and the map, the
  margin is within the cap, the caller allows FREE (a held fix) and the cell was not seen OCCUPIED since the goto took
  the truck;
- UNKNOWN otherwise.

What the LiDAR saw (FREE, OCCUPIED, RETAINED) is never replaced, and the source snapshot is never written. Frames:
the layer's odometry (the snapshot, rows = x) and the survey map (``DriveMap``, rows = y)."""

from __future__ import annotations

import dataclasses
import itertools
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from forklift_core.control.drive_permission import in_shape, parts_of, shape_cells
from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, UNKNOWN
from forklift_core.survey.goto import OCCUPIED_MIN

EDGE = 1e-6  # of a survey cell: a box edge this near a cell's edge touches it


@dataclass(frozen=True)
class FallbackConfig:
    enabled: bool
    band_m: float  # the permit's outline (to the fork tips) grown by this (shape_cells' overlap rule)
    m0_m: float  # the position error right after an accepted look
    theta0_rad: float  # ... and its heading error
    bias_inv_m: float  # the encoder curvature bias the error grows with since the look
    margin_max_m: float  # a cell whose margin passes this is not freed
    path_max_m: float  # no cell is freed this far past the look
    memory_path_m: float = math.inf  # a cell seen OCCUPIED is never freed for this much driving after
    unseen_blocks: bool = True  # the strict permit; False: only what was seen, and the map's walls, hold the truck
    estimated: bool = False  # m0 or theta0 not measured: the console says so, the fallback runs all the same
    bounds: dict | None = field(default=None, compare=False)  # the settings' values and sources, for the record


def _number(v, key) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not (math.isfinite(v) and v >= 0.0):
        raise ValueError(f"goto permit fallback: {key} must be a finite non-negative number")
    return float(v)


def _flag(v, key) -> bool:
    if not isinstance(v, bool):
        raise ValueError(f"goto permit fallback: {key} must be true or false")
    return v


def load_config(path, *, real: bool) -> FallbackConfig:
    """The settings file with the ``real`` truck's look bounds or the ``model``'s. A bound that is not measured is an
    estimate: it is said and recorded, never a reason not to run (lead decision 2026-12-22)."""
    import yaml

    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    which = "real" if real else "model"
    b = raw["bounds"][which]
    kept = {"which": which}
    for k in ("m0_m", "theta0_deg", "bias_inv_m"):
        v = b[k]
        if not isinstance(v, dict) or not isinstance(v.get("source"), str):
            raise ValueError(f"goto permit fallback: {which}.{k} must be {{value, measured, source}}")
        kept[k] = {"value": _number(v.get("value"), f"{which}.{k}"),
                   "measured": _flag(v.get("measured"), f"{which}.{k}.measured"), "source": v["source"]}
    kept["margin_max_m"] = _number(b["margin_max_m"], f"{which}.margin_max_m")
    return FallbackConfig(enabled=_flag(raw["enabled"], "enabled"), band_m=_number(raw["band_m"], "band_m"),
                          m0_m=kept["m0_m"]["value"], theta0_rad=math.radians(kept["theta0_deg"]["value"]),
                          bias_inv_m=kept["bias_inv_m"]["value"], margin_max_m=kept["margin_max_m"],
                          path_max_m=_number(raw["path_max_m"], "path_max_m"),
                          memory_path_m=_number(raw["memory_path_m"], "memory_path_m"),
                          unseen_blocks=_flag(raw.get("unseen_blocks", False), "unseen_blocks"),
                          estimated=not (kept["m0_m"]["measured"] and kept["theta0_deg"]["measured"]), bounds=kept)


def margin_m(cfg: FallbackConfig, path_m: float, r_m):
    """``m0 + theta0 (s + r) + b s^2 / 2 + b s r``: the error at a point ``r`` from the rear axle after ``s`` of path
    since the look (plan 2.5); ``r_m`` a number or an array."""
    s, r = float(path_m), r_m
    return cfg.m0_m + cfg.theta0_rad * (s + r) + cfg.bias_inv_m * s * s / 2 + cfg.bias_inv_m * s * r


def compose(a, b):
    x, y, t = a
    return (x + b[0] * math.cos(t) - b[1] * math.sin(t), y + b[0] * math.sin(t) + b[1] * math.cos(t), t + b[2])


def invert(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (-x * c - y * s, x * s - y * c, -t)


def map_from_layer(corr, rear_wheel, rear_layer):
    """``map <- layer = corr o (wheel <- rear now) o inverse(layer <- rear now)``: both poses of this cycle's rear axle
    (plan 2.4)."""
    return compose(compose(corr, rear_wheel), invert(rear_layer))


@dataclass(frozen=True)
class Substitution:
    snapshot: object  # the source itself when nothing changed
    free: int
    occupied: int
    refused: int  # survey-free cells kept UNKNOWN by a rule (margin, zone or map edge, the memory, FREE not allowed)
    cells: tuple = ()  # (i, j, new state) of every changed cell


def _wholly_inside(snapshot, cells, pose, shape) -> np.ndarray:
    res = snapshot.resolution_m
    x0 = snapshot.origin_x_m + cells[:, 0] * res
    y0 = snapshot.origin_y_m + cells[:, 1] * res
    inside = np.zeros(len(cells), dtype=bool)
    for part in parts_of(shape):
        p = np.ones(len(cells), dtype=bool)
        for dx, dy in ((0, 0), (res, 0), (0, res), (res, res)):
            p &= in_shape(x0 + dx, y0 + dy, pose, [part])
        inside |= p
    return inside


def _sums(dmap) -> tuple:
    """(walls, unknown): (h + 1, w + 1) running sums of the survey map's cells, kept with the map. A cell the build
    erased something from is unknown: something stood there."""
    kept = getattr(dmap, "_fallback_sums", None)
    if kept is None:
        d = np.asarray(dmap.data)
        gone = getattr(dmap, "erased", None)
        kept = tuple(np.pad(np.cumsum(np.cumsum(k, axis=0, dtype=np.int32), axis=1), ((1, 0), (1, 0)))
                     for k in (d >= OCCUPIED_MIN, (d < 0) if gone is None else (d < 0) | (gone & (d < OCCUPIED_MIN))))
        object.__setattr__(dmap, "_fallback_sums", kept)  # a frozen dataclass: its data does not change
    return kept


def substitute(snapshot, pose, footprint, own_footprint, cfg: FallbackConfig, dmap, t_map_layer, *, free_ok: bool,
               path_m: float, seen_occupied=None) -> Substitution:
    """The snapshot with the band's UNKNOWN cells given the survey's value (module doc). ``pose``: the rear axle in
    the layer frame; ``footprint``: the outline the permit checks (the band is round it, so the cells beside the forks
    are in it: 2026-12-21, half of the truck's places were held on them), ``own_footprint``: the body's own cells, left
    as they are; ``t_map_layer``: map <- layer; ``seen_occupied``: (nx, ny) bool of cells seen OCCUPIED since the
    goto took the truck (dilated one cell here), or None."""
    if not cfg.enabled:
        return Substitution(snapshot, 0, 0, 0)
    cells, _ = shape_cells(snapshot, pose, footprint, cfg.band_m)
    nx, ny = snapshot.state.shape
    if len(cells):
        cells = cells[(cells[:, 0] >= 0) & (cells[:, 0] < nx) & (cells[:, 1] >= 0) & (cells[:, 1] < ny)]
    if len(cells):
        cells = cells[snapshot.state[cells[:, 0], cells[:, 1]] == UNKNOWN]
    if len(cells):
        cells = cells[~_wholly_inside(snapshot, cells, pose, own_footprint)]
    if not len(cells):
        return Substitution(snapshot, 0, 0, 0)
    res = float(snapshot.resolution_m)
    # the cell squares' corners, layer frame (k, 4) -> map frame
    x0 = snapshot.origin_x_m + cells[:, 0] * res
    y0 = snapshot.origin_y_m + cells[:, 1] * res
    cx = np.stack([x0, x0 + res, x0, x0 + res], axis=1)
    cy = np.stack([y0, y0, y0 + res, y0 + res], axis=1)
    r = np.max(np.hypot(cx - pose[0], cy - pose[1]), axis=1)  # the farthest corner from the rear axle
    m = margin_m(cfg, path_m, r)
    tx, ty, tt = t_map_layer
    c, s = math.cos(tt), math.sin(tt)
    mx = tx + cx * c - cy * s
    my = ty + cx * s + cy * c
    lo_x, hi_x = mx.min(axis=1) - m, mx.max(axis=1) + m
    lo_y, hi_y = my.min(axis=1) - m, my.max(axis=1) + m
    d = np.asarray(dmap.data)
    h, w = d.shape
    mr = float(dmap.resolution_m)
    ox, oy = float(dmap.origin[0]), float(dmap.origin[1])
    zx0, zx1, zy0, zy1 = (float(v) for v in dmap.zone)
    # survey cells whose closed square meets the closed grown box, one only touching its edge too (Codex impl r1
    # P2-9; EDGE: the division's rounding): cols c0..c1, rows r0..r1
    c0 = np.ceil((lo_x - ox) / mr - EDGE).astype(int) - 1
    c1 = np.floor((hi_x - ox) / mr + EDGE).astype(int)
    r0 = np.ceil((lo_y - oy) / mr - EDGE).astype(int) - 1
    r1 = np.floor((hi_y - oy) / mr + EDGE).astype(int)
    in_map = (c0 >= 0) & (r0 >= 0) & (c1 < w) & (r1 < h)
    in_zone = (lo_x >= zx0) & (hi_x <= zx1) & (lo_y >= zy0) & (hi_y <= zy1)
    if seen_occupied is not None:
        seen = np.asarray(seen_occupied, dtype=bool)
        near = np.zeros(len(cells), dtype=bool)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                i, j = cells[:, 0] + di, cells[:, 1] + dj
                ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
                near[ok] |= seen[i[ok], j[ok]]
                near |= ~ok  # past the memory's window: not known, so not freed
    else:
        near = np.zeros(len(cells), dtype=bool)
    # how many walls and unknowns each window holds, from the map's running sums (a loop over the cells took 2-4 ms)
    walls, unknown = _sums(dmap)
    a0, a1 = np.clip(r0, 0, h), np.clip(r1 + 1, 0, h)
    b0, b1 = np.clip(c0, 0, w), np.clip(c1 + 1, 0, w)
    a1, b1 = np.maximum(a0, a1), np.maximum(b0, b1)

    def count(t):
        return t[a1, b1] - t[a0, b1] - t[a1, b0] + t[a0, b0]

    occupied = count(walls) > 0
    known_free = ~occupied & ((a1 - a0) * (b1 - b0) > 0) & (count(unknown) == 0)  # else survey unknown: stays UNKNOWN
    may = in_map & in_zone & ~near & (m <= cfg.margin_max_m) & bool(free_ok and path_m <= cfg.path_max_m)
    new_state = np.full(len(cells), UNKNOWN, dtype=np.uint8)
    new_state[occupied] = OCCUPIED
    new_state[known_free & may] = FREE
    refused = int((known_free & ~may).sum())
    changed = new_state != UNKNOWN
    if not changed.any():
        return Substitution(snapshot, 0, 0, refused)
    state = snapshot.state.copy()
    stamp = snapshot.free_stamp.copy()
    ci, cj = cells[changed, 0], cells[changed, 1]
    state[ci, cj] = new_state[changed]
    freed = new_state[changed] == FREE
    stamp[ci[freed], cj[freed]] = snapshot.stamp_s
    out = dataclasses.replace(snapshot, state=state, free_stamp=stamp)
    return Substitution(out, int((new_state == FREE).sum()), int((new_state == OCCUPIED).sum()), refused,
                        tuple((int(a), int(b), int(v)) for a, b, v in zip(ci, cj, new_state[changed], strict=True)))


WALL_REACH_M = 2.5  # round the rear axle: past the outline's front corner (1.34) and any stop arc at the table's speed


def map_walls(snapshot, pose, footprint, dmap, t_map_layer, marked: bool = False) -> np.ndarray:
    """(nx, ny) bool: the UNKNOWN cells near the truck that a wall of the survey map lies on (points in the cell closer
    than half a map cell: at any turn between the grids no wall cell falls between them). What the LiDAR sees there now
    is its own; a map cell whose centre is under the outline where the truck stands is the position's error, and so is
    a cell of the grid within the outline or that its side runs through. At the ends (a cell's length) the map's cell
    alone is judged: a cell of the grid the tips just reach into may hold a wall ahead of them (Codex truck r2-r5). ``marked``: the
    OCCUPIED cells it lies on too."""
    out = np.zeros(snapshot.state.shape, dtype=bool)
    res, mr = float(snapshot.resolution_m), float(dmap.resolution_m)
    tx, ty, tt = t_map_layer
    c, s = math.cos(tt), math.sin(tt)
    ox, oy = float(dmap.origin[0]), float(dmap.origin[1])
    px, py, yaw = pose[0], pose[1], pose[2]
    # the map's walls round the truck, those under it left out
    d = np.asarray(dmap.data)
    reach = WALL_REACH_M + res + mr
    c0, r0 = (max(0, int(math.floor((v - reach) / mr))) for v in (tx + px * c - py * s - ox, ty + px * s + py * c - oy))
    n = int(math.ceil(2 * reach / mr)) + 1
    wall = d[r0:r0 + n, c0:c0 + n] >= OCCUPIED_MIN
    r, k = np.nonzero(wall)
    if not len(r):
        return out
    mx, my = ox + (c0 + k + 0.5) * mr - tx, oy + (r0 + r + 0.5) * mr - ty
    dx, dy = mx * c + my * s - px, my * c - mx * s - py
    u, v = dx * math.cos(yaw) + dy * math.sin(yaw), dy * math.cos(yaw) - dx * math.sin(yaw)
    for fp, lat, lon in parts_of(footprint):
        under = (u - lon >= -fp.rear_m) & (u - lon <= fp.front_m) & (np.abs(v - lat) <= fp.half_width_m)
        wall[r[under], k[under]] = False
    i0, j0 = (max(0, int(math.floor((p - WALL_REACH_M - o) / res)))
              for p, o in ((px, snapshot.origin_x_m), (py, snapshot.origin_y_m)))
    n = int(math.ceil(2 * WALL_REACH_M / res)) + 1
    near = snapshot.state[i0:i0 + n, j0:j0 + n]
    i, j = np.nonzero((near == UNKNOWN) | (marked & (near == OCCUPIED)))
    i, j = i + i0, j + j0
    x = snapshot.origin_x_m + (i + 0.5) * res
    y = snapshot.origin_y_m + (j + 0.5) * res
    on = np.zeros(len(x), dtype=bool)
    per = math.ceil(2 * res / mr) + 1
    off = [((q + 0.5) / per - 0.5) * res for q in range(per)]
    for ex, ey in itertools.product(off, off):
        gx, gy = x + ex, y + ey
        col = np.floor((tx + gx * c - gy * s - ox) / mr).astype(int) - c0
        row = np.floor((ty + gx * s + gy * c - oy) / mr).astype(int) - r0
        at = (col >= 0) & (row >= 0) & (col < wall.shape[1]) & (row < wall.shape[0])
        at[at] = wall[row[at], col[at]]
        on |= at
    dx, dy = x - px, y - py
    u, v = dx * math.cos(yaw) + dy * math.sin(yaw), dy * math.cos(yaw) - dx * math.sin(yaw)
    touch = res / 2 * (abs(math.cos(yaw)) + abs(math.sin(yaw)))
    for fp, lat, lon in parts_of(footprint):
        on &= ~((u - lon >= -fp.rear_m + res) & (u - lon <= fp.front_m - res)
                & (np.abs(v - lat) <= fp.half_width_m + touch))
    out[i[on], j[on]] = True
    return out


MEMORY_CELLS = 3200  # a side of the seen memory: 160 m at 0.05 m, its pages taken as they are written


class SeenMemory:
    """When, and at what driven path, each cell was last seen OCCUPIED in this drive-map session, over MEMORY_CELLS a side around where it began
    (odometry frame) -- while a person drives too, so what was seen before the goto took the truck is known to it
    (Codex impl r2 P1-2). The published snapshots are windows that move with the truck, each placed by its own origin.
    ``add`` runs on the layer worker before a result is published; ``window`` gives the part under a snapshot
    (rows = x), every cell past the area as remembered (nothing is freed there). A mark counts for ``path_m`` of
    driving after it was last seen: past that the odometry no longer says where it lies beside the truck."""

    def __init__(self, resolution_m: float, x_min_m: float, y_min_m: float, center, *, path_m: float,
                 cells: int = MEMORY_CELLS) -> None:
        self.occ_s = np.zeros((cells, cells))  # the stamp of the newest snapshot that saw it OCCUPIED; 0: none did
        self.occ_path = np.zeros((cells, cells))  # the path driven by then
        self.path_m = float(path_m)
        self.res = float(resolution_m)
        # on the snapshots' own grid (x_min_m, y_min_m: any of its corners)
        self.x0 = float(x_min_m) + (round((float(center[0]) - float(x_min_m)) / self.res) - cells // 2) * self.res
        self.y0 = float(y_min_m) + (round((float(center[1]) - float(y_min_m)) / self.res) - cells // 2) * self.res

    def _slices(self, snapshot):
        if abs(float(snapshot.resolution_m) - self.res) > 1e-9:
            return None
        ox = int(round((float(snapshot.origin_x_m) - self.x0) / self.res))
        oy = int(round((float(snapshot.origin_y_m) - self.y0) / self.res))
        nx, ny = snapshot.state.shape
        hx, hy = self.occ_s.shape
        i0, j0 = max(ox, 0), max(oy, 0)
        i1, j1 = min(ox + nx, hx), min(oy + ny, hy)
        if i1 <= i0 or j1 <= j0:
            return None
        return (slice(i0, i1), slice(j0, j1)), (slice(i0 - ox, i1 - ox), slice(j0 - oy, j1 - oy))

    def add(self, snapshot, driven_m: float, *, clears: bool) -> None:
        """``clears``: a cell seen FREE by a scan newer than its last OCCUPIED is forgotten -- strict snapshots only
        (their scans are placed within the table's speed and turn; the advisory session's are not)."""
        s = self._slices(snapshot)
        if s is None:
            return
        area, win = s
        seen, state = self.occ_s[area], snapshot.state[win]
        if clears:
            with np.errstate(invalid="ignore"):
                seen[(state == FREE) & (snapshot.free_stamp[win] > seen)] = 0.0
        occ = state == OCCUPIED
        seen[occ] = float(snapshot.stamp_s)
        self.occ_path[area][occ] = float(driven_m)

    def window(self, snapshot, driven_m: float) -> np.ndarray:
        """(nx, ny) bool under ``snapshot``; past the area, or under a snapshot of another resolution, every cell
        counts as remembered (nothing is freed rather than a misplaced or missing memory)."""
        out = np.ones(snapshot.state.shape, dtype=bool)
        s = self._slices(snapshot)
        if s is not None:
            area, win = s
            out[win] = (self.occ_s[area] > 0.0) & (float(driven_m) - self.occ_path[area] <= self.path_m)
        return out

    def aged_near(self, snapshot, cells, driven_m: float) -> list:
        """The marks no longer counted (``path_m`` driven past them) on or beside ``cells`` (k, 2) of ``snapshot``,
        as this memory's own (i, j): what the limit let go of where it mattered (lead 2026-12-22, for the record)."""
        s = self._slices(snapshot)
        c = np.asarray(cells, dtype=int).reshape(-1, 2)
        if s is None or not len(c):
            return []
        (ai, aj), (wi, wj) = s
        d = np.array([(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1)])
        near = (c[:, None, :] + d[None, :, :]).reshape(-1, 2) + (ai.start - wi.start, aj.start - wj.start)
        hx, hy = self.occ_s.shape
        near = near[(near[:, 0] >= 0) & (near[:, 0] < hx) & (near[:, 1] >= 0) & (near[:, 1] < hy)]
        i, j = near[:, 0], near[:, 1]
        old = (self.occ_s[i, j] > 0.0) & (float(driven_m) - self.occ_path[i, j] > self.path_m)
        return sorted({(int(a), int(b)) for a, b in near[old]})
