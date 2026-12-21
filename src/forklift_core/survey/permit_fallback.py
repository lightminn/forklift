"""Drive to a spot (a): the strict permit reads the survey map for the band the LiDAR cannot see
(docs/plans/2026-12-22-goto-permit-survey-fallback.md 2).

While the goto client drives, the bridge's permit is strict: every cell a stop arc sweeps must be freshly FREE on the
live scan. The forward 180 deg A2 never sees a strip beside and behind the truck's own outline, so the last
0.1-0.3 m of an approach was refused on ``unknown``. Here an UNKNOWN cell of that band takes the survey map's value:

- OCCUPIED when any survey cell under its square (grown by its error margin) is a wall -- only ever a block more;
- FREE when every survey cell there is free, the square and its margin lie inside the survey zone and the map, the
  margin is within the cap, the caller allows FREE (a held fix) and the cell was not seen OCCUPIED since the goto took
  the truck;
- UNKNOWN otherwise.

What the LiDAR saw (FREE, OCCUPIED, RETAINED) is never replaced, and the source snapshot is never written. Frames:
the layer's odometry (the snapshot, rows = x) and the survey map (``DriveMap``, rows = y)."""

from __future__ import annotations

import dataclasses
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
    band_m: float  # the body outline grown by this (shape_cells' overlap rule)
    m0_m: float  # the position error right after an accepted look
    theta0_rad: float  # ... and its heading error
    bias_inv_m: float  # the encoder curvature bias the error grows with since the look
    margin_max_m: float  # a cell whose margin passes this is not freed
    path_max_m: float  # no cell is freed this far past the look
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


def substitute(snapshot, pose, own_footprint, cfg: FallbackConfig, dmap, t_map_layer, *, free_ok: bool,
               path_m: float, seen_occupied=None) -> Substitution:
    """The snapshot with the band's UNKNOWN cells given the survey's value (module doc). ``pose``: the rear axle in
    the layer frame; ``t_map_layer``: map <- layer; ``seen_occupied``: (nx, ny) bool of cells seen OCCUPIED since the
    goto took the truck (dilated one cell here), or None."""
    if not cfg.enabled:
        return Substitution(snapshot, 0, 0, 0)
    cells, _ = shape_cells(snapshot, pose, own_footprint, cfg.band_m)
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
    new_state = np.full(len(cells), UNKNOWN, dtype=np.uint8)
    refused = 0
    for k in range(len(cells)):
        win = d[max(r0[k], 0):min(r1[k], h - 1) + 1, max(c0[k], 0):min(c1[k], w - 1) + 1]
        if win.size and (win >= OCCUPIED_MIN).any():
            new_state[k] = OCCUPIED
            continue
        if not win.size or (win < 0).any():
            continue  # survey unknown (or nothing of the map): stays UNKNOWN
        if not (free_ok and in_map[k] and in_zone[k] and not near[k] and m[k] <= cfg.margin_max_m
                and path_m <= cfg.path_max_m):
            refused += 1
            continue
        new_state[k] = FREE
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


class SeenMemory:
    """The cells seen OCCUPIED since the goto took the truck, over an area of the layer's hall size around where it
    took it (odometry frame; the odometry of a session driven by hand first may lie anywhere, Codex impl r1 P1-3):
    the published snapshots are windows that move with the truck, so each is placed by its own origin. ``add`` runs
    on the layer worker before a result is published; ``window`` gives the part under a snapshot (rows = x), every
    cell past the area as remembered (nothing is freed there)."""

    def __init__(self, shape, x_min_m: float, y_min_m: float, resolution_m: float, center=None) -> None:
        self.cells = np.zeros(tuple(shape), dtype=bool)
        self.x0, self.y0, self.res = float(x_min_m), float(y_min_m), float(resolution_m)
        if center is not None:  # moved by whole cells: the snapshots' own grid
            self.x0 += round((float(center[0]) - self.x0) / self.res - shape[0] / 2) * self.res
            self.y0 += round((float(center[1]) - self.y0) / self.res - shape[1] / 2) * self.res

    def _offset(self, snapshot):
        if abs(float(snapshot.resolution_m) - self.res) > 1e-9:
            return None
        return (int(round((float(snapshot.origin_x_m) - self.x0) / self.res)),
                int(round((float(snapshot.origin_y_m) - self.y0) / self.res)))

    def _slices(self, snapshot):
        off = self._offset(snapshot)
        if off is None:
            return None
        nx, ny = snapshot.state.shape
        hx, hy = self.cells.shape
        i0, j0 = max(off[0], 0), max(off[1], 0)
        i1, j1 = min(off[0] + nx, hx), min(off[1] + ny, hy)
        if i1 <= i0 or j1 <= j0:
            return None
        return (slice(i0, i1), slice(j0, j1)), (slice(i0 - off[0], i1 - off[0]), slice(j0 - off[1], j1 - off[1]))

    def add(self, snapshot) -> None:
        s = self._slices(snapshot)
        if s is not None:
            hall, win = s
            np.logical_or(self.cells[hall], snapshot.state[win] == OCCUPIED, out=self.cells[hall])

    def window(self, snapshot) -> np.ndarray:
        """(nx, ny) bool under ``snapshot``; past the area, or under a snapshot of another resolution, every cell
        counts as remembered (nothing is freed rather than a misplaced or missing memory)."""
        out = np.ones(snapshot.state.shape, dtype=bool)
        s = self._slices(snapshot)
        if s is not None:
            hall, win = s
            out[win] = self.cells[hall]
        return out
