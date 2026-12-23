"""The real survey's erase check, pure part (docs/plans/2026-12-03-real-survey-map.md 2.3, PR-C3c-1).

Recount: slam_toolbox 2.8.5's Karto occupancy rule, redone so a check can count a set of scans on a lattice of its own
(Codex C3c rounds 1-3). Pinned against ``lib/karto_sdk/include/karto_sdk/Karto.h`` and ``Math.h`` at tag 2.8.5:

- ``Math.h:87`` ``Round``: half away from zero; ``Math.h:41`` ``KT_TOLERANCE`` 1e-6.
- ``Karto.h:4421`` ``WorldToGrid``: ``Round((x - offset) * (1 / resolution))``; ``Karto.h:4670`` a cell is valid when
  ``0 <= i < width`` (the same for rows).
- ``Karto.h:4874`` ``TraceLine``: Bresenham over both ends, each valid cell's pass count +1.
- ``Karto.h:5663`` a beam's angle: heading + minimum angle + index * angular resolution.
- ``Karto.h:6148`` ``AddScan``: a reading ``<= range_min``, ``>= range_max`` or NaN is skipped; one ``>= threshold``
  is clipped to the threshold along the beam; the end is valid (``RayTrace``'s hit) when ``r < threshold - 1e-6``.
- ``Karto.h:6202`` ``RayTrace``: trace the unclamped grid ends; a valid end inside the grid adds a pass and a hit.
- ``Karto.h:6244`` ``UpdateCell``: ``passes > min_pass_through`` and then ``hits / passes > occupancy_threshold``.

Values follow /map: 100 occupied, 0 free, -1 unknown. Arrays are ``[row = y, column = x]``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable

import numpy as np

KT_TOLERANCE = 1e-6
OCC, FREE, UNKNOWN = 100, 0, -1


@dataclass(frozen=True)
class KartoGrid:
    offset: tuple  # world (x, y) Karto rounds from -- its offset, the /map origin's x, y
    resolution: float
    width: int
    height: int
    shift: tuple = (0, 0)  # integer index of column / row 0 counted from ``offset`` (a widened grid, C3c-1 round 3)

    @property
    def cell0(self) -> tuple:
        """The world centre of cell (0, 0)."""
        return self.offset[0] + self.shift[0] * self.resolution, self.offset[1] + self.shift[1] * self.resolution


@dataclass(frozen=True)
class KartoLaser:
    range_min: float  # the scan's / ``min_laser_range``
    range_max: float  # the laser's maximum range (the scan's range_max)
    threshold: float  # ``max_laser_range``: Karto's range threshold


@dataclass(frozen=True)
class Scan:
    pose: tuple  # the laser's (x, y, yaw) in the grid's world frame
    ranges: np.ndarray
    angle_min: float
    angle_increment: float


@dataclass(frozen=True)
class Counts:
    passes: np.ndarray  # int64 [h, w]
    hits: np.ndarray


def karto_round(value: float) -> int:
    return int(math.floor(value + 0.5) if value >= 0.0 else math.ceil(value - 0.5))


def world_to_grid(grid: KartoGrid, x: float, y: float) -> tuple[int, int]:
    """Karto's rounding from the grid's own offset; a widened grid's ``shift`` applies to the rounded index only
    (Codex C3c-1 code round 3 P2: rounding from a moved origin puts a half-cell point in another cell)."""
    scale = 1.0 / grid.resolution
    return (karto_round((x - grid.offset[0]) * scale) - grid.shift[0],
            karto_round((y - grid.offset[1]) * scale) - grid.shift[1])


def trace_line(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    """The cells Karto's ``TraceLine`` visits, in its order (both ends included)."""
    steep = abs(y1 - y0) > abs(x1 - x0)
    if steep:
        x0, y0, x1, y1 = y0, x0, y1, x1
    if x0 > x1:
        x0, x1, y0, y1 = x1, x0, y1, y0
    dx, dy = x1 - x0, abs(y1 - y0)
    error, y, ystep = 0, y0, 1 if y0 < y1 else -1
    out = []
    for x in range(x0, x1 + 1):
        out.append((y, x) if steep else (x, y))
        error += dy
        if 2 * error >= dx:
            y += ystep
            error -= dx
    return out


def _valid(grid: KartoGrid, cx: int, cy: int) -> bool:
    return 0 <= cx < grid.width and 0 <= cy < grid.height


def recount_reference(grid: KartoGrid, scans: Iterable[Scan], laser: KartoLaser) -> Counts:
    """Karto's pass and hit counts of ``scans`` on ``grid``, beam by beam (the reference ``recount`` is checked
    against)."""
    passes = np.zeros((grid.height, grid.width), np.int64)
    hits = np.zeros_like(passes)
    for scan in scans:
        sx, sy, heading = (float(v) for v in scan.pose)
        g0 = world_to_grid(grid, sx, sy)
        for i, r in enumerate(np.asarray(scan.ranges, float)):
            r = float(r)
            if math.isnan(r) or r <= laser.range_min or r >= laser.range_max:
                continue
            valid_end = r < laser.threshold - KT_TOLERANCE
            angle = heading + scan.angle_min + i * scan.angle_increment
            px, py = sx + r * math.cos(angle), sy + r * math.sin(angle)
            if r >= laser.threshold:
                ratio = laser.threshold / r
                px, py = sx + ratio * (px - sx), sy + ratio * (py - sy)
            g1 = world_to_grid(grid, px, py)
            for cx, cy in trace_line(*g0, *g1):
                if _valid(grid, cx, cy):
                    passes[cy, cx] += 1
            if valid_end and _valid(grid, *g1):
                passes[g1[1], g1[0]] += 1
                hits[g1[1], g1[0]] += 1
    return Counts(passes=passes, hits=hits)


def _karto_round_array(v: np.ndarray) -> np.ndarray:
    return np.where(v >= 0.0, np.floor(v + 0.5), np.ceil(v - 0.5)).astype(np.int64)


def trace_cells(x0, y0, x1, y1) -> tuple[np.ndarray, np.ndarray]:
    """``trace_line`` of many lines at once, concatenated line after line in Karto's order: after Karto's swaps (steep
    -> x and y exchanged; x0 > x1 -> the ends exchanged) the k-th cell of a line is ``(x0 + k, y0 + ystep * m_k)`` with
    ``m_k = floor((2 k dy + dx) / (2 dx))`` -- Karto's ``error += dy; if 2 * error >= dx: y += ystep, error -= dx``,
    which steps y at most once a column since ``dy <= dx`` (C3c-2 D2)."""
    x0, y0, x1, y1 = (np.atleast_1d(np.asarray(v, np.int64)) for v in (x0, y0, x1, y1))
    steep = np.abs(y1 - y0) > np.abs(x1 - x0)
    ax0, ay0 = np.where(steep, y0, x0), np.where(steep, x0, y0)
    ax1, ay1 = np.where(steep, y1, x1), np.where(steep, x1, y1)
    swap = ax0 > ax1
    sx0, sx1 = np.where(swap, ax1, ax0), np.where(swap, ax0, ax1)
    sy0, sy1 = np.where(swap, ay1, ay0), np.where(swap, ay0, ay1)
    dx, dy = sx1 - sx0, np.abs(sy1 - sy0)
    ystep = np.where(sy0 < sy1, 1, -1)
    n = dx + 1
    line = np.repeat(np.arange(len(n)), n)
    k = np.arange(int(n.sum()), dtype=np.int64) - np.repeat(np.cumsum(n) - n, n)
    d = dx[line]
    m = (2 * k * dy[line] + d) // (2 * np.maximum(d, 1))
    a, b = sx0[line] + k, sy0[line] + ystep[line] * m
    st = steep[line]
    return np.where(st, b, a), np.where(st, a, b)


def recount(grid: KartoGrid, scans: Iterable[Scan], laser: KartoLaser) -> Counts:
    """Karto's pass and hit counts of ``scans`` on ``grid`` -- ``recount_reference``'s, one scan's beams at a time
    (a ten-minute survey is thousands of scans of over a thousand beams; C3c-2 D2)."""
    passes = np.zeros((grid.height, grid.width), np.int64)
    hits = np.zeros_like(passes)
    scale = 1.0 / grid.resolution
    for scan in scans:
        sx, sy, heading = (float(v) for v in scan.pose)
        g0 = world_to_grid(grid, sx, sy)
        r = np.asarray(scan.ranges, float)
        keep = ~np.isnan(r) & (r > laser.range_min) & (r < laser.range_max)
        idx = np.flatnonzero(keep)
        if not len(idx):
            continue
        rr = r[idx]
        valid_end = rr < laser.threshold - KT_TOLERANCE
        angle = (heading + scan.angle_min) + idx * scan.angle_increment
        px, py = sx + rr * np.cos(angle), sy + rr * np.sin(angle)
        over = rr >= laser.threshold
        ratio = np.where(over, laser.threshold / np.where(over, rr, 1.0), 1.0)
        px = np.where(over, sx + ratio * (px - sx), px)
        py = np.where(over, sy + ratio * (py - sy), py)
        ex = _karto_round_array((px - grid.offset[0]) * scale) - grid.shift[0]
        ey = _karto_round_array((py - grid.offset[1]) * scale) - grid.shift[1]
        cx, cy = trace_cells(np.full(len(ex), g0[0]), np.full(len(ey), g0[1]), ex, ey)
        inside = (cx >= 0) & (cx < grid.width) & (cy >= 0) & (cy < grid.height)
        np.add.at(passes, (cy[inside], cx[inside]), 1)
        end = valid_end & (ex >= 0) & (ex < grid.width) & (ey >= 0) & (ey < grid.height)
        np.add.at(passes, (ey[end], ex[end]), 1)
        np.add.at(hits, (ey[end], ex[end]), 1)
    return Counts(passes=passes, hits=hits)


def laser_model(range_min: float, range_max: float, max_laser_range: float) -> KartoLaser:
    """The Karto laser slam_toolbox 2.8.5 makes from the first LaserScan it gets (``laser_utils.cpp`` ``makeLaser``):
    the message's float32 range limits; ``max_laser_range`` above ``range_max`` taken as ``range_max``, then clipped
    into ``[range_min, range_max]`` (Karto.h:3946 ``SetRangeThreshold``) -- the threshold (Codex C3c-2 round 1 P2-3)."""
    lo, hi = float(np.float32(range_min)), float(np.float32(range_max))
    t = float(max_laser_range)
    if t <= 0.0 or t > hi:
        t = hi
    return KartoLaser(range_min=lo, range_max=hi, threshold=min(max(t, lo), hi))


def karto_scan(pose, ranges, angle_min: float, angle_increment: float) -> Scan:
    """A scan as Karto holds it: the LaserScan's float32 ranges and angles, read back as doubles."""
    r = np.asarray(np.asarray(ranges, float).astype(np.float32), float)
    return Scan(pose=tuple(float(v) for v in pose), ranges=r, angle_min=float(np.float32(angle_min)),
                angle_increment=float(np.float32(angle_increment)))


def karto_dims(scans: Iterable[Scan], laser: KartoLaser, resolution: float) -> KartoGrid:
    """The grid slam_toolbox's map of ``scans`` has (Karto.h:6090 ``ComputeDimensions``): the bounding box of each
    scan's sensor position and its readings with ``range_min <= r <= threshold`` (``LocalizedRangeScan::Update``,
    5644; ``InRange`` takes both ends), offset its minimum, ``Round(size / resolution)`` cells each way."""
    lo = np.array([np.inf, np.inf])
    hi = -lo
    for scan in scans:
        sx, sy, heading = (float(v) for v in scan.pose)
        lo, hi = np.minimum(lo, (sx, sy)), np.maximum(hi, (sx, sy))
        r = np.asarray(scan.ranges, float)
        idx = np.flatnonzero((r >= laser.range_min) & (r <= laser.threshold))  # NaN compares false
        if not len(idx):
            continue
        rr = r[idx]
        angle = (heading + scan.angle_min) + idx * scan.angle_increment
        px, py = sx + rr * np.cos(angle), sy + rr * np.sin(angle)
        lo = np.minimum(lo, (px.min(), py.min()))
        hi = np.maximum(hi, (px.max(), py.max()))
    if not np.isfinite(lo).all():
        raise ValueError("no scans")
    scale = 1.0 / resolution
    return KartoGrid(offset=(float(lo[0]), float(lo[1])), resolution=resolution,
                     width=karto_round((hi[0] - lo[0]) * scale), height=karto_round((hi[1] - lo[1]) * scale))


def occupancy(counts: Counts, min_pass: int, threshold: float) -> np.ndarray:
    """/map values of ``counts`` by Karto's ``UpdateCell``."""
    p, h = counts.passes, counts.hits
    out = np.full(p.shape, UNKNOWN, np.int8)
    seen = p > min_pass
    ratio = h[seen] / p[seen]
    out[seen] = np.where(ratio > threshold, OCC, FREE)
    return out


def with_nan(scan: Scan, beams) -> Scan:
    """``scan`` with exactly the beams ``beams`` set to NaN (a copy) -- a NaN beam adds neither pass nor hit."""
    r = np.array(scan.ranges, float, copy=True)
    r[np.asarray(list(beams), int)] = np.nan
    return Scan(pose=scan.pose, ranges=r, angle_min=scan.angle_min, angle_increment=scan.angle_increment)


# --- lattices (plan 2.3-0/4; Codex C3c round 1 D4, C3c-1 code round 2 P2) ------------------------------------------
# A lattice is a block of cells centred on ``phase + (i * res, j * res)``. The site lattice (phase 0) holds the mask.
# The checks on the final map run on the final Karto grid's own lattice (phase = its offset) widened to the whole zone:
# a recount there keeps Karto's cell boundaries, so two beams Karto counts in one cell are counted in one cell. A map
# with the same phase goes onto it by an exact integer shift; a lattice cell outside a map is unknown.
OCCUPIED_MIN = 65  # = slam_map.OCCUPIED: what /map readers take as occupied
_EPS = 1e-9


def _snap(v: float) -> int:
    return int(math.floor(v + 0.5))


@dataclass(frozen=True)
class Lattice:
    res: float
    i0: int  # the lattice index of column 0
    j0: int  # ... of row 0
    width: int
    height: int
    phase: tuple = (0.0, 0.0)  # the site point cell (0, 0) is centred on

    @classmethod
    def covering(cls, res: float, x_min: float, x_max: float, y_min: float, y_max: float, margin: int = 1,
                 phase: tuple = (0.0, 0.0)):
        px, py = float(phase[0]), float(phase[1])
        i0, i1 = _snap((x_min - px) / res) - margin, _snap((x_max - px) / res) + margin
        j0, j1 = _snap((y_min - py) / res) - margin, _snap((y_max - py) / res) + margin
        return cls(res, i0, j0, i1 - i0 + 1, j1 - j0 + 1, (px, py))

    @classmethod
    def around(cls, grid: KartoGrid, zone, margin: int = 1, also=()):
        """The final Karto grid's own lattice (its offset the phase, its cell boundaries) over the grid, the zone and
        each box ``(x_min, x_max, y_min, y_max)`` of ``also`` -- the reference maps compared with it (Codex C3c-2
        round 5: a final grid the mask made smaller must not cut the reference's cells off the count)."""
        if grid.shift != (0, 0):
            raise ValueError("around() takes a map's own grid, not a widened one")
        boxes = [grid_box(grid), tuple(zone), *(tuple(b) for b in also)]
        return cls.covering(grid.resolution, min(b[0] for b in boxes), max(b[1] for b in boxes),
                            min(b[2] for b in boxes), max(b[3] for b in boxes), margin, phase=grid.offset)

    def index(self, x: float, y: float) -> tuple[int, int]:
        """(row, column) of the cell holding the site point (x, y)."""
        return _snap((y - self.phase[1]) / self.res) - self.j0, _snap((x - self.phase[0]) / self.res) - self.i0

    def covers(self, x: float, y: float) -> bool:
        r, c = self.index(x, y)
        return 0 <= r < self.height and 0 <= c < self.width

    def centre(self, row, col) -> tuple[float, float]:
        return self.phase[0] + (self.i0 + int(col)) * self.res, self.phase[1] + (self.j0 + int(row)) * self.res

    def centres(self) -> tuple[np.ndarray, np.ndarray]:
        """(x, y) of every cell centre, each ``[height, width]``."""
        xs = self.phase[0] + (self.i0 + np.arange(self.width)) * self.res
        ys = self.phase[1] + (self.j0 + np.arange(self.height)) * self.res
        return np.meshgrid(xs, ys)

    def karto_grid(self) -> KartoGrid:
        """The lattice as a Karto grid -- a recount on it counts cell for cell on the lattice."""
        return KartoGrid(offset=self.phase, resolution=self.res, width=self.width, height=self.height,
                         shift=(self.i0, self.j0))

    def empty(self) -> np.ndarray:
        return np.zeros((self.height, self.width), bool)


def grid_box(grid: KartoGrid) -> tuple:
    """``(x_min, x_max, y_min, y_max)`` of a map's own grid's cell centres."""
    x0, y0 = grid.offset
    return x0, x0 + (grid.width - 1) * grid.resolution, y0, y0 + (grid.height - 1) * grid.resolution


def carried_box(grid: KartoGrid, transform) -> tuple:
    """The box of a map's own grid's corner cell centres carried through ``transform`` (site <- map)."""
    x0, x1, y0, y1 = grid_box(grid)
    tx, ty, yaw = (float(v) for v in transform)
    c, s_ = math.cos(yaw), math.sin(yaw)
    xs = [tx + c * x - s_ * y for x in (x0, x1) for y in (y0, y1)]
    ys = [ty + s_ * x + c * y for x in (x0, x1) for y in (y0, y1)]
    return min(xs), max(xs), min(ys), max(ys)


def on_lattice(values: np.ndarray, grid: KartoGrid, lat: Lattice, outside: int = UNKNOWN) -> np.ndarray:
    """A map's /map ``values`` (``[row, col]`` on ``grid``) carried onto ``lat`` by cell centre."""
    if abs(grid.resolution - lat.res) > 1e-9 * lat.res:
        raise ValueError(f"resolution {grid.resolution} is not the lattice's {lat.res}")
    out = np.full((lat.height, lat.width), outside, np.int8)
    h, w = np.asarray(values).shape
    # only the origins' difference is rounded, the integer indices kept apart (``lattice_shift``: a half-cell
    # difference rounds the same way for a map's values, cells and fixed-object ids)
    dc = grid.shift[0] + _snap((grid.offset[0] - lat.phase[0]) / lat.res) - lat.i0
    dr = grid.shift[1] + _snap((grid.offset[1] - lat.phase[1]) / lat.res) - lat.j0
    r0, r1 = max(0, -dr), min(h, lat.height - dr)
    c0, c1 = max(0, -dc), min(w, lat.width - dc)
    if r0 < r1 and c0 < c1:
        out[r0 + dr:r1 + dr, c0 + dc:c1 + dc] = np.asarray(values, np.int8)[r0:r1, c0:c1]
    return out


def carry(values: np.ndarray, grid: KartoGrid, transform, lat: Lattice) -> np.ndarray:
    """A map's /map ``values`` carried onto ``lat`` through ``transform`` = (x, y, yaw) site <- map (the fit F for
    the first map): each cell centre is moved and snapped to its lattice cell. Where several cells land on one, the
    occupied one wins, then the known one; a lattice cell nothing lands on is unknown."""
    if abs(grid.resolution - lat.res) > 1e-9 * lat.res:
        raise ValueError(f"resolution {grid.resolution} is not the lattice's {lat.res}")
    c, s_ = math.cos(transform[2]), math.sin(transform[2])
    gx, gy = grid.cell0
    ox, oy = transform[0] + c * gx - s_ * gy, transform[1] + s_ * gx + c * gy
    if transform[2] == 0.0:  # a shift only: on_lattice's one integer shift (C3c-1 code round 2 P2)
        return on_lattice(values, KartoGrid(offset=(ox, oy), resolution=grid.resolution, width=grid.width,
                                            height=grid.height), lat)
    v = np.asarray(values)
    h, w = v.shape
    cols, rows = np.meshgrid(np.arange(w), np.arange(h))
    dx, dy = cols * grid.resolution, rows * grid.resolution  # from the moved origin, so one snap per cell
    li = np.floor((ox + c * dx - s_ * dy - lat.phase[0]) / lat.res + 0.5).astype(int) - lat.i0
    lj = np.floor((oy + s_ * dx + c * dy - lat.phase[1]) / lat.res + 0.5).astype(int) - lat.j0
    ok = (li >= 0) & (li < lat.width) & (lj >= 0) & (lj < lat.height)
    rank = np.where(v >= OCCUPIED_MIN, 2, np.where(v >= 0, 1, 0))
    out = np.zeros((lat.height, lat.width), np.int8)
    np.maximum.at(out, (lj[ok], li[ok]), rank[ok].astype(np.int8))
    return np.choose(out, [np.int8(UNKNOWN), np.int8(FREE), np.int8(OCC)]).astype(np.int8)


def grid_cover(grid: KartoGrid, lat: Lattice) -> np.ndarray:
    """The lattice cells an axis-aligned map covers (``on_lattice``'s footprint)."""
    return on_lattice(np.zeros((grid.height, grid.width), np.int8), grid, lat) == FREE


def occupied(values: np.ndarray) -> np.ndarray:
    return np.asarray(values) >= OCCUPIED_MIN


def known(values: np.ndarray) -> np.ndarray:
    return np.asarray(values) >= 0


def _square_meets(lat: Lattice, rect) -> np.ndarray:
    """Cells whose square meets the closed rectangle ``(x_min, x_max, y_min, y_max)``."""
    x, y, h = *lat.centres(), lat.res / 2
    return ((x + h >= rect[0] - _EPS) & (x - h <= rect[1] + _EPS)
            & (y + h >= rect[2] - _EPS) & (y - h <= rect[3] + _EPS))


def zone_cells(lat: Lattice, zone) -> np.ndarray:
    """Cells whose centre is in the closed zone ``(x_min, x_max, y_min, y_max)`` (the counting checks' 'in the zone')."""
    x, y = lat.centres()
    return (x >= zone[0] - _EPS) & (x <= zone[1] + _EPS) & (y >= zone[2] - _EPS) & (y <= zone[3] + _EPS)


def touching_zone(lat: Lattice, zone) -> np.ndarray:
    """Cells whose square meets the closed zone -- a mask cell here is ``mask_inside_zone``."""
    return _square_meets(lat, zone)


def rect_cells(lat: Lattice, rect) -> np.ndarray:
    """A hand rectangle's cells: every cell whose square meets it."""
    return _square_meets(lat, rect)


def rect_touches_zone(rect, zone) -> bool:
    """Closed intersection: a rectangle sharing an edge with the zone touches it (plan 2.3-3, refused at once)."""
    return rect[1] >= zone[0] and rect[0] <= zone[1] and rect[3] >= zone[2] and rect[2] <= zone[3]


def dilate(cells: np.ndarray) -> np.ndarray:
    """One cell of 8-neighbour dilation."""
    c = np.asarray(cells, bool)
    p = np.pad(c, 1)
    out = np.zeros_like(c)
    h, w = c.shape
    for dr in (0, 1, 2):
        for dc in (0, 1, 2):
            out |= p[dr:dr + h, dc:dc + w]
    return out


def mask_touching_zone(mask: np.ndarray, lat: Lattice, zone) -> np.ndarray:
    """(row, col) of every mask cell whose square meets the zone (Codex C3c round 2 P2-3: named, never dropped)."""
    return np.argwhere(np.asarray(mask, bool) & touching_zone(lat, zone))


# --- components ----------------------------------------------------------------------------------------------------
_NEIGHBOURS = [(dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]


def components(cells: np.ndarray) -> list[np.ndarray]:
    """8-connected components of ``cells``, each an ``(n, 2)`` array of (row, col), in scan order."""
    c = np.asarray(cells, bool)
    h, w = c.shape
    seen = np.zeros_like(c)
    out = []
    for r0, c0 in np.argwhere(c):
        if seen[r0, c0]:
            continue
        seen[r0, c0] = True
        stack, comp = [(int(r0), int(c0))], []
        while stack:
            r, q = stack.pop()
            comp.append((r, q))
            for dr, dc in _NEIGHBOURS:
                rr, cc = r + dr, q + dc
                if 0 <= rr < h and 0 <= cc < w and c[rr, cc] and not seen[rr, cc]:
                    seen[rr, cc] = True
                    stack.append((rr, cc))
        out.append(np.array(sorted(comp), int))
    return out


def diameter_m(cells: np.ndarray, res: float) -> float:
    """The farthest two cell centres' distance plus one cell. Only a row's two end cells can be convex hull vertices,
    so the search runs over them alone."""
    cells = np.asarray(cells, int).reshape(-1, 2)
    ends = []
    for r in np.unique(cells[:, 0]):
        cols = cells[cells[:, 0] == r, 1]
        ends += [(r, cols.min()), (r, cols.max())]
    p = np.unique(np.array(ends, float), axis=0)
    d = np.sqrt(((p[:, None, :] - p[None, :, :]) ** 2).sum(-1)).max() if len(p) > 1 else 0.0
    return float(d * res + res)


# --- auto-erase candidates (plan 2.3-1) -----------------------------------------------------------------------------
AUTO_MIN_PASSES = 10
AUTO_MAX_HIT_RATIO = 0.2
PERSON_MIN_M, PERSON_MAX_M = 0.2, 0.8


def auto_candidates(first_values: np.ndarray, counts: Counts, zone: np.ndarray, res: float) -> list[np.ndarray]:
    """The first map's occupied cells outside the zone that the 0.25 s samples passed at least 10 times with a hit
    ratio of at most 0.2, in person-sized (0.2-0.8 m) 8-connected components standing apart -- each component's cells.

    Standing apart (Codex C3c-2 round 4 (a); ws1 took a grazing corner wall): the component's 8-neighbour ring of one
    cell holds no other occupied cell of the first map. A component in the map's outermost row or column is not shown
    to: the ring past the edge is not in the map (mock day 2026-12-17: the outer wall on a cell boundary, most of its
    returns past the last column). It stays in the map; a hand rectangle can still take it."""
    p, h = counts.passes, counts.hits
    occ = occupied(first_values)
    cand = occ & ~np.asarray(zone, bool) & (p >= AUTO_MIN_PASSES) & (h <= AUTO_MAX_HIT_RATIO * p)
    out = []
    for c in components(cand):
        if not PERSON_MIN_M <= diameter_m(c, res) <= PERSON_MAX_M:
            continue
        if (c == 0).any() or (c == np.array(occ.shape) - 1).any():
            continue
        own = np.zeros(occ.shape, bool)
        own[c[:, 0], c[:, 1]] = True
        if not (dilate(own) & ~own & occ).any():
            out.append(c)
    return out


# --- the final map's checks (plan 2.3-4) ----------------------------------------------------------------------------
ZONE_CHANGE_MAX = 0.02


def _over(count: int, n: int) -> bool:
    return count > ZONE_CHANGE_MAX * n if n else count > 0


def zone_metrics(ref_occ: np.ndarray, ref_known: np.ndarray, final_values: np.ndarray, mask: np.ndarray,
                 zone: np.ndarray) -> dict:
    """Residual, wall loss and new unknown of the final map against its reference (Codex C3c round 1 P2-4: the first
    map carried by the fit (``carry``); the unmasked control for a supplement build), all on one lattice, cell for cell.

    A reference occupied cell outside the mask is lost when the final map's same cell is not occupied, and a reference
    known cell is newly unknown when the final map's same cell is unknown -- no slack (Codex C3c-1 code round 1 P2: one
    cell of slack lets one of two adjacent wall rows vanish; the slack belongs to the one-to-one cover). In the zone
    each count over the reference's zone-occupied cells may not pass 2 %; outside it is recorded only. The residual is
    any mask cell still occupied, run with an empty mask too."""
    ref_occ, ref_known, mask, zone = (np.asarray(a, bool) for a in (ref_occ, ref_known, mask, zone))
    f_occ, f_known = occupied(final_values), known(final_values)
    lost = ref_occ & ~mask & ~f_occ
    unknown = ref_known & ~f_known
    n = int((ref_occ & zone).sum())
    out = {"zone_occupied_ref": n, "zone_wall_lost": int((lost & zone).sum()),
           "zone_unknown_new": int((unknown & zone).sum()), "outside_wall_lost": int((lost & ~zone).sum()),
           "outside_unknown_new": int((unknown & ~zone).sum()),
           "mask_residual": int((mask & occupied(final_values)).sum())}
    reasons = []
    if out["mask_residual"]:
        reasons.append("mask_residual")
    if _over(out["zone_wall_lost"], n):
        reasons.append("zone_wall_lost")
    if _over(out["zone_unknown_new"], n):
        reasons.append("zone_unknown_new")
    out["reasons"] = reasons
    return out


def one_to_one_metrics(ref_occ: np.ndarray, ref_known: np.ndarray, final_values: np.ndarray, mask: np.ndarray,
                       zone: np.ndarray, lat: Lattice, objects=()) -> dict:
    """A diagnostic beside ``zone_metrics``, never a reason (Codex C3c-2 round 4 (b)): the same comparison with a cell
    of slack, one to one (``match_cover``) -- reference occupied cells outside the mask no final occupied cell covers
    (a fixed object's cells only by its own), and reference known cells no final known cell covers, with their ratio
    to the reference's known cells; in the zone and outside it apart. On ws1 a 5 mm refit alone left 127 cells newly
    unknown cell for cell; these figures say how much of that a cell's shift explains."""
    ref_occ, ref_known, mask, zone = (np.asarray(a, bool) for a in (ref_occ, ref_known, mask, zone))
    f_occ, f_known = occupied(final_values), known(final_values)
    # one matching each over zone and outside together, split afterwards (Codex C3c-2 round 5: matched apart, a final
    # cell on the zone's edge held a reference cell on each side), the zone covered first (round 6: of the maximum
    # matchings which side kept the loss followed the cells' order)
    wall = match_cover(ref_occ, f_occ, lat, exclude=mask, objects=objects, first=zone)
    kn = match_cover(ref_known, f_known, lat, first=zone)
    out = {}
    for name, part in (("zone", zone), ("outside", ~zone)):
        n = int((ref_known & part).sum())
        k = int(part[kn[:, 0], kn[:, 1]].sum())
        out.update({f"{name}_wall_uncovered": int(part[wall[:, 0], wall[:, 1]].sum()), f"{name}_known_uncovered": k,
                    f"{name}_known_ref": n, f"{name}_known_uncovered_ratio": k / n if n else 0.0})
    return out


def own_grid_occupied(scans, laser: KartoLaser, resolution: float, min_pass: int, threshold: float,
                      lat: Lattice) -> np.ndarray:
    """The cells occupied in the grid Karto itself makes of ``scans`` (``karto_dims``, its own origin), carried onto
    ``lat`` by cell centre -- a cell outside that grid is not occupied, whatever a recount on ``lat`` finds."""
    scans = list(scans)
    own = karto_dims(scans, laser, resolution)
    occ = occupancy(recount(own, scans, laser), min_pass, threshold)
    return occupied(on_lattice(occ, own, lat))


def zone_occupancy_lost(before: Counts, after: Counts, zone: np.ndarray, min_pass: int, threshold: float,
                        final_cover: np.ndarray, before_own_occ: np.ndarray) -> np.ndarray:
    """(row, col) of the zone cells occupied without the mask and not with it (plan 2.3-4). Inside the actual final
    grid (``final_cover``) the same scans at the same final poses are recounted on one lattice with and without the
    mask (``before`` / ``after``): only the mask's effect is left, cell for cell. Outside it the masked side holds
    nothing, and the evidence of what was there is ``before_own_occ`` -- the unmasked scans' own Karto grid
    (``own_grid_occupied``): a cell Karto drops at its far edge either way, or one a mask moving the origin brings
    onto another lattice cell, is no loss (Codex C3c-2 rounds 1-2 P2-1); one the shrunk grid cut off is (plan 2.3-4,
    Codex 10th round P2; C3c-1 code round 1 P2)."""
    inside = np.asarray(final_cover, bool)
    was = occupancy(before, min_pass, threshold) == OCC
    now = occupancy(after, min_pass, threshold) == OCC
    lost = (inside & was & ~now) | (~inside & np.asarray(before_own_occ, bool))
    return np.argwhere(lost & np.asarray(zone, bool))


def removed_cells(held, after: Counts, final_cover: np.ndarray, min_pass: int, threshold: float) -> np.ndarray:
    """(row, col) on the final map's own grid of the cells any of ``held`` (counts at the final poses, on the lattice
    ``final_cover`` is on) has occupied and ``after``, the final scans', has not: what the erasing emptied, whatever
    cells the mask or the supplement was given (docs/plans/2026-12-22-drive-area-whole-map.md)."""
    was = np.zeros(np.shape(final_cover), bool)
    for counts in held:
        was |= occupancy(counts, min_pass, threshold) == OCC
    lost = was & (occupancy(after, min_pass, threshold) != OCC) & np.asarray(final_cover, bool)
    return np.argwhere(lost) - np.argwhere(final_cover)[0]


# --- fixed objects and the one-to-one cover (plan 2.3-4/6) ----------------------------------------------------------
FOOTPRINT_MARGIN_M = 0.05


@dataclass(frozen=True)
class FixedObjectFootprint:
    """A ``site_layout.yaml`` fixed object (``site_record.FixedObject`` has the same fields)."""
    id: str
    xy: tuple
    size_m: float


def _radius(obj) -> float:
    return float(obj.size_m) / 2.0 + FOOTPRINT_MARGIN_M


def footprint(lat: Lattice, obj) -> np.ndarray:
    """Cells whose square meets the object's circle (diameter ``size_m`` grown by 0.05 m)."""
    x, y, h = *lat.centres(), lat.res / 2
    dx = np.maximum(np.abs(x - obj.xy[0]) - h, 0.0)
    dy = np.maximum(np.abs(y - obj.xy[1]) - h, 0.0)
    return dx * dx + dy * dy <= _radius(obj) ** 2 + _EPS


def _groups(lat: Lattice, objects) -> dict:
    out: dict = {}
    for obj in objects:
        for r, c in np.argwhere(footprint(lat, obj)):
            out.setdefault((int(r), int(c)), set()).add(obj.id)
    return out


def lattice_shift(lat_from: Lattice, lat_to: Lattice) -> tuple[int, int]:
    """(rows, cols) a cell of ``lat_from`` moves by onto ``lat_to``: ``on_lattice``'s one rounding of the origins'
    difference (cell (0, 0)'s centre), never one per cell -- at a half-cell phase difference a per-cell rounding can send
    a map's occupancy and its fixed-object ids to different cells (Codex C3c-2b-2 code round 1 P2-1)."""
    if abs(lat_from.res - lat_to.res) > 1e-9 * lat_to.res:
        raise ValueError(f"resolution {lat_from.res} is not the lattice's {lat_to.res}")
    return (lat_from.j0 + _snap((lat_from.phase[1] - lat_to.phase[1]) / lat_to.res) - lat_to.j0,
            lat_from.i0 + _snap((lat_from.phase[0] - lat_to.phase[0]) / lat_to.res) - lat_to.i0)


def carry_cells(cells: np.ndarray, lat_from: Lattice, lat_to: Lattice) -> np.ndarray:
    """Cells of ``lat_from`` carried onto ``lat_to`` by ``lattice_shift`` (as ``on_lattice`` carries a map's values);
    a cell landing outside ``lat_to`` is dropped. Two maps' own lattices differ by their grids' origins (ws1:
    0.022 m)."""
    out = lat_to.empty()
    dr, dc = lattice_shift(lat_from, lat_to)
    for r, c in np.argwhere(np.asarray(cells, bool)):
        rr, cc = int(r) + dr, int(c) + dc
        if 0 <= rr < lat_to.height and 0 <= cc < lat_to.width:
            out[rr, cc] = True
    return out


def carry_groups(lat_from: Lattice, lat_to: Lattice, objects) -> dict:
    """Each cell's fixed-object ids judged on a map's own lattice (``footprint`` there) and carried onto ``lat_to``
    by cell centre (Codex C3c-2b sketch round 2 P2-6: judged again on the comparison lattice, a pillar's edge cell
    0.022 m off could change its group)."""
    out: dict = {}
    dr, dc = lattice_shift(lat_from, lat_to)  # the shift the map's occupancy takes (``on_lattice``)
    for (r, c), ids in _groups(lat_from, objects).items():
        rr, cc = r + dr, c + dc
        if 0 <= rr < lat_to.height and 0 <= cc < lat_to.width:
            out.setdefault((rr, cc), set()).update(ids)
    return out


def match_cover(ref: np.ndarray, final: np.ndarray, lat: Lattice, *, exclude=None, objects=(),
                first=None, ref_groups: dict | None = None, final_groups: dict | None = None) -> np.ndarray:
    """(row, col) of the reference cells a one-to-one matching cannot cover (Hopcroft-Karp): a reference cell pairs
    with a final cell within one cell, each final cell holding one reference cell (Codex 11th round P2). A cell in a
    fixed object's footprint pairs only with a cell of the same footprint, both ways (Codex 12th round P2).
    ``exclude``: reference cells that need no cover (the supplement's allowed-clear cells). ``first``: reference
    cells covered as many as can be before the rest (Codex C3c-2 round 6): the matching is grown from a maximum one of
    those alone, and an augmenting path never unmatches a matched cell, so it stays maximum on them and overall.
    ``ref_groups`` / ``final_groups``: each side's fixed-object ids judged on its own map's lattice and carried
    (``carry_groups``); otherwise both are judged on ``lat``."""
    need = np.asarray(ref, bool) & ~(np.zeros_like(ref, bool) if exclude is None else np.asarray(exclude, bool))
    fin = np.asarray(final, bool)
    groups = _groups(lat, objects)
    rg = groups if ref_groups is None else ref_groups
    fg = groups if final_groups is None else final_groups
    pri = np.zeros_like(need) if first is None else np.asarray(first, bool)
    left = [(int(r), int(c)) for r, c in np.argwhere(need & pri)] + \
        [(int(r), int(c)) for r, c in np.argwhere(need & ~pri)]
    k = int((need & pri).sum())
    h, w = fin.shape
    adj = []
    for r, c in left:
        ga = rg.get((r, c), set())
        nb = []
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and fin[rr, cc]:
                    gb = fg.get((rr, cc), set())
                    if (not ga and not gb) or (ga & gb):
                        nb.append((rr, cc))
        adj.append(nb)
    match_l = _hopcroft_karp(adj, _hopcroft_karp(adj[:k]) if k else None)
    return np.array([left[i] for i, m in enumerate(match_l) if m is None], int).reshape(-1, 2)


def _hopcroft_karp(adj: list, start=None) -> list:
    """Maximum matching of left vertices 0..n-1 to hashable right vertices; returns each left vertex's partner.
    ``start``: a matching of the first vertices to grow from (their partners, in order)."""
    n = len(adj)
    match_l: list = [None] * n
    match_r: dict = {}
    for u, v in enumerate(start or ()):
        if v is not None:
            match_l[u], match_r[v] = v, u
    inf = float("inf")
    while True:
        dist = [inf] * n
        queue = [u for u in range(n) if match_l[u] is None]
        for u in queue:
            dist[u] = 0
        found, head = False, 0
        while head < len(queue):
            u = queue[head]
            head += 1
            for v in adj[u]:
                w = match_r.get(v)
                if w is None:
                    found = True
                elif dist[w] == inf:
                    dist[w] = dist[u] + 1
                    queue.append(w)
        if not found:
            return match_l

        def augment(u) -> bool:
            stack = [(u, iter(adj[u]))]
            path = []
            while stack:
                x, it = stack[-1]
                advanced = False
                for v in it:
                    w = match_r.get(v)
                    if w is None:
                        path.append((x, v))
                        for a, b in path:
                            match_l[a], match_r[b] = b, a
                        return True
                    if dist[w] == dist[x] + 1:
                        path.append((x, v))
                        stack.append((w, iter(adj[w])))
                        advanced = True
                        break
                if not advanced:
                    dist[x] = inf
                    stack.pop()
                    if path:
                        path.pop()
            return False

        for u in range(n):
            if match_l[u] is None:
                augment(u)


# --- person suspected and the supplement (plan 2.3-4/6) -------------------------------------------------------------
def suspects(final_values: np.ndarray, zone: np.ndarray, lat: Lattice, objects) -> list[dict]:
    """Person-sized (0.2-0.8 m) 8-connected occupied components of the final map with a cell in the zone, judged
    whole across the zone edge (Codex C3c round 2 P2-5). ``exempt`` is the id of the one fixed object whose circle
    every cell's square meets (``footprint``, as ``match_cover`` groups cells), else None (a person_suspected). Not
    the cell centres: a surface hit lies up to half a cell diagonal from its cell's centre, and ws1 24624 left pillar
    P2's own cells 0.255 m from its centre against r + 0.05 = 0.25 (Codex C3c-2 code round 1b (ii))."""
    zone = np.asarray(zone, bool)
    objects = sorted(objects, key=lambda o: o.id)
    out = []
    for comp in components(occupied(final_values)):
        if not zone[comp[:, 0], comp[:, 1]].any():
            continue
        d = diameter_m(comp, lat.res)
        if not PERSON_MIN_M <= d <= PERSON_MAX_M:
            continue
        pts = np.array([lat.centre(r, c) for r, c in comp])
        exempt = next((o.id for o in objects if footprint(lat, o)[comp[:, 0], comp[:, 1]].all()), None)
        out.append({"cells": [[round(float(x), 6), round(float(y), 6)] for x, y in pts],
                    "centre": [round(float(v), 6) for v in pts.mean(0)], "diameter_m": round(d, 6),
                    "exempt": exempt})
    return out


def allowed_clear(suspect_cells: np.ndarray, lat: Lattice, objects) -> np.ndarray:
    """Where a supplement may clear occupancy: the main-only map's suspect cells dilated by one, less every fixed
    object's footprint (plan 2.3-6, Codex 11th round P2)."""
    out = dilate(suspect_cells)
    for obj in objects:
        out &= ~footprint(lat, obj)
    return out


def supplement_cleared_other(main_only: Counts, both: Counts, allowed: np.ndarray, min_pass: int, threshold: float,
                             final_cover: np.ndarray, main_own_occ: np.ndarray) -> np.ndarray:
    """(row, col) of the cells the supplement cleared outside ``allowed`` -- ``supplement_cleared_other`` (plan 2.3-6,
    Codex C3c-2b sketch rounds 3-4). Inside the actual final grid (``final_cover``) the main record's masked scans and
    all the masked scans at the same final poses are recounted on one lattice (``main_only`` / ``both``): a cell
    occupied by the first and not the second. Outside it the final holds nothing, and the evidence is
    ``main_own_occ``, the grid Karto makes of the main record's scans there (``own_grid_occupied``): a cell the
    supplement's scans pushed off the final grid is lost, one Karto drops at the edge either way is not. Zone and
    outside alike (the supplement's keyframes realign the whole graph); ``allowed``: the main map's suspect cells
    dilated less its fixed objects' cells, carried, less the recount lattice's own footprints."""
    inside = np.asarray(final_cover, bool)
    was = occupancy(main_only, min_pass, threshold) == OCC
    now = occupancy(both, min_pass, threshold) == OCC
    lost = (inside & was & ~now) | (~inside & np.asarray(main_own_occ, bool))
    return np.argwhere(lost & ~np.asarray(allowed, bool))


# --- the erase block the report accepts (Codex C3c rounds 1-3) ------------------------------------------------------
ERASE_REASONS = frozenset({"mask_residual", "zone_wall_lost", "zone_unknown_new", "zone_occupancy_lost",
                           "alignment_lost", "person_suspected", "supplement_cleared_other"})
EVIDENCE_KINDS = frozenset({"first_fit", "final_unmasked", "control", "main_only_final"})
_HEX64 = frozenset("0123456789abcdef")


def _sha(v) -> bool:
    return isinstance(v, str) and len(v) == 64 and set(v) <= _HEX64


def _map_ref(v, *, optional: bool) -> bool:
    if v is None:
        return optional
    return isinstance(v, dict) and isinstance(v.get("kind"), str) and v["kind"] in EVIDENCE_KINDS \
        and _sha(v.get("map_id"))


def erase_block_problem(block) -> str | None:
    """``erase_unbound`` unless the block is consistent: ``verdict`` exactly ``pass`` (no reasons) or ``fail`` (known
    reasons, each once); its ``map_id`` and ``fixed_objects_sha256``; an ``evidence`` with the mask hash, the final
    map (its ``map_id``), the inputs' hashes and a map for each check (the 2 % one always; alignment and supplement
    given or null). Which maps a case needs, and that the hashes are the build's own, is checked where ``all`` makes
    the block (C3c-2)."""
    if not isinstance(block, dict):
        return "erase_unbound"
    reasons, verdict = block.get("reasons"), block.get("verdict")
    if not (_sha(block.get("map_id")) and _sha(block.get("fixed_objects_sha256"))):
        return "erase_unbound"
    if not (isinstance(reasons, list) and all(isinstance(r, str) for r in reasons)) or not isinstance(verdict, str):
        return "erase_unbound"
    if len(set(reasons)) != len(reasons) or not set(reasons) <= ERASE_REASONS:
        return "erase_unbound"
    if not ((verdict == "pass" and not reasons) or (verdict == "fail" and reasons)):
        return "erase_unbound"
    ev = block.get("evidence")
    if not isinstance(ev, dict) or not {"alignment", "supplement"} <= ev.keys():
        return "erase_unbound"
    inputs = ev.get("inputs")
    if not (_sha(ev.get("mask_sha256")) and ev.get("final_map_id") == block["map_id"] and isinstance(inputs, dict)
            and inputs and all(isinstance(k, str) and _sha(v) for k, v in inputs.items())):
        return "erase_unbound"
    if not (_map_ref(ev.get("two_percent"), optional=False) and _map_ref(ev["alignment"], optional=True)
            and _map_ref(ev["supplement"], optional=True)):
        return "erase_unbound"
    return None
