"""Rolling LiDAR obstacle grid (priority-5 plan D2, docs/plans/2026-10-04-lidar-obstacle-map.md).

Every obstacle scan is kept raw with the wheel-odometry rear-axle pose of its
measurement instant. A snapshot places all of them with ONE map <- odom
correction -- the one control uses now -- so scans placed under different
SLAM corrections never mix; what is left between an old scan and the present
is the odometry drift over its age, which P0a measured (e(age), psi(age)).

Cell states, newest observation wins (scans applied oldest first, within a
scan clearing before marking):
  OCCUPIED  a hit, inflated by r = e(age) + 2 rho sin(psi(age)/2) + sensor
            bound (rho: rear axle at the scan -> point), and then by the cell
            quantisation (every cell whose square can come within r of a point
            anywhere in the hit's cell); kept for occupied_max_age_s.
            The free shrink uses the pose error alone: the range error only
            moves a point along its beam, so it shortens the cleared part of
            each hit beam instead.
  FREE      a cell a beam crossed, only from scans no older than
            free_max_age_s whose r stays within free_r_cap_m, shrunk by that
            r at every edge to non-free cells of the same scan. Older scans
            only mark: a box seen gone stays FREE while it is seen, and its
            old marks return as OCCUPIED (not UNKNOWN) once nothing fresh
            covers the cell, until they age out.
  UNKNOWN   everything else, including cells only an older scan saw free.
The planner reads OCCUPIED (unknown is free to it); the drive permission
needs FREE (plan D4).

Beam rules (REP-117 ranges): +inf clears to max_clear_m; a finite hit beyond
max_mark_m clears only to max_mark_m and marks nothing; beams flagged as
self hits (own body, forks, carried pallet at measurement) neither mark nor
clear; -inf and hits inside range_min_m that the self mask does not explain
mark the whole near sector [0, range_min_m] occupied (plan D2, Codex v2 P1).
numpy only.
"""

from __future__ import annotations

import os
from collections import deque
from dataclasses import dataclass, field
from math import ceil, cos, sin, sqrt

import numpy as np

from forklift_core import kernels
from forklift_core.perf import changed, dual, dumped

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


@dataclass(frozen=True)
class AgeErrorTable:
    """Odometry error bound by observation age (P0a): cumulative maxima, step-up between points."""

    ages_s: tuple[float, ...]
    position_m: tuple[float, ...]
    yaw_rad: tuple[float, ...]

    def __post_init__(self) -> None:
        if not (len(self.ages_s) == len(self.position_m) == len(self.yaw_rad)) or not self.ages_s:
            raise ValueError("ages, position and yaw must be equally long and non-empty")
        if any(b <= a for a, b in zip(self.ages_s, self.ages_s[1:])):
            raise ValueError("ages must increase")
        for series in (self.position_m, self.yaw_rad):
            if any(b < a for a, b in zip(series, series[1:])) or min(series) < 0:
                raise ValueError("error bounds must be nonnegative and non-decreasing")

    def at(self, age_s: float) -> tuple[float, float] | None:
        """(position, yaw) bound for an age: the next listed age's values; None past the table."""
        if age_s < 0:
            age_s = 0.0
        for a, p, y in zip(self.ages_s, self.position_m, self.yaw_rad):
            if age_s <= a:
                return p, y
        return None


# P3a (docs/plans/2026-10-23-planner-permission-clearance.md, user decision 2026-10-23): the LiDAR range accuracy rows
# of Slamtec's A2 spec page (http://www.slamtec.com/en/lidar/a2spec, read 2026-10-23; the A2M12 datasheet v1.1 has no
# accuracy row) -- 1 % of the range up to 3 m, 2 % to 5 m, 2.5 % beyond -- read as +-2 sigma, which is this plan's
# design assumption (the source gives no statistic): sigma = acc / 2, cut = max(floor, 1.5 acc) at the true range.
A2_SPEC_FLOOR_M = 0.02
A2_SPEC_CUT_PER_ACC = 1.5
A2_SPEC_SIGMA_PER_ACC = 0.5
# A measurement d_m can come from a true range up to d_m / (1 - 1.5 x 2.5 %) < 1.04 d_m (at the floor the bound is the
# floor anyway): the grid reads the cut there, so the bound covers the truth across the 3 m and 5 m steps (Codex v4 P1).
A2_SPEC_MEASURED_FACTOR = 1.04


def a2_spec_accuracy_m(range_m: np.ndarray) -> np.ndarray:
    d = np.asarray(range_m, dtype=float)
    return np.where(d <= 3.0, 0.01 * d, np.where(d <= 5.0, 0.02 * d, 0.025 * d))


def a2_spec_cut_m(range_m: np.ndarray) -> np.ndarray:
    """The noise cut at a TRUE range (the simulated noise's truncation)."""
    return np.maximum(A2_SPEC_FLOOR_M, A2_SPEC_CUT_PER_ACC * a2_spec_accuracy_m(range_m))


def a2_spec_sigma_m(range_m: np.ndarray) -> np.ndarray:
    return A2_SPEC_SIGMA_PER_ACC * a2_spec_accuracy_m(range_m)


@dataclass(frozen=True)
class GridConfig:
    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float
    error: AgeErrorTable
    resolution_m: float = 0.05
    max_mark_m: float = 5.0
    max_clear_m: float = 5.0
    range_min_m: float = 0.15
    free_max_age_s: float = 0.2
    # the oldest age FREE evidence may be used at, which the shrink is sized for (None: free_max_age_s); a layer
    # worker uses evidence (k-1)/120 s later (real-time plan 5.28, docs/validation/2026-11-10-g3-1e0-run.md)
    free_use_age_s: float | None = None
    occupied_max_age_s: float = 3.0
    sensor_bound_m: float = 0.06
    free_r_cap_m: float = 0.20
    free_rho_m: float = 4.0  # free evidence only within this distance of the rear axle
    rho_bands_m: tuple[float, ...] = (1.5, 2.5, 3.25, 4.0)  # free shrink computed per band edge
    close_gap_m: float = 0.0  # fill gaps in the occupied cells narrower than twice this (0: off)
    free_min_width_m: float = 0.0  # FREE only where a disk this wide fits in free space or the truck (0: off)
    taper_m: float = 0.0  # no FREE within this of an OCCUPIED cell: an object wider below the plane (0: off)
    # the range error bound: "const" -- sensor_bound_m for every range (as every earlier run); "a2_spec" -- P3a's,
    # read from the measured range (sensor_bound_at)
    range_bound_model: str = "const"
    # (last, so the positional fields keep their order -- Codex boundary round 4 P2)
    # a cell wholly inside the body at a scan's pose: False -- never FREE (as every earlier run); True -- FREE on the
    # beams alone (the band erosion over the cells they crossed, the body never filling the disc) and never over an
    # OCCUPIED cell, so a check made after the truck moved finds the band it left under its old outline seen (HIL
    # 2026-12-06 hold:unknown, Codex boundary rounds 1-3)
    inside_free_observed: bool = False

    @property
    def use_age_s(self) -> float:
        return self.free_max_age_s if self.free_use_age_s is None else self.free_use_age_s

    def __post_init__(self) -> None:
        if self.free_use_age_s is not None and not self.free_use_age_s >= self.free_max_age_s:
            raise ValueError("free_use_age_s must be at least free_max_age_s")
        if self.range_bound_model not in ("const", "a2_spec"):
            raise ValueError(f"unknown range bound model {self.range_bound_model!r}")

    def sensor_bound_at(self, measured_m) -> np.ndarray:
        """The range error bound of a hit measured at ``measured_m``: what the truth may lie off it along its beam."""
        d = np.asarray(measured_m, dtype=float)
        if self.range_bound_model == "const":
            return np.full(d.shape, self.sensor_bound_m)
        return a2_spec_cut_m(A2_SPEC_MEASURED_FACTOR * d)

    @property
    def shape(self) -> tuple[int, int]:
        return (
            max(1, ceil((self.x_max_m - self.x_min_m) / self.resolution_m)),
            max(1, ceil((self.y_max_m - self.y_min_m) / self.resolution_m)),
        )

    @property
    def half_diagonal_m(self) -> float:
        return self.resolution_m * sqrt(2) / 2


@dataclass(frozen=True)
class ObstacleScan:
    """One planar scan in the frame of its own sensor.

    odom_rear: wheel-odometry rear-axle pose (x, y, yaw) at the measurement
    instant. laser_in_rear: the sensor pose in the rear-axle frame at that
    instant. self_hit: per beam, True when the return is explained by the
    truck itself (body, forks, carried pallet) as posed at measurement.
    may_clear: whether this sensor's beams may clear cells. A planar beam
    only says its own plane is empty; only a plane low enough for the plan's
    floor-standing assumption (D0, below h_det) may clear. A higher plane
    (the SLAM LiDAR) passes over low obstacles and only marks.
    own_footprint: the truck's own outline at measurement; its cells are not
    obstacles, so the free shrink does not eat a ring around the truck.
    limit_m: per beam, the range past which the tilted beam has left the band
    it may speak for -- above h_det it passes over low obstacles, below the
    floor it hits the floor (Codex L0b P1). Nothing past it marks or clears.
    """

    stamp_s: float
    sensor: str
    odom_rear: tuple[float, float, float]
    laser_in_rear: tuple[float, float, float]
    angles_rad: np.ndarray
    ranges_m: np.ndarray
    self_hit: np.ndarray
    may_clear: bool = True
    own_footprint: tuple[float, float, float] | None = None  # front, rear, half width from the rear axle
    limit_m: np.ndarray | None = None  # per beam: farthest range still in the valid height band
    # this scan's own inside-body verdict (transport plan PR-c1 C5): None -- the run-wide GridConfig flag; True / False
    # -- whether its beams may free the cells wholly inside the body (an approved travel segment and lift height)
    inside_free: bool | None = None
    # how much less than the run's error table (GridConfig.error, worked out for the fastest the truck may go) this scan
    # can be misplaced by, in metres and rad: the truck moved more slowly while it was taken (plan
    # 2026-12-25-scan-own-speed). The planner's marks stay the table's: a way planned standing is driven moving
    less_error: tuple[float, float] = (0.0, 0.0)


def compose(a, b):
    x, y, t = a
    c, s = cos(t), sin(t)
    return (x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], t + b[2])


@dataclass
class GridSnapshot:
    state: np.ndarray  # uint8 UNKNOWN / FREE / OCCUPIED
    # measurement time of the scan that made each FREE cell (nan elsewhere); an exit-prefix cell freed under a layer
    # worker carries its verification time less the worker's delay, the time its expiry is reckoned from
    free_stamp: np.ndarray
    stamp_s: float
    correction: tuple[float, float, float]
    correction_version: int
    scans_used: int
    newest_scan_s: dict = field(default_factory=dict)  # sensor -> newest stamp
    origin_x_m: float = 0.0
    origin_y_m: float = 0.0
    resolution_m: float = 0.05

    @property
    def occupied(self) -> np.ndarray:
        return self.state == OCCUPIED

    @property
    def free(self) -> np.ndarray:
        return self.state == FREE


def _disk_offsets(radius_cells: float) -> np.ndarray:
    """Cell offsets whose centre is within radius_cells of the origin cell's centre."""
    span = int(ceil(radius_cells))
    di, dj = np.meshgrid(np.arange(-span, span + 1), np.arange(-span, span + 1), indexing="ij")
    keep = np.hypot(di, dj) <= radius_cells
    return np.column_stack((di[keep], dj[keep]))


def _reach_offsets(radius_cells: float) -> np.ndarray:
    """Cell offsets whose square comes within radius_cells + a half diagonal of the
    origin cell's centre: every cell a disk of radius_cells around any point of
    the origin cell can touch (exact square distance, not centre distance)."""
    reach = radius_cells + sqrt(2) / 2
    span = int(ceil(reach + 0.5))
    di, dj = np.meshgrid(np.arange(-span, span + 1), np.arange(-span, span + 1), indexing="ij")
    gap = np.hypot(np.maximum(np.abs(di) - 0.5, 0.0), np.maximum(np.abs(dj) - 0.5, 0.0))
    keep = gap <= reach
    return np.column_stack((di[keep], dj[keep]))


def _fill_rows(occ: np.ndarray, max_gap: int) -> np.ndarray:
    """Cells lying between two occupied cells of the same row at most max_gap empty cells apart."""
    n = occ.shape[1]
    idx = np.arange(n)[None, :]
    last = np.maximum.accumulate(np.where(occ, idx, -(10**9)), axis=1)
    nxt = np.minimum.accumulate(np.where(occ, idx, 10**9)[:, ::-1], axis=1)[:, ::-1]
    return ~occ & (nxt - last - 1 <= max_gap) & (last >= 0) & (nxt < n)


def _line_close(occupied: np.ndarray, max_gap: int) -> np.ndarray:
    """occupied plus every gap of at most max_gap cells along rows, columns and both diagonals."""
    out = occupied.copy()
    if not occupied.any() or max_gap <= 0:
        return out
    if kernels.mode() == "numba":
        from forklift_core.perception import grid_numba

        return grid_numba.line_close(np.ascontiguousarray(occupied), int(max_gap),
                                     int(np.floor(max_gap / np.sqrt(2))))
    out |= _fill_rows(occupied, max_gap)
    out |= _fill_rows(occupied.T, max_gap).T
    # Along a diagonal a cell step is sqrt(2) cells long: the same physical gap
    # is fewer cells (Codex checkpoint P2: 10 diagonal cells were 0.707 m).
    diag_gap = int(np.floor(max_gap / np.sqrt(2)))
    nx, ny = occupied.shape
    for flip in (False, True):
        a = occupied[:, ::-1] if flip else occupied
        # Shear so that each diagonal becomes a row: cell (i, j) -> (i + j, i).
        sheared = np.zeros((nx + ny - 1, nx), dtype=bool)
        ii, jj = np.nonzero(np.ones_like(a))
        sheared[ii + jj, ii] = a[ii, jj]
        valid = np.zeros_like(sheared)
        valid[ii + jj, ii] = True
        filled = _fill_rows(sheared, diag_gap) & valid
        back = filled[ii + jj, ii].reshape(a.shape)
        out |= back[:, ::-1] if flip else back
    return out


def _components(mask: np.ndarray) -> np.ndarray:
    """8-connected component labels of mask (-1 outside), by min propagation."""
    nx, ny = mask.shape
    big = nx * ny
    labels = np.where(mask, np.arange(big).reshape(nx, ny), big)
    while True:
        padded = np.full((nx + 2, ny + 2), big)
        padded[1:-1, 1:-1] = labels
        best = labels.copy()
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di or dj:
                    best = np.minimum(best, padded[1 + di : 1 + di + nx, 1 + dj : 1 + dj + ny])
        best = np.where(mask, best, big)
        if np.array_equal(best, labels):
            return np.where(mask, labels, -1)
        labels = best


def _convex_hull(points: np.ndarray) -> np.ndarray:
    """Counter-clockwise hull of (N, 2) points (monotone chain)."""
    pts = np.unique(points, axis=0)
    if len(pts) <= 2:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def _hull_fill(occupied: np.ndarray, link_cells: float) -> np.ndarray:
    """Cells inside the convex hull of each group of occupied cells linked within 2 * link_cells."""
    out = occupied.copy()
    if not occupied.any():
        return out
    labels = _components(_dilate(occupied, link_cells))
    for label in np.unique(labels[occupied]):
        ii, jj = np.nonzero(occupied & (labels == label))
        if len(ii) < 2:
            continue
        # Corners of every occupied cell, in cell units.
        corners = np.concatenate([np.column_stack((ii + a, jj + b)) for a in (0, 1) for b in (0, 1)])
        hull = _convex_hull(corners.astype(float))
        if len(hull) < 3:
            continue
        i0, j0 = ii.min(), jj.min()
        i1, j1 = ii.max() + 1, jj.max() + 1
        ci, cj = np.meshgrid(np.arange(i0, i1) + 0.5, np.arange(j0, j1) + 0.5, indexing="ij")
        inside = np.ones(ci.shape, dtype=bool)
        for k in range(len(hull)):
            a, b = hull[k], hull[(k + 1) % len(hull)]
            inside &= (b[0] - a[0]) * (cj - a[1]) - (b[1] - a[1]) * (ci - a[0]) >= -1e-9
        out[i0:i1, j0:j1] |= inside
    return out


def _dilate(mask: np.ndarray, radius_cells: float) -> np.ndarray:
    """Cells whose centre is within radius_cells of a mask cell's centre."""
    offsets = _disk_offsets(radius_cells)
    if kernels.mode() == "numba":
        from forklift_core.perception import grid_numba

        rows = grid_numba.row_intervals(offsets)
        if rows is not None:
            return grid_numba.dilate_rows(np.ascontiguousarray(mask), rows)
        return grid_numba.dilate(np.ascontiguousarray(mask), np.ascontiguousarray(offsets, dtype=np.int64))
    out = mask.copy()
    nx, ny = mask.shape
    span = int(np.abs(offsets).max()) if len(offsets) else 0
    big = np.zeros((nx + 2 * span, ny + 2 * span), dtype=bool)
    big[span : span + nx, span : span + ny] = mask
    for di, dj in offsets:
        out |= big[span + di : span + di + nx, span + dj : span + dj + ny]
    return out


def _erode(mask: np.ndarray, radius_cells: float, *, offsets=None) -> np.ndarray:
    """Cells of mask such that every point within radius_cells of any point of
    the cell lies in a mask cell (or, with offsets, every listed neighbour is in mask)."""
    if offsets is None:
        offsets = _reach_offsets(max(radius_cells, 0.0))
    if kernels.mode() == "numba":
        from forklift_core.perception import grid_numba

        rows = grid_numba.row_intervals(offsets)
        if rows is not None:
            return grid_numba.erode_rows(np.ascontiguousarray(mask), rows)
        return grid_numba.erode(np.ascontiguousarray(mask), np.ascontiguousarray(offsets, dtype=np.int64))
    out = mask.copy()
    nx, ny = mask.shape
    span = int(np.abs(offsets).max())
    big = np.zeros((nx + 2 * span, ny + 2 * span), dtype=bool)
    big[span : span + nx, span : span + ny] = mask
    for di, dj in offsets:
        out &= big[span + di : span + di + nx, span + dj : span + dj + ny]
    return out


# Real-time plan 5.26 G3-1b: _clear_group judged at the beams' cells only (FORKLIFT_GRID_CLEAR_KERNEL=1, read once
# here; off by default). The same cells come out FREE as with the whole-grid erosions: the body rectangles are the
# original _rect_mask, each beam cell's rho the original np.hypot, and the per-cell test the erosion's own.
CLEAR_ENV = "FORKLIFT_GRID_CLEAR_KERNEL"
CLEAR_KERNEL = os.environ.get(CLEAR_ENV, "0") == "1"
# each step of the snapshot in the window its cells need, not over the whole grid: the same bits. Taken by the real run and
# the bridge only (prefer_cells); the simulation's runs compute as they were judged.
WINDOWS = False


def prefer_cells() -> bool:
    """The real run's and the bridge's choice (2026-12-24): the erosion at the beams' cells and the windows, unless
    ``FORKLIFT_GRID_CLEAR_KERNEL`` names one. Returns whether both are taken."""
    global CLEAR_KERNEL, WINDOWS
    if CLEAR_ENV not in os.environ:
        CLEAR_KERNEL = WINDOWS = True
    return WINDOWS


def _window(mask: np.ndarray, pad: int):
    """The smallest rectangle of the grid (two slices) with every mask cell and ``pad`` cells around it; None: no cell."""
    rows, cols = np.flatnonzero(mask.any(axis=1)), np.flatnonzero(mask.any(axis=0))
    if not len(rows):
        return None
    return (slice(max(0, int(rows[0]) - pad), int(rows[-1]) + 1 + pad), slice(max(0, int(cols[0]) - pad), int(cols[-1]) + 1 + pad))


def _line_closed(occupied: np.ndarray, max_gap: int) -> np.ndarray:
    """``_line_close``: what it fills lies between occupied cells, so inside their own rectangle."""
    win = _window(occupied, 0) if WINDOWS else None
    if win is None:
        return _line_close(occupied, max_gap)
    out = occupied.copy()
    out[win] = _line_close(occupied[win], max_gap)
    return out


def _opened(support: np.ndarray, radius: float, disk: np.ndarray) -> np.ndarray:
    """The cells a disk of ``radius`` cells wholly in ``support`` covers: never outside support's own rectangle grown by it."""
    win = _window(support, int(np.abs(disk).max()) + 1) if WINDOWS else None
    if win is None:
        return _dilate(_erode(support, radius, offsets=disk), radius)
    out = np.zeros_like(support)
    out[win] = _dilate(_erode(support[win], radius, offsets=disk), radius)
    return out


_OFFSETS: dict = {}


def _offsets_cached(radius_cells: float) -> np.ndarray:
    """_reach_offsets for a radius, kept (a pure function of its float argument)."""
    got = _OFFSETS.get(radius_cells)
    if got is None:
        if len(_OFFSETS) > 4096:
            _OFFSETS.clear()
        got = _OFFSETS[radius_cells] = _reach_offsets(radius_cells)
    return got


def _cells_eroded_numpy(mask, ci, cj, offsets) -> np.ndarray:
    """_erode's test at the listed cells only, without numba: one offset at a time, O(cells) memory; a neighbour
    outside the grid fails (as the reference's padding)."""
    nx, ny = mask.shape
    ok = np.ones(len(ci), dtype=bool)
    for di, dj in np.asarray(offsets, dtype=np.int64).tolist():
        p, q = ci + di, cj + dj
        inside = (p >= 0) & (p < nx) & (q >= 0) & (q < ny)
        hit = np.zeros(len(ci), dtype=bool)
        hit[inside] = mask[p[inside], q[inside]]
        ok &= hit
        if not ok.any():
            break
    return ok


def _cells_eroded(mask, ci, cj, offsets, nxt_cache: dict) -> np.ndarray:
    if kernels.mode() == "numba":
        from forklift_core.perception import grid_numba

        rows = grid_numba.row_intervals(offsets)
        if rows is not None:
            if "nxt" not in nxt_cache:
                nxt_cache["nxt"] = grid_numba.next_off(np.ascontiguousarray(mask))
            return grid_numba.cells_eroded_rows(nxt_cache["nxt"], ci, cj, rows)
        return grid_numba.cells_eroded(np.ascontiguousarray(mask), ci, cj,
                                       np.ascontiguousarray(offsets, dtype=np.int64))
    return _cells_eroded_numpy(mask, ci, cj, offsets)


class ObstacleGrid:
    def __init__(self, config: GridConfig):
        self.config = config
        self.scans: deque[ObstacleScan] = deque()
        self.version = 0
        # (instant, correction, stamp) -> what that instant's beams clear: set to a dict by a caller that takes several
        # snapshots of the same scans (the hits left out or kept change no clearing), so each is worked out once
        self.clears: dict | None = None

    def add_scan(self, scan: ObstacleScan) -> None:
        if self.scans and scan.stamp_s < self.scans[-1].stamp_s:
            raise ValueError("scans must arrive in measurement order")
        n = len(scan.angles_rad)
        if len(scan.ranges_m) != n or len(scan.self_hit) != n:
            raise ValueError("angles, ranges and self_hit must be equally long")
        self.scans.append(scan)

    def prune(self, now_s: float) -> None:
        keep = self.config.occupied_max_age_s
        while self.scans and now_s - self.scans[0].stamp_s > keep:
            self.scans.popleft()

    def _error(self, age_s: float, less=(0.0, 0.0)) -> tuple[float, float] | None:
        bound = self.config.error.at(age_s)
        return None if bound is None else (max(bound[0] - less[0], 0.0), max(bound[1] - less[1], 0.0))

    def radius_m(self, age_s: float, rho_m: float, *, sensor: bool = True, less=(0.0, 0.0)) -> float | None:
        """Placement error of a point: odometry over its age, plus (sensor=True)
        the range error bound, which only moves points along their beam. ``less``: a scan's own ``less_error``."""
        bound = self._error(age_s, less)
        if bound is None:
            return None
        e, psi = bound
        return e + 2 * rho_m * sin(psi / 2) + (self.config.sensor_bound_m if sensor else 0.0)

    @dumped("grid_snapshot", strata=lambda self_, a, k, r: (
        changed("grid_snapshot.correction", tuple(float(v) for v in a[1])), min(r.scans_used, 4),
        bool((r.state == FREE).any())))
    @dual("grid_snapshot")
    def snapshot(self, now_s: float, map_from_odom, correction_version: int = 0, *, suppress=None,
                 keep_occupied=None, table_marks: bool = False) -> GridSnapshot:
        """``suppress`` (real safety wiring design 2, the real truck's planning grid only): map-frame rectangles
        ``(cx, cy, yaw, half_length, half_width)``, or with a sixth element True, grown for each hit by that hit's
        own range bound (``sensor_bound_at`` of its range: where the grid places it); a normal finite hit whose end
        point lies in one does not mark (clearing, the bounds and the near sector are as always). None: the
        snapshot as before. ``table_marks`` (the planner's): the hits grown by the run's error table alone."""
        cfg = self.config
        self.prune(now_s)
        nx, ny = cfg.shape
        state = np.zeros((nx, ny), dtype=np.uint8)
        free_stamp = np.full((nx, ny), np.nan)
        res = cfg.resolution_m
        newest: dict = {}
        used = 0
        # Older scans only mark (one vectorised pass); the fresh ones, which alone
        # give FREE evidence, then clear and mark in time order, so the newest
        # observation of a cell wins among them and over every older mark. An
        # older scan no longer clears even older marks: they stay OCCUPIED until
        # occupied_max_age_s instead of becoming UNKNOWN -- conservative, and the
        # planner and permission treat both as not free.
        old_x, old_y, old_r = [], [], []
        fresh = []
        for scan in self.scans:
            age = now_s - scan.stamp_s
            if age < -1e-9:
                continue  # measured after the snapshot instant
            used += 1
            newest[scan.sensor] = max(newest.get(scan.sensor, -np.inf), scan.stamp_s)
            geo = self._geometry(scan, map_from_odom)
            if age <= cfg.free_max_age_s:
                fresh.append((scan, age, geo))
                continue
            marks = self._marks(scan, age, geo, suppress, own=not table_marks)
            if marks is not None:
                old_x.append(marks[0]), old_y.append(marks[1]), old_r.append(marks[2])
        if old_x:
            self._mark_disks(state, np.concatenate(old_x), np.concatenate(old_y), np.concatenate(old_r))
        # Scans of the same instant share one pose error: their beams are united
        # before the shrink, so a cell one sensor sees and the other cannot is
        # not shrunk away by the other's shadow (the first L3b stops: a front
        # corner both corner LiDARs saw).
        groups: dict = {}
        latest_own = None
        for scan, age, geo in fresh:
            if scan.own_footprint is not None:
                latest_own = (geo[0], scan.own_footprint)
            groups.setdefault(scan.stamp_s, []).append((scan, age, geo))
        for stamp in sorted(groups):
            group = groups[stamp]
            clearing = [g for g in group if g[0].may_clear]
            if clearing:
                key = () if self.clears is None else ((float(now_s), tuple(float(v) for v in map_from_odom), stamp),)
                self._clear_group(clearing, state, free_stamp, *key)
            for scan, age, geo in group:
                marks = self._marks(scan, age, geo, suppress, own=not table_marks)
                if marks is not None:
                    self._mark_disks(state, *marks)
                    free_stamp[state == OCCUPIED] = np.nan
        if cfg.close_gap_m > 0:
            # A low plane sees a pallet as blocks with gaps; its deck and load are
            # still there. Along rows, columns and both diagonals, every cell
            # between two occupied cells at most 2 * close_gap_m apart is filled:
            # a pocket is flanked across its width all along, ends included
            # (Codex design P1: a disk closing left the ends), and unlike a convex
            # hull no concave open area around a long group is filled.
            state[_line_closed(state == OCCUPIED, int(round(2 * cfg.close_gap_m / res)))] = OCCUPIED
        if keep_occupied is not None:
            # bundle 5b (the real layer only): the baseline snapshot's final OCCUPIED -- its gap closing already in it,
            # so it goes in after this one's -- is kept before the width, the taper and the free stamps run once on
            # the merged state: a promoted no-return beam adds FREE and never clears an obstacle
            keep = np.asarray(keep_occupied, dtype=bool)
            if keep.shape != state.shape:
                raise ValueError(f"keep_occupied has shape {keep.shape}, the grid {state.shape}")
            state[keep] = OCCUPIED
        if cfg.free_min_width_m > 0 and (state == FREE).any():
            # A pocket a beam ran through is a free strip narrower than any truck;
            # if a flank was hidden, closing could not fill it. FREE survives only
            # where a disk free_min_width_m wide fits in free space -- the truck's
            # own outline counts as room, so the strip along its side survives.
            free = state == FREE
            support = free.copy()
            if latest_own is not None:
                self._add_body(support, latest_own[0], latest_own[1])
            radius = cfg.free_min_width_m / 2 / res
            disk = _disk_offsets(radius)
            opened = _opened(support, radius, disk) & free
            state[free & ~opened] = UNKNOWN
        if cfg.taper_m > 0 and (state == OCCUPIED).any():
            # A plane sees an object at its own height; a cone or a sack is wider
            # at the floor, and a beam grazing it at the plane clears cells its
            # foot covers (P0b: traffic cones, 0.103 m radius at 0.10 m, 0.118 m
            # at 0.03 m). FREE keeps this distance from every OCCUPIED cell.
            occ = state == OCCUPIED
            k = int(ceil(cfg.taper_m / res)) + 1
            near = occ.copy()
            nx_, ny_ = occ.shape
            big = np.zeros((nx_ + 2 * k, ny_ + 2 * k), dtype=bool)
            big[k:k + nx_, k:k + ny_] = occ
            for di in range(-k, k + 1):
                for dj in range(-k, k + 1):
                    if res * np.hypot(max(abs(di) - 1, 0), max(abs(dj) - 1, 0)) <= cfg.taper_m:
                        near |= big[k + di:k + di + nx_, k + dj:k + dj + ny_]
            state[(state == FREE) & near] = UNKNOWN
        free_stamp[state != FREE] = np.nan
        return GridSnapshot(
            state, free_stamp, now_s, tuple(float(v) for v in map_from_odom), correction_version, used, newest,
            cfg.x_min_m, cfg.y_min_m, res,
        )

    def _geometry(self, scan, map_from_odom):
        rear_map = compose(map_from_odom, scan.odom_rear)
        laser = compose(rear_map, scan.laser_in_rear)
        ranges = np.asarray(scan.ranges_m, dtype=float)
        angles = np.asarray(scan.angles_rad, dtype=float) + laser[2]
        usable = ~np.asarray(scan.self_hit, dtype=bool)
        limit = np.asarray(scan.limit_m, dtype=float) if scan.limit_m is not None else np.full(len(ranges), np.inf)
        return rear_map, laser, ranges, np.cos(angles), np.sin(angles), usable, limit

    def near_occupied(self, now_s: float, map_from_odom, occupied, *, suppress=None, growth_range_m: float = 1.5):
        """The cells of ``occupied`` (a snapshot's final OCCUPIED of this grid, same instant and correction) that stay
        occupied with every hit grown as if seen from at most ``growth_range_m``: what the planner may expect a far wall
        to look like once the truck is there, its load's front 1.4 m before the rear axle (plan
        2026-12-17-far-growth-replan). Never more than ``occupied``."""
        cfg = self.config
        state = np.zeros(cfg.shape, dtype=np.uint8)
        for scan in self.scans:
            age = now_s - scan.stamp_s
            if age < -1e-9 or age > cfg.occupied_max_age_s:
                continue
            marks = self._marks(scan, age, self._geometry(scan, map_from_odom), suppress, growth_range_m)
            if marks is not None:
                self._mark_disks(state, *marks)
        occ = state == OCCUPIED
        if cfg.close_gap_m > 0:
            occ = occ | _line_closed(occ, int(round(2 * cfg.close_gap_m / cfg.resolution_m)))
        return occ & np.asarray(occupied, dtype=bool)

    def unseen(self, now_s: float, map_from_odom, occupied, *, near_m: float = 1.5) -> np.ndarray:
        """The cells the drive permission would not pass even with the truck near them (docs/plans/2026-12-25-confirmed-way.md):
        within the beams' reach, not in ``occupied``, and not FREE by the snapshot's own rules with the shrink of ``near_m``
        from the rear axle at every distance. What lies past the reach is not judged: the truck sees it on its way."""
        cfg, res = self.config, self.config.resolution_m
        fresh = [s for s in self.scans if s.may_clear and -1e-9 <= now_s - s.stamp_s <= cfg.free_max_age_s]
        shrink = self.radius_m(cfg.use_age_s, near_m, sensor=False)
        if not fresh or shrink is None:
            return np.zeros(cfg.shape, dtype=bool)
        geos = [self._geometry(s, map_from_odom) for s in fresh if s.stamp_s == fresh[-1].stamp_s]
        rear, laser = geos[-1][:2]
        seen = np.logical_or.reduce([self._beams(geo) for geo in geos])

        def with_body(mask):
            out = mask.copy()
            if fresh[-1].own_footprint is not None:
                self._add_body(out, rear, fresh[-1].own_footprint)
            return out
        occupied = np.asarray(occupied, dtype=bool)
        free = _erode(with_body(seen), shrink / res) & ~occupied
        if cfg.free_min_width_m > 0:
            radius = cfg.free_min_width_m / 2 / res
            free &= _opened(with_body(free), radius, _disk_offsets(radius))
        if cfg.taper_m > 0:
            free &= ~_dilate(occupied, cfg.taper_m / res + 1.0)
        gx = cfg.x_min_m + (np.arange(cfg.shape[0]) + 0.5) * res
        gy = cfg.y_min_m + (np.arange(cfg.shape[1]) + 0.5) * res
        reach = np.hypot(gx[:, None] - laser[0], gy[None, :] - laser[1]) <= cfg.max_clear_m - 2.0 * shrink
        return reach & ~free & ~occupied

    def _beams(self, geo) -> np.ndarray:
        """The cells one scan's beams crossed. Hit beams stop short of the hit by the range error bound and a cell: a beam
        that reads long must not clear the surface it hit."""
        cfg = self.config
        _, laser, ranges, cos_a, sin_a, usable, limit = geo
        finite = np.isfinite(ranges)
        clear_to = np.where(ranges == np.inf, cfg.max_clear_m, np.where(finite, np.minimum(ranges, cfg.max_mark_m), 0.0))
        clear_to = np.where(usable, np.minimum(np.minimum(clear_to, cfg.max_clear_m), limit), 0.0)
        bound = cfg.sensor_bound_at(np.where(finite, ranges, 0.0))
        clear_to = np.where(finite & (ranges <= cfg.max_mark_m), clear_to - bound - cfg.resolution_m, clear_to)
        return self._ray_mask(laser, cos_a, sin_a, np.maximum(clear_to, 0.0))

    def _marks(self, scan, age, geo, suppress=None, growth_range_m=None, *, own: bool = False):
        """(x, y, radius) of every OCCUPIED disk this scan places, or None. ``suppress``: see ``snapshot``.
        ``growth_range_m``: the radii of the hits beyond it as at it (``near_occupied``); None: each at its own range.
        ``own``: grown by this scan's own error (``less_error``), else by the table's."""
        cfg = self.config
        rear_map, laser, ranges, cos_a, sin_a, usable, limit = geo
        less = scan.less_error if own else (0.0, 0.0)
        r_occ = self.radius_m(age, 0.0, less=less)
        if r_occ is None:
            return None
        r_odo = self.radius_m(age, 0.0, sensor=False, less=less)  # without the range bound, added per hit below
        xs, ys, rs = [], [], []
        hit = (
            usable & np.isfinite(ranges) & (ranges >= cfg.range_min_m) & (ranges <= cfg.max_mark_m)
            & (ranges <= limit)
        )
        if suppress:
            hx = laser[0] + np.where(hit, ranges, 0.0) * cos_a
            hy = laser[1] + np.where(hit, ranges, 0.0) * sin_a
            for entry in suppress:
                cx, cy, yaw, half_l, half_w = entry[:5]
                grow = cfg.sensor_bound_at(np.where(hit, ranges, 0.0)) if len(entry) > 5 and entry[5] else 0.0
                c, s_ = cos(yaw), sin(yaw)
                along = (hx - cx) * c + (hy - cy) * s_
                across = -(hx - cx) * s_ + (hy - cy) * c
                hit = hit & ~((np.abs(along) <= half_l + grow) & (np.abs(across) <= half_w + grow))
        if hit.any():
            px = laser[0] + ranges[hit] * cos_a[hit]
            py = laser[1] + ranges[hit] * sin_a[hit]
            rho = np.hypot(px - rear_map[0], py - rear_map[1])
            _, psi = self._error(age, less)
            grown_at = ranges[hit]
            if growth_range_m is not None:
                rho, grown_at = np.minimum(rho, growth_range_m), np.minimum(grown_at, growth_range_m)
            bound = cfg.sensor_bound_at(grown_at)  # const: sensor_bound_m, so r_odo + bound == r_occ as before
            xs.append(px), ys.append(py), rs.append(r_odo + bound + 2 * rho * np.sin(psi / 2))
        near = usable & ((ranges == -np.inf) | (np.isfinite(ranges) & (ranges < cfg.range_min_m)))
        if near.any():
            res = cfg.resolution_m
            steps = np.linspace(0.0, cfg.range_min_m, max(2, int(ceil(cfg.range_min_m / (res / 2))) + 1))
            px = (laser[0] + np.outer(cos_a[near], steps)).ravel()
            py = (laser[1] + np.outer(sin_a[near], steps)).ravel()
            # a hit nearer than range_min: the bound at range_min (const: r_occ as before)
            near_r = r_odo + float(cfg.sensor_bound_at(np.array(cfg.range_min_m)))
            xs.append(px), ys.append(py), rs.append(np.full(px.shape, near_r))
        if not xs:
            return None
        return np.concatenate(xs), np.concatenate(ys), np.concatenate(rs)

    def _inside_free(self, group) -> bool:
        """Whether a same-instant group's beams may free the inside cells: the scans' own verdicts when any is given
        (every one approved), else the run-wide flag (PR-c1 C5)."""
        flags = [getattr(scan, "inside_free", None) for scan, _age, _geo in group]
        if all(f is None for f in flags):
            return bool(self.config.inside_free_observed)
        return all(f is True for f in flags)

    @staticmethod
    def _group_less(group) -> tuple[float, float]:
        return tuple(min(float(scan.less_error[k]) for scan, _age, _geo in group) for k in (0, 1))

    def _clear_group(self, group, state, free_stamp, key=None):
        """FREE where the beams of same-instant scans passed, shrunk once by their error radius. ``key``: ``clears``'s."""
        if CLEAR_KERNEL and all(b > a for a, b in zip(self.config.rho_bands_m, self.config.rho_bands_m[1:])):
            steps = None if self.clears is None else self.clears.get(key)
            if steps is None:
                steps = self._clear_group_cells(group)
                if self.clears is not None:
                    self.clears[key] = steps
            for inside, i, j in steps:
                if inside:
                    ok = state[i, j] != OCCUPIED
                    i, j = i[ok], j[ok]
                state[i, j] = FREE
                free_stamp[i, j] = group[0][0].stamp_s
            return
        cfg = self.config
        nx, ny = cfg.shape
        res = cfg.resolution_m
        raw = np.zeros((nx, ny), dtype=bool)
        for scan, age, geo in group:
            raw |= self._beams(geo)
        if not raw.any():
            return
        scan, age, geo = group[0]
        rear_map = geo[0]
        inside_free_ = self._inside_free(group)
        less = self._group_less(group)
        # Support for the shrink: every cell the body may touch is not an
        # external obstacle. Withheld from FREE: only cells wholly inside the
        # body (centre inside it shrunk by a half diagonal) -- a subset of the
        # cells the drive permission exempts (Codex L0b P1) only while the truck
        # stands where it was scanned; inside_free_observed frees them on the
        # beams alone, so a moved truck's check finds them seen.
        own = self._rect_mask(rear_map, scan.own_footprint, grow_m=cfg.half_diagonal_m) if scan.own_footprint else None
        inside = self._rect_mask(rear_map, scan.own_footprint, grow_m=-cfg.half_diagonal_m) if scan.own_footprint else None
        support = raw | own if own is not None else raw
        gx = cfg.x_min_m + (np.arange(nx) + 0.5) * res
        gy = cfg.y_min_m + (np.arange(ny) + 0.5) * res
        rho = np.hypot(gx[:, None] - rear_map[0], gy[None, :] - rear_map[1])
        lower = 0.0
        for edge in cfg.rho_bands_m:
            band = (rho >= lower) & (rho < edge)
            lower = edge
            if not (band & raw).any():
                continue
            # Sized for the oldest age this evidence may still be used at
            # (use_age_s), so it stays valid between snapshots (Codex L0 P1).
            r_band = self.radius_m(max(age, cfg.use_age_s), edge, sensor=False, less=less)
            if r_band is None or r_band > cfg.free_r_cap_m:
                continue
            eroded = _erode(support, r_band / res) & raw & band
            if inside is not None:
                eroded &= ~inside
            state[eroded] = FREE
            free_stamp[eroded] = scan.stamp_s
            if inside is not None and inside_free_:
                # the beams alone (no body in the support), never over an OCCUPIED cell (the closing's end points)
                seen = _erode(raw, r_band / res) & raw & band & inside & (state != OCCUPIED)
                state[seen] = FREE
                free_stamp[seen] = scan.stamp_s

    def _clear_group_cells(self, group) -> list:
        """_clear_group judged at the beams' cells (plan 5.26): the same raw, the same body rectangles, each beam
        cell's band from its own rho, and for each acting band the erosion's test at that band's cells only. The cells it
        frees, in order: ``(inside, i, j)``; those inside the truck (``inside``) only where nothing is OCCUPIED."""
        cfg = self.config
        nx, ny = cfg.shape
        res = cfg.resolution_m
        raw = np.zeros((nx, ny), dtype=bool)
        for scan, age, geo in group:
            raw |= self._beams(geo)
        steps: list = []
        if not raw.any():
            return steps
        scan, age, geo = group[0]
        rear_map = geo[0]
        inside_free_ = self._inside_free(group)
        less = self._group_less(group)
        ci, cj = np.nonzero(raw)
        support = raw
        keep = np.ones(len(ci), dtype=bool)
        if scan.own_footprint:
            # the body rectangles where they are read: the grown one (support) over the cells its circumscribed disk
            # can reach, the shrunk one (withheld) at the beam cells -- _rect_mask's own element expressions
            fp = scan.own_footprint
            i0, i1, j0, j1 = self._body_cells(rear_map, fp)
            if i0 < i1 and j0 < j1:
                wi, wj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing="ij")
                own = np.zeros((nx, ny), dtype=bool)
                own[i0:i1, j0:j1] = self._rect_at(rear_map, fp, cfg.half_diagonal_m, wi, wj)
                support = raw | own
            keep = ~self._rect_at(rear_map, fp, -cfg.half_diagonal_m, ci, cj)
        gx = cfg.x_min_m + (np.arange(nx) + 0.5) * res
        gy = cfg.y_min_m + (np.arange(ny) + 0.5) * res
        rho = np.hypot(gx[ci] - rear_map[0], gy[cj] - rear_map[1])  # the original's elements, at the raw cells
        cache: dict = {}
        raw_cache: dict = {}  # one erosion cache per mask: the numba path keeps its mask's offsets table in it
        lower = 0.0
        for edge in cfg.rho_bands_m:
            in_band = (rho >= lower) & (rho < edge)
            lower = edge
            if not in_band.any():
                continue
            r_band = self.radius_m(max(age, cfg.use_age_s), edge, sensor=False, less=less)
            if r_band is None or r_band > cfg.free_r_cap_m:
                continue
            if inside_free_:
                sel_in = in_band & ~keep
                if sel_in.any():
                    ii, jj = ci[sel_in], cj[sel_in]
                    disk = _offsets_cached(max(r_band / res, 0.0))
                    if WINDOWS:  # the cells the test reads for these ones; what lies outside the window lies outside the grid
                        pad = int(np.abs(disk).max())
                        a, b = max(0, int(ii.min()) - pad), max(0, int(jj.min()) - pad)
                        ok_in = _cells_eroded(raw[a:int(ii.max()) + pad + 1, b:int(jj.max()) + pad + 1], ii - a, jj - b, disk, {})
                    else:
                        ok_in = _cells_eroded(raw, ii, jj, disk, raw_cache)
                    steps.append((True, ii[ok_in], jj[ok_in]))
            sel = in_band & keep
            if not sel.any():
                continue
            bi, bj = ci[sel], cj[sel]
            ok = _cells_eroded(support, bi, bj, _offsets_cached(max(r_band / res, 0.0)), cache)
            steps.append((False, bi[ok], bj[ok]))
        return steps

    def _body_cells(self, rear, fp) -> tuple[int, int, int, int]:
        """i0, i1, j0, j1: the cells the circle around the body's rectangle, grown by a half diagonal, can reach."""
        cfg = self.config
        (nx, ny), res = cfg.shape, cfg.resolution_m
        reach = sqrt(max(fp[0], fp[1]) ** 2 + fp[2] ** 2) + 2 * cfg.half_diagonal_m + res
        return (max(0, int(np.floor((rear[0] - reach - cfg.x_min_m) / res)) - 1), min(nx, int(np.ceil((rear[0] + reach - cfg.x_min_m) / res)) + 1),
                max(0, int(np.floor((rear[1] - reach - cfg.y_min_m) / res)) - 1), min(ny, int(np.ceil((rear[1] + reach - cfg.y_min_m) / res)) + 1))

    def _add_body(self, mask, rear, fp) -> None:
        """The cells the body touches added to ``mask``."""
        if not WINDOWS:
            mask |= self._rect_mask(rear, fp, grow_m=self.config.half_diagonal_m)
            return
        i0, i1, j0, j1 = self._body_cells(rear, fp)
        if i0 < i1 and j0 < j1:
            ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing="ij")
            mask[i0:i1, j0:j1] |= self._rect_at(rear, fp, self.config.half_diagonal_m, ii, jj)

    def _rect_at(self, rear, footprint, grow_m: float, ii, jj) -> np.ndarray:
        """_rect_mask at the cells (ii, jj) only, by its own element expressions (the same float operations in the
        same order, so the same bits)."""
        cfg = self.config
        front, back, half = footprint[0] + grow_m, footprint[1] + grow_m, footprint[2] + grow_m
        gx = cfg.x_min_m + (ii + 0.5) * cfg.resolution_m - rear[0]
        gy = cfg.y_min_m + (jj + 0.5) * cfg.resolution_m - rear[1]
        c, s = cos(rear[2]), sin(rear[2])
        u = gx * c + gy * s
        v = -gx * s + gy * c
        return (u <= front) & (u >= -back) & (np.abs(v) <= half)

    def _rect_mask(self, rear, footprint, *, grow_m: float) -> np.ndarray:
        """Cells whose centre lies inside the footprint rectangle grown by grow_m
        at the rear-axle pose (a half diagonal covers every cell it touches)."""
        cfg = self.config
        nx, ny = cfg.shape
        front, back, half = footprint[0] + grow_m, footprint[1] + grow_m, footprint[2] + grow_m
        gx = cfg.x_min_m + (np.arange(nx) + 0.5) * cfg.resolution_m - rear[0]
        gy = cfg.y_min_m + (np.arange(ny) + 0.5) * cfg.resolution_m - rear[1]
        c, s = cos(rear[2]), sin(rear[2])
        u = gx[:, None] * c + gy[None, :] * s
        v = -gx[:, None] * s + gy[None, :] * c
        return (u <= front) & (u >= -back) & (np.abs(v) <= half)

    def _ray_mask(self, laser, cos_a, sin_a, lengths) -> np.ndarray:
        """Cells crossed by each beam from the sensor to its length (half-cell samples, conservative)."""
        cfg = self.config
        nx, ny = cfg.shape
        mask = np.zeros((nx, ny), dtype=bool)
        step = cfg.resolution_m / 2
        longest = float(lengths.max()) if len(lengths) else 0.0
        if longest <= 0:
            return mask
        s = np.arange(0.0, longest + 1e-9, step)
        if kernels.mode() == "numba":
            from forklift_core.perception import grid_numba

            return grid_numba.ray_mask(nx, ny, float(cfg.x_min_m), float(cfg.y_min_m), float(cfg.resolution_m),
                                       float(laser[0]), float(laser[1]), np.ascontiguousarray(cos_a, dtype=float),
                                       np.ascontiguousarray(sin_a, dtype=float),
                                       np.ascontiguousarray(lengths, dtype=float), s)
        keep = s[None, :] <= lengths[:, None]
        x = laser[0] + cos_a[:, None] * s[None, :]
        y = laser[1] + sin_a[:, None] * s[None, :]
        i = np.floor((x[keep] - cfg.x_min_m) / cfg.resolution_m).astype(int)
        j = np.floor((y[keep] - cfg.y_min_m) / cfg.resolution_m).astype(int)
        inside = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        mask[i[inside], j[inside]] = True
        return mask

    def _mark_disks(self, state, px, py, radii) -> None:
        """OCCUPIED in every cell whose square comes within each radius of its point."""
        cfg = self.config
        res = cfg.resolution_m
        nx, ny = cfg.shape
        ci = np.floor((px - cfg.x_min_m) / res).astype(int)
        cj = np.floor((py - cfg.y_min_m) / res).astype(int)
        # The point sits anywhere in its cell: mark every cell whose square a
        # disk of radius r around any point of that cell can touch.
        levels = np.ceil(radii / (res / 4)) * (res / 4)
        for level in np.unique(levels):
            sel = levels == level
            offsets = _offsets_cached(level / res)
            at = np.unique(ci[sel] * (1 << 32) + cj[sel])  # near returns share a cell: its disk is drawn once
            cj_ = (at + (1 << 31)) % (1 << 32) - (1 << 31)
            ti = (((at - cj_) >> 32)[:, None] + offsets[None, :, 0]).ravel()
            tj = (cj_[:, None] + offsets[None, :, 1]).ravel()
            inside = (ti >= 0) & (ti < nx) & (tj >= 0) & (tj < ny)
            state[ti[inside], tj[inside]] = OCCUPIED


def snapshot_to_occupancy(snapshot: GridSnapshot):
    """The planner's view: OccupancyGrid of the OCCUPIED cells (unknown is free to it)."""
    from forklift_core.planning.grid_collision import OccupancyGrid

    return OccupancyGrid(
        snapshot.origin_x_m, snapshot.origin_y_m, snapshot.resolution_m, snapshot.occupied,
        version=snapshot.correction_version,
    )


__all__ = [
    "FREE",
    "OCCUPIED",
    "UNKNOWN",
    "AgeErrorTable",
    "GridConfig",
    "GridSnapshot",
    "ObstacleGrid",
    "ObstacleScan",
    "snapshot_to_occupancy",
]
