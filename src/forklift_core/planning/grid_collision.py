"""Footprint collision against an occupancy grid (priority-5 plan D3).

docs/plans/2026-10-04-lidar-obstacle-map.md: the planner checks the rotated
footprint rectangle against every occupied cell it overlaps, each cell taken
as the closed axis-aligned square it covers. No point sampling: a 5 cm point
lattice misses a cell the rectangle cuts (Codex P1 counterexample, kept as a
test). A lower bound on the distance to the nearest occupied cell centre
first passes poses that are certainly clear; it never changes an answer, only
skips work. The bound comes from square windows counted on a summed-area
table: no occupied cell within k cells (Chebyshev) means the nearest
occupied centre is at least (k + 1) cells away. numpy only.

Unknown cells are not obstacles here -- the global plan is optimistic about
what nobody has seen; whether the truck may actually enter is the drive
permission's job (plan D4), not the planner's.
"""

from __future__ import annotations

import copy
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from math import ceil, cos, floor, hypot, isfinite, sin, sqrt

import numpy as np
from forklift_core import kernels
from forklift_core.planning.geometry import Bounds, Footprint, FootprintCollisionChecker, Rectangle


@dataclass(frozen=True)
class OccupancyGrid:
    """Occupied cells of an axis-aligned grid; cell (i, j) covers
    [x0 + i r, x0 + (i + 1) r] x [y0 + j r, y0 + (j + 1) r], closed."""

    origin_x_m: float
    origin_y_m: float
    resolution_m: float
    occupied: np.ndarray  # bool (nx, ny)
    version: int = 0
    # the cells still occupied with far hits grown as from near (``ObstacleGrid.near_occupied``), for the plan worker's
    # second try (plan 2026-12-17-far-growth-replan); None: none (the simulation's grids)
    near: np.ndarray | None = field(default=None, repr=False, compare=False, metadata={"record_omit_default": True})
    # the cells the drive permission would hold the truck before even from near: neither occupied nor seen empty
    # (``ObstacleGrid.unseen``, docs/plans/2026-12-25-confirmed-way.md); None: none (the simulation's grids)
    unseen: np.ndarray | None = field(default=None, repr=False, compare=False, metadata={"record_omit_default": True})
    _clear_cells: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        # An independent, read-only copy: the distance cache is computed once,
        # so a caller editing its array afterwards must not change answers
        # (Codex L0 P2).
        occupied = np.array(self.occupied, dtype=bool, copy=True)
        occupied.setflags(write=False)
        if occupied.ndim != 2 or not occupied.size:
            raise ValueError("occupied must be a non-empty 2D array")
        if not (isfinite(self.resolution_m) and self.resolution_m > 0):
            raise ValueError("resolution_m must be positive")
        object.__setattr__(self, "occupied", occupied)
        # the fast modes' table is the reference's, cell for cell (a judged batch run stays on ``reference``)
        table = _clear_radius_cells if kernels.mode() == "reference" else _clear_radius_cells_fast
        object.__setattr__(self, "_clear_cells", table(occupied))
        object.__setattr__(self, "_empty", not occupied.any())  # read at every check: never a pass over the cells there

    @property
    def half_diagonal_m(self) -> float:
        return self.resolution_m * sqrt(2) / 2

    def near_grid(self) -> OccupancyGrid | None:
        """The grid of ``near``; None without one."""
        return None if self.near is None else replace(self, occupied=self.near, near=None)

    def with_near(self, near: np.ndarray | None, unseen: np.ndarray | None = None) -> OccupancyGrid:
        """This grid with its ``near`` view and its ``unseen`` cells. The cells and their distance table are the same read-only arrays:
        ``dataclasses.replace`` would make the table again (a quarter of the real layer's planning job)."""
        out = copy.copy(self)
        object.__setattr__(out, "near", near)
        object.__setattr__(out, "unseen", unseen)
        return out

    def cell_of(self, x_m: float, y_m: float) -> tuple[int, int]:
        return (
            int(floor((x_m - self.origin_x_m) / self.resolution_m)),
            int(floor((y_m - self.origin_y_m) / self.resolution_m)),
        )

    def centre_distance_lower_m(self, x_m: float, y_m: float) -> float:
        """A lower bound on the distance from the centre of the cell holding
        (x, y) to the nearest occupied cell centre."""
        if self._empty:
            return float("inf")
        i, j = self.cell_of(x_m, y_m)
        if 0 <= i < self.occupied.shape[0] and 0 <= j < self.occupied.shape[1]:
            return float(self._clear_cells[i, j] + 1) * self.resolution_m
        return self._outside_distance(x_m, y_m)

    def _outside_distance(self, x_m: float, y_m: float) -> float:
        # Distance from a point outside the grid to the grid's box is a lower
        # bound on the distance to any occupied centre inside it.
        nx, ny = self.occupied.shape
        x1 = self.origin_x_m + nx * self.resolution_m
        y1 = self.origin_y_m + ny * self.resolution_m
        dx = max(self.origin_x_m - x_m, 0.0, x_m - x1)
        dy = max(self.origin_y_m - y_m, 0.0, y_m - y1)
        return hypot(dx, dy)


CLEAR_LEVELS_CELLS = (0, 2, 4, 8, 12, 16, 20, 24, 28, 32, 40, 48, 56, 64, 80, 96, 128)


def _clear_radius_cells(occupied: np.ndarray) -> np.ndarray:
    """Per cell, the largest listed k with no occupied cell within k cells (Chebyshev); -1 if itself occupied."""
    nx, ny = occupied.shape
    table = np.zeros((nx + 1, ny + 1), dtype=np.int64)
    table[1:, 1:] = np.cumsum(np.cumsum(occupied, axis=0), axis=1)
    i = np.arange(nx)[:, None]
    j = np.arange(ny)[None, :]
    clear = np.full(occupied.shape, -1, dtype=np.int64)
    for k in CLEAR_LEVELS_CELLS:
        i0, i1 = np.clip(i - k, 0, nx), np.clip(i + k + 1, 0, nx)
        j0, j1 = np.clip(j - k, 0, ny), np.clip(j + k + 1, 0, ny)
        count = table[i1, j1] - table[i0, j1] - table[i1, j0] + table[i0, j0]
        empty = count == 0
        if not empty.any():
            break
        clear[empty] = k
    return clear


def _clear_radius_cells_fast(occupied: np.ndarray) -> np.ndarray:
    """``_clear_radius_cells`` with the clipped indices replaced by slices of a sum padded with its edge values."""
    nx, ny = occupied.shape
    pad = CLEAR_LEVELS_CELLS[-1]
    table = np.zeros((nx + 1, ny + 1), dtype=np.int64)
    np.cumsum(np.cumsum(occupied, axis=0), axis=1, out=table[1:, 1:])
    table = np.pad(table, ((pad, pad), (pad, pad)), mode="edge")
    clear = np.full(occupied.shape, -1, dtype=np.int64)
    for k in CLEAR_LEVELS_CELLS:
        lo, hi = pad - k, pad + k + 1
        i0, i1, j0, j1 = slice(lo, lo + nx), slice(hi, hi + nx), slice(lo, lo + ny), slice(hi, hi + ny)
        empty = table[i1, j1] - table[i0, j1] == table[i1, j0] - table[i0, j0]
        if not empty.any():
            break
        clear[empty] = k
    return clear


def rectangle_hits_squares(cx, cy, c, s, half_length, half_width, sq_x, sq_y, half) -> bool:
    """Separating-axis test of one oriented rectangle against many axis-aligned squares."""
    if not len(sq_x):
        return False
    dx = sq_x - cx
    dy = sq_y - cy
    ex = abs(c) * half_length + abs(s) * half_width
    ey = abs(s) * half_length + abs(c) * half_width
    proj = half * (abs(c) + abs(s))
    overlap = (
        (np.abs(dx) <= ex + half)
        & (np.abs(dy) <= ey + half)
        & (np.abs(dx * c + dy * s) <= half_length + proj)
        & (np.abs(-dx * s + dy * c) <= half_width + proj)
    )
    return bool(overlap.any())


def footprint_cells(grid: OccupancyGrid, footprint: Footprint, pose: Sequence[float], margin_m: float = 0.0) -> list:
    """The occupied cells the footprint grown by ``margin_m`` touches at ``pose`` (GridFootprintChecker's test), as world
    centres, nearest the rear axle first."""
    x, y, yaw = (float(v) for v in pose)
    c, s = cos(yaw), sin(yaw)
    offset = (footprint.front_m - footprint.rear_m) / 2
    ii, jj = np.nonzero(grid.occupied)
    r = grid.resolution_m
    sq_x, sq_y = grid.origin_x_m + (ii + 0.5) * r, grid.origin_y_m + (jj + 0.5) * r
    close = np.hypot(sq_x - x, sq_y - y) <= hypot(max(footprint.front_m, footprint.rear_m) + margin_m,
                                                  footprint.half_width_m + margin_m) + r
    sq_x, sq_y = sq_x[close], sq_y[close]
    got = [(float(a), float(b)) for a, b in zip(sq_x, sq_y)
           if rectangle_hits_squares(x + offset * c, y + offset * s, c, s, (footprint.front_m + footprint.rear_m) / 2 + margin_m,
                                     footprint.half_width_m + margin_m, np.array([a]), np.array([b]), r / 2)]
    return sorted(got, key=lambda p: hypot(p[0] - x, p[1] - y))


class GridFootprintChecker:
    """free(pose, margin) of the footprint against the occupied cells and the bounds.

    The same contract as FootprintCollisionChecker: pose is the rear axle,
    margin inflates every side, contact counts as collision, bounds must
    contain the whole inflated footprint, radius_m is the footprint's
    farthest corner from the axle (the planner's swept-arc bound).
    """

    def __init__(self, grid: OccupancyGrid, footprint: Footprint, bounds: Bounds, *, use_distance_transform=True):
        self.grid = grid
        self.footprint = footprint
        self.bounds = bounds
        self.radius_m = hypot(max(footprint.front_m, footprint.rear_m), footprint.half_width_m)
        self.use_distance_transform = use_distance_transform
        self.exact_checks = 0
        self.skipped_checks = 0

    def reach_m(self, margin_m: float) -> float:
        """R(m): the farthest the inflated footprint reaches from the rear axle."""
        fp = self.footprint
        return hypot(max(fp.front_m, fp.rear_m) + margin_m, fp.half_width_m + margin_m)

    def free(self, pose: Sequence[float], margin_m: float = 0.0) -> bool:
        x, y, yaw = pose
        if not (isfinite(x) and isfinite(y) and isfinite(yaw) and isfinite(margin_m)) or margin_m < 0:
            raise ValueError("pose and margin must be finite; margin nonnegative")
        cx, cy, _, _, _, _, ex, ey = self._box(x, y, yaw, margin_m)
        b = self.bounds
        if cx - ex < b.x_min_m or cx + ex > b.x_max_m or cy - ey < b.y_min_m or cy + ey > b.y_max_m:
            return False
        return self.cells_free(pose, margin_m)

    def _box(self, x, y, yaw, margin_m) -> tuple:
        """The inflated footprint: centre, cos and sin, half sizes and its half extents along the world axes."""
        c, s = cos(yaw), sin(yaw)
        fp = self.footprint
        offset = (fp.front_m - fp.rear_m) / 2
        half_length = (fp.front_m + fp.rear_m) / 2 + margin_m
        half_width = fp.half_width_m + margin_m
        return (x + offset * c, y + offset * s, c, s, half_length, half_width,
                abs(c) * half_length + abs(s) * half_width, abs(s) * half_length + abs(c) * half_width)

    def cells_free(self, pose: Sequence[float], margin_m: float) -> bool:
        """``free``'s cells alone, for a finite pose and margin whose footprint is inside the bounds."""
        x, y, yaw = pose
        g = self.grid
        if self.use_distance_transform:
            # The axle may sit anywhere in its cell (half diagonal) and each
            # occupied cell extends a half diagonal past its centre.
            if g.centre_distance_lower_m(x, y) > self.reach_m(margin_m) + 2 * g.half_diagonal_m:
                self.skipped_checks += 1
                return True
        self.exact_checks += 1
        cx, cy, c, s, half_length, half_width, ex, ey = self._box(x, y, yaw, margin_m)
        r = g.resolution_m
        nx, ny = g.occupied.shape
        i0 = max(int(floor((cx - ex - g.origin_x_m) / r)) - 1, 0)
        i1 = min(int(ceil((cx + ex - g.origin_x_m) / r)) + 1, nx)
        j0 = max(int(floor((cy - ey - g.origin_y_m) / r)) - 1, 0)
        j1 = min(int(ceil((cy + ey - g.origin_y_m) / r)) + 1, ny)
        if i0 >= i1 or j0 >= j1:
            return True
        ii, jj = np.nonzero(g.occupied[i0:i1, j0:j1])
        if not len(ii):
            return True
        sq_x = g.origin_x_m + (ii + i0 + 0.5) * r
        sq_y = g.origin_y_m + (jj + j0 + 0.5) * r
        return not rectangle_hits_squares(cx, cy, c, s, half_length, half_width, sq_x, sq_y, r / 2)


class CompositeChecker:
    """Rectangles (perception estimates, priors) and the grid, both must be free."""

    def __init__(self, rectangles: Sequence[Rectangle], grid: OccupancyGrid, footprint: Footprint, bounds: Bounds):
        self.rectangles = FootprintCollisionChecker(rectangles, footprint, bounds)
        self.grid = GridFootprintChecker(grid, footprint, bounds)
        self.footprint = footprint
        self.bounds = bounds
        self.radius_m = self.rectangles.radius_m

    def free(self, pose: Sequence[float], margin_m: float = 0.0) -> bool:
        # the rectangles' check has judged the pose, the margin and the same footprint in the same bounds
        return self.rectangles.free(pose, margin_m) and self.grid.cells_free(pose, margin_m)


def _one_layout(array, dtype) -> np.ndarray:
    """The array in the one type the kernel is compiled for: rows together (a map read from a picture is the other way
    round), read-only. Another type would be compiled on its first search."""
    out = np.require(array, dtype, "C").view()
    out.setflags(write=False)
    return out


class CompiledChecker(CompositeChecker):
    """``CompositeChecker`` with one motion's poses judged in one compiled call (``arc_numba``), the answer the same."""

    def __init__(self, rectangles, grid, footprint, bounds):
        super().__init__(rectangles, grid, footprint, bounds)
        from forklift_core.planning.arc_numba import arc_free

        self._arc = arc_free
        self._args = (float(footprint.front_m), float(footprint.rear_m), float(footprint.half_width_m),
                      np.array([bounds.x_min_m, bounds.x_max_m, bounds.y_min_m, bounds.y_max_m], dtype=float),
                      np.array(self.rectangles.obstacles, dtype=float).reshape(-1, 6), _one_layout(grid.occupied, bool),
                      _one_layout(grid._clear_cells, np.int64),  # noqa: SLF001
                      bool(grid._empty), float(grid.origin_x_m), float(grid.origin_y_m), float(grid.resolution_m))  # noqa: SLF001

    def arc_free(self, pose, count, ds, direction, curvature, sweep_m, clearance_m) -> bool:
        return self._arc(float(pose[0]), float(pose[1]), float(pose[2]), int(count), float(ds), int(direction), float(curvature),
                         float(sweep_m), float(clearance_m), *self._args)


@dataclass(frozen=True)
class SplitOccupancy:
    """Two grids for one footprint (priority-5 plan D5): the part behind
    split_front_m (body, mast, carriage) is checked against ``body`` -- the
    full grid -- and the part ahead of it (forks, or the carried pallet)
    against ``forks``, the grid with the perceived pallet's band cleared."""

    body: OccupancyGrid
    forks: OccupancyGrid
    split_front_m: float


class SplitChecker:
    def __init__(self, rectangles, split: SplitOccupancy, footprint: Footprint, bounds: Bounds):
        self.rectangles = FootprintCollisionChecker(rectangles, footprint, bounds)
        front = max(min(split.split_front_m, footprint.front_m), -footprint.rear_m)
        self.body = GridFootprintChecker(split.body, Footprint(front, footprint.rear_m, footprint.half_width_m), bounds)
        fork_len = footprint.front_m - front
        self.forks = (
            GridFootprintChecker(split.forks, Footprint(footprint.front_m, -front if front < 0 else 0.0, footprint.half_width_m), bounds)
            if fork_len > 0 else None
        )
        self._fork_rear = front
        self.footprint = footprint
        self.bounds = bounds
        self.radius_m = self.rectangles.radius_m

    def free(self, pose, margin_m: float = 0.0) -> bool:
        if not self.rectangles.free(pose, margin_m) or not self.body.free(pose, margin_m):
            return False
        if self.forks is None:
            return True
        # The fork part: a rectangle from split_front_m to the front, expressed as
        # a footprint about a point shifted to split_front_m along the heading.
        x, y, yaw = pose
        c, s_ = cos(yaw), sin(yaw)
        shifted = (x + self._fork_rear * c, y + self._fork_rear * s_, yaw)
        fp = self.footprint
        part = GridFootprintChecker(self.forks.grid, Footprint(fp.front_m - self._fork_rear, 0.0, fp.half_width_m), self.bounds)
        return part.free(shifted, margin_m)


@dataclass(frozen=True)
class WithPallets:
    """A grid, and low things beside it (pallets on the floor) that the truck is judged against by its own ``parts``, each as wide as it is:
    its outline is one rectangle as wide as the body to the end of the load, and would meet what stands 5 cm beside a pallet on the forks.
    To all else it is the grid."""

    grid: OccupancyGrid
    pallets: tuple  # Rectangle
    parts: tuple  # Footprint

    def __getattr__(self, name):
        if name.startswith("__") or name == "grid":
            raise AttributeError(name)
        return getattr(self.grid, name)


_NOTHING = OccupancyGrid(0.0, 0.0, 1.0, np.zeros((1, 1), bool))


class PartsChecker:
    """``WithPallets``'s: the outline on the grid, and each part off the pallets."""

    def __init__(self, obstacles, with_pallets: WithPallets, footprint: Footprint, bounds: Bounds):
        self.whole = make_checker(obstacles, footprint, bounds, with_pallets.grid)
        self.parts = [make_checker(with_pallets.pallets, part, bounds, _NOTHING) for part in with_pallets.parts]
        self.footprint, self.bounds, self.radius_m = footprint, bounds, self.whole.radius_m
        if hasattr(self.whole, "arc_free"):
            self.arc_free = lambda *motion: self.whole.arc_free(*motion) and all(p.arc_free(*motion) for p in self.parts)

    def free(self, pose: Sequence[float], margin_m: float = 0.0) -> bool:
        return self.whole.free(pose, margin_m) and all(p.free(pose, margin_m) for p in self.parts)


def make_checker(obstacles: Sequence[Rectangle], footprint: Footprint, bounds: Bounds, occupancy):
    if occupancy is None:
        return FootprintCollisionChecker(obstacles, footprint, bounds)
    if isinstance(occupancy, WithPallets):
        return PartsChecker(obstacles, occupancy, footprint, bounds)
    if isinstance(occupancy, SplitOccupancy):
        return SplitChecker(obstacles, occupancy, footprint, bounds)
    return (CompiledChecker if kernels.route_search() == "compiled" else CompositeChecker)(obstacles, occupancy, footprint, bounds)


def rasterize(rectangles: Sequence[Rectangle], bounds: Bounds, resolution_m: float) -> OccupancyGrid:
    """Grid of every cell whose square touches a rectangle (tests, truth comparisons).

    Rasterising can only grow an obstacle, never shrink it.
    """
    nx = max(1, ceil((bounds.x_max_m - bounds.x_min_m) / resolution_m))
    ny = max(1, ceil((bounds.y_max_m - bounds.y_min_m) / resolution_m))
    occupied = np.zeros((nx, ny), dtype=bool)
    xs = bounds.x_min_m + (np.arange(nx) + 0.5) * resolution_m
    ys = bounds.y_min_m + (np.arange(ny) + 0.5) * resolution_m
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    half = resolution_m / 2
    for o in rectangles:
        c, s = cos(o.yaw_rad), sin(o.yaw_rad)
        dx, dy = gx - o.x_m, gy - o.y_m
        hl, hw = o.length_m / 2, o.width_m / 2
        ex = abs(c) * hl + abs(s) * hw
        ey = abs(s) * hl + abs(c) * hw
        proj = half * (abs(c) + abs(s))
        occupied |= (
            (np.abs(dx) <= ex + half)
            & (np.abs(dy) <= ey + half)
            & (np.abs(dx * c + dy * s) <= hl + proj)
            & (np.abs(-dx * s + dy * c) <= hw + proj)
        )
    return OccupancyGrid(bounds.x_min_m, bounds.y_min_m, resolution_m, occupied)


__all__ = [
    "SplitChecker",
    "SplitOccupancy",
    "CompiledChecker",
    "CompositeChecker",
    "GridFootprintChecker",
    "OccupancyGrid",
    "footprint_cells",
    "make_checker",
    "rasterize",
    "rectangle_hits_squares",
]
