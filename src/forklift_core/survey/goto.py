"""Drive to a spot clicked on the survey map (docs/plans/2026-12-22-drive-to-spot.md D1-D4): the map as the planner's
grid and the standing matcher's frozen reference, the goal snapped to the nearest pose the truck can stand at and plan
to, and the rear encoders' odometry. No new planner and no new tracker: the existing ``plan_hybrid_astar`` plans,
``RearAxlePathTracker`` follows (in the client).

Frames: everything here is the survey map's frame (map <- rear axle), the bundle grid's own (rows = y)."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

import numpy as np

from forklift_core.localization.slam_map import dilated
from forklift_core.planning.geometry import Bounds, Footprint, FootprintCollisionChecker, Pose2D, Rectangle
from forklift_core.planning.grid_collision import OccupancyGrid, WithPallets, make_checker
from forklift_core.planning.hybrid_astar import (
    _through_bar,
    PlannerConfig,
    PlanResult,
    plan_hybrid_astar,
)
from forklift_core.planning.short_move import (  # noqa: F401 -- the drive's own names
    GENTLE,
    PLATFORM_PAD_M,
    SHORT_M,
    short_move,
)
from forklift_core.survey.drive_map_file import area_id

OCCUPIED_MIN = 50  # a bundle cell at or above this is a wall (the grid holds -1 unknown, 0..100)
ARRIVE_M = 0.15  # plan D4: the arrival tolerance
ARRIVE_RAD = math.radians(8.0)
SNAP_STEP_M = 0.1  # plan D4: the rings the goal is moved out along
SNAP_MAX_M = 3.0
SNAP_CONFIRM_M = 0.5  # a goal moved farther than this is shown and needs a second press (plan D4, agy 9)
SNAP_BUDGET_S = 8.0  # all candidates' planning together (Codex r2 P2; 5 s in the plan, raised once measured: one
# plan round a block takes 2-3 s on the laptop)
SNAP_TRY_S = 3.0  # one candidate's search at most
REACH_WEIGHT = 0.25  # the candidates' order: moved + this x the free-space route from the truck
SNAP_SPACING_M = 0.3  # candidates closer than this (and 0.3 rad) to one already planned are not planned again
AVOID_PAD_M = 0.25  # m a marked pallet is planned larger by: a person's mark on the map, 0.2-0.3 m off (plan B route D7)
PALLET_PAD_M = 0.10  # m the others on the floor are: put down up to 9 cm off (HIL 2027-01-02), and in a rack or a row with no more room than that
PALLET_ROOM_M, PALLET_OVER_M = 0.03, 0.12  # the truck stands this much freer of one than the clearance, or no motion begins there nor is the spot taken; by so much smaller one may be taken for it
BLADES_M, BLADES_HALF_M, LOAD_ASIDE_M = 0.346, 0.13, 0.02  # the blades' length and their outer edges off the middle; how far aside a load lies on them
AVOID_LESS_M = 0.02  # in steps of so much less, for one the truck stands nearer to than that
SNAP_COMPARE = 4  # a plain click: headings planned before the best path that changes gears is taken
SNAP_GEAR_M = 1.0  # a gear change as this much driving: the truck stands and steers for it
SNAP_EXTRA_M = 0.10  # a candidate keeps this beyond the planner's clearance: at the clearance's very edge the search
# exhausts itself (a goal 1 mm inside it took 18,944 expansions, 20 s, and no path)
NEAR_STEP_M, NEAR_MOST_M, NEAR_EXTRA_M, NEAR_TRY_S = 0.02, 0.18, 0.02, 1.5  # but first the spot nearest a goal with a heading, by finer steps and with little more
# than the clearance: beside the board of 2026-12-29 the rings took the pallet 20 cm from where it was shown, the clearance asks for 6


@dataclass(frozen=True)
class DriveMap:
    """A built survey map for driving: the bundle grid (int8, rows = y, -1 unknown, 0..100), its origin (x, y, yaw;
    yaw 0) and cell size, and the zone (x0, x1, y0, y1) every path and goal stays inside. ``erased``: (rows, cols) bool
    of the cells the build took something out of outside the survey zone (``drive_map_file.drive_area``): no path goes
    there and the permit's survey fallback does not call them free; the match and the drawn walls do not know them."""

    data: np.ndarray
    origin: tuple
    resolution_m: float
    zone: tuple
    map_id: str = ""
    erased: np.ndarray | None = None
    pallets: tuple = ()  # low things to go round by the truck's parts (``round_pallets``)
    parts: tuple = ()

    def __post_init__(self):
        d = np.array(self.data)  # its own, and closed: what is read from it once (the permit's sums) stays true
        if d.ndim != 2 or not d.size:
            raise ValueError("drive map: a 2-D grid")
        d.setflags(write=False)
        object.__setattr__(self, "data", d)
        if self.erased is not None:
            e = np.array(self.erased, dtype=bool)
            if e.shape != d.shape:
                raise ValueError("drive map: the erased cells are not the grid's")
            e.setflags(write=False)
            object.__setattr__(self, "erased", e)
        if abs(float(self.origin[2])) > 1e-9:
            raise ValueError("drive map: a rotated grid origin is not supported")
        x0, x1, y0, y1 = (float(v) for v in self.zone)
        if not (x1 > x0 and y1 > y0):
            raise ValueError("drive map: an empty zone")

    def wall_points(self) -> np.ndarray:
        """The occupied cells' centres (the frozen reference of the standing match, plan D1)."""
        rows, cols = np.nonzero(np.asarray(self.data) >= OCCUPIED_MIN)
        r = float(self.resolution_m)
        return np.column_stack((self.origin[0] + (cols + 0.5) * r, self.origin[1] + (rows + 0.5) * r))

    @property
    def area_id(self) -> str:
        """The map, its zone and its erased cells as one id (``drive_map_file.area_id``)."""
        return area_id(self.map_id, self.zone, self.erased)

    def grid(self) -> OccupancyGrid:
        """The planner's cells: walls, unknown, erased and everything outside the zone blocked (plan D4: the planner's
        own OccupancyGrid takes nothing it is not told as occupied)."""
        d = np.asarray(self.data)
        r = float(self.resolution_m)
        blocked = (d >= OCCUPIED_MIN) | (d < 0)
        if self.erased is not None:
            blocked |= self.erased
        h, w = d.shape
        cx = self.origin[0] + (np.arange(w) + 0.5) * r
        cy = self.origin[1] + (np.arange(h) + 0.5) * r
        x0, x1, y0, y1 = (float(v) for v in self.zone)
        outside = (cy[:, None] < y0) | (cy[:, None] > y1) | (cx[None, :] < x0) | (cx[None, :] > x1)
        grid = OccupancyGrid(float(self.origin[0]), float(self.origin[1]), r, (blocked | outside).T.copy())
        return WithPallets(grid, self.pallets, self.parts) if self.pallets else grid

    def avoiding(self, boxes, pad_m: float, *, stands=None) -> DriveMap:
        """This map with ``boxes`` ([x, y, yaw, length, width], map frame) blocked too, larger by ``pad_m`` on every side:
        what the LiDAR does not see and the survey does not hold (a pallet on the floor), for the plans alone. ``stands``: (the
        rear pose the way begins at, the outline, its clearance): one the truck stands nearer to already takes no more than
        leaves it that place, or no way begins there."""
        if not boxes:
            return self
        if stands is not None:
            pose, outline, clear = stands
            free = lambda m: make_checker((), outline, m.bounds(), m.grid()).free(tuple(pose), clear)  # noqa: E731
            if not free(self.avoiding(boxes, pad_m)) and free(self):
                out = self
                for box in boxes:
                    pads = np.arange(pad_m, 0.0, -AVOID_LESS_M)
                    out = next((m for m in (out.avoiding([box], float(p)) for p in pads) if free(m)), None) or out.avoiding([box], 0.0)
                return out
        d, r = np.array(self.data), float(self.resolution_m)
        cx = self.origin[0] + (np.arange(d.shape[1]) + 0.5) * r
        cy = self.origin[1] + (np.arange(d.shape[0])[:, None] + 0.5) * r
        for x, y, yaw, length, width in boxes:
            c, s = math.cos(yaw), math.sin(yaw)
            u, v = (cx - x) * c + (cy - y) * s, (cy - y) * c - (cx - x) * s
            half = r / 2 * (abs(c) + abs(s))  # a turned cell's reach
            d[(np.abs(u) <= length / 2 + pad_m + half) & (np.abs(v) <= width / 2 + pad_m + half)] = 100
        return replace(self, data=d)

    def thinned(self) -> DriveMap:
        """This map without the near row of each wall drawn two rows deep. The LiDAR sees a wall's face alone: marks in two rows say the
        face is about where they meet, the near one holds the returns that fell a cm or two before it (ws1 34223: 7 cm). One seen free
        from behind too stays whole."""
        d = np.asarray(self.data)
        occ, free = np.pad(d >= OCCUPIED_MIN, 2), np.pad(d == 0, 2)
        near = np.zeros_like(occ)
        for axis, way in ((0, 1), (0, -1), (1, 1), (1, -1)):
            near |= occ & np.roll(free, way, axis) & np.roll(occ, -way, axis) & ~np.roll(free, -2 * way, axis)
        out = np.array(d)
        out[near[2:-2, 2:-2]] = 0
        return replace(self, data=out)

    def round_platforms(self, platforms, pose, footprint: Footprint, clear_m: float) -> DriveMap:
        """This map with the platforms drawn on it ([x, y, yaw, depth, width, ...], lower than the LiDAR) blocked too, for
        the body, the forks and the load alike (docs/plans/2026-12-17-raised-drop.md 5, the approach). What the truck at
        ``pose`` covers now, ``clear_m`` more on every side, stays as it was: one drawn over or close beside it is driven
        away from, not a start with no way."""
        out = self.avoiding([p[:5] for p in platforms], PLATFORM_PAD_M)
        if out is self or pose is None:
            return out
        f, r, x, y, yaw = footprint, float(self.resolution_m), *pose
        cx = self.origin[0] + (np.arange(self.data.shape[1]) + 0.5) * r - x
        cy = self.origin[1] + (np.arange(self.data.shape[0])[:, None] + 0.5) * r - y
        c, s, more = math.cos(yaw), math.sin(yaw), clear_m + 2 * r  # the checker's own reach past the outline
        u, v = cx * c + cy * s, cy * c - cx * s
        here = (u >= -f.rear_m - more) & (u <= f.front_m + more) & (np.abs(v) <= f.half_width_m + more)
        return replace(out, data=np.where(here, self.data, out.data))

    def round_pallets(self, boxes, here, to, footprint: Footprint, outline, clear_m: float, pad_m: float = PALLET_PAD_M) -> DriveMap:
        """This map with the other pallets on the floor ([x, y, yaw, depth, width], the map frame) to go round, by the truck's own shape (``parts_of``).
        ``here``, ``to``: where the truck stands and where it is to (None: no matter): one nearer to it there is kept off by no more than leaves it
        that place, so a pallet may be picked up from between others and put down beside them. One that stands where it is to keeps all its room:
        another place is found beside it. Only one the truck itself stands in is none."""
        if not boxes:
            return self
        parts, kept = parts_of(footprint, outline, max(b[4] for b in boxes)), []
        for x, y, yaw, depth, width in boxes:
            def room(one, *poses):
                near = [FootprintCollisionChecker([one], p, Bounds(-1e6, 1e6, -1e6, 1e6)) for p in parts]
                return all(c.free(tuple(pose), clear_m + PALLET_ROOM_M) for c in near for pose in poses if pose is not None)

            pads = [float(pad) for pad in np.arange(pad_m, -PALLET_OVER_M - 1e-9, -0.01)]
            sizes = [Rectangle(x, y, depth + 2 * pad, width + 2 * pad, yaw) for pad in pads]
            one = next((q for q in sizes if room(q, here, to)), None) or next((q for q in sizes if room(q, here)), None)
            kept += [] if one is None else [one]
        return replace(self, pallets=tuple(kept), parts=parts)

    def bounds(self) -> Bounds:
        x0, x1, y0, y1 = (float(v) for v in self.zone)
        return Bounds(x0, x1, y0, y1)


@dataclass
class Snap:
    """Where the truck will go for a click: ``pose`` None when nothing within reach can be planned to."""

    pose: tuple | None
    moved_m: float
    reason: str  # "as_clicked" | "moved" | "no_spot" | "no_path" | "timeout"
    plan: PlanResult | None = None
    confirm: bool = False  # moved over SNAP_CONFIRM_M: shown, a second press goes
    tried: int = 0


BESIDE_HALF_M = 0.015  # the outline's half width is 4.5 cm past the truck's own; the walls of the map are up to a cell (5 cm) nearer than they are
BESIDE_OWN_M = 0.03  # and so much past it is what is left of that on a way along a wall (``beside``)
NARROW_TURN_M = 0.06  # an aisle's; a trailer's goal says less, for the way along its wall

ALONG_MOST_RAD, ALONG_LEAST_M, ALONG_APART_RAD = math.radians(5.0), 1.0, math.radians(1.5)  # a mark is wrong by so much at most (nine of the truck's were by
# up to 4.4 deg of one reading); so long a wall says its angle to a degree or so (cells of 5 cm); two that differ by more are no two sides of one place
ALONG_REACH_M, ALONG_OFF_M, ALONG_BAND_M = (-3.0, 1.0), 0.15, 0.06  # looked at along the marked line, from its face; how far off where it was said; its marks


ALONG_ROOM_M, ALONG_BACK_M = 0.10, 0.8  # a way in with this much room beside it (what the usual ways keep) goes as marked; looked at so far back from the spot


def said_walls(face_xy, yaw: float, beside) -> np.ndarray:
    """The side walls as they were said to stand, heading ``yaw`` for the last ``ALONG_LEAST_M`` before the face: for one the map has not."""
    u = np.arange(-ALONG_LEAST_M, 0.001, 0.05)
    a, b = np.concatenate([u, u]), np.repeat([float(beside[0]), -float(beside[1])], len(u))
    return np.stack([face_xy[0] + a * math.cos(yaw) - b * math.sin(yaw), face_xy[1] + a * math.sin(yaw) + b * math.cos(yaw)], axis=1)


def room_beside(dmap: DriveMap, footprint: Footprint, pose, walls) -> float:
    """The least room (m) between the truck coming straight to ``pose`` and the map's marks or ``walls`` (``said_walls``)."""
    q, (x, y, w) = np.concatenate([dmap.wall_points().reshape(-1, 2), walls]), pose
    c, s = math.cos(w), math.sin(w)
    u, v = (q[:, 0] - x) * c + (q[:, 1] - y) * s, (q[:, 1] - y) * c - (q[:, 0] - x) * s
    lo, hi = -ALONG_BACK_M - footprint.rear_m, footprint.front_m
    return float(np.min(np.hypot(np.maximum(0.0, np.maximum(u - hi, lo - u)), np.maximum(0.0, np.abs(v) - footprint.half_width_m))))


def _no_step(u, v, slope: float, res: float) -> float | None:
    """The slope of the marks as one line, or of the two parallel ones they are where a step between them of over a cell and a half (a shelf before
    a wall) says more than that line; None where no such line is left."""
    least, best = float(np.sum((v - slope * u - np.mean(v - slope * u)) ** 2)), None
    for k in np.arange(u.min() + 0.25, u.max() - 0.25, res):
        q = np.column_stack([u, np.ones_like(u), u > k])
        x, *_ = np.linalg.lstsq(q, v, rcond=None)
        left = float(np.sum((v - q @ x) ** 2))
        if best is None or left < best[0]:
            best = left, x
    if best is None or abs(best[1][2]) < 1.5 * res or best[0] > 0.5 * least:
        return slope
    return float(best[1][0]) if abs(math.atan(best[1][0])) <= ALONG_MOST_RAD else None


def along_walls(dmap: DriveMap, face_xy, yaw: float, beside) -> float | None:
    """The heading of the walls beside a place marked at ``face_xy`` heading ``yaw``, ``beside`` (left, right; m) from its middle line; None where
    they say none, or one farther off the mark than a mark is wrong: the pallet may stand so. One wall is enough."""
    q = dmap.wall_points() - np.asarray(face_xy, float)
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = q[:, 0] * c + q[:, 1] * s, q[:, 1] * c - q[:, 0] * s
    turns, said = np.radians(np.arange(-7.0, 7.01, 0.25)), []
    for middle in (float(beside[0]), -float(beside[1])):
        near = (u > ALONG_REACH_M[0]) & (u < ALONG_REACH_M[1]) & (np.abs(v - middle) < ALONG_OFF_M + 0.4)
        a, b, best = u[near], v[near], []
        for w in turns:
            off = b * math.cos(w) - a * math.sin(w)
            for lo in np.arange(middle - ALONG_OFF_M, middle + ALONG_OFF_M - ALONG_BAND_M + 1e-9, 0.02):
                on = (off >= lo) & (off < lo + ALONG_BAND_M)
                best.append((len(np.unique(np.floor(a[on] / dmap.resolution_m))) * dmap.resolution_m, int(on.sum()), w, on))
        long_, _, w, on = max(best, key=lambda k: k[:2])
        if long_ < ALONG_LEAST_M:
            continue
        for _ in range(4):  # the whole depth of its marks, two or three rows, not the band's slanted cut of them
            slope, at = np.polyfit(a[on], b[on], 1)
            on = np.abs(b - slope * a - at) < ALONG_BAND_M + 0.02
        slope = _no_step(a[on], b[on], slope, dmap.resolution_m)
        if slope is not None:
            said.append((math.atan(slope), long_))
    if not said or len(said) > 1 and abs(said[0][0] - said[1][0]) > ALONG_APART_RAD:
        return None
    turn = sum(w * n for w, n in said) / sum(n for _, n in said)
    return math.remainder(yaw + turn, 2 * math.pi) if abs(turn) <= ALONG_MOST_RAD else None


def beside(footprint: Footprint, narrow) -> Footprint:
    """``footprint`` on the way to a goal (its ``narrow``) along a wall, as between a trailer's: 3 cm past the truck's own on a
    side, for the plan and the permission alike (HIL 2026-12-27: held 10 min at 0.6 deg off its line, the wall 4 cm off)."""
    return replace(footprint, half_width_m=footprint.half_width_m - BESIDE_HALF_M) if 0.0 < (narrow or 0.0) < NARROW_TURN_M else footprint


def grown(footprint: Footprint, outline) -> Footprint:
    """``footprint`` as large as ``outline`` ([front, rear, half width] from the rear axle, m; None: as it is) on every
    side: what the forks carry past the truck. Never smaller than the truck."""
    if outline is None:
        return footprint
    return Footprint(max(footprint.front_m, float(outline[0])), max(footprint.rear_m, float(outline[1])),
                     max(footprint.half_width_m, float(outline[2])))


def parts_of(footprint: Footprint, outline, width_m: float) -> tuple:
    """The truck as it meets low things on the floor: its body back to front, and before it the blades, or with an ``outline`` the pallet on
    them, ``width_m`` wide."""
    front = footprint.front_m if outline is None else float(outline[0])
    half = BLADES_HALF_M if outline is None else width_m / 2 + LOAD_ASIDE_M
    return Footprint(footprint.front_m - BLADES_M, footprint.rear_m, footprint.half_width_m), Footprint(front, 0.0, half)


def near_blocked(occ: np.ndarray, radius_cells: float) -> np.ndarray:
    """Cells with a blocked cell's centre nearer than ``radius_cells`` (outside the grid is open) -- the exact
    Euclidean test, in NumPy alone (the installs name no SciPy, Codex BC r1 P2-18)."""
    out = np.zeros_like(occ, dtype=bool)
    n = int(math.ceil(radius_cells))
    nx, ny = occ.shape
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if di * di + dj * dj >= radius_cells * radius_cells:
                continue
            src = occ[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
            out[max(0, di):nx - max(0, -di), max(0, dj):ny - max(0, -dj)] |= src
    return out


def reach_field(g: OccupancyGrid, start_xy: tuple, body_m: float) -> np.ndarray:
    """Free-space path length (m) from the start to every cell, over the cells at least ``body_m`` from a blocked one
    (the truck's half width and clearance): inf where the truck's middle cannot get. A cheap order for the snap's
    candidates -- the planner itself still decides (plan D4)."""
    from collections import deque  # noqa: PLC0415

    occ = np.asarray(g.occupied)  # (nx, ny)
    r = float(g.resolution_m)
    room = ~near_blocked(occ, body_m / r)
    nx, ny = occ.shape
    dist = np.full(occ.shape, np.inf)
    i0, j0 = int((start_xy[0] - g.origin_x_m) / r), int((start_xy[1] - g.origin_y_m) / r)
    if not (0 <= i0 < nx and 0 <= j0 < ny):
        return dist
    # the start's own cell is let in even when it is tight (the truck stands there)
    room[i0, j0] = True
    dist[i0, j0] = 0.0
    q = deque([(i0, j0)])
    steps = ((1, 0, r), (-1, 0, r), (0, 1, r), (0, -1, r), (1, 1, r * 1.41421356), (1, -1, r * 1.41421356),
             (-1, 1, r * 1.41421356), (-1, -1, r * 1.41421356))
    while q:  # a label-correcting pass: 8-connected, cheap enough on a site grid
        i, j = q.popleft()
        d = dist[i, j]
        for di, dj, c in steps:
            a, b = i + di, j + dj
            if 0 <= a < nx and 0 <= b < ny and room[a, b] and d + c < dist[a, b] - 1e-9:
                dist[a, b] = d + c
                q.append((a, b))
    return dist


def _arrival_heading(field: np.ndarray, g: OccupancyGrid, x: float, y: float) -> float | None:
    """The direction the free-space route arrives at (x, y) from: down the reach field's gradient, reversed (``g``: the
    grid the field was made on -- made again for every spot tried, it was most of a click's time)."""
    r = float(g.resolution_m)
    i, j = int((x - g.origin_x_m) / r), int((y - g.origin_y_m) / r)
    best = None
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            a, b = i + di, j + dj
            if (di or dj) and 0 <= a < field.shape[0] and 0 <= b < field.shape[1] and np.isfinite(field[a, b]):
                if best is None or field[a, b] < field[best]:
                    best = (a, b)
    if best is None:
        return None
    return math.atan2(j - best[1], i - best[0])


def easy_heading(start: tuple, x: float, y: float, k_max: float) -> float | None:
    """The heading the truck reaches (x, y) with in one go: along the circle that leaves its own heading, reversing to a
    spot behind it. None: that circle is tighter than ``k_max`` (the spot lies inside the tightest one, beside it)."""
    c, s = math.cos(start[2]), math.sin(start[2])
    dx, dy = c * (x - start[0]) + s * (y - start[1]), c * (y - start[1]) - s * (x - start[0])
    d2 = dx * dx + dy * dy
    if d2 < 1e-12 or 2.0 * abs(dy) > k_max * d2:
        return None
    return start[2] + math.remainder(2.0 * math.atan2(dy, dx), 2.0 * math.pi)  # reversing: the small turn


def gear_changes(plan) -> int:
    d = [v for v in getattr(plan, "directions", ()) if v]
    return sum(a != b for a, b in zip(d, d[1:]))


def snap_goal(dmap: DriveMap, footprint: Footprint, planner: PlannerConfig, start: tuple, click_xy: tuple,
              yaw: float | None, *, clearance_m: float | None = None, back_m: float = 0.0, line_m: float = 0.0,
              budget_s: float = SNAP_BUDGET_S, plan=plan_hybrid_astar, clock=time.monotonic, max_plans: int = 6,
              extra_m: float = SNAP_EXTRA_M, try_s: float = SNAP_TRY_S, reach_m: float | None = None, near: bool = False) -> Snap:
    """Plan D4: the clicked spot if the truck can stand there (outline plus the planner's clearance clear of walls,
    unknown and the zone's edge, ``extra_m`` more) and a path reaches it, else the nearest such pose along rings of
    SNAP_STEP_M out to SNAP_MAX_M. A dragged heading is kept exactly; a plain click (``yaw`` None) tries the heading
    the truck gets there with in one go (``easy_heading``), the one the free-space route arrives with, its reverse, the
    truck's own, then 8 directions; a path found that changes gears is held against up to SNAP_COMPARE - 1 more
    headings and the shortest wins, a gear change counted as SNAP_GEAR_M. Candidates are ordered by
    moved distance plus a quarter of that route's length; the planner runs on them in that order (at most ``max_plans``, all sharing
    ``budget_s``) and the first path wins. ``back_m``: a spot also has this much way straight back free (a truck that
    puts a pallet down there leaves it backwards). ``line_m``: the truck goes straight on from the spot afterwards, so up to
    this much back on the asked heading's own line comes before any spot beside it. ``near``: with a heading and no such line it is first planned to
    the nearest spot within NEAR_MOST_M that keeps the planner's clearance, once (a pallet is put down where it was shown). ``reach_m``: the room round the rear axle the
    free-space route asks for (the half width; a truck standing across an aisle has less behind it). Running out of time is "timeout", never "no path"; a spot no free-space
    route reaches is not planned at all."""
    grid, bounds = dmap.grid(), dmap.bounds()
    margin = (planner.clearance_m if clearance_m is None else float(clearance_m)) + extra_m
    checker = make_checker((), footprint, bounds, grid)
    field = reach_field(grid, start, (footprint.half_width_m if reach_m is None else reach_m) + planner.clearance_m)
    r = float(grid.resolution_m)

    def reach(x, y):
        i, j = int((x - grid.origin_x_m) / r), int((y - grid.origin_y_m) / r)
        ok = 0 <= i < field.shape[0] and 0 <= j < field.shape[1]
        return field[i, j] if ok else math.inf

    backs = [0.0] if back_m <= 0.0 else [float(b) for b in np.linspace(0.0, back_m, int(math.ceil(back_m / SNAP_STEP_M)) + 1)]

    def stands(x, y, h, room=margin):
        return all(checker.free((x - b * math.cos(h), y - b * math.sin(h), h), room) for b in backs)

    deadline = clock() + float(budget_s)
    cx, cy = float(click_xy[0]), float(click_xy[1])
    cands, any_spot = [], False
    for ring in range(int(round(SNAP_MAX_M / SNAP_STEP_M)) + 1):
        rad = ring * SNAP_STEP_M
        pts = [(cx, cy)] if ring == 0 else [
            (cx + rad * math.cos(a), cy + rad * math.sin(a))
            for a in np.linspace(0, 2 * math.pi, max(8, int(round(2 * math.pi * rad / SNAP_STEP_M))), endpoint=False)]
        for x, y in pts:
            d = reach(x, y)
            if yaw is not None:
                heads = [float(yaw)]
            else:
                arr = _arrival_heading(field, grid, x, y) if math.isfinite(d) else None
                easy = easy_heading(start, x, y, planner.curvature_limit_inv_m)
                heads = ([easy] if easy is not None else []) + (
                    [arr, arr + math.pi] if arr is not None else []) + [float(start[2])] + [
                    k * math.pi / 4 for k in range(8)]
            for k, h in enumerate(heads):
                if stands(x, y, h):
                    any_spot = True
                    if math.isfinite(d):
                        cands.append((ring, d, k, (x, y, math.remainder(h, 2 * math.pi))))
        if len(cands) >= 8 * max_plans:
            break
    line = []
    if yaw is not None and line_m > 0.0:
        h = math.remainder(float(yaw), 2 * math.pi)
        for n in range(int(line_m / SNAP_STEP_M + 1e-9) + 1):
            x, y = cx - n * SNAP_STEP_M * math.cos(h), cy - n * SNAP_STEP_M * math.sin(h)
            if math.isfinite(d := reach(x, y)) and stands(x, y, h):
                line.append((n, d, 0, (x, y, h)))
        any_spot = any_spot or bool(line)
    nearest = []
    if near and yaw is not None and line_m <= 0.0:
        h, least = math.remainder(float(yaw), 2 * math.pi), margin - extra_m + min(extra_m, NEAR_EXTRA_M)
        for n in range(int(round(NEAR_MOST_M / NEAR_STEP_M)) + 1):
            rad = n * NEAR_STEP_M
            at = [(cx + rad * math.cos(a), cy + rad * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 24 if n else 1, endpoint=False)]
            if free := [(x, y) for x, y in at if math.isfinite(reach(x, y)) and stands(x, y, h, least)]:
                x, y = free[len(free) // 2] if n == 0 else max(free, key=lambda q: sum(math.dist(q, o) < 1.5 * rad for o in free))  # amid them
                nearest = [(None, 0.0, 0, (x, y, h))]
                break
        if any(c[0] == 0 for c in cands):  # the asked spot stands with all the room
            nearest = []
    # nearest to the click first, the route's length a quarter as much: a pose 0.1 m nearer that needs a loop round
    # a block loses to one beside the way (moved + REACH_WEIGHT x route), then the heading's rank
    cands.sort(key=lambda c: (round(c[0] * SNAP_STEP_M + REACH_WEIGHT * c[1], 3), c[2]))
    tried, timed_out, any_timeout, done = 0, False, False, []
    best, best_cost, best_ring = None, math.inf, None
    for ring, _, _, pose in nearest + line + cands:
        if tried >= (max_plans if best is None else min(max_plans, SNAP_COMPARE)):
            break
        if best is not None and ring != best_ring:
            continue  # as far from the click, not nearer nor farther; the rings come mixed (the route weighs too)
        # one plan per neighbourhood: a pose the search could not close on has neighbours it cannot either (three
        # poses 0.1 m apart east of a block each spent the whole budget)
        if any(math.hypot(pose[0] - p[0], pose[1] - p[1]) < SNAP_SPACING_M
               and abs(math.remainder(pose[2] - p[2], 2 * math.pi)) < 0.3 for p in done):
            continue
        now = clock()
        if now >= deadline:
            timed_out = True
            break
        tried += ring is not None  # the nearest spot's try takes nothing from the others: not their number, nor their time
        if ring is not None:  # one so near a wall says nothing of its neighbours
            done.append(pose)
        res = plan(Pose2D(*start), Pose2D(*pose), (), footprint, bounds, planner, occupancy=grid,
                   deadline=min(deadline, now + (try_s if ring is not None else min(try_s, NEAR_TRY_S))))
        if ring is None:
            deadline += clock() - now
        if res.success:
            moved = math.hypot(pose[0] - cx, pose[1] - cy)
            gears = gear_changes(res) if yaw is None else 0
            cost = float(getattr(res, "length_m", 0.0)) + SNAP_GEAR_M * gears
            if cost < best_cost:
                best_cost, best_ring = cost, ring
                best = Snap(pose, moved, "as_clicked" if moved < 1e-6 else "moved", res, confirm=moved > SNAP_CONFIRM_M)
            if gears == 0:
                break
            continue
        if res.status == "timeout":
            any_timeout = True  # a candidate the search did not close on in its share: not "no path" (P2-17)
            if clock() >= deadline:
                timed_out = True
                break
    if best is not None:
        best.tried = tried
        return best
    if timed_out or any_timeout or (tried and clock() >= deadline):
        return Snap(None, 0.0, "timeout", tried=tried)
    return Snap(None, 0.0, "no_path" if any_spot else "no_spot", tried=tried)


LAST_STRAIGHTS_M, LAST_ROOM_M, LAST_TRY_S = (0.2, 0.4, 0.6, 0.9), 0.05, 0.5  # that much clearer already the search closes (0.05 s), nearer it seldom does


def straight_to(plan):
    """``plan`` (``plan_hybrid_astar``'s form) for a goal so near a wall or a platform that the search would not close on it: planned to where
    the goal's own line back is LAST_ROOM_M clearer, and straight on from there, by the clearance all the way; the shortest of such ways, a
    gear change counted as SNAP_GEAR_M. Any other goal, and one with no such line, is planned as ever."""
    def search(start, end, obstacles, footprint, bounds, config, *, occupancy=None, deadline=None, **kw):
        def to(goal, until):
            return plan(start, goal, obstacles, footprint, bounds, config, occupancy=occupancy, deadline=until, **kw)

        def shortly():
            return time.monotonic() + LAST_TRY_S if deadline is None else min(deadline, time.monotonic() + LAST_TRY_S)

        checker, (x, y, h) = make_checker(obstacles, footprint, bounds, occupancy), (end.x_m, end.y_m, end.yaw_rad)
        if checker.free((x, y, h), config.clearance_m + LAST_ROOM_M) or not checker.free((x, y, h), config.clearance_m):
            return to(end, deadline)
        cost = lambda got: float(got.length_m) + SNAP_GEAR_M * gear_changes(got)  # noqa: E731
        best = got if math.dist((start.x_m, start.y_m), (x, y)) < LAST_STRAIGHTS_M[-1] and (got := to(end, shortly())).success else None  # from close by
        for on in LAST_STRAIGHTS_M:
            n = int(round(on / 0.05))
            tail = [(x - on * (1 - k / n) * math.cos(h), y - on * (1 - k / n) * math.sin(h), h) for k in range(n + 1)]
            if not all(checker.free(q, config.clearance_m) for q in tail) or any(_through_bar(q, 1, kw.get("barred") or ()) for q in tail):
                break  # no room, or held there before
            if not checker.free(tail[0], config.clearance_m + LAST_ROOM_M) or not (got := to(Pose2D(*tail[0]), shortly())).success:
                continue
            got = replace(got, poses=np.vstack([np.asarray(got.poses, float), tail[1:]]), length_m=float(got.length_m) + on,
                          directions=np.concatenate([np.asarray(got.directions), np.ones(n, np.asarray(got.directions).dtype)]),
                          curvatures_inv_m=np.concatenate([np.asarray(got.curvatures_inv_m, float), np.zeros(n)]))
            best = got if best is None or cost(got) < cost(best) else best
        return to(end, deadline) if best is None else best

    return search


BEND_SPARED, SPARED_TRY_S = 0.87, 2.0  # of the bend the steering surely reaches; for so long a way with no more than that is looked for
SPARED_LONGER = 1.15  # of the first way's length, at most: 1 m on the longest ways of a round, 4 s


def bend_to_spare(plan, same_room=None):
    """``plan``'s way, and the one with ``BEND_SPARED`` of the bend in its place where there is much the same one: off the same way, with no more
    gear changes and hardly longer. A way at all of the bend leaves the tracker little to come back onto it with (truck 2026-12-30: 5 cm beside its
    way at the last gear change it came to an aisle's pallet 12 cm to the side; docs/plans/2026-12-31-ways-with-bend-to-spare.md). No way is lost by
    it, only the time of the second search. ``same_room``: the search for it, where ``plan`` takes less room when it finds no way else."""
    def search(start, end, obstacles, footprint, bounds, config, *, deadline=None, **kw):
        full = plan(start, end, obstacles, footprint, bounds, config, deadline=deadline, **kw)
        if not full.success:
            return full
        less = replace(config, curvature_limit_inv_m=BEND_SPARED * config.curvature_limit_inv_m)
        got = (same_room or plan)(start, end, obstacles, footprint, bounds, less, deadline=time.monotonic() + SPARED_TRY_S, **kw)
        alike = got.success and gear_changes(got) <= gear_changes(full) and got.length_m <= SPARED_LONGER * full.length_m and [
            *got.directions[:1]] == [*full.directions[:1]]
        return got if alike else full

    return search


GOTO_YAW_BIN_RAD = math.radians(5.0)  # plan D3 after PR-A: 10 deg bins found no turn in a 6 x 3.5 m room


def goto_planner(link, q_max_rad: float, *, wheelbase_m: float, clearance_m: float = 0.10,
                 max_expansions: int = 20000) -> tuple[PlannerConfig, float]:
    """The planner the goto client plans with and the tracker's curvature limit: the plan takes the curvature the
    steering table surely reaches at +-``q_max_rad`` (``steer_link.reach_curvature``: the weaker side less the table's
    uncertainty), on 5 deg heading bins; the tracker all the table gives there. Truck 2026-12-23: planned at 0.25 1/m the
    loaded 45 deg way took two gear changes, and with the tracker held at 0.30 (the motor at 24 of its 30 deg) it
    drifted 6.6 cm out of the last arc; at the motor's 23.5 deg the wheels turned 0.29-0.32, the table's 0.29."""
    from forklift_core.plant.steer_link import full_curvature, reach_curvature  # noqa: PLC0415

    track_k = full_curvature(link, float(q_max_rad), float(wheelbase_m))
    cfg = PlannerConfig(curvature_limit_inv_m=reach_curvature(link, float(q_max_rad), float(wheelbase_m)), clearance_m=float(clearance_m),
                        max_expansions=int(max_expansions), primitive_length_m=0.5,
                        obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp",
                        yaw_resolution_rad=GOTO_YAW_BIN_RAD)
    return cfg, track_k


@dataclass
class Localized:
    """``localize``'s answer: the seed that held (None: none did), its match, every (seed, match) tried, and
    ``rivals``: the rear poses of the other places of the map the same scans fit."""

    seed: str | None
    result: object | None
    tried: list = field(default_factory=list)
    rivals: list = field(default_factory=list)


SAME_PLACE_M, SAME_PLACE_RAD = 0.15, math.radians(3.0)  # two accepted matches nearer than this are one place


def same_place(a, b) -> bool:
    return (math.hypot(a[0] - b[0], a[1] - b[1]) <= SAME_PLACE_M
            and abs(math.remainder(a[2] - b[2], 2 * math.pi)) <= SAME_PLACE_RAD)


UNSETTLED = ("bound", "not_unique", "ambiguous", "degenerate")  # refused with the scans fitting the map all the same


def fits_at(res) -> tuple | None:
    """Where a match's scans fit the map: accepted, or refused only for how far or how surely (``UNSETTLED``) -- no
    proof the truck is not there (degenerate: too little in view to hold it still, Codex impl r4 P1-2; r3 P1-2: the true place 0.04 deg past the bound was dropped, and the
    wrong one left alone); None when they do not fit."""
    if res.status == "accepted":
        return tuple(float(v) for v in res.rear)
    if res.status == "refused" and res.reason in UNSETTLED:
        return tuple(float(a) + float(b) for a, b in zip(res.rear, res.correction, strict=True))
    return None


def one_place(res):
    """``res``, accepted where its scans fit when it was refused as ambiguous for places all nearer than SAME_PLACE_M: a wall
    drawn two cells thick holds the same look 5 cm on (page mock 2026-12-27, ws1 34241: two places 7 cm apart, 0.99 of the look
    on the walls at both, were refused, and one 8 m off with 0.72 was then asked about). The matcher's bound still holds."""
    if res is None or res.status != "refused" or res.reason != "ambiguous":
        return res
    at, s = fits_at(res), res.stats
    if not all(same_place(at, q) for q in s.get("rivals") or ()):
        return res
    if not (s.get("shift_m", math.inf) <= s.get("bound_m", 0.0) and s.get("turn_rad", math.inf) <= s.get("bound_rad", 0.0)):
        return replace(res, reason="bound")
    return replace(res, status="accepted", reason="ok", rear=at, stats={**s, "rivals": []})


def share_of(res) -> float:
    """How much of the look lies on the map's walls at a match."""
    return float(res.stats.get("inlier_fraction", 1.0))


def as_good(res, best) -> bool:
    """Whether ``res`` fits about as well as ``best``: only such a place is the operator's to tell from it (demonstration
    mock 2026-12-23: the start taken as surveyed, 0.70 of the look on the walls against 1.00, had them asked)."""
    return share_of(res) >= SHOWN_AS_GOOD * share_of(best)


def localize(matcher, seeds, *, scans, driven_m: float, commit: bool = True, barred=None) -> Localized:
    """Plan D8: the standing scans matched from each seed pose in turn (the survey's end node, then its start moved to
    the rear axle); the first accepted is committed and named, and the others are tried too: one that fits somewhere
    else (``fits_at``) is a rival (Codex impl r2 P1-1: two alike places both held, and the first was taken for the
    truth) -- one refused there only when it fits about as well (``as_good``). None held:
    nothing committed -- the operator places the truck on the map (or moves it to the start) and it is tried again.
    ``commit`` False: the caller commits once it checked the truck stood still meanwhile (Codex BC r2 P1-8).
    ``barred(rear)``: a place the operator said the truck is not at; tried, never held nor a rival."""
    tried, held, fits, rivals = [], None, [], []
    for name, pose in seeds:
        res = one_place(matcher.look(tuple(float(v) for v in pose), scans, float(driven_m), commit=False))
        tried.append((name, res))
        at = fits_at(res)
        if at is None or (barred is not None and barred(at)):
            continue
        if held is None and res.status == "accepted":
            held = (name, res)
        else:
            fits.append((at, res))
    if held is None:
        return Localized(None, None, tried)
    for at, res in fits:
        if (res.status == "accepted" or as_good(res, held[1])) and not any(same_place(at, p) for p in [held[1].rear, *rivals]):
            rivals.append(at)
    if commit:
        matcher.commit(held[1])
    return Localized(held[0], held[1], tried, rivals)


# The operator's press where the truck stands (plan D8): a finger on a 10 m map and a heading dragged by eye.
SHOWN_M, SHOWN_RAD = 1.0, math.radians(25.0)
SHOWN_STEP_M, SHOWN_STEP_RAD = 0.10, math.radians(2.0)  # the matcher draws in from 0.3 m
SHOWN_SEEDS = 4  # the matcher takes this many of the best places
SHOWN_POINTS = 300  # of the look's points, enough to rank the places
SHOWN_SHARE = 0.6  # a place scoring under this share of the best is no candidate
SHOWN_AS_GOOD = 0.9  # an accepted match with this share of the best one's inliers fits as well
SHOWN_PATH_M = 1.0  # the matcher's bound round a seed, as after this much path: 0.25 m, 4 deg


def seeds_round(dmap: DriveMap, points, shown: tuple, reach_m: float = SHOWN_M, reach_rad: float = SHOWN_RAD) -> list:
    """Rear poses round the place the operator showed (within ``reach_m`` / ``reach_rad``), best first, for the matcher: how
    much of the look's ``points`` ((n, 2), rear-axle frame) lies on the map's walls, a wall's own cells before their
    neighbours', and one pose per 0.3 m / 6 deg. numpy alone (the Jetson has no scipy)."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    walls = np.asarray(dmap.data) >= OCCUPIED_MIN
    if len(pts) < 10 or not walls.any():
        return []
    pts = pts[np.linspace(0, len(pts) - 1, min(SHOWN_POINTS, len(pts))).astype(int)]
    field_ = np.pad((walls * 1.0 + dilated(walls, 1) + dilated(walls, 2)) / 3.0, 1)  # the rim: off the map, no wall
    k = int(round(reach_m / SHOWN_STEP_M))
    off = np.arange(-k, k + 1) * SHOWN_STEP_M
    gx, gy = np.meshgrid(off, off, indexing="ij")
    disc = np.hypot(gx, gy) <= reach_m + 1e-9
    xs, ys = float(shown[0]) + gx[disc], float(shown[1]) + gy[disc]
    n = int(round(reach_rad / SHOWN_STEP_RAD, 6))
    poses, scores = [], []
    for yaw in float(shown[2]) + np.arange(-n, n + 1) * SHOWN_STEP_RAD:
        c, s = math.cos(yaw), math.sin(yaw)
        cols = np.floor((xs[:, None] + c * pts[:, 0] - s * pts[:, 1] - dmap.origin[0]) / dmap.resolution_m) + 1
        rows = np.floor((ys[:, None] + s * pts[:, 0] + c * pts[:, 1] - dmap.origin[1]) / dmap.resolution_m) + 1
        cols = np.clip(cols, 0, field_.shape[1] - 1).astype(np.int64)
        rows = np.clip(rows, 0, field_.shape[0] - 1).astype(np.int64)
        scores.append(field_[rows, cols].mean(1))
        poses.append(np.column_stack((xs, ys, np.full(len(xs), yaw))))
    score, pose, out = np.concatenate(scores), np.concatenate(poses), []
    best = float(score.max())
    for i in np.argsort(-score, kind="stable"):
        if best <= 0.0 or score[i] < SHOWN_SHARE * best or len(out) == SHOWN_SEEDS:
            break
        p = tuple(float(v) for v in pose[i])
        if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.3 or abs(p[2] - q[2]) > math.radians(6.0) for q in out):
            out.append(p)
    return out


def localize_shown(matcher, dmap: DriveMap, shown: tuple, *, scans, driven_m: float, barred=None) -> Localized:
    """``localize`` round the place the operator showed; nothing committed. The matcher's bound is taken round each
    seed, not over the path driven since the last accepted look: the operator's word replaces that belief. The seeds
    lie all round the truck, so of the accepted matches the one most points fit is held, and a rival is another that
    fits about as well (SHOWN_AS_GOOD): one that slid along a wall fits a part of the points, and would draw a second
    truck 0.4 m beside the first for the operator to choose from. ``barred(rear)``: a place the operator said the
    truck is not at gives way to any other that fits; alone it is held, for the caller to say so."""
    tried = [("shown", matcher.look(p, scans, matcher.driven_at_accept + SHOWN_PATH_M, commit=False))
             for p in seeds_round(dmap, matcher.look_points(scans), shown)]
    held = sorted((r for _name, r in tried if r.status == "accepted"), key=lambda r: -r.stats["inlier_fraction"])
    if not held:
        return Localized(None, None, tried)
    if barred is not None:
        held = [r for r in held if not barred(r.rear)] or held
    best, rivals = held[0], []
    for r in held[1:]:
        if (r.stats["inlier_fraction"] >= SHOWN_AS_GOOD * best.stats["inlier_fraction"]
                and not any(same_place(r.rear, p) for p in [best.rear, *rivals])):
            rivals.append(tuple(float(v) for v in r.rear))
    return Localized("shown", replace(best, driven_m=float(driven_m)), tried, rivals)


TOLD_M, TOLD_RAD = 0.5, math.radians(20.0)  # the operator's own place is put right within this
TOLD_SHARE = 0.3  # with less of the look on the walls they are asked once more


def place_of(res) -> tuple:
    """Where a match came to, taken or not."""
    return tuple(float(v) for v in res.rear) if res.status == "accepted" else tuple(
        float(a) + float(b) for a, b in zip(res.rear, res.correction, strict=True))


def fit_round(matcher, dmap: DriveMap, shown: tuple, *, scans, driven_m: float, sure: bool = False, barred=None) -> tuple:
    """``(match, place, share)`` of the operator's place where no look holds as it has to (docs/plans/2027-01-01-the-truck-is-here.md):
    their word is taken, put right to what most of the scans lie on the walls at within TOLD_M / TOLD_RAD. None for the match where
    that is under TOLD_SHARE, for them to be asked -- ``sure``: they were, and it is the place they showed."""
    path = matcher.driven_at_accept + SHOWN_PATH_M
    tried = [matcher.look(p, scans, path, commit=False, floor=TOLD_SHARE)
             for p in seeds_round(dmap, matcher.look_points(scans), shown, TOLD_M, TOLD_RAD)]
    near = [r for r in tried if r.status == "accepted" or r.reason in (*UNSETTLED, "few_inliers")]
    near = [r for r in near if math.dist(place_of(r)[:2], shown[:2]) <= TOLD_M + 0.1 and not (barred and barred(place_of(r)))
            and abs(math.remainder(place_of(r)[2] - shown[2], 2 * math.pi)) <= TOLD_RAD + math.radians(3.0)]
    best = max(near, key=share_of, default=None)
    share = 0.0 if best is None else share_of(best)
    if share < TOLD_SHARE and not sure:
        return None, tuple(shown) if best is None else place_of(best), share
    at = place_of(best) if share >= TOLD_SHARE else tuple(float(v) for v in shown)
    res = best if best is not None else matcher.look(shown, scans, path, commit=False, floor=TOLD_SHARE)
    return replace(res, status="accepted", reason="told", rear=at, correction=(0.0, 0.0, 0.0), driven_m=float(driven_m)), at, share


SEARCH = {"match_range_m": 8.0, "yaw_step_rad": math.radians(1.0), "clearance_m": 0.2, "max_candidates": 6}
SEARCH_S = 15.0  # a search still running after this finds nothing


def look_settings(path) -> tuple[int, float]:
    """``config/real/goto_look.yaml``: (standing scans a look takes, the whole map's heading step in rad)."""
    import yaml

    with open(path, encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    if not isinstance(raw, dict) or raw.get("schema") != "goto_look/1" or set(raw) != {"schema", "scans", "map_yaw_step_deg"}:
        raise ValueError(f"{path}: not a goto_look/1 file")
    n, step = raw["scans"], raw["map_yaw_step_deg"]
    if type(n) is not int or not 1 <= n <= 10 or type(step) not in (int, float) or not 0.5 <= step <= 5.0:
        raise ValueError(f"{path}: scans 1-10, map_yaw_step_deg 0.5-5")
    return n, math.radians(step)


class MapSearch:
    """Where on the whole map a look's points fit, with no word of where the truck was (``global_match``): neither the
    encoders nor the matches so far can pull it aside."""

    def __init__(self, dmap: DriveMap, mount: tuple, yaw_step_rad: float = SEARCH["yaw_step_rad"]) -> None:
        from forklift_core.localization import global_match as gm
        from forklift_core.localization.slam_map import Grid

        self.gm, self.cfg = gm, gm.MatchConfig(**{**SEARCH, "yaw_step_rad": float(yaw_step_rad)})
        self.grid = Grid(np.asarray(dmap.data), tuple(float(v) for v in dmap.origin), float(dmap.resolution_m))
        self.index = gm.MapIndex(self.grid, self.cfg)
        self.mount = tuple(float(v) for v in mount)

    def places(self, points, cancel=None) -> tuple:
        """(the search's status, the rear poses best first). ``points`` (n, 2) in the rear-axle frame."""
        mx, my = self.mount[:2]
        p = np.asarray(points, dtype=float).reshape(-1, 2) - (mx, my)  # from the LiDAR, along the truck
        p = p[np.hypot(p[:, 0], p[:, 1]) <= self.cfg.match_range_m]
        r = self.gm.global_match(self.grid, p, self.cfg, index=self.index, clock=time.monotonic,
                                 deadline=time.monotonic() + SEARCH_S, cancel=cancel)
        out = []
        for c in r.candidates:
            x, y, yaw = (float(v) for v in c.pose)
            cs, sn = math.cos(yaw), math.sin(yaw)
            out.append((x - cs * mx + sn * my, y - sn * mx - cs * my, math.remainder(yaw, 2 * math.pi)))
        return r.status, out


def localize_map(matcher, search: MapSearch, named, *, scans, driven_m: float, barred=None, cancel=None, come=None) -> tuple:
    """(``Localized``, the search's status): the standing scans matched at the ``named`` places [(name, rear)] and at
    each the whole map offers, every one held to the same: the matcher's own acceptance round it. Of the accepted the
    one most points fit is held -- but the first named that fits about as well (SHOWN_AS_GOOD) keeps its place, a
    clearly better one alone moves the truck --, and the others that fit about as well are rivals, for the operator to
    say. Places the matcher brings together are one. A match that ran past its bound is asked once more from where it
    came to; one refused all the same with its scans fitting there (``fits_at``) is never held but is a rival (Codex loc
    r1 P1-2: the truck's own place dropped so, the wrong one was left alone). Nothing committed; ``barred`` as
    ``localize``. ``come(rear)``: whether the truck can have come there; an accepted place it can is held before any it cannot."""
    status, found = search.places(matcher.rear_points(scans), cancel)

    def look(p):
        return one_place(matcher.look(p, scans, matcher.driven_at_accept + SHOWN_PATH_M, commit=False))

    tried, ends = [], []  # every match, for the record; the last of each place asked
    for n, p in [(n, tuple(float(v) for v in p)) for n, p in named] + [("map", p) for p in found]:
        if cancel is not None and cancel():
            break
        r = look(p)
        tried.append((n, r))
        if r.status == "refused" and r.reason == "bound":
            r = look(fits_at(r))
            tried.append(("map", r))
        ends.append(r)
    ok = [(n, r) for n, r in tried if r.status == "accepted" and not (barred is not None and barred(r.rear))]
    if not ok:
        return Localized(None, None, tried), status
    ok = [nr for nr in ok if come is not None and come(nr[1].rear)] or ok
    most = max(r.stats["inlier_fraction"] for _n, r in ok)
    good = [(n, r) for n, r in ok if r.stats["inlier_fraction"] >= SHOWN_AS_GOOD * most]
    name, best = next(((n, r) for n, r in good if n != "map"),
                      max(good, key=lambda nr: nr[1].stats["inlier_fraction"]))
    rivals = []
    for r in ends:
        at = fits_at(r)
        if at is None or (barred is not None and barred(at)) or r.stats.get("inlier_fraction", 1.0) < SHOWN_AS_GOOD * most:
            continue
        if not any(same_place(at, p) for p in [best.rear, *rivals]):
            rivals.append(at)
    return Localized(name, replace(best, driven_m=float(driven_m)), tried, rivals), status


def arrived(pose: tuple, goal: tuple, goal_has_heading: bool) -> bool:
    """Plan D4: within 0.15 m, and 8 deg when the goal was given a heading."""
    if math.hypot(pose[0] - goal[0], pose[1] - goal[1]) > ARRIVE_M:
        return False
    return not goal_has_heading or abs(math.remainder(pose[2] - goal[2], 2 * math.pi)) <= ARRIVE_RAD


def clear_behind(scan, mount, rear_m: float, half_m: float = 0.33) -> float:
    """How far straight back of the truck's rear end a standing scan, (ranges, angle_min, angle_increment), shows nothing in the truck's own
    width (``half_m``: pallet_align's BESIDE). Two stray beams are left out: a leg at 0.5 m returns some fifty. A wall beside the truck is no
    thing behind it, which the drive permission's first cells do not tell apart (Codex q126)."""
    r, a0, da = scan
    a, (mx, my, mw) = a0 + da * np.arange(len(r)) + mount[2], mount
    with np.errstate(invalid="ignore"):
        x, y = mx + r * np.cos(a), my + r * np.sin(a)
        back = np.sort(-rear_m - x[(r >= 0.15) & (x < -rear_m) & (np.abs(y) <= half_m)])
    return math.inf if len(back) < 3 else float(back[2])


def map_behind(walls, pose, rear_m: float, cell_m: float, half_m: float = 0.33) -> float:
    """``clear_behind`` by the map's wall points: the truck's lidar gets hardly a beam back from straight behind (0-13 %, survey of 2026-12-21).
    One cell counts, as it does for every way planned: a post is one or two of them (Codex q129)."""
    c, s, p = math.cos(pose[2]), math.sin(pose[2]), np.asarray(walls, float).reshape(-1, 2) - np.asarray(pose[:2], float)
    u, v = p[:, 0] * c + p[:, 1] * s, p[:, 1] * c - p[:, 0] * s
    back = -rear_m - u[(u < -rear_m) & (np.abs(v) <= half_m)]
    return math.inf if not len(back) else max(0.0, float(back.min()) - cell_m / 2)


PASS_M = 0.10  # a leg ends at its nearest to the goal inside this: what is left of ARRIVE_M is for the stop and the look
# a loaded truck's place, where its pallet is put down: gone by farther aside or more askew than this, the rest of the way, which ends on
# it, is driven (of 121 such drives in the mock 119 ended within 4.2 cm; the other two put their pallet 16 and 17 cm aside, 2027-01-01)
LOADED_PASS = (0.05, math.radians(4.0))


@dataclass
class GoalPass:
    """Whether a leg has reached the goal on its way (HIL 2026-12-22 [turned]: the truck drove over the goal within a
    few millimetres, followed the rest of its path past it to back in again, and stood 0.2 m on before an obstacle its
    permit would not start toward). ``step`` True: inside ``near_m``, the heading within ``near_rad`` too when one was given,
    and no nearer than before."""

    goal: tuple
    has_heading: bool
    near_m: float = PASS_M
    near_rad: float = ARRIVE_RAD
    best_m: float = math.inf

    def step(self, pose: tuple) -> bool:
        d = math.hypot(pose[0] - self.goal[0], pose[1] - self.goal[1])
        if d <= self.near_m and (not self.has_heading or abs(math.remainder(pose[2] - self.goal[2], 2 * math.pi)) <= self.near_rad):
            self.best_m = min(self.best_m, d)
        # once inside, going away again ends it past that too: a pass 9.5-10 cm aside is out before 5 mm are lost
        return self.best_m <= self.near_m and (d <= 0.02 or d > self.best_m + 0.005)


@dataclass
class WheelOdometry:
    """Plan D2: the rear encoders' odometry -- distance the wheels' mean, heading their difference over the track --
    integrated in a local frame from the first reading. ``update`` returns False (and keeps the pose) when a count
    jumps more than ``max_step_m`` (a restart or a wrap the caller missed)."""

    track_m: float
    max_step_m: float = 0.5
    pose: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    distance_m: float = 0.0
    _last: tuple | None = None

    def update(self, left_m: float, right_m: float) -> bool:
        cur = (float(left_m), float(right_m))
        if self._last is None:
            self._last = cur
            return True
        dl, dr = cur[0] - self._last[0], cur[1] - self._last[1]
        self._last = cur
        if abs(dl) > self.max_step_m or abs(dr) > self.max_step_m:
            return False
        ds, dpsi = (dl + dr) / 2.0, (dr - dl) / self.track_m
        p = self.pose
        p[0] += ds * math.cos(p[2] + dpsi / 2.0)
        p[1] += ds * math.sin(p[2] + dpsi / 2.0)
        p[2] = math.remainder(p[2] + dpsi, 2 * math.pi)
        self.distance_m += abs(ds)
        return True


@dataclass
class WheelCountPose:
    """Plan D2 on the bridge: ``WheelOdometry`` fed from the STATE's wheel counts -- both wheels trusted at both ends
    of the interval, one boot, MCU time increasing. Anything else restarts it (``restarts`` + 1, no pose until the
    next STATE gives a reference): the goto client composes only within one ``restarts``."""

    track_m: float
    wheel_radius_m: tuple
    counts_per_wheel_rev: tuple
    restarts: int = 0
    _odo: WheelOdometry | None = None
    _ref: tuple | None = None  # (boot, mcu_time_us, count_left, count_right)
    _stamp_s: float | None = None
    _has_step: bool = False

    def _restart(self) -> None:
        if self._ref is not None or self._odo is not None:
            self.restarts += 1
        self._ref, self._odo, self._has_step = None, None, False

    def update(self, *, boot_id: int, mcu_time_us: int, count_left: int, count_right: int, both_ok: bool,
               stamp_s: float) -> None:
        from forklift_core.mcu_link.messages import wheel_count_delta  # noqa: PLC0415

        ref = self._ref
        if ref is not None and boot_id == ref[0] and int(mcu_time_us) <= ref[1]:
            return  # an old STATE (a reconnect's) changes nothing
        if not both_ok or (ref is not None and boot_id != ref[0]):
            self._restart()
            if not both_ok:
                return
            ref = None
        if ref is None:
            self._ref = (boot_id, int(mcu_time_us), int(count_left), int(count_right))
            self._odo = WheelOdometry(self.track_m)
            self._odo.update(0.0, 0.0)
            self._stamp_s = float(stamp_s)
            return
        dl = wheel_count_delta(int(count_left), ref[2]) * 2 * math.pi / self.counts_per_wheel_rev[0]
        dr = wheel_count_delta(int(count_right), ref[3]) * 2 * math.pi / self.counts_per_wheel_rev[1]
        self._ref = (boot_id, int(mcu_time_us), int(count_left), int(count_right))
        o = self._odo
        if not o.update(o._last[0] + dl * self.wheel_radius_m[0], o._last[1] + dr * self.wheel_radius_m[1]):
            self._restart()
            return
        self._stamp_s, self._has_step = float(stamp_s), True

    def view(self) -> dict | None:
        """The state's ``odom_wheel`` (rear axle, its own frame from the last restart), or None before a first step."""
        if self._odo is None or not self._has_step:
            return None
        x, y, yaw = self._odo.pose
        return {"x_m": x, "y_m": y, "yaw_rad": yaw, "stamp_s": self._stamp_s, "restarts": self.restarts,
                "driven_m": self._odo.distance_m}
