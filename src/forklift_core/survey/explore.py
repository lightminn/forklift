"""The autonomous survey's frontier explorer (docs/plans/2026-10-27-autonomous-survey-and-relocalization.md A-v6).

The explorer is an automatic operator: a console client feeds it the scans it took while standing and the truck's pose,
and it answers with the next path to drive (forward/reverse Hybrid A*), a return to the start area, or the end. It
never drives itself and never bypasses the drive permission; the runner, the mission core and the real loop are not
touched. The operating assumption (user decision 2026-12-09) is that nothing stands below the LiDAR plane except
floor pallets, which the field procedure clears from the zone (plan 6.5).

- **Map** (6.4): a grid over the zone plus a margin. Each standing scan's beams count passes (cells crossed) and hits
  (the end cell). Occupied = hits >= ``hit_min`` and hits >= passes x ``hit_ratio``; free = passes >= ``pass_min``
  and not occupied; else unknown. NaN, inf and beams inside ``range_min_m`` neither clear nor mark (a glass or black
  face must not turn into free space); a finite return beyond ``max_mark_m`` clears to there and marks nothing. A hit
  inside the truck's own outline (plus ``body_margin_m``) at that scan is dropped: the console's ranges carry no
  self mask.
- **Planning grid**: blocked = occupied or unknown; the start area (the outline at the start pose -- the
  handover pose -- plus ``start_margin_m``) is free unless occupied: it is under the truck and never seen. The
  planner's bounds are the zone inset by ``zone_inset_m`` (tracking and position error, braking sweep: the real
  permission does not know the zone). Coordinates are the site frame (``to_site``: odom moved once by the start T's
  odom pose), so the zone stays axis-aligned whatever the start T's heading. Only known free cells are driven, so a LiDAR blind sector never leads the truck into an unseen cell.
- **Frontier**: free cells inside the zone touching an unknown cell, 8-connected clusters of at least
  ``frontier_min_m`` (cells x resolution) with at least ``min_gain_cells`` in-zone unknown cells within 1 m (less
  is seen out, not a goal).
- **Goal**: per cluster, rear-axle positions ``standoff_m`` from its centroid on ``bearings`` bearings, each at
  the current heading, its reverse and the heading facing the centroid (the LiDAR sees all round: the heading is
  chosen for the turning radius alone; a heading change costs ``turn_cost_m`` x |change| / pi). Clusters are tried
  in their best candidate's order, at most ``max_plans_per_cluster`` each and ``max_plans`` in all; a candidate
  planned without a leg is remembered while the truck stands (cleared when a leg is taken), so the next decision
  goes on with the next ones. A plan shorter than
  ``min_leg_m`` is no leg, one longer than the path budget left is not taken (every candidate tried and only such
  legs found -> "partial"). A cluster whose ring round the centroid holds no goal, or none a plan reaches (a long
  frontier's centroid lies off the floor), takes goals from where the truck can stand instead: a ``stand_step_m``
  lattice over the known free floor, the poses nearest the cluster's own cells first, at most ``max_stands`` scored and
  ``max_plans_per_cluster`` offered. Score = unknown cells a
  ray cast from the pose sees (stopped at occupied, ``view_range_m``) / (straight distance + 1 m); candidates seeing
  fewer than ``min_gain_cells`` are dropped. At most ``max_plans`` candidates are planned per decision, best first.
- **Failure and parking**: a cluster whose every candidate has been planned without a leg, whose drive stalled, or whose arrival
  uncovered fewer than ``min_gain_cells`` unknown cells counts one failure; ``fail_limit`` failures park it. A parked
  cluster comes back only after the map gained ``revive_free_cells`` free cells since it was parked.
- **Start**: no decision before ``min_scans`` standing scans with at least ``min_used_beams`` usable beams each,
  spread over ``min_sectors`` of twelve 30-degree sectors (one scan cannot make a frontier). The start area is
  under the truck at the handover pose and at the home pose (the start T, the return goal: the supplement drive
  needs the last stop there).
- **End**: no cluster left -> "complete"; clusters left but all parked, or the time or path budget spent ->
  "partial". Both return to the start area
  (``return_attempts`` plans, else "return_failed"). A return found by no plan first backs the truck up to
  ``return_retreat_m`` along the way it just drove, as it believes it drove it (``drove``), looks and plans again: a
  stand the map leaves no room at was driven into, so it is driven out of the same way. After ``return_retreats`` of
  them each goes twice as far, back to where the way began: what was driven in is a way home that needs no plan. A way
  home held where the truck stands is not tried the same again: other short movements are (``_other``), each once from
  a stand, and it is planned anew from where one took the truck; "return_failed" only with none left. The drive permit judges that leg on live scans as any other. ``abort_after`` decisions in a row with no plan -> what is left is given
  up and the truck goes home ("partial"); "aborted" is a survey that never had a scan.
- **Odometry guard** (PR-4b, the real truck without a map pose): the inset grows with the path driven,
  ``zone_inset_m + zone_inset_per_m`` x driven, up to ``zone_inset_max_m`` -- the odometry's position error grows with
  the distance and the zone is the floor's edge. A grown inset never shuts the home pose out: the bounds always hold
  its outline plus the planner's clearance and a step (the way back is the one plan the survey cannot do without).
  The defaults (0 / the base inset) leave the bounds as before.
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass, field, replace

import numpy as np

from ..planning.geometry import (
    Bounds,
    Footprint,
    Pose2D,
    Rectangle,
    collision_free_pose,
)
from ..planning.grid_collision import OccupancyGrid, make_checker
from ..planning.hybrid_astar import PlannerConfig, PlanResult, obstacle_heuristic_field, plan_hybrid_astar
from ..planning.pallet_mission import (
    RETURN_START_BACKOFF_PAD_M,
    RETURN_START_BACKOFF_STEP_M,
)
from ..planning.reeds_shepp import reeds_shepp_words

UNKNOWN, FREE, OCCUPIED = 0, 1, 2
_NO_BOUNDS = Bounds(-1e6, 1e6, -1e6, 1e6)  # a rectangle against the outline alone
PREFIX_PAST_M = 0.12  # a backoff leg is driven this far past its checked distance (the tracker stops within 0.10 m)
NO_NEARER_M = 3.0  # driven towards one goal with the way left no shorter at the next stop to look than at the one before, and never nearer
NEARER_M = 0.1  # than it had been: the goal is then given up as one tried. Shorter means by this much
WAYS_LOST = 3  # times the way to one cluster was lost at a stop on it: one failure of the cluster
RING = "ring"  # among a cluster's goals tried: all of its ring worth their way were
HELD_DEADLINE_FACTOR = 2.0  # a plan with the permit's region in it gets this many times its deadline
NEAR_M = 3.0  # a goal nearer than this is offered at the headings of the truck and its opposite too
TRAIL_STEP_M = 0.05  # the way driven is kept at this spacing (``drove``), this much of it
TRAIL_KEEP_M = 1000.0  # all of a survey: back to where it began
NEARER_HOME_M = 0.3  # the way home shorter by this much: the tries to get there are counted from there on, not over the whole way
HELD_BACKOFFS = 2  # backoff legs for one permit region (PR-4d): a second when the first stopped short of its end


# the rest of a leg cut by a look stop is driven on when the new plan is longer than this many times it and this much
# more -- a way that turned back, not one a little longer for what the look showed -- from this near its start
REST_TIMES, REST_SLACK_M, REST_OFF_M, REST_OFF_RAD = 1.5, 1.0, 0.25, 0.2


@dataclass(frozen=True)
class ExploreConfig:
    resolution_m: float = 0.10
    margin_m: float = 1.0
    pass_min: int = 2
    hit_min: int = 2
    hit_ratio: float = 1.0 / 3.0
    range_min_m: float = 0.15
    max_mark_m: float = 8.0
    body_margin_m: float = 0.10
    start_margin_m: float = 1.0
    zone_inset_m: float = 0.3
    zone_inset_per_m: float = 0.0  # the odometry guard (PR-4b): the inset grown per metre driven
    zone_inset_max_m: float = 0.3  # and its largest value (no growth while it equals zone_inset_m)
    # the home pose's outline (plus the clearance and a step) always within the bounds, the zone's edge the limit: a
    # site record's zone may hold the start T closer to its edge than the inset (the real survey, Codex PR-4b r2 P2)
    home_in_bounds: bool = False
    # how far from the start T the survey goes, whatever the walls let it see (0: the whole zone): a door left open is
    # looked through and driven through no farther than this
    reach_m: float = 0.0
    frontier_min_m: float = 0.3  # 0.6 until 2026-12-24: the corner beside a pillar was never looked into
    standoff_m: tuple = (1.0, 1.5, 2.0, 2.5, 3.0)
    bearings: int = 8
    look_cost_m: float = 2.0  # what a stand to look costs beside the way there
    home_share: float = 0.5  # of the longer way home after it
    # places along the truck's own arcs from where it stands, ahead and back: cheap ones a ring round a cluster misses
    arc_m: tuple = (0.6, 1.2, 1.8, 2.5, 3.5, 5.0)
    arc_turns: tuple = (-1.0, -0.5, 0.0, 0.5, 1.0)  # of the curvature the planner is given
    stand_step_m: float = 0.3  # the lattice of standing places for a cluster its ring gives no goal (2026-12-22)
    max_stands: int = 60  # positions scored per cluster and decision (about 1 ms each on the laptop)
    min_scans: int = 2
    home_tol_m: float = 0.3
    home_tol_rad: float = 0.17
    view_range_m: float = 6.0
    # the scan origin ahead of the rear axle along the heading: a candidate's gain is what the LiDAR would see from
    # there (the sim's mount 0.34 - 0.12 m, the real one's provisional 0.22 m; PR-2a: a standoff scored at the rear
    # axle, the LiDAR 0.22 m behind a wall's face line, saw nothing new twice and parked its cluster)
    lidar_ahead_m: float = 0.22
    view_rays: int = 180
    # past a frontier a ray counts this much of the unknown: behind a gap in a far wall there is no more than that to see
    gain_depth_m: float = 1.0
    # but behind one the truck fits through there may be a room, a corridor: counted deeper before it is left as not worth
    # its way (``worth_cells_per_m``)
    wide_m: float = 1.5
    wide_depth_m: float = 3.0
    # a look shows at least so many cells (0.01 m2) for each metre it adds to the way home, or it is left and told (0:
    # any). 2026-12-24: 12 saw the same 268 m2 of the real room as 8 in 147 m for 179 m; the mock room is alike from 6
    # to 16 (21.9 m, 0.9 m of frontier left; 4 took 34 m, 0 took 44 m)
    worth_cells_per_m: float = 12.0
    # all of that only where the survey with the look and the way home comes to this much, the less the shorter it is: a
    # small room is seen whole
    cheap_m: float = 25.0
    better_plans: int = 3  # more goals planned after the first way found, while one might see more for its length
    # the LiDAR's own-hit sectors ((from, to) rad about the truck's heading, from <= to): a goal is not sent to see
    # what the truck's own body hides there (2026-12-22; the real truck's mask is empty so far)
    blind_rad: tuple = ()
    min_gain_cells: int = 20
    max_plans: int = 12
    max_plans_per_cluster: int = 4
    slow_plans: int = 2  # of a cluster timed out in one decision: the others first, the truck not kept standing for it
    decide_s: float = 10.0  # planned this long with a way in hand: that one is driven, no better one looked for
    stand_plans: int = 4  # goals of one cluster planned in vain from one stand (three times as many with no way back yet): a failure, though more are left to try
    min_leg_m: float = 0.2
    min_used_beams: int = 20
    min_sectors: int = 9  # of twelve 30-degree sectors holding a usable beam
    plan_deadline_s: float = 2.0
    plan_far_m: float = 8.0  # a goal farther round the walls than this gets as many times the deadline
    # the way home is one plan the survey cannot do without (the truck holds still while it runs): a longer deadline
    # than a candidate's (PR-2a CPU check: a return across the room took 3.9 s of planning and timed out at 2.0 s)
    return_deadline_s: float = 10.0
    fail_limit: int = 2
    revive_free_cells: int = 200
    time_budget_s: float = 900.0
    path_budget_m: float = 150.0
    return_attempts: int = 3
    # a plan from a start the permit's region (PR-4d) leaves inside the clearance backs straight off first, up to this
    # far (the mission return's backoff, real 8.1 #919: the straight checked against the truck's own outline only)
    # the straight escape from the permit's region (PR-4d), ahead or back: about the truck's rear overhang plus a
    # region's reach alongside it (the crate corner by the rear wheel, 2026-12-13, needed ~0.5 m ahead); #919's 0.30 m
    # is for a backoff from what is ahead of the forks
    # 0.60 until 2026-12-17: the crate room's failed return (2026-12-13, wheel odometry) needed about 1 m back, and the
    # mission return's own 0.60 m cap left two HIL returns standing (docs/plans/2026-12-11-real-blocked-escape.md 9)
    held_backoff_m: float = 1.20
    # a return leg cut by a look stop (PR-4c) is no attempt while the way home gets shorter: by at least this since the
    # last one cut; one that does not get nearer counts, so the way home keeps a limit (Codex PR-4c r2 P2-2)
    return_look_gain_m: float = 0.3
    # a return found by no plan backs out along the way just driven, up to this far and this many times (2026-12-22:
    # five of five such stands planned home from 1.0 m back, four of five from 0.5 m); under the least it is no retreat
    return_retreat_m: float = 1.0
    return_retreat_min_m: float = 0.3
    return_retreats: int = 2
    # a way home held where the truck stands, or the attempts used up: other movements it can make there, each once from
    # one stand and so many in all, and the way home planned anew from where one took it (2026-12-25: the same 0.22 m
    # back three times, then given up)
    other_m: tuple = (0.6, 0.3, 0.2)
    others: int = 24
    # no way is found to what it still wants to see, the stand a nook it went into: back along the way it came this
    # far, the next time twice as far, and looked for anew; so often before what is left is given up
    out_m: float = 2.5
    outs: int = 2
    abort_after: int = 5


@dataclass(frozen=True)
class Decision:
    """What the operator does next: ``goto`` / ``return`` drive ``plan``; ``done`` ends with ``end``."""

    kind: str
    plan: PlanResult | None = None
    cluster: tuple | None = None
    end: str | None = None
    note: dict = field(default_factory=dict)


def _outline(rear: tuple, fp: Footprint, grow: float) -> np.ndarray:
    """The footprint's corners at ``rear`` (x, y, yaw), grown by ``grow`` on every side."""
    x, y, yaw = rear
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for lx, ly in ((fp.front_m + grow, fp.half_width_m + grow), (fp.front_m + grow, -fp.half_width_m - grow),
                   (-fp.rear_m - grow, -fp.half_width_m - grow), (-fp.rear_m - grow, fp.half_width_m + grow)):
        pts.append((x + c * lx - s * ly, y + s * lx + c * ly))
    return np.asarray(pts)


def _inside_outline(px: np.ndarray, py: np.ndarray, rear: tuple, fp: Footprint, grow: float) -> np.ndarray:
    x, y, yaw = rear
    c, s = math.cos(yaw), math.sin(yaw)
    lx = c * (px - x) + s * (py - y)
    ly = -s * (px - x) + c * (py - y)
    return (lx <= fp.front_m + grow) & (lx >= -fp.rear_m - grow) & (np.abs(ly) <= fp.half_width_m + grow)


def to_site(pose: tuple, start_t_odom: tuple) -> tuple:
    """An odom pose (x, y, yaw) in the site frame: the start T's rear axle the origin, its heading +x (plan 6.3).

    The explorer runs in this frame so the site record's zone is axis-aligned whatever the start T's odom heading."""
    ox, oy, oyaw = start_t_odom
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = pose[0] - ox, pose[1] - oy
    return (c * dx + s * dy, -s * dx + c * dy, math.remainder(pose[2] - oyaw, 2 * math.pi))


def from_site(pose: tuple, start_t_odom: tuple) -> tuple:
    """The inverse of :func:`to_site`."""
    ox, oy, oyaw = start_t_odom
    c, s = math.cos(oyaw), math.sin(oyaw)
    return (ox + c * pose[0] - s * pose[1], oy + s * pose[0] + c * pose[1],
            math.remainder(pose[2] + oyaw, 2 * math.pi))


class ExploreMap:
    """Pass and hit counts on a grid over ``zone`` (x_min, x_max, y_min, y_max) plus the margin."""

    def __init__(self, zone: tuple, config: ExploreConfig):
        self.cfg = config
        self.zone = tuple(float(v) for v in zone)
        r = config.resolution_m
        self.x0 = self.zone[0] - config.margin_m
        self.y0 = self.zone[2] - config.margin_m
        self.nx = int(math.ceil((self.zone[1] - self.zone[0] + 2 * config.margin_m) / r))
        self.ny = int(math.ceil((self.zone[3] - self.zone[2] + 2 * config.margin_m) / r))
        self.passes = np.zeros((self.nx, self.ny), np.int32)
        self.hits = np.zeros((self.nx, self.ny), np.int32)
        # the hits of looks the standing-look match refused (PR-4c): a temporary obstacle for the planning only, never
        # in the pass/hit counts (no frontier, no gain, no wall over a known free cell), cleared by the next scan
        # placed with confidence (Codex PR-4c r2 P2-4: counted as hits, two refused scans turned a free cell occupied)
        self.soft = np.zeros((self.nx, self.ny), bool)
        cx = self.x0 + (np.arange(self.nx) + 0.5) * r
        cy = self.y0 + (np.arange(self.ny) + 0.5) * r
        self.cx, self.cy = np.meshgrid(cx, cy, indexing="ij")
        self.in_zone = ((self.cx >= self.zone[0]) & (self.cx <= self.zone[1])
                        & (self.cy >= self.zone[2]) & (self.cy <= self.zone[3]))
        if config.reach_m > 0.0:
            self.in_zone &= np.hypot(self.cx, self.cy) <= config.reach_m  # the start T is the frame's origin
        # nor driven round through: the truck's own length past what is looked at
        self.beyond = (np.hypot(self.cx, self.cy) > config.reach_m + 1.5) if config.reach_m > 0.0 else np.zeros_like(self.in_zone)
        self.scans = 0

    def cell(self, x, y):
        r = self.cfg.resolution_m
        return (np.floor((np.asarray(x) - self.x0) / r).astype(np.int64),
                np.floor((np.asarray(y) - self.y0) / r).astype(np.int64))

    def add_scan(self, lidar: tuple, ranges, angle_min_rad: float, angle_increment_rad: float, rear: tuple,
                 footprint: Footprint, *, free: bool = True) -> dict:
        """One standing scan: ``lidar`` (x, y, yaw) is the scan origin, ``rear`` the rear axle at the scan.

        ``free`` False (a look the standing-look match refused, PR-4c): its hits only, as temporary obstacles
        (``soft``) -- its beams pass through no cell, so a scan placed at a doubtful pose never opens a cell or clears
        a wall (Codex PR-4c plan r1 P2-3), its hits change no count (r2 P2-4), and it does not count toward
        ``min_scans``; the next scan placed with ``free`` clears them."""
        cfg = self.cfg
        rng = np.asarray(ranges, dtype=float)
        ang = lidar[2] + angle_min_rad + angle_increment_rad * np.arange(rng.size)
        ok = np.isfinite(rng) & (rng >= cfg.range_min_m)
        mark = ok & (rng <= cfg.max_mark_m)
        reach = np.where(ok, np.minimum(rng, cfg.max_mark_m), 0.0)
        ex = lidar[0] + reach * np.cos(ang)
        ey = lidar[1] + reach * np.sin(ang)
        body = mark & _inside_outline(ex, ey, rear, footprint, cfg.body_margin_m)
        ok &= ~body
        mark &= ~body
        idx = np.flatnonzero(ok) if free else np.zeros(0, dtype=int)
        step = cfg.resolution_m / 2.0
        keys = []
        for i in idx:
            n = int(reach[i] / step)
            if n <= 0:
                continue
            t = np.arange(n) * step
            ix, iy = self.cell(lidar[0] + t * math.cos(ang[i]), lidar[1] + t * math.sin(ang[i]))
            if mark[i]:
                hx, hy = self.cell(ex[i], ey[i])
                keep = (ix != hx) | (iy != hy)
                ix, iy = ix[keep], iy[keep]
            inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
            keys.append(ix[inside] * self.ny + iy[inside])
        if keys:
            np.add.at(self.passes.reshape(-1), np.unique(np.concatenate(keys)), 1)
        hx, hy = self.cell(ex[mark], ey[mark])
        inside = (hx >= 0) & (hx < self.nx) & (hy >= 0) & (hy < self.ny)
        if free:
            self.soft[:] = False
            np.add.at(self.hits.reshape(-1), np.unique(hx[inside] * self.ny + hy[inside]), 1)
        else:
            self.soft[hx[inside], hy[inside]] = True
        sectors = np.unique(np.floor(np.mod(ang[ok], 2 * math.pi) / (2 * math.pi / 12)).astype(int)).size
        if free and int(ok.sum()) >= cfg.min_used_beams and sectors >= cfg.min_sectors:
            # only a scan with evidence all round counts toward min_scans: a narrow one cannot tell an exhausted
            # survey from a blind one
            self.scans += 1
        return {"beams": int(rng.size), "used": int(ok.sum()), "marked": int(mark.sum()), "body": int(body.sum())}

    def usable(self, ranges, angle_min_rad: float, angle_increment_rad: float) -> bool:
        """Whether a scan has the evidence ``add_scan`` counts toward ``min_scans`` (usable beams all round), before the
        body mask: a caller picking which scans to feed skips frames that could not count."""
        cfg = self.cfg
        rng = np.asarray(ranges, dtype=float)
        ok = np.isfinite(rng) & (rng >= cfg.range_min_m)
        ang = angle_min_rad + angle_increment_rad * np.arange(rng.size)
        sectors = np.unique(np.floor(np.mod(ang[ok], 2 * math.pi) / (2 * math.pi / 12)).astype(int)).size
        return int(ok.sum()) >= cfg.min_used_beams and sectors >= cfg.min_sectors

    def states(self) -> np.ndarray:
        cfg = self.cfg
        occ = (self.hits >= cfg.hit_min) & (self.hits >= cfg.hit_ratio * self.passes)
        free = (self.passes >= cfg.pass_min) & ~occ
        out = np.full((self.nx, self.ny), UNKNOWN, np.int8)
        out[free] = FREE
        out[occ] = OCCUPIED
        return out


def frontier_clusters(states: np.ndarray, in_zone: np.ndarray, min_cells: int) -> list[np.ndarray]:
    """8-connected clusters of free in-zone cells with a 4-neighbour unknown cell; each an (n, 2) index array."""
    unk = states == UNKNOWN
    near_unknown = np.zeros_like(unk)
    near_unknown[1:, :] |= unk[:-1, :]
    near_unknown[:-1, :] |= unk[1:, :]
    near_unknown[:, 1:] |= unk[:, :-1]
    near_unknown[:, :-1] |= unk[:, 1:]
    front = (states == FREE) & in_zone & near_unknown
    seen = np.zeros_like(front)
    nx, ny = front.shape
    out = []
    for i, j in zip(*np.nonzero(front), strict=True):
        if seen[i, j]:
            continue
        seen[i, j] = True
        q, members = deque([(i, j)]), []
        while q:
            a, b = q.popleft()
            members.append((a, b))
            for da in (-1, 0, 1):
                for db in (-1, 0, 1):
                    u, v = a + da, b + db
                    if 0 <= u < nx and 0 <= v < ny and front[u, v] and not seen[u, v]:
                        seen[u, v] = True
                        q.append((u, v))
        if len(members) >= min_cells:
            out.append(np.asarray(members))
    return out


class Explorer:
    """The decision core. ``observe`` takes standing scans; ``decide`` answers; ``report`` closes the last drive."""

    def __init__(self, zone: tuple, start_rear: tuple, footprint: Footprint, planner: PlannerConfig,
                 config: ExploreConfig | None = None, home_rear: tuple | None = None):
        self.cfg = config or ExploreConfig()
        if not self.cfg.return_look_gain_m > 0.0:
            raise ValueError("return_look_gain_m must be > 0: a way home no shorter would be no attempt for ever")
        self.map = ExploreMap(zone, self.cfg)
        self.start = tuple(float(v) for v in start_rear)  # the handover pose (M3 on the real truck)
        self.home = self.start if home_rear is None else tuple(float(v) for v in home_rear)  # the start T
        self.footprint = footprint
        self.planner = planner
        self.inset = self.cfg.zone_inset_m
        self.bounds = self._bounds_for(self.inset)
        self.failures: dict = {}
        self.again = False  # at the last places again, those put aside for want of time
        self.lost: dict = {}  # cluster key -> times the way to it was lost at a stop to look
        self._field_here = self._field_home = None  # ``_fields`` of the decision being made
        self._live: np.ndarray | None = None  # the frontiers a decision is about, each cell its cluster's number from 1 on
        self._sees = 0  # the number of the one the last view was mostly of
        self.slow: set = set()  # clusters no way was found to in time from some stand: after the others from then on
        self.no_way_here: set = set()  # clusters no way was found to from this stand: tried again from the next
        self.parked_why: dict = {}  # and why (``left``)
        self.ended_by: str | None = None  # what ended the exploring (``_homeward``)
        self.parked: dict = {}  # cluster key -> free cells when parked
        self.mode = "explore"
        self.end: str | None = None
        self.result: str | None = None
        self.no_plan_streak = 0
        self.budget_limited: set = set()  # clusters with a leg found only past the path budget
        self.tried_goals: dict = {}  # cluster key -> candidate goals already planned without a leg
        self.return_tries = 0
        self.return_look_stops = 0
        self.return_cut_m = math.inf  # the way home left when the last look stop cut a return leg
        self.return_retreats = 0
        self.return_least_m = math.inf  # the least way home left when one was planned: nearer than that, the tries begin anew
        self.return_held = 0  # the last way home got nowhere: its first gear (0: it did not)
        self.others: list = []  # (stand, movement) of the other movements tried
        self.outs = 0  # retreats since the last way found to a frontier
        self.trail: list = []  # the poses driven as the truck believes them, TRAIL_STEP_M apart, the newest last
        self._retreat_way: dict = {}  # the last retreat's points, for ``drove`` to take them off the trail
        self.trail_at: tuple | None = None  # where the truck last was, up to a step past the trail's newest
        self.resume: dict | None = None  # a goto cut by a look stop: its goal is planned again first (PR-4c)
        self.cut: PlanResult | None = None  # what was left of the leg a look stop cut: driven on when nothing shorter is found
        self.cut_kind: str | None = None  # "goto" or "return": the way home is no rest of a leg to a cluster (Codex P1)
        # the permit's region round a stalled leg (PR-4d): in force from the next decision until the leg planned with
        # it ends (look stops and the backoff leg are steps of that leg), dropped by a decision that drives nothing
        self.held_rects: list = []
        self._held_now: list = []
        self.held_backoffs = 0  # backoff legs taken for the region in force (at most HELD_BACKOFFS)
        self._held_refund = False  # a return plan the region failed is no attempt, once per region
        self.pending: dict | None = None
        self.events: list = []

    # -- inputs ---------------------------------------------------------------------------------------------------
    def observe(self, lidar: tuple, ranges, angle_min_rad: float, angle_increment_rad: float, rear: tuple, *,
                free: bool = True) -> dict:
        return self.map.add_scan(lidar, ranges, angle_min_rad, angle_increment_rad, rear, self.footprint, free=free)

    def hold_region(self, rects, rear: tuple) -> int:
        """The drive permit's occupied region round the cells it held a stalled leg on (PR-4d, plan 6.7 "재발 시
        적용안"): ``rects`` (x, y, length, width, yaw) in the site frame, obstacles at their own geometry from the next
        decision until the leg planned with them ends (``decide``, ``report``) -- the planner keeps its 0.10 m from what it mapped while the permit's grid marks the
        same things wider (Isaac 27499: 0.18-0.26 m at 1-2 m), so the same path came back from every replan. A
        rectangle under the truck at ``rear`` (it stands there) or on the home T's outline with the clearance (the way
        home must stay a goal; Codex PR-4d r1 P2-1) is left out. Returns how many are held."""
        keep = []
        for x, y, length, width, yaw in rects:
            r = Rectangle(float(x), float(y), max(float(length), 1e-3), max(float(width), 1e-3), float(yaw))
            if not collision_free_pose(Pose2D(*rear), [r], self.footprint, _NO_BOUNDS, margin_m=0.0):
                continue
            if not collision_free_pose(Pose2D(*self.home), [r], self.footprint, _NO_BOUNDS,
                                       margin_m=self.planner.clearance_m):
                continue
            keep.append(r)
        self.held_rects, self.held_backoffs, self._held_refund = keep, 0, bool(keep)
        self._event("permit_region", rects=len(rects), held=len(keep))
        return len(keep)

    def _drop_region(self, why: str) -> None:
        if self.held_rects:
            self._event("permit_region_dropped", why=why)
        self.held_rects, self.held_backoffs, self._held_refund = [], 0, False

    def move_start(self, rear: tuple) -> None:
        """The handover pose as the standing-look match placed it (PR-4c: M3 against the start T's reference): the
        planning grid's never-seen cells under the truck are taken there (Codex r2 P2-5)."""
        self.start = tuple(float(v) for v in rear)

    def drove(self, rear: tuple, segment: int | None = None) -> None:
        """The truck's pose while a leg is driven, as it believes it (the odometry on the correction the leg drives
        with): the way a return found by no plan backs out along. While it backs along it, the way behind is taken off
        the trail instead -- the next retreat goes on from there, not forward over this one. ``segment``: the leg's plan
        point the tracker last left."""
        q, t = tuple(float(v) for v in rear), self.trail
        self.trail_at = q
        if self.pending is not None and self.pending.get("retreat"):
            # ``segment`` is the tracker's: past a point the way turns back at only when the tracker is (a distance to
            # it took the way beyond it off before the truck had moved, Codex 2026-12-22 round 3). Within one gear also
            # abeam of the next point or beyond it: the braking after the tracker's last word
            way, gears, left = self.pending["way"], self.pending["gears"], self.pending["left"]
            k = max(self.pending["at"], min(int(segment or 0), len(gears) - 1))
            passed = False  # the way's end: no gear to wait for
            while not passed and (k + 1 == len(gears) or gears[k + 1] == gears[k]):
                a, b = way[k], way[k + 1]
                if (b[0] - q[0]) * (b[0] - a[0]) + (b[1] - q[1]) * (b[1] - a[1]) > 0.01 * math.dist(a[:2], b[:2]):
                    break
                passed = k + 1 == len(gears)
                k += not passed
            del t[max(1, left[k + 1] + (not passed)):]  # the point it drives at is the newest left
            self.pending["at"] = k
            return
        if t and math.dist(q[:2], t[-1][:2]) < TRAIL_STEP_M:
            return
        t.append(q)
        if len(t) * TRAIL_STEP_M > TRAIL_KEEP_M:
            del t[0]

    def go_home(self, why: str, **kw) -> None:
        """End the exploring here and go home with a partial survey (the standing-look match lost: no accepted match
        for ``match_lost_m`` of path, PR-4c); the next decision is the return."""
        if self.mode == "explore" and self.end is None:
            self._event(why, **kw)
            self._homeward(why)

    def _homeward(self, why: str, result: str = "partial") -> None:
        """The exploring is over: ``all_seen``, ``rest_left`` (only places put aside are left: ``left`` says why), ``budget`` (the
        time or the way for it used up), ``no_way`` (none to anything from where it stands), or ``go_home``'s reason."""
        self.mode, self.result, self.ended_by = "return", result, why

    def _no_way(self, key: tuple) -> str:
        return "slow" if key in self.slow else "no_way"

    # -- grids ----------------------------------------------------------------------------------------------------
    def planning_grid(self, states: np.ndarray | None = None) -> OccupancyGrid:
        states = self.map.states() if states is None else states
        blocked = states != FREE
        under = np.zeros_like(blocked)
        for pose in {self.start, self.home}:  # under the truck at the handover and at the start T: never seen
            under |= _inside_outline(self.map.cx, self.map.cy, pose, self.footprint, self.cfg.start_margin_m)
        blocked &= ~(under & (states != OCCUPIED))
        # a refused look's hits block the planning everywhere but under the truck's own body (Codex PR-4c r3 P2-4: the
        # never-seen exemption reaches 1 m round the handover and the T, known free cells within it included)
        body = np.zeros_like(blocked)
        for pose in {self.start, self.home}:
            body |= _inside_outline(self.map.cx, self.map.cy, pose, self.footprint, self.cfg.body_margin_m)
        blocked |= (self.map.soft & ~body) | self.map.beyond
        return OccupancyGrid(self.map.x0, self.map.y0, self.cfg.resolution_m, blocked)

    def free_cells(self, states: np.ndarray | None = None) -> int:
        states = self.map.states() if states is None else states
        return int((states == FREE).sum())

    def unknown_in_zone(self, states: np.ndarray | None = None) -> int:
        states = self.map.states() if states is None else states
        return int(((states == UNKNOWN) & self.map.in_zone).sum())

    def _key(self, members: np.ndarray) -> tuple:
        # a cluster's identity across map updates: its centroid on a 1 m lattice
        c = members.mean(axis=0) * self.cfg.resolution_m
        return (int(round(c[0])), int(round(c[1])))

    def _behind(self, states: np.ndarray, members: np.ndarray) -> int:
        # the in-zone unknown cells within 1 m of a cluster: a frontier with less behind it is seen out, not a goal
        r = int(round(1.0 / self.cfg.resolution_m))
        i0, j0 = np.maximum(members.min(axis=0) - r, 0)
        i1 = min(int(members[:, 0].max()) + r + 1, self.map.nx)
        j1 = min(int(members[:, 1].max()) + r + 1, self.map.ny)
        near = np.zeros((i1 - i0, j1 - j0), bool)
        near[members[:, 0] - i0, members[:, 1] - j0] = True
        oi, oj = np.mgrid[-r:r + 1, -r:r + 1]
        disc = (oi ** 2 + oj ** 2) <= r * r
        grown = np.zeros_like(near)
        for di, dj in zip(oi[disc], oj[disc], strict=True):  # within 1 m of a member, not of its bounding box
            src = near[max(0, -di):near.shape[0] - max(0, di), max(0, -dj):near.shape[1] - max(0, dj)]
            grown[max(0, di):max(0, di) + src.shape[0], max(0, dj):max(0, dj) + src.shape[1]] |= src
        win = (states[i0:i1, j0:j1] == UNKNOWN) & self.map.in_zone[i0:i1, j0:j1] & grown
        return int(win.sum())

    def _gain(self, states: np.ndarray, x: float, y: float, yaw: float | None = None, deep: bool = False) -> int:
        """The in-zone unknown cells seen from (x, y); with ``yaw``, not through the LiDAR's blind sectors; ``deep``: what
        lies behind a wide frontier to ``wide_depth_m``."""
        cfg = self.cfg
        t = np.arange(1, int(cfg.view_range_m / (cfg.resolution_m / 2))) * (cfg.resolution_m / 2)
        a = np.linspace(-math.pi, math.pi, cfg.view_rays, endpoint=False)
        if yaw is not None:
            for lo, hi in cfg.blind_rad:
                a = a[np.mod(a - yaw - lo + 1e-9, 2 * math.pi) > hi - lo + 2e-9]  # both ends hidden, rounding or not
        px = x + np.cos(a)[:, None] * t[None, :]
        py = y + np.sin(a)[:, None] * t[None, :]
        ix, iy = self.map.cell(px, py)
        valid = (ix >= 0) & (ix < self.map.nx) & (iy >= 0) & (iy < self.map.ny)
        ixc, iyc = np.clip(ix, 0, self.map.nx - 1), np.clip(iy, 0, self.map.ny - 1)
        st = np.where(valid, states[ixc, iyc], OCCUPIED)
        blocked = np.cumsum(st == OCCUPIED, axis=1) > 0
        seen = (st == UNKNOWN) & ~blocked & self.map.in_zone[ixc, iyc]
        if self._live is not None:
            # what is behind the frontiers still to be seen, and no deeper: neither one given up nor a gap between two
            # beams on a far wall draws the truck
            first = np.where(seen.any(axis=1), seen.argmax(axis=1), 0)
            k = np.arange(t.size)[None, :] - first[:, None]
            rows, last = np.arange(a.size), np.maximum(first - 1, 0)
            of = self._live[ixc[rows, last], iyc[rows, last]]
            seen &= (k >= 0) & (k < (self._deep[of][:, None] if deep else cfg.gain_depth_m) / (cfg.resolution_m / 2)) & (of > 0)[:, None]
            votes = np.bincount(of, weights=seen.sum(axis=1))
            self._sees = int(votes.argmax()) if votes.size else 0
        return int(np.unique((ixc * self.map.ny + iyc)[seen]).size)

    # -- decisions ------------------------------------------------------------------------------------------------
    def decide(self, rear: tuple, now_s: float, driven_m: float) -> Decision:
        # the permit's region (PR-4d) is in this decision's plans; a decision that drives nothing drops it -- a region
        # the permit no longer sees (an odometry ghost, a person who walked on) is never kept past one try (Codex
        # PR-4d r1 P2-1); one that drives keeps it until that leg ends (r2 P2-2: its look stops and its backoff leg
        # plan on round the same block)
        self._held_now = list(self.held_rects)
        try:
            d = self._decide(rear, now_s, driven_m)
        finally:
            self._held_now = []
        if d.kind not in ("goto", "return"):
            if self.held_rects:
                # what this decision's search found round the region expires with it (Codex PR-4d r3 P2-3: a detour
                # past the budget left the cluster budget-limited and the next decision ended the exploring)
                self.tried_goals.clear()
                self.budget_limited.clear()
            self._drop_region("no_drive")
        return d

    def _decide(self, rear: tuple, now_s: float, driven_m: float) -> Decision:
        if self.end is not None:
            return Decision("done", end=self.end)
        if self.map.scans < self.cfg.min_scans:
            # one scan gives every cell at most one vote: no free cell, no frontier -- never a false 'complete';
            # no evidence by the time budget is an abort, not an exhausted survey
            if now_s >= self.cfg.time_budget_s:
                self.end = "aborted"
                self._event("no_scans", scans=self.map.scans)
                return Decision("done", end=self.end)
            return Decision("wait", note={"scans": self.map.scans})
        self._grow_inset(driven_m)
        if self.trail:
            # the trail hung on the pose believed now: the stand's match may have moved it, and what was driven keeps
            # the shape the odometry gave it
            last, self.trail_at = self.trail_at, tuple(float(v) for v in rear)
            self.trail = [from_site(to_site(q, last), self.trail_at) for q in self.trail]
        states = self.map.states()
        if self.mode == "explore" and (now_s >= self.cfg.time_budget_s or driven_m >= self.cfg.path_budget_m):
            self._event("budget", now_s=now_s, driven_m=driven_m)
            self._homeward("budget")
        if self.mode == "explore" and self.resume is not None:
            # the leg a look stop cut (PR-4c): on to the same goal from the matched pose, one plan; a candidate search
            # from the middle of a leg re-scores every cluster (a CPU crate run timed out on all of them and ended
            # partial) -- only if this plan fails does the explorer choose again
            r, self.resume = self.resume, None
            self._live = self._labels([m for m in self._clusters(states) if self._key(m) not in self.parked])
            if self._score(states, rear, r["goal"], self._gain(states, *r["goal"][:2])) is None:
                self._event("seen_on_the_way", cluster=list(r["cluster"]))
                r = None
        else:
            r = None
        if r is not None:
            grid = self.planning_grid(states)
            plan = self._no_longer(self._plan(rear, r["goal"], grid, self.cfg.plan_deadline_s), rear, grid, "goto")
            budget_left = self.cfg.path_budget_m - driven_m
            if plan.success and (plan.length_m < self.cfg.min_leg_m or len(plan.poses) < 2
                                 or self._driven_length_m(plan) > budget_left):
                # the same checks as a candidate's leg (Codex PR-4c r2 P2-3): no stand-in-place answer, no leg past
                # the path budget
                self._event("resume_failed", cluster=list(r["cluster"]), status="over_budget"
                            if self._driven_length_m(plan) > budget_left else "zero_length")
            elif plan.success and (vain := 0.0 if plan.length_m < r.get("nearest_m", math.inf) - NEARER_M else r.get("vain_m", 0.0) + (
                    r.get("leg_m", 0.0) if plan.length_m > r.get("way_m", math.inf) - NEARER_M else 0.0)) >= NO_NEARER_M:
                # back and forth between two stands, the way from each leading past the other (mock 2027-01-02: 240 m)
                self._event("resume_failed", cluster=list(r["cluster"]), status="no_nearer")
                self._fail(r["cluster"], "no_nearer", self.free_cells(states))
            elif plan.success:
                self.pending = {"cluster": r["cluster"], "unknown_before": r["unknown_before"], "kind": "goto",
                                "goal": r["goal"], "plan": plan, "way_m": float(plan.length_m),
                                "nearest_m": min(r.get("nearest_m", math.inf), float(plan.length_m)), "vain_m": vain}
                self._event("resume", cluster=list(r["cluster"]), length_m=float(plan.length_m))
                return Decision("goto", plan=self._prefix_leg(plan), cluster=r["cluster"])
            else:
                key = r["cluster"]
                self._event("resume_failed", cluster=list(key), status=plan.status)
                if not self._held_now:
                    # back out and up to the same stop, the way found from the one and not from the other (mock 2027-01-02: 108 times)
                    self.lost[key] = self.lost.get(key, 0) + 1
                    if plan.status in ("timeout", "expansion_limit"):
                        self.slow.add(key)
                    if self.lost[key] % WAYS_LOST == 0:
                        self._fail(key, "way_lost", self.free_cells(states))
        if self.mode == "explore":
            d = self._explore(states, rear, self.cfg.path_budget_m - driven_m)
            if d is not None:
                return d
        return self._return(states, rear)

    def _clusters(self, states: np.ndarray) -> list:
        """The frontiers worth a look: long enough, enough unknown behind them, not given up."""
        cfg = self.cfg
        return [m for m in frontier_clusters(states, self.map.in_zone, max(1, int(round(cfg.frontier_min_m / cfg.resolution_m))))
                if self._behind(states, m) >= cfg.min_gain_cells]

    def _labels(self, clusters: list) -> np.ndarray:
        out = np.zeros((self.map.nx, self.map.ny), np.int32)
        wide = [len(m) * self.cfg.resolution_m >= self.cfg.wide_m for m in clusters]
        self._deep = np.array([0.0, *(self.cfg.wide_depth_m if w else self.cfg.gain_depth_m for w in wide)])
        for n, m in enumerate(clusters, start=1):
            for di in (-1, 0, 1):  # a ray's last known cell may be the frontier's neighbour
                for dj in (-1, 0, 1):
                    i, j = np.clip(m[:, 0] + di, 0, self.map.nx - 1), np.clip(m[:, 1] + dj, 0, self.map.ny - 1)
                    free = out[i, j] == 0
                    out[i[free], j[free]] = n
        return out

    def left(self) -> list:
        """What was never looked into, longest first: ``{"at": [x, y] (site), "size_m", "why"}`` -- ``time`` (the time or the
        way for it was used up), ``no_way`` (none was found that sees it), ``slow`` (none in the seconds or the nodes a search has), ``looked`` (looked at, nothing more came back),
        ``far`` (little to see for the way there: ``worth_cells_per_m``)."""
        r, out = self.cfg.resolution_m, []
        for m in self._clusters(self.map.states()):
            c = m[np.argmin(np.hypot(*(m - m.mean(axis=0)).T))]  # one of its own cells, not the middle of a bow
            out.append({"at": [round(float(self.map.x0 + (c[0] + 0.5) * r), 2), round(float(self.map.y0 + (c[1] + 0.5) * r), 2)],
                        "size_m": round(len(m) * r, 1), "why": self.parked_why.get(self._key(m), "time") if self._key(m) in self.parked else "time"})
        return sorted(out, key=lambda o: -o["size_m"])

    def _score(self, states: np.ndarray, rear: tuple, goal: tuple, gain_rear: int) -> tuple | None:
        """``(score, gain)`` of a goal pose, None when it sees too little: the gain is the smaller of the views from the
        rear axle (``gain_rear``) and from the LiDAR's own place ahead of it, over the way there and the turn."""
        cfg, (gx, gy, yaw) = self.cfg, goal
        ahead = cfg.lidar_ahead_m
        gain = gain_rear if gain_rear < cfg.min_gain_cells or (ahead == 0 and not cfg.blind_rad) else min(
            gain_rear, self._gain(states, gx + ahead * math.cos(yaw), gy + ahead * math.sin(yaw), yaw))
        if gain < cfg.min_gain_cells:
            return None
        way = self._way_m(rear, goal, self._field_here)
        return None if math.isinf(way) else (gain / (self._cost_m(rear, goal, way) + cfg.look_cost_m), gain)

    def _cost_m(self, rear: tuple, goal: tuple, way_m: float) -> float:
        """The way there and a share of what it makes the way home longer: a corner by the start T is for the way back."""
        there, here = self._way_m(self.home, goal, self._field_home), self._way_m(self.home, rear, self._field_home)
        return way_m + (0.0 if math.isinf(there) or math.isinf(here) else self.cfg.home_share * (there - here))

    def _more_m(self, rear: tuple, goal: tuple) -> float:
        """What a look from ``goal`` adds to the way home, the look itself counted."""
        by, home = self._way_m(self.home, goal, self._field_home), self._way_m(self.home, rear, self._field_home)
        way = self._way_m(rear, goal, self._field_here)
        return self.cfg.look_cost_m + max(0.0, way + (0.0 if math.isinf(by) or math.isinf(home) else by - home))

    def _way_m(self, rear: tuple, goal: tuple, field=None) -> float:
        """The shortest way there the steering allows, or round the walls (``field``: the distances from either end), the longer
        of the two; inf where the walls leave none."""
        words = reeds_shepp_words(rear, goal, self.planner.curvature_limit_inv_m)
        steered = sum(seg[2] for seg in words[0]) if words else math.dist(rear[:2], goal[:2])
        return steered if field is None else max(steered, float(field.distance_m[field._cell(goal[0], goal[1])]))

    def _fields(self, rear: tuple, grid: OccupancyGrid) -> tuple:
        """The distances round the walls from ``rear`` and from the start T."""
        return tuple(obstacle_heuristic_field(Pose2D(*q), (), self.footprint, self.bounds, self.planner, grid) for q in (rear, self.home))

    def _way_in(self, rear: tuple, x: float, y: float) -> tuple:
        """The headings at (x, y) that go with the way there round the walls, driven in ahead or back (the others mostly have
        no plan in time between walls); none near by, where the truck turns little."""
        f = self._field_here
        if f is None:
            return ()
        i, j = f._cell(x, y)
        d, r = f.distance_m, f.resolution_m
        if not NEAR_M < d[i, j] < math.inf:
            return ()
        a, b = i, j
        while d[a, b] > max(0.0, d[i, j] - 1.2):
            a, b = min(((a + p, b + q) for p in (-1, 0, 1) for q in (-1, 0, 1) if (p or q) and 0 <= a + p < d.shape[0] and 0 <= b + q < d.shape[1]),
                       key=lambda c: d[c])
        yaw = math.atan2((j - b) * r, (i - a) * r)
        return yaw, yaw + math.pi

    def _arcs(self, rear: tuple) -> list:
        """Poses along the truck's own arcs, ahead and back."""
        out = []
        for turn in self.cfg.arc_turns:
            k = turn * self.planner.curvature_limit_inv_m
            for d in self.cfg.arc_m:
                for s in (d, -d):
                    yaw = rear[2] + k * s
                    mid = rear[2] + k * s / 2
                    chord = s if abs(k * s) < 1e-6 else 2.0 / k * math.sin(k * s / 2)
                    out.append((rear[0] + chord * math.cos(mid), rear[1] + chord * math.sin(mid), yaw))
        return out

    def _stands(self, states: np.ndarray, rear: tuple, members: np.ndarray, checker) -> list:
        """Goals for a cluster from where the truck can stand: ``(score, key, pose, gain)``, the best
        ``max_plans_per_cluster`` of the ``max_stands`` standing positions nearest the cluster's cells."""
        cfg, b = self.cfg, self.bounds
        cells = np.column_stack((self.map.x0 + (members[:, 0] + 0.5) * cfg.resolution_m,
                                 self.map.y0 + (members[:, 1] + 0.5) * cfg.resolution_m))
        gx, gy = (a.ravel() for a in np.meshgrid(np.arange(b.x_min_m, b.x_max_m, cfg.stand_step_m),
                                                 np.arange(b.y_min_m, b.y_max_m, cfg.stand_step_m), indexing="ij"))
        gap = np.sqrt(((gx[:, None] - cells[None, :, 0]) ** 2 + (gy[:, None] - cells[None, :, 1]) ** 2).min(axis=1))
        out, scored = [], 0
        for i in np.argsort(gap, kind="stable"):
            if scored >= cfg.max_stands or gap[i] > cfg.view_range_m:
                break
            x, y, gain_rear = float(gx[i]), float(gy[i]), None
            for yaw in (rear[2], rear[2] + math.pi, rear[2] + math.pi / 2, rear[2] - math.pi / 2):
                if not checker.free((x, y, yaw), self.planner.clearance_m):
                    continue
                if gain_rear is None:
                    gain_rear, scored = self._gain(states, x, y), scored + 1
                hit = self._score(states, rear, (x, y, yaw), gain_rear)
                if hit is not None:
                    out.append((hit[0], self._key(members), (x, y, yaw), hit[1]))
        out.sort(key=lambda r: -r[0])
        return out[:cfg.max_plans_per_cluster]

    def _explore(self, states: np.ndarray, rear: tuple, budget_left_m: float) -> Decision | None:
        cfg = self.cfg
        free_now = self.free_cells(states)
        for key, at in list(self.parked.items()):
            if free_now - at >= cfg.revive_free_cells:
                del self.parked[key]
                self.failures[key] = 0
                self._event("revived", cluster=list(key))
        clusters = [m for m in self._clusters(states) if self._key(m) not in self.parked]
        elsewhere = [m for m in clusters if self._key(m) not in self.no_way_here]
        if clusters and not elsewhere and (out := self._out(states, rear)) is not None:
            return out
        if clusters and not elsewhere:  # and there is no next stand
            for key in self.no_way_here:
                self.parked[key], self.parked_why[key] = free_now, self._no_way(key)
                self._event("parked", cluster=list(key))
        clusters = elsewhere
        if not clusters and not self.again and (late := [k for k in self.parked if self.parked_why.get(k) == "slow"]):
            # put aside for want of time alone: once more at the very end, from here, in twice the time
            self.again = True
            for key in late:
                del self.parked[key]
                self.failures[key] = cfg.fail_limit - 1
            self._event("slow_again", clusters=[list(k) for k in late])
            return Decision("wait", note={"slow_again": len(late)})
        if not clusters:
            # nothing left to see is complete; clusters left but all parked is partial (plan A-v6 6.4)
            self._event("no_frontier", parked=[list(k) for k in self.parked])
            self._homeward(*(("rest_left",) if self.parked else ("all_seen", "complete")))
            return None
        grid = self.planning_grid(states)
        self._field_here, self._field_home = self._fields(rear, grid)
        checker = make_checker((), self.footprint, self.bounds, grid)
        cands, stood = [], set()  # stood: the clusters with their standing places offered
        self._live = self._labels(clusters)
        groups: dict = {}  # frontiers whose centroids fall on one key are one cluster: tried, failed and parked together
        for m in clusters:
            key = self._key(m)
            groups.setdefault(key, []).append(m)
            c = (self.map.x0 + (m[:, 0].mean() + 0.5) * cfg.resolution_m,
                 self.map.y0 + (m[:, 1].mean() + 0.5) * cfg.resolution_m)
            for k in range(cfg.bearings):
                phi = 2 * math.pi * k / cfg.bearings
                for d in cfg.standoff_m:
                    gx, gy = c[0] - d * math.cos(phi), c[1] - d * math.sin(phi)
                    # the LiDAR sees all round, from its own origin ahead of the rear axle (6.4): the gain is the
                    # smaller of the views from the rear axle and from that origin (a heading that puts the LiDAR
                    # behind a wall's face line sees little; one that puts it further in is not scored higher, which
                    # drew goals deep into dead ends the way home could not leave -- PR-2a ws1 check)
                    gain_rear = None
                    for yaw in dict.fromkeys(self._way_in(rear, gx, gy) or (rear[2], rear[2] + math.pi, phi, self.home[2])):
                        if not checker.free((gx, gy, yaw), self.planner.clearance_m):
                            continue
                        if gain_rear is None:
                            gain_rear = self._gain(states, gx, gy)
                        hit = self._score(states, rear, (gx, gy, yaw), gain_rear)
                        if hit is not None:
                            cands.append((hit[0], key, (gx, gy, yaw), hit[1]))
        for goal in self._arcs(rear):
            if checker.free(goal, self.planner.clearance_m) and (g := self._gain(states, goal[0], goal[1])) >= cfg.min_gain_cells:
                key, hit = self._key(clusters[self._sees - 1]), self._score(states, rear, goal, g)
                if hit is not None:
                    cands.append((hit[0], key, goal, hit[1]))
        for key, ms in groups.items():
            ring = [g for _, k_, g, _ in cands if k_ == key]
            been = self.tried_goals.get(key, ())
            if RING in been or all(self._goal_key(g) in been for g in ring):
                # none on the ring, or none a plan reaches: from where the truck can stand
                stood.add(key)
                cands += self._stands(states, rear, np.concatenate(ms), checker)
        cands.sort(key=lambda r: -r[0])
        aside = set()  # clusters no stand of which is worth its way from here: neither tried nor failed
        if cfg.worth_cells_per_m > 0.0:
            home = self._way_m(rear, self.home, self._field_here)
            so_far = cfg.path_budget_m - budget_left_m + (0.0 if math.isinf(home) else home)
            need = [cfg.worth_cells_per_m * m * min(1.0, (so_far + m) / cfg.cheap_m) for m in (self._more_m(rear, c[2]) for c in cands)]
            worthy = [c for c, n in zip(cands, need) if c[3] >= n]
            if not worthy:
                far = {c[1] for c, n in {c[1]: (c, n) for c, n in zip(reversed(cands), reversed(need))}.values()
                       if self._gain(states, *c[2][:2], deep=True) >= n}  # by each one's best
                worthy = [c for c in cands if c[1] in far]
            if cands and not worthy:
                # by the shortest ways there could be: none of them is worth what going there adds to the way home
                for key in dict.fromkeys(c[1] for c in cands):
                    self.parked[key], self.parked_why[key] = free_now, "far"
                self._event("not_worth", clusters=[list(k) for k in dict.fromkeys(c[1] for c in cands)], best=float(cands[0][0]))
            aside = {c[1] for c in cands} - {c[1] for c in worthy}
            cands = worthy
        offered = {key for _, key, _, _ in cands}
        tried: dict = {}
        plans = 0
        planned: dict = {}  # the lattice is one for all clusters: a pose offered by two is planned once a decision
        untried_left = False
        most = cfg.stand_plans if self.trail and self.outs < cfg.outs else cfg.max_plans  # then sooner back than searched on
        best, more = None, cfg.better_plans  # the way found that shows most for its length, and how many more are tried
        exhausted: list = []  # clusters whose every candidate has now been planned without a leg
        order, began = list(dict.fromkeys(k for _, k, _, _ in cands)), time.monotonic()
        for key in sorted(order, key=self.slow.__contains__):  # clusters in their best candidate's order, the slow ones last
            done = self.tried_goals.setdefault(key, set())
            mine = [c for c in cands if c[1] == key and self._goal_key(c[2]) not in done]
            for score, _, goal, gain in mine[:cfg.max_plans_per_cluster]:
                if best is not None and (more <= 0 or score <= best[0] or time.monotonic() - began > cfg.decide_s):
                    break  # the score is of the shortest way there could be: none of the rest can be better
                same = tuple(round(v, 6) for v in goal)
                if same not in planned:
                    far = self._way_m(rear, goal, self._field_here)
                    if far > budget_left_m:  # the shortest there is: no plan to be made for it
                        tried.setdefault(key, []).append("over_budget")
                        self.budget_limited.add(key)
                        done.add(self._goal_key(goal))
                        continue
                    if plans >= most or tried.get(key, []).count("timeout") >= cfg.slow_plans:
                        break
                    plans += 1
                    planned[same] = self._plan(rear, goal, grid, cfg.plan_deadline_s * max(1.0, far / cfg.plan_far_m))
                done.add(self._goal_key(goal))  # the next decision goes on with the candidates after it (P2-1)
                plan = planned[same]
                if plan.success and (plan.length_m < cfg.min_leg_m or len(plan.poses) < 2):
                    tried.setdefault(key, []).append("zero_length")  # a stand-in-place answer is no leg
                    continue
                if plan.success and self._driven_length_m(plan) > budget_left_m:
                    tried.setdefault(key, []).append("over_budget")
                    self.budget_limited.add(key)
                    continue
                tried.setdefault(key, []).append(plan.status)
                if plan.success:
                    self.slow.discard(key)
                elif plan.status in ("timeout", "expansion_limit"):  # neither says that there is none
                    self.slow.add(key)
                if plan.success:
                    more -= best is not None
                    worth = gain / (self._cost_m(rear, goal, self._driven_length_m(plan)) + cfg.look_cost_m)
                    if best is None or worth > best[0]:
                        best = worth, key, goal, gain, plan
            if len(done - {RING}) < cfg.stand_plans * (1 if self.trail else 3) and (any(self._goal_key(c[2]) not in done for c in mine) or key not in stood):
                untried_left = True  # (the ring used up: its standing places are the next decision's)
                if all(self._goal_key(c[2]) in done for c in mine):
                    done.add(RING)  # those not worth their way are not planned, and kept it from being so for good (mock 2027-01-02)
            else:
                exhausted.append(key)
        if best is not None:
            score, key, goal, gain, plan = best
            self.no_plan_streak = 0
            # the truck leaves this pose: what was planned from it (failures, legs past the budget) is no longer known
            # from the next one (Codex code round 3)
            self.tried_goals.clear()
            self.no_way_here.clear()
            self.outs = 0
            self.budget_limited.clear()
            self.pending = {"cluster": key, "unknown_before": self.unknown_in_zone(states), "kind": "goto",
                            "goal": tuple(goal), "plan": plan, "way_m": float(plan.length_m), "nearest_m": float(plan.length_m), "vain_m": 0.0}
            self._event("goto", cluster=list(key), goal=list(goal), gain=gain, score=score, length_m=float(plan.length_m),
                        budget_left_m=float(budget_left_m), plans=plans)
            return Decision("goto", plan=self._prefix_leg(plan), cluster=key, note={"gain": gain})
        if plans >= cfg.stand_plans and (out := self._out(states, rear)) is not None:
            return out  # the way in was found, so there is one out
        # nothing planned this time. A cluster with no candidate, or whose every candidate has now been planned
        # without a leg, counts one failure (and starts its candidates over); one with candidates left does not.
        for key in groups:
            if key in aside:
                continue
            if key not in offered:
                self._fail(key, "no_candidate", free_now)
            elif key in exhausted and key not in self.budget_limited:
                self.tried_goals.pop(key, None)
                if self._held_now:
                    # the permit's region (PR-4d) was in these plans: no failure for a cluster it may have cut off
                    # -- the region is gone at the next decision (Codex PR-4d r1 P2-6)
                    continue
                self.no_way_here.add(key)
                self._fail(key, "plan_failed", free_now)
        limited = self.budget_limited & set(groups)
        if limited and not untried_left and not self._held_now:
            # (a detour round the permit's region past the budget does not end the exploring: the next decision,
            # without it, plans again -- Codex PR-4d r2 P2-5)
            # every candidate tried, and the only legs found went past the budget: the budget ends the exploring
            self._event("budget", left_m=float(budget_left_m), clusters=[list(k) for k in limited])
            self._homeward("budget")
            return None
        self._event("no_plan", tried={str(k): v for k, v in tried.items()}, untried_left=untried_left,
                    streak=self.no_plan_streak)
        if not untried_left:
            self.no_plan_streak += 1
            if self.no_plan_streak >= cfg.abort_after:  # home by the way it came at the least, not left where it stands
                for key in groups:
                    if key not in self.parked:
                        self.parked[key], self.parked_why[key] = free_now, self._no_way(key)
                self._homeward("no_way")
                return None
        return Decision("wait", note={"tried": len(tried), "untried_left": untried_left})

    def _out(self, states: np.ndarray, rear: tuple) -> Decision | None:
        """Back along the way it came, out of a stand no way is found from; None with none to go or gone often enough."""
        if self.outs >= self.cfg.outs:
            return None
        if (back := self._retreat(states, rear, self.cfg.out_m * (self.outs + 1))) is None:
            return None
        self.outs += 1
        self.no_way_here.clear()
        self.tried_goals.clear()
        self.budget_limited.clear()
        self.pending = {"kind": "goto", "retreat": True, "at": 0, **self._retreat_way}
        self._event("out", n=self.outs, length_m=float(back.length_m))
        return Decision("goto", plan=back, note={"out": self.outs})

    def _return(self, states: np.ndarray, rear: tuple) -> Decision:
        grid = self.planning_grid(states)
        h = self.home
        if (math.hypot(rear[0] - h[0], rear[1] - h[1]) <= self.cfg.home_tol_m
                and abs(math.remainder(rear[2] - h[2], 2 * math.pi)) <= self.cfg.home_tol_rad):
            # at the start T within the tolerance: the operator aligns on the T and presses survey_end (6.3)
            self.end = self.result
            self._event("home", end=self.end)
            return Decision("done", end=self.end)
        if self.return_held or self.return_tries >= self.cfg.return_attempts:
            other = self._other(states, rear)
            if other is not None:
                return other
        if self.return_tries >= self.cfg.return_attempts and self._held_now and self._held_refund:
            self._held_refund = False  # with the permit's region in the way: once more without it (dropped by a wait)
            return Decision("wait", note={"return_try": self.return_tries})
        if self.return_tries >= self.cfg.return_attempts:
            self.end = "return_failed"
            self._event("return_failed", result=self.result)
            return Decision("done", end=self.end)
        self.return_tries += 1
        for goal in ((h[0], h[1], h[2]),):
            plan = self._no_longer(self._plan(rear, goal, grid, self.cfg.return_deadline_s), rear, grid, "return")
            if plan.success:
                if plan.length_m <= self.return_least_m - NEARER_HOME_M:
                    if math.isfinite(self.return_least_m):
                        self.return_tries, self.others = 1, []
                    self.return_least_m = float(plan.length_m)
                self.pending = {"kind": "return", "left_m": float(plan.length_m), "plan": plan}
                self._event("return", length_m=float(plan.length_m), try_=self.return_tries)
                return Decision("return", plan=self._prefix_leg(plan))
        self._event("return_plan_failed", try_=self.return_tries, status=plan.status)
        if self._held_now and self._held_refund:
            # the permit's region failed this plan: no attempt, once per region (Codex PR-4d r2 P2-4) -- the region is
            # dropped and the next decision plans without it
            self.return_tries -= 1
            self._held_refund = False
            return Decision("wait", note={"return_try": self.return_tries})
        back = self._retreat(states, rear, self.cfg.return_retreat_m * 2 ** min(12, max(0, self.return_retreats + 1 - self.cfg.return_retreats)))
        if back is not None:
            self.return_retreats += 1
            self.return_tries -= 1  # the plan from the retreat's end is this attempt's
            self.return_cut_m = math.inf  # the way home is longer from there
            self.pending = {"kind": "return", "retreat": True, "at": 0, **self._retreat_way}
            self._event("return_retreat", n=self.return_retreats, length_m=float(back.length_m))
            return Decision("return", plan=back)
        return Decision("wait", note={"return_try": self.return_tries})

    def _other(self, states: np.ndarray, rear: tuple) -> Decision | None:
        """Another movement from where a way home was held: a short arc the outline fits along on the map, those made
        least so far first, then the other gear and the longer ones, straight, then turned either way. What the LiDAR never saw is in the way only while
        one without it is left (the permit judges the leg on live scans, as any). None with none left to try."""
        if len(self.others) >= self.cfg.others:
            return None
        here = [m for (x, y, yaw), m in self.others if math.hypot(x - rear[0], y - rear[1]) <= 0.1
                and abs(math.remainder(yaw - rear[2], 2 * math.pi)) <= 0.09]
        first, used = -self.return_held or -1, [m for _, m in self.others]
        ways = [(gear, turn, length) for length in self.cfg.other_m for gear in (first, -first) for turn in (0, 1, -1)]
        ways.sort(key=used.count)  # those made least so far first: not ever farther the same way
        occupied = OccupancyGrid(self.map.x0, self.map.y0, self.cfg.resolution_m,
                                 (states == OCCUPIED) | self.map.soft | self.map.beyond)
        for grid in (self.planning_grid(states), occupied):
            checker = make_checker(self._held_now, self.footprint, self.search_bounds(rear), grid)
            for gear, turn, length in ways:
                if (gear, turn, length) in here:
                    continue
                k, n = turn * self.planner.curvature_limit_inv_m, max(1, math.ceil(length / 0.04))
                along = gear * np.linspace(0.0, length, n + 1)
                mid = k * along / 2
                chord = along * np.sinc(mid / math.pi)
                poses = np.column_stack((rear[0] + chord * np.cos(rear[2] + mid),
                                         rear[1] + chord * np.sin(rear[2] + mid), rear[2] + 2 * mid))
                if not all(checker.free(tuple(q), 0.0) for q in poses[1:]):
                    continue
                self.others.append((tuple(rear), (gear, turn, length)))
                self.pending = {"kind": "return", "other": True, "gear": gear}
                self._event("return_other", gear=gear, turn=turn, length_m=length, n=len(self.others))
                return Decision("return", plan=PlanResult(True, "other", poses, np.full(n + 1, gear, np.int8),
                                                          np.full(n + 1, k), length, 0))
        return None

    def _retreat(self, states: np.ndarray, rear: tuple, most_m: float) -> PlanResult | None:
        """The way just driven, backwards, from ``rear``: up to ``most_m`` of it, as far as the outline keeps
        off what the map holds occupied (a cell not seen is no obstacle here: the truck came through it, and the permit
        judges the leg on live scans) and off the permit's region. None when that is under ``return_retreat_min_m``. In the planner's bounds, as every leg: the permit knows no zone edge."""
        cfg = self.cfg
        if not self.trail:
            return None
        grid = OccupancyGrid(self.map.x0, self.map.y0, cfg.resolution_m, (states == OCCUPIED) | self.map.soft)
        checker = make_checker(self._held_now, self.footprint, self.search_bounds(rear), grid)
        way, gears, total = [tuple(rear)], [], 0.0
        left = [len(self.trail)]  # how much of the trail lies behind each point of the way
        for i in range(len(self.trail) - 1, -1, -1):
            q = self.trail[i]
            p = way[-1]
            step = math.dist(p[:2], q[:2])
            if step < 0.01:
                continue
            if total + step > most_m + 1e-6 or not checker.free(q, 0.0):
                break
            along = (q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2])
            way.append(q)
            left.append(i)
            gears.append(1 if along >= 0.0 else -1)
            total += step
        if total < cfg.return_retreat_min_m:
            self._event("return_no_retreat", clear_m=round(total, 2))
            return None
        self._retreat_way = {"way": way, "gears": gears, "left": left}
        poses = np.asarray(way, float)
        poses[:, 2] = np.unwrap(poses[:, 2])
        gears = np.asarray([gears[0], *gears], np.int8)
        ds = np.r_[0.0, np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1]))] * gears
        # the curvature over about 0.2 m of one gear, not of one step (the odometry's heading resolution)
        kappa, lim = np.zeros(len(poses)), self.planner.curvature_limit_inv_m
        for i in range(1, len(poses)):
            a = b = i
            while a - 1 >= 1 and i - a < 2 and gears[a - 1] == gears[i]:
                a -= 1
            while b + 1 < len(poses) and b - i < 2 and gears[b + 1] == gears[i]:
                b += 1
            kappa[i] = np.clip((poses[b, 2] - poses[a - 1, 2]) / ds[a:b + 1].sum(), -lim, lim)
        kappa[0] = kappa[1]
        return PlanResult(True, "retreat", poses, gears, kappa, total, 0)

    @staticmethod
    def _first_gear(p: dict) -> int:
        """Which way the leg ``pending`` was to start."""
        if p.get("other") or p.get("prefix"):
            return int(p["gear"])
        gears = p["plan"].directions
        return int(gears[0]) if len(gears) else -1

    def report(self, outcome: str, driven_m: float = 0.0) -> None:
        """Close the last drive: ``arrived`` or a stall/permit stop reason (standing scans already observed); ``look``
        is a leg cut short on purpose to look and match (PR-4c) -- neither a cluster's failure nor a return attempt.
        ``driven_m``: how far along the leg's plan the truck came."""
        p, self.pending = self.pending, None
        if p is not None and p["kind"] == "return" and not p.get("retreat") and outcome not in ("look", "paused"):
            # (another movement has arrived nowhere before it moved: 0.2 m from its goal the tracker gives up as there)
            self.return_held = (self._first_gear(p) if driven_m < 0.05 and (p.get("other") or outcome != "arrived") else 0)
        self.cut = self.cut_kind = None
        if outcome == "look" and p is not None and "plan" in p and not p.get("prefix"):
            self.cut, self.cut_kind = self._rest(p["plan"], driven_m), p["kind"]
        if not (outcome == "look" or (p is not None and p.get("prefix") and outcome == "arrived")):
            self._drop_region(f"leg:{outcome}")  # the leg planned round the region ended (PR-4d)
        if p is not None and p.get("other"):
            if outcome == "paused":
                self.others.pop()  # cut by the truck's own state: not tried
            elif driven_m >= 0.05:
                self.return_tries = min(self.return_tries, self.cfg.return_attempts - 1)  # a plan from where it took it
            self._event("return_other_done", outcome=outcome, driven_m=round(float(driven_m), 2))
            return
        if outcome == "paused" and p is not None and not p.get("retreat"):
            # cut by the truck's own state (disarmed, the link, the lease), not by the way: no failure and no attempt;
            # the next decision goes on to the same goal from where it stands
            self._event("paused", kind=p["kind"])
            if p["kind"] == "goto":
                self.resume = {k: p[k] for k in ("cluster", "unknown_before", "goal", "nearest_m", "vain_m") if k in p}  # (held, not no nearer)
            elif p["kind"] == "return":
                self.return_tries = max(0, self.return_tries - 1)
            return
        if p is not None and p.get("retreat"):
            out = p["kind"] == "goto"
            if outcome == "paused" and p["at"] == 0:  # cut by the truck's own state before it drove: not one of its retreats
                self.outs -= out
                self.return_retreats -= not out
            elif not out and p["at"] == 0:
                self.return_tries += 1  # it stands where it stood, whatever the drive says: so many of these, not one for ever
            # however far it got, the next decision looks for a way from there (the retreats are counted)
            self._event("out_done" if out else "return_retreat_done", outcome=outcome)
            return
        if p is not None and p.get("prefix") and outcome == "arrived":
            # the straight backoff driven as its own leg (PR-4d): a step, not the leg -- a goto goes on to its goal
            # (as after a look stop), a return is no attempt; the next decision plans from where the truck stands,
            # backing off again if it stopped short of the clear pose (r2 P2-1, at most HELD_BACKOFFS)
            self._event("backoff_done", kind=p["kind"])
            if p["kind"] == "goto":
                self.resume = {k: p[k] for k in ("cluster", "unknown_before", "goal", "nearest_m", "vain_m") if k in p}  # (held, not no nearer)
            elif p["kind"] == "return":
                self.return_tries = max(0, self.return_tries - 1)
            return
        if outcome == "look" and p is not None and p["kind"] == "return":
            # the standing-look match's stop on the way home (PR-4c): the truck drove part of the return and stopped
            # to look -- a step home, not a failed attempt, as long as the way left is shorter than at the last one;
            # the next decision plans the rest from the matched pose. A stop farther off than the last costs its
            # attempt and is what the next is held to, so a way that swings between two lengths still ends
            self.return_look_stops += 1
            left_m = float(p.get("left_m", math.inf)) - float(driven_m)
            if left_m <= self.return_cut_m - self.cfg.return_look_gain_m:
                self.return_tries = max(0, self.return_tries - 1)
            self.return_cut_m = left_m
            self._event("look_stop", kind="return", stops=self.return_look_stops)
            return
        if p is None or p["kind"] != "goto":
            return
        if outcome == "look":
            self._event("look_stop", kind="goto", cluster=list(p["cluster"]))
            self.resume = {**{k: p[k] for k in ("cluster", "unknown_before", "goal", "way_m", "nearest_m", "vain_m") if k in p}, "leg_m": float(driven_m)}
            return
        free_now = self.free_cells()
        if outcome == "interrupted":
            # the drive stopped short (a tracker failure or replan request away from the goal): not this cluster's
            # failure -- the next decision plans again from where the truck stands (the budgets still bound it)
            self._event("interrupted", cluster=list(p["cluster"]))
            return
        if outcome != "arrived":
            self._fail(p["cluster"], f"drive:{outcome}", free_now)
            return
        uncovered = p["unknown_before"] - self.unknown_in_zone()
        if uncovered < self.cfg.min_gain_cells:
            self._fail(p["cluster"], f"little_gain:{uncovered}", free_now)

    # -- helpers --------------------------------------------------------------------------------------------------
    @staticmethod
    def _rest(plan: PlanResult, driven_m: float) -> PlanResult | None:
        """``plan`` from ``driven_m`` along it on; None when under two points of it are left."""
        poses = np.asarray(plan.poses, float)
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(poses[:, :2], axis=0).T))]
        i = int(np.searchsorted(s, float(driven_m)))
        if i > len(poses) - 2:
            return None
        gears, kappa = np.array(plan.directions[i:]), np.array(plan.curvatures_inv_m[i:])
        gears[0], kappa[0] = gears[1], kappa[1]  # sample zero repeats the first segment's
        return replace(plan, status="rest", poses=poses[i:], directions=gears, curvatures_inv_m=kappa,
                       length_m=float(s[-1] - s[i]), start_backoff=None)

    def _no_longer(self, plan: PlanResult, rear: tuple, grid: OccupancyGrid, kind: str) -> PlanResult:
        """The plan made after a look stop, or the rest of the leg that stop cut when the plan is much longer (or none) and the rest is
        still free: the search finds a way, not the shortest (demonstration mock 2026-12-23: from 3.3 m before its goal
        an 8.7 m way turned back; the truck went to and fro over the same 1 m for 7 minutes)."""
        rest, self.cut = self.cut, None
        if (rest is None or self.cut_kind != kind or (plan.success and plan.length_m <= REST_TIMES * rest.length_m + REST_SLACK_M)
                or math.dist(rest.poses[0][:2], rear[:2]) > REST_OFF_M
                or abs(math.remainder(float(rest.poses[0][2]) - rear[2], 2 * math.pi)) > REST_OFF_RAD):
            return plan
        checker = make_checker(self._held_now, self.footprint, self.search_bounds(rear), grid)
        # half the clearance: the plan had all of it, and the match moves the map's cells a few cm
        if not all(checker.free(tuple(q), 0.5 * self.planner.clearance_m) for q in rest.poses):
            return plan
        self._event("rest_kept", left_m=round(rest.length_m, 2), plan_m=round(float(plan.length_m), 2), status=plan.status)
        return rest

    def _bounds_for(self, inset: float) -> Bounds:
        """The zone inset by ``inset``; past the base inset (the odometry guard) grown back to hold the home pose's
        outline plus the clearance and a step, never past the base inset's bounds -- a side the guard pulls in comes
        back no further than it started (Codex PR-4b r1 P2-3: clipped to the zone, the grown home made a side wider
        than before the guard)."""
        z, i0 = self.map.zone, self.cfg.zone_inset_m
        out = _outline(self.home, self.footprint, self.planner.clearance_m + self.planner.primitive_length_m)

        def with_home(b: Bounds, lim) -> Bounds:
            return Bounds(max(lim[0], min(b.x_min_m, float(out[:, 0].min()))),
                          min(lim[1], max(b.x_max_m, float(out[:, 0].max()))),
                          max(lim[2], min(b.y_min_m, float(out[:, 1].min()))),
                          min(lim[3], max(b.y_max_m, float(out[:, 1].max()))))

        def inset_by(i: float) -> Bounds:
            # an inset past half the zone's width leaves a 2 cm strip on its centre line, not inverted bounds (a
            # ValueError that ended the run before its return, Codex PR-4b r3 P2): the home outline then widens it
            ix, iy = min(i, (z[1] - z[0]) / 2 - 0.01), min(i, (z[3] - z[2]) / 2 - 0.01)
            return Bounds(z[0] + ix, z[1] - ix, z[2] + iy, z[3] - iy)

        base = inset_by(i0)
        if self.cfg.home_in_bounds:
            base = with_home(base, z)  # the start T stays a goal however near the zone's edge it stands
        if inset <= i0:
            return base
        return with_home(inset_by(inset), (base.x_min_m, base.x_max_m, base.y_min_m, base.y_max_m))

    def _grow_inset(self, driven_m: float) -> None:
        cfg = self.cfg
        top = max(cfg.zone_inset_m, cfg.zone_inset_max_m)
        inset = min(top, cfg.zone_inset_m + max(0.0, cfg.zone_inset_per_m) * max(0.0, float(driven_m)))
        if inset >= self.inset + 0.05 or (inset == top and self.inset < top):  # in 5 cm steps (one event each)
            self.inset = inset
            self.bounds = self._bounds_for(inset)
            self._event("inset", inset_m=round(inset, 3), driven_m=round(float(driven_m), 2))

    def search_bounds(self, rear: tuple) -> Bounds:
        """The planning bounds grown to hold the truck where it stands, never past the zone: a leg that ended a little
        outside the inset (tracking error) must not leave every plan an invalid start -- nor a start whose first steps
        all fail, the planner sweeping each step with the clearance plus half a step (one step's length of room)."""
        out = _outline(rear, self.footprint, self.planner.clearance_m + self.planner.primitive_length_m)
        b, z = self.bounds, self.map.zone
        return Bounds(max(z[0], min(b.x_min_m, float(out[:, 0].min()))), min(z[1], max(b.x_max_m, float(out[:, 0].max()))),
                      max(z[2], min(b.y_min_m, float(out[:, 1].min()))), min(z[3], max(b.y_max_m, float(out[:, 1].max()))))

    def room_checker(self, rear: tuple):
        """``free(pose, margin)``: the footprint at ``pose`` keeps the planner's clearance plus ``margin`` from every
        cell not known free, in the bounds a plan from ``rear`` has (one grid, the map as it is now). A look stop
        (PR-4c) is taken only where it holds -- a stop in a tight pass, its pose then corrected by the match, left the
        next plan an invalid start (CPU crate run, 2026-12-13)."""
        checker = make_checker((), self.footprint, self.search_bounds(rear), self.planning_grid())
        clearance = self.planner.clearance_m
        return lambda pose, margin: checker.free(tuple(pose), clearance + margin)

    def _plan(self, rear: tuple, goal: tuple, grid: OccupancyGrid, deadline_s: float | None = None,
              planner: PlannerConfig | None = None) -> PlanResult:
        limit = self.cfg.plan_deadline_s if deadline_s is None else deadline_s
        config = planner or self.planner
        if self.again and self.mode == "explore" and planner is None:
            limit, config = 2 * limit, replace(config, max_expansions=2 * config.max_expansions)
        bounds = self.search_bounds(rear)

        held = list(self._held_now)
        if held:
            # the region's small rectangles round the truck make the search work harder: twice the time (Isaac crate
            # odom 2026-12-13: the return with them timed out at 10 s)
            limit *= HELD_DEADLINE_FACTOR
        start = Pose2D(*rear)

        def plan_from(start_: Pose2D) -> PlanResult:
            return plan_hybrid_astar(start_, Pose2D(*goal), held, self.footprint, bounds, config, occupancy=grid,
                                     deadline=time.monotonic() + limit)

        direct = plan_from(start)
        if (direct.status != "invalid_start" or not held or self.cfg.held_backoff_m <= 0.0
                or self.held_backoffs >= HELD_BACKOFFS or not make_checker((), self.footprint, bounds, grid).free(rear, config.clearance_m)):
            # (a start the map alone already refuses is not the region's doing: no backoff for it, r1 P2-4)
            return direct
        # the permit's region (PR-4d) leaves the start inside the clearance: a straight away from it first, then the
        # plan from its end (real 8.1 #919's rule backs off what is ahead of the forks; here the region may be beside
        # the truck, behind or ahead -- Isaac crate match 2026-12-13: the crate's corner by the rear wheel, no clear
        # straight back)
        out = self._straight_escape(start, direct, plan_from, held, bounds, grid, config.clearance_m)
        rec = getattr(out, "start_backoff", None) or {}
        self._event("start_backoff", status=rec.get("status"), length_m=rec.get("length_m"),
                    direction=rec.get("direction"), tried=rec.get("tried"), plan=out.status)
        return out

    def _straight_escape(self, start: Pose2D, direct: PlanResult, plan_from, held, bounds, grid,
                         clearance_m: float) -> PlanResult:
        """The straight a start the region refuses leaves along: ahead or back, the side away from the region's nearest
        rectangles first, then the other. In each, the first distance (1 cm steps, up to ``held_backoff_m``) whose pose
        keeps the full clearance from the region and the explorer's map, the straight to it touching neither (outline
        alone), searched PREFIX_PAST_M beyond so the leg can be driven past the tracker's tolerance; the escape is that
        distance plus 3 cm within its clear run (return_start_backoff's rule), the plan from its end the rest.
        ``direct`` with the record when no side works."""
        step, pad, limit = RETURN_START_BACKOFF_STEP_M, RETURN_START_BACKOFF_PAD_M, float(self.cfg.held_backoff_m)
        reach = limit + pad + PREFIX_PAST_M
        x, y, yaw = start.x_m, start.y_m, start.yaw_rad
        c, s_ = math.cos(yaw), math.sin(yaw)
        near = sorted(held, key=lambda r: math.hypot(r.x_m - x, r.y_m - y))[:4]
        # along the truck from the rear axle: the outline's middle is ahead of it, so the region's side is judged from
        # there
        mid = 0.5 * (self.footprint.front_m - self.footprint.rear_m)
        ahead = sum((r.x_m - x) * c + (r.y_m - y) * s_ - mid for r in near) / max(1, len(near))
        checker = make_checker(held, self.footprint, bounds, grid)
        record = {"start": [x, y, yaw], "limit_m": limit, "tried": []}
        for sign in ((-1, 1) if ahead >= 0.0 else (1, -1)):
            advice = last = None
            # the straight swept in 1 cm samples, each outline grown by the half step it moves to the next (the
            # conservative sweep of collision_free_path at this spacing: a region 1 cm off the side still lets it go)
            swept = checker.free((x, y, yaw), 0.0)
            for k in range(1, int(math.floor(reach / step + 1e-9)) + 1):
                d = round(k * step, 6)
                end = (x + sign * d * c, y + sign * d * s_, yaw)
                mid_ = (x + sign * (d - 0.5 * step) * c, y + sign * (d - 0.5 * step) * s_, yaw)
                swept = swept and checker.free(mid_, 0.5 * step) and checker.free(end, 0.0)
                if not swept:
                    break
                clear = checker.free(end, clearance_m)
                if clear:
                    advice = d if advice is None else advice
                    last = d
                elif advice is not None:
                    break
            if advice is None or advice > limit:
                record["tried"].append({"direction": sign, "status": "no_advice"})
                continue
            need = round(min(advice + pad, last), 6)
            rest = plan_from(Pose2D(x + sign * need * c, y + sign * need * s_, yaw))
            if not rest.success:
                record["tried"].append({"direction": sign, "status": f"search_{rest.status}", "advice_m": advice})
                continue
            return replace(rest, start_backoff={**record, "status": "prefix", "direction": sign, "advice_m": advice,
                                                "last_m": last, "length_m": need})
        return replace(direct, start_backoff={**record, "status": "unmet"})

    @staticmethod
    def _prefix_length_m(rec: dict) -> float:
        """The straight a backoff leg drives: past the tracker's arrival tolerance (10 cm) within its clear run, so the
        leg ends where the backoff was checked, not on its first tick standing (Codex PR-4d r3 P2-1)."""
        need, last = float(rec["length_m"]), rec.get("last_m")
        return need if last is None else max(need, min(float(last), need + PREFIX_PAST_M))

    def _driven_length_m(self, plan: PlanResult) -> float:
        """What ``plan`` takes of the path budget: its length, and a backoff's straight before it (2026-12-17)."""
        rec = getattr(plan, "start_backoff", None) or {}
        return float(plan.length_m) + (self._prefix_length_m(rec) if rec.get("status") == "prefix" else 0.0)

    def _prefix_leg(self, plan: PlanResult) -> PlanResult:
        """A plan that starts with the region's straight backoff (PR-4d) is driven in two legs: the straight first,
        alone -- joined, a rest that also starts in reverse is one gear segment with it and the tracker steers before
        the straight ends (Codex PR-4d r1 P2-5) -- then the next decision plans on from its end."""
        rec = getattr(plan, "start_backoff", None) or {}
        if rec.get("status") != "prefix" or self.pending is None:
            return plan
        need = float(rec["length_m"])
        length = self._prefix_length_m(rec)  # the probe still calls a leg that fell short of ``need`` no arrival
        self.pending["prefix_need_m"] = need
        sign = int(rec.get("direction", -1))
        sx, sy, syaw = (float(v) for v in rec["start"])
        n = max(1, int(math.ceil(length / 0.04)))
        f = np.linspace(0.0, 1.0, n + 1)
        poses = np.column_stack((sx + sign * f * length * math.cos(syaw), sy + sign * f * length * math.sin(syaw),
                                 np.full(n + 1, syaw)))
        self.pending["prefix"], self.pending["gear"] = True, sign
        self.held_backoffs += 1
        self._event("backoff_leg", kind=self.pending["kind"], length_m=length, need_m=need, n=self.held_backoffs)
        return replace(plan, poses=poses, directions=np.full(n + 1, sign, dtype=np.int8),
                       curvatures_inv_m=np.zeros(n + 1), length_m=length)

    def _goal_key(self, goal: tuple) -> tuple:
        return (round(goal[0], 2), round(goal[1], 2), round(math.remainder(goal[2], 2 * math.pi), 2))

    def _fail(self, key: tuple, why: str, free_now: int) -> None:
        self.failures[key] = self.failures.get(key, 0) + 1
        self._event("cluster_failed", cluster=list(key), why=why, count=self.failures[key])
        if self.failures[key] >= self.cfg.fail_limit:
            self.parked[key] = free_now
            self.parked_why[key] = "looked" if why.startswith("little_gain") else self._no_way(key)
            self._event("parked", cluster=list(key))

    def _event(self, name: str, **kw) -> None:
        self.events.append({"event": name, **kw})

    def summary(self) -> dict:
        states = self.map.states()
        zone = self.map.in_zone
        return {"end": self.end, "ended_by": self.ended_by, "scans": self.map.scans, "zone_cells": int(zone.sum()),
                "zone_known": int(((states != UNKNOWN) & zone).sum()),
                "left": self.left(), "parked": [list(k) for k in self.parked], "events": len(self.events), "inset_m": round(self.inset, 3)}


__all__ = ["from_site", "to_site", "Decision", "ExploreConfig", "ExploreMap", "Explorer", "FREE", "OCCUPIED", "UNKNOWN", "frontier_clusters"]
