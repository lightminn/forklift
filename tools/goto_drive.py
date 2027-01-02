#!/usr/bin/env python3
"""The goto client: drive the empty truck to a spot clicked on the survey map (docs/plans/2026-12-22-drive-to-spot.md
D1-D5). A child of the teleop bridge (``--drive-map``), on its websocket like the page, known by the token the bridge
gave it (``FORKLIFT_GOTO_TOKEN``, never on the command line).

No new planner and no new tracker: ``plan_hybrid_astar`` plans on the map (walls, unknown and outside the zone
blocked), tools/survey_tour.py's ``TourDriver`` follows the legs, through the ordinary teleop path and the bridge's
permit (strict while this client holds the lease).

- **Where the truck is** (D1, D2, D8): standing scans matched against the map's wall points (a frozen reference); the
  first from the survey's seeds, every later one from the belief -- the last accepted match carried by the rear
  encoders' pose (``odom_wheel``). A look every ``--look-m`` of path or ``--look-deg`` of turn, and before the
  ``LOST_M`` budget without an accepted look runs out; three refused looks in a row, or the budget spent, hand the
  truck back to the operator where it stands.
- **The goal** (D4): the page's click snapped (``goto.snap_goal``) while the truck stands, sent back with the path; the
  bridge lets the page hand the truck over only for that snap (a far move pressed twice).
- **Steering** (D3): the wheel curvature the tracker wants turned into a motor angle by the steering table
  (``steer_link.ClientSteer``), sent as the teleop curvature ratio of that angle on the vehicle's steering map.
- **The end**: within 0.10 m / 6 deg of the goal on the belief after an accepted look (0.15 m / 8 deg is the promise),
  the truck stands, PAUSED, the lease goes back; the status says arrived / failed and why.
"""

from __future__ import annotations

import argparse
import asyncio
import collections
import contextlib
import dataclasses
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))

from forklift_core.plant.steer_push import SteerPush  # noqa: E402
from forklift_core.survey.link_drive import (  # noqa: E402
    GOTO_CURVATURE_OFF_INV_M, GOTO_SETTLE_RAD, SteerSettle, applied_through, motor_command, rolling, turn_cap_mps)
from forklift_core.survey.live_fix import FAR, MISSES  # noqa: E402

TOKEN_ENV = "FORKLIFT_GOTO_TOKEN"
ARRIVE_BELIEF_M, ARRIVE_BELIEF_RAD = 0.10, math.radians(6.0)  # PR-A: stop inside these for the 0.15 m / 8 deg promise
PROMISE_M, PROMISE_RAD = 0.15, math.radians(8.0)  # the promise itself: a truck held short inside it has arrived, warned
LOST_M = 5.0  # no accepted look over this much path hands the truck back: two legs of --look-m (plan D1: 3.0)
LOOK_STAND_S = 0.5  # standing this long (three new states) before a look's scans count
STATUS_EVERY_S = 0.5
STATE_LOST_S = 10.0  # Codex BC r2 P2-6: no new state this long ends the goal (the tour driver's own stale limit)
STATE_STALE_S = 0.25  # Codex BC r1 P1-6: no new state this long -- zero, never the last command on a fresh tick
LOOK_RANGE_M = 14.0  # a wide room's walls: at 8 m the looks of 2026-12-22 were refused for want of points
LOOK_AGREE_M = 0.06  # the matcher's near starts agree this well (lead 2026-12-22; at 14 m 3 cm apart was refused)
FREE_SAVES_M, FREE_BUDGET_S = 0.5, 2.0  # a way without the heading asked is told when this much shorter
CUSP_RELEASE_S = 1.0  # standing at a gear change its tracker would not take: the next leg begins (goto_2355: 3.3 s)
GOAL_TOLERANCE_M = 0.03  # a leg drives on until this near its end (at 0.10 the truck stood 4-9 cm short, 2026-12-23)
BEST_AFTER = 3  # refused so often in a row, the page shows the best place so far for the operator to take
LOOK_TRIES = 3  # looks from one stand before it counts as refused
# with no goal, a match this often: while the operator drives, and while the truck stands (it may be carried)
HAND_MOVING_S, HAND_STANDING_S = 1.0, 2.0
AGAIN_S = {"accepted": 1.0, "left": 0.0}  # from one look to the next with no place known, 2 s else; "left": it moved, and was not looked for to the end
DOUBT_S = 5.0  # between the looks for a truck that may not be where it is drawn
# rolled this far since its last standing look by anyone but a goal (the operator's hands, the pallet round's program,
# whoever holds the lease), the truck is looked for again where it next stands: the next goal plans from a place seen
ROLLED_M = 1.0
HAND_M = 0.05  # wheel path with the truck disarmed that says somebody pushed it: more than a stop's last roll
# the place the wheels carried is kept without an accepted match when this much of the look lies on the walls there: the
# truck's room had 0.87-0.91 at the truth and 0.61-0.66 at the places beside it (2026-12-22). In 120 mock rooms changed since their map, asked
# from as far off as the encoders may be, 3 of 930 such looks with 0.7 and more were 10 cm or 2 deg out, by 12 cm at the most; of the 519
# ``degenerate`` ones with less 11 were, by 63 cm (docs/plans/2027-01-02-rooms-changed-since-their-map.md)
KEPT_SHARE = 0.7
ELSEWHERE_M, ELSEWHERE_RAD = 1.0, math.radians(45.0)  # no encoders are this far out since the last look: another end of a room that looks alike
WRONG_ALL_ALONG = 1.5  # but that other end has this many times the look on its walls: the place it set out from was the wrong end
UNSURE = ("degenerate", "wide_cycle", "not_converged", "not_unique")  # refused for how the match settled, not for what lies on the walls
# This little driven since a look or a scan held it, the encoders are out by less than such a match may be: with this much of the look on the walls
# within LOW_SHIFT_M of where they came to, and no place better, the truck is there, however the match failed to settle (company scenarios
# 2027-01-02: three runs stood at the right place for five minutes with 0.60 to 0.89 of it, until a person was called)
DROVE_LITTLE_M, LITTLE_SHARE, LITTLE_RAD = 4.0, 0.55, math.radians(2.0)
# and with this much of it, where the encoders carried it to and the scans hold it every way: a room that changed since its map
# was made, or its raised seats met on another step. 0.44 to 0.59 at the truth over 200 looks of 2026-12-30, refused for minutes;
# from places as far off as the encoders may be, no look was taken elsewhere (docs/plans/2026-12-30-place-with-less-in-view.md)
LOW_SHARE = 0.4
LOW_RIVAL = 0.75  # ... unless another place of the whole map the encoders may have come to holds this much of what is held here
LOW_SHIFT_M, LOW_NEAR_M = 0.10, 8.0  # farther from the encoders' place only where what is seen within 8 m fits the walls as a look has to: 0.8 to 1.0 of it
# did in the looks whose far side alone had changed (2026-12-30), 0.45 where three walls had (Codex q106: 22 cm off, and an arrival said there)
LEG_FAILS_MAX = 3  # Codex BC r1 P2-16: this many legs in a row ending without progress -- give the truck back
NEAR_END_M = 1.0  # so near the end of a narrow way the wheels' place is driven on with, however long ago the map was last seen
SEEN_EVERY_M = 0.3  # the places the map was matched at are kept this far apart, the way back to one of them out of a trailer
GOAL_STANDS_MAX = 3  # this many stands at the goal that the look then puts outside the promise -- give it back too


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], 2 * math.pi))


def invert(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def wheel_of(s):
    """The state's rear-encoder pose (x, y, yaw, restarts, driven_m), or None."""
    w = (s or {}).get("odom_wheel")
    if not isinstance(w, dict) or w.get("x_m") is None:
        return None
    return float(w["x_m"]), float(w["y_m"]), float(w["yaw_rad"]), w.get("restarts"), float(w.get("driven_m") or 0.0)


def stood_still(w0, w1) -> bool:
    """Whether the truck stood from ``w0`` to ``w1`` (``wheel_of``): its path too, not the ends alone -- another program
    may hold the lease and drive it out and back (Codex loc r1 P2-5)."""
    return (w0 is not None and w1 is not None and w1[3] == w0[3] and w1[4] - w0[4] <= 0.02
            and math.hypot(w1[0] - w0[0], w1[1] - w0[1]) <= 0.02 and abs(math.remainder(w1[2] - w0[2], math.tau)) <= 0.01)


STAND_SEEN_S = 0.5  # a stand no new state told of for this long is begun anew
STAND_M, STAND_RAD = 0.003, 0.002  # wheels turned further than this from one state to the next: another stand's scans
SCAN_OLD_S = 1.0  # a stand's scan older than this beside the newest state: the LiDAR was away since, new ones are waited for
STAND_COUNTS_S = 0.3  # no speed told yet: the wheels' counts the same for this long is a truck that stands
HOLD_DISARMED_S = 300.0  # as the tour driver's rearm_wait_s
WHEELS_WAIT_S = 45.0  # of it, while the board is heard and says itself that a wheel is not read: no link to wait for
FIX_ACK_S = 10.0  # a look's fix the bridge has not taken for this long ends the goal
# the leg ends that mean "could not get closer": held by the permit, its plan driven to the end, or its nearest to the
# goal passed -- never a device or control loss (steer_timeout, feedback_missing, disarmed, left_teleop, ...),
# which a short arrival would hide (Codex E r4 P2-4)
SHORT_ENDS = ("stalled", "arrived", "at_goal")


class StandBy:
    """A limit on coming to a stand. While the truck is disarmed in TELEOP there is no command to stop from, and with the
    link lost nothing says whether it stands: that time is not of the limit, up to ``HOLD_DISARMED_S`` (``WHEELS_WAIT_S`` where
    a wheel's encoder is what is missing: without it no way is driven either, and the goal ends for it to be said)."""

    def __init__(self, limit_s: float) -> None:
        self.last = time.monotonic()
        self.by = self.last + limit_s
        self.never, self.wheels_s = self.by + HOLD_DISARMED_S, 0.0

    def left(self, s: dict | None = None) -> bool:
        now = time.monotonic()
        if s is not None and s.get("mode") == "TELEOP" and not s.get("armed", True):
            wheels = ((s.get("parts") or {}).get("mt") or {}).get("wheels") or ()
            self.wheels_s += now - self.last if any(w.get("state") == "missing" for w in wheels) else 0.0
            self.by += now - self.last if self.wheels_s <= WHEELS_WAIT_S else 0.0
        self.last = now
        return now < min(self.by, self.never)


def arrival(pose, target, has_heading: bool, last_leg_end) -> tuple | None:
    """``("arrived", None)`` inside the belief's arrival box; ``("arrived", "short")`` when the last leg could not get
    closer (``SHORT_ENDS``) and the truck already stands inside the promise -- an arrival miss is a warning with the
    distance left, not a failure (plan "refuse little"; ws1 job 30905: three more legs boxed in by the forks' unseen
    band ended a truck 0.13 m off as "failed"); else None. ``pose`` must be a freshly accepted standing look's."""
    if pose is None:
        return None
    d = math.hypot(pose[0] - target[0], pose[1] - target[1])
    dyaw = abs(math.remainder(pose[2] - target[2], 2 * math.pi)) if has_heading else 0.0
    if d <= ARRIVE_BELIEF_M and dyaw <= ARRIVE_BELIEF_RAD:
        return "arrived", None
    if last_leg_end in SHORT_ENDS and d <= PROMISE_M and dyaw <= PROMISE_RAD:
        return "arrived", "short"
    return None


REVERSE_AVOID_PENALTY = 8.0  # the planner's reverse cost once backing was refused on unseen cells (vs 1.3)


BLOCKED_LEGS_MAX = 6  # this many legs of one goal the permit held to a stand: the truck is given back (30 s each)
BLOCKED_LIMIT_MPS = 0.05  # a permit under this in the way a leg drives does not start the truck (the bridge asks at 0.051)

SHORTS_ANEW_M = 0.3  # a planned leg that got this far: the short moves may be made again, but for one held where they were made
WALL_SHORTS = 3  # short moves from one place beside a wall between walls: held there after so many, one farther back, then whoever asked plans anew

# a ``narrow`` goal (docs/plans/2026-12-27-scaled-aisle-trailer.md), kept so far off the map's walls as it says: off a marked pallet, a
# spot's own more, and s for a way, whose search turns on the spot after the usual one gave up
NARROW_PAD_M, NARROW_EXTRA_M, NARROW_PLAN_S = 0.05, 0.01, 60.0
# where that finds an aisle's goal no way: (clearance to the walls, m; round the pallet besides, m), both on the map with its walls' near
# rows gone (``DriveMap.thinned``), 6 cm off the pallet as marked either way. The share of what is left of the time each but the last may
# take. Of 1.98 m a map the truck made left 1.92 (ws1 34211-34223)
NARROW_LESS, NARROW_SHARES = ((0.06, 0.0), (0.04, 0.02)), (0.25, 0.4)
# of what is left of each of those, the usual search's once more where the joins by one curve have none: (share, s at most). A tenth, as elsewhere, was
# 1.5 to 2.7 s, and the way home out of an aisle took it 4 to 5 s on UBAI: not found in 120 s, three times over (mock, 2026-12-31)
NARROW_MORE = 0.5, 10.0
# how near a way held in an aisle counts as driven again (m, rad): its strokes are 6-12 cm, and the usual 15 cm and 10 deg shut every one
# of them out -- four stands of 30 s, until a try without them went ahead first (ws1 34262, 2026-12-27). Each stroke turns the truck
# 4-5 deg: with 2.5 deg the way that goes ahead first was still left out, with 1.5 it is found
NARROW_BAR = 0.03, math.radians(1.5)
BEHIND_AGE_S = 0.3  # s: what was seen behind by then is told with where the wheels are now
BEHIND_KEEP_S, BEHIND_TURN = 5.0, math.radians(3.0)  # a thing seen there and then not: so long it is taken to stand there yet; turned more, it is elsewhere
WALL_NEAR_M = 0.10  # what is seen this near a wall of the map in an aisle is that wall: seen a cell or two off its marks
KNOWN_M = 0.35  # all of what was seen in the way this near what the map has is that: the scans paint a box 0.21-0.29 m out from the map's (mock,
# 43 stands, 2027-01-02); somebody beside it is farther out
HAND_CLEAR_M = 0.08  # the drive's own margin and half a cell, for the move a person is told
# a goal that ``turns`` has its way looked for so much farther off things than every goal first, in turn: the lidar's marks stand 20-25 cm
# before a wall, and a stroke planned nearer is held by the permission to drive (HIL 2027-01-01: 470 s on one spot, a wall 0.5 m behind)
TURNS_EXTRA_M, TURNS_SHARES = (0.15, 0.10, 0.05), (0.25, 0.25, 0.25)
HELD_CUSP_M = 0.10  # a stroke's end the permission to drive lets it no nearer to than this is taken as reached: a cusp's own tolerance
BLOCKED_STALL_S = 5.0  # a leg held that way is planned round after this, not after --stall-s (lead 2026-12-22: 30 s of
# standing looks like a fault, who walks by is gone in 5 s; the lead's value, not a measured one)


def near(a, b) -> bool:
    """Two poses of one stand."""
    return math.dist(a[:2], b[:2]) <= 0.1 and abs(math.remainder(a[2] - b[2], 2 * math.pi)) <= 0.09


def one_stand(a, b, m) -> bool:
    """Two poses held at one place between walls: some cm farther on each time is that place still, turned otherwise it is another."""
    return math.dist(a[:2], b[:2]) <= m and abs(math.remainder(a[2] - b[2], 2 * math.pi)) <= 0.2


def slow_for(permit, command) -> bool:
    """Whether the way driven is let go no faster than turns the wheels, for something near it: told on the page (lead
    2026-12-25: a truck that creeps or stands there says why)."""
    sent, pm = (command or {}).get("sent") or 0.0, permit or {}
    limit = pm.get("limit_mps")
    return bool(sent and pm.get("direction") == (1 if sent > 0 else -1) and pm.get("blocked") == "occupied"
                and limit is not None and limit < BLOCKED_LIMIT_MPS)


# what the permit holds a way for that is there as long as the truck stands and looks from the same place: something in it,
# cells no scan has seen, the grid's edge, too little of it verified. Only what was seen itself may walk off (``may_leave``)
HELD_FOR = ("occupied", "unknown", "edge", "limit", "wheel_held")  # the last: the wheels would not turn that way (real_teleop)
# ... and what is over by itself, or by a person's hand on the console, by what the page is told (goto.js WARNING_TEXT)
WAITS_FOR = {"no_scan": "wait_scans", "no_scan_yet": "wait_scans", "scan_stale": "wait_scans", "scan_period": "wait_scans",
             "sensor_silent": "wait_scans", "no_snapshot": "wait_scans", "layer_pending": "wait_scans", "no_scan_in_grid": "wait_scans",
             "evidence_stale": "wait_scans", "motion_uncovered": "wait_place", "moving_fast": "wait_place", "turning_fast": "wait_place",
             "odometry_invalid": "wait_place", "state_delay_over_budget": "wait_state", "lidar_off": "lidar_off",
             "layer_worker_dead": "layer_dead"}
WAIT_TOLD_S = 1.0  # a wait this long is told, with its seconds


def held_kind(permit, command) -> tuple:
    """(the gear (1 or -1) ``command`` drives in, what ``permit`` holds that way to a stand for), (None, None) unless held.
    By what was sent: a truck told to stand (its steering settling, no new state) is answered for ahead all the same."""
    sent, pm = (command or {}).get("sent") or 0.0, permit or {}
    way, limit = 1 if sent > 0 else -1, pm.get("limit_mps")
    kind = str(pm.get("blocked") or pm.get("reason")).split(":")[0]
    if not sent or limit is None or limit >= BLOCKED_LIMIT_MPS or pm.get("direction") not in (
            (way, None) if kind == "limit" or kind in WAITS_FOR else (way,)):
        return None, None
    return way, kind


def held_way(permit, command) -> int | None:
    """That gear when it is held for what no waiting opens but a person's or a thing's leaving: another way is looked for
    after ``BLOCKED_STALL_S`` (lead 2026-12-25: walls behind and unseen cells too, 30 s before)."""
    way, kind = held_kind(permit, command)
    return way if kind in HELD_FOR else None


def beside_at(permit) -> tuple | None:
    """Where the nearest cell that held the way is, (ahead, to the left) of the rear axle; None: the permit does not say."""
    pm = permit or {}
    if pm.get("blocked") != "occupied" or not pm.get("first_cell_xy_m") or not pm.get("pose"):
        return None
    (x, y, w), (cx, cy) = pm["pose"], pm["first_cell_xy_m"]
    return ((cx - x) * math.cos(w) + (cy - y) * math.sin(w), (cy - y) * math.cos(w) - (cx - x) * math.sin(w))


def may_leave(permit) -> bool:
    """Whether what holds the way was seen there: a wall of the map, unseen cells and the edge do not walk off."""
    pm = permit or {}
    return pm.get("blocked") == "occupied" and not pm.get("map_cells")


def seen_wall(permit, pose, walls) -> bool:
    """Whether what the scans saw in the way is a wall of the map (``walls``: its cells, x and y) a little off its marks, with the
    truck at ``pose`` on the map: 30 s were stood before one, four times over (2026-12-27)."""
    pm = permit or {}
    at, cells = pm.get("pose"), pm.get("cells_xy_m") or ([pm["first_cell_xy_m"]] if pm.get("first_cell_xy_m") else [])
    if pose is None or not at or not cells or not len(walls):
        return False
    import numpy as np

    c, s = math.cos(pose[2] - at[2]), math.sin(pose[2] - at[2])
    return all(np.hypot(walls[:, 0] - pose[0] - (x - at[0]) * c + (y - at[1]) * s,
                        walls[:, 1] - pose[1] - (x - at[0]) * s - (y - at[1]) * c).min() <= WALL_NEAR_M for x, y in cells)


def held_thing(permit) -> dict | None:
    """What was seen in the way of the truck that stands, (ahead, to the left) of its rear axle: the ``cells`` that held it and all of it
    as the scans have it (``region``; ``whole``: not cut short). As seen from the truck: its place on the map is put right while it stands. None: nothing seen."""
    import numpy as np

    from forklift_core.safety.teleop_drive import REGION_RECTS_KEPT

    pm = permit or {}
    at, cells = pm.get("pose"), pm.get("cells_xy_m") or ([pm["first_cell_xy_m"]] if pm.get("first_cell_xy_m") else [])
    if not at or not cells or pm.get("blocked") != "occupied":
        return None
    c, s, rects = math.cos(at[2]), math.sin(at[2]), pm.get("region_xy_m") or []

    def seen(xy):
        d = np.asarray(xy, float).reshape(-1, 2) - at[:2]
        return np.column_stack((d[:, 0] * c + d[:, 1] * s, d[:, 1] * c - d[:, 0] * s))

    return {"cells": seen(cells), "whole": 0 < len(rects) < REGION_RECTS_KEPT,
            "region": seen([*cells, *((x + u, y + v) for x, y, a, b in rects for u in np.linspace(-a / 2, a / 2, math.ceil(a / 0.05) + 1)
                                      for v in np.linspace(-b / 2, b / 2, math.ceil(b / 0.05) + 1))])}


def by_hand(thing: dict, pose, walls, outline, behind_m=None, narrow=False, room=None) -> dict:
    """``held_thing`` for the person called, the truck at ``pose`` on the map: whether it is what the map has (``known``: all of it beside its
    ``walls``), where it is, and the shortest straight move (``back`` no farther than is seen free, ``ahead``) that frees the drive's margin and
    runs into none of it, nor by ``room`` (poses -> whether the map has it) into anything else; ``move`` None: neither does. Between an aisle's walls the scans paint nothing bigger than it is."""
    import numpy as np

    c, s, near = math.cos(pose[2]), math.sin(pose[2]), WALL_NEAR_M if narrow else KNOWN_M
    u, v = thing["region"].T
    spots = np.column_stack((pose[0] + u * c - v * s, pose[1] + u * s + v * c))
    known = thing["whole"] and bool(len(walls)) and all(np.hypot(*(walls - p).T).min() <= near for p in spots)
    v, move = np.abs(v), None
    beside, before = v <= outline.half_width_m + HAND_CLEAR_M, v < outline.half_width_m - (0.0 if narrow else 0.05)
    for m in (way * 0.05 * k for k in range(2, 17) for way in (-1, 1)):
        stand = beside & (u - m >= -outline.rear_m - HAND_CLEAR_M - 0.05) & (u - m <= outline.front_m + HAND_CLEAR_M + 0.05)
        swept = before & (u >= -outline.rear_m + min(m - 0.05, 0.0)) & (u <= outline.front_m + max(m + 0.05, 0.0))
        on = [(pose[0] + c * d, pose[1] + s * d, pose[2]) for d in math.copysign(0.05, m) * np.arange(1, round(abs(m) / 0.05) + 2)]  # 5 cm past it
        if not stand.any() and not swept.any() and (m > 0 or behind_m is None or 0.05 - m <= behind_m) and (room is None or room(on)):
            move = m
            break
    ahead, left = (float(w) for w in thing["cells"].mean(axis=0))
    return {"known": bool(known), "ahead_m": round(ahead, 2), "left_m": round(left, 2),
            "move": None if move is None else "ahead" if move > 0 else "back", "move_m": None if move is None else round(abs(move), 2)}


class Waiting:
    """What the truck stands for that ends by itself, and since when: (its word, s) once it is ``WAIT_TOLD_S`` old."""

    def __init__(self):
        self.word, self.since = None, 0.0

    def told(self, now: float, permit, command) -> tuple:
        word = WAITS_FOR.get(held_kind(permit, command)[1])
        if word != self.word:
            self.word, self.since = word, now
        long = word is not None and now - self.since >= WAIT_TOLD_S
        return (word, round(now - self.since, 1)) if long else (None, None)


class HeldStand:
    """Whether a leg has stood held for ``hold_s`` without a break: the way opening, or the truck moving on however slowly
    under the permit (its encoders, over ``MOVED_M``), begins it again."""

    MOVED_M = 0.01

    def __init__(self, hold_s: float):
        self.hold_s, self._since, self._path = hold_s, None, 0.0

    def over(self, now: float, held: bool, path_m: float) -> bool:
        if not held:
            self._since = None
        elif self._since is None or abs(path_m - self._path) > self.MOVED_M:
            self._since, self._path = now, path_m
        return self._since is not None and now - self._since >= self.hold_s


def blocked_way(events, command) -> int | None:
    """The gear (1 or -1) a stalled leg was held in by something seen in its way, for the next plans to leave out
    (docs/plans/2026-12-22-goto-blocked-way.md: the permit keeps more room than the plan, and the plan came back to the same way);
    None for anything else -- the other way's word (the permit of a cycle is its strictest answer, whichever way), a
    permit that would have let it go, a wait that ends by itself. ``command``: the leg's last (``last_command``)."""
    for e in reversed(events or []):
        if e.get("event") == "stalled":
            return held_way(e.get("permit"), command)
    return None


# the permit's words for scans that do not come, or come too late to judge by (bridge_scan.py, drive_permission.py)
NO_SIGHT = ("scan_stale", "evidence_stale", "no_snapshot", "layer_pending", "no_scan_yet", "no_scan")


def unseen_now(events) -> bool:
    """Whether a stalled leg stood because the scans did not come, not for anything seen."""
    e = next((e for e in reversed(events or []) if e.get("event") == "stalled"), {})
    return str((e.get("permit") or {}).get("reason")).split(":")[-1] in NO_SIGHT


def backing_refused_unseen(events) -> bool:
    """Whether a stalled leg was held reversing into cells the live scan never saw (the strict permit's "unknown"
    behind the truck, no fresh scan evidence there; 2026-12-22 HIL: the final correction planned in reverse,
    refused every time 0.10 m behind the outline, the truck left 0.18-0.24 m off)."""
    for e in reversed(events or []):
        if e.get("event") != "stalled":
            continue
        pm = e.get("permit") or {}  # the permit as it held at the stall itself (Codex E r5 P2-2), not the first block
        # a backing block on cells the survey fallback made OCCUPIED reads as unseen too (plan (a) 2.3, Codex r3 P2-1)
        return pm.get("direction") == -1 and (pm.get("blocked") == "unknown"
                                              or (pm.get("blocked") == "occupied" and bool(pm.get("map_cells"))))
    return False


def keep_here(client, s) -> None:
    """Where the truck is now, kept beside the drive map once a second while it moves: the next session of the same map
    tries it first, so a restart does not ask for the truck back at the survey's start (truck day 2026-12-22)."""
    path, now = getattr(getattr(client, "args", None), "here", None), time.monotonic()
    if getattr(client, "rivals", None) or getattr(client, "disputed", False) or getattr(client, "shown", None) is not None:
        if path is not None and getattr(client, "_here_was", None) is not None:
            client._here_was = None  # kept again once it is settled, moved or not
            with contextlib.suppress(OSError, ValueError):  # and what was kept is no place to begin at (``resume_here``)
                d = json.loads(Path(path).read_text(encoding="utf-8"))
                Path(path).write_text(json.dumps({**d, "wheel": None}), encoding="utf-8")
        return  # one of several places, or not where the operator showed it: the next session is not told a guess
    if path is None or not client.localized or now < getattr(client, "_here_next", 0.0):
        return
    pose, was = client.belief.pose(s), getattr(client, "_here_was", None)
    if pose is None or (was is not None and math.hypot(pose[0] - was[0], pose[1] - was[1]) < 0.01
                        and abs(math.remainder(pose[2] - was[2], 2 * math.pi)) < 0.005):
        return
    client._here_next, client._here_was = now + 1.0, tuple(pose)
    # the last look accepted in full and the path since, where one with less of it on the walls came after: ``look_low`` goes by it
    b, m, full = client.belief, getattr(client, "matcher", None), getattr(client, "low_from", None)
    full = None if full is None or m is None else [list(full[0][0]), b.path_m - full[1]]
    w, told = wheel_of(s), getattr(client, "told", None)  # for one started again on the same console: the wheels since then are added (``resume_here``)
    try:
        tmp = Path(path).with_suffix(".tmp")
        tmp.write_text(json.dumps({"map_id": client.dmap.map_id, "rear": [round(float(v), 4) for v in pose],
                                   "wheel": None if w is None else list(w), "epoch": getattr(getattr(client, "p", None), "epoch", None), "full": full,
                                   "told": None if told is None else b.path_m - told,
                                   "wall": time.time()}), encoding="utf-8")
        tmp.replace(path)
    except OSError as exc:
        client.report["goto"].setdefault("here_error", str(exc))  # the drive goes on


def here_seed(path, map_id) -> list:
    """[("here", rear axle)] of the last session on this map (``keep_here``), or nothing. A file without a map id was
    written by hand for the map in use."""
    try:
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        rear = tuple(float(v) for v in d["rear"])
    except (OSError, ValueError, KeyError, TypeError):
        return []
    good = len(rear) == 3 and all(map(math.isfinite, rear)) and d.get("map_id", map_id) == map_id
    return [("here", rear)] if good else []


def resume_here(client, s) -> bool:
    """A client started again while its console ran (``teleop_bridge.GotoChild``): the place the one before it kept, carried by the
    wheels since, is the belief its first look begins at -- a loaded truck's scans hold there where the whole map is not sure of
    them (``look_low``). Whether there was such a place; False too for another console, or encoders that began anew."""
    path, w = getattr(client.args, "here", None), wheel_of(s)
    try:
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        rear, was = tuple(float(v) for v in d["rear"]), d["wheel"]
        x, y, yaw, driven = (float(was[i]) for i in (0, 1, 2, 4))
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return False
    epoch = getattr(client.p, "epoch", None)
    if (w is None or epoch is None or d.get("epoch") != epoch or d.get("map_id") != client.dmap.map_id or was[3] != w[3] or len(rear) != 3
            or not all(map(math.isfinite, (*rear, x, y, yaw, driven))) or driven > w[4]):
        return False
    b = client.belief
    b.corr, b.restarts, b.fix_driven = compose(rear, invert((x, y, yaw))), w[3], driven
    b._last = (w[3], driven)  # the path since then is what the look allows for, not the whole session's
    b.track(s)
    b.pose(s)
    client.stood_at, client.lost_at = (b.corr, b.restarts), 0.0
    if d.get("full"):
        client.low_from = ((tuple(d["full"][0]), b.restarts), -float(d["full"][1]))  # on this client's path, begun at that place
    client.told = None if d.get("told") is None else -float(d["told"])
    client.report["goto"]["resumed"] = {"rear": [round(v, 4) for v in b.last], "since_m": round(w[4] - driven, 3)}
    return True


def agreed_spot(s) -> dict | None:
    """The spot of a goal the truck was handed over for already (the session's ``snap``): a client started again drives to that one
    and to no other -- a new search from where the truck stands now may find one that nobody agreed to (Codex 2027-01-01 P1)."""
    g = s.get("goto") or {}
    goal, snap = g.get("goal") or {}, g.get("snap") or {}
    handed = goal.get("handed") or (s.get("lease") or {}).get("handoff") == "goto"
    return dict(snap) if handed and snap.get("pose") is not None and snap.get("goal_id") == goal.get("goal_id") else None


def beyond_bound(m, a, b, driven_m: float) -> bool:
    """``a`` further from ``b`` than the matcher lets the encoders be out at ``driven_m``."""
    c, d = m.cfg, max(0.0, float(driven_m) - m.driven_at_accept)
    return (math.dist(a[:2], b[:2]) > min(c.bound_max_m, c.bound_m + c.bound_per_m * d)
            or abs(math.remainder(a[2] - b[2], 2 * math.pi)) > min(c.bound_max_rad, c.bound_rad + c.bound_rad_per_m * d))


def long_stands() -> bool:
    """The switch back to the longer stands before and after a way over the map (docs/plans/2026-12-30-map-ways-stand-less.md),
    to set the two beside each other on the truck: read as each look begins."""
    return (Path.home() / "hwday_looks" / "long_stands").exists()


CRUISE_MPS, LOADED_MPS, SLOW_MPS = 0.30, 0.25, 0.20  # over the map: empty, with a pallet (lead 2026-12-30), between walls near it


def full_bend() -> bool:
    """The switch back to ways planned with all the bend the steering has (``goto.bend_to_spare``), to set the two beside each other."""
    return (Path.home() / "hwday_looks" / "full_bend").exists()


def marked_angle() -> bool:
    """The switch back to a trailer's pallet driven to at the angle it was marked, whatever its walls say (``goto.along_walls``)."""
    return (Path.home() / "hwday_looks" / "marked_angle").exists()


def cruise_mps(goal: dict) -> float:
    """How fast a goal's ways are driven at most. ``~/hwday_looks/slow_map``: all at the 0.20 of before, to set the two beside
    each other on the truck (docs/plans/2026-12-30-map-ways-faster.md)."""
    if strokes(goal) or (Path.home() / "hwday_looks" / "slow_map").exists():
        return SLOW_MPS
    return LOADED_MPS if goal.get("outline") else CRUISE_MPS


class Belief:
    """map <- rear: the last accepted match's pose carried by the rear encoders (plan D1/D2). ``path_m`` sums the
    encoders' path across their restarts (the matcher's budget); a restart since the match leaves no belief."""

    def __init__(self) -> None:
        self.corr = None  # map <- wheel odometry
        self.restarts = None
        self.path_m = 0.0
        self.armed_m = self.hand_m = 0.0  # of it since the last settled place: with the drive armed, and without
        self._last = None  # (restarts, driven_m)
        self.last = None  # the last belief pose given (the seed after an encoder restart)

    def track(self, s) -> None:
        w = wheel_of(s)
        if w is None:
            return
        if self._last is not None and self._last[0] == w[3]:
            step = max(0.0, w[4] - self._last[1])
            self.path_m += step
            if s.get("armed") is True:
                self.armed_m += step
            else:
                self.hand_m += step
        elif self._last is None:
            # first seen: the path the encoders already drove since their start counts too -- a truck nudged by hand
            # before the first look is still within the start seed's budget (HIL, DEGRADE's first wheel turn)
            self.path_m += max(0.0, w[4])
        self._last = (w[3], w[4])

    def set(self, rear_map, s) -> bool:
        w = wheel_of(s)
        if w is None:
            return False
        self.corr, self.restarts = compose(tuple(rear_map), invert(w[:3])), w[3]
        self.fix_driven = w[4]  # the encoders' own path at the look (the bridge's fix, plan (a) 2.4)
        return True

    def pose(self, s):
        w = wheel_of(s)
        if self.corr is None or w is None or w[3] != self.restarts:
            return None
        self.last = compose(self.corr, w[:3])
        return self.last


def as_before() -> bool:
    """The pallet round's switch back to its older ways (pallet_round.py), for the goals here too: read as each begins."""
    return bool(os.environ.get("HWDAY_AS_BEFORE")) or (Path.home() / "hwday_looks" / "as_before").exists()


TIMES_SAID = {"asked": "목표를 받고", "entered": "조종 넘겨받기", "placed": "자리 찾기", "planned": "길 찾기",
              "rolled": "바퀴가 돌 때까지", "stood": "주행", "ended": "도착 확인"}


def goal_times(began: float, marks: dict, ended: float, asked: float | None = None) -> dict:
    """The seconds of each part of a goal, in order, from its ``marks``; ``asked``: when it was first seen. A part it
    did not come to is left out, its time in the next one's."""
    out, was = {} if asked is None else {"asked": round(began - asked, 2)}, began
    for k, at in [*((k, marks[k]) for k in ("entered", "placed", "planned", "rolled", "stood") if k in marks), ("ended", ended)]:
        out[k], was = round(at - was, 2), at
    return out


def pose_gap(a, b) -> float:
    """How far apart two poses are, a radian counted as a metre: which of two places a pose is nearer."""
    return math.hypot(a[0] - b[0], a[1] - b[1]) + abs(math.remainder(a[2] - b[2], 2 * math.pi))


NOT_HERE_M = 1.0  # a place this near one the operator ruled out is that one


LIVE_OFF = "goto_live_fix_off"  # this file beside the drive map: the next goals stand to look, as --no-live-fix


def live_wanted(args) -> bool:
    """Whether a goal is corrected on its way, read as it begins: switched without starting the console again."""
    here = getattr(args, "here", None)
    return getattr(args, "live_fix", True) and not (here is not None and (Path(here).parent / LIVE_OFF).exists())


def read_drive_map(path) -> dict:
    """``drive_map/1`` JSON (the hub writes it, plan D7): ``bundle`` (the survey bundle folder, relative to the file or
    absolute), ``map_id``, ``zone`` [x0, x1, y0, y1] (the site record's order) and ``start_pose`` (map <- base_link, the build report's)
    with an optional ``end_pose`` (the survey's last node, the same frame), bound to the survey report by ``report`` and
    ``report_sha256`` (``survey.drive_map_file.report_problem``). Checked and returned with ``bundle`` resolved;
    ValueError on anything else."""
    meta = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(meta, dict) or meta.get("format") != "drive_map/1":
        raise ValueError("not a drive_map/1 file")
    folder = Path(str(meta.get("bundle") or ""))
    if not folder.is_absolute():
        folder = Path(path).resolve().parent / folder
    zone = meta.get("zone")
    if not (isinstance(zone, list) and len(zone) == 4
            and all(isinstance(v, (int, float)) and math.isfinite(v) for v in zone)
            and zone[0] < zone[1] and zone[2] < zone[3]):
        raise ValueError("zone is [x0, x1, y0, y1]")
    poses = {}
    for key in ("start_pose", "end_pose"):
        v = meta.get(key)
        if v is None and key == "end_pose":
            continue
        if not (isinstance(v, list) and len(v) == 3 and all(isinstance(x, (int, float)) and math.isfinite(x)
                                                            for x in v)):
            raise ValueError(f"{key} is [x, y, yaw]")
        poses[key] = tuple(float(x) for x in v)
    if not isinstance(meta.get("map_id"), str):
        raise ValueError("map_id is the bundle's id")
    # PR-E (Codex E r1 P1-4): the zone, start and map id are the survey report's, and the report the bytes the hub
    # judged -- a file with a widened zone or bound to another build drives nothing
    from forklift_core.survey.drive_map_file import report_problem

    problem = report_problem(meta, path)
    if problem is not None:
        raise ValueError(f"the drive map is not its survey report's: {problem}")
    return {**meta, "bundle": str(folder), "zone": [float(v) for v in zone], **poses}


def drive_map_of(meta: dict, path):
    """The DriveMap of a ``read_drive_map`` result: the bundle read and checked against the map id, the whole map to
    drive on with what the build erased (``drive_map_file.drive_area``)."""
    import teleop_site_map

    from forklift_core.survey.drive_map_file import drive_area
    from forklift_core.survey.goto import DriveMap

    map_id, data, origin, res = teleop_site_map.read_bundle(meta["bundle"], meta["map_id"])
    zone, erased = drive_area(meta, path, data, origin, res)
    return DriveMap(data, tuple(origin), float(res), zone, map_id, erased)


def load_drive_map(path, rear_offset_m: float):
    """(DriveMap, seeds, meta): the map (``drive_map_of``), the seeds as rear-axle poses (the survey's start, then its
    end)."""
    from forklift_core.localization.start_reloc import rear_from_base

    meta = read_drive_map(path)
    dmap = drive_map_of(meta, path)
    seeds = [(k.split("_")[0], rear_from_base(meta[k], rear_offset_m)) for k in ("start_pose", "end_pose") if k in meta]
    return dmap, seeds, meta


def get_ready() -> str:
    """What is compiled, or read from its cache, as the client starts: the standing look's nearest search (its name is the
    answer) and the search for ways, which goes on in Python, several times slower, until then."""
    from forklift_core import kernels
    from forklift_core.survey import standing_match

    kernels.warm_route_search()
    return standing_match.prepare()


def search_told(job) -> None:
    """The start's compile over, and how the ways are searched from now; one that failed is said (the look then meets it itself)."""
    if job.cancelled():
        return
    if job.exception() is not None:
        print(f"goto_drive: the compiled searches did not get ready: {job.exception()!r}", file=sys.stderr, flush=True)
    from forklift_core import kernels

    print(f"goto_drive: the ways are searched {kernels.route_search()}", file=sys.stderr, flush=True)  # "python": several times slower


def undecided(plan):
    """``plan`` with a search that opened all its nodes told as one out of time: compiled it is through with them (20000: about 5 s on the
    truck) before the 8 s are over, which ended it until then, and neither says that there is no way."""
    def search(*args, **kw):
        got = plan(*args, **kw)
        return dataclasses.replace(got, status="timeout") if got.status == "expansion_limit" else got

    return search


def way_search(goal: dict, nearer=()):
    """The search a way is looked for with; a ``narrow`` goal's turns on the spot too, where the usual one finds none. Along a trailer's
    wall it goes nearer to things on the straight into the goal and out of the start, and nowhere else. ``nearer``: an
    aisle's (clearance, grid) for when the one given has no way, in turn."""
    from forklift_core.planning import hybrid_astar, spot_turn
    from forklift_core.survey.goto import BESIDE_HALF_M, BESIDE_OWN_M, NARROW_TURN_M, straight_to

    if not strokes(goal):
        return undecided(straight_to(hybrid_astar.plan_hybrid_astar) if goal.get("outline") else hybrid_astar.plan_hybrid_astar)

    def search(start, end, obstacles, footprint, bounds, config, *, deadline=None, **kw):
        if config.clearance_m < NARROW_TURN_M:
            near, config = config, dataclasses.replace(config, clearance_m=NARROW_TURN_M)
            usual = dataclasses.replace(footprint, half_width_m=footprint.half_width_m + BESIDE_HALF_M)
            checker = hybrid_astar.make_checker(obstacles, usual, bounds, kw.get("occupancy"))
            got = spot_turn.straight_on(start, end, obstacles, footprint, bounds, near, deadline=deadline,
                                        ok=lambda plan: spot_turn.kept(plan, start, end, checker, NARROW_TURN_M), **kw)
            if got is not None:
                return got
            own = dataclasses.replace(footprint, half_width_m=footprint.half_width_m - BESIDE_OWN_M)
            return spot_turn.by_straights(start, end, obstacles, (footprint, usual, own), bounds, (near, config), deadline=deadline, **kw)
        tries, shares, first = [(config.clearance_m, kw.pop("occupancy", None)), *nearer], NARROW_SHARES[:len(nearer)], None
        if not goal.get("narrow"):
            tries, shares = [*((config.clearance_m + more, tries[0][1]) for more in TURNS_EXTRA_M), *tries], TURNS_SHARES
        for (clear, grid), share in zip(tries, (*shares, 1.0), strict=True):
            until = None if deadline is None else time.monotonic() + share * (deadline - time.monotonic())
            got = undecided(spot_turn.search)(start, end, obstacles, footprint, bounds, dataclasses.replace(config, clearance_m=clear), deadline=until,
                                              occupancy=grid, more=NARROW_MORE, **kw)
            if got.success:
                return got
            # out of time in one of them is not a no; that none may begin 25 cm off says nothing of the next, and in an aisle moves the truck a little
            first = got if first is None or got.status == "timeout" or first.status == "invalid_start" and not goal.get("narrow") else first
        return first

    return search


def outline_for(G, footprint, goal: dict):
    """The truck as the way is looked for: with what it carries, and between walls as wide as the permission to drive takes it."""
    from forklift_core.survey.goto import beside

    return beside(G.grown(footprint, goal.get("outline")), goal.get("narrow"))


def strokes(goal: dict) -> bool:
    """Whether the goal's ways may be made of short strokes: turned on the spot."""
    return bool(goal.get("narrow") or goal.get("turns"))


REST_OFF_M, REST_OFF_RAD, REST_LEAST_M = 0.05, math.radians(3.0), 0.15  # so near the way it was on is on it yet: a drive's own error; a shorter rest is planned anew
REST_PAST_M = 0.3  # how far on it may stand of what the drive had counted: 5 cm a step, and its way to a stand


def rest_of(plan, done_m: float, pose):
    """What is left of ``plan`` after ``done_m`` of it, for a leg that stood only to look where it is; None where ``pose`` is off it or hardly anything
    is left. Searched for anew from there it may be another way, back to where the last one began: between an aisle's bays the truck went to and
    fro for 900 s, a look every 2.4 m (HIL 2027-01-02)."""
    import numpy as np

    poses = np.asarray(plan.poses, float)
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(poses[:, :2], axis=0).T))])
    here = np.flatnonzero((along >= done_m - 1e-6) & (along <= done_m + REST_PAST_M) & (along <= along[-1] - REST_LEAST_M))
    if not len(here):
        return None
    gear = np.asarray(plan.directions)[here]
    for run in np.split(here, np.flatnonzero(np.diff(gear)) + 1):  # back over the line it came by, the gear it was in: no part is left out
        apart = np.hypot(poses[run, 0] - pose[0], poses[run, 1] - pose[1])
        k = int(run[apart.argmin()])
        if apart.min() <= REST_OFF_M and abs(math.remainder(pose[2] - poses[k][2], 2 * math.pi)) <= REST_OFF_RAD:
            gears, bends = np.array(plan.directions[k:]), np.array(plan.curvatures_inv_m[k:])
            gears[0], bends[0] = gears[1], bends[1]  # into its first place there is no way
            return dataclasses.replace(plan, poses=poses[k:], directions=gears, curvatures_inv_m=bends, length_m=float(along[-1] - along[k]))
    return None


def planner_for(planner, goal: dict):
    return dataclasses.replace(planner, clearance_m=float(goal["narrow"])) if goal.get("narrow") else planner


async def keep_media(p, every_s: float = 0.5) -> None:
    """The scans' own connection opened again when it alone has closed: the client would wait for a scan for ever."""
    while p.closed_code is None:
        await asyncio.sleep(every_s)
        reader = getattr(p, "_media_reader", None)
        if reader is None or reader.done():
            try:
                await p.open_media()
            except Exception as exc:  # noqa: BLE001 -- tried again until the console's own connection is gone too
                p.event("media_not_opened", error=repr(exc))


class GotoClient:
    def __init__(self, p, args, dmap, seeds, link, vehicle):
        import numpy as np  # noqa: F401 -- loaded once here, not in the loop

        from forklift_core.planning.geometry import Footprint
        from forklift_core.plant.steer_link import ClientSteer
        from forklift_core.survey import goto as G

        self.p, self.args, self.dmap, self.seeds, self.vehicle = p, args, dmap, seeds, vehicle
        self.G = G
        self.token = os.environ.get(TOKEN_ENV, "")
        self.footprint = Footprint(*args.footprint)
        base = float(vehicle.steering.wheelbase_m)
        q_max = math.radians(args.q_max_deg)
        self.planner, self.track_k = G.goto_planner(link, q_max, wheelbase_m=base, clearance_m=args.clearance_m)
        self.steer = ClientSteer(link, wheelbase_m=base, q_max_rad=q_max)
        self.bounds = dmap.bounds()
        self.belief = Belief()
        self.rivals: list = []  # Beliefs at the other places of the map the looks so far hold at too
        self.place_id = None  # the operator's last word on where the truck is, worked in (plan D8, ``take_place``)
        self.sure, self.told = False, None  # they said so again where hardly a wall fits; the path at a place taken on their word alone
        self.best = None  # {pose, share}: where most of the looks refused from this stand lie on the walls, and the path there
        self.shown = None  # (place_id, Belief): the place they showed, searched round first until a look is accepted
        self.placed = (None, None)  # (place_id, the first state that carried it): when the operator pressed
        self.drawn: list = []  # (pose, Belief) of the places reported for the operator to choose from, as reported
        self.disputed = False  # the last look was accepted away from the place they showed
        self.not_here: list = []  # map moves from the truck's place (``ruled_out``) to each one the operator ruled out
        self.matcher = None
        self.found = False  # a look at the whole map found the truck, and its place was followed since (``found_here``)
        self.drove_path = None  # the wheels' path where the last settled look found the truck driven to (``drove_here``)
        self.at_belief = None  # the last whole-map look's match at the belief
        self.weak = []  # every match of the last whole-map look but the belief's own
        self.map_elsewhere = []  # where the whole map's own places came to, and how much of the look lies on the walls there
        self.kept_path = 0.0  # the wheels' path at the last look that kept the place (``keep_place``)
        self.seen_at, self.narrow_to, self.go_out = [], None, None  # where the map was matched; a narrow goal's place; ``way_out``'s
        self.refused_row = 0
        self.localized = False
        # the motor angle last wanted (plan D3: settled when the measured one is there); what is sent goes past it by
        # ``push``'s addition, never judged against
        self.q_sent: float | None = None
        self.push, self.going = SteerPush(), False  # going: the last command asked for speed
        self.snapped = {}  # goal_id -> the snap sent
        self.asked: dict = {}  # goal_id -> when it was first seen
        self.status_task = None  # the last progress report (sent off the leg loop, Codex BC r1 P2-15)
        self.save = None  # main's report writer
        self.platforms_why = None  # why the platforms' file did not read, said once
        self.live, self.live_told, self.live_n = None, False, 0  # the place corrected while driving
        self.look_scans, self.map_yaw_step = G.look_settings(args.look_config)
        self.search = None  # goto.MapSearch: the whole map asked where the truck is
        self.doubt: str | None = None  # why the place driven by may not be the truck's, until a look is accepted
        self.stood_at = None  # (map <- encoders, restarts) of the last accepted look: the encoders' place
        self.low_from = None  # (``stood_at``, the wheels' path) of the last look accepted in full, where one by ``look_low`` came after it
        self.lost_at = None  # the wheels' path where the place was given up as lost
        self.live_path = 0.0  # the path at the last match taken on the way
        self.report = p.report
        self.report.update(goto={"planner_curvature_inv_m": self.planner.curvature_limit_inv_m,
                                 "track_curvature_inv_m": self.track_k, "q_max_deg": args.q_max_deg,
                                 "looks": [], "goals": [], "warnings": []})

    # ------------------------------------------------------------------ helpers
    def state(self):
        s = self.p.state or {}
        place = (s.get("goto") or {}).get("place")
        if place and place["place_id"] != self.placed[0]:
            self.placed = (place["place_id"], s)
        self.still(s)
        return s

    def still(self, s) -> None:
        """Since when the truck stands, in ``self.stand``: when, the first state's stamp and its wheels, and the states seen since."""
        w, now, was = wheel_of(s), time.monotonic(), getattr(self, "stand", None)
        stamp = (s.get("odom_wheel") or {}).get("stamp_s")
        if w is None or stamp is None or not self.standing(s):
            self.stand = None
        elif (was is None or now - was["seen"] > STAND_SEEN_S or was["wheel"][3] != w[3] or math.dist(was["wheel"][:2], w[:2]) > STAND_M
              or abs(math.remainder(w[2] - was["wheel"][2], math.tau)) > STAND_RAD):
            self.stand = {"since": now, "seen": now, "stamp": float(stamp), "wheel": w, "seq": s.get("state_seq"), "seqs": {s.get("state_seq")}}
        elif s.get("state_seq") != was.get("seq"):
            was["seen"], was["seq"] = now, s.get("state_seq")
            if len(was["seqs"]) < 3:
                was["seqs"].add(s.get("state_seq"))

    def standing(self, s=None):
        """Until a wheel has turned once in this session the vehicle tells no speed at all (its counts may as well be a
        dead encoder's): with the drive off such a truck stands, its counts the ones of ``STAND_COUNTS_S`` ago -- else
        nothing looked for it on the map before somebody had driven it (2026-12-25)."""
        s = s if s is not None else self.state()
        if s.get("rear_axle_speed_mps") is not None or s.get("stand_waiver") != "speed_unmeasured" or s.get("armed") is not False:
            self._counts = None
            return self.p.standing(s)
        w, now = wheel_of(s), time.monotonic()
        if w is None:
            self._counts = None
            return False
        if getattr(self, "_counts", None) is None or self._counts[0] != w:
            self._counts = (w, now)
        return now - self._counts[1] >= STAND_COUNTS_S

    def mount(self):
        m = self.state().get("lidar_mount")
        if isinstance(m, dict) and all(isinstance(m.get(k), (int, float)) for k in ("x_m", "y_m", "yaw_rad")):
            return float(m["x_m"]), float(m["y_m"]), float(m["yaw_rad"])
        return None

    def mask(self):
        m = (self.state().get("lidar_mount") or {}).get("self_mask_rad")
        return [(float(a), float(b)) for a, b in m] if isinstance(m, list) else []

    def in_zone(self, rear) -> bool:
        from forklift_core.planning.grid_collision import make_checker

        return make_checker((), self.footprint, self.bounds, None).free(tuple(rear), 0.0)

    async def hold_zero(self):
        if self.p.lease_id is not None:
            await self.p.teleop(0.0, 0.0, True)

    async def off_loop(self, fn):
        """Run ``fn`` off the event loop with the truck held at zero meanwhile (as the explorer plans)."""
        job = asyncio.get_running_loop().run_in_executor(None, fn)
        while not job.done() and self.p.closed_code is None:
            w, began = wheel_of(self.state()), getattr(self, "look_from", None)  # a place shown meanwhile is noted where the truck was then
            # what it drove and a restart do not go back; a turn that does is for the look's end to judge (Codex 2027-01-01 P2)
            if began is not None and w is not None and (w[3] != began[3] or w[4] - began[4] > 0.02):
                self.look_left = True  # what this look finds would be thrown away: its search of the map ends (``look_map``)
            await self.hold_zero()
            await asyncio.sleep(0.05)
        return job.result() if job.done() else None

    async def send(self, kind, **fields):
        return await self.p.request(kind, child_token=self.token, **fields)

    # ------------------------------------------------------------------ looks
    def read_scan(self, head, body):
        """(ranges, angle_min, angle_increment) of a scan message without the truck's own beams, None under 50."""
        import numpy as np

        r = np.frombuffer(body, dtype="<f4").astype(float)
        m = self.mask()
        if m:
            a = float(head["angle_min_rad"]) + float(head["angle_increment_rad"]) * np.arange(r.size)
            a = np.arctan2(np.sin(a), np.cos(a))
            for lo, hi in m:
                r[(a >= lo) & (a <= hi)] = np.nan
        if int((np.isfinite(r) & (r >= 0.15)).sum()) < 50:
            return None
        return r, float(head["angle_min_rad"]), float(head["angle_increment_rad"])

    def free_behind(self, pose, w, stamp_s=None):
        """How far straight back is free by the lidar and by the map's walls (9.9: nothing there), the wheels at ``w`` (``wheel_of``); None: no
        word of either. What the lidar saw counts on for BEHIND_KEEP_S: few beams come back from straight behind."""
        def since(was):  # m straight on since then; None: turned, or counted anew
            if was[3] != w[3] or abs(math.remainder(w[2] - was[2], math.tau)) > BEHIND_TURN:
                return None
            return (w[0] - was[0]) * math.cos(was[2]) + (w[1] - was[1]) * math.sin(was[2])

        now, (seen, taken) = time.monotonic(), self.seen_behind(BEHIND_AGE_S)
        if stamp_s is not None:  # backing, it stood farther on when the scan was taken
            told, self.wheel_told = getattr(self, "wheel_told", None), (stamp_s, w)
            if seen is not None and seen < 9.9 and taken is not None and told is not None and stamp_s > told[0] and (on := since(told[1])) is not None:
                seen = max(0.0, seen + min(0.0, on / (stamp_s - told[0])) * min(1.0, max(0.0, stamp_s - taken)))
        if seen is not None and seen < 9.9:
            self.saw_behind = now, seen, w
        at, was, there = getattr(self, "saw_behind", None) or (-math.inf, 9.9, w)
        on = since(there) if now - at <= BEHIND_KEEP_S else None
        lidar = min(9.9 if seen is None else seen, 9.9 if on is None else max(0.0, was + on))
        if seen is None and lidar >= 9.9 and pose is None:
            return None
        m = math.inf if pose is None else self.G.map_behind(self.dmap.wall_points(), pose, self.footprint.rear_m, float(self.dmap.resolution_m))
        return round(lidar, 2), round(min(9.9, m), 2)

    def seen_behind(self, age_s):
        """(``survey.goto.clear_behind`` by the newest scan, at most 9.9, and that scan's stamp); None twice: none of the last ``age_s``."""
        now, mount = time.monotonic(), self.mount()
        for mono, head, body in reversed(list(getattr(self.p, "scans", None) or ())):
            scan = None if mount is None or now - mono > age_s else self.read_scan(head, body)
            if scan is not None:
                return round(min(9.9, self.G.clear_behind(scan, mount, self.footprint.rear_m)), 2), head.get("stamp_s")
        return None, None

    def behind_m(self):
        """What the lidar sees free behind, for whoever may back out straight; None: no scan of the last second."""
        return self.seen_behind(1.0)[0]

    async def stand_scans(self, limit=None, wait_s=3.0):
        """Plan D2: the scans taken while the truck stands -- standing for LOOK_STAND_S over three new states, then the
        scans stamped after the stand began, until ``limit`` or ``wait_s``; empty if it moved meanwhile."""
        p, limit = self.p, limit or getattr(self, "look_scans", 3)
        self.blind = False
        if long_stands():
            self.stand = None
        stand_by, s = StandBy(10.0), None
        while stand_by.left(s) and p.closed_code is None:
            await self.hold_zero()
            s = self.state()
            stood = self.stand
            if stood is not None and time.monotonic() - stood["since"] >= LOOK_STAND_S and len(stood["seqs"]) >= 3:
                break
            await asyncio.sleep(0.05)
        else:
            return [], None
        w0, out, end = stood["wheel"], [], time.monotonic() + wait_s
        while time.monotonic() < end and len(out) < limit and p.closed_code is None:
            await self.hold_zero()
            now_s = self.state()
            if not self.standing(now_s):
                return [], None
            # the window closes at the newest state that still stands: a scan stamped after it may be a moving one
            # (Codex BC r1 P2-12). It opens with the stand, however long that is already, but for what a look before took
            upto = (now_s.get("odom_wheel") or {}).get("stamp_s")
            news = {}
            for _mono, head, body in list(p.scans):
                at = head.get("stamp_s")
                if at is not None and upto is not None and max(stood["stamp"], float(upto) - SCAN_OLD_S) <= float(at) <= float(upto) \
                        and float(at) > getattr(self, "looked_to", -math.inf):
                    news[head.get("scan_id"), at] = head, body
            out = []
            for (_id, at), (head, body) in sorted(news.items(), key=lambda kv: -float(kv[0][1])):
                got = self.read_scan(head, body)
                if got is not None:
                    out.append((float(at), (*got, (0.0, 0.0, 0.0))))
                if len(out) >= limit:
                    break
            await asyncio.sleep(0.05)
        if len(out) < limit:
            self.blind = True  # it stood, and the scans did not come
            return [], None  # fewer distinct standing scans than a look takes (Codex BC r1 P2-12)
        w1 = wheel_of(self.state())
        if not stood_still(w0, w1):
            return [], None
        self.looked_to = out[0][0]
        self._last_stamps = (stood["stamp"], out[0][0])
        return [scan for _at, scan in reversed(out)], self.state()

    def ensure_matcher(self):
        if self.matcher is None:
            from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher

            m = self.mount()
            self.matcher = StandingMatcher(self.footprint, m if m is not None else (0.0, 0.0, 0.0),
                                           StandingMatchConfig(range_max_m=LOOK_RANGE_M, agree_m=LOOK_AGREE_M,
                                                               max_iterations=80))
            self.matcher.preset(self.dmap.wall_points())
            self.matcher.fit()
            self.report["goto"]["search"] = self.matcher.search
            if self.matcher.search == "brute":  # neither numba nor scipy works here: half a minute a look on the Jetson
                self.report["goto"]["warnings"].append({"warning": "slow_search"})
                print("goto_drive: no compiled nearest search here (numba): a look takes half a minute",
                      file=sys.stderr, flush=True)
        return self.matcher

    def seeds_now(self, s) -> list:
        """The survey's seeds where the truck is now: carried by the rear encoders from where the session's odometry
        started (the seed's own place: the truck stands at the survey's start or end when the drive session opens),
        so a truck nudged by hand before its first look -- a DEGRADE session's first wheel turn -- is still met within
        the matcher's bound; after an encoder restart that path is lost and the seeds are taken as they are."""
        w = wheel_of(s)
        if w is None or w[3] != 0:
            return list(self.seeds)
        # moved first; then as surveyed -- the operator may have put the truck back on the seed by hand (D8's
        # recovery), where the carried seed is off by that path (Codex BC r3 P2-4)
        return ([(name, compose(tuple(pose), tuple(w[:3]))) for name, pose in self.seeds]
                + [(f"{name}_as_surveyed", tuple(pose)) for name, pose in self.seeds])

    # ------------------------------------------------------------------ the operator's word (plan D8)
    def take_place(self, place: dict, s) -> None:
        """A place the operator showed on the map, or the one they chose among those the look fits. Shown: nothing is
        known until a look holds; the last belief is one more seed, or -- ``denies``: they said the truck is not where
        it was drawn -- ruled out. Chosen: the truck is there, the others ruled out. Ruled out holds for the session
        (kept as moves of the map: two places alike stay as far apart wherever the truck stands), except nearer the
        place shown last."""
        self.place_id, pose = place["place_id"], tuple(float(v) for v in place["pose"])
        if place.get("sure") and self.localized and self.refused_row == 0 and self.told is None:
            self.report["goto"].setdefault("places", []).append({"wall": time.monotonic(), **place, "late": True})
            return  # said of a place drawn while none was known: a look has held in full since (Codex 2027-01-01 P1)
        if place.get("choose") and not self.drawn and not self.rivals:
            place = {**place, "choose": False}  # chosen among those of a client that has ended since: looked for there
        self.found, self.told, self.sure = False, None, place.get("sure") is True
        self.belief.armed_m = self.belief.hand_m = 0.0
        self.drove_path = None
        rec = {"wall": time.monotonic(), **place, "wheel": wheel_of(s)}
        self.report["goto"].setdefault("places", []).append(rec)
        self.snapped.clear()  # planned from another place
        self.doubt = None  # theirs is the word now
        if not place.get("choose"):
            at = self.placed[1] if self.placed[0] == self.place_id else s
            here = self.shown[1].last if self.shown is not None else self.belief.last
            no = [compose(d, here) for d in self.not_here]
            if place.get("denies"):
                no += [q for q in (b.pose(at) or b.last for b in (self.belief, *self.rivals)) if q is not None]
                self.belief.last = None
            self.belief.corr = self.belief.restarts = None
            back = invert(pose)
            self.not_here = [compose(q, back) for q in no]
            b = Belief()
            b.set(pose, at)
            b.last = pose
            self.shown, self.localized, self.rivals = (self.place_id, b), False, []
            return
        at = [self.belief, *self.rivals]
        now = [b.pose(s) or b.last for b in at]
        # the place as it was drawn when pressed, not the nearest now: the truck may have moved on (Codex place r1)
        ks = {at.index(b) for p, b in self.drawn if pose_gap(p, pose) < 1e-6 and b in at}
        if not self.rivals or None in now or len(ks) != 1:
            return  # settled meanwhile, no longer among them, or drawn there one after the other: drawn again
        k = ks.pop()
        back = invert(now[k])
        self.not_here = [compose(q, back) for q in (*(compose(d, now[0]) for d in self.not_here),
                                                    *(q for i, q in enumerate(now) if i != k))]
        for name in ("corr", "restarts", "last", "fix_driven"):
            setattr(self.belief, name, getattr(at[k], name))
        self.rivals, self.stood_at, self.low_from = [], (self.belief.corr, self.belief.restarts), None
        # the matches on the way are held against the place chosen: against the first one's they took the truck back there
        self.live_path = 0.0
        live = getattr(self, "live", None)
        if live is not None and self.belief.corr is not None:
            live.stood(self.belief.corr, self.belief.restarts, self.belief.fix_driven)
        rec["chosen"] = [round(v, 4) for v in now[k]]

    def ruled_out(self, pose) -> bool:
        """Whether ``pose`` is a place the operator said the truck is not at, seen from the place they showed, else
        from where it last was."""
        last = self.shown[1].last if self.shown is not None else self.belief.last
        return last is not None and any(
            pose_gap(pose, no) <= NOT_HERE_M and pose_gap(pose, no) < pose_gap(pose, last)
            for no in (compose(d, last) for d in self.not_here))

    def drop_best(self, s) -> bool:
        """The place drawn for the operator to take is of where the truck stood then: gone once it moved (Codex 2027-01-01 P1:
        taken after a push, it was tied to where the truck was by then). True: there was one."""
        w, at = wheel_of(s), getattr(self, "best_at", None)
        if w is None or at is None or stood_still(at, w):
            return False
        looks = self.report["goto"]["looks"]
        had = self.best is not None or bool(looks and looks[-1].get("asks"))
        if had:
            looks[-1]["left_behind"] = True
        self.best = self.best_at = None
        return had

    def last_look(self) -> dict | None:
        """The last look in the page's terms (``goto_session._look``)."""
        looks = self.report["goto"]["looks"]
        r = looks[-1] if looks else None
        return None if r is None else {"status": r["status"], "reason": r.get("reason"), "place_id": r.get("place_id"),
                                       "held_shown": bool(r.get("held_shown")), "moved_m": r.get("shown_moved_m"),
                                       "corrected_m": self.corrected_m(), "kept": r.get("kept"), "asks": None if r.get("left_behind") else r.get("asks"),
                                       "told": r["status"] == "accepted" and r.get("seed") == "told",
                                       "best": self.best if r["status"] == "refused" and (self.refused_row >= BEST_AFTER or "aside" in r) else None}

    def corrected_m(self) -> float | None:
        """How far the last look found the truck from where it was drawn, for the page: said until the next goal's."""
        for r in reversed(self.report["goto"]["looks"]):
            if r["status"] == "accepted":
                return r.get("corrected_m")
        return None

    def track(self, s) -> None:
        self.belief.track(s)
        keep_here(self, s)
        for b in self.rivals:
            b.pose(s)  # its last place kept, should the encoders restart

    def found_here(self, carried=False) -> bool:
        """Whether a goal may set out from the place followed since the whole map was asked, when the stand's scans fit
        there (lead 2026-12-25: 2-4 s of standing before every goal), and whether one has arrived at it: rolled less than what
        has the truck looked for again by itself (ROLLED_M) since the last match, standing or on the way, nothing speaking
        against it, and the matches on the way no further off the encoders than those are after no path -- further, the
        next repeat of a room may have been followed (``look``). On the truck's thirteen legs with such matches (2026-12-28
        and 29, 1 to 15 m) they were 0.5 to 6 cm off after up to 3.4 m, and the wider search about the encoders' place found
        nothing in its 1.3 to 5.9 s. ``carried``: a look because the truck may have been carried off: since the last
        standing match alone."""
        if not self.found or as_before():
            return False
        m, stood, w = self.matcher, self.stood_at, wheel_of(self.state())
        here = self.belief.pose(self.state())
        since = max(m.driven_at_accept, self.kept_path) if carried or long_stands() else self._accepted_path()
        if (not self.localized or self.doubt is not None or self.refused_row or self.rivals or self.disputed
                or self.shown is not None or here is None or stood is None or stood[1] != w[3]
                or self.belief.path_m - since >= ROLLED_M):
            return False
        return not beyond_bound(m, here, compose(stood[0], w[:3]), m.driven_at_accept)

    async def look(self, where: str, whole: bool = True, everywhere: bool = False):
        """One standing look. Before the first accepted one, from the seeds (D8); after, from the belief; nothing held
        there and ``whole``, on the whole map. ``everywhere``: the belief and the whole map at once -- before a goal is
        planned, and after others moved the truck: the belief's place can fit well enough with the truck carried to one
        like it (Codex loc r1 P1-1). So too a belief gone far from the encoders' (``live_fix.FAR``): a look at the
        belief alone would say yes to matches that pulled it aside. But for a place found before and followed since
        (``found_here``) the belief is tried first, on arriving too, and that is all when the scans fit there. Returns
        the match's status ("accepted" / "refused" / "no_scans"), or "left": the truck moved during the search of the whole map, which
        ends then -- the next one begins as soon as it stands."""
        self.look_from, self.look_left = None, False
        scans, at = await self.stand_scans()
        self.look_from = wheel_of(at) if scans else None
        self.looks_n = getattr(self, "looks_n", 0) + 1
        rec = {"wall": time.monotonic(), "where": where, "scans": len(scans), "wheel": wheel_of(at),
               "stamps": getattr(self, "_last_stamps", None), "look_id": f"k{self.looks_n}"}
        if self.shown is not None:
            rec["place_id"] = self.shown[0]  # the operator's place this look is for
        # the bridge's fix for this look (plan (a) 2.4): refused until the match is accepted below
        self.last_fix = {"look_id": rec["look_id"], "status": "refused", "corr": None, "restarts": None,
                         "driven_m": None, "stamp_s": None, "ambiguous": None}
        # the look's own scans (mm; 0: nothing), kept in the report: tools/look_scatter.py matches them one by one, so
        # the real truck's repeatability gathers from its goto drives without any extra measurement
        rec["scans_mm"] = [[[int(round(v * 1e3)) if math.isfinite(v) else 0 for v in r], a0, da]
                           for r, a0, da, _rel in scans]
        if not scans:
            rec["status"] = "no_scans"
            self.report["goto"]["looks"].append(rec)
            return "no_scans"
        if self.matcher is None and self.mount() is None:
            rec["status"] = "no_mount"  # the bridge's state names the LiDAR mount (its scan permit's)
            self.report["goto"]["looks"].append(rec)
            return "no_mount"
        fits = self.matcher is None
        m = await self.off_loop(self.ensure_matcher)  # the first builds the map's fit: seconds on the Jetson
        if m is None:
            return "no_scans"  # the session closed meanwhile
        matching = time.monotonic()
        if fits:
            rec["fit_s"] = round(matching - rec["wall"], 2)
        self.belief.track(at)
        path = self.belief.path_m
        believed = self.belief.pose(at)
        got = await self.look_shown(m, scans, at, path, rec) if self.shown is not None else None
        far = everywhere or getattr(self, "doubt", None) == FAR or (believed is None and self.localized)  # restarted
        w, stood = wheel_of(at), getattr(self, "stood_at", None)
        wheels = compose(stood[0], w[:3]) if stood is not None and w is not None and stood[1] == w[3] else None
        # where the matches on the way moved the belief off the encoders' place, that is searched for rivals too: in a
        # repeated room they may have followed the next repeat, the true one about the encoders (#1094 r1 P1). Further
        # off than the encoders may be after this path, the matches are not believed on their own: the whole map
        also = None if wheels is None or believed is None else wheels
        far = far or also is not None and beyond_bound(m, believed, also, path)

        def about(place=believed, also=also, wide=True):
            return self.G.one_place(m.look(place, scans, path, commit=False, also=also, wide=wide))

        near = quick = aside = None
        # found on the map before and driven here since: not taken to another end of the room for a better fit, things having
        # been moved (HIL 2027-01-02: 7 of 72 runs, 1.3-5 m), while the scans hold about where it drove to, as well as they have to or nearly
        come = (None if wheels is None or not (getattr(self, "found", False) and self.localized and self.drove_here(path))
                or self.shown is not None or self.rivals else lambda q: not beyond_bound(m, q, wheels, path))
        told = got is None and getattr(self, "told", None) is not None and believed is not None and path - self.told <= HAND_M
        if told:  # on the operator's word, the truck where it was: no search takes it elsewhere, no look gives it up
            got = await self.off_loop(lambda: self.as_told(m, believed, scans, path))
            rec["seed"] = None if got is None else got.seed
        if got is None and (everywhere or not long_stands()) and getattr(self, "found", False) and self.found_here(where == "moved"):
            # about the encoders' place too, a few millimetres off or not: the true one may be past the bound about the belief
            # alone, 1 cm inside the encoders' (Codex 2026-12-30 P1, tests: the next repeat 0.7 m off was the only place)
            quick = await self.off_loop(lambda: about(also=None) if long_stands() else about(wide=False))
            if quick is not None:
                rec["quick"] = quick.reason
                if quick.status != "accepted" or self.ruled_out(quick.rear) or beyond_bound(m, quick.rear, wheels, path):
                    quick = None  # carried, or slid along: the whole map with the same scans, as ever
        if got is not None:
            res, others = got.result, got.rivals
        elif quick is not None:
            res, others, whole = quick, [], False
            rec["believed"] = [round(v, 4) for v in believed]
        elif believed is None and not self.localized:
            # before the first accepted look the survey's seeds (D8)
            seeds = self.seeds_now(at)
            if (self.not_here or self.shown is not None) and self.belief.last is not None:
                seeds = [("last", self.belief.last), *seeds]  # chosen by the operator, or believed before they showed
            got = await self.off_loop(lambda: self.G.localize(m, seeds, scans=scans, driven_m=path, commit=False,
                                                              barred=self.ruled_out))
            others = [] if got is None else got.rivals
            tried = [] if got is None else [(n, r.status, r.reason) for n, r in got.tried]
            rec.update(seed=None if got is None else got.seed, tried=tried)
            res = None if got is None else got.result
            if got is not None and res is None and got.tried:
                rec.setdefault("reason", "not_chosen" if any(r.status == "accepted" for _n, r in got.tried)
                               else got.tried[0][1].reason)  # why, for the page: the first seed's
        else:
            res = near = None if far else await self.off_loop(about)
            rec["believed"] = None if believed is None else [round(v, 4) for v in believed]
            others, whole = [], whole or far
            if res is not None and res.status == "accepted" and self.ruled_out(res.rear):
                res = dataclasses.replace(res, status="refused", reason="not_chosen")  # slid to one of those places
        if whole and (res is None or res.status != "accepted"):
            named = [] if believed is None else [("scan", believed)]
            if wheels is not None:
                named.append(("wheels", wheels))
            named += [("last", self.belief.last)] if believed is None and self.belief.last is not None else []
            on_map = await self.look_map(m, named, scans, path, rec, come)
            if on_map is not None:
                res, others = on_map.result, list(on_map.rivals)
                rec.pop("reason", None)
                # what is about the encoders' place and the belief's speaks against it, found by the search or not (Codex
                # loc r5 P1-2; r6 P1-2: a wrong repeat the search had alone, the truth about the encoders): the look
                # there, and one from the place found where the scans do not hold at the belief (it then sought no others)
                if near is None and believed is not None:
                    near = await self.off_loop(about)
                seen = [near] if near is not None else []
                if near is not None and near.reason not in ("ok", "bound", "ambiguous"):
                    seen.append(await self.off_loop(lambda: about(res.rear, wheels if wheels is not None else believed)))
                others += [q for r in seen if r is not None for q in map(tuple, r.stats.get("rivals") or ())
                           if not self.ruled_out(q)]
        if res is not None and res.status == "accepted" and self.rivals:
            # the same scans from where the truck would be if it had begun at the other place: one they no longer fit,
            # or come together with this one, is settled
            at_ = [r.pose(at) or r.last for r in self.rivals]
            again = await self.off_loop(lambda: [m.look(q, scans, path, commit=False) for q in at_])
            others = others + ([tuple(q) for q in at_] if again is None else
                               [q for q in map(self.G.fits_at, again) if q is not None])
        if come is not None and res is not None and res.status == "accepted" and (
                math.dist(res.rear[:2], wheels[:2]) > ELSEWHERE_M or abs(math.remainder(res.rear[2] - wheels[2], 2 * math.pi)) > ELSEWHERE_RAD):
            aside, res, others = (res, others), None, []
        if res is None or res.status != "accepted":
            low = await self.look_low(m, believed, wheels, scans, path, rec)
            if low is not None and aside is not None and self.G.share_of(aside[0]) >= WRONG_ALL_ALONG * self.G.share_of(low):
                low = rec.pop("kept") and None
            res, others = (res, others) if low is None else (low, [])
            if low is None and self.shown is not None and (told := await self.look_told(m, scans, at, path, rec)) is not None:
                res, others = told.result, []
        drove = self.drove_here(path)
        kept, others = self.keep_place(m, res, others, wheels, path, rec, drove, 0.0 if aside is None else self.G.share_of(aside[0]))
        if aside is not None and kept is None and res is None:
            res, others = aside  # not held where it drove to at all
        elif aside is not None:
            rec.pop("corrected_m", None)
        rec["match_s"] = round(time.monotonic() - matching, 2)  # the matching alone: the truck stands through it
        moved = wheel_of(self.state())
        w = wheel_of(at)
        if kept is not None and stood_still(w, moved):
            # where the scans fit about the wheels' place, not the encoders' own guess (Codex P2: an arrival said 0.17 m
            # off). No new reference: the path since the last accepted look goes on counting for the permit
            since = self.belief.fix_driven
            place = self.G.place_of(kept)
            self.belief.set(place, at)
            self.belief.fix_driven = since
            self.belief.pose(at)
            self.doubt, self.refused_row, self.kept_path = None, 0, path
            rec.pop("corrected_m", None)  # the map's other place, not taken
            rec.update(status="accepted", pose=[round(v, 4) for v in place], also_at=[], **kept.stats)
            self.last_fix = {"look_id": rec["look_id"], "status": "accepted",
                             "corr": [float(v) for v in self.belief.corr], "restarts": self.belief.restarts,
                             "driven_m": float(self.belief.fix_driven),
                             "stamp_s": (at.get("odom_wheel") or {}).get("stamp_s"), "ambiguous": False,
                             "stats": {k: v for k, v in kept.stats.items()
                                       if isinstance(v, (int, float)) and math.isfinite(v)}}
        elif kept is None and res is not None and res.status == "accepted" and stood_still(w, moved):
            self.doubt = None
            low = rec.get("kept") == "less_on_the_walls"
            self.low_from = (getattr(self, "low_from", None) or (self.stood_at, m.driven_at_accept)) if low else None
            m.commit(res)  # only a look whose truck stood still is the matcher's new reference (Codex BC r1/r2)
            self.belief.set(res.rear, at)
            self.stood_at = (self.belief.corr, self.belief.restarts)
            self.belief.armed_m = self.belief.hand_m = 0.0
            self.drove_path = path if drove else None
            # found by the whole map now, or before and never lost since (Codex P1: lost, then taken at a seed alone)
            if not others:
                self.saw(res.rear)
            self.found = rec.get("map") == "ok" or (getattr(self, "found", False) and self.localized and believed is not None)
            self.localized, self.refused_row, self.lost_at = True, 0, None
            self.disputed = self.shown is not None and not rec.get("held_shown")
            if self.shown is not None:
                shown, back, over = self.shown_pose(at), invert(res.rear), self.ruled_out(res.rear)
                rec["shown_moved_m"] = round(math.dist(res.rear[:2], shown[:2]), 3)
                # what they ruled out, told from the truck's place now; the place it is at after all is none of it
                no = [compose(d, shown) for d in self.not_here]
                if over:
                    no.remove(min(no, key=lambda q: pose_gap(q, res.rear)))
                self.not_here = [compose(q, back) for q in no if not self.G.same_place(q, res.rear)]
                self.shown = None  # answered
            self.rivals, self.drawn = [], []
            for q in others:
                if not any(self.G.same_place(q, r) for r in [res.rear, *(b.last for b in self.rivals)]):
                    b = Belief()
                    b.set(q, at)
                    b.pose(at)
                    self.rivals.append(b)
            rec["also_at"] = [[round(v, 3) for v in b.last] for b in self.rivals]
            rec.update(status="accepted", pose=[round(v, 4) for v in res.rear], **res.stats)
            self.last_fix = {"look_id": rec["look_id"], "status": "accepted",
                             "corr": [float(v) for v in self.belief.corr], "restarts": self.belief.restarts,
                             "driven_m": float(self.belief.fix_driven),
                             "stamp_s": (at.get("odom_wheel") or {}).get("stamp_s"),
                             "ambiguous": bool(self.rivals),
                             "stats": {k: v for k, v in res.stats.items()
                                       if isinstance(v, (int, float)) and math.isfinite(v)}}
            # from where they said so: 4 cm and a look, again and again, is not the same place (Codex 2027-01-01 P1)
            self.told, self.best = (path if self.told is None else self.told) if rec.get("seed") == "told" else None, None
        else:
            if "left_s" in rec:  # given up for the truck's moving: says nothing of the place
                self.report["goto"]["looks"].append({**rec, "status": "refused"})
                self.best = None  # of where it stood
                return "left"
            self.refused_row += 1
            self.keep_best([near, *(r for _n, r in (getattr(got, "tried", None) or ())), *(self.weak if "map" in rec else ())], path)
            if "aside" in rec:
                self.best = {**rec["aside"], "path": path}
            rec.pop("kept", None)
            rec.update(status="refused",
                       reason="moved" if kept is not None or res is not None and res.status == "accepted"  # the truck, during the match
                       else rec.get("reason") or (None if res is None else res.reason))  # the shown place's first
        self.report["goto"]["looks"].append(rec)
        if rec["status"] == "refused":
            self.best_at = w
            self.drop_best(self.state())
        return rec["status"]

    async def look_low(self, m, believed, wheels, scans, path: float, rec: dict):
        """The match where the encoders carried the truck to, with ``LOW_SHARE`` of the look on the walls, when neither it nor the
        whole map was accepted; None: refused as ever. Asked round both the belief and the encoders' place, every other place found
        there with as much on the walls speaking against it, and the whole map's as ``LOW_RIVAL`` says. No farther from where the
        encoders came to since the last look accepted in full (``low_from``): one such place after the other would walk off (Codex q105).
        Given up as lost, the truck still where it was, it is asked too. Told in ``rec["kept"]``."""
        lost = getattr(self, "lost_at", None)
        if ("map" not in rec or believed is None or wheels is None or self.shown is not None or self.rivals
                or not (self.localized or lost is not None and path - lost <= HAND_M) or beyond_bound(m, believed, wheels, path)):
            return None
        low = await self.off_loop(lambda: self.G.one_place(m.look(believed, scans, path, commit=False, also=wheels, floor=LOW_SHARE)))
        if low is None or low.status != "accepted" or self.ruled_out(low.rear) or beyond_bound(m, low.rear, wheels, path):
            return None
        (corr, _), at = getattr(self, "low_from", None) or (self.stood_at, m.driven_at_accept)
        since = compose(corr, compose(invert(self.stood_at[0]), wheels))  # the encoders' place, from that look on
        if beyond_bound(m, low.rear, since, path - at + m.driven_at_accept):
            return None
        aside = False
        if math.dist(low.rear[:2], since[:2]) > LOW_SHIFT_M:
            seen = m.look_points(scans)
            seen = seen[(seen ** 2).sum(1) <= LOW_NEAR_M ** 2]
            aside = m.share_at(seen, low.rear) < m.cfg.min_inlier_fraction
        share = self.G.share_of(low)
        drove = self.drove_here(path)  # then a place the encoders cannot have come to says nothing, as in keep_place
        if rec["map"] != "ok" and not drove:
            return None  # not searched to the end, and the truck may be anywhere on it
        if any(s >= LOW_RIVAL * share and not self.G.same_place(q, low.rear) and not self.ruled_out(q)
               and not (drove and beyond_bound(m, q, wheels, path)) for q, s in self.map_elsewhere):
            return None
        if aside:  # right more often than not (116 of 144), and nothing tells the two apart: a person is asked at once
            rec["aside"] = {"pose": [round(float(v), 4) for v in low.rear], "share": round(share, 3)}
            return None
        rec["kept"] = "less_on_the_walls"
        self.report["goto"]["warnings"].append({"warning": "place_kept", "why": rec["kept"], "t": time.time(),
                                                "look_id": rec["look_id"], "share": share})
        return low

    def drove_here(self, path: float) -> bool:
        """Whether the console drove the truck to where it stands from the last settled place, nobody pushing it; so too
        for another look from the same stand (Codex P1: the goal's own first look asked again)."""
        b = self.belief
        return (b.armed_m > 0.0 and b.hand_m <= HAND_M) or (self.drove_path is not None and path - self.drove_path <= HAND_M)

    def keep_place(self, m, res, others: list, wheels, path: float, rec: dict, drove: bool, aside: float = 0.0) -> tuple:
        """``(kept, others)`` (lead 2026-12-23): the wheels' place speaks where the scans alone leave the truck standing
        (demonstration mock 2026-12-23, the pallet lifted and nobody at the page: 2 rounds of 5 ended there).

        - ``others`` without the places the encoders cannot have come to, when the look holds where they say, or
          ``kept`` when it holds only at such a place, clearly better or not at all: with the drive armed for the way
          since the last settled look, not pushed by hand, and one place known before it. The first look of a session,
          and the one after the operator's word, ask as ever.
        - ``kept``: no match was accepted, and at the belief one was refused for how it settled alone
          (``UNSURE``: too little in view one way, or to and fro between two poses) with KEPT_SHARE of the look on the walls. Past the matcher's own ``lost_m`` (10 m)
          without an accepted one, standing or on the way (HIL 2026-12-27: matched each second into a trailer, and refused
          in it for the 10 m since the last stand outside), only as ``goes_on`` says. With less of it, or not settled otherwise, a short way
          on (``DROVE_LITTLE_M``) and where the encoders came to.

        Said in ``rec["kept"]`` and the report's warnings. A rival nearer than the encoders' bound is asked for still."""
        believed = rec.get("believed")
        if wheels is None or believed is None or not self.localized or self.shown is not None or self.rivals:
            return None, others
        held = res is not None and res.status == "accepted"

        def warn(why, **f):
            rec["kept"] = why
            self.report["goto"]["warnings"].append({"warning": "place_kept", "why": why, "t": time.time(),
                                                    "look_id": rec["look_id"], **f})

        if held and not beyond_bound(m, res.rear, wheels, path):
            far = [q for q in others if beyond_bound(m, q, wheels, path)] if drove else []
            if far:
                warn("others_too_far", others=[[round(float(v), 3) for v in q] for q in far])
                others = [q for q in others if q not in far]
            return None, others
        if "map" not in rec:  # the whole map is asked first
            return None, others
        weak = [r for r in [self.at_belief, *self.weak] if r is not None and r.status == "refused" and r.reason in UNSURE
                and self.G.share_of(r) >= KEPT_SHARE and not self.ruled_out(self.G.place_of(r)) and not beyond_bound(m, self.G.place_of(r), wheels, path)]
        since = path - max(float(m.driven_at_accept), self.live_path)
        if not weak and drove and not held and since <= DROVE_LITTLE_M:
            # measured from where the encoders came to since it was last held, not from one such look to the next (Codex q142)
            held_at = (float(m.driven_at_accept), self.live_path)
            if getattr(self, "little_from", None) is None or self.little_from[0] != held_at:
                self.little_from = held_at, self.belief.corr
            came = compose(self.little_from[1], compose(invert(self.stood_at[0]), wheels))

            def there(r):
                at, share = self.G.place_of(r), self.G.share_of(r)
                return (r.status == "refused" and r.reason in (*UNSURE, "few_inliers", "large_residual") and share >= LITTLE_SHARE
                        and share * WRONG_ALL_ALONG > aside and not self.ruled_out(at) and not beyond_bound(m, at, wheels, path)
                        and math.dist(at[:2], came[:2]) <= LOW_SHIFT_M and abs(math.remainder(at[2] - came[2], 2 * math.pi)) <= LITTLE_RAD
                        and not any(s >= LOW_RIVAL * share and not self.G.same_place(q, at) and not self.ruled_out(q)
                                    and not beyond_bound(m, q, wheels, path) for q, s in self.map_elsewhere))

            near = max((r for r in [self.at_belief, *self.weak] if r is not None and there(r)), key=self.G.share_of, default=None)
            if near is not None:
                warn("where_it_drove_to", share=self.G.share_of(near), path_m=round(since, 2), reason=near.reason)
                return near, []
        if not weak:
            return None, others
        # the belief's own, unless another is clearly better (the one place 0.63 m out of the count had such a one beside it)
        best = max(weak, key=self.G.share_of)
        near = weak[0] if self.G.as_good(weak[0], best) else best
        if held and not (drove and self.G.as_good(near, res)):
            return None, others
        if since >= m.cfg.lost_m and not self.goes_on(self.G.place_of(near)):
            return None, others
        warn("too_little_in_view", share=self.G.share_of(near), path_m=round(since, 2), out=self.go_out)
        return near, []

    def saw(self, place) -> None:
        """The map was matched at ``place``."""
        if not self.seen_at or math.dist(place[:2], self.seen_at[-1][:2]) >= SEEN_EVERY_M:
            self.seen_at = [*self.seen_at[-99:], tuple(float(v) for v in place)]

    def goes_on(self, place) -> bool:
        """On the way to a narrow goal with the map unseen for the matcher's whole ``lost_m``: between a trailer's walls the scans
        hold the truck sideways and in heading, along them the wheels alone. Near the goal it drives on; else ``go_out``: to where
        the map was last matched, and in again from there (lead 2026-12-27: given up 6 cm before the place)."""
        from forklift_core.planning.spot_turn import along

        self.go_out = None
        if self.narrow_to is None:
            return False
        if math.dist(place[:2], self.narrow_to[:2]) <= NEAR_END_M and along(place, self.narrow_to):
            return True
        while self.seen_at and math.dist(place[:2], self.seen_at[-1][:2]) < SEEN_EVERY_M:
            self.seen_at.pop()  # there now, and it is not matched: the one before it
        self.go_out = self.seen_at[-1] if self.seen_at else None
        return self.go_out is not None

    def shown_pose(self, s) -> tuple:
        """The place the operator showed, carried by the encoders since the press."""
        b = self.shown[1]
        return b.pose(s) or b.last

    async def look_map(self, m, named, scans, path, rec, come=None):
        """The look asked of the whole map (``goto.localize_map``) and of the ``named`` places; None when it holds
        nowhere. Its places and how well each fits are kept in ``rec``."""
        if getattr(self, "search", None) is None:
            step = getattr(self, "map_yaw_step", None)
            self.search = await self.off_loop(lambda: self.G.MapSearch(
                self.dmap, m.mount, **({} if step is None else {"yaw_step_rad": step})))
            if self.search is None:
                return None  # the session closed meanwhile
        t0 = time.monotonic()
        got = await self.off_loop(lambda: self.G.localize_map(m, self.search, named, scans=scans, driven_m=path, come=come,
                                                              barred=self.ruled_out,
                                                              cancel=lambda: self.p.closed_code is not None or getattr(self, "look_left", False)))
        if got is None:
            return None
        got, status = got
        if getattr(self, "look_left", False):
            rec.update(reason="moved", left_s=round(time.monotonic() - t0, 2))
            return None
        self.at_belief = next((r for n, r in got.tried if n == "scan"), None)
        self.map_elsewhere = [(tuple(float(a) + float(b) for a, b in zip(r.rear, r.correction, strict=True))
                               if r.status == "refused" else r.rear, self.G.share_of(r)) for n, r in got.tried if n == "map"]
        self.weak = [r for n, r in got.tried if n != "scan"]
        rec.update(map=status, map_s=round(time.monotonic() - t0, 2), map_tried=[
            [n, r.status, r.reason, r.stats.get("inlier_fraction"), [round(float(v), 3) for v in r.rear]]
            for n, r in got.tried])
        if got.result is None:
            return None
        rec["seed"] = got.seed
        if named and named[0][0] == "scan":
            if self.G.same_place(got.result.rear, named[0][1]):
                if not any(n == "map" and r.status == "accepted" for n, r in got.tried):
                    self.report["goto"]["warnings"].append({"warning": "map_search_none", "t": time.time(),
                                                            "look_id": rec["look_id"], "status": status})
            else:
                rec["corrected_m"] = round(math.dist(got.result.rear[:2], named[0][1][:2]), 3)
        return got

    async def look_shown(self, m, scans, at, path, rec):
        """The look round the place the operator showed (``goto.localize_shown``); None when it does not hold there --
        the ordinary seeds follow, and the place stays the first one asked until a look is accepted."""
        shown = self.shown_pose(at)
        got = await self.off_loop(lambda: self.G.localize_shown(m, self.dmap, shown, scans=scans, driven_m=path,
                                                                barred=self.ruled_out))
        rec.update(shown=[round(v, 4) for v in shown])
        if got is None:
            return None
        if got.result is None and self.sure:
            return await self.look_told(m, scans, at, path, rec)
        rec["tried_shown"] = [(r.status, r.reason) for _n, r in got.tried]
        if got.result is None:
            rec["reason"] = got.tried[0][1].reason if got.tried else "too_few_points"  # the best place's
            return None
        rec.update(held_shown=not self.ruled_out(got.result.rear), seed="shown")  # one they denied: found elsewhere
        return got

    async def look_told(self, m, scans, at, path: float, rec: dict):
        """The operator's place where no look holds as it has to, here or elsewhere: taken on their word (``goto.fit_round``), or asked once more."""
        shown = self.shown_pose(at)
        fit = await self.off_loop(lambda: self.G.fit_round(m, self.dmap, shown, scans=scans, driven_m=path, sure=self.sure, barred=self.ruled_out))
        if fit is None:
            return None
        res, place, share = fit
        if res is None:
            rec["asks"] = {"pose": [round(float(v), 4) for v in place], "share": round(share, 3)}
            return None
        rec.update(held_shown=True, seed="told")
        return self.G.Localized("told", res)

    def as_told(self, m, believed, scans, path: float):
        """The place taken on the operator's word, for another look from the same stand: held where the scans hold by themselves, else as it is."""
        res = self.G.one_place(m.look(believed, scans, path, commit=False))
        ok = res.status == "accepted" and not self.ruled_out(res.rear)
        return self.G.Localized("scan", res) if ok else self.G.Localized("told", dataclasses.replace(
            res, status="accepted", reason="told", rear=tuple(believed), correction=(0.0, 0.0, 0.0)))

    def keep_best(self, tried, path: float) -> None:
        """Of the looks refused from this stand, the place most of the scans lie on the walls at, for the operator to say whether it is there;
        of those about as good, the one nearest to where the truck was last taken to be (mock 2027-01-02: 0.342 drew one 5.7 m off, 0.337 there)."""
        was = [self.best] if self.best is not None and path - self.best["path"] <= HAND_M else []
        at = [*was, *({"pose": [round(float(v), 4) for v in self.G.place_of(r)], "share": round(float(self.G.share_of(r)), 3), "path": path}
                      for r in tried if r is not None and "inlier_fraction" in r.stats and not self.ruled_out(self.G.place_of(r)))]
        best, last = max(at, key=lambda b: b["share"], default=None), self.belief.last
        if best is not None and last is not None:
            best = min((b for b in at if b["share"] >= self.G.SHOWN_AS_GOOD * best["share"]), key=lambda b: pose_gap(b["pose"], last))
        if best is None:  # nothing to go by at all: where it last was, for them to put right
            at = self.belief.last or (self.shown[1].last if self.shown is not None else next((p for _n, p in getattr(self, "seeds", ())), None))
            best = None if at is None else {"pose": [round(float(v), 4) for v in at], "share": 0.0, "path": path}
        self.best = best

    async def look_again(self, where: str, everywhere: bool = False, gid=None) -> str:
        """A look, and up to LOOK_TRIES - 1 more from the same stand while none is accepted: one refusal does not give a
        goal up (lead 2026-12-22). The stand counts once in ``refused_row``. ``everywhere``: ``look``'s, for each of
        them (Codex loc r2 P1-1: the first got no scans, and the next took the old place alone). No scan coming at all says
        nothing against the place: the truck stands and waits, told on the page, until they come or a person ends it
        (2026-12-24: the goal ended "lost" two minutes after the LiDAR's last scan)."""
        row, k, waited = self.refused_row, 0, None
        while k < LOOK_TRIES:
            # what does not hold is asked of the whole map once a stand: it takes seconds
            st = await self.look(where, whole=k == LOOK_TRIES - 1, everywhere=everywhere)
            self.live_stood(st)
            if st == "no_scans" and getattr(self, "blind", False) and self.p.closed_code is None and self.in_control(self.state()):
                looks = self.report["goto"]["looks"]
                if waited is None:
                    waited = {"warning": "no_scans", "t": time.time(), "goal_id": gid}
                    self.report["goto"]["warnings"].append(waited)
                else:
                    del looks[-2:-1]  # one row for the whole wait
                waited["waited_s"] = round(time.time() - waited["t"], 1)
                bp, permit = self.belief.pose(self.state()), self.state().get("permit") or {}
                word = WAITS_FOR.get(str(permit.get("reason")))
                if gid is not None:  # what only a person ends is told as that
                    await self.status(gid, "looking", pose=None if bp is None else list(bp),
                                      warning=word if word in ("lidar_off", "layer_dead") else "no_scans", waited_s=waited["waited_s"])
                continue
            if st == "left" and self.p.closed_code is None and self.in_control(self.state()):
                if gid is not None:
                    bp = self.belief.pose(self.state())
                    await self.status(gid, "looking", pose=None if bp is None else list(bp))
                k = 0
                continue  # pushed meanwhile: looked for again where it stands then, as from any new stand
            k += 1
            if st == "accepted" or self.p.closed_code is not None or not self.in_control(self.state()):
                return st
        self.refused_row = row + 1
        return st

    async def send_fix(self, gid) -> bool:
        """The look just taken, to the bridge's strict permit (plan (a) 2.4), before the next drive command: an
        accepted fix frames the survey fallback, any other turns its FREE off until the next accepted one. Sent again
        until the bridge has it (a busy bridge keeps the older fix, and the next leg would drive on that: Codex impl
        r1 P1-1), standing meanwhile. Only an ack in FIX_ACK_S counts (r2 P2-1, P2-2: an ``invalid`` may have left the
        older fix, and a late ack is late); False otherwise, or with the truck taken back."""
        fx = self.last_fix
        end = time.monotonic() + FIX_ACK_S
        while self.p.closed_code is None:
            s = self.state()
            bp = self.belief.pose(s)
            rep = await self.status(gid, "looking", pose=None if bp is None else list(bp), fix=fx, warning=getattr(self, "seeks", None),
                                    timeout=max(0.05, min(5.0, end - time.monotonic())))
            if isinstance(rep, dict) and rep.get("t") == "ack":
                return time.monotonic() <= end
            self.report["goto"]["fix_unacked"] = self.report["goto"].get("fix_unacked", 0) + 1
            if time.monotonic() >= end or (rep or {}).get("reason") in (
                    "invalid", "no_goto_lease", "no_lease", "stale_lease"):
                return False
            await self.hold_zero()
            await asyncio.sleep(0.1)
        return False

    # ------------------------------------------------------------------ the place corrected while driving
    def start_live(self) -> None:
        """The matching process, once the truck knows where it is (plan 2026-12-22-goto-live-fix.md)."""
        if self.live is not None or not self.args.live_fix or self.matcher is None:
            return
        from forklift_core.survey.live_fix import LiveFix, MatchApart

        m = self.matcher
        self.live = LiveFix(MatchApart(m.fp, m.mount, m.cfg, m.reference))
        self.report["goto"]["live"] = self.live.rows
        self.live_stood("accepted")  # the look that said where it is came before the process

    def live_stood(self, status: str) -> None:
        """A standing look's answer, whether the goal is corrected on its way or not: the next one may be."""
        live = getattr(self, "live", None)
        if live is None:
            return
        if status == "accepted":
            live.stood(self.belief.corr, self.belief.restarts, self.belief.fix_driven)
        else:
            live.drop()

    @staticmethod
    def fix_heard(task) -> bool:
        if task.cancelled() or task.exception() is not None:
            return False
        rep = task.result()
        return isinstance(rep, dict) and rep.get("t") == "ack"

    def by_hand(self, s) -> None:
        """No goal is driven: the place is corrected all the same while the operator or another program drives, or
        someone carries, the truck -- whoever holds the lease --, so the next goal begins where it is. ``doubt``: why it may be elsewhere, for the loop to stand and look."""
        live = self.live
        if live is None or live.off is not None or not live_wanted(self.args) or self.rivals:
            if live is not None:
                live.idle(time.monotonic())
            return
        moving = not self.standing(s)
        self.live_step(s, every_s=HAND_MOVING_S if moving else HAND_STANDING_S)
        if self.doubt is None and live.misses >= MISSES:
            self.doubt = "matches_refused"

    def live_step(self, s, every_s: float = 1.0) -> dict | None:
        """One command's part of it: the belief corrected by an answer taken (with the ``fix`` for the bridge), or
        ``look``: stand and look."""
        live, b = getattr(self, "live", None), self.belief
        w = wheel_of(s)
        if live is None or w is None or b.corr is None:
            return None
        live.trail.add((s.get("odom_wheel") or {}).get("stamp_s"), w)
        if self.rivals:
            return None  # which of two places it is only a stand tells
        got = live.step(time.monotonic(), b.corr, b.restarts,
                        [(h["stamp_s"], lambda h=h, y=y: self.read_scan(h, y)) for _t, h, y in list(self.p.scans)
                         if h.get("stamp_s") is not None], every_s)
        if live.off is not None and not self.live_told:
            self.live_told = True
            self.report["goto"]["warnings"].append({"warning": "live_fix_off", "t": time.time(), "why": live.off})
        if got is not None and "look" in got:
            self.doubt = got["look"]
        if got is None or "corr" not in got:
            return got
        b.corr, b.fix_driven = got["corr"], got["driven_m"]
        self.live_path = b.path_m - max(0.0, w[4] - got["driven_m"])
        self.live_n += 1
        self.saw(got["rear"])
        stats = {k: v for k, v in got["stats"].items() if isinstance(v, (int, float)) and math.isfinite(v)}
        return {"yaw": got["rear"][2], "fix": {"look_id": f"m{self.live_n}", "status": "accepted", "corr": [float(v) for v in b.corr],
                        "restarts": b.restarts, "driven_m": float(got["driven_m"]), "stamp_s": float(got["stamp_s"]),
                        "ambiguous": False, "moving": True, "stats": stats}}

    # ------------------------------------------------------------------ the observer part
    async def report_localize(self, snap=None, timeout=5.0):
        s = self.state()
        pose = self.belief.pose(s)
        st = "none" if not self.localized else "accepted" if pose is not None else "lost"
        fields = {"map_id": self.dmap.map_id, "area_id": self.dmap.area_id, "status": st, "pose": None if pose is None else [float(v) for v in pose],
                  "in_zone": bool(pose is not None and self.in_zone(pose)),
                  "reason": None if st == "accepted" else ("not_localized" if st == "none" else "encoders_restarted")}
        w = wheel_of(s)
        fields["wheel"] = None if w is None or pose is None else [float(v or 0) for v in w[:4]]
        back = None if w is None else self.free_behind(pose, w, (s.get("odom_wheel") or {}).get("stamp_s"))  # for the pallet tools, which back out straight themselves
        fields["behind"] = None if back is None else [*back, *(float(v or 0) for v in w[:4])]
        fields["look"], fields["taken"] = self.last_look(), self.place_id
        drawn = self.platforms()  # for the pallet tools, which plan their last metres themselves
        fields["platforms"], fields["platforms_unseen"] = [p[:6] for p in drawn], [list(p[6]) for p in drawn]
        fields["platforms_measured"] = [p[7] for p in drawn]
        if st == "accepted" and self.rivals:
            fields["candidates"] = [list(pose), *([float(v) for v in b.pose(s) or b.last] for b in self.rivals)]
            self.drawn = [*zip(fields["candidates"], [self.belief, *self.rivals], strict=True), *self.drawn][:64]
        if snap is not None:
            fields["snap"] = snap
        return await self.send("goto_localize", timeout=timeout, **fields)

    def platforms(self) -> list:
        """The platforms drawn on this map ([x, y, yaw, depth, width, surface, the sides nobody saw, whether the camera measured it], the map
        frame), as the file is now: one drawn or moved on the way counts from the next plan on. A file that does not read is said once, and driven without."""
        from forklift_core.live.site_platforms import read_platforms

        got, why = read_platforms(Path(self.args.drive_map).resolve().parent, self.dmap.map_id)
        if why != self.platforms_why:
            self.platforms_why = why
            if why is not None:
                self.report["goto"]["warnings"].append({"warning": "platforms_unreadable", "why": why, "t": time.time()})
                print(f"PLATFORMS {why}", flush=True)
        return [[*(float(v) for v in p["pose"]), *(float(p[k]) for k in ("depth_m", "width_m", "surface_m")),
                 () if p.get("kept_off") else tuple(p.get("unseen", ())), p.get("measured") is True] for p in got]

    def nearer_for(self, goal: dict, pose, **more):
        """``way_search``'s, of an aisle's goal."""
        from forklift_core.survey.goto import NARROW_TURN_M

        if goal.get("narrow", 0.0) < NARROW_TURN_M:
            return ()
        return [(clear, self.map_for(goal, pose, pad, **more).grid()) for clear, pad in NARROW_LESS]

    def search_for(self, goal: dict, pose, nearer: bool = True):
        """``way_search`` for this goal from ``pose``; close between other pallets on the floor straight out and straight in.
        ``nearer`` False: not with an aisle's lesser rooms."""
        from forklift_core.planning.spot_turn import out_and_in

        if not goal.get("others"):
            return way_search(goal, self.nearer_for(goal, pose) if nearer else ())
        return out_and_in(way_search(goal, self.nearer_for(goal, pose, whole=True) if nearer else ()), self.map_for(goal, pose, whole=True).grid())

    def map_for(self, goal: dict, pose=None, pad_m: float | None = None, whole: bool = False):
        """The map this goal is planned on from ``pose``: the survey's, with the goal's own boxes and the platforms to go round.
        ``pad_m``: ``NARROW_LESS``'s, its walls thinned. Past a side nobody saw a platform may go on (platform_scan.UNSEEN_M): no
        way leads there, but where the truck itself stands. ``whole``: all the room round the other pallets (``others``), however near the truck is."""
        from types import SimpleNamespace

        from forklift_core.survey.goto import NARROW_TURN_M
        from forklift_core.survey.platform_scan import kept_off

        dmap = self.dmap if pad_m is None else self.dmap.thinned()
        if pad_m is None:
            pad_m = NARROW_PAD_M if goal.get("narrow", 0.0) >= NARROW_TURN_M else self.G.AVOID_PAD_M
        if goal.get("avoid"):
            stands = None if pose is None else (pose, outline_for(self.G, self.footprint, goal), planner_for(self.planner, goal).clearance_m)
            dmap = dmap.avoiding(goal["avoid"], pad_m, stands=stands)
        if goal.get("others"):
            to = None if whole or goal.get("yaw") is None or goal.get("goal") is None else (*goal["goal"], goal["yaw"])
            dmap = dmap.round_pallets(goal["others"], None if whole else pose, to, self.footprint, goal.get("outline"),
                                      planner_for(self.planner, goal).clearance_m, min(pad_m, self.G.PALLET_PAD_M))
        drawn = self.platforms()
        if not drawn:
            return dmap
        f = outline_for(self.G, self.footprint, goal)
        parts = [SimpleNamespace(x=p[0], y=p[1], yaw=p[2], depth=p[3], width=p[4], unseen=p[6]) for p in drawn]
        return dmap.round_platforms(kept_off(parts, pose or (1e6, 1e6, 0.0), (f.front_m, f.rear_m, f.half_width_m)), pose, f,
                                    planner_for(self.planner, goal).clearance_m)

    async def snap_for(self, goal: dict):
        pose = self.belief.pose(self.state())
        if pose is None:
            return None
        xy, yaw, planner = goal["goal"], goal.get("yaw"), planner_for(self.planner, goal)
        squared, asked, began = None, (tuple(xy), yaw), time.monotonic()
        if goal.get("beside") and goal.get("avoid") and not goal.get("outline") and yaw is not None and not marked_angle():
            x, y, w, depth, _ = goal["avoid"][-1]  # the pallet it goes to: turned about the middle of its face
            face = x - depth / 2.0 * math.cos(w), y - depth / 2.0 * math.sin(w)
            along = await self.off_loop(lambda: self.G.along_walls(self.dmap, face, yaw, goal["beside"]))
            if along is not None:
                turn, dx, dy = math.remainder(along - yaw, 2 * math.pi), xy[0] - face[0], xy[1] - face[1]
                to = face[0] + dx * math.cos(turn) - dy * math.sin(turn), face[1] + dx * math.sin(turn) + dy * math.cos(turn)
                walls = self.G.said_walls(face, along, goal["beside"])
                room = self.G.room_beside(self.dmap, self.footprint, (*xy, yaw), walls)
                # only for want of room: a pallet that does stand crooked to its walls is come to best as it was marked
                if room < self.G.ALONG_ROOM_M and self.G.room_beside(self.dmap, self.footprint, (*to, along), walls) > room + 0.01:
                    squared, yaw, xy = math.degrees(turn), along, to
        more = {"extra_m": NARROW_EXTRA_M, "budget_s": 2 * NARROW_PLAN_S, "try_s": NARROW_PLAN_S,
                "reach_m": min(self.footprint.rear_m, self.footprint.half_width_m)} if goal.get("narrow") else {}
        if goal.get("turns"):
            more = {**more, "budget_s": 2 * NARROW_PLAN_S, "try_s": NARROW_PLAN_S}
        # with what the forks carry (the goal's outline), and room to leave it backwards (back_m)
        def spot(at, heading, **over):
            return self.G.snap_goal(self.map_for(goal, pose), outline_for(self.G, self.footprint, goal),
                                    planner, pose, tuple(at), heading, clearance_m=planner.clearance_m,
                                    back_m=float(goal.get("back_m") or 0.0),
                                    line_m=float(goal.get("line_m") or 0.0),
                                    plan=self.search_for(goal, pose),
                                    near=bool(goal.get("outline")), **{**more, **over})  # the load's own place: as near as it goes

        whole = more.get("budget_s")  # turned to the walls it leaves a quarter of the time for the place as marked, for where it has no way
        sn = await self.off_loop(lambda: spot(xy, yaw, **({} if squared is None or whole is None else {"budget_s": 0.75 * whole})))
        if squared is not None and sn is not None and sn.pose is None:
            (xy, yaw), squared = asked, None
            sn = await self.off_loop(lambda: spot(xy, yaw, **({} if whole is None else {"budget_s": max(1.0, whole - (time.monotonic() - began))})))
        if sn is None:
            return None
        path = None if sn.plan is None else [[float(x), float(y)] for x, y, *_ in sn.plan.poses[::4]]
        length = None if sn.plan is None else float(sn.plan.length_m)
        free = None
        pallets = goal.get("avoid") or goal.get("outline") or goal.get("back_m")  # a pallet tool's goal: no press on the map makes it
        if yaw is not None and not pallets and length is not None and length > math.dist(pose[:2], sn.pose[:2]) + FREE_SAVES_M:
            # the heading asked costs a detour: what the same spot is without one, for the page to say
            got = await self.off_loop(lambda: self.G.snap_goal(self.map_for({}, pose), self.footprint, self.planner, pose, tuple(xy),
                                                               None, clearance_m=self.planner.clearance_m,
                                                               budget_s=FREE_BUDGET_S))
            if got is not None and got.plan is not None and got.plan.length_m <= length - FREE_SAVES_M:
                free = float(got.plan.length_m)
        return {"goal_id": goal["goal_id"], "pose": None if sn.pose is None else [float(v) for v in sn.pose],
                "moved_m": float(sn.moved_m), "reason": sn.reason, "path": path, "length_m": length, "free_m": free,
                "squared_deg": squared}

    async def run(self):
        p = self.p
        p.relock = False
        p.scans = collections.deque(maxlen=64)
        # compiled while the session opens (seconds after a new source); a first look that comes sooner waits for it
        self.search_ready = asyncio.get_running_loop().run_in_executor(None, get_ready)
        self.search_ready.add_done_callback(search_told)
        await p.open()
        await p.open_media()
        await p.until(lambda s: True, 10, label="first_state")
        resume_here(self, self.state())
        next_look = next_doubt = 0.0
        self.media_kept = asyncio.create_task(keep_media(p))
        while p.closed_code is None:
            s = self.state()
            self.track(s)  # the path is counted while the operator drives too (the matcher's budget)
            g = s.get("goto") or {}
            if self.drop_best(s):
                await self.report_localize()  # the page draws it no more
            place = g.get("place")
            if place and place["place_id"] != self.place_id:
                self.take_place(place, s)
                await self.report_localize()
                next_look = 0.0
            if not self.localized or self.belief.pose(s) is None:
                if self.standing(s) and time.monotonic() >= next_look:
                    st = await self.look("start", everywhere=self.localized)  # the encoders restarted: anywhere
                    self.live_stood(st)
                    await self.report_localize()
                    next_look = time.monotonic() + AGAIN_S.get(st, 2.0)
            else:
                if self.live is None:
                    self.start_live()
                else:
                    self.by_hand(s)
                # the last standing look's path
                rolled = self.belief.path_m - max(self.matcher.driven_at_accept, self.kept_path)
                if ((self.doubt is not None or rolled >= ROLLED_M) and not g.get("goal")
                        and self.standing(s) and time.monotonic() >= next_doubt):
                    st = await self.look("moved", everywhere=True)
                    self.live_stood(st)
                    await self.report_localize()
                    next_doubt = time.monotonic() + (0.0 if st == "left" else DOUBT_S)
            goal = g.get("goal")
            if goal and goal["goal_id"] not in self.asked:
                self.asked[goal["goal_id"]] = time.monotonic()
            if goal and self.localized and goal["goal_id"] not in self.snapped and self.standing(s):
                snap = agreed_spot(s)
                if snap is not None:  # handed over with it, to a client that has ended since
                    self.snapped[goal["goal_id"]] = snap
                else:
                    snap = await self.snap_for(goal)
                    if snap is not None:
                        self.snapped[goal["goal_id"]] = snap
                        await self.report_localize(snap)
            lease = s.get("lease") or {}
            if (goal and g.get("handoff_ok") and lease.get("holder") is None and lease.get("handoff") == "goto"
                    and (self.snapped.get(goal["goal_id"]) or {}).get("pose") is not None):
                self.start_live()  # a goal taken at once after the first look: corrected on its way too
                reply = await p.request("lease_request", handoff="goto")
                if reply is not None and reply.get("t") == "ack":
                    p.lease_id = reply["lease_id"]
                    await self.drive(goal, self.snapped[goal["goal_id"]])
                    p.lease_id = None
                    if self.save is not None:
                        self.save()  # each goal's record on disk at once
                    await self.report_localize()
            if time.monotonic() >= next_look and self.localized:
                await self.report_localize()  # the page keeps a fresh "where it is"
                next_look = time.monotonic() + 1.0
            await asyncio.sleep(0.1)
        self.media_kept.cancel()
        self.report["close_code"] = p.closed_code

    # ------------------------------------------------------------------ driving
    def lost(self, st: str) -> bool:
        """Whether the goal ends here: its looks refused time and again, the way since the last one held too long, or
        the matches and the encoders apart (``live_fix.FAR``) with no look to say which (Codex loc r2 P1-3)."""
        return self.refused_row >= 3 or (st != "accepted" and (
            getattr(self, "doubt", None) == FAR or self.belief.path_m - self._accepted_path() + 0.5 > LOST_M))

    async def fail_limit_end(self, target, has_heading: bool, leg_end: str, blocked: bool = False) -> tuple:
        """``(end, reason, warning)`` once LEG_FAILS_MAX legs in a row got nowhere: arrived short only on a fresh
        standing look inside the promise, never on the encoders' dead reckoning alone (Codex E r4 P1-1: wheels that
        slipped report a path the truck did not make); else failed with the last leg's end."""
        st = await self.look_again("goal")
        s = self.state()
        if not self.in_control(s):  # a STOP during the look (Codex E r5 P2-4)
            return "stopped", "left_teleop", None
        if self.lost(st):
            return "failed", "lost", None  # the main loop's own loss rule (Codex E r5 P2-3)
        got = arrival(self.belief.pose(s), target, has_heading, leg_end) if st == "accepted" else None
        # the scans fit another place too: short of the goal as well, or the caller goes on from a place that may be wrong
        # (Codex on #1111). A leg that ended on the truck's own trouble or on
        # something in the way (``blocked``) keeps its reason: neither is gone on from
        if st == "accepted" and self.rivals and (got is not None or (leg_end in ("stalled", "at_goal") and not blocked)):
            return "failed", "place_ambiguous", None
        if got is not None:
            return got[0], None, got[1]
        if leg_end == "stalled" and blocked:
            return "failed", "way_blocked", None
        return "failed", "goal_missed" if leg_end == "at_goal" else str(leg_end), None

    def short_move(self, pose, held, shorts, grid, footprint, away=False, clearance_m=None, seen=None, far=False):
        """``survey.goto.short_move`` from here, none made from here before; None: none is left. ``away``: what held it stays
        (a wall, cells never seen) -- the other gear is asked for first, as if that one had been held."""
        tried = [m for at, m in shorts if near(at, pose)]
        return self.G.short_move(pose, (-held[0], held[1]) if away else held, tried, grid, footprint, self.bounds,
                                 min(self.planner.curvature_limit_inv_m, self.track_k),
                                 clearance_m=(clearance_m or self.planner.clearance_m) + 0.02, platforms=self.platforms(), seen=seen, far=far)  # the look moves it a little

    def room_for(self, goal, pose, footprint):
        """Whether the map has room for the outline at all of some poses: its walls, the goal's own boxes and the platforms, as a short move
        asks. Not read: for none."""
        from forklift_core.planning.geometry import Rectangle
        from forklift_core.planning.grid_collision import make_checker

        try:
            low = [Rectangle(p[0], p[1], p[3], p[4], p[2]) for p in self.platforms()]
            checker = make_checker(low, footprint, self.bounds, self.map_for(goal, pose).grid())
        except Exception as e:  # noqa: BLE001 -- what held it is told all the same
            self.report["goto"]["warnings"].append({"warning": "held_unsaid", "why": repr(e), "t": time.time(), "goal_id": goal.get("goal_id")})
            return lambda poses: False
        return lambda poses: all(checker.free(q, 0.0) for q in poses)

    async def status(self, goal_id, phase, **f):
        return await self.send("goto_status", goal_id=goal_id, phase=phase, **f)

    def leg_state(self, s):
        """The state the tour driver reads: the pose is the belief (map frame); the applied curvature is the wheel's
        estimate (what the steering settles on), not the motor's (plan D3)."""
        pose = self.belief.pose(s)
        out = {**s, "applied": applied_through(self.steer, self.push, self.q_sent, s, GOTO_SETTLE_RAD[0])}
        if pose is not None:
            out["pose"] = {**(s.get("pose") or {}), "x_m": pose[0], "y_m": pose[1], "yaw_rad": pose[2]}
        else:
            out["pose"] = None
        return out

    def turn_cap_mps(self, k_wheel_target: float) -> float | None:
        """The speed the bridge still places a scan at while turning (``link_drive.turn_cap_mps``)."""
        return turn_cap_mps(self.steer, self.vehicle.steering, self.state().get("scan_turn"), k_wheel_target)

    def report_async(self, gid, phase, **f) -> bool:
        """A progress report off the leg loop: the commands keep their 0.3 s life while it is answered (P2-15)."""
        if self.status_task is not None and not self.status_task.done():
            return False  # the previous one still out: this one is skipped (the next comes in 0.5 s)
        self.status_task = asyncio.ensure_future(self.status(gid, phase, **f))
        return True

    def motor_ratio(self, k_wheel: float) -> float:
        """The curvature ratio to send for a wheel curvature: the motor angle the link needs for it (``q_sent``), past it
        by what the motor is short (steer_push.py)."""
        self.q_sent, ratio = motor_command(self.steer, self.push, self.vehicle.steering, self.state(), k_wheel,
                                           self.going, time.monotonic())
        return ratio

    async def enter(self) -> str | None:
        p = self.p
        await p.request("mode_request", to="PAUSED")
        await p.until(p.standing, 20, label="standing_before_teleop")
        entered = None
        for _ in range(60):
            entered = await p.request("mode_request", to="TELEOP")
            if entered is None or (entered.get("reason") not in ("not_stopped", "no_feedback:rear_axle_speed")
                                   and entered.get("detail") != "pacing"):
                break
            await asyncio.sleep(0.5)
        if not entered or entered.get("t") != "ack":
            return "teleop_refused"
        arm = await p.request("arm")
        p.arm_gen = (arm or {}).get("arm_gen", 0)
        if not arm or arm.get("t") != "ack":
            # no end of the goal: a refusal passes, and the first leg's driver arms again (docs/validation/
            # 2026-12-23-keep-going-audit.md item 4)
            self.report["goto"]["warnings"].append({"warning": "arm_refused", "t": time.time(),
                                                    "reason": (arm or {}).get("reason")})
        return None

    def in_control(self, s):
        return s.get("mode") == "TELEOP" and (s.get("lease") or {}).get("holder") == self.p.client_id

    def leaves(self, permit, pose, goal: dict) -> bool:
        """``may_leave``; between an aisle's walls what is seen beside one is the wall."""
        if not may_leave(permit) or not goal.get("narrow"):
            return may_leave(permit)
        return not seen_wall(permit, pose, self.dmap.wall_points())

    async def drive(self, goal: dict, snap: dict):
        import numpy as np
        from survey_tour import TourDriver, arm_if_asked

        from forklift_core.planning.geometry import Pose2D
        from forklift_core.survey.link_drive import LOOKAHEAD_M

        usual = planner_for(self.planner, goal)

        p, gid = self.p, goal["goal_id"]
        target = tuple(snap["pose"])
        has_heading = goal.get("yaw") is not None
        rec = {"goal_id": gid, "goal": goal["goal"], "target": list(target), "avoid": goal.get("avoid") or [], "others": goal.get("others") or [],
               "outline": goal.get("outline"), "legs": [], "end": None,
               "cruise_mps": cruise_mps(goal) if self.args.cruise_mps is None else self.args.cruise_mps}
        self.narrow_to, self.go_out, shut_in = target if goal.get("narrow") else None, None, False
        footprint = outline_for(self.G, self.footprint, goal)  # for the first plan and every one after it
        self.held = None  # what was seen in the way where a leg was last held
        self.report["goto"]["goals"].append(rec)
        given = time.monotonic()
        self.seeks = None
        await self.status(gid, "planning")
        why = await self.enter()
        end, reason = (None, None) if why is None else ("failed", why)
        last_status = 0.0
        fails = goal_stands = 0
        look_path0 = self.belief.path_m
        last_leg_end, warning = None, None
        live = getattr(self, "live", None) if live_wanted(self.args) else None
        rec.update(live_fix=live is not None,
                   live_ready=live is not None and live.off is None and live.matcher.ready, began_s=time.monotonic(), stands=0)
        planner = usual  # reverse discouraged for the rest of the goal once backing was refused unseen
        waits_out, leaves = False, True  # leaves: what held the last leg may walk off
        bars, way, blocked_legs = [], None, 0  # where the permit held a leg and in which gear: left out of the goal's plans
        beside_of = None  # what held it last, between walls: ``beside_at``
        shorts, no_way, held_turn, in_row = [], None, 0, 0  # the short moves made since a leg last got on; where there was no way round
        looked_from = None  # (the plan, what it is a plan of, how far along it) where a leg stood only to look
        rec["searches"], freed = [], 0  # freed: short moves that got it out
        # where the goal's time went, one line in the log at its end: seconds since it began
        asked = getattr(self, "asked", {}).get(gid)
        marks = {"entered": time.monotonic()}
        while end is None and p.closed_code is None:
            self.go_out = None
            st = await self.look_again("goal", everywhere=not rec["legs"], gid=gid)
            told = await self.send_fix(gid)
            s = self.state()
            if last_leg_end is not None and not self.in_control(s):  # a STOP during the look (Codex E r5 P2-4)
                end, reason = "stopped", "left_teleop"
                break
            if not told:  # no leg is driven on a look the bridge's permit does not know
                end, reason = "failed", "fix_not_sent"
                break
            marks.setdefault("placed", time.monotonic())
            pose = self.belief.pose(s)
            if st == "accepted" and self.corrected_m() is not None:
                await self.report_localize()  # the page says how far it was put right
            got = arrival(pose, target, has_heading, last_leg_end) if st == "accepted" else None
            if got is not None and self.rivals:
                # the same scans fit another place too: at one of them this is not the goal (Codex impl r3 P2-1: an
                # arrival said 4 m from it)
                end, reason = "failed", "place_ambiguous"
                break
            if got is not None:
                end, warning = got
                break
            if st == "accepted" and self.rivals and "map" in self.report["goto"]["looks"][-1]:
                # lost and found at more than one place: the operator says which, before the truck goes on
                end, reason = "failed", "place_ambiguous"
                break
            if self.lost(st) or (st != "accepted" and not rec["legs"]):  # none sets out from a place not seen
                end, reason = "failed", "lost"
                break
            if pose is None:
                end, reason = "failed", "no_belief"
                break
            if way is not None:  # at the pose this look gives, not the one the leg believed it stopped at
                rec["legs"][-1]["blocked_way"] = [*(float(v) for v in pose), way]
                near_by = NARROW_BAR if goal.get("turns") or goal.get("narrow", 0.0) >= self.G.NARROW_TURN_M else ()
                bars.append((*rec["legs"][-1]["blocked_way"], *near_by))
                way = None
            # reverse discouraged found nothing in time: once more at the usual cost (Codex E r5 P2-1). No way round what
            # blocked it: forgotten and planned once more -- it may have been a person (lead 2026-12-22)
            costs = (planner,) if planner is usual else (planner, usual)
            out = None if shut_in else self.go_out  # this leg's end: out to where the map is seen, before the goal
            aim = target if out is None else out
            grid = self.map_for(goal, pose).grid()  # with the platforms as they are drawn now
            search = self.search_for(goal, pose)
            search = search if full_bend() else self.G.bend_to_spare(search, self.search_for(goal, pose, nearer=False))
            nudge, late, again = None, False, False  # again: a way held here before, driven once more
            plan = None
            to = aim, planner, self.dmap.area_id, [list(p) for p in self.platforms() or ()]  # a platform drawn meanwhile: planned anew
            if looked_from is not None and looked_from[1] == to and not bars and out is None:
                plan = rest_of(looked_from[0], looked_from[2], pose)
            rest = plan is not None
            for left_out, cost in [] if rest else [(b, c) for b in ((tuple(bars), ()) if bars else ((),)) for c in (*costs, None)]:
                if cost is None:  # with the bars: run out of time, once more with twice the time before they are forgotten
                    if not left_out or not late:
                        continue
                    cost = usual
                began, limit_s = time.monotonic(), (NARROW_PLAN_S if strokes(goal) else self.args.plan_s) * (2 if late else 1)
                plan = await self.off_loop(lambda pose=pose, left_out=left_out, cost=cost, grid=grid, s=limit_s, search=search: search(
                    Pose2D(*pose), Pose2D(*aim), (), footprint, self.bounds, cost, occupancy=grid,
                    deadline=time.monotonic() + s, barred=left_out))
                rec["searches"].append({"leg": len(rec["legs"]), "bars": len(left_out), "status": getattr(plan, "status", None),
                                        "bend": None if plan is None or not plan.success else round(float(abs(plan.curvatures_inv_m).max(initial=0.0)), 3),
                                        "s": round(time.monotonic() - began, 2), "limit_s": limit_s})
                # (between walls there is hardly another way: 72 s went by at a trailer's door looking for one, HIL 2026-12-27)
                late = bool(left_out) and getattr(plan, "status", None) == "timeout" and not late and not goal.get("narrow")
                if plan is not None and plan.success:
                    waits_out = bool(bars) and not left_out  # no way round: the leg stands as long as any other
                    again = waits_out and no_way is not None and near(pose, no_way)
                    if waits_out:
                        # forgotten once here already and held again: a short move first, the way is planned anew from
                        # its end (HIL 2026-12-25: the same 6 m way back three times, with room straight back and ahead)
                        # -- and the way itself again after every third, what held it may be gone
                        # (a wall does not leave: the short move at once, lead 2026-12-25; the way itself once from its end)
                        made = [m for at, m in shorts if one_stand(at, pose, max(self.G.SHORT_M))]
                        walled = not leaves and goal.get("narrow") and len(made) >= WALL_SHORTS
                        if goal.get("turns"):
                            # the last resort of one with hardly any room, short moves in itself: held twice at one place with no way round,
                            # whoever asked is told (HIL 2027-01-01: seven legs, four goals, 600 s on one spot)
                            if again:
                                end, reason = "failed", "way_blocked"
                        elif (again or not leaves and not in_row) and in_row < 3:
                            farther = walled and not any(m[2] > max(self.G.SHORT_M) for m in made)  # once; with no room for it as many short ones again
                            for far in (False,) if not walled else () if not farther else (True, False)[:1 + (len(made) < 2 * WALL_SHORTS)]:
                                nudge = self.short_move(pose, (bars[-1][3], held_turn), shorts, grid, footprint, away=not leaves,
                                                        clearance_m=usual.clearance_m, seen=beside_of, far=far)
                                if nudge is not None:
                                    break
                            if nudge is None and again and not leaves and goal.get("narrow"):
                                # a wall, no way round, no move left, the way tried twice: whoever asked plans anew at once
                                end, reason = "failed", "way_blocked"
                            again = nudge is not None or bool(in_row)
                        no_way = pose
                    if nudge is not None:
                        plan, move = nudge
                        shorts.append((pose, move))
                        waits_out = False
                    else:
                        bars = list(left_out)
                        waits_out = waits_out and not again  # stood here for its whole time already
                    break
            if end is not None:
                break
            if (plan is None or not plan.success) and rec["legs"] and getattr(plan, "status", None) == "invalid_start":
                # too near something for any plan to begin where it stands (the look moved it, or a short move)
                nudge = self.short_move(pose, (rec["legs"][-1]["gear"], 0), shorts, grid, footprint, clearance_m=usual.clearance_m)
                if nudge is not None:
                    plan, move = nudge
                    shorts.append((pose, move))
                    waits_out = again = False
            if out is not None and (plan is None or not plan.success):
                shut_in = True  # no way out to there: on to the goal by the wheels' place
                continue
            in_row = 0 if nudge is None else in_row + 1
            if plan is None or not plan.success:
                end, reason = "failed", "no_path" if plan is None or plan.status != "timeout" else "plan_timeout"
                break
            limits = s.get("limits") or {}
            stall_s = self.args.stall_s if nudge is None else min(self.args.stall_s, 2 * BLOCKED_STALL_S)  # held by anything
            driver = TourDriver(np.asarray(plan.poses), np.asarray(plan.directions),
                                np.asarray(plan.curvatures_inv_m), forward_mps=float(limits.get("forward_mps", 0.5)),
                                cusp_release_s=CUSP_RELEASE_S,
                                reverse_mps=float(limits.get("reverse_mps", 0.25)), kappa=self.track_k,
                                cruise_mps=rec["cruise_mps"], stall_s=stall_s, waypoints=None,
                                lookahead_m=LOOKAHEAD_M, goal_tolerance_m=GOAL_TOLERANCE_M,
                                steer_tolerance=GOTO_CURVATURE_OFF_INV_M, steer_settle_rad=math.inf,
                                held_cusp_m=HELD_CUSP_M if strokes(goal) else None)
            driver.start(time.monotonic())
            marks.setdefault("planned", time.monotonic())
            leg_end, path0, yaw0 = None, self.belief.path_m, pose[2]
            restarts0 = self.belief.restarts
            seq_seen, seq_at = None, time.monotonic()
            seq_was = seq_at
            held, passing = None, self.G.GoalPass(aim, has_heading or out is not None, *(self.G.LOADED_PASS if out is None and goal.get("outline") else ()))
            self.q_sent, sent, settle = None, None, SteerSettle(*GOTO_SETTLE_RAD)  # this leg's steering settles on its own target
            self.push, self.going, short = SteerPush(), False, False
            waits = driver.steer_tolerance, driver.steer_settle_rad
            path_xy = [[float(x), float(y)] for x, y, *_ in plan.poses[::4]]
            waiting = Waiting()
            stood, early = HeldStand(BLOCKED_STALL_S), False  # early: ended for what holds its way before --stall-s
            # a correction taken on the way the bridge has not acknowledged; the one in the report out; the last one tried
            fix_out = fix_sent = fix_tried = None
            fix_at = 0.0
            while leg_end is None and p.closed_code is None:
                await asyncio.sleep(0.05)
                s = self.state()
                if s.get("state_seq") != seq_seen:
                    seq_seen, seq_at = s.get("state_seq"), time.monotonic()
                elif time.monotonic() - seq_at > STATE_LOST_S:
                    leg_end = "state_stale"  # the goal ends (r2 P2-6): a new standing look first, no old leg resumed
                    break
                elif time.monotonic() - seq_at > STATE_STALE_S:
                    await p.teleop(0.0, 0.0, True)  # no new state: zero on the fresh tick (Codex BC r1 P1-6)
                    self.push.restart()
                    held = None if held is None else {**held, "sent": 0.0}
                    continue
                self.track(s)
                if not self.in_control(s):
                    leg_end = "left_teleop"
                    break
                if wheel_of(s) is None or wheel_of(s)[3] != restarts0:
                    leg_end = "encoders_restarted"
                    break
                # with a new state only: the tour driver answers no other, and the two must see one place
                was = self.belief.pose(s)
                now_fix = self.live_step(s) if live is not None and seq_at > seq_was else None
                seq_was = seq_at
                if now_fix is not None and "fix" in now_fix:
                    fix_out = now_fix["fix"]
                    path0, yaw0 = max(path0, self.live_path), now_fix["yaw"]  # from the scan on, not from its answer
                    if math.isfinite(passing.best_m):  # the correction is no way driven past the goal
                        x, y, _ = self.belief.pose(s)
                        passing.best_m += math.hypot(x - target[0], y - target[1]) - math.hypot(
                            was[0] - target[0], was[1] - target[1])
                elif now_fix is not None:
                    leg_end = "look"
                    break
                ls = self.leg_state(s)
                # a motor that moves no further: its wheel's curvature is not the path's, and waiting changes nothing
                # -- the tracker works the difference off as it drives (its pose is the belief's, off the encoders)
                as_is = self.push.as_is
                driver.steer_tolerance, driver.steer_settle_rad = (math.inf, math.inf) if as_is else waits
                q = s.get("steering_rad")
                if as_is and q and not short:
                    short = True
                    self.report["goto"]["warnings"].append({
                        "warning": "steer_short", "t": time.time(), "goal_id": gid, "leg": len(rec["legs"]),
                        "wanted_deg": round(math.degrees(self.q_sent), 2),
                        "stood_deg": round(math.degrees(sum(q) / len(q)), 2),
                        "push_deg": round(math.degrees(self.push.push), 2)})
                early = stood.over(time.monotonic(), held_way(s.get("permit"), held) is not None and not (
                    waits_out and self.leaves(s.get("permit"), self.belief.pose(s), goal)),
                                   self.belief.path_m)
                driver.stall_s = 0.0 if early else stall_s
                if held_kind(s.get("permit"), held)[1] == "wheel_held":  # it stood its time already, armed or not
                    driver.events.append({"event": "stalled", "t": time.time(), "permit": s["permit"]})
                    leg_end, early = "stalled", True
                    break
                new, done = driver.step(time.monotonic(), ls)
                if done is not None:
                    leg_end = done
                    early = early and done == "stalled" and driver.drivable_idle <= self.args.stall_s  # its own time too
                    break
                bp = self.belief.pose(s)
                since = self.belief.path_m - path0
                if "rolled" not in marks and self.belief.path_m - look_path0 >= 0.01:
                    marks["rolled"] = time.monotonic()
                if bp is not None and (since >= self.args.look_m
                                       or abs(math.remainder(bp[2] - yaw0, 2 * math.pi)) >= math.radians(
                                           self.args.look_deg)):
                    leg_end = "look"
                    break
                if bp is not None and passing.step(bp):
                    leg_end = "at_goal"  # stand and look here; the look judges the arrival
                    break
                v = s.get("rear_axle_speed_mps") or 0.0
                if self.belief.path_m - self._accepted_path() + v * v / 0.6 + 0.02 >= LOST_M:
                    leg_end = "look"  # stand and look before the loss budget runs out (PR-A, Codex A r3)
                    break
                await arm_if_asked(p, driver)
                if new is not None:
                    sent = new  # what the driver last decided: a disarm's zero stays zero until it decides again
                    # (Codex BC r2 P1-4 -- its own command keeps the pre-disarm one)
                cmd = sent
                if cmd is not None:
                    sr, kr = cmd
                    intent = sr
                    mr = self.motor_ratio(kr * self.track_k)
                    cap = self.turn_cap_mps(kr * self.track_k)
                    fwd = float(limits.get("forward_mps", 0.5) if sr >= 0 else limits.get("reverse_mps", 0.25))
                    sr = rolling(sr, fwd)
                    if cap is not None and fwd > 0:
                        sr = math.copysign(min(abs(sr), cap / fwd), sr)  # turns slow down with the scan placement
                    q = s.get("steering_rad")
                    off = abs(float(sum(q) / len(q)) - self.q_sent) if q else 0.0
                    if not settle.allow(intent, off, self.push.as_is):
                        sr = 0.0
                    held = {"intent": round(intent, 3), "kappa": round(kr * self.track_k, 3), "sent": round(sr, 3),
                            "turn_cap_mps": None if cap is None else round(cap, 3), "steer_off_rad": round(off, 4),
                            "steer_settled": settle.settled, "steer_push_rad": round(self.push.push, 4),
                            "steer_short": short}  # why a leg stood, read from its record
                    self.going = sr != 0.0
                    await p.teleop(sr, mr, True)
                if fix_sent is not None and self.status_task.done():
                    # the bridge draws the map's walls by it: sent again until it has it, or a newer one is taken
                    if fix_sent is fix_out and self.fix_heard(self.status_task):
                        fix_out = None
                    fix_sent, fix_at = None, time.monotonic()
                if bp is not None and (time.monotonic() - last_status >= STATUS_EVERY_S or (
                        fix_out is not None and (fix_out is not fix_tried or time.monotonic() - fix_at >= 0.2))):
                    last_status = time.monotonic()
                    rem = math.hypot(bp[0] - target[0], bp[1] - target[1])
                    q = s.get("steering_rad")
                    word, waited_s = waiting.told(time.monotonic(), s.get("permit"), held)
                    warn = (word if word is not None else "near_slow" if slow_for(s.get("permit"), held) else "steer_short" if short else "steer_estimate" if q and self.steer.estimate_only(float(sum(q) / len(q))) else None)
                    fix = {} if fix_out is None else {"fix": fix_out}
                    if self.report_async(gid, "driving", remaining_m=rem, path=path_xy, pose=list(bp), warning=warn, waited_s=waited_s, **fix):
                        fix_sent = fix_tried = fix_out
            if nudge is not None and leg_end == "arrived" or out is not None and leg_end in ("arrived", "at_goal"):
                leg_end = "look"  # its own end, not the goal's
            looked_from = (plan, to, float(driver.best)) if leg_end == "look" and nudge is None and out is None and driver.best > 0.0 else None
            rec["legs"].append({"end": leg_end, "length_m": float(plan.length_m), "progress_m": float(driver.best), "out": out, "rest": rest,
                                "short_move": None if nudge is None else list(nudge[1]),
                                "events": driver.events[-6:], "last_command": held,
                                "steer_push_top_deg": round(math.degrees(self.push.top), 2), "reverse_penalty": planner.reverse_penalty,
                                "gear": int(plan.directions[0])})
            if leg_end == "stalled" and planner is usual and backing_refused_unseen(driver.events):
                planner = dataclasses.replace(usual, reverse_penalty=REVERSE_AVOID_PENALTY)
            way = blocked_way(driver.events, held) if leg_end == "stalled" else None
            if leg_end == "stalled":  # a short move's too: somebody may have stepped in since
                self.held = held_thing(next((e for e in reversed(driver.events) if e.get("event") == "stalled"), {}).get("permit"))
                self.held_path = self.belief.path_m
            elif self.held is not None and self.belief.path_m - self.held_path > 0.03:
                self.held = None  # driven on from there
            if nudge is not None:
                way = None  # the place's bar is there already; no short move counts as a way tried
            elif way is not None:
                held_by = next(e for e in reversed(driver.events) if e.get("event") == "stalled").get("permit")
                leaves = self.leaves(held_by, self.belief.pose(self.state()), goal)
                beside_of = beside_at(held_by) if goal.get("narrow") and not leaves else None
                held_turn = int(np.sign(round((held or {}).get("kappa") or 0.0, 2)))
            blocked_legs += way is not None and not again
            if nudge is not None and driver.best > 0.05 and freed < BLOCKED_LEGS_MAX:
                blocked_legs, freed = max(0, blocked_legs - 1), freed + 1  # out of there: the next may be held once more
            at = self.belief.pose(self.state())
            # back at where it was held is no way got on (HIL 2027-01-01, a trailer's door: 0.4 m back and the same 0.4 m on, 11 times)
            back_there = way is not None and at is not None and any(
                one_stand(at, was, max(self.G.SHORT_M)) if goal.get("narrow") else near(at, was) for was, _ in shorts)
            if nudge is None and driver.best > SHORTS_ANEW_M and not back_there:
                shorts, no_way = [], None if way is None else no_way
            rec["legs"][-1]["blocked_way"] = None if way is None or at is None else [*(float(v) for v in at), way]
            last_leg_end = leg_end
            rec["stands"] += 1
            if live is not None:
                live.drop()  # an answer still out is of a leg that is over
            # a leg that ended without its look and without progress counts; LEG_FAILS_MAX in a row give the truck
            # back with that reason (Codex BC r1 P2-16)
            # (one ended early for what blocks it is no such try: its way may be driven again, for as long as before)
            # (nor is one that stood for want of scans: the look waits for them)
            blind = leg_end == "stalled" and unseen_now(driver.events)
            if blind and nudge is not None:
                shorts.pop()  # not tried: no scan judged it
            fails = 0 if leg_end in ("look", "at_goal") or driver.best > 0.10 else fails + (not early and not blind and nudge is None and not again)
            # a stand at the goal the look then puts elsewhere is driven on from, but not for ever (lead 2026-12-22)
            goal_stands += leg_end == "at_goal"
            if leg_end == "state_stale":
                # no state for STATE_LOST_S: nothing confirms the truck stands -- a STOP at once, then the truck is
                # given back without waiting on standing (Codex BC r3 P2-3)
                await p.request("stop", source="goto_state_lost")
                end, reason = "failed", "state_stale"
                break
            if not await self.hold_standing(15.0):
                end, reason = "failed", "not_standing"
                break
            marks["stood"] = time.monotonic()
            if leg_end == "left_teleop":  # a STOP or a lost lease before any fail count (Codex E r4 P2-4)
                end, reason = "stopped", leg_end
                break
            if leg_end == "disarmed":  # armed again and again for the driver's whole limit: no other leg changes that
                end, reason = "failed", leg_end
                break
            if fails >= LEG_FAILS_MAX or goal_stands >= GOAL_STANDS_MAX or blocked_legs >= BLOCKED_LEGS_MAX:
                end, reason, warning = await self.fail_limit_end(target, has_heading, leg_end, way is not None)
                break
            bp = self.belief.pose(self.state())
            # the truck stays drawn where the client believes it while it stands and looks (Codex E r4 P2-5)
            self.seeks = "way_again" if leg_end == "stalled" and not blind else None  # told until the next leg drives
            await self.status(gid, "looking", pose=None if bp is None else list(bp), warning=self.seeks)
        self.narrow_to = self.go_out = None
        if end == "failed" and reason in ("lost", "no_belief", "not_standing", "state_stale"):
            # Codex BC r1 P1-7: a lost belief is no start for the next goal -- a new standing look must accept first
            self.localized, self.lost_at = False, self.belief.path_m
        s = self.state()
        pose = self.belief.pose(s)
        rec["end"], rec["reason"], rec["warning"] = end or "closed", reason, warning
        rec["ended_s"] = time.monotonic()
        rec["times_s"] = goal_times(given, marks, rec["ended_s"], asked)
        with contextlib.suppress(OSError, ValueError):  # a log that is gone ends no goal (Codex P2)
            print(f"goto_drive: {gid} {rec['end']} · " + " · ".join(
                f"{TIMES_SAID[k]} {v:.1f}" for k, v in rec["times_s"].items()) + " (s)", flush=True)
        rec["belief_error_m"] = None if pose is None else math.hypot(pose[0] - target[0], pose[1] - target[1])
        rec["look_path_m"] = self.belief.path_m - look_path0
        if reason not in ("state_stale", "not_standing"):  # waited for already, to the end: the page is told now
            await self.hold_standing(15.0)
        if p.closed_code is None and self.in_control(self.state()):
            await p.request("mode_request", to="PAUSED")
        blocked = {}
        if reason == "way_blocked":
            blocked = {"behind_m": self.behind_m()}
            if self.held is not None and pose is not None:
                try:
                    blocked["held"] = rec["held"] = by_hand(self.held, pose, self.dmap.wall_points(), footprint, blocked["behind_m"], bool(goal.get("narrow")),
                                                                 self.room_for(goal, pose, footprint))
                except Exception as e:  # noqa: BLE001 -- words for a person: without them the goal ends as it did, its lease given back
                    self.report["goto"]["warnings"].append({"warning": "held_unsaid", "why": repr(e), "t": time.time(), "goal_id": gid})
        await self.status(gid, "arrived" if end == "arrived" else "failed" if end == "failed" else "stopped",
                          reason=reason, error_m=rec["belief_error_m"], pose=None if pose is None else list(pose),
                          warning=warning, **blocked)
        if not self.localized:
            # before the goal ends on the page: it must not read as found meanwhile. The truck is given back either way
            with contextlib.suppress(Exception):
                await asyncio.wait_for(self.report_localize(timeout=0.3), 0.3)  # the sending too
        if p.closed_code is None and p.lease_id is not None:
            await p.request("lease_release")

    def _accepted_path(self):
        m = self.matcher
        return 0.0 if m is None else max(float(m.driven_at_accept), self.live_path, self.kept_path)

    async def hold_standing(self, limit_s):
        stand_by, s = StandBy(limit_s), None
        while stand_by.left(s) and self.p.closed_code is None:
            await self.hold_zero()
            s = self.state()
            self.belief.track(s)
            if self.standing():
                return True
            await asyncio.sleep(0.05)
        return False


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--drive-map", type=Path, required=True)
    ap.add_argument("--report", type=Path, required=True)
    ap.add_argument("--here", type=Path, default=None,
                    help="where the last session on this map left the truck: tried first, and kept up to date")
    ap.add_argument("--vehicle", type=Path, default=REPO / "config" / "real" / "vehicle.yaml")
    ap.add_argument("--steer-link", type=Path, default=REPO / "config" / "real" / "steer_link.yaml")
    ap.add_argument("--q-max-deg", type=float, default=30.0,
                    help="the motor command limit (PR-A: the mechanism's ends; beyond 15 deg the table is an estimate)")
    ap.add_argument("--footprint", type=float, nargs=3, default=(1.29, 0.17, 0.36), metavar=("FRONT", "REAR", "HALF"))
    ap.add_argument("--clearance-m", type=float, default=0.10)
    ap.add_argument("--cruise-mps", type=float, help="m/s at most over the map (default: cruise_mps(), by what is carried)")
    ap.add_argument("--look-config", type=Path, default=REPO / "config" / "real" / "goto_look.yaml")
    ap.add_argument("--look-m", type=float, default=2.5)
    ap.add_argument("--look-deg", type=float, default=35.0)
    ap.add_argument("--live-fix", action=argparse.BooleanOptionalAction, default=True,
                    help="correct the place once a second while driving; off: only standing looks, every --look-m")
    ap.add_argument("--plan-s", type=float, default=8.0)
    ap.add_argument("--stall-s", type=float, default=30.0)
    ap.add_argument("--time-s", type=float, default=None, help="end after this many wall seconds (tests)")
    args = ap.parse_args(argv)
    if not os.environ.get(TOKEN_ENV):
        print(f"goto_drive: {TOKEN_ENV} is not set (the bridge starts this client)", file=sys.stderr)
        return 2
    import teleop_site_map
    from live_console_probe import Probe

    from forklift_core import kernels
    from forklift_core.plant import steer_link as sl
    from forklift_core.plant.real_vehicle import load_real_vehicle

    kernels.prefer_fast()  # each grid's distance table: the reference's cells, 4 times faster
    dmap, seeds, _meta = load_drive_map(args.drive_map, teleop_site_map.rear_offset_from(args.vehicle))
    if args.here is not None:
        seeds = here_seed(args.here, dmap.map_id) + seeds
    report: dict = {"tool": "goto_drive.py", "map_id": dmap.map_id, "area_id": dmap.area_id}
    p = Probe(args.port, report)
    p.client_id = f"goto-{os.getpid()}"
    client = GotoClient(p, args, dmap, seeds, sl.load(args.steer_link), load_real_vehicle(args.vehicle))

    async def go():
        if args.time_s is None:
            await client.run()
        else:
            try:
                await asyncio.wait_for(client.run(), timeout=args.time_s)
            except asyncio.TimeoutError:
                report["end"] = "time"

    def save():
        tmp = args.report.with_suffix(".tmp")
        tmp.write_text(json.dumps(report, indent=1, default=str), encoding="utf-8")
        tmp.replace(args.report)

    client.save = save

    def ended(_sig, _frame):
        raise KeyboardInterrupt  # the bridge ends its child with SIGTERM: the report is still written

    signal.signal(signal.SIGTERM, ended)
    try:
        asyncio.run(go())
        why = f"연결이 끊김({p.closed_code})"
    except KeyboardInterrupt:
        report["end"] = why = "terminated"
    except BaseException as exc:
        why = report["error"] = f"{type(exc).__name__}: {exc}"[:200]
        raise
    finally:
        if client.live is not None:
            client.live.close()
        with contextlib.suppress(OSError):  # for the console's page, which starts it again: the report itself is long
            args.report.with_suffix(".end").write_text(why, encoding="utf-8")
        save()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
