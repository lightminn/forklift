"""From near a pallet to the forks in it on the camera alone (docs/plans/2026-12-22-pallet-align-insert.md, D2-D7): what
to do next, the plan to the stand before the face, and the two watches on the way in and back out. No clock, no camera, no
truck here: ``tools/hwday/pallet_go.py`` drives by it and ``tools/pallet_align_sim.py`` measures it.

Poses are the rear axle's in the pallet's frame: the face's centre at (0, 0), the way in along +x, metres and radians."""

from __future__ import annotations

import math
import statistics
import time
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
from forklift_core.mission.insert_follow import bend_to_middle
from forklift_core.planning.geometry import Bounds, Footprint, FootprintCollisionChecker, Pose2D, Rectangle
from forklift_core.planning.hybrid_astar import PlannerConfig, plan_hybrid_astar

STAND_TIP_M = 0.28  # the tips before the face at the stand (the lens at 0.61 m, the 2026-12-21 first stand)
FAR_MORE_M = 0.05  # a rough look's stand is this much farther off: it reads the face up to 7 cm too far (2026-12-22, 1.72 m);
# with 0.10 the near reader does not read it from there and a drive more is needed (pallet_align_sim.py: 5 of 60 not in, 0.05: 1)
STAND_MAX_TIP_M = 0.43  # the way in starts no farther than this: from the rough look's stand too, once a look there is sure
NEAR_TIP_M = 0.13  # and stands once more here to look (nearer, the camera loses the floor)
SHORT_M = 0.055  # the forks this much short of their way in are in: 22 of 27.5 cm, the pallet's middle is at 15
NEAR_BAND_M = 0.05  # within this past NEAR_TIP_M it is that stand
GAP_GO_M, GAP_NEAR_M = 0.010, 0.012  # m beside the blades a straight way in leaves: to start from the stand; to go on in
GAP_WATCH_M = 0.008  # on the way in: under this 5 cm on, it is left
BACK_LEAST_M = 0.003  # backing out: under this much room it stands for a person; the stop's own way is already looked ahead at.
# Less room than it began with is no reason: the counts alone lose up to 16 mm as the wheels take up their play (12-21, 12-22,
# 12-29 records), and 20 mm less stood for that on 12-29 with 27 mm left
BACK_FIRST_M = 0.006  # the same before it is 10 cm out, where nothing says yet how much it turns: 0.08 /m takes 5 mm on the
# way the stop itself needs; the counts' longest steps (25 mm) come on top and are left to the person (plan D5)
PLAY_ROLL_M, PLAY_RAD, PLAY_BEND = 0.03, 0.017, 0.04  # the first of a way out, the wheels take up their gears' play apart, by -9 to +5 mm in 14 ways
# out (2026-12-28 to 30), and roll on alike. Reckoned as a turn that is 1 deg, 22 mm at the tips. The truck itself turned by 0.037 /m at most (18 ways out)
BACK_LOST_M = 0.001  # a way out begun with less room than that stands only where so much of it goes: straight back the blades keep to their line
FAR_PAD_M = 0.15  # the pallet is planned larger by on every side after a far look (4 cm, 4 deg and worse)
STRAIGHTS_M = (0.80, 0.60, 0.40, 0.20)  # the last straight before the stand: the first with a plan
BETTER_M = 0.005  # after a way in that was left: this much more room by the look, or it is lined up first
ROUNDS = 8  # drives to the stand at most, and ways in left
V_MPS, ACCEL_MPS2 = 0.10, 0.30  # every leg's speed (insert_run.py's)
FAST_MPS, SLOW_TIP_M = 0.18, 0.30  # the drive to line up, but V_MPS again with the tips this near to the face
STEER_STOP_RAD, STEER_DRIVE_RAD = math.radians(6.0), math.radians(3.0)  # goto_drive.SteerSettle's two
STOOD_S, STILL_MPS = 1.0, 0.012  # the tracker asked nothing for this long: the leg is over; standing
PAST_DEG, PAST_MORE_DEG, PAST_TRIES, CAME_BACK_DEG = 6.0, 3.0, 3, 4.0  # deg of the motor past the straight angle to the
# left first, farther each time; and back from there at least: the play takes 2.0 to 2.6 (12-21, 12-22), a stand is 0.7 off
NEARER_M, BACK_M, NEARER_LENS_M = 0.30, 0.30, 1.2  # not read twice: on when the lens is farther off than this, else back
FAR_LENS_M, FAR_TO_M, FAR_STEP_M = 1.75, 1.45, 0.60  # nothing reads it from farther off than the first: on to the second, by the third at most
UNSURE_NEARER_M = 0.10  # at the rough look's stand and still read from afar only: on by this
SURE_TO_M, SURE_TIMES, SURE_SIDE_M = 0.68, 2, 0.25  # a rough look, the pallet ahead: straight on to the lens this near, so often, where
# its face stands no farther across the truck's axis. The rough read is 6-12 cm off (the truck, 2026-12-23): a drive on it was always made twice
STRAIGHT_CLEAR_M = 0.05  # m between the truck going straight and a platform: 0.6 m at most, by the wheels alone
AIM_LEAVE_M, AIM_UNDER_M, AIM_MORE_M = 0.030, 0.020, 0.008  # m beside the blades straight on: with the first the way to a nearer look is not
# bent; under the second a sure look aims before it goes in, where a bend gives the third more: from one sure look to the next that room
# changed by 1 to 10 mm (the truck, 2026-12-29). Simulation, 780 runs: only under the gate 18 touches and 278 ways in left, under this 15 and 229
AIM_BACKS_M, AIM_LEAST_M, AIM_TIP_M, AIMS = (0.0, 0.15, 0.30), 0.10, NEAR_TIP_M + 0.02, 2  # straight back first by the least of these that does; on by
# this much at least, to the tips so far before the face; so often before it is lined up
CLOSER_TIMES = 3
NO_PATHS = 2  # no plan from here: back by BACK_M and looked at anew, so often


@dataclass(frozen=True)
class Shape:
    """The truck's and the pallet's, m: the rear axle to the tips and to the lens, the deck, the tips' way in, the room
    each side of a centred blade (the C fit's m_eff) and the blades' centre lines."""

    axle_tip: float = 1.29
    axle_lens: float = 0.959
    depth: float = 0.295
    width: float = 0.455
    insert: float = 0.275
    side_room: float = 0.045
    blades_at: tuple = (0.095, -0.095)

    def tip(self, p) -> float:
        """The tips' mean to the face (negative: behind it)."""
        return -(p[0] + self.axle_tip * math.cos(p[2]))

    def nearer_tip(self, p) -> float:
        """The nearer blade's tip to the face (negative: behind it)."""
        return self.tip(p) - max(-at * math.sin(p[2]) for at in self.blades_at)

    def lens(self, p) -> float:
        return -(p[0] + self.axle_lens * math.cos(p[2]))

    def way_in_gap(self, p) -> float:
        """The room a straight way in from ``p`` along its own heading would leave (fork_trial.insert_gap_m's rule)."""
        off = p[1] - p[0] * math.tan(p[2])  # where the centre line crosses the face
        return self.side_room - abs(off) - math.tan(abs(p[2])) * self.insert

    def room(self, p) -> float | None:
        """The least room beside either blade over the part of it behind the face; None: not in yet."""
        x, y, yaw = p
        c, s = math.cos(yaw), math.sin(yaw)
        least = None
        for at in self.blades_at:
            tx, ty = x + self.axle_tip * c - at * s, y + self.axle_tip * s + at * c
            if tx <= 0.0:
                continue
            for px in (0.0, min(tx, self.depth)):  # the blade's centre line at the face and at its tip
                py = ty - (tx - px) * math.tan(yaw)
                r = self.side_room - abs(py - at)
                least = r if least is None else min(least, r)
        return least


BUNDLED = Shape()


def from_face(face, rear_x_m: float) -> tuple[float, float, float]:
    """The rear axle's pose out of a look: ``face`` the face's centre and way in (x, y, yaw) in base_link, the axle at
    (``rear_x_m``, 0) there."""
    x, y, w = face
    dx, dy, c, s = rear_x_m - x, -y, math.cos(w), math.sin(w)
    return c * dx + s * dy, -s * dx + c * dy, -w


def to_face(p, rear_x_m: float) -> tuple[float, float, float]:
    """``from_face`` the other way: where the face stands in base_link seen from ``p``."""
    x, y, w = p
    c, s = math.cos(w), math.sin(w)
    return rear_x_m - x * c - y * s, x * s - y * c, -w


def carried(p, left_m: float, right_m: float, track_m: float) -> tuple[float, float, float]:
    """``p`` after the rear wheels rolled ``left_m`` and ``right_m`` on."""
    ds, dw = (left_m + right_m) / 2.0, (right_m - left_m) / track_m
    mid = p[2] + dw / 2.0
    return p[0] + ds * math.cos(mid), p[1] + ds * math.sin(mid), (p[2] + dw + math.pi) % (2 * math.pi) - math.pi


def _on(p, d: float, k: float):
    """``p`` rolled ``d`` on (negative: back) along its heading, turned by ``k`` 1/m of the way."""
    return p[0] + d * math.cos(p[2]), p[1] + d * math.sin(p[2]), p[2] + d * k


def on_bend(p, d: float, k: float) -> tuple[float, float, float]:
    """``p`` rolled ``d`` on (negative: back) round an arc of ``k`` 1/m."""
    mid = p[2] + d * k / 2.0
    return p[0] + d * math.cos(mid), p[1] + d * math.sin(mid), _wrap(p[2] + d * k)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def since(pose, was, now) -> tuple[float, float, float]:
    """``pose`` moved on as the truck went from ``was`` to ``now`` by its wheels."""
    dx, dy, c, s = now[0] - was[0], now[1] - was[1], math.cos(pose[2] - was[2]), math.sin(pose[2] - was[2])
    return pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy, _wrap(pose[2] + now[2] - was[2])


class Sight:
    """Where the truck is by the camera on the way in: the middle of its last seven reads, each brought to now by the wheels --
    up to three wrong ones in a row leave it with the others (of three, two in a row took it with them: 150 to 160 of 200 ways in
    instead of 197, simulation 2026-12-27), and with none coming any more the wheels carry it on. None before three.
    The middle is of the side at the forks' tips, ``tip_m`` before the axle, not at the axle: a read that turns the pallet a
    little swings the axle aside with it, and the middles of the two apart are a place none of them said."""

    def __init__(self, tip_m: float, n: int = 7):
        self.tip_m, self.n, self.reads = tip_m, n, []

    def rolled(self, was, now) -> None:
        self.reads = [since(p, was, now) for p in self.reads]

    def took(self, p) -> None:
        """A read, already where the truck is now."""
        self.reads = [*self.reads, tuple(p)][-self.n:]

    @property
    def pose(self) -> tuple[float, float, float] | None:
        if len(self.reads) < 3:
            return None
        x, tip, yaw = (statistics.median(v) for v in zip(*((x, y + self.tip_m * math.sin(a), a) for x, y, a in self.reads), strict=True))
        return x, tip - self.tip_m * math.sin(yaw), yaw


class DeckSide:
    """The rear axle's side of the way in by the middle of the deck alone, the heading the map's. Where the camera has the deck's
    middle does not hang on the turn it reads: 0.7 to 1.4 mm from one read to the next and 7 mm off at most against the map, where
    a degree wrong is 7 mm at the tips and 20 at the axle (the truck's seven ways in of 2026-12-28). The middle of the last seven,
    as ``Sight``; none before three; the wheels carry it on when none comes any more, as with the tips 20 cm in."""

    def __init__(self, depth_m: float, n: int = 7):
        self.half, self.n, self.reads = depth_m / 2.0, n, []  # (the deck's middle before the axle and left of it, the wheels then)

    def took(self, face, rear_x_m: float, then) -> None:
        """``face`` as read in base_link, the wheels at ``then`` as its frame was taken."""
        x, y, w = face
        self.reads = [*self.reads, (x + self.half * math.cos(w) - rear_x_m, y + self.half * math.sin(w), tuple(then))][-self.n:]

    def side(self, off: float, odom) -> float | None:
        """m to the left of the way in, the truck heading ``off`` it by the map and its wheels at ``odom``."""
        if len(self.reads) < 3:
            return None
        sides = []
        for ahead, left, then in self.reads:
            was = _wrap(off - (odom[2] - then[2]))
            sides.append(since((0.0, -(math.sin(was) * ahead + math.cos(was) * left), was), then, odom)[1])
        return statistics.median(sides)


def bend_in(shape: Shape, p, x1: float, k_most: float) -> float:
    """1/m: the bend that brings the tips, the axle at ``x1`` at the end, to the pallet's middle."""
    return bend_to_middle(p[1], p[2], x1 - p[0], shape.axle_tip, k_most)


def aim(shape: Shape, p, on: float, k_most: float) -> tuple[float, float]:
    """(1/m, m): the bend over the next ``on`` that leaves a straight way in from its end the most room, and that room. The truck is not
    set square to the pallet: its line is brought into the pockets. Where that line meets the pallet the camera says to 1 cm, and to
    2.4 cm from the far look, whatever turn it reads the face at (the truck's fourteen pairs of looks, 2026-12-28 and 29)."""
    ks = [k_most * n / 20.0 for n in range(-20, 21)]
    return max(((k, shape.way_in_gap(on_bend(p, on, k))) for k in ks), key=lambda a: (round(a[1], 4), -abs(a[0])))


def room_in(shape: Shape, p, x1: float, k: float) -> float:
    """The least room beside the blades from ``p`` on with the bend ``k`` until the axle is at ``x1``."""
    p, least = tuple(p), math.inf
    while p[0] < x1:
        p = _on(p, 0.01, k)
        room = shape.room(p)
        least = least if room is None else min(least, room)
    return least


class WayIn:
    """The watch on a way in with the motor held (D5): where the blades will be 5 cm on (the truck stands 3.7 cm after its
    stop from 0.10 m/s), turning on as they have since it began. ``least``: the least room so far, for the way back."""

    def __init__(self, shape: Shape, watch_m: float | None = GAP_WATCH_M):
        self.shape, self.watch, self.yaw0, self.rolled, self.least = shape, watch_m, None, 0.0, None
        self.inside = self.turned = None  # (yaw, rolled) as the blades came past the face, and now

    def step(self, p, rolled_m: float, seen=None) -> bool:
        """``rolled_m``: since it began. True: leave it now. ``seen``: the camera's pose of the moment, the room judged by it
        and ``p``, the wheels', left the bend only (a way in steered by it)."""
        self.yaw0 = p[2] if self.yaw0 is None else self.yaw0
        self.rolled = rolled_m
        at = p if seen is None else seen
        room = self.shape.room(at)
        if room is not None:
            self.turned = p[2], rolled_m
            self.inside = self.inside or self.turned
            self.least = room if self.least is None else min(self.least, room)
        if self.watch is None:
            return False
        k = _wrap(p[2] - self.yaw0) / rolled_m if rolled_m > 0.10 else 0.0
        room = self.shape.room(_on(at, 0.05, k))
        return room is not None and room < self.watch

    def bend(self) -> float:
        """1/m: how it turned with the blades in, by the wheels -- a way in that was steered is backed out of on this."""
        if self.inside is None or self.turned[1] - self.inside[1] < 0.03:
            return 0.0
        return _wrap(self.turned[0] - self.inside[0]) / (self.turned[1] - self.inside[1])

    def closed(self) -> bool:
        """Stood: whether the room had gone under the watch on the way, the stop's own included."""
        return self.watch is not None and self.least is not None and self.least < self.watch


class WayOut:
    """The watch while backing out of a way in that was left: True where the blades from here to 5 cm on, as far as they
    are still behind the face, have less room than ``BACK_LEAST_M`` (``BACK_FIRST_M`` over the first 10 cm) and ``BACK_LOST_M`` less than it began with
    (backed out of straight: on a bend the blades are not on their own line, and the first alone stands it), or, the blades in, nothing says
    what the way in had (``least`` None)."""

    def __init__(self, shape: Shape, least: float | None, bend: float = 0.0, room0: float | None = None):
        """``bend``: 1/m, the steering it is backed out on; what it turns by until the wheels say (0: straight). ``room0``: what the way out
        began with, where it is gone on with; None: what the first step has."""
        self.shape, self.least, self.yaw0, self.k0, self.room0 = shape, least, None, -bend, room0
        self.counted, self.past, self.gave = 0.0, None, None  # ``held``'s: the turn by the counts, that and the way at the play's end, the last heading

    def held(self, p, rolled_m: float):
        """``p``, the pose carried on from the one given back last, turned by no more than the truck turns with its steering straight
        (``PLAY_BEND``, or what the counts say since ``PLAY_ROLL_M`` where that is more; twice that on, what they say): the rest is the wheels' play,
        up to ``PLAY_RAD``."""
        if self.k0:
            return p
        if self.gave is None:
            self.yaw0 = self.gave = p[2]
        self.counted += _wrap(p[2] - self.gave)
        if rolled_m < PLAY_ROLL_M or self.past is None:
            self.past = (self.counted, rolled_m)
        since = rolled_m - self.past[1]
        rate = (self.counted - self.past[0]) / since if since >= PLAY_ROLL_M else 0.0
        bend = max(PLAY_BEND, abs(rate)) * rolled_m
        if abs(self.counted) <= bend:
            turned = self.counted  # no play in it, or it came back
        else:
            turned = rate * rolled_m if since >= 2 * PLAY_ROLL_M else math.copysign(bend, self.counted)
        turned = min(max(turned, self.counted - PLAY_RAD), self.counted + PLAY_RAD)
        self.gave = self.yaw0 + turned
        return p[0], p[1], self.gave

    def step(self, p, rolled_m: float) -> bool:
        """``rolled_m``: backwards since it began, positive."""
        self.yaw0 = p[2] if self.yaw0 is None else self.yaw0
        known = rolled_m > 0.10
        k = _wrap(p[2] - self.yaw0) / rolled_m if known else self.k0  # per metre backed
        rooms = [r for d in (0.0, 0.025, 0.05) if (r := self.shape.room(_on(p, -d, -k))) is not None]
        if not rooms:
            return False
        self.room0 = rooms[0] if self.room0 is None else self.room0
        limit = BACK_LEAST_M if known else BACK_FIRST_M
        return self.least is None or min(rooms) < (min(limit, self.room0 - BACK_LOST_M) if self.k0 == 0.0 else limit)


@dataclass
class Loop:
    """What next (D3-D5), each answer one step the caller does and reports back:
    ("look",) | ("shift", m[, the bend 1/m]) | ("aim", m straight back, m on, the bend of that) | ("drive",) | ("in", the tips' distance before the face to end at) | ("back",) | ("end", why).
    ``why``: in, not_read, rounds, play (the steering's play not pushed out, so often; the blades out), person (the way
    back is not to be trusted, the blades in), short, or what the drive said."""

    shape: Shape = field(default_factory=Shape)
    gap_go: float = GAP_GO_M
    gap_near: float = GAP_NEAR_M
    rounds: int = ROUNDS
    near: bool = True  # False: from the stand to the end without the look at the near stand
    bend: float = 0.0  # 1/m: bent so much at most, the blades are aimed at the pockets before the truck is lined up; 0: always lined up
    aims: int = 0  # since it was last lined up
    can: Callable = lambda _p, _back, _on, _k: True  # whether there is room from a pose for so much straight back, then on by a bend
    can_less: Callable | None = None  # asked the same where ``can`` leaves no aim: by less room, or None
    closer: int = 0  # times it went a little nearer to be read surely, since it was last lined up
    drives: int = 0
    outs: int = 0
    missed: int = 0
    nearer: int = 0  # times on end it went on from farther than it is read from
    no_paths: int = 0
    to_sure: int = 0  # times it went on to where the near reader reads it
    read: bool = False
    gap: float = 0.0  # the room the last way in was begun with
    left: bool = False  # ... and it was left: from as good a place it would only be left again
    assumed: bool = False  # the pose is only where the truck should stand: never on by it before a look has read
    said: str = ""  # the numbers behind the last answer

    def looked(self, read: bool, p, sure: bool, blocked: bool = False):
        """``p``: the pose after the look (carried on from the last one when not read); ``sure``: the near reader's;
        ``blocked``: it saw a thing on the forks' way straight on."""
        if not read:
            lens = self.shape.lens(p)
            if lens > FAR_LENS_M and not self.assumed:
                self.nearer += 1
                self.said = f"the lens {lens:.2f} m off: farther than it is read from"
                return ("shift", min(FAR_STEP_M, lens - FAR_TO_M)) if self.nearer <= 6 else ("end", "not_read")  # it does not get nearer
            self.missed += 1
            self.said = f"not read {self.missed} times on end, the lens {lens:.2f} m off"
            if self.missed > (6 if self.read else 4):
                return "end", "not_read"
            if self.missed % 2:
                return ("look",)
            if self.assumed and not self.read:
                return "shift", -BACK_M  # it may stand at the pallet, or in it
            if lens > NEARER_LENS_M:
                return "shift", NEARER_M
            on = self.shape.tip(p) - STAND_TIP_M  # to where the near reader reads it, the pallet seen before and straight ahead
            return ("shift", min(UNSURE_NEARER_M, on)) if self.read and on > 0.03 and self.shape.way_in_gap(p) > 0.0 else ("shift", -BACK_M)
        self.read, self.missed, self.nearer = True, 0, 0
        tip, gap = self.shape.tip(p), self.shape.way_in_gap(p)
        at_near = tip <= NEAR_TIP_M + NEAR_BAND_M
        least = self.gap_near if at_near else self.gap_go
        self.said = (f"tips {tip * 100:.1f} cm before the face, {gap * 1000:.0f} mm beside the blades straight in "
                     f"(least {least * 1000:.0f}), {'sure' if sure else 'rough'}")
        again = self.left and gap < self.gap + BETTER_M
        if sure and self.bend and not blocked and (again or gap < AIM_UNDER_M):
            better = self.aimed(p, max(self.gap_near, gap, self.gap + BETTER_M if self.left else 0.0) + AIM_MORE_M)
            if better is not None:
                return better
        if sure and tip <= STAND_MAX_TIP_M and gap >= least:
            if again and not blocked and self.drives < self.rounds:
                self.drives += 1
                return ("drive",)
            if not blocked:  # (it is looked at once more first)
                self.gap, self.left = gap, False
            return "in", -self.shape.insert if at_near or not self.near else NEAR_TIP_M
        if not sure and 0.03 < tip - STAND_TIP_M <= FAR_MORE_M + 0.05 and gap > 0.0 and self.closer < CLOSER_TIMES:
            self.closer += 1
            return "shift", min(UNSURE_NEARER_M, tip - STAND_TIP_M)  # no drive: a plan would end where it stands
        on = self.shape.lens(p) - SURE_TO_M
        if not sure and not blocked and on > 0.05 and self.to_sure < SURE_TIMES:
            q = (p[0] + on * math.cos(p[2]), p[1] + on * math.sin(p[2]), p[2])
            across = -q[1] * math.cos(q[2]) + q[0] * math.sin(q[2])  # the face's middle, from the truck's axis there
            if abs(across) <= SURE_SIDE_M and self.shape.nearer_tip(q) > STAND_TIP_M:
                self.to_sure += 1
                k = aim(self.shape, p, on, self.bend)[0] if self.bend and gap < AIM_LEAVE_M else 0.0
                k = k if k and self.can(p, 0.0, on, k) else 0.0
                return ("shift", on, k) if k else ("shift", on)
        if self.drives >= self.rounds:
            return "end", "rounds"
        self.drives += 1
        return ("drive",)

    def aimed(self, p, least: float):
        """("aim", ...) to a straight way in with ``least`` m of room, where there is room to roll so; or None: gone on as without."""
        for can in (self.can, self.can_less) if self.aims < AIMS else ():
            for back in AIM_BACKS_M if can is not None else ():
                far = on_bend(p, -back, 0.0)
                m = self.shape.tip(far) - AIM_TIP_M
                if m >= AIM_LEAST_M:
                    k, room = aim(self.shape, far, m, self.bend)
                    if room >= least and can(p, back, m, k):
                        self.aims += 1
                        return "aim", back, m, k
        return None

    def still_go(self, p, goal: float) -> bool:
        """The steering is set, the truck about to go in to ``goal``: whether the gate of that way in still holds
        where it stands."""
        return self.shape.way_in_gap(p) >= (self.gap_near if goal < 0.0 and self.near else self.gap_go)

    def shut(self, m: float):
        """No room for the shift by ``m``: a platform drawn on the map (or the end of the ground) right there."""
        if m < 0.0:
            return ("look",)  # from here once more: as often as looks are missed and drives made
        if not self.read or self.drives >= self.rounds:
            return "end", "platform_ahead"
        self.drives += 1
        return ("drive",)  # round it

    def drove(self, how: str):
        left, self.left = self.left, False  # lined up, or no way to: gone in by what there is
        if not how.startswith("no_path"):
            self.aims = self.closer = self.no_paths = 0
        if how == "stood":  # at the pallet: off it before it is looked at anew
            return "shift", -BACK_M
        if left and how.startswith("no_path"):  # lining up was only to do better: in again from here, no farther off (Codex)
            return ("look",)
        if not how.startswith("no_path"):
            return ("look",)
        self.no_paths += 1
        return ("end", how) if self.no_paths > NO_PATHS else ("shift", -BACK_M)

    def went_in(self, how: str, p, goal: float):
        """``how``: arrived, closing (the watch), play (the play not pushed out before it), moved (the truck did while the
        steering was set), over (its way used up), steer (the steering left its angle), stood (the wheels do not turn any
        more: a blade may touch), or what stopped it."""
        if how in ("play", "moved") or goal > 0.0 and how in ("over", "steer"):
            self.outs += 1
            return ("end", "play" if how == "play" else "rounds") if self.outs > self.rounds else ("look",)
        deep = goal <= 0.0 and -self.shape.tip(p) >= self.shape.insert - SHORT_M
        if how == "closing" and deep:  # it stands and touches nothing: out and in again won 2 cm for 28 s (the truck, 2026-12-29)
            return "end", "in"
        if how in ("closing", "stood"):  # stood: however deep, a blade may touch
            self.outs, self.left = self.outs + 1, True
            return ("back",)
        if goal > 0.0:
            return ("look",)
        if deep:
            return "end", "in"  # however the leg ended: the forks are as deep as they were to go
        if how in ("over", "steer"):
            self.outs += 1
            return ("back",)
        return "end", f"short:{how}"

    def backed(self, clear: bool):
        if not clear:
            return "end", "person"
        return ("end", "rounds") if self.outs > self.rounds else ("look",)


def clear_of(p, others, footprint: Footprint, margin_m: float) -> list:
    """``others`` without what the truck at ``p`` stands on or nearer to than ``margin_m``: a way off is found, and all the
    rest of each (up to four pieces round what is left out) is still gone round."""
    far, out = Bounds(-1e3, 1e3, -1e3, 1e3), []
    m, f = margin_m + 0.01, footprint
    c, s = math.cos(p[2]), math.sin(p[2])
    corners = [(p[0] + c * u - s * v, p[1] + s * u + c * v) for u in (-f.rear_m - m, f.front_m + m) for v in (-f.half_width_m - m, f.half_width_m + m)]
    for o in others:
        if FootprintCollisionChecker([o], footprint, far).free(p, margin_m):
            out.append(o)
            continue
        c, s, a, b = math.cos(o.yaw_rad), math.sin(o.yaw_rad), o.length_m / 2, o.width_m / 2
        us, vs = zip(*(((x - o.x_m) * c + (y - o.y_m) * s, (y - o.y_m) * c - (x - o.x_m) * s) for x, y in corners), strict=True)
        u0, u1, v0, v1 = max(-a, min(us)), min(a, max(us)), max(-b, min(vs)), min(b, max(vs))
        for x0, x1, y0, y1 in ((-a, u0, -b, b), (u1, a, -b, b), (u0, u1, -b, v0), (u0, u1, v1, b)):
            if x1 - x0 > 0.01 and y1 - y0 > 0.01:
                x, y = (x0 + x1) / 2, (y0 + y1) / 2
                out.append(Rectangle(o.x_m + c * x - s * y, o.y_m + s * x + c * y, x1 - x0, y1 - y0, o.yaw_rad))
    return out


def straight_room(p, m: float, others, footprint: Footprint, k: float = 0.0) -> float:
    """How far of ``m`` (forward, or back when negative) the truck at ``p`` can go straight, or bent by ``k`` 1/m, before it is within
    STRAIGHT_CLEAR_M of one of ``others``; never negative."""
    check, way, d = FootprintCollisionChecker(clear_of(p, others, footprint, STRAIGHT_CLEAR_M), footprint, Bounds(-1e3, 1e3, -1e3, 1e3)), math.copysign(1.0, m), 0.0
    while d < abs(m):
        on = min(abs(m), d + 0.02)
        if not check.free(on_bend(p, way * on, k), STRAIGHT_CLEAR_M):
            return d
        d = on
    return d


def keeps_off(poses, others, footprint: Footprint) -> bool:
    """Whether the truck comes within STRAIGHT_CLEAR_M of none of ``others`` along ``poses``, but for what it begins nearer to."""
    if not others:
        return True
    check = FootprintCollisionChecker(clear_of(tuple(poses[0]), others, footprint, STRAIGHT_CLEAR_M), footprint, Bounds(-1e3, 1e3, -1e3, 1e3))
    return all(check.free(tuple(float(v) for v in q), STRAIGHT_CLEAR_M) for q in poses)


PLAN_K = 0.84  # of the curvature the steering holds, a plan's: the tracker has the rest


def plan_to_stand(p, sure: bool, bounds: Bounds, footprint: Footprint, k_max: float, shape: Shape = BUNDLED, *,
                  straights=STRAIGHTS_M, plan_s: float = 20.0, others=()):
    """(poses, directions, curvatures) to the stand STAND_TIP_M before the face, its end straight and forward (FAR_MORE_M
    farther off after a rough look); or
    "no_path:..." . The pallet is in the way, larger after a rough look; ``k_max``: 1/m the steering holds; ``others``: Rectangles
    of the pallet's frame to go round (the platforms drawn on the map)."""
    cfg = PlannerConfig(curvature_limit_inv_m=PLAN_K * k_max, clearance_m=0.08, max_expansions=20000, primitive_length_m=0.3,
                        obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp", yaw_resolution_rad=math.radians(5.0))
    stand, pad, why = -(STAND_TIP_M + (0.0 if sure else FAR_MORE_M) + shape.axle_tip), 0.0 if sure else FAR_PAD_M, "no_path"
    round_ = clear_of(p, others, footprint, cfg.clearance_m)
    pallet = [Rectangle(shape.depth / 2, 0.0, shape.depth + 2 * pad, shape.width + 2 * pad, 0.0), *round_]
    on_end = FootprintCollisionChecker(round_, footprint, Bounds(-1e3, 1e3, -1e3, 1e3))
    for straight in straights:
        if round_ and not all(on_end.free((x, 0.0, 0.0), cfg.clearance_m) for x in np.arange(stand, stand - straight - 0.01, -0.02)):
            why = "no_path:platform"  # the straight end is none of the plan's: looked at here, a shorter one is tried
            continue
        plan = plan_hybrid_astar(Pose2D(*p), Pose2D(stand - straight, 0.0, 0.0), pallet, footprint, bounds, cfg,
                                 deadline=time.monotonic() + plan_s)
        if not plan.success:
            why = f"no_path:{plan.status}"
            continue
        n = max(2, int(round(straight / 0.05)) + 1)
        tail = [(x, 0.0, 0.0) for x in np.linspace(stand - straight, stand, n)[1:]]
        return (np.vstack([np.asarray(plan.poses, float), tail]), np.concatenate([np.asarray(plan.directions), np.ones(n - 1, int)]),
                np.concatenate([np.asarray(plan.curvatures_inv_m), np.zeros(n - 1)]))
    return why


class Follow:
    """A planned leg followed on the pose the encoders carry: ``step`` gives what to command, or how it ended (arrived,
    failed, cusp, short: the tracker stands short of its tolerance and never moves again -- look again).
    ``motor_for``: the motor angle for a curvature (steer_link.ClientSteer's); ``first`` the angle to stand at before it.
    ``tip``: a pose's way from the tips to the face (``Shape.tip``) -- within SLOW_TIP_M of it no faster than V_MPS."""

    def __init__(self, poses, directions, curvatures, k_max: float, motor_for, *, speed: float = V_MPS, accel: float = ACCEL_MPS2,
                 settle: bool = True, tip=None):
        self.tracker = RearAxlePathTracker(poses, directions, curvatures, TrackerConfig(
            cruise_speed_mps=speed, max_curvature_inv_m=k_max, max_acceleration_mps2=accel, lookahead_m=0.28,
            position_tolerance_m=0.03, yaw_tolerance_rad=0.10, cusp_position_tolerance_m=0.10, cusp_yaw_tolerance_rad=0.10,
            cusp_brake_window_m=0.008, cusp_heading_pending_rad=0.20, overshoot_tolerance_m=0.05, stop_speed_mps=STILL_MPS,
            max_cross_track_error_m=0.5, max_reverse_speed_mps=speed))
        self.tip, self.accel = tip, accel
        self.motor_for, self.settle, self.still, self.holding = motor_for, settle, 0.0, False
        self.first = float(curvatures[1] if len(curvatures) > 1 else 0.0)

    def step(self, p, v: float, q: float, as_is: bool, dt: float):
        """(how or None, the speed to ask, the motor angle wanted): ``p`` the pose, ``v`` the speed (signed), ``q`` the
        measured motor angle, ``as_is`` steer_push's -- it comes no nearer, drive as it stands."""
        while True:
            cmd = self.tracker.update(np.array(p, float), v, dt)
            if cmd.status in ("arrived", "failed"):
                return cmd.status, 0.0, q
            if not (cmd.cusp_pending and abs(v) < STILL_MPS):
                break
            if not self.tracker.release_cusp(True):
                return "cusp", 0.0, q
        want = self.motor_for(cmd.curvature_inv_m)
        off = abs(want - q)
        self.holding = self.settle and off > (STEER_DRIVE_RAD if self.holding else STEER_STOP_RAD) and not as_is
        self.still = self.still + dt if abs(cmd.speed_mps) < 1e-3 and abs(v) < 1e-3 else 0.0
        if self.still > STOOD_S:
            return "short", 0.0, q
        most = math.inf if self.tip is None else math.sqrt(V_MPS ** 2 + 2.0 * self.accel * max(0.0, self.tip(p) - SLOW_TIP_M))
        return None, 0.0 if self.holding else max(-most, min(most, cmd.speed_mps)), want
