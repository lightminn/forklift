#!/usr/bin/env python3
"""Hardware day: to a pallet marked on the survey map, aligned with it on the camera alone, the forks into it and up (plan
docs/plans/2026-12-22-pallet-align-insert.md PR 2-3), on drive_run.py's client (its limits, watch, STOP, release) and
insert_run.py's wheel-current watch. What to do next and every gate are ``survey/pallet_align.py``'s, which the sim runs too.

  pallet_go.py go --pallet X Y YAW     drive to 1 m before it (goto_drive.py, planned round it), look, align, go in, lift.
                                       X Y: the middle of its front face on the map (m); YAW: the way the forks go in (deg)
  pallet_go.py go --ahead M            the same, the pallet M m straight ahead of the fork tips, square, as the truck stands now
  pallet_go.py align                   the same from where the truck stands, 1 to 1.5 m before it, without the lift
  ... --until far|stand|near|in|lift   far: the first look; stand: where the way in would start; near: 13 cm before the
                                       face, that look passed; lift: --lift-cm (10) up by drive time
  ... --dry-run                        the console's state and the plan's numbers only

pallet_cam.py must be running (it answers the looks), the console with --camera off, the forks down on the floor. The floor
to 4.2 m before the face and 1.5 m each side of it is driven on, backwards too, and nothing low there is seen: somebody
watches with STOP (Esc). Every look and leg is told and kept in the log. Exit 0: it ended where --until says."""
import argparse
import asyncio
import collections
import contextlib
import json
import math
import os
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import drive_run as d  # noqa: E402
import insert_run as ir  # noqa: E402 -- sets the leg's speeds on drive_run
import own_cores  # noqa: E402
import pallet_look as pl  # noqa: E402
import steer_lift_run as s  # noqa: E402
from drive_run import SEND_S, End, say  # noqa: E402

Q_MAX_DEG = 30.0  # the motor's most, as goto_drive.py's
K_MOST = 0.5  # 1/m, the plan's curvature at most
BACK_BLIND_M, BACK_ROLL_M, CLEAR_M = 0.35, 0.10, 0.60  # going back from the face or farther before it than the last: driven so far without a count
SURE_LENS_M = 0.80  # a sure read farther off than this is not gone in on
FAR_FRAMES = 6  # of a look from farther off than that
STANDS_DEG, SPRUNG_DEG = 0.3, 1.0  # the motor's own scatter as it stands: 0.09 deg a count; less than half its play, 2.0 to 2.6
LOOKS_FIRST = "looks_then_steers"  # with this file every look is of all frames and the steering waits for its answer
ASK_S = 75.0  # a look's answer; under pallet_round.py's WENT_S: a stand for a reading that hangs is no way driven
FLOOR = (4.2, 1.5)  # m before the face and to each side of its centre line that may be driven on
BEHIND_M = 0.15  # left free behind a truck backing straight: the stop, and the scan's own error
BEHIND_TURN, BEHIND_S = math.radians(3.0), 3.0  # turned by more, what was seen behind was elsewhere: a new word is waited for so long
AISLE_BEHIND_M = 0.08  # in an aisle, whose other side is measured: what ``Go.room`` leaves to it
BEHIND_WIDE_M, BEHIND_SEEN_M = 1.2, 2.5  # a thing seen behind is planned round as so wide; farther off no line-up backs
OFF_WAIT_S = 30.0  # with the pallet half off a platform: so long for what stands behind to go away, each time it is begun
LEG_S = 120.0
FAST_CMD_MAX, FAST_OVERSPEED = 0.30, 0.33  # m/s: insert_run.py's two for its 0.10, on the drive to line up at pallet_align.FAST_MPS
FREE_MPS = 0.20  # with nothing near enough to touch: the shifts, over the floor or a platform, and the blades out of the pallet (the map's drive goes faster)
d.ACC = 0.30  # not insert_run.py's own legs, whose COAST was measured at 0.10. The wheels break loose at 0.09 m/s asked for: 0.6 s at 0.10, with no less current (139 starts, 2026-12-29)
LAG_S = 0.12  # the wheels behind the speed asked for: 0.23 m/s stopped in 11 cm, 8 by the ramp alone (17 stops, 2026-12-29)
FOLLOW_ACC = 0.20  # m/s2, what the drive to line up is planned to slow down by
HALT_S = 0.0  # stood on once both wheels' counts have for 0.4 s; it was 0.8
AHEAD_M = (1.5, 6.0)  # go --ahead: nearer, there is nothing to drive over the map
BEFORE_M = 1.0  # the lens before the face where the drive over the map ends (the tips 0.67 m). Nearer, a pallet put down 0.3 m and
# 15 deg off its mark is in the forks' way: at 0.75 m 20 of 3456 ways with every error at its limit touch it, at 0.85 m and here none
SPOT = ((0.85, 1.9), 0.5, 20.0)  # a spot the map moved the goal to is aligned from: the lens before the face, m aside, deg
GOTO_S = 900.0
GOTO_CLEAR_M = 0.10  # what goto_drive.py's ways keep off things (its --clearance-m)
ANSWER_S = 135.0  # the planner's answer to a goal: longer than the 2 * NARROW_PLAN_S (goto_drive.py) it may look for a place, or the answer comes just after and the same is asked again
STATE_GONE_S = 10.0  # while another program drives the truck: the console's state missing this long ends this one (its goal's own wait)
# by the map the truck stands this near the marked pallet already: a look first, and with it read there no drive over the map (the
# lens before the face, m aside, deg). The drive had no way from there on 2026-12-23, and the pallet stood turned by 23 deg to its mark
NEAR = ((0.35, 1.9), 0.9, 40.0)
SAME_M = 0.5  # what is read there is the marked pallet when it stands this near its mark
TAKEN_S = 60.0  # that look is the align's first one too, this long, the truck not moved since
# ends of the drive over the map that say nothing of the way or the place: within SPOT they are an arrival
NEAR_ENOUGH = ("goal_missed", "stalled", "state_stale", "plan_timeout", "not_standing", "fix_not_sent")
# a drive over the map that failed, and no way from here, are tried again after a wait (first, longest; twice as long each time) until
# the truck has come no nearer for so long (temporary: no measured ground)
WAY_S, REST_S, NEARER_M = 300.0, (1.0, 20.0), 0.10
HELD_SPOT_M, HELD_TURN_RAD = 0.10, math.radians(3.0)  # two drives held so near one another stood at one spot
PLACE_OPEN = ("place_undecided", "place_pending")  # a goal refused for the truck's place alone: waited for, and asked again
LOST = {"lost": "지도에서 차 자리를 못 찾음", "place_ambiguous": "지도에 차가 있을 만한 자리가 여럿임"}
WAIT_S, CLEAR_S = 120.0, 180.0  # for a person: what the start needs; a STOP to clear on the page
PLACE_S = 300.0  # ... and where the truck stands, the drive under way: not WAY_S, which pallet_put.py shortens for a way it can do without
SEEN_S = 300.0  # ... and for what the map does not have, which may be somebody: as long where WAY_S is shortened (lead 2027-01-02)
JUMPS = 2  # a way out goes on after the steering left its angle, so often
SERVES = None  # whether a place the map drive moved the goal to, (x, y, rad) of the rear axle on it, is worth going to
KEEP_OFF = ()  # boxes the drive over the map goes round besides (platform_scan.py): [x, y, rad, depth, width]
BACK_ON = None  # whether a drive that ended for this reason is mended by a little way straight back rather than by waiting (pallet_put.py home)
MISSED = True  # one that ended within SPOT is good enough to look from (pallet_put.py: None)
OUT_M = 0.05  # the deeper tip out behind the pallet by more is not lifted with (3 mm ended the round of 2026-12-23)
ROOM_M = 0.03  # a way shorter than this shows the camera nothing new
ROLL_OUT_M = 0.02  # past a leg's cap while it stops, nothing driven: ending there would not stop it sooner. At the deepest 29 cm
# the truck's own front is still 5.6 cm off the face
ON_FORKS_S = 7200.0  # how long the pose a pallet was picked at is taken for the one on the forks
PUSHES = 6  # the wheels stand under the drive: pushed as from a stand, up to the current's own limit (insert_run.AMPS)
TOUCH_M = 0.20  # the tips nearer the face than this, going on: wheels that stand may stand because a blade touches
SHALLOW_M = 0.03  # a blade no farther in comes straight back out the way it went in, whatever the counts say of the room
STOOD_M = 0.02  # driven without a count at the pallet: the wheels stand (a stop at the leg's end left 1.1 cm on the truck)
TIPS_OFF_M = 0.08  # the blades let down so far off a platform as it is drawn: half a blade's width, and what the map's place is off
TOLD_S = 3.0  # the truck's place on the map is waited for so long after a leg
PRESS_S, IN_M = 2.5, 0.055  # one press of the lift at most; the forks this near their depth before they go up (pallet_align.SHORT_M)

AISLE_M = (1.7, 4.0)  # --aisle: narrower none turns in it, wider needs none of it
AISLE_CLEAR_M, BESIDE_CLEAR_M = 0.06, 0.005  # what a way keeps off the map's walls: turning in an aisle, straight along a trailer's wall
BESIDE_M = (0.38, 3.0)  # --beside: the truck's half width is 0.36
# what a look sees in the forks' way: nothing is gone in on while it is there, and it is looked at till it is gone
IN_WAY = {"blade_way": "포크가 지나갈 자리에 물건이 보입니다", "opening_blocked": "포크 구멍이 막혀 보입니다"}
ASIDE_S = 10.0  # there for longer nobody just walks by: a thing that stands there, or a wrong read. Once back and up to the pallet anew
AISLE_LENS_M, AISLE_REAR_M = 0.68, 0.10  # the lens before the face, where one look is sure; the least behind the truck there


def in_aisle(a):
    """``--aisle M``: the drive over the map ends where the near look is, and the ground behind the truck ends at what stands opposite."""
    global BEFORE_M, SPOT, FLOOR
    if getattr(a, "aisle", None) is None:
        return
    from forklift_core.survey import pallet_align as pa

    BEFORE_M = min(AISLE_LENS_M, a.aisle - AISLE_REAR_M - 0.17 - shape_of(a.setup, pa).axle_lens)
    SPOT, FLOOR = ((0.45, SPOT[0][1]), *SPOT[1:]), (a.aisle, FLOOR[1])


def narrow(a):
    """What a goal between walls asks of the goto client."""
    clear = AISLE_CLEAR_M if getattr(a, "aisle", None) else BESIDE_CLEAR_M if getattr(a, "near_walls", False) or getattr(a, "beside", None) else None
    return {} if clear is None else {"narrow": clear}


def spot(v):
    """X,Y,DEG of the command line."""
    got = [float(x) for x in v.split(",")]
    if len(got) != 3 or not all(map(math.isfinite, got)):
        raise ValueError(v)
    return got


def round_others(a):
    """What a goal says of the other pallets on the floor (``--other``): their boxes, as large as the one gone for."""
    if not getattr(a, "others", None):
        return {}
    from forklift_core.survey import pallet_align as pa

    sh = shape_of(a.setup, pa)
    return {"others": [[x + sh.depth / 2 * math.cos(w), y + sh.depth / 2 * math.sin(w), w, sh.depth, sh.width] for x, y, w in ((*o[:2], math.radians(o[2])) for o in a.others)]}


def walls_args(ap):
    ap.add_argument("--other", dest="others", type=spot, action="append", metavar="X,Y,DEG", help="another pallet on the floor, its face as "
                    "--pallet's: gone round. Once for each")
    ap.add_argument("--beside", nargs=2, type=float, metavar=("LEFT", "RIGHT"), help="walls beside the pallet, as in a trailer: so far (m) "
                    "from its middle line, seen going in. The truck keeps within them, and nearer to them than it would")
    ap.add_argument("--near-walls", action="store_true", help="the way alone runs along such walls")


def walls_checked(ap, a):
    if a.beside is not None and not all(BESIDE_M[0] <= v <= BESIDE_M[1] for v in a.beside):
        ap.error(f"--beside takes {BESIDE_M[0]} to {BESIDE_M[1]} m")


class Unread(End):
    """The pallet never read from where the truck stands, off it for sure and the forks on the floor, or free to go down to it
    (``off_platform``): pallet_round.py goes over the map to the place before it once more."""
    code = 5


def how_ended(go, end):
    """The class of the end of an align that did not get where it was to: which of them the round goes on from by itself."""
    if go.shape.tip(go.pose) <= 0.0:
        return End
    if end == "rounds" or end.startswith("no_path") or end == "not_read" and go.loop.read:
        return d.Again
    return Unread if end == "not_read" and not go.loop.assumed and not go.on_m else End


def place_now(c):
    """What the map says of where the truck stands, its pose carried on by the wheels since it was told: no word came for 8 s, and the truck was
    6 cm on by then (2026-12-30). As told where the wheels were counted anew since, or the client does not say."""
    here = (c.state.get("goto") or {}).get("localize") or {}
    was, now = here.get("wheel"), c.state.get("odom_wheel") or {}
    if not here.get("pose") or not was or now.get("x_m") is None or (now.get("restarts") or 0) != was[3]:
        return here
    x, y, w = here["pose"]
    dx, dy, turn = now["x_m"] - was[0], now["y_m"] - was[1], w - was[2]  # the wheels' own frame, as it lies on the map
    return {**here, "pose": [x + dx * math.cos(turn) - dy * math.sin(turn), y + dx * math.sin(turn) + dy * math.cos(turn), now["yaw_rad"] + turn]}


def behind(c, mapped=True):
    """How far straight back of the truck is free by the lidar and (``mapped``) the map's walls: the goto client's last word, which it gives every
    second, what the truck went since counted in. None: not told, turned since, or nothing seen there and not ``mapped``."""
    now, was = c.state.get("odom_wheel") or {}, ((c.state.get("goto") or {}).get("localize") or {}).get("behind")
    if not was or not mapped and was[0] >= 9.9 or now.get("x_m") is None or (now.get("restarts") or 0) != was[5] or abs(
            math.remainder(now["yaw_rad"] - was[4], math.tau)) > BEHIND_TURN:
        return None
    return (min(was[:2]) if mapped else was[0]) + (now["x_m"] - was[2]) * math.cos(was[4]) + (now["y_m"] - was[3]) * math.sin(was[4])


def free_behind(c, a):
    """How far straight back the truck may go by ``behind``; inf where nothing tells. An aisle's other side is measured, and its map is a cell or two
    nearer: what the lidar sees alone, and no more left to it than ``Go.room`` leaves."""
    aisle = bool(getattr(a, "aisle", None))
    m = behind(c, mapped=not aisle)
    return math.inf if m is None else max(0.0, m - (AISLE_BEHIND_M if aisle else BEHIND_M))


async def room_comes(c, a, m=ROOM_M):
    """Whether ``m`` straight back is free, waited for up to OFF_WAIT_S: somebody going by."""
    until = time.monotonic() + OFF_WAIT_S
    if free_behind(c, a) < m:
        c.put("waits_behind", free_m=free_behind(c, a), need_m=m)
        say("뒤에 무엇이 있어 물러날 수 없음 — 비키면 스스로 이어 갑니다", big=True)
    while free_behind(c, a) < m and time.monotonic() < until:
        await (asyncio.sleep(0.2) if getattr(c, "lease", None) is None else c.neutral(0.2))
    return free_behind(c, a) >= m


async def look_behind(c):
    """``behind``, a word from where the truck stands waited for up to BEHIND_S. Without one it backs as far as the map and the tool know."""
    until = time.monotonic() + BEHIND_S
    while behind(c) is None and (c.state.get("goto") or {}).get("child") and time.monotonic() < until:
        await c.neutral(0.1)
    seen = behind(c)
    c.put("behind", m=None if seen is None else round(seen, 3))
    return seen


def on_map(c, a, pose):
    """Where the truck stands on the map; while the map does not know it, by the pallet's place there and ``pose`` before its face."""
    here = place_now(c)
    if here.get("status") == "accepted" and here.get("pose"):
        return tuple(here["pose"])
    try:
        x, y, deg = json.loads((a.looks / "pallet.json").read_text())["pallet"]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    w = math.radians(deg)
    return x + pose[0] * math.cos(w) - pose[1] * math.sin(w), y + pose[0] * math.sin(w) + pose[1] * math.cos(w), w + pose[2]


def tips_over(c, shape, here, back, keep=0.0):
    """Whether a blade is within ``keep`` of a platform drawn on the map, the truck ``back`` m straight behind ``here``."""
    if here is None:
        return False
    x, y, w = here
    at = [(x + u * math.cos(w) - v * math.sin(w), y + u * math.sin(w) + v * math.cos(w))
          for u in (shape.axle_tip - back - 0.1 * n for n in range(4)) for v in shape.blades_at]
    drawn = ((c.state.get("goto") or {}).get("localize") or {}).get("platforms") or ()
    return any(abs((px - q[0]) * math.cos(q[2]) + (py - q[1]) * math.sin(q[2])) < q[3] / 2 + keep
               and abs((py - q[1]) * math.cos(q[2]) - (px - q[0]) * math.sin(q[2])) < q[4] / 2 + keep for px, py in at for q in drawn)


async def off_platform(c, a, go):
    """Straight back to where the forks were raised before the platform, farther where a blade is over it there yet: pallet_round.py lets them
    down here (``up``, for pallet_ready.py) before the drive over the map. False: no room for it, they are over the platform."""
    to = BEFORE_M + go.shape.axle_lens - go.shape.axle_tip

    def left(at):
        far = max(0.0, to - go.shape.tip(go.pose))
        while tips_over(c, go.shape, at, far, TIPS_OFF_M) and far < 1.0:
            far += 0.01
        return far

    at, stuck = on_map(c, a, go.pose), 0
    while (far := left(at)) > ROOM_M and stuck < 3:  # a leg the steering left its line in ends short, and the map may put the truck's place right
        say(f"플랫폼 위 팔레트를 못 읽어 {far:.2f} m 물러납니다", big=True)
        x0 = go.pose[0]
        if await go.shift(-far) is False:
            break
        go.counted()
        gone = x0 - go.pose[0]
        stuck = 0 if gone > STOOD_M else stuck + 1
        end = time.monotonic() + TOLD_S
        while (now := on_map(c, a, go.pose)) is not None and math.dist(now[:2], at[:2] if at else now[:2]) < gone / 2 and time.monotonic() < end:
            await c.neutral(0.1)  # its place there is told now and then
        at = now
    if tips_over(c, go.shape, at, 0.0, TIPS_OFF_M / 2):
        return False
    note(a, up=True)
    go.on_m = 0.0
    return True


TRACK_S = 0.5  # pallet_cam.py is told again so often that the way in goes on, and where the pallet is by the wheels


class NoLook(End):
    """The reading itself failed: nothing is said of the pallet."""


class NoWay(End):
    """The map has no way to the goal from where the truck stands (``reason``)."""

    def __init__(self, reason):
        super().__init__(f"갈 길이 없음: {reason}")
        self.reason = reason


class TooNear(NoWay):
    """The pallet stands within what the drive keeps off it, where the truck is: no way begins there, however long it is asked."""

    def __init__(self, reason):
        super().__init__(reason)
        self.args = ("팔레트가 너무 가까워 길이 시작되지 않음 — [운전하기]로 뒤로 물러난 뒤 다시 하세요",)


class NoAnswer(End):
    """The map's side did not answer in time."""


class NotThere(End):
    """The drive over the map ended somewhere else than where it was sent; the truck stands."""


class NoPlace(End):
    """The truck's place on the map was in doubt again by the time it was to be handed over; the lease is still held."""


class Stood(d.Again):
    """The wheels stand with the tips at the pallet: not pushed on, out and looked at anew."""


def easing(m):
    """m/s with ``m`` to go to where it is to be at d.V again."""
    return max(d.V, min(FREE_MPS, math.sqrt(d.V ** 2 + 2.0 * d.ACC * max(0.0, m))))


class Leg(ir.Drive):
    """One leg on the align's own pose, its standing turns over as soon as the motor is there: the watch runs at every command, the stop's included; the way rolled, forward and
    back added up, is held to the cap; the wheels' difference is judged by the loose link's estimate."""

    turn_deg_s, there_s, kept_s = 30.0, 0.2, 0.3

    def __init__(self, go, name, far, *, over=0.05, steer_at=0.0, side=0.08):
        self.push_on = PUSHES
        super().__init__(go.c, go.st, name, mean_cap=far + over, side_cap=far + side, time_cap=LEG_S)
        self.go, self.steer_at, self.amps, self.apart = go, steer_at, go.amps, 0.20
        self.watch, self.closing, self.was, self.went = None, False, None, 0.0
        self.watched_from = 0.0  # m rolled as the watch began
        self.roll_out, self.stopping = ROLL_OUT_M, False
        self.fresh()
        self.touching = 0  # pushes made at the pallet
        self.carrying = False  # the pallet goes along on the forks: the rules of the way out of it are not this leg's
        self.patient = False  # the drive to line up: going back it waits longer for the wheels (blind_most)

    def fresh(self):
        self.begun, self.broke = False, 0.0  # the wheels have turned; m/s: the most asked until they first did

    def begin(self):
        super().begin()
        self.was, self.went = self.c.travel(), 0.0

    def see(self, q):
        self.go.see(q)
        if self.was is None:
            return
        now = self.c.travel()
        self.went += sum(abs(a - b) for a, b in zip(now, self.was, strict=True)) / 2.0
        self.was = now
        if self.went > self.mean_cap + (self.roll_out if self.stopping else 0.0):
            raise d.Over(f"거리 상한: 앞뒤로 모두 {self.went:.2f} m (상한 {self.mean_cap:.2f})")
        if self.watch is not None:
            seen, rolled = None if self.go.eyes is None else self.go.eyes.seen(), abs(sum(now)) / 2.0 - self.watched_from
            if self.way < 0:
                self.go.pose = self.watch.held(self.go.pose, rolled)
            self.closing = self.watch.step(self.go.pose, rolled, **({} if seen is None else {"seen": seen})) or self.closing

    async def tick(self, want, deg, cmd_max=None):
        self.c.check()
        self.stopping = want <= 0.0
        self.see(self.c.q())  # before the command: nothing more is driven on what the watch refuses
        if want > 0.0 and self.started and self.cmd == 0.0 and self.v <= 0.0 and abs(self.c.speed()) < 0.005:
            self.again()  # it stood while the steering turned: on from a stand, the same way too
        if self.at_pallet() == "in" and self.begun:  # on into it: never more than it took to start
            cmd_max = min(d.CMD_MAX if cmd_max is None else cmd_max, max(self.broke, d.V))
        s_m = await super().tick(0.0 if self.closing else want, deg, cmd_max)
        self.begun = self.begun or self.loose  # a start after the bridge's own stop is held to the first one's too
        if not self.begun:
            self.broke = max(self.broke, self.cmd)
        return s_m

    def at_pallet(self):
        """"in": going on with a tip within TOUCH_M of the face or past it; "out": coming back with a blade in; None."""
        if self.carrying:
            return None
        tip = self.go.shape.nearer_tip(self.go.pose)
        return "in" if self.way > 0 and tip < TOUCH_M else "out" if self.way < 0 and tip < 0.0 else None

    def may_push(self):
        """At the pallet once a leg on the way in, once on the whole way out."""
        at = self.at_pallet()
        if at is None:
            return super().may_push()
        if at == "out":
            return pushed_out(self.go.a) <= 1
        self.touching += 1
        return self.touching <= 1

    def clear(self):
        """Not at the pallet: there wheels may stand because a blade touches."""
        return self.at_pallet() is None and super().clear()

    def blind_most(self, rolling):
        """Going back in the drive to line up, clear of the pallet, the wheels get longer to break loose: at 15 deg of steering the crawl's duty took
        2.4 to 2.6 s for it and the run ended there twice (the truck, 2026-12-23). Forward too while the tips are farther than
        CLEAR_M off: a person holds STOP, and a round finished comes first (user, 2026-12-23)."""
        most = super().blind_most(rolling)
        if not self.patient or self.at_pallet() is not None or self.way > 0 and self.go.shape.nearer_tip(self.go.pose) < CLEAR_M:
            return most
        return max(most, BACK_ROLL_M if rolling and self.started else BACK_BLIND_M)

    def stands(self, why):
        at = self.at_pallet()
        if at == "in":
            return Stood(why)
        if at == "out":  # nothing here tells whether the pallet comes along
            pushed_out(self.go.a, over=True)
            return End(f"포크를 빼는 중 다시 밀어도 바퀴가 섬 — 팔레트가 딸려 오는지, 걸린 것이 있는지 사람이 봅니다 ({why})")
        return super().stands(why)

    def give_up(self, why):
        """The leg ends here for ``why`` and only stands: nothing more is driven, so neither its way nor its steering ends the
        run any more -- the truck still coming to stand is watched by ``halt``."""
        if isinstance(why, d.Over) and self.at_pallet() == "in" and max(self.blind) > STOOD_M:
            why = Stood(f"{why}, 바퀴는 이미 서 있음")  # what was driven since the last count used the way up
        self.v = self.trim = 0.0
        self.mean_cap = self.side_cap = math.inf
        self.steer_at = self.aim = None
        self.c.put("gave_up", name=self.name, why=str(why), went_m=self.went)
        say(f"  {why} — 서서 다시 봅니다")
        return "over" if isinstance(why, d.Over) else "stood" if isinstance(why, Stood) else "steer"

    def bend(self):
        return self.go.steer.curvature()

    def ahead(self):
        """Metres it still rolls if told to stop now: since the counts were read, then the stop's own way. The wanted
        speed comes down at ACC and the real one with it, in the same time also where it is not the wanted one."""
        v = abs(self.c.speed())
        return v * (time.monotonic() - self.c.made_at() + LAG_S) + v * self.v / (2 * d.ACC)


class Eyes:
    """What the camera reads of the pallet's deck while the forks go in (pallet_cam.py's ``Track``): asked for, kept in the log and
    told. ``steers`` (a file LOOKS/insert_steer): the way in is steered by it, from its third read on; a camera that reads nothing
    leaves the way in as it was. The files are a thread's: the drive's loop hands over where it is and takes what has come."""

    def __init__(self, go, steers=False):
        self.steers, self.sight, self.was, self.push = steers, go.pa.Sight(go.shape.axle_tip), None, None
        self.poses = collections.deque(maxlen=200)  # (time.time(), the pose by the wheels): a read is of a frame taken before
        self.go, self.id, self.last, self.deepest = go, f"{os.getpid()}-{time.time()}", None, None
        self.path, self.back = go.a.looks / "track.json", go.a.looks / "tracked.json"
        self.want, self.came, self.over = None, collections.deque(), threading.Event()
        self.step()  # what to ask for, before the thread writes it
        self.files = threading.Thread(target=self.exchange, daemon=True)
        with contextlib.suppress(RuntimeError):  # no thread to be had: nothing is read
            self.files.start()

    def exchange(self):
        told, seen, wall = -math.inf, None, None
        while not self.over.wait(0.03):
            with contextlib.suppress(Exception):  # a record: whatever is wrong with it, the way in goes on
                if time.monotonic() - told > TRACK_S:
                    told = time.monotonic()
                    tmp = self.path.with_name("track.json.tmp")
                    tmp.write_text(json.dumps(self.want))
                    os.replace(tmp, self.path)
                at = self.back.stat().st_mtime_ns
                if at != seen:
                    seen, g = at, json.loads(self.back.read_text())
                    if g["id"] == self.id and g["wall"] != wall:  # a frame once, whatever was put in place between the two calls
                        wall = g["wall"]
                        self.came.append(g)
        with contextlib.suppress(OSError):
            self.path.unlink(missing_ok=True)

    def step(self):
        go = self.go
        with contextlib.suppress(Exception):
            by, now = go.pa.to_face(go.pose, go.rear_x), tuple(go.pose)  # now, by the wheels: a read is of a frame taken at ``wall``
            self.want = {"id": self.id, "face": by, "on_m": go.on_m}
            if self.was is not None:
                self.sight.rolled(self.was, now)
            self.was = now
            made = time.time() - (time.monotonic() - go.c.made_at())  # when the counts were read
            if not self.poses or made > self.poses[-1][0] + 1e-3:
                self.poses.append((made, now))
            while self.came:
                g = self.came.popleft()
                self.took(g, now)
                go.c.put("tracked", **g, wheels_face=by, wheels_gap_m=go.shape.room(go.pose), seen=self.sight.pose)

    def took(self, g, now):
        if not g.get("face"):
            return
        then = next((p for t, p in reversed(self.poses) if t <= g["wall"]), self.poses[0][1])
        _, y, w = self.go.pa.from_face(g["face"], self.go.rear_x)
        self.sight.took(self.go.pa.since((then[0], y, w), then, now))  # how far off the wheels tell better: 2.5 cm short by the deck's edge
        if self.last is None or self.last["tip_m"] - g["tip_m"] >= 0.05:
            say(f"  카메라: 포크 끝이 앞면 {'앞' if g['tip_m'] > 0 else '뒤'} {abs(g['tip_m']) * 100:.0f} cm, 팔레트가 {told_side(g['side_m'])}")
            self.last = g
        self.deepest = g

    def moved_to(self, pose):
        """The way in goes on by ``pose`` from here: reads are carried on by what the wheels roll after it."""
        self.was = tuple(pose)
        self.poses.clear()

    def seen(self):
        """Where the truck is by the camera, what the way in is steered and watched by; None: as without it."""
        return self.sight.pose if self.steers else None

    def cmd(self, leg, cmd, x1):
        """deg: the steering's command: ``cmd``, the straight one, until the camera says where the truck is; then the bend that
        ends in the pallet's middle."""
        go, at = self.go, self.seen()
        if at is None:
            return cmd
        from forklift_core.plant.steer_push import SteerPush

        if self.push is None:
            self.push, leg.steer_at = SteerPush(), None  # from here on this leg steers
            say("  카메라를 보고 조향을 고칩니다")
        q = go.c.q()
        want = go.steer.motor_for(go.pa.bend_in(go.shape, at, x1, go.k))
        return max(-Q_MAX_DEG, min(Q_MAX_DEG, math.degrees(self.push.step(time.monotonic(), want, q, True))))

    def end(self):
        self.over.set()
        with contextlib.suppress(Exception):
            g, at = self.deepest, self.sight.pose
            by_wheels, by_eye = (None if p is None else self.go.pa.to_face(p, self.go.rear_x)[1] for p in (self.was, at))
            self.go.c.put("tracked_all", read=g is not None, last=g, wheels_gap_m=self.go.shape.room(self.go.pose), steered=self.push is not None,
                          face_side_m=by_eye, wheels_face_side_m=by_wheels)
            if g is not None:
                say(f"  넣는 동안 카메라로 본 마지막: 포크 끝이 앞면 {'앞' if g['tip_m'] > 0 else '뒤'} {abs(g['tip_m']) * 100:.0f} cm, "
                    f"팔레트가 {told_side(g['side_m'])}, 옆 틈 {g['gap_m'] * 1000:.0f} mm")
            if by_eye is not None and self.go.shape.tip(at) < 0.0:  # where a ruler reaches: the left blade's outer gap less the right one's, halved
                say(f"  앞면에서 팔레트가 포크 가운데보다: 카메라로 {told_side(by_eye)}, 바퀴로 {told_side(by_wheels)} "
                    "(자로는 왼쪽 포크 바깥 틈에서 오른쪽 포크 바깥 틈을 뺀 값의 반, 왼쪽이 +)")


def told_side(m):
    return f"{'왼쪽' if m > 0 else '오른쪽'} {abs(m) * 1000:.0f} mm"


def pushed_out(a, *, over=False):
    """One more push on this way out of the pallet: how many now, those before a restart by itself included
    (pallet_round.py begins each stage without any). ``over``: that way out has ended."""
    path = a.looks / "out_pushes.json"
    if over:
        path.unlink(missing_ok=True)
        return 0
    try:
        n = int(json.loads(path.read_text()))
    except (OSError, ValueError, TypeError):
        n = 0
    path.write_text(str(n + 1))
    return n + 1


def shape_of(look, pa):
    return pa.Shape(axle_tip=look["axle_to_tip"], axle_lens=look["lens_x"] + look["rear_x"], depth=float(look["spec"].deck_depth_m),
                    width=float(look["spec"].deck_width_m), insert=look["insert_m"], side_room=float(look["fit"].m_eff_m),
                    blades_at=tuple(b[0] for b in look["blades"]))


CAMERA_S, LOOK_AGAIN_S = 60.0, 60.0  # waited for: a camera whose picture stands; looks that fail or the wheels turned in, one after the other


def camera_of(a):
    """Which camera process it is (pallet_cam.py's camera.json), None: untold."""
    try:
        return (a.looks / "camera.json").read_text()
    except OSError:
        return None


def camera_beat(a):
    """When the camera program last left a picture; the console's hub takes the file away as it ends."""
    try:
        return (a.looks / "live.jpg").stat().st_mtime
    except OSError:
        return -math.inf


async def camera_on(c, a, wait=None):
    """A camera that is being opened again is waited for."""
    t0, told = time.monotonic(), False
    while time.time() - camera_beat(a) > 5.0:
        if time.monotonic() - t0 > CAMERA_S:
            raise s.Passing("카메라 프로세스가 안 떠 있음 — pallet_cam.py 를 먼저 켜세요")  # it may be starting the device anew
        if not told:
            told = True
            say(f"  카메라 화면이 멈춰 있음(pallet_cam.py) — 돌아오면 이어 갑니다 ({CAMERA_S:.0f} s 까지)")
        c.check()
        if wait is not None:
            await wait()
        await asyncio.sleep(SEND_S)


def lift_table(a, top=False):
    """``top``: the forks may be at the very top now (put there onto a high platform); else no higher than the count is sure to stay below it."""
    from forklift_core.plant.lift_timed import load_lift_timed

    t = load_lift_timed(Path(a.repo) / "config" / "real" / "lift_timed.yaml")
    if t is None or a.lift_cm / 100.0 > (most := t.top_m + 1e-6 if top else t.raise_limit_m):
        raise End("승강 속도를 아직 안 쟀음(lift_timed.yaml)" if t is None else f"{a.lift_cm:.0f} cm 는 승강 끝({most * 100:.0f} cm)을 넘음")
    return t


def marked(a, shape):
    """(the goal's rear-axle pose, the pallet's box) in the map frame, of ``--pallet``."""
    x, y, w = a.pallet[0], a.pallet[1], math.radians(a.pallet[2])
    back, mid = BEFORE_M + shape.axle_lens, shape.depth / 2.0
    return ((x - back * math.cos(w), y - back * math.sin(w), w),
            [x + mid * math.cos(w), y + mid * math.sin(w), w, shape.depth, shape.width])


OVER_M, OVER_OFF_M, OVER_LEAST_M = 0.006, 0.004, 0.02  # the forks over the platform: 25 mm blades in a 37.5 mm hole; from there on a surface is one
OVER_GOES_M = 0.001, 0.0115  # tapped once already they go in at this too: the truck did at 2 and at 10 mm (2026-12-29), 40 s of taps after
# what goes by of a tap before the forks move: the 33 of 2026-12-29 lost 0.06 to 0.1 s, those under 0.07 s never moved them; learnt from
# the first on, within the bounds
TAP_DEAD_S, TAP_DEAD_BOUNDS_S, TAP_LEARN_M = 0.08, (0.05, 0.12), 0.010
# a height not reached yet is tapped on for as long as it comes nearer. Forks the camera sees no higher or lower after STUCK presses, each longer
# by LONGER_S, the last held for HELD_S with the motor held, do not go: the person's. Nothing else about the height ends a round. Going up the motor
# draws 1.2 A, 1.7 at the most, a pallet on them or not; held, 4.7 to 5.5 (truck 2026-12-23, twelve runs)
JAM_MA = 3000
STILL_M, STUCK, LONGER_S, HELD_S, LOOK_BACK_M, MOST_LOOKS = 0.002, 3, 0.1, 0.3, 0.15, 60
ON_FLOOR_M = 0.004  # so low the forks stand on the floor yet, by the camera
EDGE_M, LOW_M = 0.08, 0.02  # the pallet this far past the platform's edge, drawn to a few cm, before it is lowered; the least it then stands off the floor
LIP_M = 0.08  # the platform before the pallet, at most: the blades are 0.36 m long and go 0.275 in
TRIMS, TURNED_DEG = 6, 8.0  # a pallet may stand so far off the way it was marked
MARKED_M = 0.15  # and so far on over its platform: reckoned with where the map does not tell it
MARKED_OFF_M = 0.40  # a pallet marked so near a platform may stand on it: marked up to 0.3 m along and aside and 15 deg off (provisional)


def stands_on(drawn, pallet, shape, slack=0.0):
    """(the platform of ``drawn`` ([x, y, yaw, depth, width, surface], map frame) the pallet's middle is on, or nearest to within
    ``slack``; its surface m; how far it reaches before the pallet's face) or None: the pallet is on the floor."""
    x, y, w = pallet[0], pallet[1], math.radians(pallet[2])
    mx, my = x + shape.depth / 2 * math.cos(w), y + shape.depth / 2 * math.sin(w)
    best = None
    for p in drawn or ():
        px, py, pw, depth, width, high = p
        c, s_ = math.cos(pw), math.sin(pw)
        beside = max(abs((mx - px) * c + (my - py) * s_) - depth / 2, abs((my - py) * c - (mx - px) * s_) - width / 2, 0.0)
        if beside > slack or high < OVER_LEAST_M or best is not None and beside >= best[0]:
            continue
        u, v = (x - px) * c + (y - py) * s_, (y - py) * c - (x - px) * s_
        du, dv = -math.cos(w - pw), -math.sin(w - pw)  # out of the face, in the platform's frame
        lip = min((h - q * math.copysign(1.0, k)) / abs(k) for q, k, h in ((u, du, depth / 2), (v, dv, width / 2)) if abs(k) > 1e-9)
        best = beside, p, float(high), max(0.0, lip)
    return None if best is None else best[1:]


def way_off(platform, pallet, shape):
    """How far straight back the pallet goes until no part of it is over ``platform``, its heading as marked or TURNED_DEG off it."""
    px, py, pw, depth, width, _ = platform
    x, y = pallet[:2]

    def apart(back, w):
        corners = [(x - back * math.cos(w) + u * math.cos(w) - v * math.sin(w) - px, y - back * math.sin(w) + u * math.sin(w) + v * math.cos(w) - py)
                   for u in (0.0, shape.depth) for v in (-shape.width / 2, shape.width / 2)]
        for angle, half in ((pw, depth / 2), (pw + math.pi / 2, width / 2)):  # the sides of either: on one of them they part
            q = [cx * math.cos(angle) + cy * math.sin(angle) for cx, cy in corners]
            if min(q) >= half or max(q) <= -half:
                return True
        for angle, half, mid in ((w, shape.depth / 2, shape.depth / 2 - back), (w + math.pi / 2, shape.width / 2, 0.0)):
            reach = depth / 2 * abs(math.cos(angle - pw)) + width / 2 * abs(math.sin(angle - pw))
            at = (px - x) * math.cos(angle) + (py - y) * math.sin(angle)
            if abs(at - mid) >= half + reach:
                return True
        return False

    far = 0.0
    for turn in (-TURNED_DEG, 0.0, TURNED_DEG):
        w, back = math.radians(pallet[2] + turn), 0.0
        while back < 3.0 and not apart(back, w):
            back += 0.01
        far = max(far, back)
    return far


def keep_pallet(a, **what):
    """What the drive to the pallet and the raise found, for the round's later stages (pallet.json)."""
    path = a.looks / "pallet.json"
    try:
        was = json.loads(path.read_text())
    except (OSError, ValueError):
        was = {}
    path.with_suffix(".tmp").write_text(json.dumps({**was, "at": time.time(), **what}))
    os.replace(path.with_suffix(".tmp"), path)


async def tap(c, a, way, m, more_s=0.0):
    """The empty forks up or down by about ``m``: the lift's key held for that long, and ``more_s``. The camera tells how far it was."""
    t = lift_table(a, top=True)
    volts, end = (c.state.get("battery") or {}).get("v"), None
    left = t.start_delay_s + more_s + m / t.speed(1 if way == "up" else -1, loaded=False, volts=volts)
    c.put("lift_tap", way=way, m=m, press_s=left)
    a.pressed_at = time.monotonic_ns()
    end = time.monotonic() + left
    try:
        while time.monotonic() < end:
            c.check()
            await c.teleop(c.hold, live=True, lift=1 if way == "up" else -1)
            await asyncio.sleep(min(0.02, max(0.0, end - time.monotonic())))
    finally:
        if not c.closed:
            await c.teleop(c.hold, live=False)
    await c.neutral(0.6)


def learn(c, a, over):
    """What went by of the last tap before the forks moved, by the camera before and after it: the next one is held that much
    longer. 2026-12-29: 0.4-0.6 cm asked for, 0-1.7 mm gone, look after look."""
    was, a.tapped = getattr(a, "tapped", None), None
    if was is None:
        return
    way, m, before = was
    gone = (over - before) * (1 if way == "up" else -1)
    if m > TAP_LEARN_M and gone > m / 3.0:  # of a long one the lift's own speed is as much in doubt, unless it hardly moved them
        return
    lost = (m - gone) / lift_table(a, top=True).speed(1 if way == "up" else -1, loaded=False, volts=(c.state.get("battery") or {}).get("v"))
    dead = getattr(a, "tap_dead", {})
    least, most = TAP_DEAD_BOUNDS_S
    a.tap_dead = {**dead, way: min(most, max(least, dead.get(way, TAP_DEAD_S) + lost))}


async def lift_ma(c, a):
    """The lift's current (mA) at the end of the press begun at ``a.pressed_at``, once it had driven for HELD_S; None: not so long, or not told."""
    from forklift_core.plant.lift_timed import H_CHANNEL

    since, until, rec = getattr(a, "pressed_at", None), time.monotonic_ns(), newest(a)
    if since is None:  # nothing pressed by this program
        return None

    def read():
        rows = [] if rec is None else s.press_rows(rec, since, until, PRESS_ROWS)
        on = [m for m in rows if m["duty_e4"][H_CHANNEL]]
        if not on or on[-1]["host_ns"] - on[0]["host_ns"] < HELD_S * 1e9:
            return None
        last = [abs(m["current_ma"][H_CHANNEL]) for m in on if on[-1]["host_ns"] - m["host_ns"] <= 50_000_000 and "CURRENT_SENSE_INVALID" not in m["fault_flags"]]
        return min(last) if len(last) >= 3 else None

    reading = asyncio.create_task(asyncio.to_thread(read))
    while not reading.done():
        await c.neutral(s.SEND_S)
        await asyncio.sleep(0)
    return reading.result()


async def trim(c, a, over, on_floor=False, again=False, more_s=0.0):
    """The forks brought to OVER_M over the platform from ``over``; False: they are there. ``on_floor``: they stand on the floor
    yet, where the lift's slack is wound off first. ``again``: tapped already, so what goes in will do. ``more_s``: held longer, the last not having moved them."""
    learn(c, a, over)
    off = OVER_M - over
    if abs(off) <= OVER_OFF_M or again and OVER_GOES_M[0] <= over <= OVER_GOES_M[1]:
        return False
    say(f"  포크가 플랫폼 면에서 {over * 1000:+.0f} mm — {abs(off) * 1000:.0f} mm {'올립니다' if off > 0.0 else '내립니다'}")
    way = "up" if off > 0.0 else "down"
    slack = lift_table(a, top=True).floor_delay_s if on_floor and way == "up" else 0.0
    await tap(c, a, way, abs(off), getattr(a, "tap_dead", {}).get(way, TAP_DEAD_S) + slack + more_s)
    a.tapped = None if slack or more_s else (way, abs(off), over)
    return True


def holder(c):
    return (c.state.get("lease") or {}).get("holder")


async def person(c, ok, missing, wait_s):
    """Waits for ``ok()``, saying what is ``missing()`` as it changes; True: it had to. Somebody had the lease meanwhile, so what
    comes next is judged from the generation now -- never over a STOP, which is left for the caller."""
    end, said = time.monotonic() + wait_s, None
    while not ok():
        c.check()
        why = missing()
        if time.monotonic() > end:
            raise End(why)
        if why != said:
            said = why
            say(f"  {why} ({wait_s:.0f} s 까지 기다립니다)", big=True)
        await asyncio.sleep(0.05)
    if said is not None and c.state["mode"] != "STOPPED":
        c.first_gen = c.state["control_gen"]
    return said is not None


async def free(c):
    await person(c, lambda: holder(c) is None or c.state["mode"] == "STOPPED",
                 lambda: f"조종권을 {holder(c)} 가 쥐고 있음 — 콘솔 화면에서 조종권을 반납하면 바로 이어 갑니다", WAIT_S)


async def ready(c, a):
    """What a run is sure to need, before the lease: nothing has moved yet."""
    if a.kind not in ("lift", "clear"):
        await camera_on(c, a)
    if a.until == "lift":
        lift_table(a)
    if a.kind != "go":
        await free(c)


def not_ready(g):
    """What the person does so that the drive over the map can begin, after a console that was started again too."""
    loc = g.get("localize") or {}
    if g.get("child") is False:  # its last word may still say accepted, in the zone
        gone = g.get("child_gone") or {}
        told = f" ({gone['times']}번째 꺼짐, 까닭: {gone['why']})" if gone else ""
        return f"차 자리를 찾는 프로그램이 꺼져 다시 켜는 중임{told} — 차를 그대로 두고 기다리세요. 되풀이되면 콘솔을 껐다 켜세요"
    if g.get("wheels_ok") is False:
        return "콘솔이 켜진 뒤 바퀴가 아직 안 굴렀음 — 화면에서 조종권을 받아 앞뒤로 조금 굴리고, 조종권을 반납하세요"
    if loc.get("candidates"):
        return "차가 있을 만한 자리가 여럿임 — 화면의 지도에서 차가 있는 곳을 고르고, 조종권을 반납하세요"
    if loc.get("status") == "accepted":
        return "차가 지도에서 달릴 수 있는 구역 밖에 있음 — 원격조종으로 구역 안에 옮기고, 조종권을 반납하세요"
    return (f"차 위치를 모름({loc.get('reason') or 'not_localized'}) — 차를 세워 두고 화면에 '위치 잡힘'이 나오기를 기다리세요. "
            "화면에 흐리게 그린 자리가 맞으면 [여기가 맞습니다]를, 아니면 [지도에서 직접 놓기]나 [차 자리 찍기로]로 차가 있는 자리를 누르세요")


async def answer(c, gid, until, why):
    """The goto client's answer to the goal ``gid`` this program set, the lease held. None comes while the client does not know where the
    truck stands or is begun again, and the person who can say it needs the lease (whole run 2027-01-01: refused for 127 s): it is given
    back until the client is ready, the goal stands and its answer is waited for on. None: the goal is gone (they said the place, a
    STOP), to be asked for anew; the lease is not held then."""
    def view():
        return c.state.get("goto") or {}

    def got():
        return (view().get("snap") or {}).get("goal_id") == gid

    while True:
        await until(lambda _: got() or not view().get("ready"), ANSWER_S, lambda: why)
        if got():
            return view()["snap"]
        c.put("answer_waits", goal_id=gid, why=not_ready(view()))
        await give_back(c)
        await client_ready(c, PLACE_S)
        if (view().get("goal") or {}).get("goal_id") != gid:
            return None
        await take(c)


async def client_ready(c, wait_s):
    """Waits for the goto client to know where the truck stands and for the lease to be free; a STOP ends it."""
    def view():
        return c.state.get("goto") or {}

    await person(c, lambda: view().get("ready") and holder(c) is None or c.state["mode"] == "STOPPED",
                 lambda: "이동 준비가 안 됨: " + (not_ready(view()) if not view().get("ready") else f"조종권을 {holder(c)} 가 쥐고 있음 — 화면에서 반납하면 바로 갑니다"), wait_s)
    if c.state["mode"] == "STOPPED":
        raise End("STOP 상태 — 콘솔에서 정지를 풀고 다시 실행")


async def take(c):
    r = await c.must("lease_request")
    c.lease = r["lease_id"]
    if r.get("control_gen") != c.first_gen:
        raise End("조종권을 받는 사이 STOP 이나 모드 변경이 있었음 — 다시 확인하고 실행")


async def drop_ahead(c, a, until):
    """Before anything moves: whether the loaded truck can stand where the pallet is to go, back out of it, and get there from
    here. The map's own answer to that goal; nothing is handed over."""
    import pallet_put as pp

    pp.in_aisle(a)
    sh, snap = pp.shape(a), None
    put = pp.on_platform(((c.state.get("goto") or {}).get("localize") or {}).get("platforms"), a.then, sh)
    if put is not None and put["on_m"] > (top := pp.high_put_m(lift_table(a))):
        raise End(f"내릴 플랫폼의 면 {put['on_m'] * 100:.0f} cm 는 포크가 들 수 있는 높이({top * 100:.0f} cm 까지 놓음)에 너무 가까워 못 놓음")
    at = pp.standing(a.then if put is None else put["before"], sh)
    while snap is None:
        if c.lease is None:
            await take(c)
        gid = f"{s.ME}-drop-{time.time():.2f}"
        try:
            await c.must("goto_set", goal=list(at[:2]), yaw=at[2], goal_id=gid, avoid=[], outline=pp.outline(sh), **pp.room_asked(put), **narrow(a), **round_others(a))
        except s.Refused as no:
            if no.reason not in PLACE_OPEN:
                raise
            await give_back(c)
            await client_ready(c, PLACE_S)
            continue
        snap = await answer(c, gid, until, "놓을 자리를 묻는 답이 안 옴")
    c.put("drop_ahead", at=at, snap={k: v for k, v in snap.items() if k != "path"})
    if snap.get("pose") is None and snap.get("reason") == "timeout":
        say("  놓을 자리로 가는 길을 시간 안에 못 찾음 — 싣고 나서 다시 찾습니다")
        return
    off = None if snap.get("pose") is None else math.dist(snap["pose"][:2], at[:2])
    if off is None or snap.get("confirm"):
        raise End("놓을 자리에 " + ({"no_spot": "실은 차가 설 틈이 없음(앞뒤 여유까지)", "no_path": "실은 차가 갈 길이 없음"}.get(snap.get("reason"), str(snap.get("reason")))
                  if off is None else f"못 섬: 가장 가까운 자리가 {off:.2f} m 떨어짐") + " — 아직 아무것도 안 움직였습니다. 다른 자리로: pallet_round.py next --drop X Y YAW")
    say("  놓을 자리 확인: 설 수 있고 길이 있음" + (f" ({off:.2f} m 옮긴 자리)" if off > 0.05 else ""))


async def give_back(c):
    """The lease back before anything was driven; what comes next is judged from the generation then."""
    await c.must("lease_release")
    c.lease = c.gen = None
    await asyncio.sleep(0.2)  # told every 0.1 s: a lease taken just before is not in the last state yet, nor is its end
    end = time.monotonic() + 3.0
    while holder(c) is not None:
        c.check()
        if time.monotonic() > end:
            raise s.Passing("조종권 반납이 화면에 안 나타남")
        await asyncio.sleep(0.05)
    if c.state["mode"] == "STOPPED":
        raise End("STOP 상태 — 콘솔에서 정지를 풀고 다시 실행")
    c.first_gen = c.state["control_gen"]


async def warned(c):
    """``s.countdown`` where somebody has been warned already (pallet_round.py's one count): the steering held as it stands."""
    c.hold = c.hold_of(c.q())
    await c.neutral(0.1)


async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
    """The camera's look (latest.json) with the face expected at ``expect``; ``wait()`` runs until it is there. ``on_m``: the height of
    the platform the forks are raised to. ``n``: of so many frames, None: as many as the camera takes. ``taken()`` is called when
    they are taken, again where another camera process took them anew: the truck need not stand still for the reckoning."""
    await camera_on(c, a, wait)
    me, asked_of = f"{os.getpid()}-{time.time()}", camera_of(a)
    tmp = a.looks / "ask.json.tmp"
    question = json.dumps({"id": me, "teach": None, "far": True, "expect": expect, "on_m": on_m, "n": n})
    tmp.write_text(question)
    os.replace(tmp, a.looks / "ask.json")
    end, said, told = time.monotonic() + ASK_S, None, False
    while said is None:
        if time.monotonic() > end:
            raise s.Passing(f"보기의 답이 {ASK_S:.0f} s 안에 없음")
        c.check()
        await wait()
        await asyncio.sleep(SEND_S)
        if (now := camera_of(a)) != asked_of:  # the camera process is another one now: the question went with the old
            asked_of, told = now, False
            tmp.write_text(question)
            os.replace(tmp, a.looks / "ask.json")
        if not told and taken is not None and said_id(a.looks / "taken.json") == me:
            told = True
            taken()
        try:
            said = json.loads((a.looks / "answer.json").read_text())
        except (OSError, ValueError):
            continue
        said = said if said.get("id") == me else None
    g = latest(a)
    if g.get("id") != me:  # not a pallet unread: the reading itself failed, nothing is moved for it
        raise NoLook("보기가 실패함: " + " / ".join(said.get("lines") or ["결과 파일이 이 보기의 것이 아님"]))
    return g


def said_id(path):
    """Which look the file is of; None: of none."""
    try:
        return json.loads(path.read_text()).get("id")
    except (OSError, ValueError):
        return None


def latest(a):
    try:
        return json.loads((a.looks / "latest.json").read_text())
    except (OSError, ValueError):
        return {}


def within(p, shape, zone):
    (near, far), side, deg = zone
    return near <= shape.lens(p) <= far and abs(p[1]) <= side and abs(math.degrees(p[2])) <= deg


async def here_already(c, a, shape, pa, p):
    """The truck's pose to the pallet by a look from where it stands, ``p`` by the map; None: the drive over the map is needed."""
    if not within(p, shape, NEAR):
        return None
    say("지도로는 이미 팔레트 앞입니다. 가기 전에 먼저 봅니다", big=True)
    before = c.counts()

    async def wait():
        pass

    try:
        g = await ask(c, a, pa.to_face(p, -a.setup["rear_x"]), wait)
    except NoLook as why:
        say(f"  {why} — 지도로 갑니다")
        return None
    face = g.get("face") or (g.get("rough") or {}).get("face")
    at = None if face is None else pa.from_face(face, -a.setup["rear_x"])
    mark = pa.to_face(p, -a.setup["rear_x"])
    c.put("here_already", by_map=p, pose=at)
    if at is None or c.counts() != before or math.dist(face[:2], mark[:2]) > SAME_M or shape.nearer_tip(at) <= 0.0:
        say("  여기서는 표시한 팔레트를 못 읽음 — 지도로 갑니다")
        return None
    say(f"  읽힘: 포크 끝이 앞면 앞 {shape.tip(at) * 100:.0f} cm, 옆 {at[1] * 100:+.0f} cm, {math.degrees(at[2]):+.0f}° — 지도로 가지 않고 바로 맞춥니다")
    told_off(c, face, mark)
    a.look, a.look_counts = g["id"], before
    return at


def told_off(c, face, mark):
    """How far the pallet's first read is from where it was marked, both faces (x, y, yaw) in base_link, as seen from the truck."""
    x, y, w = mark
    dx, dy, turn = face[0] - x, face[1] - y, math.degrees(math.remainder(face[2] - w, math.tau))
    ahead, left = dx * math.cos(w) + dy * math.sin(w), dy * math.cos(w) - dx * math.sin(w)
    c.put("mark_off", ahead_m=ahead, left_m=left, deg=turn)
    parts = [f"{abs(ahead) * 100:.0f} cm {'멀리' if ahead > 0 else '가까이'}" if abs(ahead) >= 0.005 else "",
             f"{'왼쪽' if left > 0 else '오른쪽'} {abs(left) * 100:.0f} cm" if abs(left) >= 0.005 else "",
             f"{'왼쪽' if turn > 0 else '오른쪽'}으로 {abs(turn):.0f}° 돌아가 있음" if abs(turn) >= 0.5 else ""]
    if any(parts):  # none: the same, or told already on the way here
        say(f"찍은 자리와 찾은 자리: {' · '.join(x for x in parts if x)}", big=True)


class Way:
    """How long the drive over the map has got nowhere."""

    def __init__(self):
        self.since, self.least, self.n, self.held_at, self.seen = time.monotonic(), math.inf, 0, None, False

    def held_again(self, reason, here, goal, known) -> bool:
        """Whether a drive to ``goal`` ended with its way held, by ``reason``, where the one before it to there did, both by what the map has
        (``known``; what it has not may walk off, and is waited for): each has looked for other ways
        and made its short moves for two minutes, and in the records none after the second got on (mock 2027-01-01: 460 s on one spot, then a person)."""
        was, self.held_at = self.held_at, (here, goal) if reason == "way_blocked" and known and here is not None else None
        return was is not None and self.held_at is not None and all(
            math.dist(p[:2], q[:2]) < m and abs(math.remainder(p[2] - q[2], math.tau)) < HELD_TURN_RAD for p, q, m in zip(was, self.held_at, (HELD_SPOT_M, 0.01)))

    def rest(self, left_m=math.inf, seen=False):
        """The wait before the next try, ``left_m`` from the goal now; None: no nearer for WAY_S, SEEN_S once what the map does not have was ``seen``
        in the way: a look that failed meanwhile does not say that it is gone."""
        now = time.monotonic()
        if left_m < self.least - NEARER_M:
            self.since, self.least, self.n, self.seen = now, left_m, 0, False
        self.seen = self.seen or seen
        if now - self.since > (max(WAY_S, SEEN_S) if self.seen else WAY_S):
            return None
        self.n += 1
        return min(REST_S[1], REST_S[0] * 2.0 ** (self.n - 1))


HAND = {"back": "손으로 뒤로", "ahead": "손으로 앞으로"}


def held_by(held) -> str:
    """What held the way, as a person beside the truck sees it (``goto_drive.by_hand``)."""
    ahead, left = held["ahead_m"], held["left_m"]
    end = "앞" if ahead > 0.9 else "뒤" if ahead < 0.1 else "옆"  # of an outline from 0.17 behind the axle to the tips 1.29 before it
    side = "" if abs(left) < 0.2 else "왼쪽" if left > 0 else "오른쪽"
    return f"차의 {f'{side} {end}'.strip()}에 있는 {'지도의 물건' if held['known'] else '지도에 없던 것'}에 막힘"


def move_by(held) -> str:
    """How a person moves the truck from it; neither straight back nor ahead frees it: away from it, by what they see."""
    return f"{HAND[held['move']]} {held['move_m']:.2f} m 쯤" if held["move"] else "손으로 그것에서 떨어지게"


def too_near(p, shape, clear_m: float) -> bool:
    """Whether the empty truck at ``p`` (the pallet's frame) has the pallet within ``clear_m``."""
    from forklift_core.planning.geometry import Bounds, Footprint, Rectangle
    from forklift_core.planning.grid_collision import make_checker

    box = Rectangle(shape.depth / 2, 0.0, shape.depth, shape.width, 0.0)
    return not make_checker((box,), Footprint(shape.axle_tip, 0.17, 0.36), Bounds(-9.0, 9.0, -9.0, 9.0), None).free(tuple(p), clear_m)


async def rest(c, for_s):
    """Waits before the drive over the map is tried again, less long when the truck is somewhere else: a person may have moved it or
    picked its place and given the lease back. A STOP ends it, and is not gone on over."""
    def place():
        return place_now(c).get("pose")

    begun, was = time.monotonic(), place()
    while time.monotonic() - begun < for_s and c.state["mode"] != "STOPPED":
        c.check()
        if holder(c) is not None and time.monotonic() - begun > 1.0:
            break  # somebody took the lease: gone on once it is given back (goto), never once it ran out by itself
        now = place()
        if was is not None and now is not None and (math.dist(now[:2], was[:2]) > 0.02 or abs(math.remainder(now[2] - was[2], 2 * math.pi)) > 0.02):
            break
        await asyncio.sleep(min(0.05, for_s))
    if c.state["mode"] != "STOPPED":
        c.first_gen = c.state["control_gen"]


async def goto(c, a, way=None, wait=True):
    """The console page's own order (tests/integration/goto_page.py): the lease, the goal with the pallet to go round, the
    truck handed to goto_drive.py and watched until that goal ends. Only an arrival goes on, and the lease is then taken
    on the generation the bridge ended it with (main_async): whoever came between, or a STOP, ends it there. One that failed is
    tried again (``way``); without ``wait`` no way from here is the caller's at once."""
    from forklift_core.survey import pallet_align as pa

    way = way or Way()

    def view():
        return c.state.get("goto") or {}

    async def until(ok, wait_s, why):
        end = time.monotonic() + wait_s
        while not ok(view()):
            c.check()
            if time.monotonic() > end:
                raise NoAnswer(why())
            await asyncio.sleep(0.05)

    left = view().get("goal") or {}  # begun again (pallet_round.py): the console kept the goal, the truck stands for its page's watch
    if left.get("handed") and s.ME in (left.get("watcher"), left.get("setter")) and a.pallet is not None and left.get("yaw") is not None:
        goal, _ = marked(a, shape_of(a.setup, pa))
        if math.dist(left["goal"], goal[:2]) < 1e-3 and abs(math.remainder(left["yaw"] - goal[2], 2 * math.pi)) < 1e-3:
            say("앞서 가던 이동을 이어서 지켜봅니다", big=True)
            snap = view().get("snap") or {}
            spot, goal = snap.get("pose") or goal, by_walls(a, goal, snap)
            return await watched(c, a, left["goal_id"], goal, shape_of(a.setup, pa), from_mark(a, goal, spot), way, wait)
    await ready(c, a)
    if c.state["mode"] == "STOPPED":
        raise End("STOP 상태 — 콘솔에서 정지를 풀고 다시 실행")
    if not view().get("map_id"):
        raise End("콘솔이 지도 이동 모드가 아님")
    await client_ready(c, PLACE_S if way.n else WAIT_S)
    if (last := getattr(way, "ended", None)) is not None and (view().get("goal") or view().get("ended") or {}).get("goal_id") != last:
        raise End("그사이 다른 곳으로 가는 이동이 시작됨")  # by a person, while this one waited to be tried again
    shape = shape_of(a.setup, pa)
    if getattr(a, "ahead", None) is not None:
        x, y, w = place_now(c)["pose"]
        far = shape.axle_tip + a.ahead
        a.pallet = [x + far * math.cos(w), y + far * math.sin(w), math.degrees(w)]
        a.ahead = None  # begun again from elsewhere, it is still that pallet
        keep_pallet(a, pallet=a.pallet)  # for the round's later stages
        say(f"차는 지도 ({x:.2f}, {y:.2f}) {a.pallet[2]:.0f}°, 팔레트 앞면은 그 앞 --pallet {a.pallet[0]:.2f} {a.pallet[1]:.2f} {a.pallet[2]:.0f}")
    goal, box = marked(a, shape)
    if a.kind == "go":
        drawn = (view().get("localize") or {}).get("platforms")
        on, by = stands_on(drawn, a.pallet, shape), stands_on(drawn, a.pallet, shape, MARKED_OFF_M)
        w = math.radians(a.pallet[2])  # marked before it: at least so much farther on it stands, for where the map tells nothing later; aside of it, none
        short = next((f for f in np.arange(0.0, MARKED_OFF_M, 0.02) if stands_on(drawn, [a.pallet[0] + f * math.cos(w), a.pallet[1] + f * math.sin(w), a.pallet[2]], shape)), 0.0)
        on = by if getattr(a, "beside_on", False) else on
        high, limit = 0.0 if on is None else on[1], lift_table(a).raise_limit_m if by else 0.0
        a.on_cm = high * 100.0
        keep_pallet(a, pallet=a.pallet, on_m=high, off_m=0.0 if on is None else way_off(on[0], a.pallet, shape) + float(short),
                    beside_on=on is None and by is not None and by[1] + OVER_LEAST_M <= limit)
        if noted(a).get("stage"):  # an earlier round's raise or clear
            note(a, stage=None, clear=None, left_s=None, press=None)
        if on is not None:
            if high + OVER_LEAST_M > limit:
                raise End(f"플랫폼 면 {high * 100:.0f} cm 는 포크가 들 수 있는 높이({limit * 100:.0f} cm)에 너무 가까워 못 집음")
            say(f"팔레트가 그려 둔 플랫폼({high * 100:.0f} cm) 위에 있{'는 것으로 봅' if getattr(a, 'beside_on', False) else '습'}니다. 앞에 서면 포크를 그 높이로 올립니다", big=True)
            if on[2] > LIP_M:
                say(f"  주의: 플랫폼이 팔레트 앞으로 {on[2] * 100:.0f} cm 나와 있음 — {LIP_M * 100:.0f} cm 를 넘으면 차가 먼저 닿아 포크가 덜 들어갈 수 있습니다")

    def seen_from_face(at):
        return from_mark(a, goal, at)

    stands = place_now(c).get("pose") if a.kind == "go" else None
    if stands is not None and not (a.looks / "home.json").exists():  # pallet_round.py goes back there at the end
        (a.looks / "home.json").write_text(json.dumps({"at": time.time(), "pose": list(stands)}))
    here = None if stands is None else await here_already(c, a, shape, pa, seen_from_face(stands))
    if here is not None:
        if getattr(a, "then", None) is not None:
            await take(c)
            was = c.first_gen
            await drop_ahead(c, a, until)
            a.then, waited = None, c.first_gen != was
            await give_back(c)
            if waited:  # the lease was given back meanwhile: the truck may have been moved
                return await goto(c, a, way, wait)
        a.start = here
        return
    gid, way.ended = f"{s.ME}-{time.time():.2f}", None
    await take(c)
    if getattr(a, "then", None) is not None:
        await drop_ahead(c, a, until)
        a.then = None  # once
    try:
        # the trailer's walls say the way in, a mark is some degrees off; the forks go by the camera. Not the way home: they stand beside the pallet
        beside = getattr(a, "beside", None) if a.kind == "go" else None
        await c.must("goto_set", goal=list(goal[:2]), yaw=goal[2], goal_id=gid, avoid=[*KEEP_OFF, *([] if box is None else [box])], **narrow(a), **round_others(a),
                     **({"beside": list(beside)} if beside and box is not None else {}))
    except s.Refused as no:
        if no.reason not in PLACE_OPEN:
            raise
        return await place_again(c, a, way, wait, NoPlace(str(no)))
    say(f"갈 곳: 렌즈가 앞면 앞 {BEFORE_M} m, 뒷바퀴 축이 지도 ({goal[0]:.2f}, {goal[1]:.2f}) {a.pallet[2]:.0f}°. 길을 찾습니다", big=True)
    try:
        snap = await answer(c, gid, until, "길 찾기의 답이 안 옴")
        if snap is None:
            way.since = time.monotonic()  # a person was waited for: no time the drive got nowhere in
            return await goto(c, a, way, wait)
    except NoAnswer:
        snap = {"reason": "no_answer"}
    c.put("snap", goal=goal, box=box, snap={k: v for k, v in snap.items() if k != "path"})
    if snap.get("pose") is None:
        none, at = NoWay(snap.get("reason")), place_now(c).get("pose")
        if none.reason in ("no_path", "timeout") and box is not None and at is not None and math.dist(at[:2], a.pallet[:2]) < 3.0 and too_near(
                seen_from_face(at), shape, AISLE_CLEAR_M if "narrow" in narrow(a) else GOTO_CLEAR_M):
            raise TooNear(none.reason)
        # that spot is taken whoever asks from where
        for_s = way.rest() if (wait or none.reason == "no_answer") and none.reason != "no_spot" else None  # no answer: not a no
        if for_s is None:
            raise none
        await give_back(c)
        c.put("goto_again", why=str(none), after_s=for_s, n=way.n)
        say(f"  {none} — {for_s:.0f} s 뒤, 또는 차를 옮기고 조종권을 반납하면 다시 찾습니다 ({way.n} 번째, {WAY_S:.0f} s 까지)", big=True)
        await rest(c, for_s)
        return await goto(c, a, way, wait)

    if abs(snap.get("squared_deg") or 0.0) >= 0.5:
        say(f"  찍은 각도를 지도의 옆벽에 맞춰 {snap['squared_deg']:+.1f}° 돌려 앞까지 갑니다. 넣을 때는 카메라가 읽은 각도로 넣습니다")
    if SERVES is not None and not SERVES(snap["pose"]):
        raise NoWay("moved_away")
    def in_reach(p):
        return within(p, shape, SPOT)
    faces = by_walls(a, goal, snap)
    p = from_mark(a, faces, snap["pose"])
    if not in_reach(p):
        raise End(f"팔레트 앞에 설 자리가 없어 옮겨진 자리에서는 못 맞춤: 앞면까지 {shape.lens(p):.2f} m, 옆 {p[1]:+.2f} m, {math.degrees(p[2]):+.0f}°")
    if snap.get("confirm"):
        await c.must("goto_set", goal=list(goal[:2]), yaw=goal[2], goal_id=gid, confirm=True, snap_pose=snap["pose"])

    try:
        return await watched(c, a, gid, faces, shape, p, way, wait)
    except NoPlace as why:
        return await place_again(c, a, way, wait, why)


async def place_again(c, a, way, wait, why):
    """The lease given back and the drive asked for anew: ``goto`` waits for the place first, a person's word on it too."""
    if way.rest() is None:
        raise why
    c.put("goto_again", why=str(why), after_s=0.0, n=way.n)
    say(f"  {why} — 자리가 정해지면 다시 찾습니다", big=True)
    await give_back(c)
    return await goto(c, a, way, wait)


async def hand_over(c):
    """The truck to goto_drive.py. A look taken while the way was searched may have left the truck's place open (a wheel's
    bad reading, 2026-12-26): refused for that alone, it is asked for again; for anything else it ends as ever."""
    try:
        await c.must("lease_release", handoff="goto")
    except s.Refused as no:
        if (no.reason, no.detail) == ("goto_not_ready", "place"):
            raise NoPlace("길을 찾는 사이 차 자리가 다시 불확실해짐") from no
        raise


def by_walls(a, goal, snap):
    """The goal about the pallet's marked face as the goto client turned it to the trailer's walls: what stands before the pallet is judged so too."""
    turn = math.radians(snap.get("squared_deg") or 0.0)
    dx, dy = goal[0] - a.pallet[0], goal[1] - a.pallet[1]
    return (a.pallet[0] + dx * math.cos(turn) - dy * math.sin(turn), a.pallet[1] + dx * math.sin(turn) + dy * math.cos(turn), goal[2] + turn)


def from_mark(a, goal, at):
    """The map pose ``at`` in the frame of the pallet's marked face."""
    dx, dy = (at[i] - a.pallet[i] for i in (0, 1))
    cw, sw = math.cos(goal[2]), math.sin(goal[2])
    return dx * cw + dy * sw, dy * cw - dx * sw, math.remainder(at[2] - goal[2], 2 * math.pi)


async def watched(c, a, gid, goal, shape, p, way, wait):
    """The truck handed to goto_drive.py (unless it is already), watched until that goal ends, and what comes after it. The console keeps the goal while
    this program is not heard (the truck stands): one that is meant to end here is cancelled, one the link broke off is not. ``p``:
    where it is to stop, from the pallet's face."""
    def view():
        return c.state.get("goto") or {}

    def in_reach(p):
        return within(p, shape, SPOT)

    async def watch():
        while True:
            await c.send({"t": "goto_watch", "session_epoch": c.epoch, "goal_id": gid})
            (a.looks / "rest.json").touch()  # pallet_cam.py: nothing saved or drawn while it is driven over the map
            await asyncio.sleep(0.25)

    watcher, others = None, False
    try:
        if c.lease is not None:
            await hand_over(c)
            c.lease = c.gen = None
        watcher = asyncio.create_task(watch())
        said, end, last = None, time.monotonic() + GOTO_S, time.monotonic()
        while (view().get("ended") or {}).get("goal_id") != gid:  # a way out of here closes the socket: the bridge stops the truck
            try:
                c.check()
            except s.Passing:  # it is not this program that drives
                if c.closed or time.monotonic() - c.state_at > STATE_GONE_S:
                    raise
            if watcher.done():
                raise s.Passing("지켜보는 신호를 못 보냄")
            now, waits = time.monotonic(), (view().get("goal") or {}).get("waiting")
            others = (view().get("goal") or view().get("ended") or {}).get("goal_id") not in (None, gid)
            if others:  # set by somebody while the state did not come
                raise End("그사이 다른 곳으로 가는 이동이 시작됨")
            st = view().get("status") or {}
            blind = st.get("warning") == "no_scans"
            end, last = end + (now - last if waits or blind else 0.0), now  # standing for its page or for the lidar: not on the way
            if now > end:
                raise End(f"{GOTO_S:.0f} s 안에 도착하지 못함")
            if (told := (st.get("phase"), bool(waits), bool(waits and waits.get("press")), blind)) != said:
                said = told
                say(f"  이동: {told[0]} (남은 거리 {st.get('remaining_m')})" + (
                    " — 라이다 값이 들어오지 않아 서서 기다립니다. 다시 들어오면 이어 갑니다" if blind else "" if not waits else " — 이 프로그램의 신호가 끊겼던 동안 서 있음" + (": 화면의 [이어 가기]를 누르면 갑니다" if told[2] else "")), big=told[2] or blind)
            await asyncio.sleep(0.05)
        ended, way.ended = view()["ended"], gid
        c.first_gen = ended["control_gen"]
    except BaseException as exc:
        # not one refused at the handover, nor somebody else's
        if not isinstance(exc, s.Passing) and not c.closed and not others and (c.lease is None or not isinstance(exc, End)):
            with contextlib.suppress(End, OSError):
                await c.request("stop", source="goto_cancel", wait_s=1.5)
        raise
    finally:
        if watcher is not None:
            watcher.cancel()
        (a.looks / "rest.json").unlink(missing_ok=True)
    st = view().get("status") or {}  # where the goto client believes the truck stands, not where it was sent
    here = st.get("pose") if st.get("goal_id") == gid else None
    c.put("goto_ended", ended=ended, control_gen=c.first_gen, pose=here)
    if here is not None:
        p = from_mark(a, goal, here)
    why = f"{ended.get('end')} {ended.get('reason') or ''}".strip()
    if ended.get("end") == "stopped":
        say(f"이동이 멈춤: {ended.get('why') or ended.get('reason') or ''}", big=True)
        stood = c.state["mode"] == "STOPPED"
        for _ in range(20):  # the state that says STOPPED may come after the one that says the goal ended
            await asyncio.sleep(0.05)
            stood = stood or c.state["mode"] == "STOPPED"
        waited = await person(c, lambda: c.state["mode"] != "STOPPED" and holder(c) is None, lambda: "사람이 할 일: 앞뒤를 보고, 화면에서 정지를 "
                              "풀고, 조종권을 반납하세요. 반납하면 같은 곳으로 다시 갑니다(그만두려면 여기서 Ctrl+C)", CLEAR_S)
        if waited or stood:  # or cleared and given back within that second
            c.first_gen = c.state["control_gen"]
            return await goto(c, a, way, wait)
    if ended.get("end") != "arrived":
        lost = LOST.get(ended.get("reason"))
        if ended.get("end") == "failed" and ended.get("reason") in NEAR_ENOUGH and here is not None and MISSED is not None and in_reach(p):
            say(f"  {why}, 그래도 팔레트를 볼 수 있는 자리라 이어 갑니다")
        else:
            if ended.get("end") == "failed" and BACK_ON is not None and BACK_ON(ended.get("reason")):
                raise NoWay(ended["reason"])
            # a stop that is still on was a person's (above); one that let go of itself is tried again as a failure is
            way.since = way.since if way.n else time.monotonic()  # the first drive's own time is not time without getting on
            # near the pallet it is looked for from there first, as ever: the camera may have it, and no drive is needed
            held = ended.get("held") or {}
            again = way.held_again(ended.get("reason"), here, goal, held.get("known")) and not (a.kind == "go" and within(p, shape, NEAR))
            for_s = None if again else way.rest(math.inf if here is None or lost else math.dist(here[:2], goal[:2]), bool(held) and not held["known"])
            if for_s is None:
                raise (End if lost else NotThere)(f"이동이 도착으로 끝나지 않음: {why}" + (f" ({way.n + 1} 번)" if way.n else "") + (
                    " — 화면에서 [차 자리 찍기로]로 차가 있는 자리를 누르고, '위치 잡힘'이 나오면 조종권을 반납한 뒤 이어 가세요" if lost else
                    f" — {'같은 자리에서 두 번 막혔습니다. ' if again else ''}{held_by(held)}. 그것을 치우거나 차를 {move_by(held)} 옮긴 뒤 이어 가세요"
                    if held else ""))
            c.put("goto_again", why=why, after_s=for_s, n=way.n)
            say(f"  {lost or why}{' — ' + held_by(held) if held else ''} — {for_s:.0f} s 뒤 선 자리에서 다시 갑니다 ({way.n} 번째)", big=True)
            await rest(c, for_s)
            return await goto(c, a, way, wait)  # a place lost: which waits until the goto client has found it, or a person picked one
    say(f"도착 (지도로 {ended.get('error_m')} m 어긋남). 이제 카메라로 맞춥니다", big=True)
    a.start = p


class Go:
    def __init__(self, c, st, a):
        sys.path.insert(0, str(Path(a.repo) / "src"))
        from forklift_core.planning.geometry import Bounds, Footprint
        from forklift_core.plant import steer_link as sl
        from forklift_core.survey import pallet_align as pa

        self.c, self.st, self.a, self.pa, self.sl, look = c, st, a, pa, sl, a.setup
        self.rear_x = -look["rear_x"]
        self.shape = shape_of(look, pa)
        self.link = sl.load()
        self.steer = sl.ClientSteer(self.link, wheelbase_m=a.wheelbase_m, q_max_rad=math.radians(Q_MAX_DEG))
        self.k = min(K_MOST, sl.reach_curvature(self.link, math.radians(Q_MAX_DEG), a.wheelbase_m))
        left, right = getattr(a, "beside", None) or (FLOOR[1], FLOOR[1])
        self.bounds = Bounds(-FLOOR[0], self.shape.depth + 0.5, -right, left)
        self.tight = "AISLE" if getattr(a, "aisle", None) else "BESIDE" if getattr(a, "beside", None) else None
        self.footprint = Footprint(1.29, 0.17, 0.36)
        self.loop = pa.Loop(self.shape)
        # until a look: where it is to stand
        self.pose, self.sure = getattr(a, "start", None) or (-(BEFORE_M + self.shape.axle_lens), 0.0, 0.0), False
        self.loop.assumed = getattr(a, "start", None) is None
        self.last, self.watch = c.counts(), pa.WayIn(self.shape)
        self.looked_at = c.counts()  # where the last look was taken
        self.amps = ir.Amps(Path(a.runs_dir))
        self.taken = (a.look, a.look_counts) if getattr(a, "look", None) else None  # (id, counts) of a look from here, not used yet
        self.hold_cmd = self.ready = None  # deg: the command the steering stands on; that of a steering set straight during the last look
        self.on_m, self.trims = getattr(a, "on_cm", 0.0) / 100.0, 0
        self.rough = True  # whether the pallet's place is of a look from afar, or of none yet: some cm and degrees off
        self.left_off = None  # so high over the platform (m) the taps brought the forks no nearer: not begun again at that height
        with contextlib.suppress(OSError, ValueError):
            self.left_off = json.loads((a.looks / "pallet.json").read_text()).get("left_off_m")

    def free_behind(self):
        return free_behind(self.c, self.a)

    def behind_box(self):
        """What stands behind the truck as a box for a line-up's plan to go round: [] where that is far, or not told."""
        from forklift_core.planning.geometry import Rectangle

        seen, (x, y, w) = behind(self.c), self.pose
        if seen is None or seen > BEHIND_SEEN_M or self.tight == "AISLE":
            return []
        off = self.footprint.rear_m + max(0.0, seen) + 0.05
        return [Rectangle(x - off * math.cos(w), y - off * math.sin(w), 0.10, BEHIND_WIDE_M, w)]

    # ---------------------------------------------------------------- what is measured
    def counted(self):
        """The pose carried on by what the wheels have turned."""
        now = self.c.counts()
        dl, dr = (((n - o + 2**31) % 2**32 - 2**31) * k for n, o, k in zip(now, self.last, self.c.m_per_count, strict=True))
        if dl or dr:
            self.pose, self.last = self.pa.carried(self.pose, dl, dr, self.c.track), now

    def see(self, q):
        self.counted()
        self.steer.observe(q)
        if self.eyes is not None:
            self.eyes.step()  # standing and in the stop too

    async def look(self):
        """(read, sure) with the pose set from the camera, the truck standing and its steering held meanwhile."""
        c, a, before = self.c, self.a, self.c.counts()
        taken, self.taken = self.taken, None
        setting = n = at = None
        g = latest(a) if taken is not None and list(taken[1]) == list(before) else {}
        if taken is None or g.get("id") != taken[0] or time.time() - g.get("at", 0.0) > TAKEN_S:
            async def wait():
                if setting is not None and setting.done():
                    setting.result()  # what ended it ends the look now, not with the camera's answer
                if setting is None or setting.done():  # else it holds the steering itself
                    self.see(c.q())
                    await c.teleop(c.hold, live=True)

            def frames_in():
                nonlocal setting, at
                at = c.counts()
                if setting is None and self.likely_in() and not self.set_yet():
                    setting = asyncio.create_task(self.straight())

            since = time.monotonic()
            while True:  # one look that failed, or in which the truck still rolled, is that look's alone
                self.looked_at = before = c.counts()
                setting, at, n = None, None, self.frames()
                try:
                    try:
                        g, why = await ask(c, a, self.pa.to_face(self.pose, self.rear_x), wait, self.on_m, n, frames_in), "보는 동안 바퀴가 돌았음"
                    except NoLook as exc:
                        g, why = None, str(exc)
                    if setting is not None:
                        await setting
                    if g is not None and not self.moved():
                        break
                finally:
                    if setting is not None:  # done, but where the look or the lease broke off
                        setting.cancel()
                        await asyncio.gather(setting, return_exceptions=True)
                if time.monotonic() - since > LOOK_AGAIN_S:
                    raise End(f"{why} ({LOOK_AGAIN_S:.0f} s 동안 다시 봐도)")
                c.put("look_again", why=why)
                say(f"  {why} — 다시 봅니다")
        self.looked_at = before
        if self.moved():
            raise End("보는 동안 바퀴가 돌았음")
        self.measured(g)
        if self.on_m and g.get("over_m") is not None and self.shape.nearer_tip(self.pose) > 0.0 and (
                self.left_off is None or abs(g["over_m"] - self.left_off) > 2 * STILL_M):
            if self.trims < TRIMS and await trim(c, a, g["over_m"], again=self.trims > 0):
                self.trims += 1
                return await self.look()
            if self.trims >= TRIMS:
                self.left_off = g["over_m"]
            self.trims = 0
        face = g.get("face")
        lens = None if face is None else self.shape.lens(self.pa.from_face(face, self.rear_x))
        self.sure = lens is not None and lens <= SURE_LENS_M
        face = face or (g.get("rough") or {}).get("face")
        if face is not None and not self.loop.read and not self.loop.assumed:
            told_off(self.c, face, self.pa.to_face(self.pose, self.rear_x))
        if face is not None:
            self.pose = self.pa.from_face(face, self.rear_x)
            self.rough = not self.sure
            self.last = at or before
            self.counted()  # what the wheels turned since the frames, as the steering was set
        self.seen = g
        c.put("look", rough=g.get("rough"), read=face is not None, sure=self.sure, pose=self.pose, stops=g.get("stops"), say=g.get("say"), spread=g.get("spread_m_m_deg"),
              forks_up=g.get("forks_up"), reckoned_s=g.get("took_s"), about_s=g.get("about_s"))  # after the last frame
        if g.get("forks_up"):  # told, not held: the person may stop it
            say(f"주의: {pl.told_up(g['forks_up'])}", big=True)
        if n is not None and self.sure and self.likely_in():  # nearer than the wheels said: gone in on a look of all frames only
            return await self.look()
        return face is not None

    def set_yet(self):
        """Whether the steering set straight during a look still stands so, the play pushed out."""
        if self.ready is None:
            return False
        q = math.degrees(self.c.q())
        return self.from_left(q) and abs(q - self.straight_deg()) <= ir.STEER_ROLL

    def stands_straight(self, m):
        """The steering as the way in noted it (``m``, on_forks.json) counts for straight yet, where neither it nor a wheel has turned since."""
        if m.get("straight") is None:
            return
        (cmd, was, since_ns), q = m["straight"], math.degrees(self.c.q())
        if abs(q - was) <= STANDS_DEG and list(m.get("counts") or ()) == list(self.c.counts()) and m.get("boot") == boot(self.a) is not None and stood_since(self.a, was, since_ns):
            self.ready, self.steer.wheel = cmd, self.link.branch(1, math.radians(q))

    def straight_deg(self):
        return math.degrees(self.sl.inverse(self.link.down, 0.0))

    def from_left(self, q):
        """Whether the wheel stands on the table's way down at the motor's ``q`` deg."""
        return abs(self.steer.wheel - self.link.branch(1, math.radians(q))) < math.radians(0.1)

    def frames(self):
        """How many frames a look takes; None: the camera's own number. From afar it is only aimed by, and looked at once more: on the
        truck's 89 recorded looks of 2026-12-29 two frames less read the same 15, half of them within 0.2 deg and 1 mm, and spare the readers a turn."""
        far = self.shape.lens(self.pose) > SURE_LENS_M and not self.on_m
        return FAR_FRAMES if far and not (self.a.looks / LOOKS_FIRST).exists() else None

    def likely_in(self):
        """Whether a way straight in follows this look, by the last sure one and the wheels: the steering is set for it while the look is reckoned."""
        return not self.rough and self.shape.lens(self.pose) <= SURE_LENS_M and self.shape.nearer_tip(self.pose) > 0.0 \
            and self.shape.way_in_gap(self.pose) >= self.loop.gap_go and not (self.a.looks / LOOKS_FIRST).exists()

    def measured(self, g):
        """The platform's height as the camera measured it with its top and the room's floor in one picture, in place of the drawn one:
        where the top alone is hidden later, the floor tells the forks' height over it."""
        if self.on_m and g.get("step_m") is not None:
            self.on_m = g["step_m"]

    def moved(self):
        c = self.c
        return max(abs(n - o) * k for n, o, k in zip(c.counts(), self.looked_at, c.m_per_count, strict=True)) > ir.STOOD

    # ---------------------------------------------------------------- the legs
    out_why = "빼다가 섬"
    eyes = short_of = None  # on a way in: Eyes; go_in
    to_x = bent = 0.0

    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        """Straight on with the command left as it is until ``arrived(pose, the stop's own way)``; the way it ended.
        ``speed(pose)``: m/s, d.V with none."""
        leg.begin()
        slow, d.OVERSPEED = d.OVERSPEED, d.OVERSPEED if speed is None else FAST_OVERSPEED
        try:
            return await self.rolled(leg, cmd, way, arrived, watch, speed or (lambda p: d.V))
        finally:
            d.OVERSPEED = slow

    async def rolled(self, leg, cmd, way, arrived, watch, speed):
        c, how = self.c, "arrived"
        leg.way, leg.watch = way, watch
        # what it still rolls: since the state the pose is from (0.1 s apart), then the stop's own way
        try:
            while True:
                leg.see(c.q())  # the pose of the very state whose age is reckoned with
                if self.eyes is not None:
                    cmd = self.eyes.cmd(leg, cmd, self.to_x)
                if arrived(self.pose, leg.ahead()):
                    break
                v = speed(self.pose)
                await leg.tick(v, cmd, FAST_CMD_MAX if v > d.V else None)
                if leg.closing:
                    how = "closing"
                    break
            await leg.halt(cmd, HALT_S)
        except (d.Over, d.Off, Stood) as why:
            how = leg.give_up(why)
            await leg.halt(cmd, HALT_S)
        if way < 0:  # backwards the wheels may take the play to its other side
            self.ready = None
        if how != "stood" and (leg.closing and way < 0 or leg.watch is not None and way > 0 and leg.watch.closed()):  # stood: a blade may touch
            how = "closing"  # on the stop's own way
        c.put("rolled", name=leg.name, how=how, pose=self.pose, gone_m=sum(c.travel()) / 2.0, q_rad=c.q(), amps_top=self.amps.top, broke=leg.broke,
              least_mm=None if self.watch.least is None else self.watch.least * 1000,  # on the way in; ``room_mm``: here
              room_mm=None if (room := self.shape.room(self.pose)) is None else room * 1000)
        return how

    async def straight(self):
        """The motor to the table's straight angle, from the left with the play pushed out; None: it never was. One that stands so yet is let stand."""
        if self.set_yet():
            self.c.put("straight", at_deg=self.straight_deg(), cmd_deg=self.ready, held_deg=math.degrees(self.c.q()), kept=True)
            return self.ready
        self.ready, pa, at = None, self.pa, self.straight_deg()
        past, leg = pa.PAST_DEG, Leg(self, "조향", 0.0)
        for _ in range(pa.PAST_TRIES):
            _, left = await leg.aimed(at + past)
            cmd, q = await leg.aimed(at)
            down = self.from_left(q)
            self.c.put("straight", at_deg=at, left_deg=left, cmd_deg=cmd, held_deg=q, down=down)
            if down and left - q >= pa.CAME_BACK_DEG and abs(q - at) <= ir.STEER_ROLL:
                self.ready = cmd
                return cmd
            past += pa.PAST_MORE_DEG
        return None

    async def go_in(self, goal):
        """How it ended; ``self.short_of``: it stands before the face after all, to look from there."""
        self.short_of, self.bent = None, 0.0
        self.eyes = Eyes(self, goal < 0.0 and (self.a.looks / "insert_steer").exists())  # the camera's first read is taken standing, while the steering is set
        try:
            return await self.gone_in(goal)
        finally:
            eyes, self.eyes = self.eyes, None
            if eyes.seen() is not None:  # judged by the camera to the end: on from there
                self.pose = eyes.seen()
            if eyes.push is not None:  # steered: out again on the bend it came in by, not on the last correction
                self.bent, self.ready = self.watch.bend(), None
                self.hold_cmd = math.degrees(self.steer.motor_for(self.bent))
            eyes.end()

    async def gone_in(self, goal):
        cmd = await self.straight()  # set while the look was reckoned, mostly
        if cmd is None:
            return "play"
        if self.moved() or not self.loop.still_go(self.pose, goal):
            return "moved"
        far = max(0.0, self.shape.tip(self.pose) - goal)
        over = self.a.setup["deepest_m"] - self.shape.insert if goal < 0.0 else 0.05
        leg, x1 = Leg(self, "포켓 안으로" if goal < 0.0 else "앞면 앞까지", far, over=over, steer_at=cmd), -(goal + self.shape.axle_tip)
        self.watch, self.hold_cmd, self.to_x = self.pa.WayIn(self.shape), cmd, x1
        near = goal < 0.0 and self.shape.tip(self.pose) > self.pa.NEAR_TIP_M + self.pa.NEAR_BAND_M  # past the near stand with no stand

        def there(p, on):
            nonlocal near
            if near and self.shape.tip(p) - on <= self.pa.NEAR_TIP_M:
                near, at = False, self.eyes.sight.pose
                bend = self.pa.bend_in(self.shape, at, x1, self.k) if at is not None and self.eyes.steers else 0.0
                room = None if at is None else self.pa.room_in(self.shape, at, x1, bend)
                self.c.put("near_rolling", seen=at, room_m=room)
                if room is None or room < self.pa.GAP_NEAR_M:
                    self.short_of = self.pa.NEAR_TIP_M
                    return True
                if not self.eyes.steers:  # what the look standing there would have said: on by it
                    self.pose, self.watch = at, self.pa.WayIn(self.shape)
                    leg.watch, leg.watched_from = self.watch, abs(sum(self.c.travel())) / 2.0
                    self.eyes.moved_to(at)
            return p[0] + on >= x1

        return await self.roll(leg, cmd, 1, there, self.watch)

    async def back_out(self, watched=False, to=None):
        """Straight back to the stand (``to``: the rear axle's x, farther on); the steering that jumped (3.3 deg in 0.15 s on the truck, 2026-12-22) is brought back
        standing and it goes on, so often; so it does where the room beside the blades closed for a moment and is there again as it stands
        (one wheel takes up its play before the other). ``out_why``: why it is not out."""
        x1, shallow = -(self.pa.STAND_TIP_M + self.shape.axle_tip) if to is None else to, not watched and self.shape.nearer_tip(self.pose) > -SHALLOW_M
        began = self.shape.room(self.pose)
        for _ in range(JUMPS + 1):
            at = self.hold_cmd
            if abs(math.degrees(self.c.q()) - at) > ir.STEER_ROLL * 0.6:
                _, q = await Leg(self, "조향", 0.0).aimed(at)
                at = at if abs(q - at) <= ir.STEER_ROLL * 0.6 else q
            leg = Leg(self, "물러나기", max(0.0, self.pose[0] - x1), steer_at=at)
            watch = None if shallow else self.pa.WayOut(self.shape, self.watch.least, self.bent, began)
            how = await self.roll(leg, self.hold_cmd, -1, lambda p, on: p[0] - on <= x1, watch,
                                  speed=lambda p: FREE_MPS if self.shape.nearer_tip(p) > 0.02 else d.V)
            room = self.shape.room(self.pose)
            again = how == "closing" and not self.bent and began is not None and room is not None and room >= began - self.pa.BACK_LOST_M
            if how != "steer" and not again or self.shape.nearer_tip(self.pose) > 0.0:
                break
        self.out_why = {"closing": "빼는 동안 옆 틈이 좁아져 섬", "steer": "빼는 동안 조향이 자꾸 벗어나 섬"}.get(how, "빼다가 섬")
        out = how == "arrived" or how != "closing" and self.shape.nearer_tip(self.pose) > 0.0
        if out:
            pushed_out(self.a, over=True)
        return out

    def room(self, m, k=0.0):
        """``m`` straight on (back when negative; bent by ``k`` 1/m), or as much of it as the platforms drawn on the map and, going back, the
        ground behind, what the lidar sees there and the walls beside leave."""
        room = self.pa.straight_room(self.pose, m, self.platforms(past=not self.aims_past), self.footprint, k)
        if room < min(abs(m), ROOM_M) and self.unseen and not self.aims_past:  # nothing left by what may be past a side nobody saw: the measured size alone
            less, room = room, self.pa.straight_room(self.pose, m, self.platforms(past=False), self.footprint, k)
            if room > less:
                self.past_unseen("straight")
        if m < 0.0:
            room = self.back_beside(min(room, self.free_behind(), max(0.0, self.pose[0] - self.bounds.x_min_m - 0.25)))
        if room < abs(m) - 1e-6:
            say(f"  {'뒤' if m < 0.0 else '앞'}에 자리가 모자라 {abs(m):.2f} m 대신 {room:.2f} m 만 갈 수 있습니다")
        return math.copysign(room, m)

    def back_beside(self, most):
        """How much of ``most`` straight back keeps the truck off an aisle's or a trailer's walls beside it, or no nearer to them than it stands."""
        from forklift_core.survey import short_strokes as ss

        if self.tight is None:
            return most
        sides, body = (self.bounds.y_max_m, -self.bounds.y_min_m), getattr(ss, self.tight)
        return next((m for m in (round(most - 0.01 * n, 6) for n in range(math.ceil(most / 0.01)))
                     if ss.keeps_between([self.pose, self.pa.on_bend(self.pose, -m, 0.0)], self.shape, sides=sides, **body)), 0.0)

    aims_past = False  # the aim taken has room but past a side of a platform nobody saw: its straights keep off the measured sizes

    def can_aim_past(self, p, back, on, k):
        """``can_aim`` by the measured sizes alone: asked where no aim has the room for what may be past a side nobody saw too."""
        self.platforms()
        self.aims_past = bool(self.unseen) and self.can_aim(p, back, on, k, past=False)
        if self.aims_past:
            self.past_unseen("aim")
        return self.aims_past

    def can_aim(self, p, back, on, k, past=True):
        """Whether the truck at ``p`` has the room for ``back`` straight back and then ``on`` bent by ``k``: before the platforms drawn, the
        ground's end behind, an aisle's or a trailer's walls beside it, and what the last look saw low before the forks. ``past``: as ``platforms``."""
        pa, others, far = self.pa, self.platforms(past), self.pa.on_bend(p, -back, 0.0)
        if (pa.straight_room(p, -back, others, self.footprint) < back - 1e-6 or back and (far[0] < self.bounds.x_min_m + 0.25 or back > self.free_behind())
                or pa.straight_room(far, on, others, self.footprint, k) < on - 1e-6):
            return False
        way = [pa.on_bend(far, min(on, 0.02 * n), k) for n in range(math.ceil(on / 0.02) + 1)]
        if self.tight is not None:
            from forklift_core.survey import short_strokes as ss

            if not ss.keeps_between([p, far, *way], self.shape, sides=(self.bounds.y_max_m, -self.bounds.y_min_m), **getattr(ss, self.tight)):
                return False
        return self.nothing_before(p, way)

    def nothing_before(self, p, way):
        """Whether the last look, from ``p``, saw nothing low before the forks along ``way``."""
        from forklift_core.perception import blade_way as bw

        frames = [np.asarray(f, float).reshape(-1, 2) / 1000 for f in self.seen.get("ahead_mm") or ()]
        c, s_ = math.cos(p[2]), math.sin(p[2])
        there = [((x - p[0]) * c + (y - p[1]) * s_, (y - p[1]) * c - (x - p[0]) * s_, w - p[2]) for x, y, w in way]  # as the look saw it
        return bw.judge(bw.in_the_way(frames, there, blades=self.a.setup["blades"], tip_m=self.shape.axle_tip), seen=len(frames),
                        looked=bw.looked(frames))["why"] is None

    async def shift(self, m, k=0.0):
        """Straight on by ``m``, or bent by ``k`` 1/m, or by what there is room for; False with next to none."""
        x0, asked = self.pose[0], m
        if m < 0.0:
            await look_behind(self.c)
        m = self.room(m, k)
        self.c.put("shift", asked=asked, m=m, bend=k)
        if abs(m) < min(abs(asked), ROOM_M):
            return False
        leg = Leg(self, f"{'구멍을 겨누며' if k else '다시 보려고'} {m:+.2f} m", abs(m))
        cmd, q = await leg.aimed(math.degrees(self.steer.motor_for(k)) if k else 0.0)
        leg.steer_at = q
        if await self.roll(leg, cmd, 1 if m > 0.0 else -1, lambda p, on: abs(p[0] - x0) + on >= abs(m) or m < 0.0 and self.free_behind() <= on, speed=lambda p: FREE_MPS) == "stood":
            await self.shift(-self.pa.BACK_M)
        return True

    async def aim(self, back, on, k):
        """Straight ``back`` first, then ``on`` bent by ``k``; what next. The truck is not lined up for it, its line only brought into the pockets."""
        x0 = self.pose[0]
        if back and await self.shift(-back) is False:
            return self.loop.shut(on)
        on -= max(0.0, back - (x0 - self.pose[0]))  # less room behind than asked: the tips end where they were to
        return self.loop.shut(on) if on < ROOM_M or await self.shift(on, k) is False else ("look",)

    async def follow(self, plan):
        from forklift_core.plant.steer_push import SteerPush

        c, pa = self.c, self.pa
        poses, dirs, ks = plan
        far = sum(math.dist(p[:2], q[:2]) for p, q in zip(poses[:-1], poses[1:], strict=True))
        leg = Leg(self, f"맞추러 가기 {far:.1f} m", far, over=0.20, steer_at=None, side=0.35 + 0.15 * far)
        leg.patient = True
        leg.time_cap = far / d.V * 2.0 + 60.0
        go, push = pa.Follow(poses, dirs, ks, self.k, self.steer.motor_for, speed=pa.FAST_MPS, accel=FOLLOW_ACC, tip=self.shape.tip), SteerPush()
        self.see(c.q())
        await leg.aimed(math.degrees(self.steer.motor_for(go.first)), tol=1.0, wait_s=14.0)
        leg.begin()
        leg.way, last, q = int(dirs[0]), time.monotonic(), c.q()
        slow, d.OVERSPEED = d.OVERSPEED, FAST_OVERSPEED
        try:
            while True:
                now, q, v = time.monotonic(), c.q(), c.speed()
                how, want, motor = go.step(self.pose, v, q, push.as_is, min(0.2, max(1e-3, now - last)))
                last = now
                if how is not None:
                    break
                way = leg.way if want == 0.0 else 1 if want > 0.0 else -1
                if way != leg.way:
                    if leg.v > 1e-6 or abs(v) > pa.STILL_MPS:
                        want = 0.0
                    else:
                        leg.way, leg.loose = way, False
                        leg.again()
                        leg.fresh()
                cmd = math.degrees(push.step(now, motor, q, want != 0.0 or abs(v) > 0.02))
                await leg.tick(abs(want), max(-Q_MAX_DEG, min(Q_MAX_DEG, cmd)), FAST_CMD_MAX if abs(want) > d.V else None)
            await leg.halt(math.degrees(q), HALT_S)
        except (d.Over, d.Off, Stood) as why:
            how = leg.give_up(why)
            await leg.halt(math.degrees(q), HALT_S)
        finally:
            d.OVERSPEED = slow
        c.put("followed", how=how, pose=self.pose, q_rad=c.q(), push_top_deg=math.degrees(push.top))
        return how

    under = None  # the platform the pallet stands on, in the pallet's own frame, as ``platforms`` found it last
    unseen = ()  # the platforms ``platforms`` gave last that have a side nobody saw

    def past_unseen(self, what):
        """Told, nothing asked: no room or no way in the time but past a side of a platform nobody saw."""
        self.c.put("platform_unseen_side", what=what, platforms=[list(b) for b in self.unseen])
        say("  플랫폼의 재지 못한 변을 넉넉히 피할 자리가 없어, 잰 크기만 피해서 갑니다")

    def platforms(self, past=True) -> list:
        """The platforms drawn on the console's map, as Rectangles of the pallet's frame: the map's pose of the truck and the
        camera's are the same truck. None with no place on the map (the console without one). ``past``: with what may go on past the
        sides nobody saw, by a map drive's rule (goto_drive.map_for)."""
        from forklift_core.planning.geometry import Rectangle
        from forklift_core.survey.goto import PLATFORM_PAD_M
        from forklift_core.survey.platform_scan import kept_off

        here, self.unseen, self.under = place_now(self.c), [], None
        drawn = here.get("platforms") or []
        if not drawn or here.get("status") != "accepted" or not here.get("pose"):
            return []
        (x, y, w), (px, py, pw), out = here["pose"], self.pose, []
        own = stands_on([[px + (b[0] - x) * math.cos(pw - w) - (b[1] - y) * math.sin(pw - w), py + (b[0] - x) * math.sin(pw - w) + (b[1] - y) * math.cos(pw - w),
                          b[2] - w + pw, *b[3:]] for b in drawn], (0.0, 0.0, 0.0), self.shape, 0.15) if self.on_m else None
        self.under = None if own is None else own[0]
        sides = here.get("platforms_unseen") or [()] * len(drawn)
        for (bx, by, bw, depth, width, _), hid in zip(drawn, sides, strict=True):
            u, v = (bx - x) * math.cos(w) + (by - y) * math.sin(w), (by - y) * math.cos(w) - (bx - x) * math.sin(w)
            at = [px + u * math.cos(pw) - v * math.sin(pw), py + u * math.sin(pw) + v * math.cos(pw)]
            if own is not None and math.dist(at, own[0][:2]) < 1e-6:
                continue  # the pallet's own: the raised forks go over it, and the pallet on it is gone round
            turn = math.remainder(bw - w + pw, math.tau)
            if hid:
                self.unseen.append((bx, by, bw, depth, width))
            if hid and past:
                f = self.footprint
                *at, turn, depth, width = kept_off([SimpleNamespace(x=at[0], y=at[1], yaw=turn, depth=depth, width=width, unseen=hid)], self.pose,
                                                   (f.front_m, f.rear_m, f.half_width_m))[0]
            out.append(Rectangle(*at, depth + 2 * PLATFORM_PAD_M, width + 2 * PLATFORM_PAD_M, turn))
        return out

    async def align(self):
        p, sure, wider = self.pose, self.sure, self.platforms()
        others = self.platforms(past=False) if self.unseen else wider
        self.c.put("platforms", n=len(wider), at=[[o.x_m, o.y_m, o.yaw_rad, o.length_m, o.width_m] for o in wider])
        await look_behind(self.c)
        box = self.behind_box()
        others, wider = [*others, *box], [*wider, *box]

        def plan(others=others, **within):
            if self.tight is not None and sure:
                from forklift_core.survey import short_strokes as ss

                got = ss.line_up(p, self.pa.PLAN_K * self.k, self.shape, back_m=-self.bounds.x_min_m,
                                 sides=(self.bounds.y_max_m, -self.bounds.y_min_m), **{**getattr(ss, self.tight), **within})
                if not isinstance(got, str) and self.pa.keeps_off(got[0], others, self.footprint):
                    return got
            return self.pa.plan_to_stand(p, sure, self.bounds, self.footprint, self.k, self.shape, others=others, **within)

        from forklift_core.planning.other_pallets import PAST_S

        def both():
            """The way round the measured sizes; past a side nobody saw, one that keeps off what may be there too, if it is found soon."""
            got = plan()
            if not self.unseen or isinstance(got, str) or self.pa.keeps_off(got[0], wider, self.footprint):
                return got, False
            more = plan(wider, plan_s=PAST_S / (len(self.pa.STRAIGHTS_M) + 1))  # a try each, and the narrow place's own
            return (got, True) if isinstance(more, str) else (more, False)

        run = asyncio.create_task(asyncio.to_thread(both))
        while not run.done():  # up to 20 s a try: the steering stays held
            self.c.check()
            self.see(self.c.q())
            await self.c.teleop(self.c.hold, live=True)
            await asyncio.sleep(SEND_S)
        got, past = run.result()
        if past:
            self.past_unseen("line_up")
        return got if isinstance(got, str) else await self.follow(got)

    # ---------------------------------------------------------------- a thing in the forks' way
    waits, since, went_aside = False, None, False  # the truck stands for it; monotonic s it was first seen; gone back once for it, or no room to
    aside_tip = 0.0  # where its tips stood before it went back, before the face
    hidden = None  # monotonic s since which the pallet is not read either

    def in_way(self, read):
        """What keeps the truck standing where it is, None: nothing. ``read``: this look read the pallet."""
        first = not self.waits and not self.went_aside
        if first and not (read and self.sure):
            return None
        if not read or self.waits and not self.sure and self.shape.lens(self.pose) <= SURE_LENS_M:
            now = time.monotonic()
            self.hidden = now if self.hidden is None else self.hidden
            if now - self.hidden < LOOK_AGAIN_S:
                return "앞이 가려 팔레트가 안 보입니다"
            self.waits, self.since, self.went_aside, self.hidden = False, None, False, None
            return None  # so long it may be the place it is looked at from: gone on with as any pallet not read
        self.hidden = None
        why = next((IN_WAY[x] for x in self.seen.get("stops") or () if x in IN_WAY), None)
        if why is None and self.sure:
            self.since = None  # gone: a next one is waited for from its own beginning
        on, off = self.shape.tip(self.pose) - self.pa.STAND_TIP_M, self.shape.way_in_gap(self.pose) < self.loop.gap_go
        if first and off:
            return None  # the loop has its say: from off the line the way straight on is not the truck's
        if why is not None and on > self.pa.NEAR_BAND_M:
            if not self.nothing_before(self.pose, [self.pa.on_bend(self.pose, min(on, 0.02 * n), 0.0) for n in range(math.ceil(on / 0.02) + 1)]):
                return why  # before the stand already: no part of the pallet, wherever the truck stands
            if first or self.went_aside:
                return None  # up to the stand
        return None if first or off else why  # off the line it may be the pallet's own leg

    def wait_on(self, why):
        """The next step while ``why`` keeps it: looked at again, and once, after ASIDE_S, from farther back."""
        now = time.monotonic()
        self.waits, self.since = True, now if self.since is None else self.since
        gone = now - self.since
        aside = gone >= ASIDE_S and not self.went_aside
        self.went_aside = self.went_aside or aside
        back = self.back_beside(self.pa.BACK_M) if aside else 0.0
        self.c.put("in_way", why=why, s=gone, back_m=back)
        if back >= ROOM_M:
            self.aside_tip = self.shape.tip(self.pose)
            self.loop.drives = max(0, self.loop.drives - 1)  # the way up again is not one of the pallet's
            say(f"  {why}: {gone:.0f} s 째 그대로라 한 번 물러나 다시 다가갑니다", big=True)
            return "shift", -back
        say(f"  {why} — 치우거나 비키면 스스로 이어 갑니다 ({gone:.0f} s 째 기다립니다)", big=True)
        return ("look",)

    # ---------------------------------------------------------------- the whole
    async def run(self):
        c, loop, do, goal, blocked, begun = self.c, self.loop, ("look",), 0.0, 0, False
        steers, stands, lines, first = ((self.a.looks / f).exists() for f in ("insert_steer", "near_stand", "always_line_up", LOOKS_FIRST))
        if steers or stands or lines or first:
            say("켜진 것: " + ", ".join(w for w, on in (("넣는 동안 카메라로 조향 고치기", steers), ("앞면 앞에서 한 번 더 서서 보기", stands),
                                                      ("겨누지 않고 늘 줄 맞추기", lines), ("다 읽은 뒤에 조향하기", first)) if on))
        loop.bend, loop.can, loop.can_less = 0.0 if lines else self.pa.PLAN_K * self.k, self.can_aim, self.can_aim_past
        # the near look is taken as it rolls (tools/pallet_align_sim.py, 660 runs: 88 -> 77 s, 14 -> 10 touches); with no read or too little room it stands there
        loop.near = stands or self.a.until == "near"
        if self.shape.nearer_tip(self.pose) < 0.0:  # gone on with where a way in was broken off: out of the pallet before the first look
            self.hold_cmd, self.watch.least, do, begun = math.degrees(c.q()), self.shape.room(self.pose), ("back",), True
        while do[0] != "end":
            if do[0] not in ("in", "look"):  # these steer or roll back, which may take the play to its other side
                self.ready = None
            c.put("do", what=list(do), pose=self.pose, said=loop.said, drives=loop.drives, outs=loop.outs)
            if do[0] == "look":
                if not self.waits:  # else the page says what is waited for
                    say("서서 봅니다", big=True)
                read = await self.look()
                self.aims_past = False
                if self.a.until != "far" and (why := self.in_way(read)) is not None:  # far: it only looks
                    do = self.wait_on(why)
                    continue
                self.waits = False
                do = loop.looked(read, self.pose, self.sure, "blade_way" in (self.seen.get("stops") or ()))
                if self.went_aside and not self.sure and do[0] == "shift" and do[1] > 0.0:  # no farther on than it stood: the thing may be right there
                    to = self.shape.tip(self.pose) - self.aside_tip
                    do = ("shift", min(do[1], to), *do[2:]) if to >= ROOM_M else ("look",)
                say(f"  {loop.said} → {' '.join(str(x) for x in do)}")
                hard = [x for x in self.seen.get("stops") or () if x not in ("gap", "not_read")]
                blocked = blocked if hard or not read else 0
                if self.a.until == "far" and read:
                    do = ("end", "far")
                elif do[0] == "in" and any(x in IN_WAY for x in hard):  # the operating C's own refusals
                    do = self.wait_on(next(IN_WAY[x] for x in hard if x in IN_WAY))
                elif do[0] == "in" and hard:  # no waiting changes it
                    blocked += 1
                    do = ("look",) if blocked == 1 else ("end", "/".join(hard))  # seen twice before it is a person's
                elif do[0] == "in" and (self.a.until == "stand" or self.a.until == "near" and do[1] < 0.0):
                    do = ("end", self.a.until)
            elif do[0] == "shift":
                do = loop.shut(do[1]) if await self.shift(*do[1:]) is False else ("look",)
            elif do[0] == "aim":
                say("구멍을 겨눠 다가갑니다", big=True)
                do = await self.aim(*do[1:])
            elif do[0] == "drive":
                say(f"맞추러 갑니다 ({loop.drives}/{loop.rounds})", big=True)
                how = await self.align()
                say(f"  {how}")
                do = loop.drove(how)
            elif do[0] == "in":
                goal, self.since = do[1], None
                how = await self.go_in(goal)
                self.went_aside = self.went_aside and self.shape.nearer_tip(self.pose) > 0.0  # not in: not back once more
                goal = self.short_of or goal
                say(f"  {how}: 포크 끝이 앞면 {'앞' if self.shape.tip(self.pose) > 0 else '뒤'} {abs(self.shape.tip(self.pose)) * 100:.1f} cm")
                do = loop.went_in(how, self.pose, goal)
            else:
                say("물러나 다시 봅니다", big=True)
                do, begun = loop.backed(await self.back_out(watched=begun)), False  # how deep it was before the restart is not known
        return do[1]


def newest(a):
    """The console's own record being written, None: there is none."""
    return next(iter(sorted(Path(a.runs_dir).glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)), None)


def lift_drove(a, since_ns, until_ns, *, way="up", last=24_000_000):
    """s the board drove the lift between the two, by the newest record; None: it does not say (this machine began again, the
    record was not kept, it is older than the ``last`` bytes read, or it drives still). In a hole of the record (a state is
    numbered every 10 ms) the way up counts as driven all through beside a driven state, the way down only between two of them: it stops
    short of the height sooner than past it, and the floor ends the way down."""
    rec, until_ns = newest(a), min(until_ns, time.monotonic_ns())
    rows = [] if rec is None else s.press_rows(rec, since_ns - 100_000_000, until_ns, last)
    if not rows or rows[0]["host_ns"] > since_ns or rows[-1]["host_ns"] < until_ns - 300_000_000 or rows[-1]["duty_e4"][3]:
        return None
    drove = holes = 0
    for o, m in zip(rows, rows[1:], strict=False):
        if m["host_ns"] <= since_ns:
            continue  # the press before this one
        if m["boot_id"] != o["boot_id"]:
            return None
        us, was, now = (m["mcu_time_us"] - o["mcu_time_us"]) % 2**32, bool(o["duty_e4"][3]), bool(m["duty_e4"][3])
        if (m["state_slot"] - o["state_slot"]) % 65536 != 1:
            holes, was = holes + us, was or now if way == "up" else was and now
        drove += us if was else 0
    return None if holes > HOLE_S * 1e6 else drove / 1e6


def drove_about(a, since_ns, until_ns):
    """``lift_drove`` where the record has a hole too long to say: what it does tell, and at most GONE_S of each hole -- the board stops for want of
    commands, and the bridge sends none without its states. None: nothing of it."""
    rec, until_ns = newest(a), min(until_ns, time.monotonic_ns())
    rows = [] if rec is None else s.press_rows(rec, since_ns - 100_000_000, until_ns)
    if not rows or rows[0]["host_ns"] > since_ns:
        return None
    us = gone = 0.0
    for o, m in zip(rows, [*rows[1:], None], strict=True):
        if (m or o)["host_ns"] <= since_ns or not o["duty_e4"][3]:
            continue
        for_us = math.inf if m is None or m["boot_id"] != o["boot_id"] else (m["mcu_time_us"] - o["mcu_time_us"]) % 2**32
        if for_us < math.inf and (m["state_slot"] - o["state_slot"]) % 65536 == 1:
            us += for_us
        else:
            gone += min(for_us / 1e6, GONE_S)
    return us / 1e6 + gone


def press_cut(a, since_ns, shown, way="up"):
    """Why a press ended before its time: the bridge's own word at that cycle, else what the page showed."""
    rec = newest(a)
    return ((rec and s.press_cut(rec, since_ns, way)) or (shown,))[0]


async def press_told(c, a, since_ns, shown, way="up"):
    """(``lift_drove``, ``press_cut``) of the press made since then, read beside the stream that keeps the steering and the lease."""
    until = time.monotonic_ns()
    reading = asyncio.create_task(asyncio.to_thread(lambda: (lift_drove(a, since_ns, until, way=way, last=PRESS_ROWS), press_cut(a, since_ns, shown, way))))
    while not reading.done():
        await c.neutral(s.SEND_S)
        await asyncio.sleep(0)
    return reading.result()


def on_forks(a, pose=None, *, clear=False):
    """Where the pallet's face stands to the truck that has its forks in it (the last pose in its frame), kept for the way out
    of it: written with ``pose``, taken away with ``clear``, read otherwise -- None: nothing says, or not of the last hours."""
    if clear:
        (a.looks / "on_forks.json").unlink(missing_ok=True)
    elif pose is not None:
        note(a, pose=list(pose))
    else:
        try:
            return tuple(map(float, noted(a)["pose"]))
        except (KeyError, TypeError, ValueError):
            return None


def noted(a):
    """on_forks.json as it is, {} where nothing says or not of the last hours: pose; counts, the wheels' at that pose; left_s, of
    the raise still to press; height_m, of a lowering broken off; down, once the floor held it."""
    try:
        m = json.loads((a.looks / "on_forks.json").read_text())
        return m if time.time() - m["at"] < ON_FORKS_S else {}
    except (OSError, ValueError, KeyError, TypeError):
        return {}


def note(a, **what):
    path = a.looks / "on_forks.json"
    path.with_suffix(".tmp").write_text(json.dumps({**noted(a), "at": time.time(), **what}))
    os.replace(path.with_suffix(".tmp"), path)


WHERE_S = 3600.0


def boot(a):
    """The board's boot id in the console's newest record, None where it says none: the wheels' counts begin anew with it."""
    now = time.monotonic_ns()
    for rec in sorted(Path(a.runs_dir).glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)[:1]:
        for m in reversed(s.press_rows(rec, now - 5_000_000_000, now, last=2_000_000)):  # 5 s at 0.2 MB a second, and as much again
            return m.get("boot_id")
    return None


def stood_since(a, deg, since_ns):
    """Whether the board's states say that the steering has stood at ``deg`` since: let go it was seen to spring 4 to 7 deg, and one that
    sprang and came back has its play on the other side."""
    now, rows = time.monotonic_ns(), []
    for rec in sorted(Path(a.runs_dir).glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)[:1]:
        rows = s.press_rows(rec, since_ns, now, last=min(24_000_000, int(((now - since_ns) / 1e9 + 2.0) * 400_000)))  # 0.2 MB a second
    return bool(rows) and rows[0]["host_ns"] - since_ns < 5e8 and all(
        m.get("steering_rad") is not None and abs(math.degrees(m["steering_rad"]) - deg) <= SPRUNG_DEG for m in rows)


def keep_where(a, c, pose, assumed=False):
    """The truck's pose in the pallet's frame at the end of a run, with the wheels' counts there: what ``--go-on`` begins with, and
    the look it is from where the align has not used it yet and no wheel turned since."""
    look = getattr(a, "look", None) if c.counts() == getattr(a, "look_counts", None) else None
    (a.looks / "where.json").write_text(json.dumps({"at": time.time(), "pose": list(pose), "counts": c.counts(), "boot": boot(a), "assumed": assumed,
                                                      "look": look}))


def since(a, c, pa, m):
    """``m``'s pose carried on by what the wheels counted since -- from 0 where the board began again, as its counts do; None: the
    record does not say whether it did."""
    now = boot(a)
    if now is None or m.get("boot") is None or not m.get("counts"):
        return None
    was = m["counts"] if m["boot"] == now else [0, 0]
    dl, dr = (((n - o + 2**31) % 2**32 - 2**31) * k for n, o, k in zip(c.counts(), was, c.m_per_count, strict=True))
    return pa.carried(tuple(m["pose"]), dl, dr, c.track)


def unheard(a, why):
    """The end for a ``since`` that does not say: one that passes while the record has no state of the board yet."""
    return (s.Passing if boot(a) is None else End)(why)


def kept_where(a, c, pa):
    """(the pose, whether it was only assumed and nothing read since) or None: not known."""
    try:
        m = json.loads((a.looks / "where.json").read_text())
        at = since(a, c, pa, m) if time.time() - m["at"] < WHERE_S else None
        return None if at is None else (at, bool(m.get("assumed")))
    except (OSError, ValueError, KeyError, TypeError):
        return None


PUT_LOOK_S = 12.0  # the forks' height asked of the camera: the way it was counted, where it does not say in so long
GONE_S = 0.15  # the board drives on for no longer without a command (its own deadline)
REACHED_M = 0.003  # so near under its height a raise that was cut is over
STILL_S = 10.0  # a raise or a lowering whose lift is not driven for so long, pressed again and again, ends
HOLE_S = 0.3  # of states missing in the record around a press, at most: with more it does not say how long the lift was driven
PAGE_S = 0.1  # the page's states come so far apart: the lift may have been driven for so long after the last it was seen active
PRESS_ROWS = 6_000_000  # bytes, about 30 s of the record: read while armed


async def raise_forks(c, st, a, go):
    """D9: by drive time, off the floor, only with the forks as deep as they were to go."""
    deep = -go.shape.tip(go.pose)
    if deep < go.shape.insert - IN_M:
        raise End(f"포크가 {deep * 100:.1f} cm 만 들어가 있어 들지 않음")
    out = deep + max(map(abs, go.shape.blades_at)) * abs(math.sin(go.pose[2])) - go.shape.depth  # of the deeper tip
    if 0.0 < out <= OUT_M:
        say(f"  주의: 포크 끝이 팔레트 뒤로 {out * 100:.1f} cm 나와 있음 — 그대로 듭니다")
    if out > OUT_M:
        raise End(f"포크 끝이 팔레트 뒤로 {out * 100:.1f} cm 나와 있어 들지 않음 — 뒤에 무엇이 있는지 보세요")
    if deep < go.shape.insert - 0.03:
        say(f"  주의: 포크가 {deep * 100:.1f} cm 들어감(목표 {go.shape.insert * 100:.1f} cm) — 그대로 듭니다")
    t = lift_table(a)
    rise = carried_height(t, go.on_m, a.lift_cm / 100.0)[0] if go.on_m else a.lift_cm / 100.0  # off a platform the top is nearer
    if go.on_m and noted(a).get("stage"):
        note(a, stage=None, left_s=None, press=None)  # the raise's, over
    if rise < a.lift_cm / 100.0 - 1e-6:
        say(f"  플랫폼 위라 {rise * 100:.0f} cm 만 듭니다")
    m = noted(a)
    c.put("lift", rise_m=rise, on_m=go.on_m, deep_m=deep)
    volts = (c.state.get("battery") or {}).get("v")

    async def yet():
        """s from where the camera has the forks to the height; None: it does not tell, or they are on the floor (all of it then)."""
        high = await forks_high(c, a, go.pa.to_face(go.pose, go.rear_x))
        if high is None or high <= pl.FORKS_UP_M:
            return None
        say(f"  카메라로 포크가 {high * 100:.1f} cm — 남은 만큼만 듭니다")
        return 0.0 if rise - high <= REACHED_M else t.start_delay_s + (rise - high) / t.speed(1, loaded=True, volts=volts)

    await press_all(c, st, a, "up", (0.0 if go.on_m else t.floor_delay_s) + t.raise_s(rise, loaded=True, volts=volts), None if go.on_m else yet)


async def forks_high(c, a, face):
    """How high (m) the forks are by the camera over the room's floor; None: it does not tell, and nothing waits longer than PUT_LOOK_S."""
    async def wait():
        await c.teleop(c.hold, live=True)

    try:
        lens = (await asyncio.wait_for(ask(c, a, face, wait), PUT_LOOK_S)).get("lens_m")
    except (TimeoutError, asyncio.TimeoutError, NoLook):
        lens = None
    return None if lens is None else lens - pl.LENS_DOWN_M


async def press_all(c, st, a, way, whole_s, yet=None):
    """The loaded forks up or down for ``whole_s`` of driving, or for what on_forks.json says is left of it: a press that was cut
    is gone on with, by this program or the next. ``yet()``: what is left by the camera, asked first where a program before was cut. Neither it
    nor the record telling, as much as the record does tell (``drove_about``), and nothing of it what leaves the pallet higher."""
    m = noted(a)
    left = m.get("left_s")  # of one that was cut
    seen = await yet() if yet is not None and left is not None else None
    if m.get("press") and seen is None:  # this program ended in the press itself
        drove = lift_drove(a, *m["press"], way=way)
        if drove is None:
            drove = drove_about(a, *m["press"])
            say(f"  누르다가 끊긴 {'들기' if way == 'up' else '내리기'}의 기록이 비어 있음 — " + (
                f"{drove:.1f} s 움직인 것으로 보고 이어 갑니다" if drove is not None else f"{'안 올라간' if way == 'up' else '다 내려간'} 것으로 보고 이어 갑니다"))
            drove = drove if drove is not None else 0.0 if way == "up" else PRESS_S
        left = max(0.0, left - drove)
    if seen is not None:
        left = seen
    if m.get("press") or seen is not None:
        c.put("lift_goes_on", way=way, left_s=left, by_camera=seen is not None)
        note(a, left_s=left, press=None)
    if left is None:
        left = whole_s
    c.put("lift_s", way=way, press_s=left)
    moved = time.monotonic()  # when the lift was last driven
    while left > 0.02:
        one = round(min(PRESS_S, left), 2)
        since, c.press, shown, begun = time.monotonic_ns(), None, None, None
        a.pressed_at = since
        note(a, left_s=left, press=[since, since + int((s.FREE_S + one + s.PRESS_LATE_S + 1.0) * 1e9)])
        try:
            await s.run_lift(c, st, way, one)
        except s.NotBegun as why:  # cut right at the press, before a state of the page (one per 0.1 s) showed it begun, or never begun
            begun, shown = why, str(why)
            await c.neutral(0.5)
        except BaseException as exc:  # a STOP or Ctrl+C in the press: what is still to press, for ``next``
            if c.press is not None:
                drove = lift_drove(a, since, time.monotonic_ns(), way=way, last=PRESS_ROWS)
                if drove is None and isinstance(exc, s.Passing):  # begun again by itself: from the record then, whole by that time
                    note(a, press=[since, time.monotonic_ns() + int(s.PRESS_LATE_S * 1e9)])
                else:
                    note(a, left_s=max(0.0, left - (c.press[2] if drove is None else drove)), press=None)
            raise
        # cut short and still armed, with nobody's STOP and no fault (each of them ends the run in ``check``): the rest is pressed
        if begun is not None or c.press[2] < one - 0.1:
            drove, why = await press_told(c, a, since, shown or c.cut, way=way)
            c.put("press_cut", why=why, drove_s=drove, shown=shown or c.cut)
            if drove is None and begun is not None:
                raise begun
            one = min(one, c.press[2] + PAGE_S) if drove is None else drove
            if one <= 0.0 and time.monotonic() - moved > STILL_S:
                raise c.trouble(f"승강이 {STILL_S:.0f} s 동안 안 움직임: {why}")
            say(f"  승강이 잠깐 끊김({why}, {one:.2f} s {'올라감' if way == 'up' else '내려감'}) — 남은 만큼 이어 누릅니다")
        if one > 0.0:
            moved = time.monotonic()
        left -= one
        note(a, left_s=max(0.0, left), press=None)


async def raise_to(c, st, a, go):
    """The empty forks up to the platform the pallet stands on, before the way to it: by drive time first, then by the camera, which
    measures how high over it they are. Begun again, a raise that was cut is pressed on with, not begun anew. A camera that does not see the
    platform is taken a little back once; then, and where taps bring them no nearer, it goes on with the height there is: the way in is watched
    for what the blades touch. Only forks that do not move at all are the person's (``stuck``)."""
    t = lift_table(a)

    def stuck(where, ma):
        c.put("lift_stuck", where=where, current_ma=ma)
        raise End(f"승강을 거듭 눌러도 포크가 안 움직임: 카메라로 {where} 그대로, 승강 전류 {ma / 1000:.1f} A"
                  " — 포크에 걸린 것이 없는지, 승강 모터가 도는지 보고 이어 가기: pallet_round.py next")

    async def wait():
        go.see(c.q())
        await c.teleop(c.hold, live=True)

    async def seen(on_m):
        try:
            return await ask(c, a, go.pa.to_face(go.pose, go.rear_x), wait, on_m)
        except NoLook as why:
            say(f"  {why}")
            return {}

    async def by_time(rise):
        nonlocal ma
        try:
            await press_all(c, st, a, "up", t.raise_s(rise, loaded=False, volts=(c.state.get("battery") or {}).get("v")))
        except s.NotBegun as why:  # nor does the record say what became of it: looked at, and begun from the floor again
            say(f"  {why} — 보고 다시 올립니다")
        ma = await lift_ma(c, a)

    over, blind, down, tapped, gone_on = None, 0, 0, False, False
    from_m, told, taps, pending, whole, ma = None, [], 0, False, 0, None  # ma: the current as the last whole raise ended

    async def nearer(high, on_floor=False):
        """One tap towards it from ``high`` over the platform; False: there, or no nearer for all the taps. Judged over the taps since
        ``from_m``, where it last was 2 mm nearer than before: a look a mm or two off begins nothing anew."""
        nonlocal from_m, told, taps, pending, tapped, gone_on
        if gone_on and not pending:
            return False
        if pending:
            taps, told = taps + 1, [*told, high][-3:]
        pending = False
        if from_m is None or abs(OVER_M - from_m) - abs(OVER_M - high) >= STILL_M:
            from_m, told, taps = high, [], 0
        still = bool(taps) and abs(sorted(told)[len(told) // 2] - from_m) < STILL_M
        if taps >= STUCK and still and not OVER_GOES_M[0] <= high <= OVER_GOES_M[1] and (now := await lift_ma(c, a)) is not None and now >= JAM_MA:
            stuck(f"플랫폼 면에서 {high * 1000:+.0f} mm", now)
        if taps >= TRIMS:
            gone_on = True
            return False
        if not await trim(c, a, high, on_floor=on_floor, again=tapped, more_s=LONGER_S * taps if abs(high - from_m) < STILL_M else 0.0):
            return False
        tapped = pending = True
        return True

    for looked in range(MOST_LOOKS):
        g = await seen(go.on_m)
        over = g.get("over_m")
        go.measured(g)
        c.put("raised", on_m=go.on_m, over_m=over)
        if over is not None:
            if not await nearer(over, on_floor=over + go.on_m <= ON_FLOOR_M):
                break
            continue
        a.tapped = None  # what moves them next is no tap, or was not seen
        m = noted(a)
        begun = m.get("stage") == "raise"
        if begun and m.get("press") and lift_drove(a, *m["press"], way="up") is None and drove_about(a, *m["press"]) is None:
            note(a, stage=None, left_s=None, press=None)
            blind = 2
            if (await seen(0.0)).get("lens_m") is None:  # nothing says how high they are: from the floor anew
                import pallet_ready

                say("올리다 끊겼는데 얼마나 올라갔는지 기록이 없어, 바닥까지 내렸다가 다시 올립니다")
                a.high = None
                await pallet_ready.lower(c, a)
            continue
        if begun and (m.get("press") or (m.get("left_s") or 0.0) > 0.02):
            await by_time(0.0)  # what is left of it
            continue
        low = None if begun or looked else g.get("floor_m")
        # down by the look for the platform itself, before anything was pressed: not looked at again. Later, or off the floor though nothing
        # raised them, they are: a platform's top taken for the floor once would raise them all the way again
        low = pl.LENS_DOWN_M + low if low is not None and low <= pl.FORKS_UP_M else (await seen(0.0)).get("lens_m")
        if low is not None and begun and ma is not None and ma < JAM_MA and low - pl.LENS_DOWN_M < go.on_m / 2.0 + OVER_M:
            low = None  # raised with nothing in the way: so low it is the platform's own top, not the floor
        if begun:  # raised by time already: nothing more is pressed on a look that saw nothing
            off = OVER_M if low is None or low - pl.LENS_DOWN_M <= pl.FORKS_UP_M else low - pl.LENS_DOWN_M - go.on_m
            down = down if off == OVER_M else 0
            # farther than the reader looks for the platform in; the room's floor tells how far, to a cm
            if abs(off - OVER_M) > (2 * OVER_OFF_M if off > OVER_M else 5 * OVER_OFF_M) and await nearer(off):
                blind = 0
                continue
            blind, down = blind + 1, down + (low is not None and low - pl.LENS_DOWN_M <= pl.FORKS_UP_M)
            if blind <= 3:
                continue
            if down < 3:
                if m.get("backed"):
                    break
                blind = down = 0
                say("플랫폼이 안 보여 조금 물러나 다시 봅니다", big=True)
                (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "align"}))
                try:
                    if await go.shift(-LOOK_BACK_M) is False:
                        break
                    note(a, backed=True)
                finally:
                    go.counted()
                    keep_where(a, c, go.pose, go.loop.assumed and not go.loop.read)
                continue
            if whole >= 2:  # raised by this program, twice, and on the floor yet
                if ma is not None and ma >= JAM_MA:
                    stuck("바닥 높이", ma)
                break
            note(a, stage=None, left_s=None, press=None)  # let down since, by hand
            blind = down = 0
        elif low is None and blind < 2:  # looked at again before they are taken to be down
            blind += 1
            continue
        high = 0.0 if low is None else max(0.0, low - pl.LENS_DOWN_M)
        rise, blind = go.on_m + OVER_M - high, 0
        say(f"포크를 플랫폼 높이까지 {max(0.0, rise) * 100:.0f} cm 올립니다", big=True)
        note(a, stage="raise", left_s=None, press=None, backed=False)
        whole, from_m, pending, gone_on = whole + 1, None, False, False
        await by_time(max(0.0, rise) + (t.floor_delay_s * t.up_mps if high <= pl.FORKS_UP_M else 0.0))
    if over is None:
        say("  주의: 카메라가 플랫폼 면을 못 봐 포크 높이는 올린 시간으로만 맞췄습니다", big=True)
    elif not OVER_GOES_M[0] <= over <= OVER_GOES_M[1]:
        say(f"  주의: 포크가 플랫폼 면에서 {over * 1000:+.0f} mm — 더 가까워지지 않아 이 높이로 넣어 봅니다", big=True)
    else:
        say("포크가 플랫폼 면 바로 위에 있습니다", big=True)
    go.left_off = over if gone_on else None
    keep_pallet(a, on_m=go.on_m, left_off_m=go.left_off)


def carried_height(t, on_m, lift_m):
    """(how far the forks go up off the platform, how far down beside it, how high they are then): never within the lift's own
    error of the floor, the whole way down reckoned with (LOW_M is left)."""
    from forklift_core.plant.lift_timed import SPEED_ERROR as err

    rise = min(lift_m, t.raise_limit_m - on_m)
    top = on_m + OVER_M + rise
    down = max(0.0, min(top - lift_m, (top - rise * err - LOW_M) / (1.0 + err)))
    return rise, down, top - down


def by_map_off(c, go):
    """How far back (m) the pallet goes off its platform from where it was read, by the map; None: it says nothing now."""
    go.platforms()
    read = go.under is not None and (c.state.get("goto") or {}).get("child") is not False  # its client gone, the console keeps the last place
    return way_off(go.under, (0.0, 0.0, 0.0), go.shape) if read else None


def off_as_read(c, a, go):
    """How far back (m) the pallet on the forks goes off its platform: as the place it was read at asks for by the map -- the truck has
    stood since, raising it, so the map's place is no older. No place on the map, or nobody finding it any more: as its mark asks for
    (``a.off_cm``) and MARKED_M more, but not in an aisle, whose other side is as near."""
    marked = a.off_cm / 100.0
    read = by_map_off(c, go)
    off = marked + (0.0 if getattr(a, "aisle", None) else MARKED_M) if read is None else read
    c.put("off_platform", marked_m=marked, off_m=off, by="mark" if read is None else "map")
    return off


async def clear(c, st, a, go):
    """Off the platform with the pallet on the forks: straight back until all of it is past the edge, then down to the height it is
    carried at. Begun again, it goes on from where the wheels and the presses say it is."""
    m = noted(a)
    done = m.get("clear") or {}
    at = since(a, c, go.pa, done if done else m) if m.get("pose") else None
    if at is None and not done.get("off"):
        raise unheard(a, "팔레트를 실은 뒤 차가 얼마나 움직였는지 모름(보드 기록이 없음) — 화면에서 플랫폼 밖으로 곧게 물러난 뒤 이어 가기: pallet_round.py next --from carry")
    go.pose = at or go.pose
    x0 = done.get("x0", m["pose"][0])
    x1 = done["x1"] if "x1" in done else x0 - (off_as_read(c, a, go) + EDGE_M)  # the pallet goes along with the truck: from where it stood until none of it is over the platform

    def keep(off=False):
        note(a, clear={"x0": x0, "x1": x1, "pose": list(go.pose), "counts": c.counts(), "boot": boot(a), "off": off})

    if done.get("low"):
        return
    if not done.get("off"):
        waits = False
        for _ in range(JUMPS + 1):
            if go.pose[0] <= x1 + 0.02:
                break
            if not done:
                # beside the loop: up to 24 MB of the record are read, and the console's states and echoes go on meanwhile
                await asyncio.to_thread(go.stands_straight, m)
            hold = await go.straight() or await go.straight()
            if hold is None:
                raise d.Again("조향 유격을 못 밀어 곧게 물러날 수 없음")
            await look_behind(c)
            if go.pose[0] - go.free_behind() > x1 + 0.02 and not waits:
                waits = True
                say("뒤에 무엇이 있어 플랫폼에서 다 물러날 수 없음 — 비키면 스스로 이어 갑니다", big=True)
                until = time.monotonic() + OFF_WAIT_S
                while go.pose[0] - go.free_behind() > x1 + 0.02 and time.monotonic() < until:
                    await c.neutral(0.2)
            to = max(x1, go.pose[0] - go.free_behind())  # as far as there is room
            if go.pose[0] - to <= 0.01:
                break
            leg = Leg(go, "플랫폼에서 물러나기", go.pose[0] - to, steer_at=hold)
            leg.carrying = True
            try:
                await go.roll(leg, hold, -1, lambda p, on: p[0] - on <= to or go.free_behind() <= on, speed=lambda p: FREE_MPS)  # noqa: B023 -- asked during this leg only
            finally:
                go.counted()
                keep()
        if go.pose[0] > x1 + 0.02:
            raise d.Again("플랫폼에서 다 물러나지 못함")
        keep(off=True)
    t = lift_table(a)
    _, down, low = carried_height(t, go.on_m, a.lift_cm / 100.0)
    if m.get("stage") != "clear":
        note(a, stage="clear", left_s=None, press=None)
    if down > OVER_OFF_M:
        say(f"포크를 {down * 100:.0f} cm 내려 옮길 높이로 맞춥니다", big=True)
        speed = t.speed(-1, loaded=True, volts=(c.state.get("battery") or {}).get("v"))

        async def yet():
            high = await forks_high(c, a, go.pa.to_face(go.pose, go.rear_x))
            if high is not None:
                say(f"  카메라로 포크가 {high * 100:.1f} cm — 남은 만큼만 내립니다")
            return None if high is None else 0.0 if high - low <= REACHED_M else t.start_delay_s + (high - low) / speed

        await press_all(c, st, a, "down", t.start_delay_s + down / speed, yet)
    note(a, height_m=low, left_s=None, clear={**(noted(a).get("clear") or {}), "low": True})


def plan(a):
    from forklift_core.survey import pallet_align as pa

    if a.kind == "raise":
        return f"빈 포크를 플랫폼 높이 {a.on_cm:.0f} cm 로 올리기", 0.0
    if a.kind == "clear":
        return "플랫폼에서 곧게 물러나 옮길 높이로 내리기", 0.0
    if a.kind == "lift":
        return f"들어가 있는 포크를 {a.lift_cm:.0f} cm 들기", 0.0
    what = {"there": "팔레트 앞까지", "far": "먼 보기까지", "stand": "앞 28 cm 자리까지", "near": "앞 13 cm 까지", "in": "넣기까지", "lift": f"넣고 {a.lift_cm:.0f} cm 들기까지"}[a.until]
    if a.kind == "align":
        return f"팔레트에 맞춰 {what}", 0.0
    if a.pallet is None:
        return f"포크 끝 앞 {a.ahead:.1f} m 의 팔레트로 가서 맞춰 {what}", 0.0
    (x, y, _), _ = marked(a, shape_of(a.setup, pa))
    return f"지도 ({x:.2f}, {y:.2f}) 로 가서 팔레트에 맞춰 {what}", 0.0


async def run(c, st, a):
    a.wheelbase_m = float(st.map.wheelbase_m)
    d.BLIND_START_M = ir.BLIND_START
    if a.until == "there":
        keep_where(a, c, a.start)
        c.put("result", end="there", pose=a.start)
        return
    go = Go(c, st, a)
    if a.kind == "raise":
        if at := kept_where(a, c, go.pa):
            go.pose, go.loop.assumed = at
        return await raise_to(c, st, a, go)
    if a.kind == "clear":
        return await clear(c, st, a, go)
    if a.kind == "lift":
        m = noted(a)
        if not m.get("pose"):
            raise End("포크가 팔레트에 들어간 기록이 없음 — align --until in 부터")
        at = since(a, c, go.pa, m)
        if at is None:
            raise unheard(a, "포크가 지금 얼마나 들어가 있는지 모름(보드 기록이 없음) — 빼고 다시 넣기: pallet_round.py next --from in")
        go.pose = at
        return await raise_forks(c, st, a, go)
    if a.go_on and getattr(a, "start", None) is None and (at := kept_where(a, c, go.pa)):
        go.pose, go.loop.assumed = at
        m = json.loads((a.looks / "where.json").read_text())
        go.taken = (m["look"], m["counts"]) if m.get("look") else None
    c.put("run", name=plan(a)[0], k_max=go.k, link=go.link.label if hasattr(go.link, "label") else None)
    say(f"{plan(a)[0]}. 앞면에서 앞으로 {FLOOR[0]} m · 좌우 {FLOOR[1]} m 를 비우고, 포크가 바닥까지 내려가 있어야 합니다. 라이다는 낮은 물건을 못 봅니다")
    try:
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "align"}))
        on_forks(a, clear=True)
        if a.kind == "go" and go.on_m:
            await raise_to(c, st, a, go)
        end = await go.run()
        if go.on_m and end == "not_read" and not go.loop.read and not go.loop.assumed and go.shape.tip(go.pose) > 0.0:
            await off_platform(c, a, go)
        if end == "in":
            note(a, pose=list(go.pose), counts=c.counts(), boot=boot(a), left_s=None, height_m=None, down=False, stage=None,
                 straight=[go.ready, math.degrees(c.q()), time.monotonic_ns()] if go.set_yet() else None)
            if go.on_m:  # as it was read on the way in: for the lift, and for the way off where the map has lost the truck by then
                off = by_map_off(c, go)
                keep_pallet(a, on_m=go.on_m, **({} if off is None else {"off_m": off}))
    finally:
        go.counted()  # nothing that can fail: it would hide what the run ended for
        keep_where(a, c, go.pose, go.loop.assumed and not go.loop.read)
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "align"}))
    c.put("result", end=end, pose=go.pose, said=go.loop.said, drives=go.loop.drives, outs=go.loop.outs)
    if end != {"lift": "in"}.get(a.until, a.until):
        if end == "person":  # where it stands now, not the last look's words
            deep, room = -go.shape.tip(go.pose), go.shape.room(go.pose)
            raise End(f"{go.out_why} — 사람이 봅니다 (포크 끝이 앞면 {'뒤' if deep > 0 else '앞'} {abs(deep) * 100:.0f} cm, "
                      f"옆 틈 {'모름' if room is None else f'{room * 1000:.0f} mm'})")
        raise how_ended(go, end)({"not_read": "팔레트를 읽지 못함", "rounds": "정한 횟수 안에 못 맞춤", "play": "조향 유격을 못 밀었음 — 사람이 봅니다",
                   "platform_ahead": "지도에 그린 플랫폼이 바로 앞이라 팔레트로 갈 길이 없음", "no_path:platform": "지도에 그린 플랫폼에 막혀 팔레트로 갈 길이 없음"}
                  .get(end, f"끝: {end}") + f" ({go.loop.said})")
    if a.until == "lift":
        await raise_forks(c, st, a, go)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("align", "go", "lift", "raise", "clear"))
    ap.add_argument("--pallet", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="go: the face's middle on the map (m), the way in (deg)")
    ap.add_argument("--ahead", type=float, metavar="M", help="go: instead, the face this far straight ahead of the fork tips (m)")
    ap.add_argument("--then", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="go: first ask the map whether the loaded truck "
                    "can stand with the face there and back out (pallet_put.py --at's); else nothing moves")
    ap.add_argument("--beside-on", action="store_true", help=f"go: a pallet marked within {MARKED_OFF_M:g} m of a platform stands on it (not read on the floor)")
    ap.add_argument("--go-on", action="store_true", help="align: begin with where the last run left the truck to the pallet")
    ap.add_argument("--until", choices=("there", "far", "stand", "near", "in", "lift"), help="align: in; go: lift")
    ap.add_argument("--lift-cm", type=float, default=10.0, help="how high the forks go up, from the floor")
    ap.add_argument("--aisle", type=float, metavar="M", help="a narrow aisle: so far (m) from the pallet's face to what stands opposite. The truck "
                    "stands nearer the pallet, keeps nearer the walls and turns on the spot")
    walls_args(ap)
    ap.add_argument("--on-cm", type=float, default=0.0, help="the height of the platform the pallet stands on, the forks raised to it (raise)")
    ap.add_argument("--off-cm", type=float, default=0.0, help="clear: how far back until none of the pallet is over the platform")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rearm", action="store_true")
    ap.add_argument("--counted", action="store_true", help="somebody has been counted down to already: not again")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args()
    if (a.pallet is not None) + (a.ahead is not None) != (a.kind == "go") or a.pallet and not all(map(math.isfinite, a.pallet)):
        ap.error("go takes --pallet X Y YAW or --ahead M, align and lift neither")
    if a.then and (a.kind != "go" or not all(map(math.isfinite, a.then))):
        ap.error("--then goes with go")
    if a.until == "there" and a.kind != "go" or a.kind == "lift" and a.until not in (None, "lift"):
        ap.error(f"{a.kind} does not end at {a.until}")
    if a.ahead is not None and not AHEAD_M[0] <= a.ahead <= AHEAD_M[1]:
        ap.error(f"--ahead takes {AHEAD_M[0]} to {AHEAD_M[1]} m")
    if a.aisle is not None and not AISLE_M[0] <= a.aisle <= AISLE_M[1]:
        ap.error(f"--aisle takes {AISLE_M[0]} to {AISLE_M[1]} m")
    if a.kind == "go" and a.rearm:
        ap.error("go never clears a STOP: clear it on the console first")
    if not 2.0 <= a.lift_cm <= 22.0:
        ap.error("--lift-cm takes 2 to 22")
    if not 0.0 <= a.on_cm <= 22.0 or not 0.0 <= a.off_cm <= 300.0 or (a.kind in ("raise", "clear")) and (a.on_cm <= 0.0 or a.until):
        ap.error("--on-cm takes 0 to 22, --off-cm 0 to 300; raise and clear take --on-cm and no --until")
    a.until = a.until or {"align": "in", "go": "lift", "lift": "lift"}.get(a.kind, a.kind)
    d.plan, d.run, d.before, s.MAX_DEG = plan, run, goto if a.kind == "go" else ready, Q_MAX_DEG
    d.arrived = lambda a: a.until == "there"
    if a.counted:
        s.countdown = warned
    own_cores.keep_off()
    a.setup = pl.setup(Path(a.repo))
    walls_checked(ap, a)
    in_aisle(a)
    a.looks.mkdir(parents=True, exist_ok=True)
    Path(a.log_dir).mkdir(parents=True, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_pallet_go_{os.getpid()}.jsonl"

    async def go():
        task = asyncio.current_task()
        for sig in (d.signal.SIGINT, d.signal.SIGTERM, d.signal.SIGHUP):
            asyncio.get_running_loop().add_signal_handler(sig, task.cancel)
        with open(path, "x", encoding="utf-8", buffering=1) as log:
            return await d.main_async(a, log)

    try:
        code = asyncio.run(go())
    except asyncio.CancelledError:
        say("중단: Ctrl+C 또는 종료 신호", big=True)
        code = 130
    except Exception as exc:  # noqa: BLE001
        say(f"중단: {type(exc).__name__}: {exc}", big=True)
        code = 1
    say(f"기록 {path}")
    return code


if __name__ == "__main__":
    sys.exit(main())
