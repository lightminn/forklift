#!/usr/bin/env python3
"""Hardware day: the pallet on the forks put down at a place marked on the survey map, the assignment's last step (plan
docs/plans/2026-12-22-pallet-put.md), on pallet_go.py's drive over the map, steer_lift_run.py's lift press and Go's way out.

  pallet_put.py put --at X Y YAW     drive there with the pallet up, lower it by drive time, straight back out of it.
                                     X Y: where the middle of its front face is to stand on the map (m); YAW: the way the
                                     forks point (deg) -- what pallet_go.py go --pallet takes to pick it up there again
  pallet_put.py down                 lower and back out where the truck stands
  pallet_put.py out                  only back out, once somebody has seen the forks down on the floor
  pallet_put.py home --at X Y YAW    after it: empty, over the map to X Y (the rear axle's, m), YAW (deg), round the pallet put down;
                                     with no way from there it backs 0.30 m and ends to be begun again, three times at most
  ... --until there|down|out         there: the drive ended; down: the forks on the floor; out: clear of the pallet
  ... --lift-cm CM                   how high the forks are now (10, pallet_go.py's)
  ... --dry-run                      the console's state and the plan's numbers only

The console as for pallet_go.py go; no camera is needed. Neither the LiDAR nor the camera sees a low thing where the pallet
comes down or on the way back: somebody watches with STOP (Esc). Whatever goes wrong ends it there, told in one line, and
the forks are not moved again. Exit 0: it ended where --until says."""
import argparse
import asyncio
import contextlib
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import drive_run as d  # noqa: E402
import insert_run as ir  # noqa: E402 -- sets the leg's speeds on drive_run
import own_cores  # noqa: E402
import pallet_go as pg  # noqa: E402
import pallet_look as pl  # noqa: E402
import steer_lift_run as s  # noqa: E402
from drive_run import End, say  # noqa: E402

from forklift_core.plant.put_down import FLOAT_M, OVER_M, ROOM_ABOVE_M, SLOW, Touch, on_platform as lowered_onto, put_limit_m as high_put_m, raised_for_m, slack_m  # noqa: E402

REAR_M, HALF_M = 0.17, 0.36  # the empty truck's behind the rear axle and to each side
MOVED_M = 0.05  # a stand moved farther than this off the place asked for puts the pallet down as far off
CLEAR_TIP_M = 0.45  # the tips before the face at the end: the next drive goes round it with 0.25 m and 0.10 m of its own
AISLE_TIP_M = 0.20  # --aisle: the same there, the next drive turns on the spot
OUT_TIP_M = 0.05  # --aisle: out of the pallet at the least
BACK_M = 0.75  # straight back out: from the depth in to CLEAR_TIP_M, and a little
LATE_S, FIRST_ROW_S = 0.5, 1.0  # the lift's current: its newest row at most this old while pressed; the first within this
ASIDE_M = 0.015  # how far beside the pockets' middle the way in may have ended: pallet_align's least gap at the pick
STOOD_M = 0.02  # the wheels hardly turned since the pallet was left: the truck stands where it backed out to
# free behind, past what is kept: with less a back of HOME_BACK_M ends within the lidar's marks, 20-25 cm before a wall, where not even a turn
# ahead is let go (HIL 2027-01-01: 25 cm left behind, 6 rounds of 6 came home; 18 and 19 cm, none of 3). A way that turns on the spot first
TURN_BEHIND_M = 0.37
HOME_BACK_M, HOME_BACKS = 0.30, 3  # no way home: so far straight back, and asked again from there, so often
NEARER_M = (0.02, 0.20)  # short of the drop place by this much: that little way on before the lowering, once; the arrival is held to 0.15
# on a platform drawn on the map: raised before it, straight in over it, down until the lift's current says the blades are on it
BEFORE_M = 0.45  # the pallet this far before the platform's edge while the forks go up: nearer, the way planned moves the spot away itself (0.40: 9 of 36)
LINE_M = 0.4  # the spot there moved back on its own line by up to this much before it is moved aside (straight on from it: aside stays aside)
DEEP_M, BLADE_M, BODY_M = 0.07, 0.36, 0.015  # the face at most this far past the platform's edge, and the truck itself, behind the blades, so far off it
SLOW_M = 0.10  # the last of the way in over it is driven slowly
THERE_M, TOLD_S = 0.03, 5.0  # as far short of it as it is lowered; waited for the board's boot id
LET_GO_S = 0.5
# onto a platform: by time to so far over where the blades hang free in the holes, then by the camera, which sees its top and the floor
# both; so many looks, each no longer. Not in sight yet, a piece nearer, so often (drawn 3 cm too high it took three, 2026-12-30); not
# answering so often, or never in sight, by the time and the lift's current alone
STILL_OVER_M, STILL_OVER, PUT_LOOKS, PIECE_M, PIECES, UNANSWERED = 0.004, 0.1, 7, 0.010, 7, 2  # and so much of the way: the count's error
EARLY_M = 0.02  # felt so far over the platform by the count: a current up for a moment, not it
RESTAND_M = 0.03  # so far past them reckoned before the way in, the truck lines up anew: up to 1.2 cm more came of it (HIL 2027-01-01)
OUTSIDE_M = 0.05  # a corner this far past the platform's edges: asked once before the lowering (docs' raised drop, 4)
# the platform looked at from where the forks go up: the one drawn on 2026-12-29 was 10 cm short of the real one and 4 deg off it
LOOK_S, LOOK_N = 8.0, 5  # waited for at most, the drawn one is taken then; frames of a look
# m, deg, m of width: farther off the drawn one it is taken to be another thing. A person marks it up to 30 cm along, 30 aside and 15 deg off:
# at 0.30 m and 15 deg 12 mock rounds of 27 put the pallet where it was drawn, 13 to 36 cm over the real one's edge (2027-01-01)
OFF_DRAWN = (0.60, 25.0, 0.15)
LOOKS, AGAIN_BACK_M = 3, 0.30  # looks from where it stands until one has it, and how far back it is looked at from once more
BACK_TRY_S = 30.0  # the way back for that look is tried again for so long: it goes on without it. The way home that turns on the spot, too: then a person is called
CAMERA_AGAIN_S = 2.0  # s between two looks no answer came to
BESIDE_M = 0.07  # or so far beside its place: after the look from farther back the truck stood up to 4 deg off, and straight in put it 9 to 16 cm beside
STANDS_THERE = (0.10, math.radians(6.0))  # m and rad from where it is sent: the goto client takes that for arrived and does not drive
WORSE_M = 0.02  # a drive to stand anew that ended with the pallet so much farther beside or over than straight in from before it: not from there
RESTANDS = 2  # lined up anew at most so often where the pallet would hang over, or lie so far beside
MIDDLE_IN_M = 0.03  # the pallet's middle at least so far inside what was seen, or it is not let down there unasked
CORNER_ON_DEG = 20.0  # the way in this far from square to its side: the edges seen are not told apart
OUT_AGAIN, DOWN_AGAIN = "pallet_put.py out", "pallet_put.py down --lift-cm"  # the person's, once they have looked


def in_aisle(a):
    """``--aisle M`` (pallet_go.in_aisle): the truck leaves the pallet only as far as it needs to turn off."""
    global CLEAR_TIP_M, BACK_M
    if getattr(a, "aisle", None) is not None:
        CLEAR_TIP_M, BACK_M = AISLE_TIP_M, BACK_M - (CLEAR_TIP_M - AISLE_TIP_M)


def shape(a):
    from forklift_core.survey import pallet_align as pa

    return pg.shape_of(a.setup, pa)


def outline(sh):
    """[front, rear, half width] (m, from the rear axle) of the truck with the pallet up: the deck as shallow on the blades
    as raise_forks lets it up, and as skew as its pockets let them stand in it: as far to one side at the face as to the other
    at the tips. To the sides it stays inside the truck's own; what lies on it is taken to stay on the deck."""
    deep, aside = sh.insert - pg.IN_M, sh.side_room - ASIDE_M
    skew = math.atan2(2 * aside, deep)
    front = sh.axle_tip + (sh.depth - deep) * math.cos(skew) + (sh.width / 2 - aside) * math.sin(skew)
    return [math.ceil(front * 100) / 100, REAR_M, HALF_M]


def standing(at, sh, kept=None):
    """The rear axle's map pose with the pallet's face at ``at`` (x, y, deg) and the blades in it: straight and in the middle, or as
    ``kept`` (pg.on_forks) says it stands on them."""
    return after((at[0], at[1], math.radians(at[2])), kept or (sh.insert - sh.axle_tip, 0.0, 0.0))


def on_platform(drawn, at, sh, kept=None):
    """For a drop place ``at`` on one of ``drawn`` (pg.stands_on's), None on the floor: ``at``, drawn nearer where the truck itself would
    meet the platform (``kept``: how the forks stand in the pallet, pg.on_forks); ``before``, where the face is while the forks go up; the platform and its surface."""
    got = pg.stands_on(drawn, at, sh)
    if got is None:
        return None
    platform, high, lip = got
    w, turn = math.radians(at[2]), 0.0 if kept is None else kept[2]
    back = lambda p, m, w=w: [p[0] - m * math.cos(w), p[1] - m * math.sin(w), p[2]]  # noqa: E731
    room = DEEP_M if kept is None else min(DEEP_M, max(0.02, -kept[0] - (sh.axle_tip - BLADE_M) - BODY_M - HALF_M * abs(math.sin(turn))))
    at = back(at, max(0.0, lip - room))
    # straight on from there is the truck's way, not the pallet's, where it stands turned on the forks
    return {"at": at, "before": back(at, pg.way_off(platform, at, sh) + BEFORE_M, w + turn), "on_m": high, "platform": list(platform)}


def room_asked(put):
    """What the spot is asked to keep free behind it: before a platform the way in is way back out already, and it stays on its line."""
    return {"back_m": BACK_M} if put is None else {"back_m": max(0.0, BACK_M - math.dist(put["before"][:2], put["at"][:2])), "line_m": LINE_M}


def outside_m(platform, face, sh):
    """How far the pallet's corners are past the platform's edges, its face at ``face`` (x, y, deg)."""
    px, py, pw, depth, width, _ = platform
    x, y, w = face[0], face[1], math.radians(face[2])
    far = 0.0
    for u in (0.0, sh.depth):
        for v in (-sh.width / 2, sh.width / 2):
            dx, dy = x + u * math.cos(w) - v * math.sin(w) - px, y + u * math.sin(w) + v * math.cos(w) - py
            far = max(far, abs(dx * math.cos(pw) + dy * math.sin(pw)) - depth / 2, abs(dy * math.cos(pw) - dx * math.sin(pw)) - width / 2)
    return far


def corner_room_m(platform, at, sh):
    """How far straight on from the pose ``at`` the truck itself, behind the blades, comes BODY_M before the platform; inf: past it."""
    px, py, pw, depth, width, _ = platform
    ahead, room = sh.axle_tip - BLADE_M, math.inf
    go = [math.cos(at[2] - pw), math.sin(at[2] - pw)]  # the way on, in the platform's own frame
    for k in range(-12, 13):
        x, y, _w = after(at, (ahead, k / 12 * HALF_M, 0.0))
        p = [(x - px) * math.cos(pw) + (y - py) * math.sin(pw), (y - py) * math.cos(pw) - (x - px) * math.sin(pw)]
        into, out = -math.inf, math.inf
        for q, v, half in zip(p, go, (depth / 2 + BODY_M, width / 2 + BODY_M), strict=True):
            if abs(v) < 1e-9:
                into, out = (into, out) if abs(q) < half else (math.inf, -math.inf)
            else:
                a, b = sorted(((-half - q) / v, (half - q) / v))
                into, out = max(into, a), min(out, b)
        if into < out and out > 0.0:
            room = min(room, max(0.0, into))
    return room


def after(p, q):
    """Pose ``q`` seen from pose ``p``, in ``p``'s frame's own (x, y, rad)."""
    c, s_ = math.cos(p[2]), math.sin(p[2])
    return p[0] + c * q[0] - s_ * q[1], p[1] + s_ * q[0] + c * q[1], p[2] + q[2]


def off_drawn(platform, heading, here, seen, others=()):
    """(the move (x, y, rad) of the map that takes the drawn ``platform`` to where the camera has it, why not): ``seen`` is
    pallet_look.platform's from the truck at ``here``, going in along ``heading``. Its far end is not asked for. ``others``: the other platforms drawn; one
    of them nearer to what was seen is what was seen."""
    px, py, pw, depth, width, _ = platform
    q = round((heading - pw) / (math.pi / 2))
    w = pw + q * math.pi / 2
    if abs(heading - w) > math.radians(CORNER_ON_DEG):
        return None, "corner_on"
    along, across = (width, depth) if q % 2 else (depth, width)
    edges, aside, wider = seen["edges"], 0.0, seen["width_m"] - across
    if seen.get("misfit", 0.0) >= pl.MISFIT:  # not one rectangle: a box against its front moved that 21 cm, both sides and the width as drawn
        return None, "misfit"
    if "front" not in edges or not {"left", "right"} & set(edges):
        return None, "edges"
    if wider > OFF_DRAWN[2] or {"left", "right"} <= set(edges) and wider < -OFF_DRAWN[2]:
        return None, "width"
    if not {"left", "right"} <= set(edges):  # by the side that is in the picture
        aside = -wider / 2 * (-1.0 if "left" in edges else 1.0)
    x, y, to = after(here, after(seen["front"], (0.0, aside, 0.0)))
    fx, fy = px - along / 2 * math.cos(w), py - along / 2 * math.sin(w)
    turn = math.remainder(to - w, 2 * math.pi)
    if math.hypot(x - fx, y - fy) > OFF_DRAWN[0] or abs(turn) > math.radians(OFF_DRAWN[1]):
        return None, "far"
    mx, my = x + along / 2 * math.cos(to), y + along / 2 * math.sin(to)
    if any(math.hypot(mx - p[0], my - p[1]) < math.hypot(mx - px, my - py) for p in others):
        return None, "another"
    c, s_ = math.cos(turn), math.sin(turn)
    return (x - c * fx + s_ * fy, y - s_ * fx - c * fy, turn), None


def along_of(platform, deg):
    """A platform's depth along the way in, ``deg``."""
    return platform[3 + round((math.radians(deg) - platform[2]) / (math.pi / 2)) % 2]


def middle_over(seen, here, face, along, sh):
    """Whether the pallet's middle, its face at ``face`` (x, y, deg), would come over what the camera saw from ``here``: where the picture
    ends before a side, as far as it goes; as deep as ``along`` where its far end was not seen."""
    fx, fy, fw = after(here, seen["front"])
    w = math.radians(face[2])
    dx, dy = face[0] + sh.depth / 2 * math.cos(w) - fx, face[1] + sh.depth / 2 * math.sin(w) - fy
    u, v, half = dx * math.cos(fw) + dy * math.sin(fw), dy * math.cos(fw) - dx * math.sin(fw), seen["width_m"] / 2 - MIDDLE_IN_M
    x, y, w = seen["front"]
    deep = max(((q[0] - x) * math.cos(w) + (q[1] - y) * math.sin(w) + q[3] / 2 for q in seen.get("parts") or ()), default=along)
    return MIDDLE_IN_M < u < deep - MIDDLE_IN_M and abs(v) < half


def went_along(was, now, at):
    """The place ``at`` (x, y, deg) on the platform ``was``, on the nearest of ``now`` (rows of the map) it may have become; ``at`` where none is near."""
    for p in sorted(now, key=lambda p: math.dist(p[:2], was[:2]))[:1]:
        turn = math.remainder(p[2] - was[2], math.pi / 2)  # measured anew it may name another of its sides the front
        if math.dist(p[:2], was[:2]) <= OFF_DRAWN[0] and abs(turn) <= math.radians(OFF_DRAWN[1]):
            return [*after((p[0], p[1], turn), (at[0] - was[0], at[1] - was[1], 0.0))[:2], at[2] + math.degrees(turn)]
    return at


async def platform_seen(c, a, on_m, **more):
    """What the camera answers about the platform before the truck, {}: it sees none; None: no answer. Nothing waits for it longer than LOOK_S."""
    beat, t0, me = a.looks / "live.jpg", time.monotonic(), f"{os.getpid()}-{time.time()}"
    try:
        if time.time() - beat.stat().st_mtime > 5.0:
            return None
        tmp = a.looks / "ask.json.tmp"
        tmp.write_text(json.dumps({"id": me, "teach": None, "far": False, "platform": on_m, "n": LOOK_N, **more}))
        os.replace(tmp, a.looks / "ask.json")
        while time.monotonic() - t0 < LOOK_S:
            c.check()
            await asyncio.sleep(d.SEND_S)
            with contextlib.suppress(OSError, ValueError):
                said = json.loads((a.looks / "answer.json").read_text())
                if said.get("id") == me:
                    return said.get("platform") or {}
        (a.looks / "ask.json").unlink(missing_ok=True)
    except OSError:
        pass
    return None


class NoStand(End):
    """The map has no such place to stand at; the truck has not moved."""


async def no_camera(*_):
    """``pg.camera_on`` where nothing is looked at."""


async def goto(c, a):
    """pallet_go.goto to the drop place: no camera, no pallet to go round (it is on the forks), the loaded outline and the
    way back out for the planner, the permit and the spot; a spot moved so far that the page would ask is not taken."""
    sh = shape(a)
    if a.until != "there":
        pg.lift_table(a)
    kept = None if pg.noted(a).get("leaving") else pg.on_forks(a)
    stand = kept  # how the truck is to stand to the mark: as the pallet lies on the forks, straight where there is no room for that
    left, was_to = (c.state.get("goto") or {}).get("goal") or {}, pg.noted(a).get("drive_to") or {}
    ours = bool(left.get("handed")) and left.get("goal_id") is not None and left["goal_id"] == was_to.get("goal_id")
    told = was_to["platforms"] if ours else None  # as last told: a console just begun again may not yet
    eyed = was_to.get("eyed") if ours else None  # which of them the camera measured
    must, put, moved = c.must, None, (0.0, 0.0, 0.0)  # moved: the platforms from where they are drawn to where they were seen
    farther = 0.0  # m back from where the forks go up: it was not made out from there

    def there():
        return [[*after(moved, p), *p[3:]] for p in told or ()]

    def which():
        """Which of ``told`` is gone to."""
        return there().index(put["platform"])

    def by_camera():
        """Whether it was put on the map by the camera; not said: by hand."""
        return bool((eyed or [])[which():][:1] == [True])

    def drop():
        """Asked at every way planned: the platforms come with the truck's place on the map."""
        nonlocal put, told, eyed
        said = (c.state.get("goto") or {}).get("localize") or {}
        if said.get("platforms") is not None:  # []: somebody took them off the map
            told, eyed = said["platforms"], said.get("platforms_measured")
        was = pg.noted(a).get("unsure")
        if was and told and was not in told and not any(moved) and pg.stands_on(told, a.at, sh) is None:
            a.at = went_along(was, told, a.at)  # measured anew since a person was asked; another screen knows the place on it only as it was
        put = on_platform(there(), a.at, sh, stand or kept and (*kept[:2], 0.0))
        if put is not None and put["on_m"] > (top := high_put_m(pg.lift_table(a))):
            raise End(f"플랫폼 면 {put['on_m'] * 100:.0f} cm 는 포크가 들 수 있는 높이({top * 100:.0f} cm 까지 놓음)에 너무 가까워 못 놓음")
        x, y, deg = a.at if put is None else put["before"]
        back = 0.0 if put is None else farther
        return standing([x - back * math.cos(math.radians(deg)), y - back * math.sin(math.radians(deg)), deg], sh, stand)

    spot = ((c.state.get("goto") or {}).get("snap") or {}).get("pose") or drop()  # a goal this stage left waiting: its own

    async def loaded(kind, **f):
        nonlocal spot
        if kind == "lease_release":
            spot = (c.state["goto"].get("snap") or {}).get("pose") or spot  # the console forgets it as the goal ends
        if kind == "goto_set":
            if f.get("confirm"):
                raise NoStand(f"놓을 자리에 못 섬: 가장 가까운 자리가 {math.dist(f['snap_pose'][:2], f['goal']):.2f} m 떨어져 있음 — 자리를 다시 정하세요")
            f = {**f, "avoid": [], "outline": outline(sh), **room_asked(put)}
            pg.note(a, drive_to={"goal_id": f["goal_id"], "at": a.at, "stand": stand, "moved": moved, "last": last, "spare": spare, "strict": strict, "settled": settled, "farther": farther, "here": here, "sight": sight, "platforms": told, "eyed": eyed,
                                  "goal": [*f["goal"], f["yaw"]]})
        return await must(kind, **f)

    def marked(a, _):
        """The goal; of a drive that stands for its watch, its own: the platforms may not be told yet by a console just begun again.
        After a way between walls held by what stands beside it: straight and in the middle of the place, the pallet as it lies on the forks (HIL
        2027-01-01: 2.6 deg on them, the truck was to stand as crooked 3 cm off a trailer's wall, and that was asked for again and again)."""
        nonlocal stand
        ended = (c.state.get("goto") or {}).get("ended") or {}
        if stand is not None and any(stand[1:]) and pg.narrow(a) and ended.get("reason") == "way_blocked" and ended.get("goal_id") == (
                pg.noted(a).get("drive_to") or {}).get("goal_id", 0):
            aside = stand[1] * math.cos(stand[2]) - stand[0] * math.sin(stand[2])  # the face beside the truck's middle line
            c.put("straight_stand", why="way_blocked", turned=stand[2], aside=aside)
            say(f"가는 길이 막혀, 포크 위 팔레트에 맞추지 않고 똑바로 설 자리로 갑니다 (팔레트는 {abs(aside) * 100:.0f} cm, {abs(math.degrees(stand[2])):.0f}° 어긋나게 놓임)")
            stand = None
        left, was_to = (c.state.get("goto") or {}).get("goal") or {}, pg.noted(a).get("drive_to") or {}
        return tuple(was_to["goal"]) if left.get("handed") and left.get("goal_id") == was_to.get("goal_id", 0) else drop(), None

    def serves(pose):
        """Whether a stand as the load lies on the forks is near enough to where it was asked for. Between walls one moved farther, for want of
        room, than a straight one puts the pallet beside its place is no such stand. Before a platform only what it is beside its line
        counts: the rest is driven straight on, the forks up."""
        if stand is None or not stand[2] or not pg.narrow(a):
            return True
        aside, to = abs(stand[1] * math.cos(stand[2]) - stand[0] * math.sin(stand[2])), drop()
        dx, dy = pose[0] - to[0], pose[1] - to[1]
        off = math.hypot(dx, dy) if put is None else abs(dy * math.cos(to[2]) - dx * math.sin(to[2]))
        return off <= MOVED_M + aside

    mine = {"camera_on": no_camera, "marked": marked, "SPOT": ((-math.inf, math.inf), math.inf, math.inf), "MISSED": None, "SERVES": serves,
            "say": lambda text, big=False: None if "렌즈" in text or "카메라" in text else say(text, big=big)}
    was = {k: getattr(pg, k) for k in (*mine, "WAY_S", "SEEN_S")}
    x, y, w = standing(a.at, sh, kept)
    say(f"놓을 곳: 팔레트 앞면이 지도 ({a.at[0]:.2f}, {a.at[1]:.2f}) {a.at[2]:.0f}°, 뒷바퀴 축은 ({x:.2f}, {y:.2f}). 길을 찾습니다", big=True)
    # the face as the way in left it before the axle (0.99 to 1.03 m on the truck, 2026-12-23/24), 1.015 where nothing says
    ahead = sh.axle_tip - sh.insert
    px, py, pw = kept or (-ahead, 0.0, 0.0)

    def face_from(pose):
        x, y, turn = pose[0], pose[1], pose[2] - pw
        return [x - px * math.cos(turn) + py * math.sin(turn), y - px * math.sin(turn) - py * math.cos(turn), math.degrees(turn)]

    here, last, g, by = None, 0, {"ended": {}}, None  # last: how often it was lined up anew
    # lined up anew where it might as well go in from ``here``: [how far over, how far beside] that would put it. What ends that drive, it goes in from
    # where the truck then stands, unless that is worse: then it is to stand there first (``strict``)
    spare, strict = None, False
    settled = False  # the place is one the camera gave, and it has shown nothing else since
    sight = None  # [what was last seen there, the truck's pose then]: a look that shows nothing says nothing against it

    def told_so():
        """A person was asked about this platform, as it is drawn now, and went on."""
        return pg.noted(a).get("unsure") == told[which()]

    def as_drawn():
        """The platform was not made out: put down where it is drawn, unless the pallet may fall there: what was seen is not under its middle, or
        nothing was and the platform was drawn by hand, up to 30 cm from where it is (lead 2027-01-01). Then a person is asked, once."""
        face = straight_on(face_from(here), way_on(), turn=pw)
        if told_so():
            say("이어 가라고 하여 지도에 그린 자리에 놓습니다")
        elif settled:
            say("플랫폼이 이번에는 안 보임: 앞서 카메라로 맞춘 자리에 놓습니다")
        elif middle_over(*sight, face, along_of(put["platform"], a.at[2]), sh) if sight else by_camera():
            say("플랫폼을 카메라로 못 맞춤: 지도에 있는 자리로 이어 갑니다")
        else:
            pg.note(a, unsure=told[which()])
            c.put("platform_unsure", seen=sight, face=face, pose=here)
            raise End(f"{'카메라에 보이는 것이 지도의 플랫폼과 다름' if sight else '손으로 그린 플랫폼이 카메라에 안 보임'} — 그린 자리에 내리면 팔레트가 떨어질 수 있습니다. "
                      "카메라로 다시 재거나, 그린 자리에 그대로 내리려면 이어 가기: pallet_round.py next")

    def way_on():
        """How far straight on from ``here`` the pallet is at its place, or the truck's corner at the platform's edge."""
        face = face_from(here)
        left = (put["at"][0] - face[0]) * math.cos(here[2]) + (put["at"][1] - face[1]) * math.sin(here[2])
        return min(left, corner_room_m(put["platform"], here, sh))

    def ends_up():
        """[how far over the platform's edge, how far beside its place] the pallet comes to lie, straight in from ``here``."""
        end = straight_on(face_from(here), way_on(), turn=pw)
        return [outside_m(put["platform"], end, sh), abs(aside_m(end))]

    def line_up_again(by_camera=True):
        """Whether the truck stands anew, straight in from ``here`` putting the pallet over the edge or beside its place."""
        nonlocal last, spare, strict
        (out, aside), to = ends_up(), drop()
        over, strict = out > RESTAND_M, False
        if last >= RESTANDS or not (over or aside > BESIDE_M + 1e-6):
            return False
        spare = None if over and by_camera else [out, aside]
        if spare and math.dist(here[:2], to[:2]) <= STANDS_THERE[0] and abs(math.remainder(here[2] - to[2], math.tau)) <= STANDS_THERE[1]:
            spare = None
            return False  # sent there, it would not move
        c.put("platform_restand", over=over, aside=aside, pose=here)
        say("여기서 곧게 들어가면 팔레트가 " + ("플랫폼 밖으로 나가서" if over else f"놓을 자리보다 {aside * 100:.0f} cm 옆에 놓여서") + ", 그 자리에 맞춰 다시 섭니다")
        last += 1
        return True

    def aside_m(end):
        """How far to the left of its place the face comes to lie."""
        w = math.radians(a.at[2])
        return (end[1] - a.at[1]) * math.cos(w) - (end[0] - a.at[0]) * math.sin(w)

    if ours:
        # begun again while the drive of this stage stands for its watch: to where that one goes, not to where the first one went
        a.at, moved, last, stand = was_to["at"], tuple(was_to["moved"]), was_to["last"], was_to["stand"] and tuple(was_to["stand"])
        farther, sight, spare = was_to.get("farther", 0.0), was_to.get("sight"), was_to.get("spare")
        strict, settled = was_to.get("strict", False), was_to.get("settled", False)
        spot, here = (c.state["goto"].get("snap") or {}).get("pose") or drop(), was_to["here"]
        a.placed_by = "arrived"
    while True:
        a.pallet, c.must = a.at, loaded
        try:
            for k, v in {**mine, **({"WAY_S": BACK_TRY_S, "SEEN_S": BACK_TRY_S} if farther or spare else {})}.items():
                setattr(pg, k, v)
            await pg.goto(c, a)
        except (NoStand, pg.NoWay, pg.NotThere) as no:
            if isinstance(no, pg.NotThere) and not ((farther or spare) and (c.state["goto"].get("localize") or {}).get("status") == "accepted"):
                raise
            if stand is not None and stand[2] and getattr(no, "reason", "no_spot") in ("no_spot", "moved_away"):
                c.put("platform_stand", why=str(no), pose=here, turned=stand[2])
                say(f"포크 위 팔레트에 맞춰 {abs(math.degrees(stand[2])):.0f}° 돌려 설 자리가 없어 똑바로 서서 놓습니다")
                stand = None
                if c.lease is not None:  # else its own lease is waited for
                    await pg.give_back(c)
                continue
            if strict or not (farther or spare) and (not last or getattr(no, "reason", "no_spot") != "no_spot"):
                raise
            c.put("platform_stand", why=str(no), pose=here)
            say("물러나 다시 볼 곳이 없어 선 자리에서 이어 갑니다" if farther else "그 자리에 맞춰 다시 서지 못해 선 자리에서 이어 갑니다")
            stands = pg.place_now(c)
            here = stands["pose"] if stands.get("status") == "accepted" and stands.get("pose") else here  # a try may have driven some of the way
            if c.lease is not None:
                await pg.give_back(c)
            if spare and any(now > max(was, most) + WORSE_M for now, was, most in zip(ends_up(), spare, (RESTAND_M, BESIDE_M), strict=True)):
                say("다시 서는 도중에 막혀 전보다 비뚤게 서 있어, 들어가지 않고 그 자리에 다시 섭니다", big=True)
                spare, strict = None, True
                continue
            if by is None:
                as_drawn()
            break
        finally:
            c.must = must
            for k, v in was.items():
                setattr(pg, k, v)
        g = dict(c.state["goto"])
        # where the goto client believes the truck stands: an arrival may be 0.15 m and 8 deg off the spot
        st = g.get("status") or {}
        here = st.get("pose") if st.get("goal_id") == g["ended"]["goal_id"] else None
        a.placed_by = "planned" if here is None else "arrived"
        drop()  # as drawn now
        if put is None or here is None:
            break
        for n in range(LOOKS):
            t0 = time.monotonic()
            seen, by = await platform_seen(c, a, put["on_m"]), None
            why = "no_answer" if seen is None else "not_seen"
            if seen:
                others, sight = [p for k, p in enumerate(told) if k != which()], [seen, list(here)]
                by, why = off_drawn(put["platform"], math.radians(a.at[2]), here, seen, others)
                settled = by is not None
            c.put("platform_look", seen=seen, moved=by, why=why, took_s=round(time.monotonic() - t0, 2), drawn=put["platform"], pose=here)
            if by is not None or n == LOOKS - 1 or seen is None and (by_camera() or told_so()):
                break
            t0 = time.monotonic()
            while seen is None and time.monotonic() - t0 < CAMERA_AGAIN_S:  # the camera may be on its way up again
                c.check()
                await asyncio.sleep(d.SEND_S)
        if by is None:
            if seen is not None and not last and not farther and not told_so():
                farther = AGAIN_BACK_M
                say(f"플랫폼을 카메라로 못 맞춰서, {farther * 100:.0f} cm 물러나 한 번 더 봅니다")
                continue
            as_drawn()
            farther = 0.0
            if line_up_again(by_camera=False):
                continue
            break
        was_at, at, farther = a.at, after(by, (a.at[0], a.at[1], math.radians(a.at[2]))), 0.0
        a.at, moved = [at[0], at[1], math.degrees(at[2])], after(by, moved)
        say(f"카메라로 본 플랫폼은 그린 자리에서 {math.dist(was_at[:2], a.at[:2]) * 100:.0f} cm, {math.degrees(by[2]):+.1f}° — 본 자리에 놓습니다")
        drop()
        if not line_up_again():
            break  # hanging over, somebody would be asked at the end of the way in
    x, y, w = spot if here is None else here
    if put is not None:
        spot = standing(put["at"], sh, stand)  # the rest of the way is straight on, the forks up
    off = 0.0 if put is not None else math.dist(spot[:2], standing(a.at, sh, stand)[:2])
    face, to = face_from((x, y, w)), face_from(spot)
    a.placed = [round(face[0], 3), round(face[1], 3), round(face[2], 1)]
    # not told where it stands: before a platform it is taken to be where it was sent, for the forks are not to come down short of it
    short = None if here is None and put is None else (to[0] - face[0]) * math.cos(w) + (to[1] - face[1]) * math.sin(w)
    if put is not None:  # turned to the platform it was seen to have, or beside: its corner comes to the edge first
        short = min(short, corner_room_m(put["platform"], (x, y, w), sh))
    c.put("place", face=a.placed, by=a.placed_by, spot=spot, pose=here, short_m=short)
    with contextlib.suppress(OSError):  # not written down: put down where it stands
        pg.note(a, put=put, unsure=None, short=None if short is None else dict(pose=[-short, 0.0, 0.0], counts=list(c.counts()), boot=pg.boot(a), face=a.placed))
    if put is not None:
        aside = aside_m(straight_on(a.placed, short, turn=pw))
        beside = f" 표시한 곳보다 {'왼쪽' if aside > 0 else '오른쪽'}으로 {abs(aside) * 100:.0f} cm 옆에 놓입니다." if abs(aside) > 0.05 else ""
        say(f"플랫폼 앞에 도착, 지도로 {g['ended'].get('error_m')} m 어긋남.{beside} 포크를 {put['on_m'] * 100:.0f} cm 위로 올린 뒤 "
            f"{short * 100:.0f} cm 곧게 들어가 내려놓습니다", big=True)
        return
    say("놓을 자리에 도착" + (f" (표시한 곳에서 {off:.2f} m 옮긴 자리)" if off > 0.05 else "") + f", 지도로 {g['ended'].get('error_m')} m 어긋남. {place(a)}", big=True)


async def nearer(c, go):
    """The little way the drive ended short of the drop place, straight on, once: however it ends the pallet is put down there."""
    a, m = go.a, pg.noted(go.a).get("short")
    if not m:
        return
    try:
        pg.note(a, short=None)
    except OSError:  # it could be driven twice
        return
    if getattr(a, "placed", None) is None:  # the drive was another program's
        a.placed, a.placed_by = m["face"], "arrived"
    at = pg.since(a, c, go.pa, m)
    if at is None or not NEARER_M[0] <= -at[0] <= NEARER_M[1]:
        return
    leg, x0 = pg.Leg(go, "놓을 자리까지 조금 더", -at[0], steer_at=go.hold_cmd), go.pose[0]
    say(f"놓을 자리까지 {-at[0] * 100:.0f} cm 더 갑니다")
    how = await go.roll(leg, go.hold_cmd, 1, lambda p, on: p[0] + on - x0 >= -at[0])
    a.placed = straight_on(a.placed, go.pose[0] - x0, turn=go.pose[2])
    if how == "steer":
        go.hold_cmd = await go.straight() or go.hold_cmd


async def still_ahead(c, a, go, m):
    """How far it is yet by the wheels since the note ``m`` (its ``short``), the board's boot id waited for a little; where nothing says that,
    by the counts alone when they make sense. None: not known."""
    end = time.monotonic() + TOLD_S
    while m:
        at = pg.since(a, c, go.pa, m)
        if at is not None:
            return -at[0]
        c.check()
        if time.monotonic() > end:
            break
        await c.teleop(c.hold, live=False)
        await asyncio.sleep(d.SEND_S)
    for was in (m["counts"], [0, 0]) if m and m.get("counts") else ():
        gone = sum((n - o) * k for n, o, k in zip(c.counts(), was, c.m_per_count, strict=True)) / 2.0
        if -0.05 <= gone <= -m["pose"][0] + 0.10:
            return -m["pose"][0] - gone
    return None


async def onto(c, st, a, go, put):
    """Before the platform: the loaded forks up over it, then straight on until the pallet is over its place. Begun again, both go on
    from where the record says. False: nothing says how far it is, and the pallet goes to the floor right here."""
    t, m = pg.lift_table(a, top=True), pg.noted(a)
    if not put.get("up"):
        if not put.get("from_m"):
            put["from_m"] = a.lift_cm / 100.0
            pg.note(a, put=put, left_s=None, press=None)
        high, volts = raised_for_m(t, put["on_m"]), (c.state.get("battery") or {}).get("v")
        if high > put["from_m"]:
            say(f"포크를 플랫폼({put['on_m'] * 100:.0f} cm) 위로 올립니다", big=True)
            await pg.press_all(c, st, a, "up", (t.top_s(put["from_m"], loaded=True, volts=volts) if high == t.top_m else
                                                t.raise_s(high - put["from_m"], loaded=True, volts=volts)))
        put["up"] = max(high, put["from_m"])
        pg.note(a, put=put, height_m=put["up"], left_s=None, press=None)
    a.lift_cm = (pg.noted(a).get("height_m") or put["up"]) * 100.0  # lower, where a lowering was broken off
    m, kept = pg.noted(a).get("short"), go.pose
    left = 0.0 if put.get("there") else await still_ahead(c, a, go, m)
    if left is None:
        if put.get("begun"):  # part of it may be over the platform: not for the floor. Where the person leaves it is its place
            if pg.boot(a) is not None:  # else begun again by itself, and asked again
                pg.note(a, put={**put, "there": True}, short={**(m or {}), "face": put["at"]})
            raise pg.unheard(a, "플랫폼 위로 얼마나 들어갔는지 모름(보드 기록이 없음) — 화면에서 팔레트를 놓을 자리까지 곧게 맞춘 뒤 이어 가기: pallet_round.py next")
        return False
    if m:
        a.placed_by, a.placed = "arrived", straight_on(m["face"], 0.0 if put.get("there") else -m["pose"][0] - left, turn=kept[2])
    for n in range(pg.JUMPS + 2):
        if put.get("there") or left < NEARER_M[0]:
            break
        if n == 0:
            say(f"플랫폼 위로 {left * 100:.0f} cm 곧게 들어갑니다", big=True)
        put["begun"] = True
        pg.note(a, put=put)
        leg, x0 = pg.Leg(go, "플랫폼 위로", left, steer_at=go.hold_cmd), go.pose[0]
        leg.carrying, was = True, go.pose  # the pallet goes along
        try:
            how = await go.roll(leg, go.hold_cmd, 1, lambda p, on: p[0] + on - x0 >= left,  # noqa: B023 -- asked during this leg only
                                speed=lambda p: pg.easing(left - (p[0] - x0) - SLOW_M))  # noqa: B023
        finally:
            left -= go.pose[0] - x0
            a.placed = along(a.placed, was, go.pose)
            pg.note(a, short={**m, "pose": [-left, 0.0, 0.0], "counts": list(c.counts()), "boot": pg.boot(a), "face": a.placed})
            m = pg.noted(a)["short"]
        if how == "steer":
            go.hold_cmd = await go.straight() or go.hold_cmd
    if left > THERE_M:
        raise d.Again(f"플랫폼 위로 아직 {left * 100:.0f} cm 남음")
    put["there"] = True
    pg.note(a, put=put)
    go.pose = kept
    out = outside_m(put["platform"], a.placed, go.shape) if getattr(a, "placed", None) else 0.0
    c.put("over_platform", placed=getattr(a, "placed", None), left_m=left, outside_m=out)
    if out > OUTSIDE_M and not put.get("asked"):
        put["asked"] = True
        pg.note(a, put=put)
        raise End(f"팔레트가 플랫폼 밖으로 {out * 100:.0f} cm 나갑니다. 그대로 내릴까요? 내리려면 이어 가기: pallet_round.py next")
    return True


def along(face, was, now):
    """``face`` (x, y, deg) taken along on the forks while the truck went from ``was`` to ``now``, both seen from where it was."""
    turn = now[2] - was[2]
    u = now[0] - was[0] * math.cos(turn) + was[1] * math.sin(turn)
    v = now[1] - was[0] * math.sin(turn) - was[1] * math.cos(turn)
    w = math.radians(face[2])
    return [round(face[0] + u * math.cos(w) - v * math.sin(w), 3), round(face[1] + u * math.sin(w) + v * math.cos(w), 3), round(face[2] + math.degrees(turn), 1)]


def straight_on(face, m, turn=0.0):
    """``face`` (x, y, deg) taken ``m`` straight on by a truck turned by ``turn`` to it."""
    w = math.radians(face[2]) + turn
    return [round(face[0] + m * math.cos(w), 3), round(face[1] + m * math.sin(w), 3), face[2]]


async def forks_home(c, a, high):
    """The empty forks, clear of the platform, down to the floor."""
    import pallet_ready as pr
    from forklift_core.plant.real_vehicle import load_real_vehicle

    t, lift = pg.lift_table(a, top=True), load_real_vehicle(Path(a.repo) / "config/real/vehicle.yaml").lift
    say("포크가 플랫폼을 벗어남 — 바닥까지 내립니다", big=True)
    await pr.press_down(c, a, t, 1 if lift is None else int(lift.value("duty_sign")), high, (c.state.get("battery") or {}).get("v"))
    await c.neutral(0.5)


def put_down(c, a, sh, drop):
    """The box of the pallet just put down, in the map frame: ahead of the truck as the way out left it, or, the truck moved since,
    where it was to go (``drop``, None: not told)."""
    at, m = pg.place_now(c).get("pose"), pg.noted(a).get("away") or {}
    if at is not None and m.get("counts") == list(c.counts()):
        (x, y, w), (px, py, pw) = at, m["pose"]
        w -= pw
        x, y = x - px * math.cos(w) + py * math.sin(w), y - px * math.sin(w) - py * math.cos(w)
    elif drop is not None:
        x, y, w = drop[0], drop[1], math.radians(drop[2])
    else:
        return None
    return [x + sh.depth / 2 * math.cos(w), y + sh.depth / 2 * math.sin(w), w, sh.depth, sh.width]


def stands(c, a, kept):
    """The truck's pose before the pallet put down while it is still where that was ``kept``, by what the wheels turned since; None: it is not,
    or nothing says so."""
    from forklift_core.survey import pallet_align as pa

    if not kept or kept.get("counts") == list(c.counts()):
        return tuple(kept["pose"]) if kept else None
    now = pg.since(a, c, pa, kept)
    return now if now is not None and math.dist(now[:2], kept["pose"][:2]) <= STOOD_M else None


def behind(c, a):
    """How far straight back it may go, as the drive over the map ended held (its client's word) and by now; 0 where it did not say."""
    told = ((c.state.get("goto") or {}).get("status") or {}).get("behind_m") or 0.0
    return min(told - (pg.AISLE_BEHIND_M if getattr(a, "aisle", None) else pg.BEHIND_M), pg.free_behind(c, a))


def squeezed(a):
    """Whether the way home may turn on the spot already: asked for so here, or as every goal between walls."""
    return bool(pg.noted(a).get("squeeze")) or bool(pg.narrow(a))


async def go_home(c, a):
    """pallet_go.goto back to where the round began: empty, round the pallet put down. No way there from here: the lease given
    back, and ``run`` backs a little (``a.back_m``) before the stage is begun again. Where that would bring it near to what the lidar sees
    behind, and after the last of these, a way that also turns on the spot is looked for first, as far off things as ever; without one it
    backs by what is free, and with nothing left a person is called. So too, turning so or between walls, when the way found is held by what
    stands beside the truck before it has moved (HIL 2027-01-01: a door of 1.35 m, every way home bent towards its wall by 2 cm, seven drives
    of 50 s from the same place; straight back there was 0.59 m), but for somebody or something behind it."""
    sh, drop, a.back_m = shape(a), a.pallet, 0.0
    x, y, deg = a.pallet = a.at
    mine = {"camera_on": no_camera, "marked": lambda a, _: ((x, y, math.radians(deg)), put_down(c, a, sh, drop)),
            "SPOT": ((-math.inf, math.inf), math.inf, math.inf), "MISSED": None,
            "BACK_ON": lambda why: why == "way_blocked" and bool(pg.narrow(a)) and int(pg.noted(a).get("backed") or 0) < HOME_BACKS
            and not pg.noted(a).get("no_room") and pg.holder(c) is None and behind(c, a) >= HOME_BACK_M - 1e-6
            and stands(c, a, pg.noted(a).get("away")) is not None,
            **({"narrow": lambda a: {"turns": True}, "WAY_S": BACK_TRY_S} if pg.noted(a).get("squeeze") and not pg.narrow(a) else {}),
            "say": lambda text, big=False: None if "렌즈" in text or "카메라" in text else say(text, big=big)}
    was = {k: getattr(pg, k) for k in mine}
    say(f"출발 자리로 돌아갑니다: 뒷바퀴 축이 지도 ({x:.2f}, {y:.2f}) {deg:.0f}°. 길을 찾습니다", big=True)
    try:
        for k, v in mine.items():
            setattr(pg, k, v)
        await pg.goto(c, a, wait=False)
    except pg.NoWay as why:
        n, held = int(pg.noted(a).get("backed") or 0), why.reason == "way_blocked"
        back = HOME_BACK_M if held else min(HOME_BACK_M, pg.free_behind(c, a))
        turn = not held and not squeezed(a) and (n >= HOME_BACKS or pg.free_behind(c, a) < TURN_BEHIND_M)
        if not held and not turn and why.reason != "no_spot" and n < HOME_BACKS and back < pg.ROOM_M and await pg.room_comes(c, a):
            back = min(HOME_BACK_M, pg.free_behind(c, a))
        if why.reason == "no_spot" or not turn and not held and (n >= HOME_BACKS or back < pg.ROOM_M):
            raise End(f"{why}" + (f" — {n} 번 물러나 봐도 없음" if n else "") + ". 다른 자리로: pallet_round.py next --home X Y YAW") from None
        if c.lease is not None:  # none left after a drive that ended
            await pg.give_back(c)
        if turn:
            pg.note(a, squeeze=True)
            say(f"  {why} — 뒤로 물러날 자리가 모자라, 제자리에서 도는 길까지 찾습니다")
            a.pallet = drop
            return await go_home(c, a)
        a.back_m, a.held = back, held
        say(f"  {why} — {a.back_m:.2f} m 곧게 물러난 뒤 다시 찾습니다 ({n + 1}/{HOME_BACKS})")
        return
    finally:
        for k, v in was.items():
            setattr(pg, k, v)
    say("출발 자리로 돌아옴", big=True)


async def back_more(c, go, m):
    """Straight back by ``m``, the pallet put down before the truck."""
    kept = pg.noted(go.a).get("away") or {}
    go.pose = stands(c, go.a, kept) or (-(CLEAR_TIP_M + go.shape.axle_tip), 0.0, 0.0)
    await pg.look_behind(c)
    m = -go.room(-m)
    held = getattr(go.a, "held", False)  # a way there is: waited for where it stands, if it cannot back
    if m < pg.ROOM_M:
        if held:
            pg.note(go.a, no_room=True)
            raise d.Again("뒤로 물러날 자리가 없어, 선 자리에서 길이 비기를 기다립니다")
        if not squeezed(go.a):
            pg.note(go.a, squeeze=True)
            raise d.Again("뒤로 더 물러날 자리가 없어, 제자리에서 도는 길까지 찾습니다")
        if not await pg.room_comes(c, go.a) or (m := -go.room(-go.a.back_m)) < pg.ROOM_M:
            raise End("집에 가는 길을 못 찾았고, 뒤로 더 물러날 자리도 없음")
    cmd = await go.straight()
    if cmd is None:
        if held:
            pg.note(go.a, no_room=True)
            raise d.Again("조향 유격을 못 밀어, 물러나지 않고 선 자리에서 길이 비기를 기다립니다")
        if not squeezed(go.a):
            pg.note(go.a, squeeze=True)
            raise d.Again("조향 유격을 못 밀어 곧게 물러날 수 없어, 제자리에서 도는 길까지 찾습니다")
        raise End("조향 유격을 못 밀어 곧게 물러날 수 없음")
    leg, x0 = pg.Leg(go, "길이 나올 자리까지", m, steer_at=cmd), go.pose[0]
    leg.patient = True
    pg.note(go.a, backed=int(pg.noted(go.a).get("backed") or 0) + 1)
    try:
        await go.roll(leg, cmd, -1, lambda p, on: x0 - p[0] + on >= m or go.free_behind() <= on, speed=lambda p: pg.FREE_MPS)
    finally:
        left_behind(go)


def left_behind(go, **what):
    """Where the pallet put down stands to the truck, for the way home."""
    pg.note(go.a, away={"pose": list(go.pose), "counts": list(go.c.counts()), "boot": pg.boot(go.a)}, **what)


def place(a):
    x, y, deg = a.placed
    return f"팔레트 앞면은 지도 {x:.2f} {y:.2f} {deg:.0f}°" + ("" if a.placed_by == "arrived" else "(도착한 위치를 못 받아 계획한 자리)")


async def ready(c, a):
    """down: what the lowering is sure to need, before the lease."""
    if a.kind == "down":
        pg.lift_table(a, top=True)
    await pg.free(c)


class Enough(Exception):
    """The press ends: the forks stand on something, or nothing says any more whether they do."""


class Floor:
    """The lowering as the board's own STATE rows in the console's record tell it (the console's press has no floor stop):
    ``landed`` once the H current is up (put_down.py's Touch), and the height counted to then."""

    def __init__(self, runs, table, duty_sign, height_m, volts):
        from forklift_core.live import timed_lift as tl
        from forklift_core.plant import lift_timed as lt

        found = sorted(runs.glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)
        self.f = open(found[0], "rb") if found else None
        if self.f:
            self.f.seek(0, os.SEEK_END)
        self.tl, self.lt, self.volts, self.rest, self.rows, self.top_ma = tl, lt, volts, b"", 0, 0
        self.est = lt.LiftTimedEstimator(table, duty_sign=duty_sign)
        self.est.set_height(height_m)
        self.landed, self.blind, self.last, self.since, self.at, self.touch = False, False, None, None, 0.0, Touch(lt.REPORT_GAP_US)
        self.untold_m = 0.0  # counted down while the current was not told: it may have been held all that way
        self.stood = False  # a press ended as the current was going up: it may have stood, and is not gone on with
        self.pressing = False  # asked for now: only then a record that stops says nothing of what the forks do
        self.held_m = height_m  # the count where the current went up: the motor turns no more from there, the count does

    def close(self):
        if self.f:
            self.f.close()

    def read(self):
        *whole, self.rest = (self.rest + (self.f.read() if self.f else b"")).split(b"\n")
        for raw in whole:
            if b'"t": "state"' not in raw or self.landed:
                continue
            try:
                self.row(json.loads(raw))
            except ValueError:
                continue

    def row(self, m):
        h, now = self.lt.H_CHANNEL, (m["boot_id"], m["mcu_time_us"])
        was = self.est.height_m
        self.est.feed(SimpleNamespace(**m), loaded=True, volts=self.volts)
        if "CURRENT_SENSE_INVALID" in m["fault_flags"]:
            self.untold_m += max(0.0, was - self.est.height_m)
        ma, self.rows, self.at = abs(m["current_ma"][h]), self.rows + 1, m["host_ns"] / 1e9  # as insert_run.Amps: this machine's clock
        told = "CURRENT_SENSE_INVALID" not in m["fault_flags"]
        down = m["duty_e4"][h] * self.est.duty_sign < 0
        on = down and told
        self.top_ma = max(self.top_ma, ma if on else 0)
        was_up = self.touch.up_us
        self.landed = self.touch.row(now[1], down, ma if told else None)
        up = self.touch.up_us
        self.stood = self.stood or self.touch.cut
        if was_up is not None and not on:
            self.est.set_height(self.held_m)  # the press ended on a held motor: the forks did not go down since the current rose
        self.since = up
        if up is None or up == now[1]:
            self.held_m = self.est.height_m
        self.last = now

    def standing(self):
        """Whether the press ended, or was ending as the record was last read, with the current just up."""
        return self.stood or self.since is not None or self.touch.rising

    def short_m(self):
        """How far above its lowest it stands by the count; 0: there. The count's own error is not taken off here (``lower`` has the camera
        look first)."""
        high = self.held_m + self.untold_m
        return high if high > ROOM_ABOVE_M else 0.0


STILL_UP_M = 0.02  # a whole way down that the camera has them no more than this lower for: they do not go down


@contextlib.contextmanager
def held(c, floor):
    """The steering kept on its command all through the lowering -- let go it springs back, and the way out would not be
    straight -- and the press ended where the forks stand, or where their current is no longer told."""
    teleop, check = c.teleop, c.check

    async def still(_, *, live, **f):
        await teleop(c.hold, live=True, **f)

    def watched():
        check()
        floor.read()
        floor.blind = floor.pressing and floor.rows > 0 and time.monotonic() - floor.at > LATE_S
        if floor.landed or floor.blind:
            raise Enough

    c.teleop, c.check = still, watched
    try:
        yield
    finally:
        c.teleop, c.check = teleop, check


async def over_it(c, a, on_m, face):
    """How high (m) the forks stand over the platform by the camera; None: not told, and nothing waits longer for it than pg.PUT_LOOK_S. Told
    once its top and the floor beside it were seen in one picture: before that the floor alone has it as high as it was drawn, and a lower
    one leaves the pallet in the air (Codex 2026-12-29). ``a.on_seen``: its height as seen."""
    async def wait():
        await c.teleop(c.hold, live=True)

    on = getattr(a, "on_seen", None) or on_m
    try:
        g = await asyncio.wait_for(pg.ask(c, a, face, wait, on), pg.PUT_LOOK_S)
    except (TimeoutError, asyncio.TimeoutError, pg.NoLook) as why:
        g, a.unanswered = {}, getattr(a, "unanswered", 0) + 1
        c.put("put_look_none", why=str(why) or "late")
    a.on_seen = g.get("step_m") or getattr(a, "on_seen", None)
    c.put("put_look", on_m=on, over_m=g.get("over_m"), step_m=g.get("step_m"))
    return g.get("over_m") if a.on_seen else None


async def hang_free(c, a, on_m, face, floor):
    """The forks brought to where the blades hang free in the holes of the pallet standing on the platform, up or down, by the camera:
    how high over it (m), None where it does not tell. ``floor`` watches the current of the taps (``held``)."""
    over = None
    for _ in range(PUT_LOOKS):
        got = await over_it(c, a, on_m, face)
        if got is None:
            return over if over is not None and pg.OVER_GOES_M[0] <= over <= pg.OVER_GOES_M[1] else None
        over, floor.pressing = got, True
        try:
            if not await pg.trim(c, a, over, again=True):
                return over
        finally:
            floor.pressing = False
    return None


async def freed(c, a, on_m, face, up=False):
    """``hang_free`` after the lowering is over, the steering held and the current watched yet: None where the camera does not tell or
    they stood on it again (then a little up once more, by time). ``up``: a little up first."""
    from forklift_core.plant.real_vehicle import load_real_vehicle

    lift = load_real_vehicle(Path(a.repo) / "config/real/vehicle.yaml").lift
    floor = Floor(Path(a.runs_dir), pg.lift_table(a, top=True), 1 if lift is None else int(lift.value("duty_sign")), on_m, None)
    try:
        with held(c, floor):
            await c.neutral(LET_GO_S)
            if up and not floated(a):
                pg.note(a, floating=time.monotonic_ns())
                await pg.tap(c, a, "up", FLOAT_M)
            return await hang_free(c, a, on_m, face, floor)
    except Enough:
        floor.landed = False
        with held(c, floor):
            await c.neutral(LET_GO_S)
            await pg.tap(c, a, "up", FLOAT_M)
        return None
    finally:
        floor.close()


def floated(a):
    """Whether the program before this one brought the blades up off the platform already, or most of the way, and was cut then: not twice."""
    since = pg.noted(a).get("floating")
    if since is None:
        return False
    drove = pg.lift_drove(a, since, since + 3_000_000_000)
    drove = pg.drove_about(a, since, since + 3_000_000_000) if drove is None else drove
    return (drove or 0.0) > FLOAT_M / 2.0 / pg.lift_table(a, top=True).speed(1, loaded=False, volts=None)


up_yet = pg.forks_high


async def lower(c, st, a, on_m=None, face=None, high=None):
    """Down by drive time to the end of the lift's rail, where its motor is held; a press cut short is gone on with, as in the raise. One that
    does not say how it ended -- the current's record broken off, a trouble that passes -- is begun again from how high the forks are then,
    by the camera or else as counted: standing on something, the current rises again at once. Only forks held well over the end are the
    person's, and left as they are.

    ``on_m``: onto a platform of that height by the map. Not to the end: down until the blades hang free in the holes, the pallet standing,
    as they were to go into it -- by time to a little over that, then by the camera (``face``: where it is to look for the pallet) with
    short taps. Felt before that, it stands: nothing is pressed on, for that lifts the truck's front (2026-12-29). The camera not telling,
    down until it is felt; and if it is not felt at all, the pallet is down. True: the blades hang free by the camera. ``high``: gone on with
    from so high, a current having been up well over the platform."""
    from forklift_core.plant.real_vehicle import load_real_vehicle

    seen_up = False  # by the camera, over what counts as down: the current coming up is not the end then until the camera says so
    if pg.noted(a).get("broke"):
        with stilled(c):
            up = await up_yet(c, a, face) if on_m is None else None
        pg.note(a, broke=None, **({} if up is None else {"height_m": up}))
        if up is not None:
            say(f"  내리다가 끊긴 뒤 카메라로 포크가 {up * 100:.1f} cm")
            a.lift_cm, seen_up = up * 100.0, True
            if up <= pl.FORKS_UP_M:
                pg.note(a, down=True)
                return False
    t, again, high = pg.lift_table(a, top=True), high is not None, a.lift_cm / 100.0 if high is None else high
    volts, lift = (c.state.get("battery") or {}).get("v"), load_real_vehicle(Path(a.repo) / "config/real/vehicle.yaml").lift
    floor = Floor(Path(a.runs_dir), t, 1 if lift is None else int(lift.value("duty_sign")), high, volts)
    whole = t.lower_s(high, loaded=True, volts=volts)
    c.put("lower", height_m=high, press_s=whole, volts=volts, on_m=on_m)
    cut, over, gone, a.on_seen, a.unanswered = None, None, 0.0, None, 0
    end = moved = time.monotonic() + FIRST_ROW_S

    async def down(left):
        """``left`` s of driving down; the seconds of a press after which none more is made, else None."""
        nonlocal moved, gone
        moved = time.monotonic()
        while left > 0.02:
            one, since, shown = round(min(pg.PRESS_S, left), 2), time.monotonic_ns(), None
            c.press, floor.pressing = None, True
            try:
                await s.run_lift(c, st, "down", one)
            except s.NotBegun as why:
                shown = str(why)
                await c.neutral(0.5)
            finally:
                floor.pressing = False
            if shown is not None or c.press[2] < one - 0.1:
                drove, why = await pg.press_told(c, a, since, shown or c.cut, "down")
                floor.read()  # to the press's end
                c.put("press_cut", why=why, drove_s=drove, shown=shown or c.cut, stood=floor.stood)
                one = drove if drove is not None else 0.0 if c.press is None else c.press[2]
                if floor.stood or one <= 0.0 and time.monotonic() - moved > pg.STILL_S:
                    return one
                say(f"  승강이 잠깐 끊김({why}, {one:.2f} s 내려감) — 남은 만큼 이어 누릅니다")
            else:
                floor.read()
                if floor.stood and (on_m is not None or floor.short_m() > 0.0):  # held at the piece's end, and not at the rail's
                    return None
            if one > 0.0:
                moved = time.monotonic()
            left, gone = left - one, gone + max(0.0, one)
        return None

    try:
        with held(c, floor):
            while not floor.rows:  # no current told: the end would not be felt
                c.check()
                if time.monotonic() > end:
                    raise c.trouble("승강 전류 기록이 안 들어와 끝까지 내려온 것을 알 수 없음(콘솔 기록이 꺼졌는지, --runs-dir 이 맞는지) — 내리지 않았습니다")
                await c.teleop(c.hold, live=True)
                await asyncio.sleep(d.SEND_S)
            if on_m is None:
                cut = await down(whole)
            else:
                speed = t.speed(-1, loaded=True, volts=volts)
                cut = await down(pg.TAP_DEAD_S + max(0.0, (high - on_m - pg.OVER_M) * (1.0 - STILL_OVER) - STILL_OVER_M) / speed)
                for k in range(PIECES + 1):  # nearer by a piece where the camera does not see both yet
                    if cut is not None or floor.stood:
                        break
                    over = await hang_free(c, a, on_m, face, floor)
                    if over is not None or k == PIECES or a.unanswered >= UNANSWERED:
                        break
                    cut = await down(pg.TAP_DEAD_S + PIECE_M / speed)
                if over is None and cut is None and not floor.stood:
                    cut = await down(whole - gone)  # until it is felt
    except Enough:
        pass
    except BaseException:  # the count may be off by what the press was cut in: the camera first, next time
        floor.read()
        pg.note(a, broke=True)
        raise
    finally:
        floor.close()
        felt = floor.landed or on_m is not None and floor.stood
        early = on_m is not None and felt and not again and floor.held_m - on_m > EARLY_M
        # ``resting``: the blades on the platform yet, brought off it before the way out, by another program too
        pg.note(a, height_m=on_m + over if over is not None else floor.held_m + floor.untold_m, resting=on_m is not None and felt and over is None,
                down=floor.landed and floor.short_m() == 0.0 and not again if on_m is None else over is not None or felt and not early, left_s=None)
    c.put("lowered", landed=floor.landed, blind=floor.blind, height_m=floor.est.height_m, error_m=floor.est.error_m, uncertain=floor.est.uncertain,
          rows=floor.rows, top_ma=floor.top_ma, press=c.press, over_m=over)
    if over is not None:
        c.put("on_platform", felt=felt, off_m=None, over_m=over)
        say(f"플랫폼에 놓음 (포크는 면에서 {over * 1000:.0f} mm 떠 있음, 전류 최대 {floor.top_ma / 1000:.1f} A)", big=True)
        return True
    if early:  # the count may be as far off itself: the camera first, and pressed again only where it does not tell
        over = await freed(c, a, on_m, face)
        if over is None:
            say(f"  셈으로는 플랫폼보다 {(floor.held_m - on_m) * 100:.0f} cm 위에서 전류가 오름 — 한 번 더 내려 봅니다")
            return await lower(c, st, a, on_m, face, high=floor.held_m)
        pg.note(a, height_m=on_m + over, down=True, resting=False)
        c.put("on_platform", felt=True, off_m=None, over_m=over)
        say(f"플랫폼에 놓음 (포크는 면에서 {over * 1000:.0f} mm 떠 있음, 전류 최대 {floor.top_ma / 1000:.1f} A)", big=True)
        return True
    there = None if on_m is None else lowered_onto(felt=felt, driven=cut is None and not floor.blind,
                                                  counted_m=floor.held_m + floor.untold_m, platform_m=on_m, from_m=high)
    if there is not None:
        felt, off = there.felt, there.off_m
        c.put("on_platform", felt=felt, off_m=off, over_m=None)
        pg.note(a, down=True, resting=True)
        say("플랫폼에 닿음" if there.sure else f"  주의: 플랫폼 높이({on_m * 100:.0f} cm)보다 {abs(off) * 100:.0f} cm {'위' if off > 0.0 else '아래'}에서 닿음 — "
            "적은 높이나 자리가 다를 수 있습니다. 놓은 것으로 보고 이어 갑니다" if felt else "  주의: 끝까지 내렸는데 닿은 것을 못 느낌 — 놓은 것으로 보고 이어 갑니다", big=True)
        return False
    look = f"포크와 팔레트를 보고, 다 내려와 있으면 {OUT_AGAIN} 으로 빼고, 아직 떠 있으면 {DOWN_AGAIN} <지금 높이> 로 다시 내리세요"
    near = floor.short_m() <= slack_m(high)  # as near as the count is good for
    jammed = floor.stood and (floor.short_m() > 0.0 if cut is None else near)  # at the end of a piece, or of one cut short
    left = floor.short_m()
    if not floor.landed and (floor.blind or not jammed):
        with stilled(c):
            await c.neutral(LET_GO_S)
            up = await up_yet(c, a, face)
        c.put("not_told", left_m=left, camera_m=up, blind=floor.blind, cut_s=cut)
        why = ("누르는 동안 승강 전류 기록이 끊김" if floor.blind else f"내리기가 {cut:.2f} s 만에 끊김" if cut is not None else
               f"{whole:.1f} s 내렸지만 끝까지 내려온 전류가 안 보임(최대 {floor.top_ma / 1000:.1f} A, 기록 {floor.rows} 줄)")
        if up is None or up > pl.FORKS_UP_M:
            pg.note(a, down=False, **({} if up is None else {"height_m": up}))
            if cut is None and not floor.blind:  # all of the way driven, with nothing that broke it off: counted from too low, once
                was, a.still_up = getattr(a, "still_up", None), up
                if up is None or was is not None and was - up < STILL_UP_M:
                    raise End(f"{why} — {look}")
                say(f"  {why}, 카메라로는 약 {up * 100:.0f} cm — 거기서 이어 내립니다")
                a.lift_cm = up * 100.0
                return await lower(c, st, a, on_m, face)
            raise c.trouble(f"{why} — " + ("센" if up is None else "카메라로 본") + f" 높이 {(left if up is None else up) * 100:.0f} cm 에서 다시 내립니다")
        say(f"  {why}, 카메라로는 내려와 있음 — 다 내려온 것으로 보고 이어 갑니다")
        pg.note(a, down=True)
        return False
    if again or seen_up or near and (left > 0.0 or not floor.landed):  # the camera's word first
        with stilled(c):
            await c.neutral(LET_GO_S)
            up = await up_yet(c, a, face)
        c.put("near_the_end", left_m=left, camera_m=up, again=again, landed=floor.landed)
        # not told: held long enough to tell, it is the rail's end; pressed on from where the camera had them (``high``), only if they went down
        low = up <= pl.FORKS_UP_M if up is not None else floor.touch.runs and floor.held_m <= pl.FORKS_UP_M if again else cut is None
        if low:
            left = 0.0
            pg.note(a, down=True)
            say(f"  셈으로는 {floor.held_m * 100:.1f} cm 남았지만 승강 끝에서 전류가 올랐고, " + (
                "카메라로도 내려와 있음" if up is not None else "셈의 오차 안임") + " — 다 내려온 것으로 보고 이어 갑니다")
        elif up is None and not again:
            raise c.trouble(f"내리기가 {cut:.2f} s 만에 끊김 — 센 높이에서 다시 내립니다")
        elif not again:
            say(f"  카메라로는 아직 약 {up * 100:.0f} cm 위 — 한 번 더 내려 봅니다")
            pg.note(a, down=False)
            return await lower(c, st, a, None, face, high=up)
        else:
            left = up or high
            pg.note(a, down=False, height_m=left)
    if left > 0.0:
        raise End(f"맨 아래보다 약 {left * 100:.0f} cm 위에서 걸린 것 같음 — 밑에 무엇이 있는지, 팔레트가 바로 놓였는지 보세요. {look}")
    say(f"끝까지 내려옴 (세어 온 높이 {floor.held_m * 100:.1f} cm, 전류 {floor.top_ma / 1000:.1f} A)", big=True)
    return False


def inside(go, kept):
    """The truck from here on by the wheels' counts, off where it stands now: as pallet_go left it in the pallet (``kept``), or, where
    nothing says, in the pockets' middle, the forks as deep as they go."""
    go.see(go.c.q())
    go.pose = kept or (go.shape.insert - go.shape.axle_tip, 0.0, 0.0)
    go.room0 = go.shape.room(go.pose)


@contextlib.contextmanager
def stilled(c):
    """The steering on its command whatever is sent, as in ``held``."""
    teleop = c.teleop

    async def still(_, *, live, **f):
        await teleop(c.hold, live=True, **f)

    c.teleop = still
    try:
        yield
    finally:
        c.teleop = teleop


async def afloat(c, a, on_m, face=None):
    """The blades off the platform they stand on, not to drag it along: a little up by time, then where the camera has them hang free. The
    console takes a press up only once the one down was let go of."""
    over = await freed(c, a, on_m, face, up=True)
    pg.note(a, resting=False, floating=None, **({} if over is None else {"height_m": on_m + over}))


async def withdraw(c, go):
    """Straight back with the steering where it stands: out of the pallet as Go backs out, and on until a turn is clear of it."""
    sh = go.shape
    go.watch.least = go.room0  # what the pick left beside the blades; centred where nothing says
    say("포크를 곧게 뺍니다", big=True)
    boot = pg.boot(go.a)
    here = lambda: dict(pose=list(go.pose), counts=list(go.last), boot=boot, down=True, leaving=True)  # noqa: E731
    pg.note(go.a, **here())

    async def told():
        while True:  # should this program be killed on the way, or the power go: from here, not all the way once more
            await asyncio.sleep(0.5)
            pg.note(go.a, **here())

    telling = asyncio.create_task(told())
    try:
        x1 = -(CLEAR_TIP_M + sh.axle_tip)
        least = OUT_TIP_M if getattr(go.a, "aisle", None) else go.pa.STAND_TIP_M  # an aisle's other side is a wall
        await pg.look_behind(c)
        x1 = min(-(least + sh.axle_tip), go.pose[0] + go.room(min(0.0, x1 - go.pose[0])))  # a platform or anything else behind ends it sooner
        if not await go.back_out(watched=True, to=x1):  # it was all the way in, wherever a restart finds it
            raise End(f"{go.out_why} (포크 끝이 앞면 뒤 {max(0.0, -sh.tip(go.pose)) * 100:.0f} cm) — 사람이 봅니다")
        for _ in range(pg.JUMPS + 1):
            if go.pose[0] <= x1 + 0.02:
                break
            leg = pg.Leg(go, "돌 자리까지", max(0.0, go.pose[0] - x1), steer_at=go.hold_cmd)
            how = await go.roll(leg, go.hold_cmd, -1, lambda p, on: p[0] - on <= x1, speed=lambda p: pg.FREE_MPS)
            if how != "steer":
                break
            await pg.Leg(go, "조향", 0.0).aimed(go.hold_cmd)
        if go.pose[0] > x1 + 0.05:
            raise d.Again(f"포크는 다 빠졌지만 돌 자리까지 못 물러남({how}, 포크 끝이 앞면 앞 {sh.tip(go.pose) * 100:.0f} cm)")
        if go.on_m:
            await forks_home(c, go.a, pg.noted(go.a).get("height_m") or go.on_m)
    except BaseException:  # a STOP too: where it stands now and that the forks are down, for the next out
        pg.note(go.a, **here())
        raise
    finally:
        telling.cancel()
    left_behind(go, pose=None, down=True, out=True, backed=0, no_room=None, squeeze=None)  # kept, so that a round broken off right here does not do it again


def plan(a):
    what = {"there": "놓을 자리까지", "down": "내리기까지", "out": "내리고 빼기까지", "home": ""}[a.until]
    if a.kind == "home":
        return f"지도 ({a.at[0]:.2f}, {a.at[1]:.2f}) {a.at[2]:.0f}° 로 돌아가기", 0.0
    if a.kind != "put":
        return ("포크만 곧게 빼기" if a.kind == "out" else f"지금 자리에 {what}"), 0.0
    sh = shape(a)
    x, y, _ = standing(a.at, sh)
    return f"지도 ({x:.2f}, {y:.2f}) 로 싣고 가서 {what} (실은 외곽: 뒷바퀴 축에서 앞 {outline(sh)[0]:.2f} m)", 0.0


async def run(c, st, a):
    if a.until == "there":
        c.put("result", end="there", placed=None)
        return
    if a.kind == "home" and a.back_m <= 0.0:
        c.put("result", end="home")
        return
    a.wheelbase_m = float(st.map.wheelbase_m)
    d.BLIND_START_M = ir.BLIND_START
    go = pg.Go(c, st, a)
    c.put("run", name=plan(a)[0])
    if a.kind == "home":
        await back_more(c, go, a.back_m)
        raise d.Again(f"{a.back_m:.2f} m 물러남 — 여기서 길을 다시 찾습니다")
    say(f"{plan(a)[0]}. 팔레트 밑과 차 뒤 {BACK_M + REAR_M:.1f} m 를 비워 두세요. 카메라도 라이다도 낮은 물건을 못 봅니다")

    def moved():
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "put"}))

    moved()
    try:
        kept, m = pg.on_forks(a), pg.noted(a)
        if kept and m.get("leaving"):  # begun to come out of the pallet standing on the floor: the wheels tell how far
            kept = pg.since(a, c, go.pa, m) or kept
        if kept is None:
            say("집을 때의 옆 틈 기록이 없어 포크가 구멍 가운데 있다고 봅니다 — 빼는 동안 포크 옆을 더 가까이 보세요")
        inside(go, kept)
        go.hold_cmd = await go.straight()  # before the lowering: the truck may shift a little as the wheel turns
        if go.hold_cmd is None:
            raise End("조향 유격을 못 밀어 곧게 뺄 수 없음 — " + ("포크는 그대로 둡니다" if a.kind == "out" else "내리지 않았습니다"))
        put = m.get("put")
        if a.kind != "out":
            if put and not await onto(c, st, a, go, put):
                say("  주의: 플랫폼까지 얼마나 남았는지 기록이 없어 지금 자리의 바닥에 내려놓습니다", big=True)
                put = None
                pg.note(a, put=None)
            if put is None:
                await nearer(c, go)
            face = go.pa.to_face(go.pose, go.rear_x)
            free = await lower(c, st, a, None if put is None else put["on_m"], face)
            if put and not free:
                await afloat(c, a, put["on_m"], face)
        elif put and m.get("resting"):  # the program before this one ended before the blades were off the platform
            await afloat(c, a, put["on_m"], go.pa.to_face(go.pose, go.rear_x))
        if a.kind != "out":
            inside(go, kept)  # till now the pallet went along on the forks; on the floor (out) what the turning wheel shifted counts
        go.on_m = put["on_m"] if put else 0.0
        if a.until == "out":
            await withdraw(c, go)
    finally:
        moved()
    placed = getattr(a, "placed", None)
    c.put("result", end=a.until, placed=placed, pose=go.pose)
    if placed is not None:
        say(f"내려놓음. {place(a)} (다시 집을 때 --pallet). 라이다와 지도에는 안 보이니 다음 이동은 피해 가게 하세요")


def parsed(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("put", "down", "out", "home"))
    ap.add_argument("--at", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="put: the face's middle on the map (m), the forks' way (deg)")
    ap.add_argument("--pallet", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="home: where the pallet was put down, as put's --at, "
                    "gone round where the way out's own record does not say")
    ap.add_argument("--until", choices=("there", "down", "out"), default="out")
    ap.add_argument("--lift-cm", type=float, default=10.0, help="how high the forks are now, from the floor")
    ap.add_argument("--aisle", type=float, metavar="M", help="a narrow aisle: so far (m) from the pallet's face to what stands opposite. The truck "
                    "stands nearer the pallet, keeps nearer the walls and turns on the spot")
    pg.walls_args(ap)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rearm", action="store_true")
    ap.add_argument("--counted", action="store_true", help="somebody has been counted down to already: not again")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args(argv)
    if (a.kind in ("put", "home")) != (a.at is not None) or not all(map(math.isfinite, [*(a.at or ()), *(a.pallet or ())])):
        ap.error("put and home take --at X Y YAW, down and out none")
    if a.pallet and a.kind != "home":
        ap.error("--pallet goes with home")
    if a.kind == "home":
        if a.until != "out":
            ap.error("home has no --until")
        a.until = "home"
    if a.kind in ("put", "home") and a.rearm:
        ap.error("put and home never clear a STOP: clear it on the console first")
    if a.until == "there" and a.kind != "put" or a.until == "down" and a.kind == "out":
        ap.error(f"{a.kind} does not end at {a.until}")
    if not 2.0 <= a.lift_cm <= (26.0 if a.kind == "down" else 22.0):  # down: from the very top too
        ap.error("--lift-cm takes 2 to 22, down 2 to 26")
    pg.walls_checked(ap, a)
    return a


def main():
    a = parsed()
    d.plan, d.run, d.before, s.MAX_DEG = plan, run, {"put": goto, "home": go_home}.get(a.kind, ready), pg.Q_MAX_DEG
    d.arrived = lambda a: a.until == "there" or a.kind == "home" and a.back_m <= 0.0
    if a.counted:
        s.countdown = pg.warned
    own_cores.keep_off()
    a.setup = pl.setup(Path(a.repo))
    pg.in_aisle(a)
    in_aisle(a)
    a.looks.mkdir(parents=True, exist_ok=True)
    Path(a.log_dir).mkdir(parents=True, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_pallet_put_{os.getpid()}.jsonl"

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
