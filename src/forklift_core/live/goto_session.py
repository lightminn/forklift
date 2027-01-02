"""The teleop bridge's side of driving to a spot (docs/plans/2026-12-22-drive-to-spot.md D5, D6, D9).

The bridge holds no planner and drives nothing itself: its goto client (``tools/goto_drive.py``, a child process
started with a secret token) localizes, snaps the goal, plans and drives through the ordinary teleop path. This
session keeps what the page and the client tell each other, and decides the few things the bridge must:

- **who** -- only a message carrying the child's token is the client's (``goto_localize`` any time, ``goto_status``
  only while it holds the goto lease); the arbiter asks ``taker_ok`` before it grants the goto handover;
- **when the truck may be handed over** (``handoff_ok``): a goal the page set, the client localized inside the zone,
  its snap for that goal found a path, and a snap moved more than ``SNAP_CONFIRM_M`` pressed twice;
- **the watch**: the page that pressed [이동] sends ``goto_watch`` every 0.25 s; while the truck is handed over, 1 s
  without it, or that page's connection gone, makes the truck stand (``waiting``), the goal kept. Back within
  ``WATCH_AUTO_S`` it goes on by itself; later somebody presses [이어 가기] (a ``goto_watch`` with ``resume``, from any page
  that may control), so that a truck left alone does not start by surprise. Only ``GOAL_WAIT_S`` ends the goal;
- **the end**: a STOP ends the goal (the arbiter takes the goto lease away), the client's lease given back ends it;
- **where the truck is, from the operator** (``goto_place``, plan D8): a place shown on the map while the client has
  not found the truck, or the choice between the places its look fits; the client works it in and reports. While it
  names more than one place the truck is not handed over;
- **strict**: True while the goto client holds the lease -- the bridge's permit policy follows it (plan D6).
"""

from __future__ import annotations

import hmac
import math
from dataclasses import dataclass, field

from forklift_core.live import stop_why
from forklift_core.live.site_platforms import SIDES

WATCH_LOST_S = 1.0  # plan D5: the pressing page's goto_watch older than this stops the truck
WATCH_AUTO_S = 10.0  # the watch back within this: on by itself; later [이어 가기] (lead 2026-12-24)
GONE_S = 60.0  # the truck, handed over, stands this long for a client that has ended: another is there in some 10 s, the third try in 30
GOAL_WAIT_S = 1800.0  # a goal that waited this long for its page is over (no measured ground)
SNAP_CONFIRM_M = 0.5  # plan D4: a goal moved farther than this needs a second press
PATH_POINTS_MAX = 400  # the client's path in the state, at most this many points
CANDIDATES_MAX = 8
CHOICE_M, CHOICE_RAD = 0.3, math.radians(10.0)  # a choice names one of the places the client reported, this near
LOCALIZE_STATUSES = ("none", "accepted", "refused", "lost")
AVOID_MAX, OTHERS_MAX, AVOID_SIDE_M = 4, 12, 6.0  # boxes a goal may name to be planned round, and the longest side of one
PLATFORMS_MAX = 100  # site_platforms.MOST
OUTLINE_MAX = (2.0, 1.0, 1.0)  # m: the most a goal may say the loaded truck reaches: ahead, behind, to each side
BACK_MAX_M = 2.0
BESIDE_MAX_M = 3.0  # how far beside a place its walls are said to be at most (pallet_go.py's)
NARROW_MAX_M = 0.10  # what every goal keeps off the walls (goto_drive.py)
STATUS_PHASES = ("planning", "driving", "looking", "arrived", "failed", "stopped")
ENDS = ("arrived", "failed", "stopped")


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _pose(v, n=3):
    if isinstance(v, list) and len(v) == n and all(_finite(x) for x in v):
        return [float(x) for x in v]
    return None


def _boxes(v, most=AVOID_MAX) -> list | None:
    """goto_set's ``avoid``: [[x, y, yaw, length, width], ...] in the map frame; None when malformed."""
    if v is None:
        return []
    got = [_pose(b, 5) for b in v] if isinstance(v, list) and len(v) <= most else [None]
    return None if any(b is None or not (0.0 < b[3] <= AVOID_SIDE_M and 0.0 < b[4] <= AVOID_SIDE_M) for b in got) else got


def _platforms(v) -> list:
    """The platforms the client goes round: [[x, y, yaw, depth, width, surface], ...] in the map frame; one malformed is
    left out."""
    return [p for p in (_pose(b, 6) for b in v[:PLATFORMS_MAX]) if p is not None] if isinstance(v, list) else []


def _unseen(rows, sides) -> list:
    """The sides nobody saw of each of ``_platforms(rows)``, () where the client says none."""
    if not isinstance(rows, list):
        return []
    told = sides if isinstance(sides, list) and len(sides) == len(rows) else [[]] * len(rows)
    return [[k for k in s if k in SIDES] if isinstance(s, list) else []
            for b, s in zip(rows[:PLATFORMS_MAX], told, strict=False) if _pose(b, 6) is not None]


def _measured(rows, by) -> list:
    """Whether the camera put each of ``_platforms(rows)`` on the map, False where the client does not say."""
    if not isinstance(rows, list):
        return []
    told = by if isinstance(by, list) and len(by) == len(rows) else [False] * len(rows)
    return [m is True for b, m in zip(rows[:PLATFORMS_MAX], told, strict=False) if _pose(b, 6) is not None]


def _outline(v) -> list | None:
    """goto_set's ``outline``: [front, rear, half width] from the rear axle (m) of the truck with what it carries; None
    when malformed."""
    got = _pose(v, 3)
    return got if got is not None and all(0.0 < a <= b for a, b in zip(got, OUTLINE_MAX, strict=True)) else None


def _beside(v) -> list | None:
    """goto_set's ``beside``: [left, right] (m) from the goal's middle line to the walls; None when malformed."""
    got = _pose(v, 2)
    return got if got is not None and all(0.0 < d <= BESIDE_MAX_M for d in got) else None


def _look(v) -> dict | None:
    """The client's last standing look, for the page's words: ``status`` (the look's own), ``reason``, ``place_id`` (the
    shown place it was searched round, None: none), ``held_shown`` (it held there) and ``moved_m`` (from there);
    ``corrected_m``: how far the whole map put the truck from where it was drawn; ``kept``: why the place the wheels
    carried was kept where the scans alone did not say (``goto_drive.keep_place``); ``told``: taken on the operator's word;
    ``best``: none held for some looks, and where the scans fit best; ``asks``: at the shown place hardly any fits -- is it there all the same?"""
    if not isinstance(v, dict) or not isinstance(v.get("status"), str):
        return None
    text = {k: v[k] if isinstance(v.get(k), str) else None for k in ("reason", "place_id", "kept")}
    return {"status": v["status"], **text, "held_shown": v.get("held_shown") is True,
            "told": v.get("told") is True, **{k: _share_at(v.get(k)) for k in ("best", "asks")},
            **{k: float(v[k]) if _finite(v.get(k)) else None for k in ("moved_m", "corrected_m")}}


def _share_at(v) -> dict | None:
    """{pose, share}: a place, and how much of the look lies on the map's walls there."""
    pose = _pose(v.get("pose")) if isinstance(v, dict) else None
    return None if pose is None or not _finite(v.get("share")) else {"pose": pose, "share": float(v["share"])}


REFUSED_FIX = {"look_id": None, "status": "refused", "corr": None, "restarts": None, "driven_m": None,
               "stamp_s": None, "ambiguous": None}
FIX_STATS = ("points", "inlier_fraction", "median_residual_m", "min_information", "shift_m", "turn_rad",
             "path_since_accept_m", "spread_m", "spread_rad")


def _held(v):
    """What held the way and how a person moves the truck from it (``goto_drive.by_hand``); None: not said, or not readable."""
    if not isinstance(v, dict) or not all(_finite(v.get(k)) and abs(v[k]) < 10.0 for k in ("ahead_m", "left_m")):
        return None
    move, m = v.get("move"), v.get("move_m")
    if move not in ("back", "ahead") or not _finite(m) or not 0.0 < m < 2.0:
        move = m = None
    return {"known": v.get("known") is True, "ahead_m": float(v["ahead_m"]), "left_m": float(v["left_m"]), "move": move, "move_m": m}


def _fix(v) -> dict | None:
    """A goto_status ``fix`` (plan (a) 2.4): {look_id, status accepted|refused, corr [x, y, yaw], restarts, driven_m,
    stamp_s (the look's wheel state), ambiguous (it holds at another place of the map too) -- accepted only}; None when malformed. ``stats``, the match's own numbers, is
    kept for the record (the real truck's looks gather there; nothing decides on it). ``moving``: matched on the way."""
    if not isinstance(v, dict) or not (isinstance(v.get("look_id"), str) and 0 < len(v["look_id"]) <= 32):
        return None
    stats = v.get("stats")
    stats = {k: stats[k] for k in FIX_STATS if _finite(stats.get(k))} if isinstance(stats, dict) else {}
    if v.get("status") == "refused":
        return {**REFUSED_FIX, "look_id": v["look_id"], "stats": stats}
    corr, rs, dm = _pose(v.get("corr")), v.get("restarts"), v.get("driven_m")
    st = v.get("stamp_s")
    if (v.get("status") != "accepted" or corr is None or not _finite(dm) or not _finite(st)
            or not (rs is None or _finite(rs)) or not isinstance(v.get("ambiguous"), bool)):
        return None
    return {"look_id": v["look_id"], "status": "accepted", "corr": corr, "restarts": rs, "driven_m": float(dm),
            "stamp_s": float(st), "ambiguous": v["ambiguous"], "stats": stats,
            **({"moving": True} if v.get("moving") is True else {})}


@dataclass
class Goal:
    goal_id: str
    xy: list
    yaw: float | None  # None: a plain click (no heading asked)
    setter: str  # the client id of the page that pressed [이동]
    setter_conn: str | None = None  # ... and its connection: a new connection of that id is not the pressing page
    avoid: list = field(default_factory=list)  # boxes every plan of this goal goes round (a pallet the LiDAR passes over)
    others: list = field(default_factory=list)  # the other pallets on the floor, gone round too but where the truck stands and where it is to
    outline: list | None = None  # the truck's outline with what it carries (the planner's and the permit's); None: empty
    back_m: float = 0.0  # way straight back the goal's spot keeps free
    line_m: float = 0.0  # so far back on the goal's own line before any spot beside it (straight on from there afterwards)
    narrow: float = 0.0  # between walls (an aisle hardly longer than the truck, a trailer): the way keeps so far (m) off them and may
    # turn on the spot (goto_drive.py), the permit goes by the LiDAR's points (bridge_scan.py); 0: a goal as ever
    turns: bool = False  # the way may turn on the spot, and nothing else of ``narrow``'s: as far off things as ever, the permit's too
    beside: list | None = None  # how far the walls stand left and right of it: the map's say its heading (goto.along_walls)
    confirmed: bool = False
    confirmed_pose: list | None = None  # the snap pose the second press named (a new snap voids it)
    stops_at_set: int = 0
    watch_mono: float = 0.0  # its page last heard: the press itself, then its watches
    handed: bool = False  # the goto client took the lease for it
    given: bool = False  # its page let the truck go to the goto client: heard then, whenever it last watched
    lost_mono: float | None = None  # its page last heard before the wait (None: watched)
    lost_why: str | None = None
    watcher: str | None = None  # the client whose watch counts: the setter, or whoever pressed [이어 가기]
    watch_conn: str | None = None  # the connection its last watch came on
    press: bool = False  # unheard over WATCH_AUTO_S: [이어 가기] is asked for


class GotoSession:
    def __init__(self, *, map_id: str, zone, child_token: str, erased: int | None = 0,
                 area_id: str | None = None) -> None:
        self.map_id = str(map_id)
        self.zone = [float(v) for v in zone]
        # how many of the map's cells no path goes through as something was erased there; None: not known, and the zone
        # is the site record's
        self.erased = None if erased is None else int(erased)
        self.area_id = area_id  # the zone and those cells as the bridge read them (DriveMap.area_id): the client's too
        self.refused: str | None = None  # why the client with the token is not bound
        self._token = str(child_token)
        self.gone_mono: float | None = None  # since when the truck is handed over to a client that is not there
        self.child_gone: dict | None = None  # the console's (GotoChild): why the client ended last, how often, when again
        self.child: str | None = None  # the client id the token was last seen from
        self.child_conn: str | None = None  # ... and its connection (a new connection of that id must show the token)
        self.used_ids: set[str] = set()  # a goal id is used once (a confirm names the goal it confirms, Codex BC r1)
        self.localize: dict | None = None
        self.place: dict | None = None  # the operator's word on where the truck is, {place_id, pose, choose}, until answered
        self.snap: dict | None = None
        self.goal: Goal | None = None
        self.status: dict | None = None
        self.ended: dict | None = None  # the last goal's end (why), shown until the next goal
        self.fix: dict | None = None  # the goto client's newest look as a fix (plan (a) 2.4), its goal's only
        self.events: list[dict] = []
        # the bridge's: both wheel encoders measured (a DEGRADE session's MTs seen turning); the strict permit gives the
        # client no speed without them, so the truck is not handed over before (Codex BC r1 P1-5)
        self.wheels_ok = lambda: True

    # ------------------------------------------------------------------ who
    def _is_child(self, msg) -> bool:
        tok = msg.get("child_token")
        return isinstance(tok, str) and hmac.compare_digest(tok, self._token)

    def taker_ok(self, client_id: str, arbiter=None) -> bool:
        """The goto client: the token's client id on the connection the token was last shown from."""
        if self.child is None or client_id != self.child:
            return False
        return arbiter is None or arbiter.conns.get(client_id) == self.child_conn

    def handoff_ok(self, client_id: str | None = None, arbiter=None) -> bool:
        """The truck may be handed over: the goal's snap found a spot, the client stands localized in the zone, a moved
        snap was pressed twice. With the arbiter's view (at the release): released by the page that set the goal, on
        the connection it set it from, with no STOP since (Codex BC r1 P1-2, P2-10)."""
        loc = self.localize or {}
        return self._handoff_but_place(client_id, arbiter) and not self._place_open() and loc.get("in_zone") is True

    def place_open(self, client_id: str | None = None, arbiter=None) -> bool:
        """The handover fails for the truck's place alone: none now, more than one, or the operator's word on it not worked
        in yet. Whoever asked may wait for it and ask again (pallet_go.py)."""
        return self._handoff_but_place(client_id, arbiter) and self._place_open()

    def handover_refused(self, client_id: str, arbiter, now_mono: float) -> bool:
        """A refused handover, with the truck's place at that moment in the record; ``place_open``: for that alone."""
        loc, alone = self.localize or {}, self.place_open(client_id, arbiter)
        found = loc.get("candidates") or ([loc["pose"]] if loc.get("pose") is not None else [])
        self.events.append({"t": now_mono, "event": "handover_refused", "place_alone": alone, "status": loc.get("status"),
                            "in_zone": loc.get("in_zone"), "places": len(found), "at": found,
                            "word_waiting": self.place is not None, "wheels_ok": bool(self.wheels_ok()),
                            "look": (loc.get("look") or {}).get("status")})
        return alone

    def _place_open(self) -> bool:
        # the look fits more than one place, or the operator's word on it is not worked in yet (D8)
        return (self.localize or {}).get("status") != "accepted" or self.undecided() or self.place is not None

    def _handoff_but_place(self, client_id, arbiter) -> bool:
        g, s = self.goal, self.snap
        if g is None or s is None or s.get("goal_id") != g.goal_id or s.get("pose") is None or not self.wheels_ok():
            return False
        if client_id is not None and client_id != g.setter:
            return False
        if arbiter is not None and (arbiter.stops != g.stops_at_set or arbiter.conns.get(g.setter) != g.setter_conn):
            return False
        if arbiter is not None and not self.child_here(arbiter):
            return False  # the goto client gone: nobody would take the truck (Codex BC r2 P1-9)
        return bool((g.confirmed and g.confirmed_pose == s["pose"]) or not s.get("confirm"))

    def undecided(self) -> bool:
        return bool((self.localize or {}).get("candidates"))

    def place_now(self) -> tuple | None:
        """Where the client knows the truck to stand, for the next console's start; None while it does not."""
        loc = self.localize or {}
        if loc.get("status") != "accepted" or self.undecided() or self.disputed() or self.place is not None:
            return None
        return loc.get("pose")

    def disputed(self) -> bool:
        """The client found the truck away from where the operator showed it: their word is taken again."""
        loc = self.localize or {}
        look = loc.get("look") or {}
        return (loc.get("status") == "accepted" and look.get("status") == "accepted"
                and look.get("place_id") is not None and not look["held_shown"])

    def child_here(self, arbiter) -> bool:
        return (self.child is not None and self.child in arbiter.clients
                and arbiter.conns.get(self.child) == self.child_conn)

    # ------------------------------------------------------------------ requests
    def request(self, kind: str, msg: dict, now_mono: float, client_id: str, arbiter) -> tuple:
        if kind == "goto_set":
            return self._set(msg, now_mono, client_id, arbiter)
        if kind == "goto_place":
            return self._place(msg, now_mono, arbiter)
        if not self._is_child(msg):
            return "not_goto_client", {}
        if kind == "goto_localize":
            if msg.get("map_id") != self.map_id:
                self.refused = "wrong_map"
                return "wrong_map", {}  # a client of another map (plan D5: bound to the bridge's map_id)
            if msg.get("area_id") != self.area_id:
                self.refused = "wrong_area"  # its plan and the bridge's permit would go by different areas
                return "wrong_area", {}
            conn = arbiter.conns.get(client_id)
            if (self.child, self.child_conn) != (client_id, conn) and arbiter.lease_handoff == "goto":
                return "goto_busy", {}  # another connection drives under the token: no rebinding mid-drive
            self.child, self.child_conn, self.refused = client_id, conn, None
            return self._localize(msg)
        # goto_status: the goto lease's holder only
        if not (arbiter.lease is not None and arbiter.lease.client_id == client_id and arbiter.lease_handoff == "goto"):
            return "no_goto_lease", {}
        return self._status(msg)

    def _set(self, msg, now_mono, client_id, arbiter):
        gid, xy, yaw = msg.get("goal_id"), _pose(msg.get("goal"), 2), msg.get("yaw")
        if not (isinstance(gid, str) and 0 < len(gid) <= 64) or xy is None or not (yaw is None or _finite(yaw)):
            return "invalid", {}
        if arbiter.lease_handoff == "goto" or arbiter.handoff == "goto":
            return "goto_running", {}  # the truck is (being) handed over: a new goal after it stops
        conn = arbiter.conns.get(client_id)
        if msg.get("confirm") is True:
            # the second press on a moved goal (plan D4): of the goal and the snap the page showed (Codex BC r1 P1-3)
            g, sn = self.goal, self.snap
            shown = _pose(msg.get("snap_pose"))
            if g is not None and (client_id != g.setter or conn != g.setter_conn):
                return "not_goal_setter", {}  # only the page that set the goal confirms it (Codex BC r2 P1-2)
            if g is None or g.goal_id != gid or sn is None or sn.get("goal_id") != gid or sn.get("pose") is None \
                    or shown is None or max(abs(a - b) for a, b in zip(shown, sn["pose"], strict=True)) > 1e-6:
                return "stale_snap", {}
            g.confirmed, g.confirmed_pose, g.watch_mono, g.watch_conn = True, list(sn["pose"]), now_mono, conn
            return None, {"goto": self.view()}
        avoid, others = _boxes(msg.get("avoid")), _boxes(msg.get("others"), OTHERS_MAX)
        outline, back = msg.get("outline"), msg.get("back_m", 0.0)
        line, narrow = msg.get("line_m", 0.0), msg.get("narrow", 0.0)
        walls, turns = msg.get("beside"), msg.get("turns", False)
        if avoid is None or others is None or not isinstance(turns, bool) or (outline is not None and _outline(outline) is None) or (walls is not None and _beside(walls) is None) or not all(
                _finite(v) and 0.0 <= v <= most for v, most in ((back, BACK_MAX_M), (line, BACK_MAX_M), (narrow, NARROW_MAX_M))):
            return "invalid", {}
        if gid in self.used_ids:
            return "goal_id_used", {}
        if self.undecided():
            return "place_undecided", {}
        if self.place is not None:
            return "place_pending", {}
        self.used_ids.add(gid)
        self.goal = Goal(gid, xy, None if yaw is None else float(yaw), client_id, setter_conn=conn, avoid=avoid, others=others,
                         outline=None if outline is None else _outline(outline), back_m=float(back), line_m=float(line),
                         narrow=float(narrow), turns=turns, beside=None if walls is None else _beside(walls), stops_at_set=arbiter.stops, watch_mono=now_mono,
                         watch_conn=conn)
        self.snap, self.status, self.ended, self.fix = None, None, None, None
        self.events.append({"t": now_mono, "event": "goal", "goal_id": gid, "goal": xy, "yaw": yaw, "avoid": avoid, "others": others,
                            "outline": self.goal.outline, "back_m": self.goal.back_m, "line_m": self.goal.line_m, "narrow": self.goal.narrow,
                            "turns": turns,
                            "beside": self.goal.beside})
        return None, {"goto": self.view()}

    def _place(self, msg, now_mono, arbiter):
        """The operator shows where the truck stands: a place of their own while the client has not found it (or found
        it elsewhere than they showed, or none of the places it named is right: ``denies`` -- it is not where the
        client says now), or -- ``choose`` -- one of those places."""
        pid, pose = msg.get("place_id"), _pose(msg.get("pose"))
        if not (isinstance(pid, str) and 0 < len(pid) <= 64) or pid in self.used_ids or pose is None:
            return "invalid", {}
        if arbiter.lease_handoff == "goto" or arbiter.handoff == "goto":
            return "goto_running", {}
        if not self.child_here(arbiter):
            return "no_goto_client", {}
        loc, choose = self.localize or {}, msg.get("choose") is True
        if choose and not any(math.hypot(pose[0] - c[0], pose[1] - c[1]) <= CHOICE_M
                              and abs(math.remainder(pose[2] - c[2], 2 * math.pi)) <= CHOICE_RAD
                              for c in loc.get("candidates") or ()):
            return "stale_place", {}
        known = loc.get("status") == "accepted"
        if not choose and known and not self.undecided() and not self.disputed():
            return "place_known", {}
        self.used_ids.add(pid)
        self.place = {"place_id": pid, "pose": pose, "choose": choose, "denies": known and not choose,
                      **({"sure": True} if msg.get("sure") is True and not choose else {})}  # asked, and there all the same
        if self.goal is not None:
            # asked for from where the truck was thought to be: [이동] again, so no press on the map starts the truck
            self._end(now_mono, arbiter, "stopped", "place_changed")
        self.events.append({"t": now_mono, "event": "place", **self.place})
        return None, {"goto": self.view()}

    def _localize(self, msg):
        st = msg.get("status")
        if st not in LOCALIZE_STATUSES:
            return "invalid", {}
        self.localize = {"status": st, "pose": _pose(msg.get("pose")), "in_zone": msg.get("in_zone") is True,
                         "reason": msg.get("reason") if isinstance(msg.get("reason"), str) else None,
                         "seed": msg.get("seed") if isinstance(msg.get("seed"), str) else None,
                         "wheel": _pose(msg.get("wheel"), 4),  # x, y, yaw, restarts of the wheels' odometry the pose was told at
                         "behind": _pose(msg.get("behind"), 6),  # how far straight back is free by the lidar and by the map, ``wheel``'s four then
                         "look": _look(msg.get("look")), "candidates": self._candidates(st, msg.get("candidates")),
                         "platforms": _platforms(msg.get("platforms")),
                         "platforms_unseen": _unseen(msg.get("platforms"), msg.get("platforms_unseen")),
                         "platforms_measured": _measured(msg.get("platforms"), msg.get("platforms_measured"))}
        if self.place is not None and st == "accepted" and msg.get("taken") == self.place["place_id"]:
            self.place = None  # answered: the client worked it in and knows where the truck is
        snap = msg.get("snap")
        if isinstance(snap, dict) and self.goal is not None and snap.get("goal_id") == self.goal.goal_id:
            moved = snap.get("moved_m")
            self.snap = {"goal_id": self.goal.goal_id, "pose": _pose(snap.get("pose")),
                         "moved_m": float(moved) if _finite(moved) else None,
                         "reason": snap.get("reason") if isinstance(snap.get("reason"), str) else None,
                         "confirm": bool(_finite(moved) and float(moved) > SNAP_CONFIRM_M),
                         "path": self._path(snap.get("path")),
                         # the way's length, and what it would be with no heading asked (a dragged one only); how far the walls turned it
                         **{k: float(snap[k]) if _finite(snap.get(k)) else None for k in ("length_m", "free_m", "squared_deg")}}
            if self.goal.confirmed and self.goal.confirmed_pose != self.snap["pose"]:
                self.goal.confirmed, self.goal.confirmed_pose = False, None  # another spot: press again (r2 P1-2)
        return None, {}

    @staticmethod
    def _candidates(status, v) -> list:
        """The places an accepted look fits, the client's own first; [] unless there are two at least."""
        if status != "accepted" or not isinstance(v, list):
            return []
        out = [p for p in (_pose(p) for p in v[:CANDIDATES_MAX]) if p is not None]
        return out if len(out) > 1 else []

    @staticmethod
    def _path(v):
        if not isinstance(v, list):
            return None
        pts = [p for p in (_pose(p, 2) for p in v[:PATH_POINTS_MAX]) if p is not None]
        return pts or None

    def _status(self, msg):
        phase = msg.get("phase")
        if phase not in STATUS_PHASES or self.goal is None or msg.get("goal_id") != self.goal.goal_id:
            return "invalid", {}
        rem = msg.get("remaining_m")
        # the goal it is of, kept (the page draws the driving pose only for its goal; Codex E r3 P1-2)
        self.status = {"goal_id": self.goal.goal_id, "phase": phase,
                       "remaining_m": float(rem) if _finite(rem) else None,
                       "reason": msg.get("reason") if isinstance(msg.get("reason"), str) else None,
                       "path": self._path(msg.get("path")), "pose": _pose(msg.get("pose")),
                       "error_m": float(msg["error_m"]) if _finite(msg.get("error_m")) else None,
                       "warning": msg.get("warning") if isinstance(msg.get("warning"), str) else None,
                       "waited_s": float(msg["waited_s"]) if _finite(msg.get("waited_s")) else None,  # what the warning waits for, so long
                       "behind_m": float(msg["behind_m"]) if _finite(msg.get("behind_m")) else None,  # way_blocked: so far straight back nothing is seen
                       "held": _held(msg.get("held"))}
        if "fix" in msg:
            fx = _fix(msg.get("fix"))
            if fx is None:
                # a fix the bridge cannot read leaves the fallback's FREE off, as a refused look (plan (a) 3)
                self.fix = {**REFUSED_FIX, "goal_id": self.goal.goal_id}
                return "invalid", {}
            self.fix = {**fx, "goal_id": self.goal.goal_id}
        return None, {}

    def watch(self, client_id: str, msg: dict, now_mono: float, conn: str | None = None) -> None:
        g = self.goal
        if g is None or msg.get("goal_id") != g.goal_id:
            return
        since = g.lost_mono if g.lost_mono is not None else g.watch_mono if g.handed else None
        if since is not None and now_mono - since > WATCH_AUTO_S and not g.press:
            # judged as it comes, not at the last step before it (Codex 2026-12-24): back too late to start by itself
            g.lost_mono, g.lost_why, g.press = since, g.lost_why or "goto_watch_lost", True
        if msg.get("resume") is True and g.press:
            # [이어 가기]: whoever pressed it watches the truck from now on
            self.events.append({"t": now_mono, "event": "resume_pressed", "goal_id": g.goal_id, "by": client_id,
                                "lost_s": round(now_mono - g.lost_mono, 2)})
            g.watcher, g.watch_mono, g.watch_conn, g.press = client_id, now_mono, conn, False
        elif client_id == (g.watcher or g.setter):
            g.watch_mono, g.watch_conn = now_mono, conn

    def waits(self) -> str | None:
        """Why the truck stands for want of a watching page; the goto client asks for no ``arm`` meanwhile."""
        return None if self.goal is None else self.goal.lost_why

    def _watched(self, g: Goal, now_mono: float, arbiter) -> str | None:
        """None while its page watches; else what is missing. The same page on a new connection (a reload, the network
        back) counts from its first watch there."""
        who = g.watcher or g.setter
        if who not in arbiter.clients:
            return "goto_page_gone"
        heard = now_mono - g.watch_mono <= WATCH_LOST_S and g.watch_conn == arbiter.conns.get(who)
        return None if heard else "goto_watch_lost"

    # ------------------------------------------------------------------ every cycle
    def step(self, now_mono: float, arbiter) -> str | None:
        """The watch and the end. Returns the reason the bridge must STOP for, if any (the caller stops); ``waits``
        says whether the truck is to stand meanwhile."""
        g = self.goal
        if g is None:
            return None
        if arbiter.lease_handoff == "goto" and arbiter.lease is not None and arbiter.lease.client_id == self.child:
            g.handed = True
        if arbiter.stops != g.stops_at_set:
            self._end(now_mono, arbiter, "stopped", arbiter.stopped_for)
            return None
        if g.handed and arbiter.lease is None and arbiter.handoff is None and arbiter.lease_lost in (
                (self.child, "lease_expired"), (self.child, "disconnected")):
            if (self.status or {}).get("phase") in ENDS:
                arbiter.reserved = None  # it had only the lease to give back
            else:  # held up for a moment: the truck stands, disarmed, and is handed to it again for the same goal
                arbiter.handoff, arbiter.reserved = "goto", None  # by one started again (GotoChild) too, another client id
                self.events.append({"t": now_mono, "event": "client_late", "goal_id": g.goal_id})
        live = arbiter.handoff == "goto" or arbiter.lease_handoff == "goto"
        if arbiter.handoff != "goto" or self.child_here(arbiter):
            self.gone_mono = None
        elif self.gone_mono is None:
            self.gone_mono = now_mono
        if self.gone_mono is not None and now_mono - self.gone_mono >= GONE_S:
            # handed over to a client that is gone: the truck stands, disarmed, until the console has started another; none came
            # in ``GONE_S``: the handover ends (the STOP clears it, Codex BC r2 P1-9)
            self.gone_mono = None
            self._end(now_mono, arbiter, "stopped", "goto_client_gone")
            return "goto_client_gone"
        if g.handed and not live:
            # the client gave the truck back (arrived, failed, or asked the operator to move it)
            st = self.status or {}
            self._end(now_mono, arbiter, st.get("phase") or "returned", st.get("reason"))
            return None
        if live and not g.given:  # a way looked for over 10 s and it began waiting for [이어 가기] (HIL 2026-12-27)
            g.given, g.watch_mono = True, max(g.watch_mono, now_mono)
        if live:
            why = self._watched(g, now_mono, arbiter)
            if why is not None:
                if g.lost_mono is None:
                    g.lost_mono = g.watch_mono  # from the last time it was heard
                    self.events.append({"t": now_mono, "event": "watch_lost", "goal_id": g.goal_id, "reason": why})
                g.lost_why = why
                g.press = g.press or now_mono - g.lost_mono > WATCH_AUTO_S
            elif g.lost_mono is not None and not g.press:
                self.events.append({"t": now_mono, "event": "watch_back", "goal_id": g.goal_id,
                                    "lost_s": round(now_mono - g.lost_mono, 2)})
                g.lost_mono = g.lost_why = None
            if g.lost_mono is not None and now_mono - g.lost_mono > GOAL_WAIT_S:
                self._end(now_mono, arbiter, "stopped", "goto_time_over")
                return "goto_time_over"
        return None

    def _end(self, now_mono, arbiter, how, why) -> None:
        g = self.goal
        words = None if how != "stopped" or not why else stop_why.stop_text(why)
        self.ended = {"goal_id": g.goal_id, "end": how, "reason": why, "why": None if words == why else words,
                      "error_m": (self.status or {}).get("error_m"),
                      # whoever goes on from here takes the lease on this generation, not on one read later (pallet_go.py)
                      "control_gen": arbiter.control_gen,
                      "warning": (self.status or {}).get("warning"),  # "short": arrived inside the promise, held short
                      "held": (self.status or {}).get("held")}
        self.events.append({"t": now_mono, "event": "goal_end", **self.ended})
        self.goal, self.snap = None, None

    def strict(self, arbiter) -> bool:
        """Plan D6: the strict permit while the goto client holds the lease; the operator's own stays advisory."""
        return arbiter.lease_handoff == "goto"

    def outline(self) -> list | None:
        """The goal's outline of the loaded truck, for the strict permit (None: the empty truck's)."""
        return None if self.goal is None else self.goal.outline

    def narrow(self) -> float:
        """How closely the truck passes the walls the goal lies between, m; 0: an ordinary goal."""
        return 0.0 if self.goal is None else self.goal.narrow

    def spot(self) -> list | None:
        """Where the goto client says the truck will stand at the goal, (x, y, yaw) of the rear axle on the map."""
        return None if self.goal is None or self.snap is None else self.snap.get("pose")

    def view(self, arbiter=None) -> dict:
        """The state's goto card. With the arbiter: the client counts only while connected on its bound connection
        (a client gone before the handover is not ready, Codex BC r3 P1-1)."""
        g = self.goal
        child = self.child is not None if arbiter is None else self.child_here(arbiter)
        return {"map_id": self.map_id, "zone": self.zone, "erased": self.erased, "child": child,
                "child_gone": None if child else self.child_gone,
                "refused": self.refused,
                "localize": self.localize, "place": self.place, "snap": self.snap, "status": self.status, "ended": self.ended,
                "goal": None if g is None else {"goal_id": g.goal_id, "goal": g.xy, "yaw": g.yaw, "avoid": g.avoid, "others": g.others,
                                                 "outline": g.outline, "back_m": g.back_m, "line_m": g.line_m, "narrow": g.narrow, "turns": g.turns, "beside": g.beside,
                                                 "confirmed": g.confirmed, "handed": g.handed, "setter": g.setter,
                                                 "watcher": g.watcher or g.setter,
                                                 "waiting": None if g.lost_why is None
                                                 else {"why": g.lost_why, "press": g.press}},
                "wheels_ok": bool(self.wheels_ok()),
                "ready": child and self.localize is not None and self.localize.get("status") == "accepted"
                and self.localize.get("in_zone") is True and bool(self.wheels_ok()) and not self.undecided()
                and self.place is None,
                # handed over already and the client late: it takes the truck again whatever connection its page is on by now
                "handoff_ok": self.handoff_ok(None, arbiter) or bool(g and g.handed and arbiter is not None and arbiter.handoff == "goto")}
