"""The teleop bridge's side of driving to a spot (docs/plans/2026-12-22-drive-to-spot.md D5, D6, D9).

The bridge holds no planner and drives nothing itself: its goto client (``tools/goto_drive.py``, a child process
started with a secret token) localizes, snaps the goal, plans and drives through the ordinary teleop path. This
session keeps what the page and the client tell each other, and decides the few things the bridge must:

- **who** -- only a message carrying the child's token is the client's (``goto_localize`` any time, ``goto_status``
  only while it holds the goto lease); the arbiter asks ``taker_ok`` before it grants the goto handover;
- **when the truck may be handed over** (``handoff_ok``): a goal the page set, the client localized inside the zone,
  its snap for that goal found a path, and a snap moved more than ``SNAP_CONFIRM_M`` pressed twice;
- **the watch**: the page that pressed [이동] sends ``goto_watch`` every 0.25 s; while the truck is handed over (or
  about to be), 1 s without it, or that page's connection gone, is a STOP;
- **the end**: a STOP ends the goal (the arbiter takes the goto lease away), the client's lease given back ends it;
- **strict**: True while the goto client holds the lease -- the bridge's permit policy follows it (plan D6).
"""

from __future__ import annotations

import hmac
import math
from dataclasses import dataclass

WATCH_LOST_S = 1.0  # plan D5: the pressing page's goto_watch older than this stops the truck
SNAP_CONFIRM_M = 0.5  # plan D4: a goal moved farther than this needs a second press
PATH_POINTS_MAX = 400  # the client's path in the state, at most this many points
LOCALIZE_STATUSES = ("none", "accepted", "refused", "lost")
STATUS_PHASES = ("planning", "driving", "looking", "arrived", "failed", "stopped")


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _pose(v, n=3):
    if isinstance(v, list) and len(v) == n and all(_finite(x) for x in v):
        return [float(x) for x in v]
    return None


@dataclass
class Goal:
    goal_id: str
    xy: list
    yaw: float | None  # None: a plain click (no heading asked)
    setter: str  # the client id of the page that pressed [이동]
    confirmed: bool = False
    stops_at_set: int = 0
    watch_mono: float | None = None
    handed: bool = False  # the goto client took the lease for it


class GotoSession:
    def __init__(self, *, map_id: str, zone, child_token: str) -> None:
        self.map_id = str(map_id)
        self.zone = [float(v) for v in zone]
        self._token = str(child_token)
        self.child: str | None = None  # the client id the token was last seen from
        self.localize: dict | None = None
        self.snap: dict | None = None
        self.goal: Goal | None = None
        self.status: dict | None = None
        self.ended: dict | None = None  # the last goal's end (why), shown until the next goal
        self.events: list[dict] = []

    # ------------------------------------------------------------------ who
    def _is_child(self, msg) -> bool:
        tok = msg.get("child_token")
        return isinstance(tok, str) and hmac.compare_digest(tok, self._token)

    def taker_ok(self, client_id: str) -> bool:
        return self.child is not None and client_id == self.child

    def handoff_ok(self) -> bool:
        g, s, loc = self.goal, self.snap, self.localize
        if g is None or s is None or loc is None or s.get("goal_id") != g.goal_id or s.get("pose") is None:
            return False
        if loc.get("status") != "accepted" or loc.get("in_zone") is not True:
            return False
        return bool(g.confirmed or not s.get("confirm"))

    # ------------------------------------------------------------------ requests
    def request(self, kind: str, msg: dict, now_mono: float, client_id: str, arbiter) -> tuple:
        if kind == "goto_set":
            return self._set(msg, now_mono, client_id, arbiter)
        if not self._is_child(msg):
            return "not_goto_client", {}
        if kind == "goto_localize":
            if self.child != client_id and arbiter.lease_handoff == "goto":
                return "goto_busy", {}  # another connection drives under the token: no rebinding mid-drive
            self.child = client_id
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
        if self.goal is not None and self.goal.goal_id == gid and msg.get("confirm") is True:
            self.goal.confirmed = True  # the second press on a moved goal (plan D4)
            self.goal.setter, self.goal.watch_mono = client_id, now_mono
            return None, {"goto": self.view()}
        self.goal = Goal(gid, xy, None if yaw is None else float(yaw), client_id, stops_at_set=arbiter.stops,
                         watch_mono=now_mono)
        self.snap, self.status, self.ended = None, None, None
        self.events.append({"t": now_mono, "event": "goal", "goal_id": gid, "goal": xy, "yaw": yaw})
        return None, {"goto": self.view()}

    def _localize(self, msg):
        st = msg.get("status")
        if st not in LOCALIZE_STATUSES:
            return "invalid", {}
        self.localize = {"status": st, "pose": _pose(msg.get("pose")), "in_zone": msg.get("in_zone") is True,
                         "reason": msg.get("reason") if isinstance(msg.get("reason"), str) else None,
                         "seed": msg.get("seed") if isinstance(msg.get("seed"), str) else None}
        snap = msg.get("snap")
        if isinstance(snap, dict) and self.goal is not None and snap.get("goal_id") == self.goal.goal_id:
            moved = snap.get("moved_m")
            self.snap = {"goal_id": self.goal.goal_id, "pose": _pose(snap.get("pose")),
                         "moved_m": float(moved) if _finite(moved) else None,
                         "reason": snap.get("reason") if isinstance(snap.get("reason"), str) else None,
                         "confirm": bool(_finite(moved) and float(moved) > SNAP_CONFIRM_M),
                         "path": self._path(snap.get("path"))}
        return None, {}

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
        self.status = {"phase": phase, "remaining_m": float(rem) if _finite(rem) else None,
                       "reason": msg.get("reason") if isinstance(msg.get("reason"), str) else None,
                       "path": self._path(msg.get("path")), "pose": _pose(msg.get("pose")),
                       "error_m": float(msg["error_m"]) if _finite(msg.get("error_m")) else None,
                       "warning": msg.get("warning") if isinstance(msg.get("warning"), str) else None}
        return None, {}

    def watch(self, client_id: str, msg: dict, now_mono: float) -> None:
        g = self.goal
        if g is not None and client_id == g.setter and msg.get("goal_id") == g.goal_id:
            g.watch_mono = now_mono

    # ------------------------------------------------------------------ every cycle
    def step(self, now_mono: float, arbiter) -> str | None:
        """The watch and the end. Returns the reason the bridge must STOP for, if any (the caller stops)."""
        g = self.goal
        if g is None:
            return None
        if arbiter.lease_handoff == "goto" and arbiter.lease is not None and arbiter.lease.client_id == self.child:
            g.handed = True
        if arbiter.stops != g.stops_at_set:
            self._end(now_mono, "stopped", arbiter.stopped_for)
            return None
        live = arbiter.handoff == "goto" or arbiter.lease_handoff == "goto"
        if g.handed and not live:
            # the client gave the truck back (arrived, failed, or asked the operator to move it)
            st = self.status or {}
            self._end(now_mono, st.get("phase") or "returned", st.get("reason"))
            return None
        if live:
            gone = g.setter not in arbiter.clients
            if gone or g.watch_mono is None or now_mono - g.watch_mono > WATCH_LOST_S:
                why = "goto_page_gone" if gone else "goto_watch_lost"
                self._end(now_mono, "stopped", why)
                return why
        return None

    def _end(self, now_mono, how, why) -> None:
        g = self.goal
        self.ended = {"goal_id": g.goal_id, "end": how, "reason": why,
                      "error_m": (self.status or {}).get("error_m")}
        self.events.append({"t": now_mono, "event": "goal_end", **self.ended})
        self.goal, self.snap = None, None

    def strict(self, arbiter) -> bool:
        """Plan D6: the strict permit while the goto client holds the lease; the operator's own stays advisory."""
        return arbiter.lease_handoff == "goto"

    def view(self) -> dict:
        g = self.goal
        return {"map_id": self.map_id, "zone": self.zone, "child": self.child is not None,
                "localize": self.localize, "snap": self.snap, "status": self.status, "ended": self.ended,
                "goal": None if g is None else {"goal_id": g.goal_id, "goal": g.xy, "yaw": g.yaw,
                                                 "confirmed": g.confirmed, "handed": g.handed},
                "ready": self.localize is not None and self.localize.get("status") == "accepted"
                and self.localize.get("in_zone") is True,
                "handoff_ok": self.handoff_ok()}
