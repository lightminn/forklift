"""The arbiter's link to a live run (M-c plan C2): the channels between the console server's thread and the runner's
control thread, and the cycle the runner calls. Isaac-free and ROS-free.

Channels (one lock): a STOP channel that never drops (one entry per connection and request id), an ordered
channel for connections, disconnections and reliable requests (bounded: a full channel answers ``busy`` at once,
not stored -- the request was not taken), and latest-value slots for ``teleop``, ``echo``, ``input_state`` and ``goto_watch`` (one
per connection and kind, contract section 1). The arbiter only ever runs on the control thread.
"""

from __future__ import annotations

import threading
from collections import OrderedDict, deque
from typing import Callable

from forklift_core.safety.validate import problem

LATEST = ("teleop", "echo", "input_state", "goto_watch")  # goto_watch: drive-to-spot plan D5, the page's keep-alive


def takes_away(msg: dict) -> bool:
    """A teleop request that takes motion away whatever the truck does (a disarm, a lease release, a mode change to
    PAUSED): no reading decides it -- held back behind a parts request, it holds the motion at once
    (Link.motion_held). The session's end is refused while moving, so it is not one (round 8 P1-3)."""
    t = msg.get("t")
    return t in ("disarm", "lease_release") or (t == "mode_request" and msg.get("to") == "PAUSED")


class Channels:
    def __init__(self, capacity: int = 256, notify: Callable[[], None] | None = None) -> None:
        self.capacity = capacity
        self._lock = threading.Lock()
        self._stops: OrderedDict = OrderedDict()
        self._conns: deque = deque()  # connections and disconnections: never refused, taken before the STOPs
        self._ordered: deque = deque()
        self._latest: dict = {}
        self._out: deque = deque()
        self.notify = notify  # called (any thread) when something is put out; the server wakes its loop
        # persistent console plan D7: the request tokens, one per connection, never reused -- from a random start, so
        # two runs (a restart, a new epoch) do not number theirs alike (Codex 4c review P2-2)
        import secrets

        self._next_token = secrets.randbits(40)

    # --- the server thread ------------------------------------------------------------------------------------------
    def issue_token(self) -> int:
        """A connection's request token (persistent console plan D7): issued here, on the server's thread, so its
        welcome can carry it at once; registered in the ledger by the connect event, before any of its requests."""
        with self._lock:
            self._next_token += 1
            return self._next_token

    def connect(self, conn_id: str, client_id: str, control: bool = True, token: int | None = None) -> None:
        with self._lock:
            self._conns.append(("connect", conn_id, client_id, {"control": control, "token": token}))

    def disconnect(self, conn_id: str, client_id: str) -> None:
        with self._lock:
            self._conns.append(("disconnect", conn_id, client_id, None))
            for key in [k for k in self._latest if k[0] == conn_id]:
                del self._latest[key]

    def message(self, conn_id: str, client_id: str, msg: dict) -> dict | None:
        """Put one message in; returns an immediate reply when it is malformed (``invalid``) or the ordered channel
        is full (``busy``). The shape is checked before anything is merged or queued, and a repeated STOP keeps the
        first one (Codex M-c review round 4 P1: a malformed duplicate replaced a valid STOP)."""
        if problem(msg) is not None:
            kind = msg.get("t") if isinstance(msg, dict) else None
            rid = msg.get("request_id") if isinstance(msg, dict) else None
            if isinstance(rid, str) and rid:
                return {"t": "reject", "of": kind, "request_id": rid, "reason": "invalid"}
            return None
        kind = msg.get("t")
        with self._lock:
            if kind == "stop":
                self._stops.setdefault((conn_id, msg.get("request_id")), (client_id, msg))
                return None
            if kind in LATEST:
                self._latest[(conn_id, kind)] = (client_id, msg)
                return None
            if len(self._ordered) >= self.capacity:
                return {"t": "reject", "of": kind, "request_id": msg.get("request_id"), "reason": "busy"}
            self._ordered.append(("request", conn_id, client_id, msg))
            return None

    def pending_latest(self, kind: str) -> list[dict]:
        """The messages of ``kind`` (one of LATEST) put in and not yet handled -- one per connection."""
        with self._lock:
            return [m for (_, k), (_, m) in self._latest.items() if k == kind]

    def has_out(self) -> bool:
        """Something put out that the server has not taken yet (P4b-2b-3b: the end path's send chance)."""
        with self._lock:
            return bool(self._out)

    def take_out(self) -> list:
        with self._lock:
            out, self._out = list(self._out), deque()
        return out

    # --- the control thread ---------------------------------------------------------------------------------------
    def take_stops(self) -> tuple[list, list]:
        """The connection events, then the STOPs -- a STOP sent right after the welcome finds its client known
        (Codex M-c round 2 P1)."""
        with self._lock:
            conns, self._conns = list(self._conns), deque()
            stops, self._stops = list(self._stops.items()), OrderedDict()
        return conns, [(conn_id, client_id, msg) for (conn_id, _), (client_id, msg) in stops]

    def take_first(self, pick) -> list:
        """The ordered requests ``pick`` picks that nothing earlier from their connection stays behind (Link.begin's
        ``first`` rule), taken out ahead of the cycle; the rest keep their order."""
        with self._lock:
            early, rest, behind = [], deque(), set()
            for x in self._ordered:
                if pick(x[3]) and x[1] not in behind:
                    early.append(x)
                else:
                    rest.append(x)
                    behind.add(x[1])
            self._ordered = rest
        return early

    def take_cycle(self, split=None) -> tuple[list, list, list, list]:
        """Everything for a cycle's start: connection events, STOPs, ordered requests, latest values.

        ``split`` (Link.begin's ``first`` rule): ``split(ordered) -> (taken, kept)`` under the lock -- the kept
        requests never leave the queue, so what arrives meanwhile meets the capacity with them counted (Codex impl
        review round 5 P2-1); ``taken`` comes back in place of the ordered list."""
        with self._lock:
            conns, self._conns = list(self._conns), deque()
            stops, self._stops = list(self._stops.items()), OrderedDict()
            ordered, self._ordered = list(self._ordered), deque()
            if split is not None:
                ordered, kept = split(ordered)
                self._ordered = deque(kept)
            latest, self._latest = list(self._latest.items()), {}
        return (conns, [(c, cl, m) for (c, _), (cl, m) in stops], ordered,
                [(conn_id, client_id, msg) for (conn_id, _), (client_id, msg) in latest])

    def put(self, conn_id: str | None, msg: dict) -> None:
        """A message to one connection (None: every control connection)."""
        with self._lock:
            self._out.append((conn_id, msg))
        if self.notify is not None:
            self.notify()


class Link:
    """The cycle the live runner calls (M-b B3 with the physics-step gate of M-c C2)."""

    def __init__(self, arbiter, channels: Channels, *, tick_period_s: float = 0.05, state_period_s: float = 0.1):
        self.a, self.ch = arbiter, channels
        self.tick_period_s, self.state_period_s = tick_period_s, state_period_s
        self._next_tick = self._next_state = None
        self.log: list[dict] = []  # every message handled with when (mono), for live_log.jsonl
        self.conn_of: dict[str, str] = {}  # client_id -> current conn_id, for the mission replies
        self._first_handled = False  # handle_first ran in this cycle (begin then takes no picked request)
        self.motion_held = False  # this cycle left a request that takes motion away for the next one
        self.lift_off_held = False
        self._kept: list = []
        self.pick = None  # CT-2 D5: a PickService answers pick_request after the arbiter's ack (None: unsupported)

    def pending_latest(self, kind: str) -> list[dict]:
        """The channels' messages of ``kind`` put in and not yet handled (hardware-day item 6: the lift's ON boundary)."""
        return self.ch.pending_latest(kind) + [m for _, _, m in getattr(self, "_latest_taken", ()) if m.get("t") == kind]

    def _handle(self, conn_id, client_id, msg, now, where):
        try:
            reply = self.a.handle(client_id, msg, now, conn_id=conn_id)
        except Exception as exc:  # noqa: BLE001 -- one bad message never ends the run; it is logged and refused
            self.log.append({"mono": now, "where": where, "conn": conn_id, "error": repr(exc)})
            reply = None
            if isinstance(msg, dict) and isinstance(msg.get("request_id"), str):
                reply = {"t": "reject", "of": msg.get("t"), "request_id": msg["request_id"], "reason": "invalid"}
        self.log.append({"mono": now, "where": where, "conn": conn_id, "client": client_id, "t": msg.get("t"),
                         "request_id": msg.get("request_id"),
                         "reply": None if reply is None else (reply.get("t"), reply.get("reason"))})
        if reply is not None:
            self.ch.put(conn_id, reply)
            targets = getattr(self.a.mission, "targets", None)
            if reply.get("t") == "ack" and msg.get("t") == "targets_request" and targets is not None:
                self.ch.put(conn_id, targets.message())  # contract 5: the current list to the asker
            if reply.get("t") == "ack" and msg.get("t") == "pick_request" and self.pick is not None:
                # CT-2 D3: every ack -- a stored one to a resend too -- asks again; the pick follows when computed
                self.pick.submit(conn_id, client_id, msg["request_id"], now)

    def _conn_event(self, kind, conn_id, client_id, extra, now, where):
        if kind == "connect":
            control, token = (extra["control"], extra["token"]) if isinstance(extra, dict) else (extra, None)
            welcome = self.a.connect(client_id, now, control=bool(control), conn_id=conn_id, token=token)
            if token is not None and "request_token" not in welcome:
                # No room in the request ledger (plan D7): this connection is refused; the server closes it.
                self.ch.put(conn_id, {"t": "reject", "of": "hello", "reason": "busy"})
            self.conn_of[client_id] = conn_id
            self.log.append({"mono": now, "where": where, "conn": conn_id, "t": "connect",
                             "epoch": welcome["session_epoch"]})
        else:
            self.a.disconnect(client_id, now, conn_id=conn_id)
            if self.conn_of.get(client_id) == conn_id:
                del self.conn_of[client_id]
            self.log.append({"mono": now, "where": where, "conn": conn_id, "t": "disconnect"})

    def stops(self, now: float, where: str) -> None:
        conns, stops = self.ch.take_stops()
        for kind, conn_id, client_id, extra in conns:
            self._conn_event(kind, conn_id, client_id, extra, now, where)
        for conn_id, client_id, msg in stops:
            self._handle(conn_id, client_id, msg, now, where)

    def gate(self, now: float) -> bool:
        """Before a physics step: STOPs now, then the deadlines. True: zero the wheels this step."""
        self.stops(now, "gate")
        return self.a.gate(now)

    def handle_first(self, now: float, pick) -> None:
        """The S6 DEGRADE session's parts requests before the cycle's receive (Codex impl review round 3 P2-2): the
        connection events and STOPs, then the picked requests (Channels.take_first), so the STATEs received after
        them -- the scan permit's odometry among them -- already read the parts as switched."""
        self.stops(now, "first")
        self._first_handled = True
        for _, conn_id, client_id, msg in self.ch.take_first(pick):
            self._handle(conn_id, client_id, msg, now, "first")

    def begin(self, now: float, feedback, *, first=None) -> str:
        """The cycle's start; returns the stop kind to give the mission.

        ``first`` (the S6 bridge's DEGRADE session, teleop degraded parts plan 2.7; Codex impl review round 2 P1-1):
        a predicate on a request -- the ordered requests it picks are handled before the arbiter observes, after the
        connection events, and ``feedback`` is then a callable read after them (a part switched off changes what the
        speed reading rests on, and the cycle's other requests are judged on the new reading). A picked request that
        cannot go first -- an earlier request of its connection stays behind, or handle_first already ran this cycle
        and the request came after it -- is not handled after the observe: it and every ordered request after it
        wait for the next cycle, where it goes first (Codex impl review round 4 P1-1, P2-1). A request that only takes
        motion away (``takes_away``: a disarm, a lease release, ...) waits with them in its place, and
        ``motion_held`` says so for this cycle: the core then outputs a hard zero (rounds 5-6 P1-1). None: as
        before."""
        handled_first, self._first_handled = self._first_handled, False
        self.motion_held, self._kept = False, []
        self.lift_off_held = False
        if first is None:
            self.a.observe(now, feedback)
            conns, stops, ordered, latest = self.ch.take_cycle()
            self._latest_taken = latest
        else:
            def split(ordered):
                # a picked request goes first only when nothing its connection sent before it stays behind -- a
                # lease_release then a duty_cap_set keep their order (Codex impl review round 3 P2-1)
                early, rest, kept, behind = [], [], [], set()
                for k, x in enumerate(ordered):
                    if first(x[3]) and (handled_first or x[1] in behind):
                        # the reading this cycle observes would not include it: it and what follows wait, in order
                        kept = ordered[k:]
                        break
                    if first(x[3]):
                        early.append(x)
                    else:
                        rest.append(x)
                        behind.add(x[1])
                self._kept = kept
                return (early, rest), kept

            conns, stops, (early, ordered), latest = self.ch.take_cycle(split)
            self._latest_taken = latest  # taken, handled after this cycle's parts requests
            for kind, conn_id, client_id, extra in conns:
                self._conn_event(kind, conn_id, client_id, extra, now, "cycle")
            conns = []
            # a request that takes motion away waits with the kept ones: the motion is held for this cycle meanwhile
            # (the core's output is a hard zero), so the wait costs no motion (Codex impl review rounds 5-6 P1-1) --
            # only the lease holder's own, and only one the arbiter would take (Arbiter.request_problem: its door,
            # ledger and generation checks; rounds 7-10); decided after the connection events, so the arbiter
            # knows the client
            lease = self.a.lease
            self.motion_held = lease is not None and any(
                takes_away(x[3]) and x[2] == lease.client_id and self.a.request_problem(x[2], x[3], x[1]) is None
                for x in self._kept)
            # the lift switched off by a request waiting here: the lift's jog stops this cycle (hardware-day review
            # item 6, Codex impl r1 P1-3); the wheels are not held for it
            self.lift_off_held = lease is not None and any(
                x[3].get("t") == "parts_set" and x[3].get("part") == "lift" and x[3].get("off") is True
                and x[2] == lease.client_id and self.a.request_problem(x[2], x[3], x[1]) is None for x in self._kept)
            for _, conn_id, client_id, msg in early:
                self._handle(conn_id, client_id, msg, now, "cycle")
            self.a.observe(now, feedback())
        for kind, conn_id, client_id, extra in conns:
            self._conn_event(kind, conn_id, client_id, extra, now, "cycle")
        for conn_id, client_id, msg in stops:
            self._handle(conn_id, client_id, msg, now, "cycle")
        for _, conn_id, client_id, msg in ordered:
            self._handle(conn_id, client_id, msg, now, "cycle")
        self._latest_taken = []
        for conn_id, client_id, msg in latest:
            self._handle(conn_id, client_id, msg, now, "cycle")
        return self.a.mission_context(now)

    def deliver_settled(self) -> None:
        """P4b-2b-3: the replies settled outside a cycle's resolve (the arbiter's deferred real requests) sent now --
        to the asking connection if it is still the client's; else a resend gets the stored result."""
        replies, self.a.outbox = self.a.outbox, []
        for reply in replies:
            client_id, conn_id = reply.pop("client_id", None), reply.pop("conn_id", None)
            if conn_id is not None and self.conn_of.get(client_id) == conn_id:
                self.ch.put(conn_id, reply)

    def end(self, now: float, records: list, safety, candidate, drive=None):
        """After the mission's tick: the mission replies, the output, and the tick/state due."""
        for reply in self.a.resolve(now, records):
            client_id, conn_id = reply.pop("client_id", None), reply.pop("conn_id", None)
            if conn_id is not None and self.conn_of.get(client_id) == conn_id:
                self.ch.put(conn_id, reply)  # else the asking connection is gone: a resend gets the stored result
        if self.pick is not None:
            for conn_id, client_id, msg in self.pick.poll(now):
                if self.conn_of.get(client_id) == conn_id:  # else the asking connection is gone: it asks again
                    self.ch.put(conn_id, msg)
        out = self.a.step(now, safety, candidate, drive)
        if self._next_tick is None or now >= self._next_tick:
            self.ch.put(None, self.a.tick(now))
            self._next_tick = now + self.tick_period_s
        return out

    def state_due(self, now: float) -> bool:
        if self._next_state is None or now >= self._next_state:
            self._next_state = now + self.state_period_s
            return True
        return False
