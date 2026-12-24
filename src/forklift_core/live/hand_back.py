"""Hand driving goes on by itself after a short silence (lead 2026-12-24).

The truck, 2026-12-24 17:19: the console's tunnel stood for 1.0 s while the operator drove by hand. The lease ran out, the
truck disarmed and stood, the connection came back at once -- and nothing gave the truck back: the page's socket had never
closed, so it asked for nothing, and 30 s later it was still DISARMED. Half a second kept the lease and still left the
arming to a person.

``HandBack`` only tells: who drove by hand when the drive ended for a reason that passes, and whether that page may go on
by itself (it was back within ``AUTO_S``) or with one press ([이어 가기]). The page then asks as its operator would --
the lease, TELEOP, the arming -- through every check of the arbiter and the core; nothing here moves the truck. The arming
has a new generation and the lease a new id, so the commands that waited in the tunnel are refused; what drives is the
lever as it is now.
"""
from __future__ import annotations

AUTO_S = 10.0  # the autonomy's rule for a page that comes back (goto_session's watch, ArbiterConfig.grace_s)

# the ends an operator (or their page) asked for; a STOP is seen by the STOPPED mode
ASKED = ("disarm", "mode_request", "lease_released", "session_request", "input_state")


class HandBack:
    def __init__(self, auto_s: float = AUTO_S):
        self.auto_s = float(auto_s)
        self.offer: dict | None = None  # id, client_id, why, since, until, back (when that page had the lease in time), held (it has had it)
        self._n = 0
        self._driver: str | None = None  # who held the lease by hand at the end of the last cycle
        self._seen = 0
        self.rows: list[dict] = []  # for the record: offered, taken up, over

    def _end(self, now: float, what: str, **more) -> None:
        o, self.offer = self.offer, None
        self.rows.append({"what": what, "id": o["id"], "after_s": round(now - o["since"], 2), **more})

    def step(self, now: float, arbiter, *, driving: bool, board_stopped: str | None) -> None:
        """Once a cycle, after the core's decision. ``driving``: the board is armed for this arming. ``board_stopped``:
        the board's own stop (e-stop, a driver fault, an overcurrent, the steering's end), a person's to lift."""
        a = arbiter
        events = a.events
        if len(events) < self._seen:
            self._seen = 0
        new, self._seen = events[self._seen:], len(events)
        for e in new:
            what, why = e.get("event"), str(e.get("reason"))
            if what == "disarm" and self._driver is not None:
                asked = why.split(":", 1)[0] in ASKED
                if asked:
                    if self.offer is not None:
                        self._end(now, "over", why=why)
                elif self.offer is None:
                    self._n += 1
                    self.offer = {"id": self._n, "client_id": self._driver, "why": why, "since": now,
                                  "until": now + self.auto_s, "back": None, "held": False}
                    self.rows.append({"what": "offered", "id": self._n, "why": why})
            elif what == "control_gen" and self.offer is not None:
                if why in ("lease_expired", "disconnected"):
                    # gone (again): its time runs from here, and after a return it is another silence -- a press of
                    # [이어 가기] was for the one before
                    if self.offer["held"]:
                        self._n += 1
                        self.offer["id"] = self._n
                    self.offer.update(until=now + self.auto_s, back=None, held=False)
                elif why.split(":", 1)[0] in ASKED and a.mode != "TELEOP":  # into TELEOP: that page coming back
                    self._end(now, "over", why=why)
        o = self.offer
        if o is not None:
            lease = a.lease
            if a.mode not in ("TELEOP", "PAUSED"):
                self._end(now, "over", why=a.mode)
            elif board_stopped is not None:
                self._end(now, "over", why=board_stopped)
            elif a.handoff is not None or a.lease_handoff is not None or (
                    lease is not None and lease.client_id != o["client_id"]):
                self._end(now, "over", why="taken")
            elif driving:
                self._end(now, "resumed", why=o["why"])
            elif lease is not None:
                o["held"] = True
                if o["back"] is None and now <= o["until"]:
                    o["back"] = now
        self._driver = a.lease.client_id if a.lease is not None and a.lease_handoff is None else None

    def how(self, now: float) -> str | None:
        """``auto``: that page goes on by itself; ``press``: it was away longer, one press; None: nothing to go on with."""
        o = self.offer
        if o is None:
            return None
        return "auto" if o["back"] is not None or now <= o["until"] else "press"

    def view(self, now: float) -> dict | None:
        o = self.offer
        return None if o is None else {"id": o["id"], "client_id": o["client_id"], "how": self.how(now), "why": o["why"]}
