"""Drive-to-spot plan D5 (docs/plans/2026-12-22-drive-to-spot.md): the goto requests and handover in the arbiter --
off by default; with ``goto_requests`` the page's ``goto_set`` (leased), the child's ``goto_localize`` / ``goto_status``
(the bridge judges who sent them), the ``goto`` handover only the bridge's designated child takes, the short command
age of that lease, and the pressing page's ``goto_watch``."""

import itertools

from test_arbiter_lease import EPOCH, lease, leased

from forklift_core.safety.arbiter import Arbiter, ArbiterConfig


def arbiter(**config):
    counter = itertools.count(1)
    return Arbiter(EPOCH, ArbiterConfig(lease_timeout_s=1.0, command_max_age_s=1.0, **config),
                   lambda: f"tok{next(counter)}")


class Goto:
    """The bridge's side as the arbiter sees it: what it answers and what it was told."""

    def __init__(self, child="child"):
        self.child, self.pending, self.calls, self.watches = child, True, [], []

    def request(self, kind, msg, now, client_id):
        self.calls.append((kind, client_id))
        return None, {"goto": {"seen": kind}}

    def handoff_ok(self, client_id=None):
        return self.pending

    def taker_ok(self, client_id):
        return client_id == self.child

    def watch(self, client_id, msg, now):
        self.watches.append((client_id, msg.get("goal_id"), now))


def wired(**config):
    a = arbiter(goto_requests=True, **config)
    g = Goto()
    a.goto_request, a.goto_handoff_ok, a.goto_taker_ok, a.goto_watch = g.request, g.handoff_ok, g.taker_ok, g.watch
    return a, g


def test_without_the_flag_nothing_changes():
    a = arbiter()
    lid = lease(a, "page")
    reply = leased(a, "page", lid, "goto_set", "G1", 0.1, goal=[1.0, 2.0], goal_id="g1")
    assert reply is None  # not a reliable kind: no answer, nothing done (as every unknown latest-value message)
    assert leased(a, "page", lid, "lease_release", "R1", 0.2, handoff="goto")["t"] == "ack" and a.handoff is None


def test_goto_set_is_the_lease_holders_and_the_child_messages_reach_the_bridge_unleased():
    a, g = wired()
    lid = lease(a, "page")
    a.connect("other", 0.0)
    assert a.handle("other", {"t": "goto_set", "request_id": "X", "session_epoch": EPOCH, "lease_id": "nope",
                              "control_gen": a.control_gen, "goal": [1.0, 2.0], "goal_id": "g"}, 0.1)["t"] == "reject"
    reply = leased(a, "page", lid, "goto_set", "G1", 0.1, goal=[1.0, 2.0], goal_id="g1")
    assert reply["t"] == "ack" and reply["goto"] == {"seen": "goto_set"} and g.calls == [("goto_set", "page")]
    a.connect("child", 0.2)
    for k, kind in enumerate(("goto_localize", "goto_status")):
        reply = a.handle("child", {"t": kind, "request_id": f"C{k}", "session_epoch": EPOCH}, 0.3)
        assert reply["t"] == "ack", reply
    assert g.calls[1:] == [("goto_localize", "child"), ("goto_status", "child")]


def test_only_the_designated_child_takes_the_goto_handover_and_its_lease_has_the_short_command_age():
    a, g = wired()
    lid = lease(a, "page")
    g.pending = False
    reply = leased(a, "page", lid, "lease_release", "R0", 0.1, handoff="goto")
    # no goal the handover allows: the lease stays with the page, not a plain release anyone may take (Codex BC r3)
    assert reply["reason"] == "goto_not_ready" and a.lease is not None and a.handoff is None
    g.pending = True
    assert leased(a, "page", lid, "lease_release", "R1", 0.3, handoff="goto")["t"] == "ack" and a.handoff == "goto"
    a.connect("intruder", 0.4)
    msg = {"t": "lease_request", "request_id": "I1", "session_epoch": EPOCH, "handoff": "goto"}
    assert a.handle("intruder", msg, 0.4)["reason"] == "no_handoff" and a.lease is None
    a.connect("child", 0.5)
    msg = {"t": "lease_request", "request_id": "C1", "session_epoch": EPOCH, "handoff": "goto"}
    reply = a.handle("child", msg, 0.5)
    assert reply["t"] == "ack" and a.lease.client_id == "child" and a.lease_handoff == "goto"
    assert a.command_max_age_s() == 0.30  # plan D5: the goto lease's commands live 0.3 s
    a.handle("child", {"t": "lease_release", "request_id": "C2", "session_epoch": EPOCH,
                       "lease_id": reply["lease_id"]}, 0.6)
    assert a.lease is None and a.lease_handoff is None and a.command_max_age_s() == 1.0


def test_the_page_may_take_the_truck_back_with_a_plain_request():
    a, g = wired()
    lid = lease(a, "page")
    leased(a, "page", lid, "lease_release", "R1", 0.1, handoff="goto")
    assert lease(a, "page", 0.2, "L2") and a.handoff is None and a.lease_handoff is None


def test_goto_watch_goes_to_the_bridge_from_any_connection_that_may_control():
    a, g = wired()
    a.connect("page", 0.0)
    a.connect("viewer", 0.0, control=False)
    a.handle("page", {"t": "goto_watch", "session_epoch": EPOCH, "goal_id": "g1"}, 0.1)
    a.handle("viewer", {"t": "goto_watch", "session_epoch": EPOCH, "goal_id": "g1"}, 0.2)
    a.handle("page", {"t": "goto_watch", "session_epoch": EPOCH - 1, "goal_id": "g1"}, 0.3)
    assert g.watches == [("page", "g1", 0.1)]  # an observer's and an old session's watch count for nothing


def test_a_stop_ends_the_goto_handover_and_takes_the_goto_lease_away():
    """Plan D5: STOP (the page's [취소], Esc, the pad) clears a pending handover, and the goto client's lease goes
    with it -- it cannot re-arm; the page takes the truck back."""
    a, g = wired()
    lid = lease(a, "page")
    leased(a, "page", lid, "lease_release", "R1", 0.1, handoff="goto")
    a.handle("page", {"t": "stop", "request_id": "S1", "source": "console"}, 0.2)
    assert a.handoff is None
    lid = lease(a, "page", 0.3, "L2")
    leased(a, "page", lid, "lease_release", "R2", 0.4, handoff="goto")
    a.connect("child", 0.5)
    a.handle("child", {"t": "lease_request", "request_id": "C1", "session_epoch": EPOCH, "handoff": "goto"}, 0.5)
    assert a.lease_handoff == "goto"
    a.handle("page", {"t": "stop", "request_id": "S2", "source": "gamepad"}, 0.6)
    assert a.mode == "STOPPED" and a.lease is None and a.lease_handoff is None
    assert lease(a, "page", 0.7, "L3")


def test_showing_where_the_truck_is_takes_the_lease_as_setting_a_goal_does():
    a, g = wired()
    lid = lease(a, "page")
    a.connect("other", 0.0)
    assert a.handle("other", {"t": "goto_place", "request_id": "X", "session_epoch": EPOCH, "lease_id": "nope",
                              "control_gen": a.control_gen}, 0.1)["t"] == "reject"
    assert leased(a, "page", lid, "goto_place", "P1", 0.1, place_id="p1", pose=[1.0, 2.0, 0.0])["t"] == "ack"
    assert g.calls == [("goto_place", "page")]


def test_with_the_flag_off_a_teleop_session_is_identical_whatever_goto_messages_arrive():
    """The lead's pin (PR-BC): ``goto_requests`` off, a teleop session -- lease, TELEOP, arm, commands, their expiry,
    a STOP, the release -- gives the same replies, events and state step by step whether or not goto_set /
    goto_localize / goto_status / goto_watch arrive between its messages and its release names the goto handover;
    the command age stays the configured one."""
    import json

    from test_arbiter_teleop import SAFE, Feedback, command, teleop_rig

    def session(noise: bool):
        a, base, t, arm_gen = teleop_rig()
        a.connect("child", t)
        out = []

        def snap(reply):
            out.append(json.dumps({"reply": reply, "mode": a.mode, "armed": a.armed, "gen": a.control_gen,
                                   "latch": a.preempt_latch, "handoff": a.handoff,
                                   "lease": None if a.lease is None else a.lease.client_id,
                                   "teleop": a.teleop, "events": a.events[-3:]}, sort_keys=True, default=str))

        def goto_noise(now):
            if not noise:
                return
            for client, msg in (("op", {**base, "t": "goto_set", "request_id": f"g{now}", "control_gen": a.control_gen,
                                        "goal": [1.0, 2.0], "goal_id": "g1"}),
                                ("child", {"t": "goto_localize", "request_id": f"l{now}", "session_epoch": EPOCH,
                                           "child_token": "x", "status": "accepted"}),
                                ("child", {"t": "goto_status", "request_id": f"s{now}", "session_epoch": EPOCH,
                                           "child_token": "x", "phase": "driving", "goal_id": "g1"}),
                                ("op", {"t": "goto_watch", "session_epoch": EPOCH, "goal_id": "g1"})):
                assert a.handle(client, msg, now) is None  # not a reliable kind while off: no answer at all

        for seq in range(1, 6):
            t += 0.05
            goto_noise(t)
            tick = a.tick(t)
            snap(a.handle("op", command(a, base, arm_gen, tick, seq), t))
            a.observe(t, Feedback(t, 0.1))
            a.step(t, SAFE, (0.1, 0.0))
            snap(None)
        assert a.config.command_max_age_s == a.command_max_age_s()
        t += 1.5  # the commands expire
        a.observe(t, Feedback(t, 0.0))
        snap(None)
        goto_noise(t)
        snap(a.handle("op", {"t": "stop", "request_id": "S", "session_epoch": EPOCH}, t))
        for _ in range(30):
            t += 1 / 120
            a.observe(t, Feedback(t, 0.0))
            a.step(t, SAFE, (0.0, 0.0))
        snap(a.handle("op", {**base, "t": "lease_release", "request_id": "R", "control_gen": a.control_gen,
                             **({"handoff": "goto"} if noise else {})}, t))
        return out

    quiet = session(False)
    assert session(True) == quiet
    # the session did what it says: commands taken, the STOP and the release seen
    assert any('"teleop": {' in x for x in quiet) and '"mode": "STOPPED"' in quiet[-2] and '"lease": null' in quiet[-1]
