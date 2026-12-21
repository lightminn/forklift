"""Drive-to-spot plan D5 (docs/plans/2026-12-22-drive-to-spot.md): the bridge's goto session with the real arbiter --
who may report, when the truck may be handed over, the pressing page's watch, and how a goal ends."""

import itertools

import pytest

from forklift_core.live.goto_session import GotoSession
from forklift_core.safety.arbiter import Arbiter, ArbiterConfig

EPOCH = 7
TOKEN = "s3cret"


def setup():
    counter = itertools.count(1)
    a = Arbiter(EPOCH, ArbiterConfig(lease_timeout_s=1.0, command_max_age_s=1.0, goto_requests=True),
                lambda: f"tok{next(counter)}")
    s = GotoSession(map_id="m1", zone=(-1.0, 7.0, -2.5, 2.5), child_token=TOKEN)
    a.goto_request = lambda kind, msg, now, cid: s.request(kind, msg, now, cid, a)
    a.goto_handoff_ok, a.goto_taker_ok, a.goto_watch = s.handoff_ok, s.taker_ok, s.watch
    a.connect("page", 0.0)
    a.connect("child", 0.0)
    rid = itertools.count(1)

    def send(client, kind, now=0.0, **f):
        lease = a.lease.lease_id if a.lease is not None and a.lease.client_id == client else None
        return a.handle(client, {"t": kind, "request_id": f"r{next(rid)}", "session_epoch": EPOCH,
                                 "lease_id": lease, "control_gen": a.control_gen, **f}, now)
    return a, s, send


def localized(send, now=0.0, **f):
    return send("child", "goto_localize", now, child_token=TOKEN, status="accepted", pose=[1.0, 0.0, 0.0],
                in_zone=True, **f)


def test_only_the_token_is_the_goto_client():
    a, s, send = setup()
    assert send("page", "goto_localize", status="accepted", child_token="guess")["reason"] == "not_goto_client"
    assert localized(send)["t"] == "ack" and s.child == "child" and s.view()["ready"]


def test_the_handover_needs_a_goal_a_localized_client_and_its_snap():
    a, s, send = setup()
    send("page", "lease_request")
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")["t"] == "ack"
    assert not s.handoff_ok()  # no localization, no snap
    localized(send)
    assert not s.handoff_ok()
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked",
                          "path": [[1.0, 0.0], [4.0, 0.0]]})
    assert s.handoff_ok() and s.view()["snap"]["path"] == [[1.0, 0.0], [4.0, 0.0]]
    assert send("page", "lease_release", handoff="goto")["t"] == "ack" and a.handoff == "goto"
    reply = send("child", "lease_request", handoff="goto")
    assert reply["t"] == "ack" and a.lease_handoff == "goto" and s.strict(a)


def test_a_goal_moved_far_needs_the_second_press():
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.8, 0.0], "moved_m": 0.8, "reason": "moved"})
    assert s.view()["snap"]["confirm"] and not s.handoff_ok()
    send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", confirm=True)
    assert s.handoff_ok()


def test_a_stale_snap_for_an_older_goal_does_not_count():
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g2")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    assert s.snap is None and not s.handoff_ok()


def handed(a, s, send):
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    send("page", "lease_release", 0.1, handoff="goto")
    send("child", "lease_request", 0.1, handoff="goto")
    assert s.step(0.1, a) is None and s.goal.handed


def test_the_status_is_the_goto_lease_holders_and_names_the_goal():
    a, s, send = setup()
    assert send("child", "goto_status", child_token=TOKEN, phase="driving", goal_id="g1")["reason"] == "no_goto_lease"
    handed(a, s, send)
    assert send("child", "goto_status", 0.2, child_token=TOKEN, phase="driving", goal_id="zz")["reason"] == "invalid"
    r = send("child", "goto_status", 0.2, child_token=TOKEN, phase="driving", goal_id="g1", remaining_m=2.5,
             path=[[1, 0], [2, 0]])
    assert r["t"] == "ack" and s.view()["status"]["remaining_m"] == 2.5


def test_the_watch_lost_or_the_page_gone_stops_the_truck():
    a, s, send = setup()
    handed(a, s, send)
    a.handle("page", {"t": "goto_watch", "session_epoch": EPOCH, "goal_id": "g1"}, 0.8)
    assert s.step(1.5, a) is None
    assert s.step(1.9, a) == "goto_watch_lost" and s.goal is None and s.ended["reason"] == "goto_watch_lost"
    a2, s2, send2 = setup()
    handed(a2, s2, send2)
    a2.disconnect("page", 0.2)
    assert s2.step(0.2, a2) == "goto_page_gone"


def test_a_stop_ends_the_goal_and_a_given_back_lease_ends_it_with_the_clients_phase():
    a, s, send = setup()
    handed(a, s, send)
    send("page", "stop", 0.3, source="console")
    assert a.lease is None
    s.step(0.3, a)
    assert s.goal is None and s.ended["end"] == "stopped"
    a2, s2, send2 = setup()
    handed(a2, s2, send2)
    send2("child", "goto_status", 0.4, child_token=TOKEN, phase="arrived", goal_id="g1", error_m=0.06)
    send2("child", "lease_release", 0.5)
    s2.step(0.5, a2)
    assert s2.goal is None and s2.ended == {"goal_id": "g1", "end": "arrived", "reason": None, "error_m": 0.06}


def test_no_new_goal_while_the_truck_is_handed_over():
    a, s, send = setup()
    handed(a, s, send)
    a.connect("page", 0.2)
    assert send("page", "lease_request", 0.2)["reason"] == "no_lease"


@pytest.mark.parametrize("bad", [{"goal": [1.0], "goal_id": "g"}, {"goal": [1.0, 2.0], "goal_id": ""},
                                 {"goal": [1.0, float("nan")], "goal_id": "g"},
                                 {"goal": [1.0, 2.0], "goal_id": "g", "yaw": "east"}])
def test_a_bad_goal_is_invalid(bad):
    a, s, send = setup()
    send("page", "lease_request")
    assert send("page", "goto_set", **bad)["reason"] == "invalid"
