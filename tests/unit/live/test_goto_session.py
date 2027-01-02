"""Drive-to-spot plan D5 (docs/plans/2026-12-22-drive-to-spot.md): the bridge's goto session with the real arbiter --
who may report, when the truck may be handed over, the pressing page's watch, and how a goal ends."""

import itertools
from types import SimpleNamespace

import pytest

from forklift_core.live import goto_session as gs
from forklift_core.live.goto_session import GotoSession, _fix
from forklift_core.safety.arbiter import Arbiter, ArbiterConfig

EPOCH = 7
TOKEN = "s3cret"


def setup():
    counter = itertools.count(1)
    a = Arbiter(EPOCH, ArbiterConfig(lease_timeout_s=1.0, command_max_age_s=1.0, goto_requests=True),
                lambda: f"tok{next(counter)}")
    s = GotoSession(map_id="m1", zone=(-1.0, 7.0, -2.5, 2.5), child_token=TOKEN)
    a.goto_request = lambda kind, msg, now, cid: s.request(kind, msg, now, cid, a)
    a.goto_handoff_ok = lambda cid: s.handoff_ok(cid, a)  # as the bridge wires it
    a.goto_refused = lambda cid, now: s.handover_refused(cid, a, now)
    a.goto_taker_ok = lambda cid: s.taker_ok(cid, a)
    a.goto_watch = lambda cid, msg, now: s.watch(cid, msg, now, a.conns.get(cid))
    a.connect("page", 0.0)
    a.connect("child", 0.0)
    rid = itertools.count(1)

    def send(client, kind, now=0.0, **f):
        lease = a.lease.lease_id if a.lease is not None and a.lease.client_id == client else None
        return a.handle(client, {"t": kind, "request_id": f"r{next(rid)}", "session_epoch": EPOCH,
                                 "lease_id": lease, "control_gen": a.control_gen, **f}, now)
    return a, s, send


def localized(send, now=0.0, **f):
    return send("child", "goto_localize", now, **{**dict(child_token=TOKEN, map_id="m1", status="accepted",
                                                         pose=[1.0, 0.0, 0.0], in_zone=True), **f})


def test_only_the_token_is_the_goto_client():
    a, s, send = setup()
    assert send("page", "goto_localize", status="accepted", child_token="guess")["reason"] == "not_goto_client"
    assert localized(send)["t"] == "ack" and s.child == "child" and s.view()["ready"]


def test_a_client_that_read_another_drive_area_is_not_bound():
    """Codex area r1 P2: the same map with another area to drive on -- its plan and the bridge's permit would differ."""
    _a, s, send = setup()
    s.area_id = "here"
    for other in ({}, {"area_id": "there"}):
        assert localized(send, **other)["reason"] == "wrong_area"
        assert s.child is None and not s.view()["ready"] and s.view()["refused"] == "wrong_area"
    assert localized(send, area_id="here")["t"] == "ack" and s.view()["ready"] and s.view()["refused"] is None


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
    # a confirm binds to the snap the page showed: another pose, or none, confirms nothing (Codex BC r1 P1-3)
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", confirm=True)["reason"] == "stale_snap"
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", confirm=True,
                snap_pose=[4.0, 0.7, 0.0])["reason"] == "stale_snap"
    assert not s.handoff_ok()
    send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", confirm=True, snap_pose=[4.0, 0.8, 0.0])
    assert s.handoff_ok()
    # a goal id is used once: the same id with new coordinates is refused, not a new goal under the old snap
    assert send("page", "goto_set", goal=[5.0, 0.0], yaw=None, goal_id="g1")["reason"] == "goal_id_used"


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
    assert r["t"] == "ack" and s.view()["status"]["remaining_m"] == 2.5 and s.view()["status"]["behind_m"] is None
    send("child", "goto_status", 0.2, child_token=TOKEN, phase="failed", goal_id="g1", reason="way_blocked", behind_m=1.25)
    assert s.view()["status"]["behind_m"] == 1.25 and s.view()["status"]["held"] is None
    held = {"known": True, "ahead_m": 1.28, "left_m": 0.39, "move": "back", "move_m": 0.2}
    bare = {**held, "move": None, "move_m": None}
    for said, kept in ((held, held), ({**held, "known": 1}, {**held, "known": False}), ({**held, "move": "up"}, bare), ({**held, "move_m": -1}, bare), (bare, bare),
                       ({**held, "left_m": "x"}, None), ({**held, "ahead_m": 40.0}, None), ([1], None)):
        send("child", "goto_status", 0.2, child_token=TOKEN, phase="failed", goal_id="g1", reason="way_blocked", held=said)
        assert s.view()["status"]["held"] == kept
    send("child", "goto_status", 0.2, child_token=TOKEN, phase="failed", goal_id="g1", reason="way_blocked", held=held)
    send("child", "lease_release", 0.3)
    s.step(0.3, a)
    assert s.ended["held"] == held


def _watch(a, now, who="page", **kw):
    if a.lease is not None:
        a.lease.renewed_mono = now  # the client's echoes go on
    a.handle(who, {"t": "goto_watch", "session_epoch": EPOCH, "goal_id": "g1", **kw}, now)


def test_the_watch_lost_or_the_page_gone_makes_the_truck_wait_with_its_goal():
    a, s, send = setup()
    handed(a, s, send)
    a.handle("page", {"t": "goto_watch", "session_epoch": EPOCH, "goal_id": "g1"}, 0.8)
    assert s.step(1.5, a) is None
    assert s.waits() is None and s.view()["goal"]["waiting"] is None
    assert s.step(1.9, a) is None and s.waits() == "goto_watch_lost" and s.goal is not None and s.ended is None
    assert s.view()["goal"]["waiting"] == {"why": "goto_watch_lost", "press": False}
    a2, s2, send2 = setup()
    handed(a2, s2, send2)
    a2.disconnect("page", 0.2)
    assert s2.step(0.2, a2) is None and s2.waits() == "goto_page_gone"


def test_a_way_looked_for_longer_than_a_page_may_be_away_starts_all_the_same():
    """HIL 2026-12-27: 24 s until the way was found, the page's first watch with the handover, and 25 minutes standing."""
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    a.lease.renewed_mono = 24.4  # its echoes went on
    send("page", "lease_release", 24.4, handoff="goto")
    assert s.step(24.42, a) is None and s.waits() is None
    _watch(a, 24.5)
    send("child", "lease_request", 24.6, handoff="goto")
    assert s.step(24.6, a) is None and s.goal.handed and s.waits() is None
    assert s.step(25.6, a) is None and s.waits() == "goto_watch_lost"  # not heard since: as ever


@pytest.mark.parametrize("away_s", (1.1, 1.5, 5.0, 9.9))
def test_the_page_back_within_ten_seconds_is_enough(away_s):
    a, s, send = setup()
    handed(a, s, send)
    _watch(a, 1.0)
    t = 1.0 + away_s
    for k in range(1, int(away_s / 0.1)):
        s.step(1.0 + 0.1 * k, a)
    _watch(a, t)
    assert s.step(t, a) is None and s.waits() is None and s.goal.lost_mono is None


@pytest.mark.parametrize("seen", (True, False), ids=("a step before it", "its watch first"))
@pytest.mark.parametrize("away_s", (10.1, 60.0, 1700.0))
def test_the_page_away_longer_is_asked_for_a_press_and_keeps_its_goal(away_s, seen):
    a, s, send = setup()
    handed(a, s, send)
    _watch(a, 1.0)
    s.step(2.05, a)
    t = 1.0 + away_s
    if seen:
        s.step(t, a)
    _watch(a, t)
    assert s.step(t, a) is None and s.waits() == "goto_watch_lost", "the page back does not start it by surprise"
    assert s.view()["goal"]["waiting"]["press"] is True
    _watch(a, t + 0.1, resume=True)
    assert s.step(t + 0.1, a) is None and s.waits() is None and s.goal is not None
    assert [e["event"] for e in s.events][-2:] == ["resume_pressed", "watch_back"]


def test_another_page_may_press_and_watches_from_then_on():
    a, s, send = setup()
    handed(a, s, send)
    a.disconnect("page", 0.2)
    s.step(0.2, a)
    s.step(11.0, a)
    a.lease.renewed_mono = 11.0
    a.connect("third", 11.0)
    _watch(a, 11.0, who="third")
    s.step(11.0, a)
    assert s.waits() == "goto_page_gone"
    _watch(a, 11.1, who="third", resume=True)
    assert s.step(11.1, a) is None and s.waits() is None and s.view()["goal"]["watcher"] == "third"
    assert s.view()["goal"]["setter"] == "page", "who takes the lease back at the end stays the same"
    s.step(12.5, a)
    assert s.waits() == "goto_watch_lost"  # it is watched as the first one was


def test_a_press_before_it_is_asked_for_is_only_a_watch_and_from_a_viewer_nothing():
    a, s, send = setup()
    handed(a, s, send)
    s.step(2.05, a)
    _watch(a, 2.1, who="child", resume=True)
    s.step(2.1, a)
    assert s.waits() == "goto_watch_lost" and s.goal.watcher is None
    a.lease.renewed_mono = 20.0
    s.step(20.0, a)
    a.connect("viewer", 20.0, control=False)
    _watch(a, 20.0, who="viewer", resume=True)
    s.step(20.0, a)
    assert s.waits() == "goto_watch_lost"


def test_a_wait_past_its_limit_ends_the_goal_and_a_watched_one_has_none():
    from forklift_core.live.goto_session import GOAL_WAIT_S

    a, s, send = setup()
    handed(a, s, send)
    t = 0.0
    while t < GOAL_WAIT_S + 60.0:
        t += 5.0
        _watch(a, t)
    assert s.step(t + 0.5, a) is None and s.waits() is None
    assert s.step(t + 3.0, a) is None and s.waits() == "goto_watch_lost", "a drive that long goes on after a gap too"
    assert s.step(t + GOAL_WAIT_S - 1.0, a) is None and s.goal is not None
    assert s.step(t + GOAL_WAIT_S + 1.0, a) == "goto_time_over" and s.ended["reason"] == "goto_time_over"


def test_a_stop_while_it_waits_ends_the_goal():
    a, s, send = setup()
    handed(a, s, send)
    s.step(2.05, a)
    a.stop(3.0, "stop:goto_cancel")
    assert s.step(3.0, a) is None and s.goal is None and s.ended["end"] == "stopped"


def test_a_stop_ends_the_goal_and_a_given_back_lease_ends_it_with_the_clients_phase():
    a, s, send = setup()
    handed(a, s, send)
    send("page", "stop", 0.3, source="console")
    assert a.lease is None
    s.step(0.3, a)
    assert s.goal is None and s.ended["end"] == "stopped"
    assert (s.ended["reason"], s.ended["why"]) == ("stop:console", "STOP 버튼(화면)")  # the page shows the words
    a2, s2, send2 = setup()
    handed(a2, s2, send2)
    send2("child", "goto_status", 0.4, child_token=TOKEN, phase="arrived", goal_id="g1", error_m=0.06)
    send2("child", "lease_release", 0.5)
    gen = a2.control_gen
    s2.step(0.5, a2)
    assert s2.goal is None and s2.ended == {"goal_id": "g1", "end": "arrived", "reason": None, "why": None, "error_m": 0.06,
                                            "control_gen": gen, "warning": None, "held": None}
    # it stays the end's own: another page's lease given back meanwhile moves the generation on, not this
    send2("page", "lease_request", 0.6)
    send2("page", "lease_release", 0.7)
    s2.step(0.7, a2)
    assert a2.control_gen > gen and s2.view()["ended"]["control_gen"] == gen


def test_a_goto_client_late_for_a_moment_takes_the_truck_again_for_the_same_goal():
    """Its process held up for over a second: the truck stands, disarmed, and the goal is kept for it, not ended as "driving"."""
    a, s, send = setup()
    handed(a, s, send)
    send("child", "goto_status", 0.2, child_token=TOKEN, phase="driving", goal_id="g1")
    a._expire(1.5)
    assert a.lease is None and a.lease_lost == ("child", "lease_expired")
    assert s.step(1.5, a) is None and s.goal is not None and s.ended is None
    a.connect("other", 1.6)
    assert send("other", "lease_request", 1.6)["t"] == "reject"
    assert send("child", "lease_request", 1.7, handoff="goto")["t"] == "ack" and s.strict(a)
    assert s.step(1.7, a) is None and s.goal.goal_id == "g1"
    send("child", "goto_status", 1.8, child_token=TOKEN, phase="arrived", goal_id="g1", error_m=0.02)
    send("child", "lease_release", 1.9)
    s.step(1.9, a)
    assert s.ended["end"] == "arrived"


@pytest.mark.parametrize("what, end", [("gone", "goto_client_gone"), ("page", None), ("stop", None)])
def test_a_late_goto_client_that_is_gone_or_the_truck_taken_ends_the_goal(what, end):
    a, s, send = setup()
    handed(a, s, send)
    a._expire(1.5)
    s.step(1.5, a)
    if what == "gone":
        a.disconnect("child", 1.6)
    elif what == "page":  # kept for the late one 10 s
        assert send("page", "lease_request", 12.0)["t"] == "ack"
    else:
        a.stop(1.6, "stop:console")
    if what == "gone":
        assert s.step(1.6, a) is None and s.step(12.0, a) is None and s.goal is not None  # another may be started yet
    assert s.step(1.6 + gs.GONE_S if what == "gone" else 12.0, a) == end and s.goal is None


@pytest.mark.parametrize("late", [False, True])
def test_a_goto_client_that_ended_on_the_way_is_followed_by_another_to_the_same_goal(late):
    """Lead 2027-01-01: its connection closed with the lease in hand (or after the lease ran out): the truck stands, and the one the
    console starts, another client id under the same word, takes it for the same goal; nobody presses anything, nothing stops."""
    a, s, send = setup()
    handed(a, s, send)
    s.child_gone = {"why": "x", "times": 1, "again_s": 2.0}
    if late:
        a._expire(1.5)
        s.step(1.5, a)
    a.disconnect("child", 1.6)
    assert s.step(1.6, a) is None and s.goal.goal_id == "g1" and a.handoff == "goto"
    assert s.view(a)["child"] is False and s.view(a)["child_gone"]["why"] == "x"
    a.connect("child2", 9.0)
    assert s.step(9.0, a) is None
    send("child2", "goto_localize", 9.1, child_token=TOKEN, map_id="m1", status="accepted", pose=[1.0, 0.0, 0.0], in_zone=True)
    assert s.view(a)["child_gone"] is None and s.view(a)["handoff_ok"]
    assert send("child2", "lease_request", 9.2, handoff="goto")["t"] == "ack"
    assert s.step(9.2, a) is None and s.goal.handed and s.strict(a) and s.step(9.2 + gs.GONE_S, a) is None


def test_a_late_goto_client_takes_the_truck_again_with_its_page_on_a_new_connection():
    """Codex 2026-12-31: the page back on a new one, then the client late: offered again, and never taken."""
    a, s, send = setup()
    handed(a, s, send)
    a.connect("page", 0.3, conn_id="new")
    a._expire(1.5)
    s.step(1.5, a)
    assert s.view(a)["handoff_ok"] and send("child", "lease_request", 1.7, handoff="goto")["t"] == "ack"


def test_a_goto_client_late_after_it_said_arrived_does_not_drive_again():
    a, s, send = setup()
    handed(a, s, send)
    send("child", "goto_status", 0.4, child_token=TOKEN, phase="arrived", goal_id="g1", error_m=0.13)
    a._expire(1.8)
    s.step(1.8, a)
    assert a.handoff is None and s.ended["end"] == "arrived"
    assert send("page", "lease_request", 1.9)["t"] == "ack"  # whoever goes on from there need not wait for it (Codex)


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


def test_a_client_of_another_map_or_another_connection_is_not_the_goto_client():
    """Codex BC r1 P1-1: the token binds the client to its connection and the bridge's map; a new connection under
    its client id is no taker until it shows the token again."""
    a, s, send = setup()
    assert send("child", "goto_localize", child_token=TOKEN, map_id="other", status="accepted")["reason"] == "wrong_map"
    assert s.view()["refused"] == "wrong_map" and s.child is None
    localized(send)
    assert s.taker_ok("child", a)
    a.connect("child", 0.1, conn_id="c2")  # a new connection with the same client id
    assert not s.taker_ok("child", a)
    localized(send, 0.2)
    assert s.taker_ok("child", a)


def test_the_handover_is_the_setting_pages_and_no_stop_since():
    """Codex BC r1 P1-2 / P2-10: released by another page, or after a STOP, the release hands nothing over; while the
    truck is being handed over only the page that handed it takes the lease back plainly."""
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    assert not s.handoff_ok("other", a) and s.handoff_ok("page", a)
    send("page", "stop", 0.1, source="console")
    assert not s.handoff_ok("page", a)  # the STOP is counted before the step ends the goal
    a2, s2, send2 = setup()
    send2("page", "lease_request")
    send2("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send2, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    send2("page", "lease_release", 0.1, handoff="goto")
    assert a2.handoff == "goto"
    a2.connect("third", 0.1)
    assert send2("third", "lease_request", 0.1)["reason"] == "goto_handoff"
    assert send2("page", "lease_request", 0.1)["t"] == "ack"  # the page that handed it over takes it back


def test_the_pressing_page_reconnected_counts_from_its_first_watch_there():
    a, s, send = setup()
    handed(a, s, send)
    a.connect("page", 0.2, conn_id="new")  # a reload: the same client id on a new connection
    assert s.step(0.2, a) is None and s.waits() == "goto_watch_lost"
    _watch(a, 0.4)
    assert s.step(0.4, a) is None and s.waits() is None
    a.connect("page", 0.5, conn_id="newer")
    _watch(a, 0.5)  # heard there before the next step: nothing was missed
    assert s.step(0.5, a) is None and s.waits() is None


def test_no_handover_before_both_wheel_encoders_are_measured():
    """Codex BC r1 P1-5: the strict permit gives the client no speed on an unmeasured wheel; until a DEGRADE session
    has seen both MTs turn, the page shows why and the truck is not handed over."""
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    s.wheels_ok = lambda: False
    assert not s.handoff_ok() and s.view()["ready"] is False and s.view()["wheels_ok"] is False
    s.wheels_ok = lambda: True
    assert s.handoff_ok() and s.view()["ready"]


def test_the_handing_page_takes_the_truck_back_only_on_its_own_connection():
    """Codex BC r2 P1-1: a new connection under the handing page's id (a reload) is not the page that handed over."""
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    send("page", "lease_release", 0.1, handoff="goto")
    a.connect("page", 0.1, conn_id="reload")
    assert send("page", "lease_request", 0.1)["reason"] == "goto_handoff"


def test_only_the_setting_page_confirms_and_a_new_spot_needs_a_new_press():
    """Codex BC r2 P1-2: another page cannot confirm (and so take over) a goal it did not set; a confirmed snap that
    moves to another spot is no longer confirmed."""
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1")
    send("page", "lease_release")
    localized(send, snap={"goal_id": "g1", "pose": [4.8, 0.0, 0.0], "moved_m": 0.8, "reason": "moved"})
    a.connect("other", 0.0)
    send("other", "lease_request")
    reply = send("other", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", confirm=True, snap_pose=[4.8, 0.0, 0.0])
    assert reply["reason"] == "not_goal_setter" and not s.handoff_ok("other", a)
    send("other", "lease_release")
    send("page", "lease_request")
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", confirm=True,
                snap_pose=[4.8, 0.0, 0.0])["t"] == "ack"
    assert s.handoff_ok("page", a)
    localized(send, snap={"goal_id": "g1", "pose": [5.7, 0.0, 0.0], "moved_m": 1.7, "reason": "moved"})
    assert not s.handoff_ok("page", a) and s.view()["snap"]["confirm"]


def test_a_goto_client_gone_before_it_took_the_truck_ends_the_handover():
    """Codex BC r2 P1-9: nobody would take the truck -- not ready, and a pending handover ends (the STOP clears it)."""
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    send("page", "lease_release", 0.1, handoff="goto")
    assert a.handoff == "goto"
    a.disconnect("child", 0.2)
    assert not s.handoff_ok("page", a)
    s.watch("page", {"t": "goto_watch"}, 0.2)
    assert s.step(0.2, a) is None and s.step(gs.GONE_S, a) is None and a.handoff == "goto"  # the console may start another
    s.watch("page", {"t": "goto_watch"}, 0.2 + gs.GONE_S)
    assert s.step(0.2 + gs.GONE_S, a) == "goto_client_gone" and s.view()["ended"]["reason"] == "goto_client_gone"


def test_a_goto_client_gone_before_the_release_keeps_the_lease_and_shows_not_ready():
    """Codex BC r3 P1-1: the client dropped after its snap and before the page's release -- the card is not ready and
    the goto release is refused with the lease kept (no plain release a third page could take)."""
    a, s, send = setup()
    send("page", "lease_request")
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap={"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"})
    assert s.view(a)["ready"] and s.view(a)["handoff_ok"]
    a.disconnect("child", 0.1)
    v = s.view(a)
    assert v["child"] is False and not v["ready"] and not v["handoff_ok"]
    assert send("page", "lease_release", 0.1, handoff="goto")["reason"] == "goto_not_ready"
    assert a.lease is not None and a.lease.client_id == "page" and a.handoff is None


def test_the_status_keeps_the_goal_it_is_of():
    """Codex E r3 P1-2: the page draws the driving pose only for its own goal -- the stored status names it."""
    s = GotoSession(map_id="m", zone=[-1, 4, -1, 3], child_token="t")
    s.goal = SimpleNamespace(goal_id="g1")
    assert s._status({"phase": "driving", "goal_id": "g1", "pose": [1.0, 2.0, 0.1], "remaining_m": 1.5}) == (None, {})
    assert s.status["goal_id"] == "g1" and s.status["pose"] == [1.0, 2.0, 0.1]


def test_the_status_carries_the_looks_fix_for_the_permit_and_a_new_goal_drops_it():
    """Plan (a) 2.4: the goto client's newest look, kept for the strict permit's survey fallback; malformed is
    invalid; a refused look is kept as refused; a new goal clears it."""
    s = GotoSession(map_id="m", zone=[-1, 4, -1, 3], child_token="t")
    s.goal = SimpleNamespace(goal_id="g1")
    st = {"phase": "looking", "goal_id": "g1"}
    ok = {"look_id": "k3", "status": "accepted", "corr": [0.1, -0.2, 0.01], "restarts": 0, "driven_m": 1.25,
          "stamp_s": 12.5, "ambiguous": True, "stats": {"points": 300.0}}
    assert s._status({**st, "fix": ok}) == (None, {})
    assert s.fix == {**ok, "goal_id": "g1"}
    odd = {**ok, "stats": {"points": 300.0, "note": "x", "shift_m": float("nan"), "other": 1.0}}
    assert s._status({**st, "fix": odd}) == (None, {}) and s.fix["stats"] == {"points": 300.0}  # known numbers only
    assert s._status({**st, "fix": {"look_id": "k4", "status": "refused"}}) == (None, {})
    assert s.fix["status"] == "refused" and s.fix["corr"] is None and s.fix["look_id"] == "k4"
    for bad in ({**ok, "corr": [0, 0]}, {**ok, "driven_m": None}, {**ok, "stamp_s": None}, {**ok, "ambiguous": None},
                {"look_id": "", "status": "refused"}, {"look_id": "k5", "status": "maybe"}, "k5"):
        assert s._status({**st, "fix": ok}) == (None, {}) and s.fix["status"] == "accepted"
        assert s._status({**st, "fix": bad}) == ("invalid", {})
        assert s.fix["status"] == "refused" and s.fix["corr"] is None  # unreadable: FREE off, as a refused look
    assert s._status({**st, "fix": ok}) == (None, {})
    assert s._status(st) == (None, {}) and s.fix["look_id"] == "k3"  # a status without a fix keeps it


def test_a_goal_carries_the_boxes_to_go_round_and_a_malformed_one_is_refused():
    a, s, send = setup()
    send("page", "lease_request")
    box = [3.0, 0.5, 0.1, 0.295, 0.455]
    for bad in ([box] * 5, [[1.0, 2.0]], [[3.0, 0.5, 0.1, 0.0, 0.4]], [[3.0, 0.5, 0.1, 9.0, 0.4]], [[3.0, None, 0.1, 0.3, 0.4]], "x", {}):
        assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1", avoid=bad)["reason"] == "invalid", bad
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1", avoid=[box])["t"] == "ack"
    assert s.view()["goal"]["avoid"] == [box]
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g2")["t"] == "ack"
    assert s.view()["goal"]["avoid"] == []  # the next goal's own, none


def test_a_goal_carries_the_other_pallets_on_the_floor_and_a_malformed_one_is_refused():
    a, s, send = setup()
    send("page", "lease_request")
    box = [3.0, 0.5, 0.1, 0.295, 0.455]
    for bad in ([box] * 13, [[1.0, 2.0]], "x"):
        assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1", others=bad)["reason"] == "invalid", bad
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1", others=[box] * 12)["t"] == "ack"
    assert s.view()["goal"]["others"] == [box] * 12 and s.view()["goal"]["avoid"] == []
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g2")["t"] == "ack"
    assert s.view()["goal"]["others"] == []


def test_a_goal_carries_the_loaded_trucks_outline_and_its_way_back_and_a_malformed_one_is_refused():
    a, s, send = setup()
    send("page", "lease_request")
    for bad in (dict(outline=[1.35, 0.17]), dict(outline=[1.35, 0.17, 0.0]), dict(outline=[2.5, 0.17, 0.36]), dict(outline=[1.35, None, 0.36]),
                dict(outline="x"), dict(back_m=-0.1), dict(back_m=2.5), dict(back_m=None), dict(back_m="1"), dict(line_m=-0.1), dict(line_m="1"),
                dict(narrow=-0.01), dict(narrow=0.11), dict(narrow=True), dict(narrow="1"), dict(turns=1), dict(turns=None), dict(beside=[0.4]), dict(beside=[0.4, 0.0]), dict(beside=[0.4, 9.0]), dict(beside="a")):
        assert send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", **bad)["reason"] == "invalid", bad
    assert s.outline() is None
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=0.0, goal_id="g1", outline=[1.35, 0.17, 0.36], back_m=0.75, line_m=0.5, narrow=0.06, beside=[0.43, 0.92])["t"] == "ack"
    assert s.outline() == s.view()["goal"]["outline"] == [1.35, 0.17, 0.36] and s.view()["goal"]["narrow"] == 0.06 and s.view()["goal"]["beside"] == [0.43, 0.92]
    assert s.view()["goal"]["back_m"] == 0.75 and s.view()["goal"]["line_m"] == 0.5
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g2")["t"] == "ack"
    assert s.outline() is None and s.view()["goal"]["back_m"] == 0.0  # the next goal's own: the empty truck
    assert s.view()["goal"]["narrow"] == 0.0


def test_an_ended_goal_leaves_where_the_client_stands_and_not_its_snap():
    """What tools/hwday/pallet_put.py goes on from once the drive is over."""
    a, s, send = setup()
    handed(a, s, send)
    send("child", "goto_status", 0.4, child_token=TOKEN, phase="arrived", goal_id="g1", error_m=0.06, pose=[4.05, -0.03, 0.02])
    send("child", "lease_release", 0.5)
    s.step(0.5, a)
    v = s.view()
    assert v["snap"] is None and v["goal"] is None and v["ended"]["goal_id"] == v["status"]["goal_id"] == "g1"
    assert v["status"]["pose"] == [4.05, -0.03, 0.02]


LOST = {"status": "refused", "reason": "few_inliers"}


def report(send, status, **f):
    return send("child", "goto_localize", child_token=TOKEN, map_id="m1", status=status, in_zone=True,
                pose=[1.0, 0.0, 0.0] if status == "accepted" else None, **f)


def test_a_shown_place_is_kept_for_the_client_until_a_look_is_accepted():
    """Plan D8: the client did not find the truck; the operator shows where it stands."""
    a, s, send = setup()
    send("page", "lease_request")
    place = {"place_id": "p1", "pose": [2.0, 1.0, 0.5]}
    assert send("page", "goto_place", **place)["reason"] == "no_goto_client"
    report(send, "none", look=LOST)
    assert s.view()["localize"]["look"]["reason"] == "few_inliers"
    for bad in ({"pose": [1.0, 2.0]}, {"pose": [1.0, 2.0, float("nan")]}, {"place_id": ""}):
        assert send("page", "goto_place", **{**place, **bad})["reason"] == "invalid"
    assert send("page", "goto_place", **place)["t"] == "ack"
    assert s.view()["place"] == {**place, "choose": False, "denies": False}
    assert send("page", "goto_place", **place)["reason"] == "invalid"  # an id is used once
    report(send, "none", taken="p1", look={**LOST, "place_id": "p1"})
    assert s.view()["place"]["place_id"] == "p1"  # not found there yet: still asked round it
    report(send, "accepted", taken="p1",
           look={"status": "accepted", "place_id": "p1", "held_shown": True, "moved_m": 0.31})
    v = s.view()
    assert v["place"] is None and v["ready"] and v["localize"]["look"]["moved_m"] == 0.31
    assert send("page", "goto_place", place_id="p2", pose=[2.0, 1.0, 0.5])["reason"] == "place_known"


def test_where_no_look_holds_the_page_is_told_the_best_place_and_what_to_ask():
    a, s, send = setup()
    send("page", "lease_request")
    report(send, "none", look={**LOST, "best": {"pose": [1.0, 2.0, 0.5], "share": 0.49, "path": 3.0}, "asks": None})
    look = s.view()["localize"]["look"]
    assert look["best"] == {"pose": [1.0, 2.0, 0.5], "share": 0.49} and look["asks"] is None and look["told"] is False
    report(send, "none", look={**LOST, "best": {"pose": [1.0, 2.0], "share": 0.49}, "asks": "no"})
    assert s.view()["localize"]["look"]["best"] is None
    assert send("page", "goto_place", place_id="p1", pose=[1.0, 2.0, 0.5], sure=True)["t"] == "ack"
    assert s.view()["place"]["sure"] is True


def test_while_the_look_fits_two_places_the_truck_waits_for_the_operators_choice():
    """Pressing [이동] on the first of two places is refused, not driven."""
    a, s, send = setup()
    send("page", "lease_request")
    two = [[1.0, 0.0, 0.0], [1.0, 4.0, 0.0]]
    snap = {"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"}
    localized(send)
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    localized(send, snap=snap)
    assert s.handoff_ok()
    localized(send, candidates=two)  # an encoder restart's look, the goal set before
    assert not s.handoff_ok() and not s.view()["ready"]
    assert send("page", "lease_release", handoff="goto")["reason"] == "goto_not_ready"
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g2")["reason"] == "place_undecided"
    assert send("page", "goto_place", place_id="p1", pose=[3.0, 2.0, 0.0], choose=True)["reason"] == "stale_place"
    assert send("page", "goto_place", place_id="p1", pose=[1.02, 3.98, 0.01], choose=True)["t"] == "ack"
    # the goal asked for before the truck's place changed ends: no press on the map starts the truck
    assert s.goal is None and s.ended["reason"] == "place_changed" and not s.handoff_ok()
    localized(send, taken="p1", snap=snap)
    assert not s.handoff_ok() and s.view()["ready"] and s.view()["place"] is None
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g3")["t"] == "ack"


@pytest.mark.parametrize("now", [dict(candidates=[[1.0, 0.0, 0.0], [1.0, 4.0, 0.0]]), dict(status="lost", reason="encoders_restarted"), dict(status="none")])
@pytest.mark.parametrize("also", [None, "client_gone", "wheels", "stop", "no_spot"])
def test_a_handover_refused_for_the_place_alone_says_so(now, also):
    """pallet_go.py waits for the place and asks again; for anything else beside it, it ends."""
    a, s, send = setup()
    send("page", "lease_request")
    localized(send)
    send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")
    snap = {"goal_id": "g1", "pose": None if also == "no_spot" else [4.0, 0.0, 0.0], "moved_m": 0.0, "reason": "as_clicked"}
    localized(send, snap=snap)
    localized(send, **now)
    if also == "client_gone":
        a.disconnect("child", 0.1)
    elif also == "wheels":
        s.wheels_ok = lambda: False
    elif also == "stop":
        a.stops += 1
    reply = send("page", "lease_release", 0.1, handoff="goto")
    assert reply["reason"] == "goto_not_ready" and reply.get("detail") == ("place" if also is None else None)
    assert a.lease is not None and a.handoff is None
    # and the record says where the truck was held to stand just then (lead 2026-12-26)
    said = s.events[-1]
    at = now.get("candidates") or [s.localize["pose"]]
    assert said["event"] == "handover_refused" and said["t"] == 0.1 and said["place_alone"] is (also is None)
    assert said["status"] == now.get("status", "accepted") and said["at"] == at and said["places"] == len(at)
    assert said["word_waiting"] is False and said["wheels_ok"] is (also != "wheels")


def test_none_of_the_places_right_takes_the_operators_own_and_nothing_while_the_truck_is_handed_over():
    a, s, send = setup()
    send("page", "lease_request")
    localized(send, candidates=[[1.0, 0.0, 0.0], [1.0, 4.0, 0.0]])
    assert send("page", "goto_place", place_id="p1", pose=[6.0, 2.0, 0.0])["t"] == "ack"
    assert s.view()["place"]["denies"]  # said of the places on the page then, not of what the client finds meanwhile
    localized(send, taken="p1", candidates=[[1.0, 0.0, 0.0]])  # one place is no choice
    assert s.view()["ready"]
    handed(a, s, send)
    assert send("child", "goto_place", place_id="p3", pose=[6.0, 2.0, 0.0])["reason"] == "goto_running"


def test_a_truck_found_away_from_the_shown_place_can_be_shown_again():
    """The operator says where the truck is and the client finds it elsewhere: their word is taken again."""
    a, s, send = setup()
    send("page", "lease_request")
    report(send, "none", look=LOST)
    send("page", "goto_place", place_id="p1", pose=[2.0, 1.0, 0.5])
    report(send, "accepted", taken="p1",
           look={"status": "accepted", "place_id": "p1", "held_shown": False, "moved_m": 3.9})
    assert s.view()["ready"]  # warned, not held back
    assert send("page", "goto_place", place_id="p2", pose=[2.1, 1.2, 0.5])["t"] == "ack"
    assert s.view()["place"]["denies"]
    # until the client worked it in, what it still reports is from before: nothing is asked of it (Codex place r1)
    report(send, "accepted", taken="p1")
    assert not s.view()["ready"]
    assert send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")["reason"] == "place_pending"
    report(send, "accepted", taken="p2")
    assert s.view()["ready"] and send("page", "goto_set", goal=[4.0, 0.0], yaw=None, goal_id="g1")["t"] == "ack"


def test_a_fix_matched_on_the_way_says_so():
    ok = {"look_id": "m1", "status": "accepted", "corr": [0, 0, 0], "restarts": 0, "driven_m": 1.0, "stamp_s": 2.0,
          "ambiguous": False}
    assert "moving" not in _fix(ok) and _fix({**ok, "moving": True})["moving"] is True
    assert "moving" not in _fix({**ok, "moving": "yes"})


def test_the_platforms_the_client_goes_round_are_shown_and_a_malformed_one_is_left_out():
    a, s, send = setup()
    localized(send, platforms=[[1.0, 2.0, 0.0, 0.4, 0.6, 0.12], [1.0, None, 0.0, 0.4, 0.6, 0.12], "x"])
    assert s.view(a)["localize"]["platforms"] == [[1.0, 2.0, 0.0, 0.4, 0.6, 0.12]]
    localized(send)
    assert s.view(a)["localize"]["platforms"] == []


def test_the_sides_nobody_saw_go_with_their_platform():
    """Beside the rows, which every reader takes apart as six numbers; a client that says none has none."""
    a, s, send = setup()
    rows = [[1.0, 2.0, 0.0, 0.4, 0.6, 0.12], [1.0, None, 0.0, 0.4, 0.6, 0.12], [3.0, 2.0, 0.0, 0.4, 0.6, 0.12]]
    localized(send, platforms=rows, platforms_unseen=[["back"], ["left"], ["front", "up", 3]])
    got = s.view(a)["localize"]
    assert got["platforms"] == [rows[0], rows[2]] and got["platforms_unseen"] == [["back"], ["front"]]
    localized(send, platforms=rows)
    assert s.view(a)["localize"]["platforms_unseen"] == [[], []]


def test_the_wheels_the_place_was_told_at_go_with_it():
    a, s, send = setup()
    for said, want in (([1.0, -2.0, 0.3, 4], [1.0, -2.0, 0.3, 4.0]), ([1.0, None, 0.3, 4], None), ([1.0, 2.0, 0.3], None), (None, None)):
        localized(send, **({} if said is None else {"wheel": said}))
        assert s.view(a)["localize"]["wheel"] == want


def test_what_the_lidar_saw_free_behind_goes_with_it():
    a, s, send = setup()
    for said, want in (([0.84, 9.9, 1.0, -2.0, 0.3, 4], [0.84, 9.9, 1.0, -2.0, 0.3, 4.0]), ([0.84, 1.0, -2.0, 0.3, 4], None), ([None, 1, 1.0, -2.0, 0.3, 4], None), (None, None)):
        localized(send, **({} if said is None else {"behind": said}))
        assert s.view(a)["localize"]["behind"] == want


def test_whether_the_camera_measured_a_platform_goes_with_it():
    a, s, send = setup()
    rows = [[1.0, 2.0, 0.0, 0.4, 0.6, 0.12], [1.0, None, 0.0, 0.4, 0.6, 0.12], [3.0, 2.0, 0.0, 0.4, 0.6, 0.12]]
    for said, want in (([True, True, False], [True, False]), ([False, False, 1], [False, False]), ([True], [False, False]), (None, [False, False])):
        localized(send, platforms=rows, **({} if said is None else {"platforms_measured": said}))
        assert s.view(a)["localize"]["platforms_measured"] == want
