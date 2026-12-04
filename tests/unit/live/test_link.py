"""M-c2: the channels between the console server and the runner, and the link's cycle (plan C2)."""

import itertools
import threading

import pytest

from forklift_core.live.link import Channels, Link
from forklift_core.mission.commands import Context, MissionCommands
from forklift_core.safety.arbiter import Arbiter, ArbiterConfig, Feedback

EPOCH = 5
SAFE = {"load": {"loaded": False}, "fork_in_pocket": {"value": False}, "near": None,
        "frame": {"hold": "none", "slam": True}, "mission": {"phase": "observe"}}


def rig(capacity=256):
    counter = itertools.count(1)
    m = MissionCommands()
    a = Arbiter(EPOCH, ArbiterConfig(), lambda: f"tok{next(counter)}", mission=m)
    ch = Channels(capacity)
    return m, a, ch, Link(a, ch)


def cycle(m, link, t):
    stop_kind = link.begin(t, Feedback(t, 0.0))
    records = m.apply(t, Context(stop_kind=stop_kind))
    if m.status == "accepted":
        m.start()
    return link.end(t, records, SAFE, (0.0, 0.0))


def out_for(ch, conn):
    return [msg for c, msg in ch.take_out() if c == conn]


def test_a_stop_is_never_dropped_and_the_gate_takes_it_between_cycles():
    m, a, ch, link = rig(capacity=1)
    ch.connect("A", "op")
    cycle(m, link, 0.01)
    ch.message("A", "op", {"t": "lease_request", "request_id": "L", "session_epoch": EPOCH})
    assert ch.message("A", "op", {"t": "lease_request", "request_id": "L2", "session_epoch": EPOCH})["reason"] == "busy"
    ch.message("A", "op", {"t": "stop", "request_id": "S"})  # a full channel does not refuse a STOP
    assert link.gate(0.02) is True and a.mode == "STOPPED"
    assert ("ack", "stop") in [(r["t"], r["of"]) for r in out_for(ch, "A")]


def test_latest_values_keep_only_the_last_per_connection():
    m, a, ch, link = rig()
    ch.connect("A", "op")
    for k in range(5):
        ch.message("A", "op", {"t": "echo", "session_epoch": EPOCH, "lease_id": "x",
                               "echo": {"state_seq": k, "token": "t"}})
    _, _, _, latest = ch.take_cycle()
    assert [msg["echo"]["state_seq"] for _, _, msg in latest] == [4]


def test_mission_replies_go_to_the_current_connection_and_an_old_close_is_ignored():
    m, a, ch, link = rig()
    ch.connect("A", "op")
    for k in range(40):
        cycle(m, link, 0.01 * (k + 1))
    ch.message("A", "op", {"t": "lease_request", "request_id": "L", "session_epoch": EPOCH})
    cycle(m, link, 0.5)
    assert next(r for r in out_for(ch, "A") if r.get("of") == "lease_request")["t"] == "ack"
    ch.connect("B", "op")  # the same client reconnects: the old lease goes with the old connection
    ch.disconnect("A", "op")  # the old socket closes late
    ch.message("B", "op", {"t": "lease_request", "request_id": "L2", "session_epoch": EPOCH})
    cycle(m, link, 0.505)
    lease_id = next(r for r in out_for(ch, "B") if r.get("of") == "lease_request")["lease_id"]
    assert a.conns["op"] == "B"
    ch.message("B", "op", {"t": "mission_submit", "request_id": "M", "session_epoch": EPOCH, "lease_id": lease_id,
                           "control_gen": a.control_gen, "pallet_id": "P", "destination_id": "D",
                           "targets_revision": 0})
    cycle(m, link, 0.51)
    replies = out_for(ch, "B")
    assert any(r.get("of") == "mission_submit" and r["t"] == "ack" for r in replies) and a.mode == "AUTO"


def test_the_channels_take_puts_from_another_thread():
    ch = Channels()
    woke = threading.Event()
    ch.notify = woke.set
    threading.Thread(target=lambda: ch.put("A", {"t": "x"})).start()
    assert woke.wait(1.0) and ch.take_out() == [("A", {"t": "x"})]


def test_ticks_are_broadcast_at_their_period():
    m, a, ch, link = rig()
    ch.connect("A", "op")
    for k in range(14):
        cycle(m, link, 0.01 * (k + 1))
    ticks = [msg for c, msg in ch.take_out() if c is None and msg["t"] == "tick"]
    assert len(ticks) == 3  # about 0.01, 0.06, 0.11 (or the cycle just after)



def test_a_stop_right_after_the_welcome_finds_its_client():
    """Codex M-c round 2 P1: the connection is registered before the STOP channel is taken."""
    m, a, ch, link = rig()
    ch.connect("A", "op")
    ch.message("A", "op", {"t": "stop", "request_id": "S"})
    assert link.gate(0.01) is True
    assert [r["t"] for c, r in ch.take_out() if c == "A"] == ["ack"]


def test_a_full_ordered_channel_still_takes_connections():
    m, a, ch, link = rig(capacity=1)
    ch.connect("A", "op")
    ch.message("A", "op", {"t": "lease_request", "request_id": "L", "session_epoch": EPOCH})
    ch.connect("B", "pad")
    cycle(m, link, 0.01)
    assert set(a.clients) == {"op", "pad"}


def test_a_mission_reply_goes_only_to_the_connection_that_asked():
    """Codex M-c review round 3 P2: A asked, B replaced A before the verdict -- B does not get A's answer."""
    m, a, ch, link = rig()
    ch.connect("A", "op")
    for k in range(40):
        cycle(m, link, 0.01 * (k + 1))
    ch.message("A", "op", {"t": "lease_request", "request_id": "L", "session_epoch": EPOCH})
    cycle(m, link, 0.5)
    lease_id = next(r for r in out_for(ch, "A") if r.get("of") == "lease_request")["lease_id"]
    ch.message("A", "op", {"t": "mission_submit", "request_id": "M", "session_epoch": EPOCH, "lease_id": lease_id,
                           "control_gen": a.control_gen, "pallet_id": "P", "destination_id": "D",
                           "targets_revision": 0})
    stop_kind = link.begin(0.51, Feedback(0.51, 0.0))  # A's submit queued for this tick
    records = m.apply(0.51, Context(stop_kind=stop_kind))
    ch.connect("B", "op")  # B arrives during the mission's tick
    link.stops(0.511, "gate")
    link.end(0.512, records, SAFE, (0.0, 0.0))
    assert not any(r.get("of") == "mission_submit" for c, r in ch.take_out() if c in ("A", "B"))
    assert a.requests.get("op", "M")["t"] == "ack"  # stored: A's resend gets it


def test_a_bad_message_is_refused_and_logged_not_raised():
    m, a, ch, link = rig()
    ch.connect("A", "op")
    assert ch.message("A", "op", {"t": "echo", "echo": "bad"}) is None  # a latest value: dropped
    reply = ch.message("A", "op", {"t": "lease_request", "request_id": "L", "session_epoch": "41"})
    assert (reply["t"], reply["reason"]) == ("reject", "invalid")  # refused at the channel's door
    cycle(m, link, 0.01)
    assert not [r for c, r in ch.take_out() if c == "A" and r.get("t") == "reject"]


def test_a_malformed_duplicate_does_not_replace_a_valid_stop():
    """Codex M-c review round 4 P1."""
    m, a, ch, link = rig()
    ch.connect("A", "op")
    ch.message("A", "op", {"t": "stop", "request_id": "S", "source": "key"})
    assert ch.message("A", "op", {"t": "stop", "request_id": "S", "source": 0})["reason"] == "invalid"
    assert ch.message("A", "op", {"t": "stop", "request_id": []}) is None  # unhashable: refused, not raised
    assert link.gate(0.01) is True and a.mode == "STOPPED"


def test_a_targets_request_gets_the_current_list():
    from forklift_core.mission.targets import Pose, TargetsBook

    m, a, ch, link = rig()
    m.targets = TargetsBook()
    m.targets.add_pallet("P-1", "epal6", Pose(1.0, 0.0, 0.0))
    ch.connect("A", "op")
    ch.message("A", "op", {"t": "targets_request", "request_id": "T", "session_epoch": EPOCH})
    cycle(m, link, 0.01)
    kinds = [r["t"] for c, r in ch.take_out() if c == "A"]
    assert kinds == ["ack", "targets"]


def test_first_requests_are_handled_before_the_observe_and_the_feedback_is_read_after_them():
    """Teleop degraded parts (Codex impl review round 2 P1-1): with ``first``, the picked requests go before the
    arbiter observes, the feedback is read after them, and the rest keep their order after the observe."""
    m, a, ch, link = rig()
    order = []
    observe, handle = a.observe, link._handle  # noqa: SLF001

    def obs(now, fb):
        order.append("observe")
        return observe(now, fb)

    def hdl(conn_id, client_id, msg, now, where):
        order.append(msg["t"])
        return handle(conn_id, client_id, msg, now, where)
    a.observe, link._handle = obs, hdl  # noqa: SLF001
    ch.connect("A", "op")
    for k, t in enumerate(("parts_set", "lease_request", "mode_request")):
        ch.message("A", "op", {"t": t, "request_id": f"r{k}", "session_epoch": EPOCH})

    def feedback():
        order.append("read")
        return Feedback(0.01, 0.0)
    link.begin(0.01, feedback, first=lambda msg: msg.get("t") == "parts_set")
    assert order == ["parts_set", "read", "observe", "lease_request", "mode_request"]
    order.clear()
    ch.message("A", "op", {"t": "parts_set", "request_id": "r9", "session_epoch": EPOCH})
    link.begin(0.02, Feedback(0.02, 0.0))  # without first: as before
    assert order == ["observe", "parts_set"]


def test_a_first_request_never_overtakes_an_earlier_request_of_its_connection():
    """Codex impl review round 3 P2-1: lease_release then duty_cap_set on one connection keep their order (the cap
    set after the release is refused, not taken first)."""
    m, a, ch, link = rig()
    order = []
    handle = link._handle  # noqa: SLF001

    def hdl(conn_id, client_id, msg, now, where):
        order.append((conn_id, msg["t"]))
        return handle(conn_id, client_id, msg, now, where)
    link._handle = hdl  # noqa: SLF001
    ch.connect("A", "op")
    ch.connect("B", "op2")
    ch.message("A", "op", {"t": "lease_release", "request_id": "r1", "session_epoch": EPOCH})
    ch.message("A", "op", {"t": "parts_set", "request_id": "r2", "session_epoch": EPOCH})
    ch.message("B", "op2", {"t": "parts_set", "request_id": "r3", "session_epoch": EPOCH})
    link.begin(0.01, lambda: Feedback(0.01, 0.0), first=lambda msg: msg.get("t") == "parts_set")
    # round 4 P1-1: A's parts_set, held behind, waits for the next cycle with everything after it -- B's too, whose
    # later requests would otherwise be judged on a reading without A's change
    assert order == [("A", "lease_release")]
    order.clear()
    link.begin(0.02, lambda: Feedback(0.02, 0.0), first=lambda msg: msg.get("t") == "parts_set")
    assert order == [("A", "parts_set"), ("B", "parts_set")]


def order_rig():
    m, a, ch, link = rig()
    order = []
    observe, handle = a.observe, link._handle  # noqa: SLF001

    def obs(now, fb):
        order.append("observe")
        return observe(now, fb)

    def hdl(conn_id, client_id, msg, now, where):
        order.append(msg["t"])
        return handle(conn_id, client_id, msg, now, where)
    a.observe, link._handle = obs, hdl  # noqa: SLF001
    ch.connect("A", "op")

    def feedback():
        order.append("read")
        return Feedback(0.01, 0.0)
    return ch, link, order, feedback


def test_a_first_request_held_back_waits_with_everything_after_it_for_the_next_cycle():
    """Codex impl review round 4 P1-1: targets_request, parts_set, mode_request on one connection -- the parts_set
    held behind the targets_request is not handled after the observe (the mode_request would be judged on the
    reading from before it): it and every request after it wait for the next cycle, where it goes first."""
    ch, link, order, feedback = order_rig()
    for k, t in enumerate(("targets_request", "parts_set", "mode_request")):
        ch.message("A", "op", {"t": t, "request_id": f"r{k}", "session_epoch": EPOCH})
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    link.begin(0.01, feedback, first=first)
    assert order == ["read", "observe", "targets_request"]
    order.clear()
    link.begin(0.02, feedback, first=first)
    assert order == ["parts_set", "read", "observe", "mode_request"]


def test_after_handle_first_a_picked_request_waits_for_the_next_cycle():
    """Codex impl review round 4 P2-1: a parts request that arrives after the cycle's handle_first (during the
    receive) is not handled in that cycle's begin -- the scan already took the cycle's STATEs on the parts before
    it; it and the requests after it go to the next cycle's handle_first."""
    ch, link, order, feedback = order_rig()
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    link.handle_first(0.01, first)
    for k, t in enumerate(("parts_set", "mode_request")):
        ch.message("A", "op", {"t": t, "request_id": f"r{k}", "session_epoch": EPOCH})
    link.begin(0.01, feedback, first=first)
    assert order == ["read", "observe"]
    order.clear()
    link.handle_first(0.02, first)
    link.begin(0.02, feedback, first=first)
    assert order == ["parts_set", "read", "observe", "mode_request"]


@pytest.mark.parametrize("cut", ["handle_first", "behind"])
def test_a_request_that_takes_motion_away_waits_in_order_and_holds_the_motion(cut):
    """Codex impl review rounds 5-6 P1-1: a disarm or a lease_release behind a held-back parts request keeps its
    place (an arm before it is judged on the next cycle's reading, never this one's), and the link says the motion
    is held for this cycle (the core outputs a hard zero); the next cycle takes them all in order."""
    from forklift_core.safety.arbiter import Lease

    ch, link, order, feedback = order_rig()
    link.a.lease = Lease("op", "L1", 0.0)
    ch.connect("B", "op2")
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    if cut == "handle_first":
        link.handle_first(0.01, first)
    else:
        ch.message("A", "op", {"t": "targets_request", "request_id": "r0", "session_epoch": EPOCH})
    ch.message("A", "op", {"t": "parts_set", "request_id": "r1", "session_epoch": EPOCH})
    ch.message("B", "op2", {"t": "arm", "request_id": "r2", "session_epoch": EPOCH})
    gen = link.a.control_gen
    ch.message("A", "op", {"t": "disarm", "request_id": "r3", "session_epoch": EPOCH, "lease_id": "L1",
                           "control_gen": gen})
    ch.message("A", "op", {"t": "lease_release", "request_id": "r4", "session_epoch": EPOCH, "lease_id": "L1"})
    link.begin(0.01, feedback, first=first)
    assert order == ["read", "observe"] + ([] if cut == "handle_first" else ["targets_request"])
    assert link.motion_held is True
    order.clear()
    if cut == "handle_first":
        link.handle_first(0.02, first)
    link.begin(0.02, feedback, first=first)
    assert order == ["parts_set", "read", "observe", "arm", "disarm", "lease_release"]
    assert link.motion_held is False


def test_a_request_without_the_lease_holds_no_motion():
    """Codex impl review round 7 P1-2: only the lease holder's own request (its lease id) holds the motion -- a
    second connection's parts_set and disarm every cycle never stop the driver's output."""
    from forklift_core.safety.arbiter import Lease

    ch, link, order, feedback = order_rig()
    link.a.lease = Lease("op", "L1", 0.0)
    ch.connect("B", "op2")
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    for k, (client, lease) in enumerate((("op2", None), ("op2", "L1"), ("op", "stale"))):
        link.handle_first(0.01 * (k + 1), first)
        conn = "B" if client == "op2" else "A"
        ch.message(conn, client, {"t": "parts_set", "request_id": f"p{k}", "session_epoch": EPOCH})
        ch.message(conn, client, {"t": "disarm", "request_id": f"d{k}", "session_epoch": EPOCH,
                                  **({} if lease is None else {"lease_id": lease})})
        link.begin(0.01 * (k + 1), feedback, first=first)
        assert link.motion_held is False, (client, lease)


@pytest.mark.parametrize("msg", [
    {"t": "disarm", "lease_id": "L1", "control_gen": -1},  # a stale control generation: refused (stale_control)
    {"t": "session_end", "lease_id": "L1"},  # refused while moving (not_stopped): it takes no motion away
    {"t": "lease_release", "lease_id": "L1", "session_epoch": EPOCH + 1},  # a stale epoch
])
def test_a_request_the_arbiter_would_refuse_holds_no_motion(msg):
    """Codex impl review round 8 P1-3: the lease holder's request holds the motion only when the arbiter would take
    it -- its generation checks pass and it is one that takes motion away."""
    from forklift_core.safety.arbiter import Lease

    ch, link, order, feedback = order_rig()
    link.a.lease = Lease("op", "L1", 0.0)
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    link.handle_first(0.01, first)
    ch.message("A", "op", {"t": "parts_set", "request_id": "p", "session_epoch": EPOCH})
    ch.message("A", "op", {"request_id": "d", "session_epoch": EPOCH, **msg})
    link.begin(0.01, feedback, first=first)
    assert link.motion_held is False


def test_a_stale_release_or_an_answered_disarm_holds_no_motion():
    """Codex impl review round 9 P1-1/P1-2: a lease_release naming an old lease id, and a disarm the arbiter has
    already answered (a resend of the same request), hold nothing -- the first is refused, the second gets its
    stored answer without running again."""
    from forklift_core.safety.arbiter import Lease

    ch, link, order, feedback = order_rig()
    link.a.lease = Lease("op", "L1", 0.0)
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    gen = link.a.control_gen
    done = {"t": "disarm", "request_id": "d0", "session_epoch": EPOCH, "lease_id": "L1", "control_gen": gen}
    ch.message("A", "op", dict(done))
    link.begin(0.01, feedback, first=first)  # answered and stored
    assert "disarm" in order
    for k, msg in enumerate(({"t": "lease_release", "request_id": "r1", "session_epoch": EPOCH, "lease_id": "L0"},
                             dict(done))):
        link.handle_first(0.02 + 0.01 * k, first)
        ch.message("A", "op", {"t": "parts_set", "request_id": f"p{k}", "session_epoch": EPOCH})
        ch.message("A", "op", msg)
        link.begin(0.02 + 0.01 * k, feedback, first=first)
        assert link.motion_held is False, msg


def test_a_request_from_an_old_socket_or_without_a_request_id_holds_no_motion():
    """Codex impl review round 10 P1-2: the lease holder's disarm sent on an old socket of the same client (ignored
    when handled) or without a request_id (refused invalid) holds nothing."""
    from forklift_core.safety.arbiter import Lease

    ch, link, order, feedback = order_rig()
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    ch.connect("A2", "op")  # the client's new connection: A is now an old socket
    link.begin(0.005, feedback, first=first)
    link.a.lease = Lease("op", "L1", 0.0)  # held over the new connection (the reconnect took the old one)
    gen = link.a.control_gen
    ok = {"t": "disarm", "session_epoch": EPOCH, "lease_id": "L1", "control_gen": gen}
    calls = []
    rp = link.a.request_problem
    link.a.request_problem = lambda *a: calls.append(a[2] if len(a) > 2 else None) or rp(*a)
    # the same request on the current connection holds (the check is reached and passes)
    link.handle_first(0.006, first)
    ch.message("A2", "op", {"t": "parts_set", "request_id": "p", "session_epoch": EPOCH})
    ch.message("A2", "op", {**ok, "request_id": "d0"})
    link.begin(0.006, feedback, first=first)
    assert link.motion_held is True and calls == ["A2"]
    link.begin(0.007, feedback, first=first)  # the held ones go
    link.a.lease = Lease("op", "L1", 0.0)
    ok["control_gen"] = link.a.control_gen
    calls.clear()
    for k, (conn, msg) in enumerate((("A", {**ok, "request_id": "d1"}), ("A2", dict(ok)))):
        link.handle_first(0.01 * (k + 1), first)
        ch.message(conn, "op", {"t": "parts_set", "request_id": f"p{k}", "session_epoch": EPOCH})
        ch.message(conn, "op", msg)
        link.begin(0.01 * (k + 1), feedback, first=first)
        assert link.motion_held is False, (conn, msg)
        assert calls and calls[-1] == conn  # reached: the check refused it


def test_a_held_back_parts_request_alone_holds_no_motion():
    ch, link, order, feedback = order_rig()
    first = lambda msg: msg.get("t") == "parts_set"  # noqa: E731
    link.handle_first(0.01, first)
    ch.message("A", "op", {"t": "parts_set", "request_id": "r1", "session_epoch": EPOCH})
    link.begin(0.01, feedback, first=first)
    assert link.motion_held is False
    link.begin(0.02, Feedback(0.02, 0.0))  # without first: never held
    assert link.motion_held is False


def test_a_held_back_request_keeps_its_place_in_a_full_queue():
    """Codex impl review round 5 P2-1: what a cycle leaves for the next one is never taken out of the queue, so the
    requests that arrive meanwhile meet the capacity with it counted."""
    from forklift_core.live.link import Channels

    ch = Channels(capacity=2)
    ch.connect("A", "op")
    for k in range(2):
        assert ch.message("A", "op", {"t": "parts_set", "request_id": f"r{k}", "session_epoch": EPOCH}) is None
    conns, stops, (early, rest), latest = ch.take_cycle(split=lambda xs: (([], []), xs))
    assert early == rest == []
    rep = ch.message("A", "op", {"t": "parts_set", "request_id": "r9", "session_epoch": EPOCH})
    assert rep is not None and rep["reason"] == "busy"


def _teleop(released, seq):
    return {"t": "teleop", "session_epoch": EPOCH, "lease_id": "x", "control_gen": 0, "arm_gen": 1, "seq": seq,
            "mode": "direct", "lift_dir": 0, "deadman": True, "speed_ratio": 0.5, "curvature_ratio": 0.0,
            "echo": {"state_seq": 1, "token": "k"}, "drive_input_released": released}


def test_a_release_overwritten_by_the_next_press_in_one_cycle_is_kept():
    """Codex impl review round 18 P2-1: the console's release report and its next press reach the bridge in one
    cycle -- the channel keeps the newest teleop only, and that one says the controls were let go in between."""
    ch = Channels()
    ch.message("A", "op", _teleop(True, 1))
    ch.message("A", "op", _teleop(False, 2))
    (_, _, msg), = ch.take_cycle()[3]
    assert msg["seq"] == 2 and msg["drive_input_released"] is False and msg["released_between"] is True
    ch.message("A", "op", _teleop(False, 3))
    ch.message("A", "op", _teleop(False, 4))
    (_, _, msg), = ch.take_cycle()[3]
    assert "released_between" not in msg
    ch.message("A", "op", {**_teleop(False, 5), "released_between": True})  # never taken from the console
    (_, _, msg), = ch.take_cycle()[3]
    assert "released_between" not in msg

