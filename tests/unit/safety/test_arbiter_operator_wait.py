"""docs/plans/2026-12-17-operator-loss-pause.md: on the real truck the operator's lost connection in AUTO opens a wait of
at most ``operator_wait_s`` (``auto_lease_loss="wait"``); the same operator, with the lease back and answering, goes on by
itself (the lead, 2026-12-28), another one's lease ends it."""

import math
from dataclasses import replace

import pytest

from test_arbiter_modes import EPOCH, Rig, auto


def waiting(may=lambda client: True, how="disconnect"):
    r = Rig()
    r.a.config = replace(r.a.config, auto_lease_loss="wait")
    r.a.operator_may_wait = may
    auto(r)
    r.auto_speed = 0.0  # the loop's hold frames: no speed asked while it waits
    lose(r, how)
    return r


def lose(r, how="disconnect"):
    if how == "expired":
        r.t += r.a.config.lease_timeout_s + 0.1
        r.a._expire(r.t)
    else:
        r.a.disconnect("op", r.t)
        r.a.connect("op", r.t)


def back(r, client="op"):
    reply = r.a.handle(client, {"t": "lease_request", "request_id": f"L{next(r.n)}", "session_epoch": EPOCH}, r.t)
    if reply["t"] == "ack":
        r.lease = reply["lease_id"]
    return reply


def resume(r, **over):
    return r.a.handle("op", r.msg("mission_resume", mission_id="m1", **over), r.t)


@pytest.mark.parametrize("how", ["disconnect", "expired"])
def test_the_loss_keeps_auto_and_the_mission_and_moves_the_generation(how):
    r = waiting(how=how)
    w = r.a.operator_wait
    assert r.a.mode == "AUTO" and r.a.lease is None and r.m.status == "running"
    assert w.client_id == "op" and w.until == pytest.approx(w.since + 300.0) and not w.resume
    assert [e["reason"] for e in r.a.events if e["event"] == "control_gen"][-1] == (
        "disconnected" if how == "disconnect" else "lease_expired")


def test_a_loss_that_may_not_wait_stops_as_before():
    r = waiting(may=lambda client: False)
    assert r.a.mode == "STOPPED" and r.a.operator_wait is None


def test_a_lease_given_up_stops_as_before():
    r = Rig()
    r.a.config = replace(r.a.config, auto_lease_loss="wait")
    r.a.operator_may_wait = lambda client: True
    auto(r)
    r.cycle(r.msg("lease_release"))
    assert r.a.mode == "STOPPED" and r.a.operator_wait is None


def test_the_lease_alone_resumes_nothing_and_the_button_only_marks_it():
    r = waiting()
    assert back(r)["t"] == "ack"
    assert r.a.operator_wait is not None and not r.a.operator_wait.resume
    r.stand()
    assert resume(r)["t"] == "ack"
    assert r.a.operator_wait.resume and r.a.mode == "AUTO"  # the loop ends the wait, on its own evidence
    r.a.end_operator_wait(r.t)
    assert r.a.operator_wait is None


def answers(r, tick):
    return r.a._renew("op", {"session_epoch": EPOCH, "lease_id": r.lease,
                             "echo": {"state_seq": tick["state_seq"], "token": tick["token"]}})


@pytest.mark.parametrize("how", ["disconnect", "expired"])
def test_the_operator_back_and_answering_goes_on_by_itself(how):
    r = waiting(how=how)
    r.t += 60.0  # the Wi-Fi came back after a minute
    old = r.a.tick(r.t)
    r.t += 0.2
    assert back(r)["t"] == "ack"
    assert answers(r, old) and not r.a.operator_wait.resume  # sent before the lease: the link may have died since
    r.t += 0.1
    assert answers(r, r.a.tick(r.t)) and r.a.operator_wait.resume and r.a.mode == "AUTO"


def test_kept_for_a_person_the_answers_resume_nothing():
    r = waiting()
    r.a.operator_wait = replace(r.a.operator_wait, until=math.inf)
    back(r)
    r.t += 0.1
    assert answers(r, r.a.tick(r.t)) and not r.a.operator_wait.resume


def test_a_resume_needs_the_mission_and_the_generation_and_not_yet_the_stand():
    r = waiting()
    back(r)
    assert resume(r, control_gen=r.a.control_gen - 1)["reason"] == "stale_control"
    assert r.a.handle("op", r.msg("mission_resume", mission_id="other"), r.t)["reason"] == "unknown_mission"
    assert not r.a.operator_wait.resume
    r.a.stop_confirmed = False
    assert resume(r)["t"] == "ack" and r.a.operator_wait.resume  # the loop waits for the stand


def test_another_screen_that_takes_the_lease_ends_the_wait_and_not_in_its_first_seconds():
    r = waiting()
    r.a.connect("other", r.t)
    assert back(r, "other")["reason"] == "lease_reserved" and r.a.mode == "AUTO"
    r.t += r.a.config.grace_s + 0.1
    r.a._expire(r.t)
    auto = {"t": "lease_request", "request_id": "auto", "session_epoch": EPOCH, "back": True}
    assert r.a.handle("other", auto, r.t)["reason"] == "lease_reserved"  # its page back on its own, nobody at it
    assert r.a.operator_wait is not None and r.a.lease is None
    assert back(r, "other")["t"] == "ack"
    assert r.a.mode == "STOPPED" and r.a.operator_wait is None and r.a.stopped_for == "operator_lost"
    assert r.a.lease.client_id == "other"


def test_at_the_deadline_it_stops_whoever_holds_the_lease_and_the_request_of_that_instant_is_late():
    r = waiting()
    back(r)
    r.stand()
    until = r.a.operator_wait.until
    r.a.lease = replace(r.a.lease, renewed_mono=until)
    r.t = until
    assert resume(r)["t"] == "reject"
    assert r.a.mode == "STOPPED" and r.a.operator_wait is None and r.a.stopped_for == "operator_lost"


def test_a_second_loss_keeps_the_first_deadline_and_drops_the_resume():
    r = waiting()
    until, first = r.a.operator_wait.until, r.a.operator_wait.lost_at
    back(r)
    r.stand()
    assert resume(r)["t"] == "ack"
    r.a.disconnect("op", r.t)
    w = r.a.operator_wait
    assert w.until == until and w.losses == 2 and not w.resume and w.lost_at > first


def test_a_stop_ends_the_wait():
    r = waiting()
    r.a.handle("op", {"t": "stop", "request_id": "S"}, r.t)
    assert r.a.mode == "STOPPED" and r.a.operator_wait is None and r.a.stopped_for.startswith("stop:")
