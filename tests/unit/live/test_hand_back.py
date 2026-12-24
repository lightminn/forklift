"""Whom the truck goes back to after a hand drive a passing silence ended (live/hand_back.py), on the real arbiter."""
from __future__ import annotations

import types

import pytest

from forklift_core.live.hand_back import HandBack

ME, OTHER = "me", "other"


class A:
    """The arbiter's fields HandBack reads, moved by the arbiter's own names for what happens."""

    def __init__(self):
        self.events, self.mode, self.handoff, self.lease_handoff, self.reserved = [], "TELEOP", None, None, None
        self.lease = types.SimpleNamespace(client_id=ME)

    def ends(self, reason, *, mode=None):
        self.events.append({"event": "disarm", "reason": reason})
        self.gen(reason, mode=mode)

    def gen(self, reason, mode=None):
        self.events.append({"event": "control_gen", "reason": reason})
        self.mode = mode or self.mode

    def lose(self, reason="lease_expired", armed=True, now=0.0):
        self.lease, self.reserved = None, (ME, now + 10.0)
        (self.ends if armed else self.gen)(reason, mode="PAUSED")

    def take(self, who):
        self.lease, self.reserved = types.SimpleNamespace(client_id=who), None


def rig():
    a, h = A(), HandBack()
    h.step(0.0, a, driving=True, board_stopped=None)
    return a, h


def step(h, a, now, driving=False, board=None):
    h.step(now, a, driving=driving, board_stopped=board)
    return h.view(now)


@pytest.mark.parametrize("away,how", [(1.0, "auto"), (5.0, "auto"), (9.9, "auto"), (12.0, "press")])
def test_the_page_that_drove_is_named_and_ten_seconds_part_by_itself_from_one_press(away, how):
    a, h = rig()
    a.lose(now=1.0)
    assert step(h, a, 1.0) == {"id": 1, "client_id": ME, "how": "auto", "why": "lease_expired"}
    if away > 10.0:
        a.reserved = None
    assert step(h, a, 1.0 + away)["how"] == how
    a.take(ME)
    step(h, a, 1.0 + away)
    assert step(h, a, 20.0)["how"] == how  # back in time: the stand and the arming may take longer than the ten seconds
    a.gen("mode_request", mode="TELEOP")  # that page's own way back in
    assert step(h, a, 20.5)["how"] == how
    assert step(h, a, 21.0, driving=True) is None
    assert [r["what"] for r in h.rows] == ["offered", "resumed"]


def test_half_a_second_keeps_the_lease_and_names_the_page_too():
    a, h = rig()
    a.ends("expired")
    assert step(h, a, 0.5)["how"] == "auto"
    assert step(h, a, 30.0)["how"] == "auto"  # it holds the lease: it is there


def test_a_silence_that_goes_on_past_the_commands_and_the_lease_is_one_offer_timed_from_the_lease():
    a, h = rig()
    a.ends("expired")
    step(h, a, 0.2)
    a.lose(armed=False, now=1.0)
    step(h, a, 1.0)
    assert [r["what"] for r in h.rows] == ["offered"]
    assert step(h, a, 10.9)["how"] == "auto" and step(h, a, 11.1)["how"] == "press"


@pytest.mark.parametrize("reason", ["disarm", "mode_request", "lease_released", "input_state:lost", "session_request"])
def test_what_the_operator_asked_for_is_no_silence(reason):
    a, h = rig()
    a.ends(reason, mode="PAUSED" if reason == "mode_request" else None)
    assert step(h, a, 0.1) is None


@pytest.mark.parametrize("over", ["stop", "taken", "goto", "explore", "board", "asked"])
def test_a_stop_another_page_and_the_boards_own_stop_end_it(over):
    a, h = rig()
    a.lose(now=1.0)
    assert step(h, a, 1.0) is not None
    if over == "stop":
        a.gen("stop:key", mode="STOPPED")
    elif over == "taken":
        a.take(OTHER)
    elif over == "goto":
        a.handoff = "goto"
    elif over == "explore":
        a.lease_handoff = "explore"
    elif over == "asked":
        a.gen("mode_request")
    assert step(h, a, 2.0, board="mcu_fault" if over == "board" else None) is None
    a.mode, a.handoff, a.lease_handoff = "PAUSED", None, None
    a.take(ME)
    assert step(h, a, 3.0) is None  # and it does not come back


def test_a_stop_that_ends_the_drive_itself_and_an_explorers_drive_make_no_offer():
    a, h = rig()
    a.ends("overspeed", mode="STOPPED")
    assert step(h, a, 0.1) is None
    a, h = A(), HandBack()
    a.lease_handoff = "explore"
    step(h, a, 0.0, driving=True)
    a.lose()
    assert step(h, a, 1.0) is None


def test_a_second_silence_after_the_press_is_another_one():
    a, h = rig()
    a.lose(now=1.0)
    step(h, a, 1.0)
    first = step(h, a, 13.0)
    assert first["how"] == "press"
    a.take(ME)  # pressed
    step(h, a, 13.1)
    a.lose(armed=False, now=14.0)
    again = step(h, a, 14.0)
    assert again["id"] != first["id"] and again["how"] == "auto"
    assert step(h, a, 44.0)["how"] == "press"  # not taken by the press before


def test_gone_again_while_coming_back_starts_its_time_again():
    a, h = rig()
    a.lose(now=1.0)
    step(h, a, 1.0)
    a.take(ME)
    step(h, a, 5.0)
    a.lose(armed=False, now=9.0)
    assert step(h, a, 9.0)["how"] == "auto"
    assert step(h, a, 18.9)["how"] == "auto" and step(h, a, 19.1)["how"] == "press"
