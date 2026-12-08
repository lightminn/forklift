"""Teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md 2.4, 2.7): the console's part off and duty
cap requests through the arbiter. Off (the default) they are not reliable requests; on (the teleop bridge's DEGRADE
session), leased reliable requests through the ledger, answered by ``parts_request``; the payload is checked first.
No confirmation step: the answer is the new state."""

import pytest
from test_arbiter_bench_requests import req, tokened_lease
from test_arbiter_lease import arbiter, lease

from forklift_core.safety.arbiter import PARTS_LEASED


def parts():
    a = arbiter(parts_requests=True)
    calls = []

    def answer(kind, msg, now):
        calls.append((kind, {k: msg[k] for k in ("part", "off", "value") if k in msg}))
        return None, {"parts": {"n": len(calls)}}

    a.parts_request = answer
    return a, calls


def test_the_names():
    assert PARTS_LEASED == ("parts_set", "duty_cap_set")
    from forklift_core.safety.arbiter import PARTS

    assert PARTS == ("steering", "lift", "mt_left", "mt_right", "lidar")  # lidar: hardware-day review item 20


@pytest.mark.parametrize("kind", PARTS_LEASED)
def test_off_no_answer_and_no_callback(kind):
    a = arbiter()
    called = []
    a.parts_request = lambda *x: called.append(x) or (None, {})
    lease_id = lease(a)
    assert req(a, kind, lease_id, "P1", 0.1, seq=1, token=None, part="steering", off=True, value=0.2) is None
    assert called == []


def test_a_part_off_and_a_cap_go_to_the_callback():
    a, calls = parts()
    lease_id = tokened_lease(a)
    r1 = req(a, "parts_set", lease_id, "P1", 0.1, seq=1, part="lift", off=True)
    r2 = req(a, "duty_cap_set", lease_id, "P2", 0.2, seq=2, value=0.25)
    assert r1["t"] == "ack" and r2["t"] == "ack" and "parts" in r2
    assert calls == [("parts_set", {"part": "lift", "off": True}), ("duty_cap_set", {"value": 0.25})]


@pytest.mark.parametrize("kind, fields", [
    ("parts_set", {"part": "camera", "off": True}),
    ("parts_set", {"part": "steering", "off": "true"}),
    ("parts_set", {"part": "steering"}),
    ("duty_cap_set", {"value": "0.3"}),
    ("duty_cap_set", {"value": float("nan")}),
    ("duty_cap_set", {"value": True}),
])
def test_a_malformed_payload_is_invalid_and_never_reaches_the_callback(kind, fields):
    a, calls = parts()
    lease_id = tokened_lease(a)
    reply = req(a, kind, lease_id, "P1", 0.1, seq=1, **fields)
    assert reply["t"] == "reject" and reply["reason"] == "invalid" and calls == []


def test_without_the_lease_refused():
    a, calls = parts()
    tokened_lease(a)
    assert req(a, "parts_set", "nope", "P1", 0.1, seq=1, part="lift", off=True)["reason"] == "stale_lease"
    assert calls == []
