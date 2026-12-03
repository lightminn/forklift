"""Real survey plan 2.1 (docs/plans/2026-12-03-real-survey-map.md, PR-B): the teleop bridge's three survey requests
through the arbiter. Off (the default: Isaac, REAL, HIL, the bench, a teleop bridge without ``--survey``) they are not
reliable requests -- no answer, nothing reaches a callback. On, they are leased reliable requests through the ledger
only (a resend gets the stored result, never a second mark), answered by ``survey_request``."""

import pytest
from test_arbiter_bench_requests import req, tokened_lease
from test_arbiter_lease import arbiter, lease

from forklift_core.safety.arbiter import SURVEY_LEASED


def survey():
    a = arbiter(survey_requests=True)
    calls = []

    def answer(kind, msg, now):
        calls.append(kind)
        return None, {"survey": {"marks": calls.count("survey_mark")}}

    a.survey_request = answer
    return a, calls


def test_the_three_names():
    assert SURVEY_LEASED == ("survey_start", "survey_mark", "survey_end")


@pytest.mark.parametrize("kind", SURVEY_LEASED)
def test_off_no_answer_and_no_callback(kind):
    a = arbiter()
    called = []
    a.survey_request = lambda *x: called.append(x) or (None, {})
    lease_id = lease(a)
    assert req(a, kind, lease_id, "S1", 0.1, seq=1, token=None) is None
    assert called == []


@pytest.mark.parametrize("kind", SURVEY_LEASED)
def test_on_answered_through_the_callback(kind):
    a, calls = survey()
    lease_id = tokened_lease(a)
    reply = req(a, kind, lease_id, "S1", 0.1, seq=1)
    assert reply["t"] == "ack" and reply["of"] == kind and "survey" in reply
    assert calls == [kind]


def test_a_refusal_carries_the_reason_and_the_view():
    a = arbiter(survey_requests=True)
    a.survey_request = lambda kind, msg, now: ("survey_not_started", {"survey": {"state": "ready"}})
    lease_id = tokened_lease(a)
    reply = req(a, "survey_mark", lease_id, "S1", 0.1, seq=1)
    assert reply["t"] == "reject" and reply["reason"] == "survey_not_started" and reply["survey"]["state"] == "ready"


def test_a_resend_gets_the_stored_result_never_a_second_mark():
    a, calls = survey()
    lease_id = tokened_lease(a)
    first = req(a, "survey_mark", lease_id, "S1", 0.1, seq=1)
    again = req(a, "survey_mark", lease_id, "S1", 0.2, seq=1)
    assert again == first and calls == ["survey_mark"]


def test_without_a_token_or_without_the_lease_refused():
    a, calls = survey()
    lease_id = tokened_lease(a)
    assert req(a, "survey_start", lease_id, "S1", 0.1, seq=1, token=None)["reason"] == "token_required"
    assert req(a, "survey_start", "nope", "S2", 0.1, seq=2)["reason"] == "stale_lease"
    assert calls == []


def test_no_callback_is_unsupported():
    a = arbiter(survey_requests=True)
    lease_id = tokened_lease(a)
    assert req(a, "survey_start", lease_id, "S1", 0.1, seq=1)["reason"] == "unsupported"
