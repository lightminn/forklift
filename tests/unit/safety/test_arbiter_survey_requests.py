"""Real survey plan 2.1 (docs/plans/2026-12-03-real-survey-map.md, PR-B): the teleop bridge's three survey requests
through the arbiter. Off (the default: Isaac, REAL, HIL, the bench, a teleop bridge without ``--survey``) they are not
reliable requests -- no answer, nothing reaches a callback. On, they are leased reliable requests through the ledger
only (a resend gets the stored result, never a second mark), answered by ``survey_request``."""

import pytest
from test_arbiter_bench_requests import EPOCH, req, tokened_lease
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


def explorer_lease(a, **fields):
    """The page's lease handed over with [자동 탐사] and taken by the explorer."""
    page = tokened_lease(a)
    assert req(a, "lease_release", page, "S1", 0.1, seq=1, handoff="explore")["t"] == "ack"
    a.connect("explorer", 0.2, conn_id="c2")
    return a.handle("explorer", {"t": "lease_request", "request_id": "E1", "session_epoch": EPOCH,
                                 "handoff": "explore", **fields}, 0.2, conn_id="c2")["lease_id"]


def explorer_release(a, lease_id, said, **fields):
    return a.handle("explorer", {"t": "lease_release", "request_id": "E2", "session_epoch": EPOCH,
                                 "lease_id": lease_id, "control_gen": a.control_gen, "explore_end": said, **fields},
                    0.3, conn_id="c2")


def test_the_explorers_word_on_its_position_is_kept_until_the_next_handover():
    a, _ = survey()
    said = {"uncertain": True, "path_since_match_m": 12.8, "last_look": "refused"}
    assert explorer_release(a, explorer_lease(a), said)["t"] == "ack"
    assert a.explore_end == {"uncertain": True, "path_since_match_m": 12.8}
    assert [e for e in a.events if e["event"] == "explore_end"] == [{"t": 0.3, "event": "explore_end", **a.explore_end}]
    a.connect("page2", 0.5)
    page = a.handle("page2", {"t": "lease_request", "request_id": "P1", "session_epoch": EPOCH}, 0.5)["lease_id"]
    # the page's own release neither clears nor replaces it; the next handover does
    msg = {"t": "lease_release", "session_epoch": EPOCH, "lease_id": page, "control_gen": a.control_gen,
           "explore_end": {"uncertain": False}}
    assert a.handle("page2", {**msg, "request_id": "P2"}, 0.6)["t"] == "ack" and a.explore_end["uncertain"] is True


def test_a_new_handover_clears_the_last_surveys_word():
    a, _ = survey()
    a.explore_end = {"uncertain": True, "path_since_match_m": 3.0}
    explorer_lease(a)
    assert a.explore_end is None


@pytest.mark.parametrize("said", [None, "yes", {}, {"uncertain": 1}, {"path_since_match_m": 3.0}])
def test_a_release_that_says_nothing_readable_of_the_position_still_releases(said):
    a, _ = survey()
    assert explorer_release(a, explorer_lease(a), said)["t"] == "ack"
    assert a.explore_end is None and a.lease is None


@pytest.mark.parametrize("path", [10**310, float("nan"), "3", True, None])
def test_a_path_that_is_no_number_is_left_out_of_the_note(path):
    a, _ = survey()
    said = {"uncertain": True, "path_since_match_m": path}
    assert explorer_release(a, explorer_lease(a), said)["t"] == "ack"
    assert a.explore_end == {"uncertain": True, "path_since_match_m": None}


@pytest.mark.parametrize("told, kept", [("odom", "odom"), ("match", "match"), ("", None), ({"x": 1}, None), (None, None)])
def test_how_the_explorer_places_the_truck_is_kept_from_its_lease_until_the_next_handover(told, kept):
    a, _ = survey()
    assert explorer_release(a, explorer_lease(a, explore_pose=told), None)["t"] == "ack" and a.explore_pose == kept
    a.connect("page2", 0.5)
    ask = {"t": "lease_request", "request_id": "P1", "session_epoch": EPOCH, "explore_pose": "odom"}
    page = a.handle("page2", ask, 0.5)["lease_id"]
    assert a.explore_pose == kept  # a plain lease says nothing of it
    a.handle("page2", {"t": "lease_release", "request_id": "P2", "session_epoch": EPOCH, "lease_id": page,
                       "control_gen": a.control_gen, "handoff": "explore"}, 0.6)
    assert a.explore_pose is None
