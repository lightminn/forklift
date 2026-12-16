"""Map placement D8 (docs/plans/2026-12-17-map-placement.md): an operating run stays for the next pallet once its
transport's insert record is closed; a run that does not stay ends as before."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from forklift_core.live import real_run as rr
from forklift_core.live.real_loop import mission_done

DONE = {"outcome": "done", "reason": "complete"}
B_END = {"outcome": "done", "reason": "approach_only_done"}
CLOSED = {"recovery_id": "r1", "state": "closed"}
S = 10 ** 9


def a_run(results, settled, *, operating=True, full=True, one_mission=False):
    loop = SimpleNamespace(fatal_source=None, session=SimpleNamespace(results=results), operating=operating,
                           insert_record_settled=lambda: settled[0], mission_to_finish=lambda: False)
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.sources = loop, SimpleNamespace(transport=SimpleNamespace(lost=None, revoked=None, ownership=None))
    run.prep = SimpleNamespace(paths=SimpleNamespace(full_transport=full, one_mission=one_mission))
    return run


def test_it_goes_on_after_each_transport_whose_record_closed():
    results, settled = [DONE], [True]
    run = a_run(results, settled)
    assert run.stop_reason(0, 100 * S, None) is None
    settled[0] = False  # the next mission's own record is open now: not this one's
    assert run.stop_reason(1 * S, 100 * S, None) is None
    results.append({"outcome": "cancelled", "reason": "operator"})
    assert run.stop_reason(2 * S, 100 * S, None) is None
    results.append(DONE)
    assert run.stop_reason(3 * S, 100 * S, None) == "mission_done"  # this one did not close: field recovery next


def test_a_close_under_way_is_waited_for_and_no_longer():
    run = a_run([DONE], [None])
    wait = int(rr.RECORD_CLOSE_END_WAIT_S * S)
    assert run.stop_reason(5 * S, 100 * S, None) is None
    assert run.stop_reason(5 * S + wait - 1, 100 * S, None) is None
    assert run.stop_reason(5 * S + wait, 100 * S, None) == "mission_done"


def test_a_close_that_never_came_ends_the_run_whatever_was_asked_for_meanwhile():
    """Codex PR-6 round 1 P2-4: the next mission, cancelled because the record was still open, hid the first one."""
    results = [DONE]
    run = a_run(results, [None])
    assert run.stop_reason(5 * S, 100 * S, None) is None
    results.append({"outcome": "cancelled", "reason": "first_byte:arm_wait:wait:recovery_record"})
    assert run.stop_reason(5 * S + S // 2, 100 * S, None) is None
    assert run.stop_reason(5 * S + int(rr.RECORD_CLOSE_END_WAIT_S * S), 100 * S, None) == "mission_done"


@pytest.mark.parametrize("kw", [{"operating": False}, {"one_mission": True}])
def test_a_run_told_to_end_after_its_transport_does(kw):
    assert a_run([DONE], [True], **kw).stop_reason(0, 100 * S, None) == "mission_done"


@pytest.mark.parametrize("results, record, want", [
    ([DONE], CLOSED, "done"), ([DONE, B_END], CLOSED, "done"), ([DONE, DONE], CLOSED, "done"),
    ([DONE, {"outcome": "recovery_required", "reason": "x"}], {**CLOSED, "state": "durable"}, "not_done"),
    ([DONE], {**CLOSED, "state": "durable"}, "insert_record_open"), ([B_END], None, "not_done"), ([], None, "not_done")])
def test_the_last_transport_decides_what_a_run_ended_by_hand_or_its_time_was(results, record, want):
    for reason in ("deadline", "signal"):
        end = {"reason": reason}
        code = rr.operating_verdict(end, "confirmed", reason, results, mode="full", insert_record=record, closes_under_way=())
        assert end == {"reason": reason, "verdict": want} and (code == rr.EXIT_OK) == (want == "done")


@pytest.mark.parametrize("snapshot, want", [({"mission_id": None, "status": "idle"}, "done"),
                                            ({"mission_id": "m1", "status": "done"}, "done"),  # ended on that tick
                                            ({"mission_id": "m2", "status": "running"}, "not_done")])
def test_a_run_turned_off_in_the_middle_of_the_next_mission_is_not_done(snapshot, want):
    """Codex PR-6 round 1 P2-5."""
    end = {"reason": "signal", "end_snapshot": snapshot}
    code = rr.operating_verdict(end, "confirmed", "signal", [DONE], mode="full", insert_record=CLOSED, closes_under_way=())
    assert end["verdict"] == want and (code == rr.EXIT_OK) == (want == "done")


def test_a_camera_approach_that_was_not_collected_is_no_success():
    """Codex PR-6 round 2 P2-5: only one that ended cleanly leaves the transport before it as the last word."""
    near = {"outcome": "done", "reason": "approach_only_done"}
    assert mission_done([DONE, near]) and not mission_done([DONE, {**near, "collect_failed": "RuntimeError: end_reset"}])
