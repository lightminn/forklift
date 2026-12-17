"""The HIL console's note of a mission that ended before it ever drove (tests/integration/test_real_run_hil.py): a
whole-transport test fails on it at once instead of waiting out the run's deadline (ws1 job 29594)."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

pytest.importorskip("websockets")
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration"))
import test_real_run_hil as base  # noqa: E402


def console(*statuses):
    c = object.__new__(base.Console)  # no connection: only what note_start reads and writes
    c.drove, c.mission_ran, c.ended = False, False, None
    for permit, reason, mission, end_reason in statuses:
        c.note_start({"permit": {"state": permit, "reason": reason},
                      "mission": {"status": mission, "end_reason": end_reason}})
    return c


def test_a_latch_before_the_first_drive_fails_with_its_first_reason():
    c = console(("OFF", None, "idle", None), ("OFF", None, "running", None),
                ("LATCHED", "prepare:layer:missing", "cancelled", "real:prepare:layer:missing"),
                ("LATCHED", "deadline", "cancelled", "real:prepare:layer:missing"))
    with pytest.raises(AssertionError, match="before it ever drove: prepare:layer:missing$"):
        c.check_started()


def test_a_mission_that_ended_with_the_permit_off_fails_with_its_end_reason():
    c = console(("OFF", None, "accepted", None), ("OFF", None, "failed", "no_plan"))
    with pytest.raises(AssertionError, match="before it ever drove: no_plan$"):
        c.check_started()


def test_a_start_still_tried_again_is_no_end_and_its_giving_up_is():
    trying = [("OFF", None, "running", None), ("ARMING", None, "running", None), ("OFF", None, "running", None)]
    console(*trying).check_started()
    console(*trying, ("READY", None, "running", None), ("DRIVING", None, "running", None)).check_started()
    with pytest.raises(AssertionError, match="arm_slam_stale"):
        console(*trying, ("LATCHED", "arm_slam_stale", "cancelled", "real:arm_slam_stale")).check_started()


@pytest.mark.parametrize("after", [("LATCHED", "mission_end:complete", "done", "complete"),
                                   ("LATCHED", "authorization_revoked", "cancelled", "x"),
                                   ("DRIVING", None, "paused", None)])
def test_a_mission_that_drove_is_judged_by_its_own_test(after):
    console(("OFF", None, "running", None), ("DRIVING", None, "running", None), after).check_started()


def test_a_latch_before_any_mission_is_no_start_that_failed():
    console(("LATCHED", "session", "idle", None), ("OFF", None, "idle", None)).check_started()
