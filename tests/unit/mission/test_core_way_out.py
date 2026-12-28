"""docs/plans/2026-12-29-unseen-way-out.md: a truck backing its forks out stands before cells nobody has seen. It is told at
once, goes a little further once by itself, then asks the person and waits -- the mission does not end on it."""

import numpy as np
import pytest
from test_core_permission import REAR, make
from test_core_real_progress import real, warns


def stood(phase="extract", why="unknown"):
    """A real truck held at rest while its forks come out: its ``run(seconds)`` ticks it on."""
    core, obstacle, _, calls = make(phase, limit=(0.0, why), velocity=(0.0, 0.0))
    real(core, calls)
    core._real_vehicle = lambda: False  # the layer's word through the plain limit
    # ... held as the real truck is: by the measured motion, the phase itself not an ``acting`` one
    limits = core._direction_limits
    core._direction_limits = lambda *a, **k: (*limits(*a, **k)[:2], obstacle["layer"]._limit[0] == 0.0, (-1,), False)
    obstacle["layer"]._limit = [0.0, why]
    obstacle["layer"].limit = lambda t, **k: tuple(obstacle["layer"]._limit)
    core.x, core.now, core.answers, core.asked = 0.0, 100.0, {}, []
    core.hooks.slam_odom_base = lambda: (core.x, 0.0, 0.0)

    def check(request):
        core.asked.append(request["serial"])
        verdict = core.answers.get(request["serial"])
        return None if verdict is None else (request["serial"], verdict)

    core.hooks.operator_check = check

    def run(seconds):
        for _ in range(round(seconds / 0.1)):
            core.now = round(core.now + 0.1, 3)
            core.out = core.permission(core.now, REAR, 0.0, -0.06, False, None)

    core.run, core.calls, core.layer_ = run, calls, obstacle["layer"]
    return core


def does(core):
    return [w[2]["does"] for w in warns(core.calls, "way_out_unseen")]


@pytest.mark.parametrize("phase", ["extract", "withdraw"])
def test_a_stand_is_told_moved_from_once_and_then_asked_about(phase):
    core = stood(phase)
    core.run(4.8)
    assert core.way_out_open_m() == 0.0 and not does(core)
    core.run(0.5)
    told = core.blocked_wait(core.now)
    assert (told["phase"], told["why"], told["limit_s"]) == (phase, "unknown", None)
    assert does(core) == ["moves"] and core.way_out_open_m() == pytest.approx(0.10)
    core.x = -0.04
    core.run(0.2)
    assert core.way_out_open_m() == pytest.approx(0.06)
    core.x = -0.11
    core.run(0.2)
    assert core.way_out_open_m() == 0.0 and core.operator_open() is None
    core.run(5.0)
    assert does(core) == ["moves", "asks"] and core.operator_open()["kind"] == "way_clear"


def test_the_question_waits_for_an_hour_and_a_no_asks_again():
    core = stood()
    core.run(11.0)
    first = core.operator_open()["serial"]
    core.run(600.0)
    assert core.operator_open()["serial"] == first and core.ms.phase == "extract"
    core.answers[first] = "reject"
    core.run(0.2)
    again = core.operator_open()["serial"]
    assert again != first and core.way_out_open_m() == 0.0
    core.answers[again] = "confirm"
    core.run(0.2)
    assert core.operator_open() is None and core.way_out_open_m() == 1.0


def test_the_question_goes_when_the_ground_is_seen_after_all():
    core = stood()
    core.run(11.0)
    assert core.operator_open() is not None
    core.layer_._limit[:] = [0.5, "ok"]
    core.run(0.1)
    assert core.out.allowed > 0.0 and core.out.requested_speed == -0.06  # it goes on at once, with no answer
    core.run(0.4)
    assert core.operator_open() is not None  # a scan or two between two unseen ones is not the end of it
    core.run(1.5)
    assert core.operator_open() is None and core.way_out_open_m() == 0.0


@pytest.mark.parametrize("seconds", [0.1, 1.0, 4.8])
def test_a_short_unseen_stand_leaves_nothing_behind(seconds):
    core = stood()
    core.run(seconds)
    core.layer_._limit[:] = [0.5, "ok"]
    core.run(3.0)
    assert not does(core) and core.operator_open() is None and core.blocked_wait(core.now) is None


def test_something_seen_there_is_told_and_nothing_is_opened():
    core = stood(why="occupied")
    core.run(30.0)
    assert core.blocked_wait(core.now)["why"] == "occupied"
    assert core.way_out_open_m() == 0.0 and not does(core) and core.operator_open() is None


def test_an_answer_from_before_something_stood_there_opens_nothing():  # Codex P2-4
    core = stood()
    core.run(11.0)
    first = core.operator_open()["serial"]
    core.layer_._limit[:] = [0.0, "occupied"]
    core.run(0.2)
    core.answers[first] = "confirm"
    assert core.operator_open() is None
    core.run(20.0)
    core.layer_._limit[:] = [0.0, "unknown"]
    core.run(1.0)
    assert core.operator_open()["serial"] != first and core.way_out_open_m() == 0.0


def test_a_stand_the_detector_doubts_now_and_then_is_still_told():  # Codex P2-5
    core = stood()
    core.hooks.truth_velocity = lambda: np.array([0.3 if round(core.now * 10) % 30 == 0 else 0.0, 0.0, 0.0])
    core.run(11.0)
    assert does(core) == ["moves", "asks"]


def test_a_stand_held_by_the_last_cap_alone_is_told_too():  # Codex P2-5
    core = stood()
    core.layer_._limit[:] = [0.5, "ok"]
    for _ in range(110):
        core.run(0.1)
        core.blocked_cap_tick(core.now, REAR, True, "unknown")
    assert does(core) == ["moves", "asks"] and core.blocked_wait(core.now)["why"] == "unknown"


def test_the_ten_seconds_before_the_first_drive_are_not_for_this_stand():  # Codex P1
    core = stood("withdraw")
    core.withdraw_guard = {"phase": "withdraw", "since": 100.0, "held": False, "checked_t": 100.0}
    core.run(30.0)
    assert core.now - core.withdraw_guard["since"] < 0.2
    core.layer_._limit[:] = [0.5, "ok"]
    core.run(5.0)
    assert core.now - core.withdraw_guard["since"] == pytest.approx(5.0, abs=0.2)  # its own wait runs on


def test_a_yes_that_did_not_free_it_is_asked_about_again():  # Codex P2-2
    core = stood()
    core.run(11.0)
    core.answers[core.operator_open()["serial"]] = "confirm"
    core.run(4.8)
    assert core.operator_open() is None and core.way_out_open_m() == 1.0
    core.run(0.5)
    assert core.operator_open() is not None


def test_a_minute_at_rest_is_recorded_and_ends_nothing():
    core = stood()
    core.run(130.0)
    assert len(warns(core.calls, "progress_stalled")) == 2 and core.ms.phase == "extract"


def test_another_phase_starts_afresh():
    core = stood()
    core.run(6.0)
    assert core.way_out_open_m() > 0.0
    core.ms.phase = "transport"
    core.trackers["transport"] = core.trackers["extract"]
    assert core.way_out_open_m() == 0.0
