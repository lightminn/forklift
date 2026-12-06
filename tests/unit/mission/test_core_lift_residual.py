"""Refusal bundle 4 item 3 (docs/plans/2026-12-07-refusal-bundle-4.md): a real raise that stands still short of its
target or past it, off the floor band, is a ``lift_target_residual`` warning and the operator check opens in residual
mode at that height; the mode and the accepted height are in the request's key, a move or the target reached drops the
request with its answer, a stale reading is never a stand, and a lift that never leaves the floor band keeps the reach
limit. The lower's conditions and the simulation are unchanged."""

import pytest

from test_core_operator_check import Failed, events, make


class Sample:
    """The real assembly's ``lift_sample()``: (value, received ns, fresh)."""

    def __init__(self, hooks, fresh=True):
        self.hooks, self.fresh, self.rx = hooks, fresh, 0

    def __call__(self):
        self.rx += 1  # a new STATE every read
        return self.hooks.lift, self.rx, self.fresh


def real(lift, *, sample=True):
    core, hooks, moved = make(lift=lift)
    core.commands.status, core.commands.mission_id = "running", "m1"
    warned = []
    hooks.warn = lambda t, kind, values, key=None: warned.append((kind, dict(values), key))
    if sample:
        hooks.lift_sample = Sample(hooks)
    return core, hooks, moved, warned


def test_a_raise_standing_short_of_the_target_opens_the_residual_check_with_a_warning():
    core, hooks, moved, warned = real(0.07)  # target 0.10
    core.lift_and_timers(5.0, 0.01)
    core.lift_and_timers(5.5, 0.01)
    assert hooks.asked == [] and warned == []  # not yet a 1 s stand
    core.lift_and_timers(6.0, 0.01)
    assert len(hooks.asked) == 1 and hooks.asked[0]["kind"] == "lifted"
    assert [w[0] for w in warned] == ["lift_target_residual"]
    values = warned[0][1]
    assert values["measured_m"] == pytest.approx(0.07) and values["target_m"] == pytest.approx(0.10)
    assert values["residual_m"] == pytest.approx(-0.03)
    hooks.answer = (1, "confirm")
    core.lift_and_timers(6.1, 0.01)
    assert moved == ["extract"]
    assert core.state["lift_accepted"]["measured_m"] == pytest.approx(0.07)


def test_a_raise_past_the_target_is_the_same_residual():
    core, hooks, moved, warned = real(0.12)
    for t in (5.0, 5.5, 6.0):
        core.lift_and_timers(t, 0.01)
    assert len(hooks.asked) == 1 and warned[0][1]["residual_m"] == pytest.approx(0.02)


def test_a_lift_that_never_leaves_the_floor_band_keeps_the_reach_limit():
    core, hooks, moved, warned = real(0.008)
    core.lift_and_timers(5.0, 0.01)
    core.lift_and_timers(14.9, 0.01)
    assert hooks.asked == [] and warned == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(15.1, 0.01)


def test_a_lift_that_never_stands_still_keeps_the_reach_limit():
    core, hooks, moved, warned = real(0.05)
    t = 5.0
    while t < 15.0:
        hooks.lift += 0.003 if int(t * 10) % 2 else -0.003  # 3 mm swings: never a 2 mm stand
        core.lift_and_timers(t, 0.01)
        t = round(t + 0.1, 3)
    assert hooks.asked == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(15.2, 0.01)


def test_a_move_off_the_accepted_stand_drops_the_request_and_its_answer():
    core, hooks, moved, warned = real(0.07)
    for t in (5.0, 5.5, 6.0):
        core.lift_and_timers(t, 0.01)
    hooks.answer = (1, "confirm")
    hooks.lift = 0.074  # 4 mm: the 2 mm stand is broken
    core.lift_and_timers(6.1, 0.01)
    assert moved == [] and events(core)[-1] == (1, "dropped:precondition")


def test_reaching_the_target_is_a_new_key_and_the_residual_answer_does_not_count():
    core, hooks, moved, warned = real(0.194, sample=True)
    core.settings["lift_target_m"] = 0.200
    for t in (5.0, 5.5, 6.0):
        core.lift_and_timers(t, 0.01)
    assert len(hooks.asked) == 1  # residual at 194 mm
    hooks.lift = 0.196  # within 5 mm of both the accepted height and the target
    hooks.answer = (1, "confirm")
    core.lift_and_timers(6.1, 0.01)
    assert moved == [] and [e for _, e in events(core)][-2:] == ["dropped:precondition", "requested"]
    assert core._operator["request"]["serial"] == 2  # noqa: SLF001
    hooks.answer = (2, "confirm")
    core.lift_and_timers(6.2, 0.01)
    assert moved == ["extract"] and "lift_accepted" not in core.state


def test_a_stale_reading_is_never_a_stand():
    core, hooks, moved, warned = real(0.07)
    hooks.lift_sample.fresh = False
    core.lift_and_timers(5.0, 0.01)
    core.lift_and_timers(14.9, 0.01)
    assert hooks.asked == [] and warned == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(15.1, 0.01)


def test_a_stale_reading_drops_an_open_residual_request():
    core, hooks, moved, warned = real(0.07)
    for t in (5.0, 5.5, 6.0):
        core.lift_and_timers(t, 0.01)
    hooks.lift_sample.fresh = False
    hooks.answer = (1, "confirm")
    core.lift_and_timers(6.1, 0.01)
    assert moved == [] and events(core)[-1] == (1, "dropped:precondition")


def test_the_watch_tick_judges_the_same_stand():
    core, hooks, moved, warned = real(0.07)
    for t in (5.0, 5.5, 6.0):
        core.lift_and_timers(t, 0.01)
    hooks.lift = 0.075
    assert core.operator_watch(6.1) is True
    assert events(core)[-1] == (1, "dropped:precondition") and core._operator["request"] is None  # noqa: SLF001


def test_the_warning_is_once_per_accepted_height():
    core, hooks, moved, warned = real(0.07)
    for t in (5.0, 5.5, 6.0, 6.1, 6.2):
        core.lift_and_timers(t, 0.01)
    assert len(warned) == 1 and len(hooks.asked) >= 1


def test_without_a_sample_hook_the_height_alone_is_read():
    core, hooks, moved, warned = real(0.07, sample=False)
    for t in (5.0, 5.5, 6.0):
        core.lift_and_timers(t, 0.01)
    assert len(hooks.asked) == 1 and warned[0][0] == "lift_target_residual"


def test_the_lower_keeps_its_floor_condition():
    core, hooks, moved, warned = real(0.03)
    core.ms.phase = "lower"
    core.lift_and_timers(5.0, 0.01)
    core.lift_and_timers(14.9, 0.01)
    assert hooks.asked == [] and warned == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(15.1, 0.01)


def test_the_simulation_is_unchanged():
    core, hooks, moved = make(real=False, lift=0.05)
    core.lift_and_timers(5.0, 0.01)
    assert moved == ["extract"] and hooks.z_reads == 1 and hooks.asked == []
