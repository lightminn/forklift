"""Refusal bundle 4 item 3 (docs/plans/2026-12-07-refusal-bundle-4.md): a real raise that stands still short of its
target or past it, off the floor band, is a ``lift_target_residual`` warning and the operator check opens in residual
mode at that height; the mode and the accepted height are in the request's key, a move or the target reached drops the
request with its answer, a stale reading is never a stand, and a lift that never leaves the floor band keeps the reach
limit. The stand is observed (distinct STATEs by receipt, no unobserved gap, from the oldest receipt to the newest's
earliest acquisition); the accepted height rides with the load. The lower's conditions and the simulation are
unchanged."""

import pytest

from forklift_core.mission import baseline
from forklift_core.mission.core import MissionCore
from test_core_operator_check import Failed, events, make

DELAY_S = 0.01  # each STATE's delay bound


class Sample:
    """The real assembly's ``lift_sample()``: (value, receipt s on the loop's clock, delay bound s, fresh, low, high)
    -- a new read at each tick's time; ``between`` adds an earlier STATE of the same read (its extremes)."""

    def __init__(self, hooks, fresh=True, delay=DELAY_S):
        self.hooks, self.fresh, self.delay, self.between = hooks, fresh, delay, None

    def __call__(self):
        v = self.hooks.lift
        lifts = [v] if self.between is None else [v, self.between]
        return v, self.hooks.now, self.delay, self.fresh, min(lifts), max(lifts)


def real(lift, *, sample=True):
    core, hooks, moved = make(lift=lift)
    core.commands.status, core.commands.mission_id = "running", "m1"
    warned = []
    hooks.warn = lambda t, kind, values, key=None: warned.append((kind, dict(values), key))
    hooks.now = 0.0
    if sample:
        hooks.lift_sample = Sample(hooks)
    return core, hooks, moved, warned


def tick(core, hooks, t):
    hooks.now = t
    core.lift_and_timers(t, 0.01)


def run(core, hooks, t0, t1, step=0.05):
    """Ticks (and a STATE each) from t0 to t1 inclusive."""
    n = int(round((t1 - t0) / step))
    for i in range(n + 1):
        tick(core, hooks, round(t0 + i * step, 6))


def stand(core, hooks):
    """A 1 s observed stand from 5.0: the request opens at 6.05 (6.05 - 0.01 - 5.0 >= 1.0)."""
    run(core, hooks, 5.0, 6.05)


def test_a_raise_standing_short_of_the_target_opens_the_residual_check_with_a_warning():
    core, hooks, moved, warned = real(0.07)  # target 0.10
    run(core, hooks, 5.0, 6.0)
    assert hooks.asked == [] and warned == []  # not yet a 1 s observed stand
    tick(core, hooks, 6.05)
    assert len(hooks.asked) == 1 and hooks.asked[0]["kind"] == "lifted"
    assert [w[0] for w in warned] == ["lift_target_residual"]
    values = warned[0][1]
    assert values["measured_m"] == pytest.approx(0.07) and values["target_m"] == pytest.approx(0.10)
    assert values["residual_m"] == pytest.approx(-0.03)
    hooks.answer = (1, "confirm")
    tick(core, hooks, 6.1)
    assert moved == ["extract"]
    assert core.state["lift_accepted"]["measured_m"] == pytest.approx(0.07)
    assert core.lift_accepted_m == pytest.approx(0.07)


def test_a_raise_past_the_target_is_the_same_residual():
    core, hooks, moved, warned = real(0.12)
    stand(core, hooks)
    assert len(hooks.asked) == 1 and warned[0][1]["residual_m"] == pytest.approx(0.02)


def test_an_unobserved_gap_is_not_a_stand():
    core, hooks, moved, warned = real(0.07)
    tick(core, hooks, 5.0)
    tick(core, hooks, 6.2)  # the same height 1.2 s later, nothing received between (Codex r4 P2-2)
    tick(core, hooks, 6.25)
    assert hooks.asked == [] and warned == []
    run(core, hooks, 6.3, 7.25)
    assert len(hooks.asked) == 1  # a stand observed from 6.2 on


def test_a_state_moving_inside_one_read_breaks_the_stand():
    core, hooks, moved, warned = real(0.07)
    run(core, hooks, 5.0, 5.6)
    hooks.lift_sample.between = 0.075  # one read: an earlier STATE 5 mm up, the newest back at 70 mm (Codex r5 P2-1)
    tick(core, hooks, 5.65)
    hooks.lift_sample.between = None
    run(core, hooks, 5.7, 6.65)
    assert hooks.asked == [] and warned == []  # the stand restarted after that read
    run(core, hooks, 6.7, 6.75)
    assert len(hooks.asked) == 1


def test_a_reading_without_a_delay_bound_is_never_a_stand():
    core, hooks, moved, warned = real(0.07)
    hooks.lift_sample.delay = None
    run(core, hooks, 5.0, 14.9, step=0.1)
    assert hooks.asked == [] and warned == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        tick(core, hooks, 15.1)


def test_a_lift_that_never_leaves_the_floor_band_keeps_the_reach_limit():
    core, hooks, moved, warned = real(0.008)
    run(core, hooks, 5.0, 14.9, step=0.1)
    assert hooks.asked == [] and warned == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        tick(core, hooks, 15.1)


def test_a_stand_that_was_in_the_floor_band_is_not_a_residual_stand():
    core, hooks, moved, warned = real(0.0115)
    run(core, hooks, 5.0, 6.5)
    hooks.lift = 0.0125  # 1 mm up out of the band: the stand still holds readings inside it (Codex r6 P3)
    tick(core, hooks, 6.55)
    assert hooks.asked == [] and warned == []


def test_a_recovery_restored_at_start_drops_the_accepted_height():
    core, hooks, moved, warned = real(0.07)
    stand(core, hooks)
    hooks.answer = (1, "confirm")
    tick(core, hooks, 6.1)
    core.cargo.field_recovery = True
    core.restore_field_recovery(7.0)
    assert core.lift_accepted_m is None  # Codex r6 P3


def test_without_a_delay_bound_the_target_still_counts():
    core, hooks, moved, warned = real(0.10)
    hooks.lift_sample.delay = None
    tick(core, hooks, 5.0)
    assert len(hooks.asked) == 1 and warned == []  # Codex r6 P2: the target mode does not need the bound


def test_a_lift_that_never_stands_still_keeps_the_reach_limit():
    core, hooks, moved, warned = real(0.05)
    t = 5.0
    while t < 15.0:
        hooks.lift += 0.003 if int(round(t * 10)) % 2 else -0.003  # 3 mm swings: never a 2 mm stand
        tick(core, hooks, t)
        t = round(t + 0.1, 3)
    assert hooks.asked == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        tick(core, hooks, 15.2)


def test_a_move_off_the_accepted_stand_drops_the_request_and_its_answer():
    core, hooks, moved, warned = real(0.07)
    stand(core, hooks)
    hooks.answer = (1, "confirm")
    hooks.lift = 0.074  # 4 mm: the 2 mm stand is broken
    tick(core, hooks, 6.1)
    assert moved == [] and events(core)[-1] == (1, "dropped:precondition")


def test_reaching_the_target_is_a_new_key_and_the_residual_answer_does_not_count():
    core, hooks, moved, warned = real(0.194, sample=True)
    core.settings["lift_target_m"] = 0.200
    stand(core, hooks)
    assert len(hooks.asked) == 1  # residual at 194 mm
    hooks.lift = 0.196  # within 5 mm of both the accepted height and the target
    hooks.answer = (1, "confirm")
    tick(core, hooks, 6.1)
    assert moved == [] and [e for _, e in events(core)][-2:] == ["dropped:precondition", "requested"]
    assert core._operator["request"]["serial"] == 2  # noqa: SLF001
    hooks.answer = (2, "confirm")
    tick(core, hooks, 6.15)
    assert moved == ["extract"] and "lift_accepted" not in core.state and core.lift_accepted_m is None


def test_a_stale_reading_is_never_a_stand():
    core, hooks, moved, warned = real(0.07)
    hooks.lift_sample.fresh = False
    run(core, hooks, 5.0, 14.9, step=0.1)
    assert hooks.asked == [] and warned == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        tick(core, hooks, 15.1)


def test_a_stale_reading_drops_an_open_residual_request():
    core, hooks, moved, warned = real(0.07)
    stand(core, hooks)
    hooks.lift_sample.fresh = False
    hooks.answer = (1, "confirm")
    tick(core, hooks, 6.1)
    assert moved == [] and events(core)[-1] == (1, "dropped:precondition")


def test_the_watch_tick_judges_the_same_stand():
    core, hooks, moved, warned = real(0.07)
    stand(core, hooks)
    hooks.lift = 0.075
    hooks.now = 6.1
    assert core.operator_watch(6.1) is True
    assert events(core)[-1] == (1, "dropped:precondition") and core._operator["request"] is None  # noqa: SLF001


def test_the_warning_is_once_per_accepted_height():
    core, hooks, moved, warned = real(0.07)
    run(core, hooks, 5.0, 6.3)
    assert len(warned) == 1 and len(hooks.asked) >= 1


def test_without_a_sample_hook_only_the_target_counts():
    core, hooks, moved, warned = real(0.07, sample=False)
    run(core, hooks, 5.0, 14.9, step=0.1)
    assert hooks.asked == [] and warned == []  # no receipt: never a residual stand (Codex r4 P2-2)
    with pytest.raises(Failed, match="Lift did not reach its position"):
        tick(core, hooks, 15.1)


def test_the_accepted_height_rides_with_the_load_and_goes_with_it():
    core, hooks, moved, warned = real(0.07)
    stand(core, hooks)
    hooks.answer = (1, "confirm")
    tick(core, hooks, 6.1)
    acc = core.cargo.lift_accepted
    assert acc["mission_id"] == "m1" and acc["measured_m"] == pytest.approx(0.07)
    core.cargo.on_transition("lift", "extract", None)  # carried: kept for a loaded restart
    assert core.lift_accepted_m == pytest.approx(0.07)
    core.cargo.on_transition("lower", "withdraw", None)  # on the floor, the forks hold no load
    assert core.lift_accepted_m is None and core.cargo.lift_accepted is None


@pytest.mark.parametrize("empties", [lambda c: c.recovered(), lambda c: c.invalidate("dropped")])
def test_a_recovery_or_an_unknown_load_drops_the_accepted_height(empties):
    core, hooks, moved, warned = real(0.07)
    stand(core, hooks)
    hooks.answer = (1, "confirm")
    tick(core, hooks, 6.1)
    assert core.lift_accepted_m == pytest.approx(0.07)
    empties(core.cargo)  # Codex r5 P2-2: a field recovery empties the forks; a failed pallet check loses the load
    assert core.lift_accepted_m is None


def test_the_records_are_the_missions_and_the_raised_stages_rule_is_untouched():
    assert {"lift_target_residual", "lift_accepted"} <= set(baseline.MISSION_KEYS["state"])
    assert MissionCore.LIFT_STILL_S == 0.2  # the raised stages' own stand (Codex r4 P2-1)
    assert MissionCore.LIFT_RESIDUAL_STILL_S == 1.0


def test_the_lower_keeps_its_floor_condition():
    core, hooks, moved, warned = real(0.03)
    core.ms.phase = "lower"
    run(core, hooks, 5.0, 14.9, step=0.1)
    assert hooks.asked == [] and warned == []
    with pytest.raises(Failed, match="Lift did not reach its position"):
        tick(core, hooks, 15.1)


def test_the_simulation_is_unchanged():
    core, hooks, moved = make(real=False, lift=0.05)
    core.lift_and_timers(5.0, 0.01)
    assert moved == ["extract"] and hooks.z_reads == 1 and hooks.asked == []
