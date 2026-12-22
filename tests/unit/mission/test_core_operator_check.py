"""Sim-to-real 4d-2b-1: the real truck's operator confirmations at lift and lower, their request contract, and no
automatic pocket retrace (docs/design/2026-11-11-p05-truth-audit.md 4-3)."""

from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.mission.core import MissionCore
from forklift_core.mission.state import MissionState


class Failed(RuntimeError):
    pass


class Hooks:
    def __init__(self, lift=0.0, answer=None):
        self.lift, self.answer, self.asked, self.z_reads = lift, answer, [], 0

    def require(self, ok, reason):
        if not ok:
            raise Failed(reason)

    def lift_position(self):
        return self.lift

    def operator_check(self, request):
        self.asked.append(request)
        return self.answer(request) if callable(self.answer) else self.answer

    def pallet_z(self):
        self.z_reads += 1
        return 0.1


def make(phase="lift", *, real=True, lift=0.0, answer=None):
    hooks = Hooks(lift, answer)
    ms = MissionState(phase=phase, phase_started=0.0)
    opts = SimpleNamespace(drive_geometry=None, command_accel_mps2=0.8, real_vehicle=real)
    core = MissionCore(ms, state={"transitions": []}, obstacle=None, slam=None, pocket={"check": None}, paths={},
                       trackers={}, geometry=None,
                       settings={"lift_target_m": 0.10, "lift_rate_mps": 0.05, "steering_command_rate_rad_s": 1.0},
                       pallet_geometry=None, hooks=hooks, near=None, options=opts)
    moved = []
    core.transition = lambda to, t: moved.append(to) or setattr(ms, "phase", to)
    return core, hooks, moved


def events(core):
    return [(e["serial"], e["event"]) for e in core.state.get("operator_checks", [])]


def test_lift_waits_for_the_lift_then_for_the_operator_and_never_reads_truth():
    core, hooks, moved = make(lift=0.05)
    core.lift_and_timers(5.0, 0.01)
    assert moved == [] and hooks.asked == []  # the lift has not reached: the motion stage
    hooks.lift = 0.098
    core.lift_and_timers(6.0, 0.01)
    assert moved == [] and len(hooks.asked) == 1 and events(core) == [(1, "requested")]
    req = hooks.asked[0]
    assert (req["kind"], req["phase"], req["serial"]) == ("lifted", "lift", 1)
    hooks.answer = (1, "confirm")
    core.lift_and_timers(6.1, 0.01)
    assert moved == ["extract"] and hooks.z_reads == 0
    assert events(core)[-1] == (1, "confirm")


def test_a_lift_that_never_reaches_ends_the_mission_after_the_reach_limit():
    core, hooks, _ = make(lift=0.005)  # in the floor band (bundle 4: a stand above it is the residual mode)
    core.lift_and_timers(5.0, 0.01)
    core.lift_and_timers(14.9, 0.01)
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(15.1, 0.01)


def test_the_reach_limit_ends_the_mission_not_the_session():
    from forklift_core.mission.failures import MISSION, classify

    for reason in ("Lift did not reach its position", "Pallet was not lifted (operator)",
                   "Pallet did not settle onto destination floor (operator)"):
        assert classify(reason, strict=True) == MISSION


def test_the_reach_timer_is_the_current_missions_and_work_time_only():
    core, hooks, _ = make(lift=0.005)
    core.lift_and_timers(5.0, 0.01)  # m1 starts waiting for the lift
    core.commands.mission_id, core.commands.mission_gen = "m2", core.commands.mission_gen + 1
    core.lift_and_timers(100.0, 0.01)  # m2's first look: its own timer, not m1's
    core.lift_and_timers(109.0, 0.01)
    core.commands.pauses = [[109.5, 200.0]]  # a pause inside the wait does not count
    core.lift_and_timers(200.5, 0.01)
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(201.5, 0.01)


def test_the_operator_wait_has_no_limit_and_a_reject_ends_the_mission():
    core, hooks, moved = make(lift=0.1)
    for t in (5.0, 100.0, 1000.0):
        core.lift_and_timers(t, 0.01)
    assert moved == [] and len(hooks.asked) == 3  # polled, never answered
    hooks.answer = (1, "reject")
    with pytest.raises(Failed, match=r"Pallet was not lifted \(operator\)"):
        core.lift_and_timers(1001.0, 0.01)


@pytest.mark.parametrize("answer", [None, True, "confirm", (2, "confirm"), (1, "yes"), (1, None), ("1", "confirm"),
                                    (True, "confirm"), (1.0, "confirm")])
def test_only_the_current_serial_and_a_confirm_or_reject_count(answer):
    core, hooks, moved = make(lift=0.1, answer=answer)
    core.lift_and_timers(5.0, 0.01)
    core.lift_and_timers(5.1, 0.01)
    assert moved == [] and core._operator["answer"] is None  # noqa: SLF001


def test_a_broken_precondition_drops_the_request_and_its_answer():
    core, hooks, moved = make(lift=0.1)
    core.lift_and_timers(5.0, 0.01)  # requested (serial 1)
    hooks.lift = 0.08  # sagged 20 mm while waiting
    core.lift_and_timers(5.1, 0.01)
    assert events(core)[-1] == (1, "dropped:precondition")
    hooks.answer = (1, "confirm")  # a late confirm of the dropped request
    hooks.lift = 0.1
    core.lift_and_timers(5.2, 0.01)
    assert moved == [] and events(core)[-1] == (2, "requested")  # a new request; the old answer does not count
    hooks.answer = (2, "confirm")
    core.lift_and_timers(5.3, 0.01)
    assert moved == ["extract"]


def test_a_lower_reject_ends_the_mission_at_once_and_asking_again_drops_a_pending_request():
    core, hooks, moved = make("lower", lift=0.0)
    core.lift_and_timers(5.0, 0.01)
    assert core.operator_request_again(5.05) is True  # e.g. the console lost the request: a fresh serial
    hooks.answer = (1, "confirm")  # the dropped serial's answer does not count
    core.lift_and_timers(5.1, 0.01)
    assert moved == [] and [e for _, e in events(core)] == ["requested", "dropped:again", "requested"]
    hooks.answer = (2, "reject")
    with pytest.raises(Failed, match=r"Pallet did not settle onto destination floor \(operator\)"):
        core.lift_and_timers(5.2, 0.01)
    fresh, _, _ = make("lower")
    assert fresh.operator_request_again(1.0) is False  # nothing open


def test_a_new_phase_or_generation_is_a_new_request():
    core, hooks, _ = make(lift=0.1)
    core.lift_and_timers(5.0, 0.01)
    core.commands.mission_gen += 1  # a pause and resume
    core.lift_and_timers(5.1, 0.01)
    assert [s for s, e in events(core) if e == "requested"] == [1, 2]
    assert core.operator_request_again(5.2) is True and core._operator["request"]["serial"] == 3  # noqa: SLF001


def test_the_simulation_judges_lift_and_lower_on_truth_as_before():
    core, hooks, moved = make(real=False, lift=0.0)
    core.lift_and_timers(5.0, 0.01)
    assert moved == ["extract"] and hooks.z_reads == 1 and hooks.asked == []
    core, hooks, moved = make("lower", real=False, lift=0.0)
    hooks.pallet_z = lambda: 0.0
    core.lift_and_timers(5.0, 0.01)
    assert moved == ["withdraw"] and hooks.asked == []


def test_the_real_truck_never_assumes_the_retrace_premise():
    core, _, _ = make()
    core.cargo.on_insert_start((0.0, 0.0, 0.0))
    assert core.cargo.trace_valid is False
    sim, _, _ = make(real=False)
    sim.cargo.on_insert_start((0.0, 0.0, 0.0))
    assert sim.cargo.trace_valid is True


def test_a_real_recover_lower_fails_before_any_truth_height():
    core, hooks, _ = make("recover_lower", lift=0.0)
    failed = []
    core.recovery_failed = lambda t, why: failed.append(why)
    core.commands.status = "recovering"
    core.cargo.trace_valid = False
    from forklift_core.mission.core import RECOVERY_LOWER_MIN_S

    core.recovery_timers(RECOVERY_LOWER_MIN_S + 0.1)
    assert failed == ["trace_invalid"] and hooks.z_reads == 0


def test_a_mission_end_clears_the_request_and_keeps_the_serial_and_the_records_go_with_the_mission():
    from forklift_core.mission import baseline

    core, hooks, _ = make(lift=0.1)
    core.lift_and_timers(5.0, 0.01)
    core._operator.update(request=None, answer=None, motion_since=None, motion_key=None)  # noqa: SLF001 what end_reset does
    assert core._operator["serial"] == 1  # noqa: SLF001
    owned = [k for group in baseline.MISSION_OWNED.values() for k in group] if isinstance(
        getattr(baseline, "MISSION_OWNED", None), dict) else None
    source = Path(baseline.__file__).read_text(encoding="utf-8")
    assert '"operator_checks"' in source and (owned is None or "operator_checks" in owned)


def test_end_reset_clears_the_operator_request():
    import inspect

    src = inspect.getsource(MissionCore.end_reset)
    assert "self._operator.update(request=None, answer=None, motion_since=None, motion_key=None)" in src


def s10_core(*, on=True):
    core, hooks, moved = make(lift=0.1)
    core.options.s10_stop_at_lift = on
    core.commands.status, core.commands.mission_id = "running", "m1"
    core.state["planning_target_source"] = "operator_input"
    core.cargo.relation, core.cargo.load = "constrained", "acquiring"
    core.lift_and_timers(5.0, 0.01)  # the request
    hooks.answer = (1, "confirm")
    return core, hooks, moved


def test_s10_stops_at_the_carry_height_once_without_extract_or_a_delivery_verdict():
    """Design 2026-11-19-known-pallet-start 3: the confirm tick carries the pallet, signals a control stop for this
    tick and ends the mission recovery_required/s10_lifted once; no extract (its obstacle memory change) follows."""
    core, hooks, moved = s10_core()
    assert core.lift_and_timers(5.1, 0.01) is False  # no delivery verdict
    assert moved == [] and core.ms.phase == "lift"
    assert (core.cargo.relation, core.cargo.load) == ("carrying", "confirmed")
    assert core.state["s10_end"] == {"time_s": 5.1, "lift_m": 0.1, "pallet_source": "operator_input"}
    assert core.take_s10_stop() == 5.1 and core.take_s10_stop() is None  # read once, in the confirm tick
    cmds = core.commands
    assert (cmds.status, cmds.end_reason) == ("recovery_required", "s10_lifted")
    ends = [e for e in cmds.log if e.get("command") == "end"]
    assert len(ends) == 1
    asked = len(hooks.asked)
    core.lift_and_timers(5.2, 0.01)
    core.lift_and_timers(20.0, 0.01)
    assert len(hooks.asked) == asked and "s10_end" in core.state and core.state["s10_end"]["time_s"] == 5.1
    assert [e for e in cmds.log if e.get("command") == "end"] == ends and core.take_s10_stop() is None


def test_s10_off_lifts_into_extract_as_before():
    core, hooks, moved = s10_core(on=False)
    core.lift_and_timers(5.1, 0.01)
    assert moved == ["extract"] and "s10_end" not in core.state and core.take_s10_stop() is None
    assert core.commands.status == "running"


def test_s10_keeps_the_reject_and_the_reach_limit():
    core, hooks, moved = s10_core()
    hooks.answer = (1, "reject")
    with pytest.raises(Failed, match="Pallet was not lifted"):
        core.lift_and_timers(5.1, 0.01)
    core, hooks, moved = make(lift=0.005)
    core.options.s10_stop_at_lift = True
    core.commands.status = "running"
    core.lift_and_timers(5.0, 0.01)
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(15.1, 0.01)


# --- the lift held for want of a fresh SLAM pose (lead 2026-12-23) -----------------------------------------------------
def held(core, spans):
    """The loop's word tick by tick at 0.1 s: held inside ``spans``."""
    end = round(10 * max(b for _, b in spans)) + 1
    for k in range(50, end + 1):
        t = k / 10
        core.lift_stale_tick(t, any(a <= t < b for a, b in spans))


def test_the_time_the_lift_was_held_for_the_slam_is_no_reach_time():
    core, hooks, _ = make(lift=0.005)
    core.lift_and_timers(5.0, 0.01)
    held(core, [(6.0, 9.0), (11.0, 13.0)])  # 5 s of it held
    core.lift_and_timers(19.9, 0.01)  # 14.9 s on the clock, 9.9 s to move
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(20.1, 0.01)


def test_a_lift_held_for_over_30_s_in_all_ends_on_the_slam_pose_not_on_the_lift():
    from forklift_core.mission.failures import MISSION, classify

    core, hooks, _ = make(lift=0.005)
    core.lift_and_timers(5.0, 0.01)
    held(core, [(5.0 + 5 * k, 9.0 + 5 * k) for k in range(8)])  # 4 s of every 5
    core.lift_and_timers(34.0, 0.01)  # 24 s held
    with pytest.raises(Failed, match="SLAM position too old"):
        core.lift_and_timers(44.1, 0.01)  # about 7 s to move
    assert classify("SLAM position too old: the lift was held for it", strict=True) == MISSION


def test_a_stage_keeps_only_its_own_held_time():
    core, hooks, _ = make(lift=0.005)
    core.lift_and_timers(5.0, 0.01)
    held(core, [(6.0, 9.0)])
    core.ms.phase_started = 50.0  # the next stage
    core.lift_and_timers(55.0, 0.01)
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(65.1, 0.01)


def test_the_held_time_is_closed_before_the_limit_is_read():
    """Codex r1 P2-3: the loop says a tick was held at its end, so the tick that comes back is judged first."""
    core, hooks, _ = make(lift=0.005)
    core.lift_and_timers(5.0, 0.01)
    for k in range(10):
        core.lift_stale_tick(15.0 + k / 10, True)
    core.lift_and_timers(16.0, 0.01)  # 11 s on the clock, the last of them held
    core.lift_stale_tick(16.0, False)
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(16.2, 0.01)


def test_the_30_s_are_the_stages_from_its_beginning():
    """Codex r1 P2-4: held already before the reach time began (the ramp's 4.5 s) counts; past it the end says so."""
    core, hooks, _ = make(lift=0.005)
    core.ms.phase_started = 0.0
    for k in range(41):
        core.lift_stale_tick(k / 10, k < 40)
    core.lift_and_timers(5.0, 0.01)
    held(core, [(5.0 + 5 * k, 9.0 + 5 * k) for k in range(7)])  # 28 s, 32 in all
    with pytest.raises(Failed, match="SLAM position too old"):
        core.lift_and_timers(39.1, 0.01)


def test_the_ramps_own_time_is_not_counted_while_held():
    """Codex r2 P2-4: 4 s of the first 4.5 held is no ramp yet, so the reach time begins later."""
    core, hooks, _ = make(lift=0.005)
    core.ms.phase_started = 0.0
    for k in range(42):
        core.lift_stale_tick(k / 10, k < 40)
    core.lift_and_timers(5.0, 0.01)
    assert core._operator["motion_since"] is None  # 1 s to move so far
    core.lift_and_timers(8.6, 0.01)
    core.lift_and_timers(18.5, 0.01)
    with pytest.raises(Failed, match="Lift did not reach its position"):
        core.lift_and_timers(18.7, 0.01)
