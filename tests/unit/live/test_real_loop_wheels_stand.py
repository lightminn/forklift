"""Both wheels asked to turn and neither does: held up by something on the floor, or by friction, far likelier than two parts
that broke at once. The truck stands, arms anew and goes on by itself; again and again at one place, a person is called with the
mission kept (the lead, 2026-12-29). One wheel that does not turn, and an overcurrent, end the mission as before."""

import math
from dataclasses import replace

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.wheel_start import WheelStart
from forklift_core.mcu_link.messages import FaultFlag, Mode
from forklift_core.safety.real_watch import SafetyWatch, load_watch_config

from real_loop_rig import ROOT, VEH, CuspPath, Rig
from test_real_loop_operator_wait import Plan, at, resume, run_until, seconds
from test_real_loop_rearm import kept, rearms
from test_real_loop_stop_replan import ON
from test_real_loop_wheel_start import StickyMcu
from wheel_friction import StickyWheel


class HeldMcu(StickyMcu):
    """The sticking wheels, and the board telling a stuck one for a second after it let go (``DRIVE_PART_REPORT_HOLD_MS``)."""

    told_until = None
    # A per duty of a motor that turns its wheel, and of one that stands (the truck's records: 5-20, 35-36)
    turning_a, standing_a = 12.0, 35.0

    def state(self):
        st = super().state()
        st = replace(st, current_ma=(*(round(1e3 * abs(w.duty) * (self.turning_a if w.rate else self.standing_a)) for w in self.wheels), 0, 0))
        self.told_until = self.told_until or [0, 0]
        for i, bit in enumerate((FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_STUCK_R)):
            if st.fault_flags & bit:
                self.told_until[i] = self.t_us + 1_000_000
            elif self.t_us < self.told_until[i]:
                st = replace(st, fault_flags=st.fault_flags | bit)
        return st


def going(phase="transport"):
    watch = SafetyWatch(load_watch_config(ROOT / "config/real/safety_watch.yaml"), wheel_radius_m=VEH.wheel_radius_m)
    r = at(phase, watch=watch)
    r.mcu.__class__ = HeldMcu
    r.mcu.stick(StickyWheel(0.06), StickyWheel(0.076))  # the recorded two
    r.loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev)
    seconds(r, 1.5)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running", r.loop.records[-1]
    return r


def hold(r, *which):
    for i in which:
        w = r.mcu.wheels[i]
        w.was, w.break_duty, w.motor = w.break_duty, math.inf, False


def free(r):
    for w in r.mcu.wheels:
        if not w.motor:
            w.break_duty, w.motor = w.was, True


def stands(r):
    return [x for x in r.rows if x.get("t") == "wheels_stand"]


@pytest.mark.parametrize("s", [0.04, 0.15])
def test_held_up_for_a_moment_it_drives_on_without_a_stand(s):
    r = going()
    hold(r, 0, 1)
    seconds(r, s)
    free(r)
    seconds(r, 3.0)
    assert not stands(r) and not rearms(r) and r.permit.state == ra.DRIVING and r.core.commands.status == "running"


@pytest.mark.parametrize("s", [0.5, 1.0, 2.0])
@pytest.mark.parametrize("phase", ["approach", "transport", "return_home"])
def test_both_held_up_it_stands_arms_anew_and_goes_on(phase, s):
    r = going(phase)
    was = r.loop.odom_travel
    hold(r, 0, 1)
    seconds(r, s)
    free(r)
    assert r.core.commands.status == "running", r.core.commands.end_reason
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.odom_travel > was + 0.05, 600)
    assert 1 <= len(stands(r)) <= 2 and len(rearms(r)) == len(stands(r)) and kept(r) is None
    run_until(r, lambda rec: r.core.commands.status == "idle", 40000)
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


@pytest.mark.parametrize("s", [0.5, 2.0])
def test_held_up_from_the_missions_first_start_it_goes_on(s):
    """Before the first move is proven: armed anew it begins again from its first start."""
    watch = SafetyWatch(load_watch_config(ROOT / "config/real/safety_watch.yaml"), wheel_radius_m=VEH.wheel_radius_m)
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, real_layer=True, plan=Plan(1.0, 1.4), watch=watch)
    r.mcu.__class__ = HeldMcu
    r.mcu.stick(StickyWheel(0.06), StickyWheel(0.076))
    r.loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev)
    r.rows = []
    r.loop.events = r.rows.append
    hold(r, 0, 1)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 600)
    seconds(r, s)
    free(r)
    run_until(r, lambda rec: r.loop.odom_travel > 0.05, 1500)
    assert len(stands(r)) <= 2 and len(rearms(r)) == len(stands(r)) and kept(r) is None
    run_until(r, lambda rec: r.core.commands.status == "idle", 40000)
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def test_held_up_for_good_a_person_is_called_and_the_mission_goes_on_after():
    r = going()
    hold(r, 0, 1)
    run_until(r, lambda rec: kept(r) is not None, 3000)
    assert kept(r)["reason"] == "wheels_stand" and kept(r)["left_s"] is None and len(stands(r)) == 3 and len(rearms(r)) == 2
    assert [x["n"] for x in stands(r)] == [1, 2, 3]
    seconds(r, 60.0)
    assert r.core.commands.status == "running" and len(rearms(r)) == 2  # nothing is tried under the person's hands
    free(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 600)
    run_until(r, lambda rec: r.core.commands.status == "idle", 40000)
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def held_before_a_gear_change(left_m):
    """The transport's only gear change, and the wheels held ``left_m`` before it until the loop tried thrice."""
    watch = SafetyWatch(load_watch_config(ROOT / "config/real/safety_watch.yaml"), wheel_radius_m=VEH.wheel_radius_m)
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, real_layer=True, plan=Plan(1.0, 1.4),
            watch=watch, core_options={**ON, "real_cusp_stand_release": True, "real_short_end_m": 0.02, "real_over_allowed_m": 0.01,
                          "real_cusp_end_mps": 0.06})  # come to at 6 cm/s, as in the real run (``leg_ends``)
    r.arbiter.config = replace(r.arbiter.config, auto_lease_loss="wait")
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 0.7, 0.9, -1)}
    r.mcu.__class__ = HeldMcu
    r.mcu.stick(StickyWheel(0.06), StickyWheel(0.076))
    r.rows = []
    r.loop.events = r.rows.append
    r.start()
    r.submit()

    def near(rec):
        trk = r.core.trackers.get("transport") if r.core.ms.phase == "transport" else None
        return trk is not None and int(trk.leg_index) == 0 and trk.leg_remaining_m() <= left_m

    run_until(r, near, 20000)
    hold(r, 0, 1)
    return r


def test_held_up_just_before_a_gear_change_the_next_leg_is_driven_and_nobody_is_called():
    r = held_before_a_gear_change(0.025)
    monitor = r.core.hooks.cusp_monitor()
    run_until(r, lambda rec: monitor.stop is not None, 3000)
    assert monitor.stop["reason"] == "no_progress" and [x["n"] for x in stands(r)] == [1, 2, 3]
    free(r)  # held one way only: the next leg goes the other
    run_until(r, lambda rec: r.core.commands.status == "idle", 40000)
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason
    assert [x["decision"] for x in r.loop.session.results[-1]["cusp_releases"]] == ["released"] and len(stands(r)) == 3


def test_where_the_next_leg_may_not_begin_and_no_plan_is_left_a_person_is_called_as_before(monkeypatch):
    """Codex 2027-01-02: past the gear change's acceptance, its plans at the place used up: the stand ended the mission there,
    where a person had been asked and it had gone on."""
    r = held_before_a_gear_change(0.045)
    monkeypatch.setattr(r.core, "stop_replan", lambda *a, **k: False)
    run_until(r, lambda rec: kept(r) is not None or r.core.commands.status != "running", 3000)
    assert r.core.commands.status == "running", r.core.commands.end_reason
    assert kept(r)["reason"] == "wheels_stand" and len(stands(r)) == 3
    resume(r)  # looked at, and held up yet: three tries again, as at any other place
    run_until(r, lambda rec: kept(r) is None, 1000)
    run_until(r, lambda rec: kept(r) is not None or r.core.commands.status != "running", 3000)
    assert r.core.commands.status == "running" and [x["n"] for x in stands(r)] == [1, 2, 3, 1, 2, 3], stands(r)
    free(r)
    resume(r)
    run_until(r, lambda rec: r.core.commands.status == "idle", 40000)
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def test_held_up_there_for_good_a_person_is_called(monkeypatch):
    r = held_before_a_gear_change(0.025)
    run_until(r, lambda rec: kept(r) is not None or r.core.commands.status != "running", 6000)
    assert r.core.commands.status == "running" and kept(r)["reason"] == "wheels_stand", r.core.commands.end_reason


def test_a_place_driven_on_from_does_not_count_at_the_next():
    r = going()
    for _ in range(4):
        was, n = r.loop.odom_travel, len(stands(r))
        hold(r, 0, 1)
        run_until(r, lambda rec: len(stands(r)) > n, 600)
        free(r)
        run_until(r, lambda rec: r.loop.odom_travel > was + 0.05 or r.core.ms.phase != "transport", 1500)
        if r.core.ms.phase != "transport":
            break
    assert len(stands(r)) >= 3 and {x["n"] for x in stands(r)} == {1} and kept(r) is None


@pytest.mark.parametrize("wheel", [0, 1])
def test_one_wheel_that_does_not_turn_ends_it_as_before(wheel):
    r = going()
    hold(r, wheel)
    run_until(r, lambda rec: r.core.commands.status != "running" or stands(r), 600)
    assert not stands(r) and r.core.commands.status != "running"
    assert "wheel" in r.core.commands.end_reason, r.core.commands.end_reason


@pytest.mark.parametrize("s", [0.1, 0.17, 0.25])
def test_an_encoder_that_stopped_beside_a_wheel_held_for_a_moment_is_no_stand_of_both(s):
    """The one motor's current says it turns: the truck drives on that side and the odometry does not see it (Codex)."""
    r = going()
    r.mcu.wheels[0].encoder = False
    hold(r, 1)
    seconds(r, s)
    free(r)
    run_until(r, lambda rec: r.core.commands.status != "running" or stands(r), 600)
    assert not stands(r) and "wheel" in r.core.commands.end_reason, r.core.commands.end_reason


def test_both_encoders_that_stopped_are_no_stand_of_the_wheels():
    r = going()
    for w in r.mcu.wheels:
        w.encoder = False
    run_until(r, lambda rec: r.core.commands.status != "running" or stands(r), 600)
    assert not stands(r) and "wheel" in r.core.commands.end_reason, r.core.commands.end_reason


@pytest.mark.parametrize("told", ["not_valid", "none"])
def test_with_no_current_to_go_by_the_counts_say_it(told):
    r = going()
    if told == "none":
        r.mcu.turning_a = r.mcu.standing_a = 0.0
    else:
        r.mcu.turning_a = r.mcu.standing_a = 12.0
        r.mcu.faults |= FaultFlag.CURRENT_SENSE_INVALID
    was = r.loop.odom_travel
    hold(r, 0, 1)
    seconds(r, 0.5)
    free(r)
    r.mcu.faults &= ~FaultFlag.CURRENT_SENSE_INVALID  # the board is armed by a mission with its current sense only, as ever
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.odom_travel > was + 0.05, 600)
    assert stands(r) and r.core.commands.status == "running"


@pytest.mark.parametrize("late_ms", [60, 200, 350])
def test_a_late_cycle_as_they_stand_does_not_end_it(late_ms):
    """The command ran out in the same moment: one arming anew for both."""
    r = going()
    was = r.loop.odom_travel
    hold(r, 0, 1)
    for _ in range(100):
        r.tick()
        if max((w._stuck or [0.0])[0] for w in r.mcu.wheels) >= 0.14:  # noqa: SLF001
            break
    step, r.step_ns = r.step_ns, late_ms * 1_000_000
    r.tick()
    r.step_ns = step
    seconds(r, 0.3)
    free(r)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.odom_travel > was + 0.05, 1500)
    assert r.core.commands.status == "running" and kept(r) is None


@pytest.mark.parametrize("after_s", [0.1, 0.5, 0.9])
def test_a_gap_of_the_boards_cycle_after_the_stand_ends_nothing(after_s):
    r = going()
    hold(r, 0, 1)
    run_until(r, lambda rec: stands(r), 600)
    seconds(r, after_s)
    r.mcu.faults |= FaultFlag.ENCODER_GAP
    r.tick(3)
    r.mcu.faults &= ~FaultFlag.ENCODER_GAP
    free(r)
    run_until(r, lambda rec: r.core.commands.status == "idle", 40000)
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def test_what_was_taken_for_a_stand_is_in_the_record_and_no_break_of_the_replays():
    import gate_replay

    r = going()
    n = len(r.rows)
    hold(r, 0, 1)
    seconds(r, 0.5)
    free(r)
    seconds(r, 3.0)
    rows = [x for x in r.rows[n:] if x.get("t") == "state"]
    told = [x for x in rows if x["faults"] & int(FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_STUCK_R)]
    assert told and all(x["stood"] & x["faults"] == x["stood"] != 0 for x in told)
    assert gate_replay.odom_breaks(rows) == []
    assert gate_replay.odom_breaks([{**x, "stood": 0} for x in rows])


def test_an_overcurrent_of_the_held_wheels_ends_it_as_before():
    r = going()
    hold(r, 0, 1)
    for _ in range(600):
        r.tick()
        if stands(r):
            break
    r.mcu.trip(Mode.FAULT, FaultFlag.OVERCURRENT_L)
    seconds(r, 2.0)
    assert r.core.commands.status != "running" and not rearms(r)
