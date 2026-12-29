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

from real_loop_rig import ROOT, VEH, Rig
from test_real_loop_operator_wait import Plan, at, resume, run_until, seconds
from test_real_loop_rearm import kept, rearms
from test_real_loop_wheel_start import StickyMcu
from wheel_friction import StickyWheel


class HeldMcu(StickyMcu):
    """The sticking wheels, and the board telling a stuck one for a second after it let go (``DRIVE_PART_REPORT_HOLD_MS``)."""

    told_until = None

    def state(self):
        st = super().state()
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
