"""DEGRADE's creep floor and the steering-stuck warning (lead 2026-12-07): in the open loop a crept speed whose duty is
below the duty that starts the wheels stands the truck still while the steering waits -- the creep never asks less
than wheel_feedforward.start_duty (bounded by the duty cap), and a steering error above the creep threshold that does
not shrink for 2 s is warned once while the drive goes on at the creep speed. The closed loop is unchanged."""

import math
from dataclasses import replace

import pytest

from forklift_core.control.speed_chain import CREEP_FACTOR, creep
from forklift_core.live import real_teleop as rt
from test_teleop_bridge_cycle import VEH, Rig
from test_teleop_bridge_degrade import KFF, DegradeMcu, armed, parts

START = rt.open_loop_start_duty(VEH)
# 0.6 of the stick: with the 0.5 m/s teleop cap (2026-12-08) a quarter of the full stick is already above the start
# duty, so the floor would have nothing to lift (Codex #869 r2 P2); a quarter of 0.6 is below it
TURN = {"speed_ratio": 0.6, "curvature_ratio": 1.0}


class StuckSteerMcu(DegradeMcu):
    """The steering motor does not move: the measured angle stays where it was, whatever the DRIVE asks."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.hold_q: float | None = 0.0

    def receive(self, msg, seq):
        super().receive(msg, seq)
        if self.hold_q is not None:
            self.q = self.hold_q


# The teleop creep is off on the truck since 2026-12-08 (teleop_creep_threshold_rad 10); the floor is still the
# creep's when a vehicle file turns it on, so these tests turn it on at the AUTO threshold.
CREEP_VEH = replace(VEH, steering_control={**VEH.steering_control, "teleop_creep_threshold_rad": 0.05})


def drig(*, mcu=None, duty_cap=0.30, start_duty=START, veh=CREEP_VEH):
    return Rig(mcu=mcu or DegradeMcu(), arbiter_kw={"speed_unmeasured_ok": True}, veh=veh,
               bridge_kw={"parts": parts(), "kff": KFF, "duty_cap": duty_cap, "start_duty": start_duty})


def max_duty(drives):
    return max(KFF * max(abs(d.left_wheel_rad_s), abs(d.right_wheel_rad_s)) for d in drives)


def last_nonzero(r, since, n=20):
    d = r.nonzero_sent(since)
    assert d, r.recs[-1]
    return d[-n:]


# --- the chain function ------------------------------------------------------------------------------------------
def test_creep_is_unchanged_below_the_threshold_and_without_a_floor():
    assert creep(0.4, 0.01, 0.05, floor_mps=0.2) == 0.4
    assert creep(0.4, 0.2, 0.05) == pytest.approx(0.4 * CREEP_FACTOR)


def test_the_floor_lifts_the_crept_speed_never_above_the_target():
    assert creep(0.4, 0.2, 0.05, floor_mps=0.2) == pytest.approx(0.2)
    assert creep(-0.4, 0.2, 0.05, floor_mps=0.2) == pytest.approx(-0.2)  # the sign kept
    assert creep(0.1, 0.2, 0.05, floor_mps=0.2) == pytest.approx(0.1)  # not above what was asked
    assert creep(0.0, 0.2, 0.05, floor_mps=0.2) == 0.0
    assert creep(2.0, 0.2, 0.05, floor_mps=0.2) == pytest.approx(2.0 * CREEP_FACTOR)  # a quarter above the floor


def test_a_nan_steering_error_does_not_creep_as_before():
    """Codex kff r2 P2-3: the mission core's NaN steering keeps its old answer, floor or not."""
    assert creep(0.4, math.nan, 0.05) == 0.4
    assert creep(0.4, math.nan, 0.05, floor_mps=0.2) == 0.4


def test_the_vehicle_file_carries_the_start_duty_as_an_assumption():
    assert START == pytest.approx(0.06)
    assert VEH.provenance["wheel_feedforward"]["measured"] is False


# --- the bridge in a DEGRADE session -----------------------------------------------------------------------------
def test_a_stuck_steering_creeps_at_the_start_duty_not_below():
    r = armed(drig(mcu=StuckSteerMcu(), start_duty=START))
    n = len(r.sent)
    r.run(100, teleop=TURN)
    assert max_duty(last_nonzero(r, n)) >= START - 1e-3


def test_without_the_floor_the_quarter_stays_below_the_start_duty():
    """The case the floor is for: the plain quarter's duty would not start the wheels."""
    r = armed(drig(mcu=StuckSteerMcu(), start_duty=0.0))
    n = len(r.sent)
    r.run(100, teleop=TURN)
    assert max_duty(last_nonzero(r, n)) < START


def test_a_duty_cap_below_the_start_duty_is_kept():
    r = armed(drig(mcu=StuckSteerMcu(), start_duty=START, duty_cap=0.05))  # the console's lowest (DUTY_CAP_RANGE)
    n = len(r.sent)
    r.run(100, teleop=TURN)
    assert max_duty(last_nonzero(r, n)) <= 0.05 + 1e-4


def test_a_bad_start_duty_is_refused():
    with pytest.raises(ValueError):
        drig(start_duty=1.0)
    with pytest.raises(ValueError):
        drig(start_duty=math.nan)


# --- the steering-stuck warning ------------------------------------------------------------------------------------
def stuck_recs(r, since=0):
    return [rec["steering_stuck"] for rec in r.recs[since:] if rec.get("steering_stuck")]


def test_a_steering_that_does_not_move_is_warned_once_and_the_drive_goes_on():
    r = armed(drig(mcu=StuckSteerMcu(), start_duty=START))
    k, n = len(r.recs), len(r.sent)
    r.run(75, teleop=TURN)  # 1.5 s (20 ms cycles): not yet
    assert not stuck_recs(r, k)
    r.run(75, teleop=TURN)  # past 2 s
    w = stuck_recs(r, k)
    assert len(w) == 1 and w[0]["error_rad"] > 0.05 and w[0]["since_s"] > 2.0 and w[0]["creep"] is True
    m = len(r.sent)
    r.run(50, teleop=TURN)
    assert r.nonzero_sent(m) and not [rec.get("stop") for rec in r.recs[k:] if rec.get("stop")]
    assert r.bridge.phase == rt.READY and r.nonzero_sent(n)


def test_the_truck_file_with_its_creep_off_still_warns_a_stuck_steering():
    """Codex #869 r2 P2: the warning has its own threshold, so the teleop creep's 10 rad does not turn it off."""
    assert VEH.steering_control["teleop_creep_threshold_rad"] > 1.0
    r = armed(drig(mcu=StuckSteerMcu(), start_duty=START, veh=VEH))
    k = len(r.recs)
    r.run(150, teleop=TURN)
    w = stuck_recs(r, k)
    assert len(w) == 1 and w[0]["error_rad"] > rt.STEER_STUCK_THRESHOLD_RAD
    assert w[0]["creep"] is False  # the console says the drive goes on at its own speed (Codex #869 r3)


def test_a_steering_that_reaches_its_target_is_not_warned():
    r = armed(drig(mcu=DegradeMcu(), start_duty=START))  # the stand-in steering follows the DRIVE at once
    k = len(r.recs)
    r.run(300, teleop=TURN)
    assert not stuck_recs(r, k)


def test_the_warning_rearms_after_the_error_falls_under_the_threshold():
    mcu = StuckSteerMcu()
    r = armed(drig(mcu=mcu, start_duty=START))
    k = len(r.recs)
    r.run(300, teleop=TURN)
    assert len(stuck_recs(r, k)) == 1
    mcu.hold_q = None  # the steering moves again: the error closes
    r.run(100, teleop=TURN)
    mcu.hold_q = 0.0
    r.run(100, teleop={"speed_ratio": 1.0, "curvature_ratio": 0.0})  # straight: no error to wait on
    r.run(300, teleop=TURN)
    assert len(stuck_recs(r, k)) == 2


def test_the_closed_loop_has_no_floor():
    """A session with both MT readings (no DEGRADE): the bridge takes no start duty and the drive has no floor."""
    r = Rig(mcu=StuckSteerMcu())
    assert r.bridge.start_duty == 0.0 and not r.bridge.degrade


# --- a board whose flashed kff is not the host's (Codex kff review P2-1) -----------------------------------------
class OtherKffMcu(DegradeMcu):
    """A board still flashed with another kff: the duty it applies is its own kff x target."""

    def __init__(self, board_kff, **kw):
        super().__init__(**kw)
        self.board_kff = board_kff

    def state(self):
        s = super().state()
        if s.duty_e4[0] or s.duty_e4[1]:
            duty = tuple(int(round(self.board_kff * c * 1e4)) for c in self.cmd)
            s = replace(s, duty_e4=(duty[0], duty[1], 0, 0))
        return s


def over_recs(r, since=0):
    return [rec["duty_over_cap"] for rec in r.recs[since:] if rec.get("duty_over_cap")]


def test_a_board_applying_more_than_the_cap_is_warned_once_and_drives_on():
    r = armed(drig(mcu=OtherKffMcu(2 * KFF), duty_cap=0.10))
    k, n = len(r.recs), len(r.sent)
    r.run(150, teleop={"speed_ratio": 1.0, "curvature_ratio": 0.0})
    w = over_recs(r, k)
    assert len(w) == 1 and w[0]["applied"] > 0.11 and w[0]["cap"] == 0.10
    assert r.nonzero_sent(n) and r.bridge.phase == rt.READY
    assert not [rec.get("stop") for rec in r.recs[k:] if rec.get("stop")]


def test_a_board_with_the_hosts_kff_is_not_warned():
    r = armed(drig(mcu=DegradeMcu(), duty_cap=0.10))
    k = len(r.recs)
    r.run(150, teleop={"speed_ratio": 1.0, "curvature_ratio": 0.0})
    assert not over_recs(r, k)


def test_a_released_deadman_is_not_warned_as_a_stuck_steering():
    """Codex kff r2 P3-2: no speed asked, the steering held where it is -- nothing to warn."""
    r = armed(drig(mcu=StuckSteerMcu(), start_duty=START))
    r.run(20, teleop=TURN)
    k = len(r.recs)
    r.run(200, teleop={"speed_ratio": 0.0, "curvature_ratio": 1.0})
    assert not stuck_recs(r, k)
