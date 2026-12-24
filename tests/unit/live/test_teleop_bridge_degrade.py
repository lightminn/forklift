"""The teleop bridge in a DEGRADE session (docs/plans/2026-12-04-teleop-degraded-parts.md 2.2, 2.4, 3.3, 3.5): parts
missing or invalid never refuse the arm and never stop the truck; they only take away what rests on them. The overspeed
stop stays, judged only when both MT readings are valid (the lead's condition)."""

import math
import re
from dataclasses import replace
from pathlib import Path

import pytest

from forklift_core.plant.lift_timed import LiftPress
from forklift_core.live import real_teleop as rt
from forklift_core.live.teleop_parts import TeleopParts, PartsConfig
from forklift_core.mcu_link.messages import (
    ARM_DEGRADE, ARM_LIFT_OFF, ARM_STEER_OFF, STOP_FAULTS, Arm, Drive, FaultFlag, Mode,
)
from test_teleop_bridge_cycle import PARAMS, VEH, FakeMcu, Rig

REPO = Path(__file__).resolve().parents[3]
KFF = rt.open_loop_kff(VEH)


class DegradeMcu(FakeMcu):
    """The stand-in MCU with a DEGRADE arming: the duty it reports is kff x target (open loop, duty_sign +1), a wheel
    whose counts are frozen still turns, the steering may be NaN."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.frozen: set[int] = set()
        self.q_nan = False
        self.arm_flags = []
        self.count_jump = [0, 0]  # added to a wheel's counts once, in the next STATE

    def receive(self, msg, seq):
        if isinstance(msg, Arm) and not self.deaf:
            self.arm_flags.append(msg.teleop_flags)
            # a DEGRADE ARM from a FAULT whose latch is MT parts only (plan 1.2)
            if self.mode == Mode.FAULT and (msg.teleop_flags or 0) & ARM_DEGRADE \
                    and not (self.faults & STOP_FAULTS):
                self.mode, self.faults = Mode.DISARMED, FaultFlag(0)
        super().receive(msg, seq)

    def advance(self, dt_us):
        before = list(self.counts)
        super().advance(dt_us)
        for w in self.frozen:
            self.counts[w] = before[w]
        for w in (0, 1):
            self.counts[w] += self.count_jump[w]
            self.count_jump[w] = 0

    def state(self):
        s = super().state()
        duty = tuple(int(round(KFF * c * 1e4)) for c in self.cmd) if self.mode == Mode.ARMED else (0, 0)
        return replace(s, duty_e4=(duty[0], duty[1], 0, 0), steering_rad=math.nan if self.q_nan else s.steering_rad)


def parts(**cfg):
    return TeleopParts(PartsConfig(**cfg), (None, None), "0" * 64, "test")


def drig(*, cfg=None, duty_cap=0.30, mcu=None, arbiter_kw_extra=None, **kw):
    return Rig(mcu=mcu or DegradeMcu(), arbiter_kw={"speed_unmeasured_ok": True, **(arbiter_kw_extra or {})},
               bridge_kw={"parts": parts(**(cfg or {})), "kff": KFF, "duty_cap": duty_cap}, **kw)


def armed(r):
    r.to_teleop()
    r.arm()
    assert r.bridge.phase == rt.READY and r.host.ready, (r.bridge.phase, r.recs[-1])
    return r


FWD = {"speed_ratio": 1.0, "curvature_ratio": 0.0}


def stops(r):
    return [rec.get("stop") for rec in r.recs if rec.get("stop")]


# --- the kff the host assumes is the board's ---------------------------------------------------------------------
def test_the_hosts_kff_is_the_boards_header_value():
    src = (REPO / "firmware" / "boards" / "weact_h743" / "src" / "board_config.c").read_text()
    assert ".kff = FW_WHEEL_KFF_DUTY_PER_RAD_S," in src  # the header's wheel_feedforward
    assert KFF == VEH.wheel_kff_duty_per_rad_s == 0.1


# --- arming ------------------------------------------------------------------------------------------------------
def test_unobserved_encoders_enter_teleop_arm_with_degrade_and_drive():
    """A truck whose wheels never turned since the boot: the speed is unmeasured, the stand waiver opens the entry,
    the ARM carries DEGRADE and the truck drives (no not_standing wait)."""
    r = armed(drig())
    assert r.mcu.arm_flags[-1] == ARM_DEGRADE
    assert r.recs[-1]["parts"]["mt"]["wheels"][0]["state"] == "unobserved"
    n = len(r.sent)
    r.run(20, teleop=FWD)
    assert r.nonzero_sent(n) and not stops(r)


def test_a_degrade_session_reports_open_loop_and_the_cap():
    r = armed(drig(duty_cap=0.25))
    p = r.recs[-1]["parts"]
    assert p["degrade"] is True and p["duty_cap"] == 0.25


def test_operator_off_parts_go_on_the_next_arm():
    r = drig()
    r.bridge.set_part_off("steering", True)
    r.bridge.set_part_off("lift", True)
    armed(r)
    assert r.mcu.arm_flags[-1] == ARM_DEGRADE | ARM_STEER_OFF | ARM_LIFT_OFF


def test_a_fault_with_only_an_encoder_part_latched_arms_with_degrade():
    r = drig()
    r.mcu.mode, r.mcu.faults = Mode.FAULT, FaultFlag.ENCODER_JUMP_L
    armed(r)
    assert r.mcu.arm_flags[-1] == ARM_DEGRADE


def test_a_fault_with_a_stop_bit_latched_is_never_armed():
    r = drig()
    r.mcu.mode, r.mcu.faults = Mode.FAULT, FaultFlag.ENCODER_JUMP_L | FaultFlag.OVERCURRENT_L
    r.to_teleop()
    r.arm()
    assert r.bridge.phase != rt.READY and not r.mcu.arm_flags
    # the bridge waits with the reason on the record (no ARM asked, so no arm-refused stop)
    assert r.recs[-1]["arm_wait"] == "mcu_fault" and not stops(r)


def test_without_parts_the_arm_is_the_12_byte_one():
    r = Rig()
    r.to_teleop()
    r.arm()
    assert r.bridge.phase == rt.READY
    arms = [m for _, m in r.sent if isinstance(m, Arm)]
    assert arms and all(m.teleop_flags is None for m in arms)


# --- the MT reading ----------------------------------------------------------------------------------------------
def test_a_frozen_encoder_while_driving_neither_stops_nor_disarms():
    r = armed(drig())
    r.run(30, teleop=FWD)
    assert r.recs[-1]["speed_invalid"] is None  # both wheels turned: measured
    r.mcu.frozen = {0}
    n = len(r.sent)
    r.run(40, teleop=FWD)
    assert not stops(r) and r.bridge.phase == rt.READY and r.nonzero_sent(n)
    rec = r.recs[-1]
    assert rec["speed_invalid"] == "unmeasured"
    assert rec["parts"]["mt"]["wheels"][0]["state"] == "unconfirmed"
    assert rec["speed_estimate"]["wheel"] == 1


def test_an_encoder_diagnosis_bit_while_driving_is_no_stop():
    r = armed(drig())
    r.run(30, teleop=FWD)
    r.mcu.faults = FaultFlag.ENCODER_JUMP_L
    r.run(20, teleop=FWD)
    assert not stops(r) and r.bridge.phase == rt.READY
    assert r.recs[-1]["parts"]["mt"]["wheels"][0]["state"] == "missing"


def test_a_jump_carrying_a_huge_count_is_no_overspeed():
    """The lead's condition: an MT anomaly's fake speed never stops the truck -- the STATE carrying it included."""
    r = armed(drig())
    r.run(30, teleop=FWD)
    r.mcu.faults = FaultFlag.ENCODER_JUMP_L
    r.mcu.count_jump = [400_000, 0]
    r.run(20, teleop=FWD)
    assert "overspeed" not in stops(r) and r.bridge.phase == rt.READY


def test_an_uninstalled_encoders_wobble_is_no_overspeed():
    r = armed(drig(cfg={"mt_installed": (True, False)}))
    r.run(30, teleop=FWD)
    r.mcu.count_jump = [0, 400_000]
    r.run(5, teleop=FWD)
    assert "overspeed" not in stops(r)
    assert r.recs[-1]["parts"]["mt"]["wheels"][1]["reason"] == "not_installed"


def test_a_real_overspeed_on_two_valid_encoders_still_stops():
    r = armed(drig())
    r.run(30, teleop=FWD)
    r.mcu.extra_rate = 6.0
    r.run(10, teleop=FWD)
    assert "overspeed" in stops(r)


def test_teleop_speed_caps_raise_the_bound_in_degrade_only():
    """User 2026-12-09: DEGRADE commands the limit with the bound raised by the error width; judging teleop keeps the
    limit as its bound with the cap under it; a judging scan permit's lower cap keeps the bound at the limit in DEGRADE
    too; an advisory permit (the limit back) changes nothing."""
    v = VEH.teleop_speed_limit_mps
    plain = rt.command_cap_mps(v, PARAMS)
    assert rt.teleop_speed_caps(v, PARAMS, degrade=False) == (pytest.approx(plain), v)
    assert rt.teleop_speed_caps(v, PARAMS, degrade=False, permit_cap_mps=0.206) == (pytest.approx(0.206), v)
    cap, bound = rt.teleop_speed_caps(v, PARAMS, degrade=True)
    assert cap == v and bound == pytest.approx(rt.overspeed_bound_mps(v, PARAMS)) and 0.75 < bound < 0.95
    assert rt.teleop_speed_caps(v, PARAMS, degrade=True, permit_cap_mps=v) == (cap, pytest.approx(bound))
    assert rt.teleop_speed_caps(v, PARAMS, degrade=True, permit_cap_mps=0.206) == (pytest.approx(0.206), v)
    # the inverse: the judging cap at the raised bound is the limit again
    assert rt.command_cap_mps(bound, PARAMS) == pytest.approx(v)
    # no teleop speed cap (user 2026-12-09): DEGRADE's cap is the vehicle's maximum, the bound rises with it, a
    # judging permit's lower cap still keeps the bound at the limit; judging teleop ignores it
    vmax = rt.vehicle_max_axle_mps(VEH)
    assert vmax == pytest.approx(1.0 / VEH.wheel_kff_duty_per_rad_s * min(VEH.wheel_radius_m))  # the full duty
    cap, bound = rt.teleop_speed_caps(v, PARAMS, degrade=True, degrade_max_mps=vmax)
    # the wheel rate limit already bounds the outer wheel's command: the limit plus the curvature change, the error
    # width and the acceleration term, under the turned-round formula (Codex no-cap r1)
    dk_b2 = PARAMS.worst_curvature_change() * PARAMS.track_m / 2
    t = PARAMS.dt_max_s / 2 + PARAMS.max_age_s
    assert cap == vmax and bound == pytest.approx(vmax * (1 + dk_b2) + PARAMS.worst_error()
                                                  + PARAMS.axle_accel_mps2 * t * dk_b2)
    assert vmax < bound < rt.overspeed_bound_mps(vmax, PARAMS)
    # unequal radii: the wheel side takes the larger wheel's rim speed (Codex no-cap r2)
    _c, wide = rt.teleop_speed_caps(v, PARAMS, degrade=True, degrade_max_mps=vmax, degrade_wheel_mps=vmax * 1.12)
    assert wide == pytest.approx(min(bound + vmax * 0.12, rt.overspeed_bound_mps(vmax, PARAMS)))
    assert rt.vehicle_max_wheel_mps(VEH) == pytest.approx(1.0 / VEH.wheel_kff_duty_per_rad_s * max(VEH.wheel_radius_m))
    assert rt.teleop_speed_caps(v, PARAMS, degrade=True, degrade_max_mps=vmax, permit_cap_mps=0.206) == (
        pytest.approx(0.206), v)
    assert rt.teleop_speed_caps(v, PARAMS, degrade=False, degrade_max_mps=vmax) == (pytest.approx(plain), v)


def test_the_full_duty_by_hand_is_never_an_overspeed():
    """Truck 2026-12-23: duty 0.8 by hand ran 0.93-0.98 m/s, read a bound of 1.284 and disarmed at 1.267 (user: no
    duty may disarm). The bound now clears the wheels' physical top speed; a judging permit's cap and judging teleop
    keep theirs."""
    v, vmax, wheel = VEH.teleop_speed_limit_mps, rt.vehicle_max_axle_mps(VEH), rt.vehicle_max_wheel_mps(VEH)
    phys = rt.vehicle_physical_wheel_mps(VEH)
    assert phys == pytest.approx(VEH.enc_jump_rad_s * max(VEH.wheel_radius_m)) and phys > 2.1
    kw = dict(degrade_max_mps=vmax, degrade_wheel_mps=wheel)
    lim = VEH.wheel_rate_limit_rad_s  # the bound of that day: from the commands, at the wheel rate limit
    _c, old = rt.teleop_speed_caps(v, PARAMS, degrade=True, degrade_max_mps=lim * min(VEH.wheel_radius_m),
                                   degrade_wheel_mps=lim * max(VEH.wheel_radius_m))
    cap, bound = rt.teleop_speed_caps(v, PARAMS, degrade=True, degrade_phys_mps=phys, **kw)
    assert old < 1.284 < bound and cap == vmax and bound == pytest.approx(rt.overspeed_bound_mps(phys, PARAMS))
    assert rt.teleop_speed_caps(v, PARAMS, degrade=True, degrade_phys_mps=phys, permit_cap_mps=0.206, **kw) == (
        pytest.approx(0.206), v)
    assert rt.teleop_speed_caps(v, PARAMS, degrade=False, degrade_phys_mps=phys, **kw)[1] == v
    for limit, stopped in ((old, True), (bound, False)):  # the wheels run well past what is commanded
        r = armed(drig(cap=vmax, limit_mps=limit, duty_cap=1.0))
        r.run(80, teleop=FWD)  # up to the 0.5 m/s this rig commands
        assert not stops(r)
        r.mcu.extra_rate = 8.5  # rad/s on top: about 1.58 m/s, near duty 1.0 unloaded
        r.run(60, teleop=FWD)
        assert ("overspeed" in stops(r)) is stopped, (limit, r.recs[-1]["speed"])


def test_a_degrade_session_asks_up_to_the_full_duty_and_the_vehicle_file_stays():
    """User 2026-12-23: by hand up to duty 1.0. Only what a DEGRADE session commands with: the calibration id, the
    feed-forward and the closed loop's wheel rate limit are the file's."""
    from forklift_core.plant.kinematics import RealKinematics

    ol = rt.open_loop_vehicle(VEH)
    assert ol.wheel_rate_limit_rad_s * ol.wheel_kff_duty_per_rad_s == pytest.approx(1.0)
    assert ol.wheel_rate_limit_rad_s < VEH.enc_jump_rad_s and VEH.wheel_rate_limit_rad_s == 8.0
    assert ol.calibration_id == VEH.calibration_id and ol.wheel_kff_duty_per_rad_s == VEH.wheel_kff_duty_per_rad_s
    full, plain = RealKinematics(ol), RealKinematics(VEH)
    top = lambda d: max(abs(w) for w in d.wheel_rates_rad_s)  # noqa: E731
    for k in (0.0, 1.0):  # straight, and the outer wheel of a turn
        assert top(full.command(5.0, k)) == pytest.approx(10.0) and top(plain.command(5.0, k)) == pytest.approx(8.0)
    for v in (0.1, 0.5, -0.5):  # what a drive to a spot may ask: the same command either way
        for k in (0.0, 0.8, -1.4):
            assert full.command(v, k) == plain.command(v, k)


def test_uncapped_teleop_limits_raise_every_speed_limit():
    from forklift_core.safety.teleop_drive import TeleopLimits

    lim = rt.uncapped_teleop_limits(TeleopLimits(), 1.0)
    assert (lim.direct_forward_mps, lim.direct_reverse_mps, lim.video_forward_mps, lim.video_reverse_mps,
            lim.loaded_mps, lim.recovery_reverse_mps) == (1.0,) * 6
    assert lim.accel_mps2 == TeleopLimits().accel_mps2


def test_degrade_commands_the_vehicle_limit_and_stops_only_past_the_raised_bound():
    """User 2026-12-09 (a real 0.5 m/s in manual teleop): DEGRADE commands up to the vehicle limit and its overspeed
    bound is the limit plus the encoder error width (overspeed_bound_mps). 0.69 m/s, past the old 0.5 bound, drives
    on; past the raised bound it stops."""
    bound = rt.overspeed_bound_mps(VEH.teleop_speed_limit_mps, PARAMS)
    assert bound > 0.75 and rt.command_cap_mps(bound, PARAMS) == pytest.approx(VEH.teleop_speed_limit_mps)
    r = armed(drig(cap=VEH.teleop_speed_limit_mps, limit_mps=bound, duty_cap=1.0))
    r.run(40, teleop=FWD)
    assert r.recs[-1]["target_mps"] == pytest.approx(VEH.teleop_speed_limit_mps)
    r.mcu.extra_rate = 1.5  # about 0.69 m/s at the wheels
    r.run(20, teleop=FWD)
    assert "overspeed" not in stops(r) and r.bridge.phase == rt.READY
    assert r.recs[-1]["speed"]["bound"] > VEH.teleop_speed_limit_mps
    assert r.recs[-1]["speed"]["overspeed_at"] == pytest.approx(bound)  # the session's bound, in every record
    r.mcu.extra_rate = 4.0  # past the raised bound
    r.run(20, teleop=FWD)
    over = [x for x in r.recs if x.get("speed") and x["speed"]["bound"] > bound]
    assert "overspeed" in stops(r) and over


# --- the steering ------------------------------------------------------------------------------------------------
def test_an_unknown_steering_drives_straight_with_steering_zero():
    r = drig()
    r.mcu.q_nan = True
    armed(r)
    n = len(r.sent)
    r.run(20, teleop={"speed_ratio": 1.0, "curvature_ratio": 0.8})
    assert not stops(r) and r.bridge.phase == rt.READY
    drives = [m for _, m in r.sent[n:] if isinstance(m, Drive)]
    assert drives and all(m.steering_rad == 0.0 for m in drives)
    nz = r.nonzero_sent(n)
    assert nz and all(m.left_wheel_rad_s == pytest.approx(m.right_wheel_rad_s) for m in nz)
    assert r.recs[-1]["parts"]["steering"] == "unknown"


def test_an_unknown_steering_does_not_creep_for_the_steering():
    """The steering error is not judged without a steering (plan 2.2): a turn request drives as fast as straight."""
    tops = []
    for curv in (0.0, 0.8):
        r = drig()
        r.mcu.q_nan = True
        armed(r)
        n = len(r.sent)
        r.run(40, teleop={"speed_ratio": 1.0, "curvature_ratio": curv})
        tops.append(max(abs(m.left_wheel_rad_s) for m in r.nonzero_sent(n)))
    assert tops[1] == pytest.approx(tops[0], rel=1e-6)


# --- the operator's duty cap -------------------------------------------------------------------------------------
@pytest.mark.parametrize("curv", [0.0, 0.8])
def test_the_duty_cap_bounds_each_wheel_target(curv):
    cap = 0.05
    r = armed(drig(duty_cap=cap))
    n = len(r.sent)
    r.run(30, teleop={"speed_ratio": 1.0, "curvature_ratio": curv})
    nz = r.nonzero_sent(n)
    assert nz
    assert max(max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) for m in nz) <= cap / KFF + 1e-6
    assert max(abs(c) for c in r.mcu.cmd) * KFF <= cap + 1e-6


def test_the_duty_cap_is_clamped_to_its_range():
    r = drig()
    assert r.bridge.set_duty_cap(2.0) == 1.00 and r.bridge.set_duty_cap(0.0) == 0.05


# --- the wall escape ---------------------------------------------------------------------------------------------
WALL = lambda c, d, v: (1.0, "ok") if d > 0 else (0.0, "blocked_behind")  # noqa: E731


def test_no_escape_is_offered_in_a_degrade_session():
    """A measured stand with a wall behind (the escape's case, test_teleop_bridge_escape): no offer in DEGRADE, the
    truck starts away from it by the wheels' own word (``FromStand``; it was held there for good until 2026-12-25)."""
    r = armed(drig())
    r.run(30, teleop=FWD)
    r.run(120, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0})
    assert r.recs[-1]["speed_invalid"] is None and r.arbiter.stop_confirmed  # measured, standing
    r.bridge.floor_permit = WALL
    n = len(r.sent)
    r.run(20, teleop=FWD)
    assert r.recs[-1].get("direction_cut") is None and r.nonzero_sent(n)
    assert r.bridge.offer is None and r.bridge.offer_view() is None


# --- the floor permit that cannot be judged (plan 2.6, 2.8, 3.5) --------------------------------------------------
class Floor:
    def __init__(self, reason="ok", limit=1.0):
        self.reason, self.limit = reason, limit

    def __call__(self, curvatures, direction, check):
        return self.limit, self.reason


def top_wheel(r, since):
    nz = r.nonzero_sent(since)
    return max(max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) for m in nz) if nz else 0.0


def held(released):
    return {"speed_ratio": 1.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": released}}


def test_no_scan_source_drives_under_the_operators_cap():
    """A DEGRADE session without a scan: the permit's 'cannot judge' gives the operator's cap, not 0."""
    floor = Floor("no_scan", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    n = len(r.sent)
    r.run(40, teleop=FWD)
    assert 0.0 < top_wheel(r, n) <= 0.10 / KFF + 1e-6
    assert r.bridge.permit_view()["reason"] == "unjudgeable:no_scan"


def test_the_operators_lidar_off_drives_under_the_cap_at_once_and_on_again_reads_the_scan():
    """Hardware-day review item 20: the parts table's LiDAR off reads the floor permit as no scan at once (host side,
    no ARM needed) -- the operator's cap instead of the layer's zero -- and switched back on the layer judges again."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=FWD)
    assert not r.nonzero_sent()
    r.bridge.set_part_off("lidar", True)
    n = len(r.sent)
    r.run(40, teleop={"speed_ratio": 1.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": True}})
    r.run(40, teleop=FWD)
    assert 0.0 < top_wheel(r, n) <= 0.10 / KFF + 1e-6
    assert r.bridge.permit_view()["reason"] == "unjudgeable:lidar_off"
    assert r.bridge.parts_view()["off"]["lidar"] is True
    r.bridge.set_part_off("lidar", False)
    r.run(10, teleop=FWD)
    n = len(r.sent)
    r.run(20, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.permit_view()["reason"] == "blocked"


@pytest.mark.parametrize("above", ["state_delay_over_budget", "synthetic_scan"])
def test_the_lidar_off_keeps_the_stops_above_the_cap(above):
    """Codex item 20 r1 P2-2: switching the LiDAR off leaves out the layer's judgement, not a stop above the cap."""
    floor = Floor(above, 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(10, teleop=FWD)
    r.bridge.set_part_off("lidar", True)
    n = len(r.sent)
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent(n) and r.bridge.permit_view()["reason"] == above


def test_without_degrade_no_scan_still_moves_nothing():
    r = Rig(floor=Floor("no_scan", 0.0))
    r.to_teleop()
    r.arm()
    r.run(30, teleop=FWD)
    assert not r.nonzero_sent()


def test_a_layer_zero_turning_unjudgeable_halves_the_cap_until_the_input_is_released():
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(False))
    assert not r.nonzero_sent()
    floor.reason = "scan_stale"  # the scan went stale while the key is still down
    n = len(r.sent)
    r.run(40, teleop=held(False))
    top = top_wheel(r, n)
    assert 0.0 < top <= 0.5 * 0.10 / KFF + 1e-6
    v = r.bridge.permit_view()
    assert v["latched"] == {"1": "blocked"} and v["reason"].startswith("unjudgeable:scan_stale")
    assert any(e.get("kind") == "lidar_unjudgeable" and e["from"] == "blocked"
               for rec in r.recs for e in rec.get("permit_events", ()))
    # the keys go up: the latch ends; pressed again, the operator's full cap
    r.run(10, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": True}})
    n = len(r.sent)
    r.run(60, teleop=held(False))
    assert top_wheel(r, n) > 0.5 * 0.10 / KFF + 1e-3
    assert r.bridge.permit_view()["latched"] == {}


def test_a_delay_zero_in_between_does_not_clear_the_obstacle():
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(False))
    floor.reason = "state_delay_over_budget"
    r.run(5, teleop=held(False))
    floor.reason = "scan_stale"
    n = len(r.sent)
    r.run(40, teleop=held(False))
    assert 0.0 < top_wheel(r, n) <= 0.5 * 0.10 / KFF + 1e-6


@pytest.mark.parametrize("released", [None, False])
def test_an_unknown_or_unreleased_input_keeps_the_half_cap(released):
    """W held and S pressed and let go (speed_ratio 1 -> 0 -> 1) never releases it: only the console's own
    'released' does; unknown (null) keeps the lower cap while the permit cannot be judged."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(released))
    floor.reason = "scan_stale"
    r.run(10, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": released}})
    n = len(r.sent)
    r.run(40, teleop=held(released))
    assert 0.0 < top_wheel(r, n) <= 0.5 * 0.10 / KFF + 1e-6


def test_the_half_cap_bounds_a_turns_outer_wheel():
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    turn = {"speed_ratio": 1.0, "curvature_ratio": 0.9, "extra": {"drive_input_released": False}}
    r.run(20, teleop=turn)
    floor.reason = "scan_stale"
    n = len(r.sent)
    r.run(60, teleop=turn)
    nz = r.nonzero_sent(n)
    assert nz and any(abs(m.left_wheel_rad_s - m.right_wheel_rad_s) > 1e-3 for m in nz)  # it does turn
    assert top_wheel(r, n) <= 0.5 * 0.10 / KFF + 1e-6


# --- the safety watch (plan 2.5) ----------------------------------------------------------------------------------
def test_the_wheel_watch_is_off_in_a_degrade_session_and_the_current_watch_stays():
    from forklift_core.safety.real_watch import SafetyWatch, load_watch_config

    def watch():
        return SafetyWatch(load_watch_config(REPO / "config" / "real" / "safety_watch.yaml"),
                           wheel_radius_m=VEH.wheel_radius_m)

    r = armed(drig(watch=watch()))
    r.mcu.stuck = 0  # one wheel does not turn at all: open loop makes target and measurement differ anyway
    r.run(60, teleop=FWD)
    assert "watch_wheel" not in stops(r) and r.bridge.phase == rt.READY
    r.mcu.current_ma = (6500, 0, 0, 0)
    r.run(40, teleop=FWD)
    assert "watch_current" in stops(r)


def test_the_scan_parts_name_the_steering_and_the_missing_encoders():
    r = drig(cfg={"mt_installed": (True, False)})
    r.mcu.q_nan = True
    r.run(3)
    st = r.host.state
    parts = r.bridge.observe_state(st)
    assert parts == {"steering_unknown": True, "mt_missing": (False, True)}


def test_a_steering_flagged_invalid_with_an_angle_is_still_unknown_to_the_scan():
    r = drig()
    r.mcu.faults = FaultFlag.STEER_SENSOR_INVALID  # a cut axis keeps reporting some angle
    r.run(3)
    assert r.bridge.observe_state(r.host.state)["steering_unknown"] is True


def test_the_lift_row_shows_a_cut_for_the_rest_of_the_arming_and_the_operators_off():
    """Plan 2.7: the lift KTH flagged invalid in a DEGRADE arming is cut for that arming (the firmware keeps the axis
    cut when it reads again), so the row stays missing until the next arming; the operator's off is for the next arming."""
    r = armed(drig())
    assert r.recs[-1]["parts"]["lift"] == "ok"
    r.mcu.faults = FaultFlag.LIFT_SENSOR_INVALID
    r.run(3, teleop=FWD)
    assert r.recs[-1]["parts"]["lift"] == "missing" and not stops(r)
    r.mcu.faults = FaultFlag(0)
    r.run(3, teleop=FWD)
    assert r.recs[-1]["parts"]["lift"] == "missing"
    r.bridge.set_part_off("lift", True)
    r.run(1)
    assert r.recs[-1]["parts"]["lift"] == "off_next"  # the operator's off goes with the next ARM


# --- Codex impl review round 1 ---------------------------------------------------------------------------------
def first_overspeed_cycle():
    """The cycle (from the extra rate's start) the measured overspeed first stops at, in an untouched run."""
    r = armed(drig())
    r.run(30, teleop=FWD)
    r.mcu.extra_rate = 6.0
    for k in range(40):
        if r.cycle(teleop=FWD).get("stop") == "overspeed":
            return k
    raise AssertionError("no overspeed")


def test_an_mt_switched_off_in_the_cycle_of_its_overspeed_is_no_stop():
    """P1-2: the console's parts_set arriving in the very cycle whose STATEs show an overspeed -- the request is
    taken first and the speed it no longer stands behind is unmeasured, so no overspeed stop (the stop itself stays:
    first_overspeed_cycle finds it in the same run untouched)."""
    k = first_overspeed_cycle()
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(30, teleop=FWD)
    r.mcu.extra_rate = 6.0
    for _ in range(k):
        r.cycle(teleop=FWD)
    r.cycle(teleop=FWD, before=lambda rr: rr.say("parts_set", part="mt_left", off=True, request_token=tok,
                                                 request_seq=1))
    r.run(5, teleop=FWD)
    assert "overspeed" not in stops(r) and r.bridge.phase == rt.READY
    assert r.recs[-1]["parts"]["mt"]["wheels"][0]["reason"] == "off"


def test_a_cut_steering_and_an_mt_diagnosis_end_with_the_arming():
    """P1-3: the steering cut and an MT's diagnosis bit belong to the arming they were seen in. After a DISARM with
    the board's bits clear, the steering is known again and the MT reads ok (the next arm checks a stand on it)."""
    r = armed(drig())
    r.mcu.faults = FaultFlag.STEER_SENSOR_INVALID | FaultFlag.ENCODER_JUMP_L
    r.run(3, teleop=FWD)
    assert r.host.steering_zeroed and r.recs[-1]["parts"]["mt"]["wheels"][0]["state"] == "missing"
    r.say("disarm")
    r.mcu.faults = FaultFlag(0)
    r.run(20)
    assert r.host.state.mode == Mode.DISARMED and not r.host.steering_zeroed
    assert r.bridge.observe_state(r.host.state)["steering_unknown"] is False
    assert r.recs[-1]["parts"]["steering"] == "ok"
    assert r.recs[-1]["parts"]["mt"]["wheels"][0]["state"] != "missing"


def test_the_operators_steering_off_waits_for_the_next_arm():
    """P1-4: 'off' pressed mid-turn does not zero the steering of the arming that is driving: the MCU still steers;
    it goes out with the next ARM."""
    r = armed(drig())
    turn = {"speed_ratio": 1.0, "curvature_ratio": 0.8}
    r.run(40, teleop=turn)
    r.bridge.set_part_off("steering", True)
    n = len(r.sent)
    r.run(10, teleop=turn)
    drives = [m for _, m in r.sent[n:] if isinstance(m, Drive)]
    assert drives and all(abs(m.steering_rad) > 0.05 for m in drives)
    assert r.bridge.observe_state(r.host.state)["steering_unknown"] is False
    r.say("disarm")
    r.run(20)
    r.say("arm")
    r.run(15)
    assert r.mcu.arm_flags[-1] & ARM_STEER_OFF


def test_the_latched_cap_is_half_the_effective_cap_when_the_teleop_cap_is_lower():
    """P1-5: when the straight teleop cap is the lower one, latched, the wheels get half of that, not half of the duty
    cap (duty cap 0.60: with the teleop cap at 0.5 m/s since 2026-12-08 the default 0.30 no longer makes this case)."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.60))
    teleop_top = r.kin.command(r.bridge._teleop_cap_mps(1), 0.0)  # noqa: SLF001
    eff = min(0.60 / KFF, max(abs(float(w)) for w in teleop_top.wheel_rates_rad_s))
    assert eff < 0.5 * 0.60 / KFF  # the case: the half duty cap alone would not halve anything
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    n = len(r.sent)
    r.run(60, teleop=held(False))
    assert 0.0 < top_wheel(r, n) <= 0.5 * eff + 1e-6


def test_the_duty_now_shown_follows_the_turn():
    """Codex impl review round 24 P2-1: turning under the halved cap the outer wheel runs at the cap -- the console's
    'now' duty is that wheel's, not the straight-ahead one."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.30))
    turn = {"speed_ratio": 1.0, "curvature_ratio": 1.0, "extra": {"drive_input_released": False}}
    r.run(20, teleop=turn)
    floor.reason = "scan_stale"
    n = len(r.sent)
    r.run(80, teleop=turn)
    top = KFF * top_wheel(r, n)
    assert top > 0 and r.bridge.permit_view()["duty_now"] == pytest.approx(top, rel=1e-3), top
    assert r.bridge.permit_view()["duty_turning"] is True


def test_the_duty_now_shown_in_a_reverse_turn_is_the_reverse_caps():
    """Codex impl review round 26 P2-1: with the teleop command cap lower backwards than forwards, the 'now' duty of
    a reverse turn under the halved cap is the reverse cap's outer wheel, not the forward one's."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.90))
    lim = r.bridge.arbiter.config.teleop_limits
    rev = 0.5 * float(lim.direct_forward_mps)
    r.bridge._teleop_cap_mps = lambda d: float(lim.direct_forward_mps) if d > 0 else rev  # noqa: SLF001
    turn = {"speed_ratio": -1.0, "curvature_ratio": 1.0, "extra": {"drive_input_released": False}}
    r.run(20, teleop=turn)
    floor.reason = "scan_stale"
    n = len(r.sent)
    r.run(80, teleop=turn)
    top = KFF * top_wheel(r, n)
    v = r.bridge.permit_view()
    assert v["latched"] and top > 0 and v["duty_now"] == pytest.approx(top, rel=1e-3), (top, v)


def test_a_stop_above_the_cap_shows_no_duty_while_latched():
    """Codex impl review round 26 P2-2: a stop above the cap (the STATE delay over budget) zeroes the output while the
    latch is kept -- the view says the output is held at 0 and why, so the console does not say the keys drive."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.30))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(20, teleop=held(False))
    assert r.bridge.permit_view()["latched"] and r.bridge.permit_view()["stopped"] is None
    floor.reason, floor.limit = "state_delay_over_budget", 0.0
    n = len(r.sent)
    r.run(20, teleop=held(False))
    v = r.bridge.permit_view()
    assert v["latched"] and v["stopped"] == "state_delay_over_budget" and v["duty_now"] == 0.0, v
    assert top_wheel(r, n + 5) == 0.0


def test_an_operator_stop_while_latched_shows_no_duty():
    """Codex impl review round 27 P2-2: STOP while the halved cap is latched -- the latch stays for the next arming but
    the view says the output is held at 0 (stopped), not that the keys drive."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.30))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(20, teleop=held(False))
    assert r.bridge.permit_view()["latched"] and r.bridge.permit_view()["stopped"] is None
    half = r.bridge.permit_view()["duty_now"]
    assert r.bridge.cap_note() == f"개루프(DEGRADE) · duty 상한 0.30 → 지금 {half:.2f}(장애물 정지 해제 · 현재 키 입력으로 주행 가능)"
    r.say("stop")
    r.run(10, teleop=held(False))
    v = r.bridge.permit_view()
    assert not r.arbiter.armed and v["stopped"] == "stop" and v["duty_now"] == 0.0, v
    assert r.bridge.cap_note() == "개루프(DEGRADE) · duty 상한 0.30 → 지금 0(정지: STOP)"


def test_a_latch_the_other_way_does_not_show_a_blocked_output_as_driving():
    """Codex impl review round 28 P2-2: the reverse latched, the operator turns to forward and the scan sees an
    obstacle ahead -- the output is 0 by the forward permit; the view says so (blocked), whatever the reverse latch."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.30))
    back = {"speed_ratio": -1.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": False}}
    r.run(20, teleop=back)
    floor.reason = "scan_stale"
    r.run(20, teleop=back)
    assert "-1" in r.bridge.permit_view()["latched"]
    # the scan back: an obstacle ahead, nothing judged behind (the reverse latch stays)
    r.bridge.floor_permit = lambda c, d, v: (0.0, "blocked") if d > 0 else (0.0, "scan_stale")
    n = len(r.sent)
    r.run(100, teleop=held(False))  # past the open-loop reversal wait
    v = r.bridge.permit_view()
    assert "-1" in v["latched"] and v["stopped"] == "blocked" and v["duty_now"] == 0.0, v
    assert top_wheel(r, n) == 0.0
    assert r.bridge.cap_note() == "개루프(DEGRADE) · duty 상한 0.30 → 지금 0(정지: 진행 방향 허가 0)"


def test_the_duty_now_says_whether_it_is_taken_at_a_turn():
    """Codex impl review round 25 P2-1: unlatched, after a turn the 'now' duty is the outer wheel's -- the view says
    it is a turn's so the console does not call it the straight-ahead cap; before any turn it is straight."""
    r = armed(drig(floor=Floor("ok", 1.0), duty_cap=0.30))
    assert r.bridge.permit_view()["duty_turning"] is False
    r.run(20, teleop={"speed_ratio": 1.0, "curvature_ratio": 1.0, "extra": {"drive_input_released": False}})
    v = r.bridge.permit_view()
    assert v["duty_turning"] is True and not v["latched"]


def test_a_disarm_in_between_does_not_release_the_latch():
    """P1-5: no command (a disarm with the key still down) is no report of the controls let go."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(10, teleop=held(False))
    assert r.bridge.permit_view()["latched"] == {"1": "blocked"}
    r.say("disarm")
    r.run(20)
    r.say("arm")
    r.run(15)
    n = len(r.sent)
    r.run(40, teleop=held(False))
    assert r.bridge.permit_view()["latched"] == {"1": "blocked"}
    assert 0.0 < top_wheel(r, n) <= 0.5 * 0.10 / KFF + 1e-6


def test_the_unjudgeable_transition_is_followed_by_the_first_duty_the_board_applied():
    """P2-4: one transition record shows the slowdown -- the first nonzero duty the board applied after it."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(40, teleop=held(False))
    evs = [e for rec in r.recs for e in rec.get("permit_events", ())]
    first = [e for e in evs if e["kind"] == "lidar_unjudgeable_first_duty"]
    assert len(first) == 1, evs
    assert first[0]["from"] == "blocked" and first[0]["to"] == "scan_stale"
    assert 0.0 < max(abs(x) for x in first[0]["duty"]) <= 0.5 * 0.10 + 1e-3


def test_the_parts_row_says_an_off_waits_for_the_next_arm():
    """P1-4's display: an off pressed while armed is 'off_next' until the ARM that carries it; switched on again
    while that arming runs, 'on_next'."""
    r = armed(drig())
    r.bridge.set_part_off("steering", True)
    r.run(1)
    assert r.recs[-1]["parts"]["steering"] == "off_next"
    r.say("disarm")
    r.run(20)
    assert r.recs[-1]["parts"]["steering"] == "off"
    r.say("arm")
    r.run(15)
    assert r.host.ready and r.recs[-1]["parts"]["steering"] == "off"
    r.bridge.set_part_off("steering", False)
    r.run(1)
    assert r.recs[-1]["parts"]["steering"] == "on_next"


def test_the_permit_view_names_the_duty_in_force_straight_ahead():
    """The console's cap line (plan 2.7-2.8): the duty the effective cap allows straight ahead, halved while
    latched -- the teleop command cap may be the lower one."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.30))
    top = r.kin.command(r.bridge._teleop_cap_mps(1), 0.0)  # noqa: SLF001
    eff = min(0.30, KFF * max(abs(float(w)) for w in top.wheel_rates_rad_s))
    assert r.bridge.permit_view()["duty_now"] == pytest.approx(eff)
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(5, teleop=held(False))
    assert r.bridge.permit_view()["duty_now"] == pytest.approx(0.5 * eff)


def tokened(r):
    """The Rig's console with a request token (the parts requests go through the ledger, as in the CLI)."""
    tok = r.channels.issue_token()
    r.channels.connect("c1", "op", control=True, token=tok)

    def hook(kind, msg, now_mono):  # the CLI's callback (tools/teleop_bridge.py Bridge._parts_request)
        if kind == "parts_set":
            r.bridge.set_part_off(msg["part"], msg["off"])
        else:
            r.bridge.set_duty_cap(msg["value"])
        return None, {"parts": r.bridge.parts_view()}
    r.arbiter.parts_request = hook
    return tok


def test_an_mt_off_and_a_rearm_in_one_cycle_take_the_off_first():
    """Codex impl review round 2 P1-1: the parts requests of a cycle go before the arbiter reads the speed -- an MT
    switched off in the same cycle as a rearm over an unconfirmed stand makes the speed unmeasured for that rearm."""
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(30, teleop=FWD)
    r.say("stop")
    r.run(2)
    assert r.arbiter.mode == "STOPPED" and not r.arbiter.stop_confirmed
    r._replies()

    def both(rr):
        rr.say("parts_set", part="mt_left", off=True, request_token=tok, request_seq=1)
        rr.say("rearm")
    r.cycle(before=both)
    r.run(1)
    got = {x.get("of"): (x["t"], x.get("reason")) for x in r._replies()}
    assert got["parts_set"][0] == "ack" and got["rearm"] == ("ack", None), got


def test_the_lowest_cap_halved_still_drives_over_the_measured_speeds_uncertainty():
    """Codex impl review round 2 P1-2: duty cap 0.05, measured MTs at a stand, an obstacle zero ahead and W held,
    then the scan goes stale -- the halved cap (below the stand's speed bound) still opens a slow drive: a permit
    that cannot judge never cuts the measured motion's own check, the output is capped at the wheels."""
    floor = Floor("ok", 1.0)
    r = armed(drig(floor=floor, duty_cap=0.05))
    r.run(30, teleop=FWD)  # the MTs turn: measured from here
    r.run(120, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0})
    floor.reason, floor.limit = "blocked", 0.0
    r.run(20, teleop=held(False))
    assert r.recs[-1]["speed_invalid"] is None
    floor.reason = "scan_stale"
    n = len(r.sent)
    r.run(60, teleop=held(False))
    assert 0.0 < top_wheel(r, n) <= 0.5 * r.bridge._duty_now() / 0.5 / KFF + 1e-6  # noqa: SLF001
    assert not stops(r)


@pytest.mark.parametrize("direction", [1, -1])
def test_a_permit_that_cannot_judge_passes_a_motion_check_above_the_halved_cap(direction):
    """P1-2's mechanism: the stand's speed bound (0.035 m/s on the real link) above the halved cap (0.031 m/s at duty
    0.05) is asked of both directions by the direction rule; with no obstacle judgement it passes, the wheels' cap
    bounds the output."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.05))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(2, teleop=held(False))
    assert r.bridge.permit_view()["latched"]
    cap = r.bridge._cap_axle_mps(direction)  # noqa: SLF001
    lim, why = r.bridge._permit((0.0,), direction, cap + 0.01)  # noqa: SLF001
    assert lim >= cap + 0.01 and why.startswith("unjudgeable:scan_stale")


def test_an_obstacle_seen_with_the_keys_up_does_not_latch_a_new_press():
    """Codex impl review round 2 P2-3: the obstacle zero held while the controls were let go belongs to no input; W
    pressed anew in the cycle the scan goes stale drives at the operator's full cap."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": True}})
    floor.reason = "scan_stale"
    n = len(r.sent)
    r.run(60, teleop=held(False))
    assert r.bridge.permit_view()["latched"] == {}
    assert top_wheel(r, n) > 0.5 * 0.10 / KFF + 1e-3


def test_the_first_duty_is_not_tied_to_a_latch_that_ended():
    """Codex impl review round 2 P2-4: a latch formed while disarmed and ended by the lidar's recovery leaves no
    'first duty' for the drive that follows under a judged permit."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(False))
    r.say("disarm")
    r.run(10, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(10, teleop=held(False))
    floor.reason, floor.limit = "ok", 1.0
    r.run(5, teleop=held(False))
    r.say("arm")
    r.run(15)
    r.run(40, teleop=held(False))
    assert r.nonzero_sent()
    evs = [e for rec in r.recs for e in rec.get("permit_events", ())]
    assert not [e for e in evs if e["kind"] == "lidar_unjudgeable_first_duty"], evs


def test_the_shown_permit_limit_is_the_output_cap_while_the_permit_cannot_judge():
    """Codex impl review round 3 P2-3: the motion check passes a permit that cannot judge at its own speed, but the
    console's 'limit' is what the wheels may get -- the effective cap, halved while latched."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.05))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    r.run(5, teleop=held(False))
    cap = r.bridge._cap_axle_mps(1)  # noqa: SLF001
    assert r.bridge.shown_permit({"limit_mps": 0.13207, "reason": "unjudgeable:scan_stale"}) == \
        {"limit_mps": pytest.approx(cap), "reason": "unjudgeable:scan_stale"}
    floor.reason = "ok"
    floor.limit = 1.0
    r.run(3, teleop=held(False))
    assert r.bridge.shown_permit({"limit_mps": 0.5, "reason": "ok"}) == {"limit_mps": 0.5, "reason": "ok"}
    assert r.bridge.shown_permit(None) is None


class DirFloor:
    """A floor permit per direction: {direction: (limit, reason)}."""

    def __init__(self, table):
        self.table = table

    def __call__(self, curvatures, direction, check):
        return self.table[direction]


def test_the_first_duty_is_one_the_board_applied_after_the_latch_in_its_direction():
    """Codex impl review round 3 P2-4: reversing with an obstacle zero remembered ahead, the scan goes stale as W is
    pressed -- the reverse duty of the STATE in hand is not the forward latch's first duty."""
    floor = DirFloor({1: (0.0, "blocked"), -1: (1.0, "ok")})
    # no MT: the speed unmeasured, a reverse from the stand is checked in its own direction only
    r = armed(drig(floor=floor, duty_cap=0.10, cfg={"mt_installed": (False, False)}))
    r.run(20, teleop=held(False))
    r.run(40, teleop={"speed_ratio": -1.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": False}})
    assert r.host.state.duty_e4[0] < 0  # still reversing
    floor.table[1] = (0.0, "scan_stale")
    r.run(120, teleop=held(False))
    evs = [e for rec in r.recs for e in rec.get("permit_events", ())]
    first = [e for e in evs if e["kind"] == "lidar_unjudgeable_first_duty"]
    assert any(e["kind"] == "lidar_unjudgeable" for e in evs)
    assert first and all(min(e["duty"]) > 0 for e in first), evs


def test_drives_queued_before_the_latch_never_go_out_after_it():
    """Codex impl review round 4 P1-2: a forward DRIVE made at the full cap is still queued (the writer behind) when
    the obstacle zero and then the stale scan latch the cap; it is not written after the latch, and the first duty
    recorded for the latch is one made under the halved cap."""
    floor = DirFloor({1: (1.0, "ok"), -1: (1.0, "ok")})
    r = armed(drig(floor=floor, duty_cap=0.10, cfg={"mt_installed": (False, False)}))
    fwd = {"speed_ratio": 1.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": False}}
    r.run(40, teleop=fwd)
    r.cycle(teleop=fwd, transmit=False)  # the full-cap DRIVE stays queued
    floor.table[1] = (0.0, "blocked")
    r.cycle(teleop=fwd, transmit=False)
    floor.table[1] = (0.0, "scan_stale")
    r.cycle(teleop=fwd, transmit=False)  # the latch forms here
    assert any(e["kind"] == "lidar_unjudgeable" for e in r.recs[-1].get("permit_events", ())), r.recs[-1]
    since = len(r.sent)
    f = r.host.next_frame(r.now)  # the writer catches up one frame
    if f is not None:
        r.host.frame_written(f, r.now)
        for m in r.dec.feed(f.data, r.now):
            r.sent.append((r.now, m.message))
            r.mcu.receive(m.message, f.seq)
    r.run(20, teleop=fwd)
    half = 0.10 * rt.LATCH_CAP_FACTOR
    after = r.nonzero_sent(since)
    assert after and all(KFF * max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) <= half + 1e-9
                         for m in after), [(m.left_wheel_rad_s, m.right_wheel_rad_s) for m in after]
    evs = [e for rec in r.recs for e in rec.get("permit_events", ())]
    first = [e for e in evs if e["kind"] == "lidar_unjudgeable_first_duty"]
    assert first and all(max(abs(d) for d in e["duty"]) <= half + 1e-3 for e in first), first


def test_the_shown_permit_limit_follows_the_turn_and_stays_none_without_a_limit():
    """Codex impl review round 4 P2-2: turning under a latched cap the outer wheel bounds the axle speed below the
    straight-ahead cap -- the console's limit is that speed; a permit with no limit (a STOP) keeps none."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.05))
    turn = {"speed_ratio": 1.0, "curvature_ratio": 1.0, "extra": {"drive_input_released": False}}
    r.run(20, teleop=turn)
    floor.reason = "scan_stale"
    r.run(60, teleop=turn)
    (m,) = r.nonzero_sent()[-1:]
    kin = r.bridge.kin
    kappa = kin.held_curvature((m.steering_rad,))
    assert kappa and abs(kappa) > 0.1, m
    shown = r.bridge.shown_permit({"limit_mps": 0.13207, "reason": "unjudgeable:scan_stale"})["limit_mps"]
    top = max(abs(float(w)) for w in kin.command(shown, kappa).wheel_rates_rad_s)
    assert KFF * top == pytest.approx(0.05 * rt.LATCH_CAP_FACTOR, rel=1e-6)
    assert shown < r.bridge._cap_axle_mps(1)  # noqa: SLF001 -- below the straight-ahead cap
    assert r.bridge.shown_permit({"limit_mps": None, "reason": "stop"}) == {"limit_mps": None, "reason": "stop"}


def test_a_disarm_waiting_behind_a_parts_request_holds_the_motion_that_cycle():
    """Codex impl review rounds 5-6 P1-1: driving, the console sends a targets request, an MT off and a disarm in one
    cycle -- the MT off waits behind the targets request and the disarm waits behind it in its place; the DRIVE of
    that cycle is a hard zero, and the next cycle takes the MT off, then the disarm."""
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(30, teleop=FWD)
    assert r.nonzero_sent(len(r.sent) - 3)

    def three(rr):
        rr.say("targets_request")
        rr.say("parts_set", part="mt_left", off=True, request_token=tok, request_seq=1)
        rr.say("disarm")
    n = len(r.sent)
    rec = r.cycle(teleop=FWD, before=three)
    assert rec.get("motion_held") is True
    drives = [m for _t, m in r.sent[n:] if isinstance(m, Drive)]
    assert drives and all(m.left_wheel_rad_s == 0.0 and m.right_wheel_rad_s == 0.0 for m in drives), drives
    assert r.arbiter.armed  # the disarm not yet taken
    r.cycle(teleop=FWD)
    assert not r.arbiter.armed and r.bridge.part_off["mt_left"] is True


def test_the_latch_voids_a_drive_in_flight():
    """Codex impl review round 6 P1-2: at the latch the DRIVE the adapter may be writing is voided (the adapter
    abandons it with the poison), once per latch."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    calls = []
    r.host.void_inflight_drive = lambda now_ns, why: calls.append(why) or False
    r.run(20, teleop=held(False))
    assert calls == []
    floor.reason = "scan_stale"
    r.run(5, teleop=held(False))
    assert calls == ["latch"]


def test_a_held_cycle_cuts_the_drives_still_pending():
    """Codex impl review round 7 P1-1: driving, a forward DRIVE still queued (the writer behind) when a disarm waits
    behind a parts request -- the held cycle drops it and voids the one in flight, so the board's next DRIVE is the
    hard zero."""
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(30, teleop=FWD)
    r.cycle(teleop=FWD, transmit=False)  # a forward DRIVE stays queued
    voids = []
    void = r.host.void_inflight_drive
    r.host.void_inflight_drive = lambda now_ns, why, **kw: voids.append(why) or void(now_ns, why, **kw)

    def three(rr):
        rr.say("targets_request")
        rr.say("parts_set", part="mt_left", off=True, request_token=tok, request_seq=1)
        rr.say("disarm")
    rec = r.cycle(teleop=FWD, before=three, transmit=False)
    assert rec.get("motion_held") is True and voids == ["motion_held"]
    f = r.host.next_frame(r.now)
    assert f is not None
    (m,) = [x.message for x in r.dec.feed(f.data, r.now)]
    assert isinstance(m, Drive) and m.left_wheel_rad_s == 0.0 and m.right_wheel_rad_s == 0.0, m


def test_a_held_cycle_cuts_even_when_the_output_returns_early():
    """Codex impl review round 8 P1-2: the cut belongs to the held cycle itself, not to the output stage -- an
    arming change (DISARMING) that returns before the output still leaves no old nonzero DRIVE pending."""
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(30, teleop=FWD)
    cuts = []
    r.host.void_inflight_drive = lambda now_ns, why, **kw: cuts.append(why) or False
    r.bridge._output = lambda *a, **k: 0.0  # noqa: SLF001 -- the early return of a non-READY phase

    def three(rr):
        rr.say("targets_request")
        rr.say("parts_set", part="mt_left", off=True, request_token=tok, request_seq=1)
        rr.say("disarm")
    rec = r.cycle(teleop=FWD, before=three)
    assert rec.get("motion_held") is True and cuts == ["motion_held"]


def test_a_held_cycle_cuts_a_steering_only_drive_and_keeps_its_own_zero():
    """Codex impl review round 9 P1-3: a DRIVE with the wheels at zero that turns the steering, still queued when a
    disarm waits behind a parts request, is cut; the held cycle's own zero is kept by the next held cycle's cut."""
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(10)
    r.cycle(teleop={"speed_ratio": 0.0, "curvature_ratio": 1.0, "extra": {"drive_input_released": False}},
            transmit=False)
    old = r.host.last_queued_seq

    def five(rr):  # ordinary and parts requests in turn ahead of the disarm: two held cycles
        rr.say("targets_request")
        rr.say("parts_set", part="mt_left", off=True, request_token=tok, request_seq=1)
        rr.say("targets_request")
        rr.say("parts_set", part="mt_left", off=False, request_token=tok, request_seq=2)
        rr.say("disarm")
    r.cycle(before=five, transmit=False)
    assert r.recs[-1].get("motion_held") is True
    seqs = [o.seq for o in r.host._outbox]  # noqa: SLF001
    assert old not in seqs and len(seqs) == 1, seqs  # the steering DRIVE cut, the held zero queued
    zero = seqs[0]
    r.cycle(transmit=False)
    assert r.recs[-1].get("motion_held") is True
    assert zero in [o.seq for o in r.host._outbox]  # noqa: SLF001 -- the first held zero still goes out


def test_a_boundary_in_a_degrade_cycle_cuts_the_nonzero_drives_on_their_way():
    """Codex impl review round 11 P1-1: a cycle whose requests end the control generation (here a disarm; a
    reconnect taking the lease the same way) takes back the nonzero DRIVEs still on their way -- queued or the one
    the adapter is writing -- as a held cycle does."""
    r = armed(drig())
    r.run(30, teleop=FWD)
    cuts = []
    void = r.host.void_inflight_drive
    r.host.void_inflight_drive = lambda now_ns, why, **kw: cuts.append(why) or void(now_ns, why, **kw)
    r.cycle(teleop=FWD, before=lambda rr: rr.say("disarm"))
    assert cuts == ["boundary"]


def _in_flight(r, **cycle):
    """A DRIVE made this cycle and handed to the adapter, its writing not finished."""
    r.cycle(transmit=False, **cycle)
    f = r.host.next_frame(r.now)
    assert f is not None and f.kind == "DRIVE", f
    return f


def test_a_stop_taken_before_the_cycle_still_voids_the_drive_in_flight():
    """Codex impl review round 12 P1-1: the CLI's handle_first takes the cycle's STOP (or a reconnect) before the
    core's cycle reads the arbiter -- the boundary is judged against the state the pending DRIVEs were made under,
    so the forward DRIVE being written is still voided."""
    r = armed(drig())
    r.run(30, teleop=FWD)
    f = _in_flight(r, teleop=FWD)
    assert f.nonzero

    def stop_first(rr):
        rr.say("stop")
        rr.link.handle_first(rr.now / 1e9, lambda msg: msg.get("t") in rt.PARTS_LEASED)
    r.cycle(before=stop_first, transmit=False)
    assert not r.arbiter.armed
    assert r.host.voided(f), r.recs[-1]


def test_a_disarm_then_arm_in_one_cycle_voids_the_drive_in_flight():
    """Codex impl review round 12 P1-1: a disarm and a new arm handled in the same cycle leave ``armed`` true and the
    control generation as it was, but the arming generation moves -- the old arming's DRIVE being written is voided."""
    r = armed(drig())
    r.run(30, teleop=FWD)
    f = _in_flight(r, teleop=FWD)
    g = r.arbiter.arm_gen

    def both(rr):
        rr.say("disarm")
        rr.say("arm")
    r.cycle(before=both, transmit=False)
    assert r.arbiter.armed and r.arbiter.arm_gen != g, (r.arbiter.armed, r.arbiter.arm_gen, g)
    assert r.host.voided(f), r.recs[-1]


def test_a_boundary_voids_a_steering_only_drive_in_flight():
    """Codex impl review round 12 P1-2: at a boundary a DRIVE with the wheels at zero that turns the steering is not
    a stop -- it is voided like a nonzero one (the arming zero alone goes on)."""
    r = armed(drig())
    r.run(10)
    f = _in_flight(r, teleop={"speed_ratio": 0.0, "curvature_ratio": 1.0,
                              "extra": {"drive_input_released": False}})
    assert not f.nonzero
    r.cycle(before=lambda rr: rr.say("disarm"), transmit=False)
    assert r.host.voided(f), r.recs[-1]


def _deliver(r, f):
    """The adapter finishes writing ``f`` and the stand-in MCU takes it (the rig's own transmit, one frame)."""
    r.host.frame_written(f, r.now)
    for m in r.dec.feed(f.data, r.now):
        r.sent.append((r.now, m.message))
        r.mcu.receive(m.message, f.seq)


def test_an_overspeed_stop_voids_the_drive_in_flight():
    """Codex impl review round 13 P1-1: the overspeed STOP is decided after the cycle's boundary check -- a stop the
    core takes itself cuts what is still on its way in the same cycle (the forward DRIVE being written is voided)."""
    r = armed(drig())
    r.run(30, teleop=FWD)
    f = _in_flight(r, teleop=FWD)  # a forward DRIVE being written
    assert f.nonzero
    r.mcu.extra_rate = 6.0
    rec = r.cycle(teleop=FWD, transmit=False)
    assert rec.get("stop") == "overspeed", rec.get("stop")
    assert r.host.voided(f), rec


@pytest.mark.parametrize("why", ["synthetic_scan", "state_delay_over_budget"])
def test_a_stop_above_the_cap_cuts_the_nonzero_drives_pending(why):
    """Codex impl review round 27 P1-1: a stop above the cap zeroes this cycle's output -- the nonzero DRIVEs made
    before it (one being written, one queued) never reach the board ahead of the zero."""
    floor = Floor("ok", 1.0)
    r = armed(drig(floor=floor))
    r.run(30, teleop=FWD)
    f = _in_flight(r, teleop=FWD)
    assert f.nonzero
    r.cycle(teleop=FWD, transmit=False)  # one queued behind
    floor.reason, floor.limit = why, 0.0
    r.cycle(teleop=FWD, transmit=False)
    assert r.host.voided(f), r.recs[-1]
    while (g := r.host.next_frame(r.now)) is not None:
        assert not (g.kind == "DRIVE" and g.nonzero), g
        r.host.frame_written(g, r.now)


def test_an_obstacle_seen_after_driving_unjudged_cuts_the_nonzero_drives_pending():
    """Codex impl review round 28 P1-1: driving at the cap while the first scan is awaited (unjudgeable), the first
    valid scan sees an obstacle ahead -- the nonzero DRIVEs made before (one being written, one queued) never reach
    the board ahead of the zero."""
    floor = Floor("no_scan", 0.0)
    r = armed(drig(floor=floor))
    r.run(30, teleop=FWD)
    f = _in_flight(r, teleop=FWD)
    assert f.nonzero
    r.cycle(teleop=FWD, transmit=False)  # one queued behind
    floor.reason = "blocked"
    r.cycle(teleop=FWD, transmit=False)
    assert r.host.voided(f), r.recs[-1]
    while (g := r.host.next_frame(r.now)) is not None:
        assert not (g.kind == "DRIVE" and g.nonzero), g
        r.host.frame_written(g, r.now)


def test_a_permit_lowered_below_the_pending_drives_cuts_the_faster_ones():
    """Codex impl review round 29 P1-1: driving at the cap unjudged, the first valid scan lowers the permit (not to
    0) -- the DRIVEs made faster than it (one being written, one queued) never reach the board; what goes out after
    is under the new permit."""
    floor = Floor("no_scan", 0.0)
    r = armed(drig(floor=floor))
    r.run(30, teleop=FWD)
    f = _in_flight(r, teleop=FWD)
    assert f.nonzero
    r.cycle(teleop=FWD, transmit=False)  # one queued behind
    lim = 0.02
    floor.reason, floor.limit = "ok", lim
    r.cycle(teleop=FWD, transmit=False)
    assert r.host.voided(f), r.recs[-1]
    top = lim / min(r.bridge.params.radius_m) + 1e-6  # straight: both wheels at v / r
    while (g := r.host.next_frame(r.now)) is not None:
        if g.kind == "DRIVE":
            (m,) = [x.message for x in r.dec.feed(g.data, r.now)]
            assert max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) <= top, m
        r.host.frame_written(g, r.now)


def test_the_final_checks_lower_permit_cuts_the_faster_drives_pending(monkeypatch):
    """Codex impl review round 30 P1-1: the arbiter's permit is high, the final check at the steering submitted gives
    a lower one that the new (slower) output passes -- the DRIVEs made faster than that permit never reach the
    board."""
    r = armed(drig(floor=Floor("ok", 1.0)))
    r.run(30, teleop=FWD)
    f = _in_flight(r, teleop=FWD)
    assert f.nonzero
    r.cycle(teleop=FWD, transmit=False)  # one queued behind
    lim, slow = 0.03, 0.013
    final = {"on": False}  # only the final check (at the steering submitted) sees the lower permit
    orig, real = r.bridge._permit, rt.output_direction_check  # noqa: SLF001

    def check(fn, sp, req, out, cmd, **kw):
        final["on"] = True
        try:
            return real(fn, sp, req, math.copysign(min(abs(out), slow), out), cmd, **kw)
        finally:
            final["on"] = False
    monkeypatch.setattr(r.bridge, "_permit", lambda c, d, v: (lim, "ok") if final["on"] else orig(c, d, v))
    monkeypatch.setattr(rt, "output_direction_check", check)
    r.cycle(teleop=FWD, transmit=False)
    assert r.recs[-1]["applied"]["speed_mps"] == pytest.approx(slow, rel=1e-3), r.recs[-1]["applied"]
    assert r.host.voided(f), r.recs[-1]
    top = lim / min(r.bridge.params.radius_m) + 1e-6
    while (g := r.host.next_frame(r.now)) is not None:
        if g.kind == "DRIVE":
            (m,) = [x.message for x in r.dec.feed(g.data, r.now)]
            assert max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) <= top, m
        r.host.frame_written(g, r.now)


def test_a_late_zero_does_not_shorten_the_boards_reversal_wait():
    """Codex impl review round 31 P1-1 (plan 2.3): both MTs unmeasured, forward, then back -- the zero DRIVE leaves
    the host 60 ms late; the first DRIVE the other way reaches the board only REVERSE_HOLD_S after the board reports
    no duty (its own time), not after the host queued the zero."""
    mcu = DegradeMcu()
    mcu.frozen = {0, 1}
    r = armed(drig(floor=Floor("ok", 1.0), mcu=mcu))
    r.run(30, teleop=FWD)
    back = {"speed_ratio": -1.0, "curvature_ratio": 0.0}
    seen = {"zero_ns": None, "last": None}

    def watch():  # the board's own report: since when it applies no duty (the last such stretch kept)
        if any(r.host.state.duty_e4):
            if seen["zero_ns"] is not None:
                seen["last"] = seen["zero_ns"]
            seen["zero_ns"] = None
        elif seen["zero_ns"] is None:
            seen["zero_ns"] = r.now

    def pump():
        while (f := r.host.next_frame(r.now)) is not None:
            _deliver(r, f)
    held = 0
    n = len(r.sent)
    for _ in range(80):
        r.cycle(teleop=back, transmit=False)
        watch()
        if r.recs[-1]["applied"]["speed_mps"] == 0.0 and held < 4:
            held += 1  # the zero (and the next cycles' frames) wait 80 ms in the host
            continue
        pump()
        # round 32: while the gate holds the reversal the board keeps getting zeros -- its command never expires
        assert r.mcu.mode == Mode.ARMED and not r.recs[-1].get("stop"), (r.mcu.mode, r.recs[-1].get("stop"))
    assert held == 4
    first = next(t for t, m in r.sent[n:] if isinstance(m, Drive) and m.left_wheel_rad_s < 0)
    z = seen["last"]
    assert z is not None and first - z >= (rt.REVERSE_HOLD_S - 0.010) * 1e9, (first - z) / 1e9


def test_a_reversal_with_an_invalid_speed_waits_on_the_board_though_the_mts_are_sound():
    """Codex impl review round 32: the MTs sound, but the STATEs 30 ms apart (no_interval) make the speed reading
    invalid -- with the zero 60 ms late, a reversal still waits REVERSE_HOLD_S of the board's own zero (its time),
    as with no MT."""
    from test_teleop_bridge_cycle import MS, encode
    r = armed(drig(floor=Floor("ok", 1.0)))
    # 0.2 m/s as before the 0.5 m/s teleop cap of 2026-12-08: from 0.5 m/s the output's slew to 0 takes longer, and
    # in this harness (STATEs without round trips) the delay bound grows past the 50 ms freshness limit first --
    # a stale stop (kept: no fresh STATE), not the invalid speed, which a DEGRADE session never stops on
    r.run(30, teleop={"speed_ratio": 0.4, "curvature_ratio": 0.0})
    seen = {"zero_us": None, "rev_us": None}
    recv = r.mcu.receive

    def receive(msg, seq):
        before = getattr(r.mcu, "cmd", None)
        recv(msg, seq)
        if isinstance(msg, Drive):
            if msg.left_wheel_rad_s == 0.0 and msg.right_wheel_rad_s == 0.0:
                if before and any(before) and seen["zero_us"] is None:
                    seen["zero_us"] = r.mcu.t_us
            elif msg.left_wheel_rad_s < 0 and seen["rev_us"] is None:
                seen["rev_us"] = r.mcu.t_us
    r.mcu.receive = receive
    back = {"speed_ratio": -1.0, "curvature_ratio": 0.0}
    invalid = held = 0
    for _ in range(60):  # one STATE every 30 ms
        r.now += 30 * MS
        r.mcu.advance(30_000)
        r.host.on_bytes(encode(r.mcu.state(), 1), r.now)
        r.host.tick(r.now)
        r._pump()  # noqa: SLF001
        r.echo()
        r.teleop(**back)
        rec = r.bridge.cycle(r.now)
        r.recs.append(rec)
        invalid += rec.get("speed") is None
        if rec["applied"]["speed_mps"] == 0.0 and held < 2:
            held += 1  # the zero waits 60 ms in the host
            continue
        while (f := r.host.next_frame(r.now)) is not None:
            _deliver(r, f)
    assert invalid > 10 and held == 2
    assert seen["zero_us"] is not None and seen["rev_us"] is not None, seen
    assert seen["rev_us"] - seen["zero_us"] >= rt.REVERSE_HOLD_S * 1e6, (seen["rev_us"] - seen["zero_us"]) / 1e6


def test_a_forward_never_seen_in_a_state_still_waits_on_the_board_before_reversing():
    """Codex impl review round 33 P1-2: both MTs frozen, from a stand one forward cycle whose duty no received STATE
    shows, then back with the zero 20 ms late -- the forward DRIVE that went out may have been applied: the reversal
    waits REVERSE_HOLD_S after the board reports no duty having received it (the board's own receipt times)."""
    from test_teleop_bridge_cycle import MS, encode
    mcu = DegradeMcu()
    mcu.frozen = {0, 1}
    r = armed(drig(floor=Floor("ok", 1.0), mcu=mcu))
    r.run(10, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0})
    seen = {"fwd_us": None, "zero_us": None, "rev_us": None}
    recv = r.mcu.receive

    def receive(msg, seq):
        recv(msg, seq)
        if isinstance(msg, Drive):
            if msg.left_wheel_rad_s > 0 and seen["fwd_us"] is None:
                seen["fwd_us"] = r.mcu.t_us
            elif msg.left_wheel_rad_s == 0.0 and seen["fwd_us"] is not None and seen["zero_us"] is None:
                seen["zero_us"] = r.mcu.t_us
            elif msg.left_wheel_rad_s < 0 and seen["rev_us"] is None:
                seen["rev_us"] = r.mcu.t_us
    r.mcu.receive = receive

    def cycle(teleop, *, hide=False, transmit=True):
        for _ in range(2):
            r.now += 10 * MS
            r.mcu.advance(10_000)
            st = r.mcu.state()
            if hide:  # a STATE taken before the forward DRIVE reached the board (the ones after it lost)
                st = replace(st, duty_e4=(0, 0, 0, 0), last_rx_seq=rx0)
            r.host.on_bytes(encode(st, 1), r.now)
        r.host.tick(r.now)
        r._pump()  # noqa: SLF001
        r.echo()
        r.teleop(**teleop)
        r.recs.append(r.bridge.cycle(r.now))
        if transmit:
            while (f := r.host.next_frame(r.now)) is not None:
                _deliver(r, f)

    back = {"speed_ratio": -1.0, "curvature_ratio": 0.0}
    rx0 = r.mcu.rx
    cycle(FWD)  # the forward DRIVE goes out
    assert seen["fwd_us"] is not None
    cycle(back, hide=True, transmit=False)  # no STATE shows its duty; the zero waits
    cycle(back, hide=True)  # still none; the zero goes out 20 ms late
    for _ in range(60):
        cycle(back)
    assert seen["zero_us"] is not None and seen["rev_us"] is not None, seen
    assert seen["rev_us"] - seen["zero_us"] >= rt.REVERSE_HOLD_S * 1e6, (seen["rev_us"] - seen["zero_us"]) / 1e6


def test_the_record_of_the_cycle_that_blocks_says_blocked():
    """Codex impl review round 29 P2-2: the cycle's record carries the view after its own output -- the first cycle
    held at 0 by the permit says blocked, the first one driving again says nothing."""
    floor = Floor("ok", 1.0)
    r = armed(drig(floor=floor))
    r.run(30, teleop=FWD)
    floor.reason, floor.limit = "blocked", 0.0
    r.cycle(teleop=FWD)
    assert r.recs[-1]["permit"]["stopped"] == "blocked", r.recs[-1]["permit"]
    floor.reason, floor.limit = "ok", 1.0
    r.cycle(teleop=FWD)
    assert r.recs[-1]["permit"]["stopped"] is None, r.recs[-1]["permit"]


def test_a_reversal_wait_shows_the_output_held():
    """Codex impl review round 29 P2-3: a reverse asked while the open-loop forward output stands waits
    (REVERSE_HOLD_S) -- the view says the output is held for it, latched or not."""
    floor = Floor("no_scan", 0.0)
    mcu = DegradeMcu()
    mcu.frozen = {0, 1}  # both MTs unmeasured: the open loop's reversal waits
    r = armed(drig(floor=floor, mcu=mcu))
    r.run(30, teleop=FWD)
    back = {"speed_ratio": -1.0, "curvature_ratio": 0.0}
    seen = []
    for _ in range(40):
        r.cycle(teleop=back)
        if r.arbiter.drive.reverse_wait:
            seen.append((r.recs[-1]["applied"]["speed_mps"], r.recs[-1]["permit"]["stopped"]))
    # round 30 P2-2: while the forward output still slows down it is not shown as 0
    assert any(v != 0.0 for v, _ in seen) and any(v == 0.0 for v, _ in seen), seen
    assert all((x == "reverse_wait") == (v == 0.0) for v, x in seen), seen


def test_a_lowered_duty_cap_cuts_the_drives_made_under_the_old_one():
    """Codex impl review round 13 P1-2 (plan 2.4: the cap takes effect with no delay): lowering the cap voids the
    nonzero DRIVE being written and drops the queued ones made under the old cap; what goes out after is under the
    new cap."""
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(30, teleop=FWD)
    r.cycle(teleop=FWD, transmit=False)  # one queued behind
    f = r.host.next_frame(r.now)
    assert f is not None and f.nonzero
    r.cycle(teleop=FWD, transmit=False,
            before=lambda rr: rr.say("duty_cap_set", value=0.05, request_token=tok, request_seq=1))
    assert r.bridge.duty_cap == 0.05
    assert r.host.voided(f), r.recs[-1]
    n = len(r.sent)
    r.run(5, teleop=FWD)
    out = r.nonzero_sent(n)
    assert out and all(KFF * max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) <= 0.05 + 1e-9 for m in out), \
        [(m.left_wheel_rad_s, m.right_wheel_rad_s) for m in out]


def test_a_slightly_lowered_cap_keeps_the_drives_already_under_it():
    """Codex impl review round 14 P1-1: only what the new cap forbids is cut -- a DRIVE in flight and one queued that
    are already under the lowered cap go on (a void spends the link's room on the poison, and a needless one let the
    MCU's command expire)."""
    r = drig(arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(30, teleop=FWD)
    r.cycle(teleop=FWD, transmit=False)
    r.cycle(teleop=FWD, transmit=False)  # two behind: one in flight, one queued
    f = r.host.next_frame(r.now)
    assert f is not None and f.nonzero
    queued = [o for o in r.host._outbox if o.kind == "DRIVE"]  # noqa: SLF001
    assert queued
    r.cycle(teleop=FWD, transmit=False,
            before=lambda rr: rr.say("duty_cap_set", value=0.29, request_token=tok, request_seq=1))
    assert r.bridge.duty_cap == 0.29
    assert not r.host.voided(f)
    left = [o for o in r.host._outbox if o.kind == "DRIVE"]  # noqa: SLF001
    assert all(any(o is q for q in left) for o in queued)


def test_the_first_duty_shown_in_the_cycle_the_latch_ends_is_still_recorded():
    """Codex impl review round 14 P2-3: the STATE that shows the latch's first applied duty arrives in the cycle the
    controls are let go (the latch ends there) -- the STATE in hand is checked before the wait is dropped."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    for _ in range(80):
        r.cycle(teleop=held(False))
        if r.bridge._first_duty.get(1, {}).get("seq") is not None:  # noqa: SLF001 -- the first DRIVE after it made
            break  # and written at the cycle's end: the board takes it, its STATE comes in the next cycle
    else:
        raise AssertionError("no DRIVE after the latch")
    r.cycle(teleop=held(True))  # the controls let go: the latch ends in the cycle that STATE is read
    evs = [e for rec in r.recs for e in rec.get("permit_events", ())]
    first = [e for e in evs if e["kind"] == "lidar_unjudgeable_first_duty"]
    assert len(first) == 1 and max(first[0]["duty"]) > 0, evs


def test_the_first_duty_is_found_in_any_state_of_the_cycle():
    """Codex impl review round 15 P2-2: two STATEs in one cycle -- ARMED with the first duty, then STOPPING with
    none: the first duty is the earlier one's."""
    floor = Floor("blocked", 0.0)
    r = armed(drig(floor=floor, duty_cap=0.10))
    r.run(20, teleop=held(False))
    floor.reason = "scan_stale"
    for _ in range(80):
        r.cycle(teleop=held(False))
        if r.bridge._first_duty.get(1, {}).get("seq") is not None:  # noqa: SLF001
            break
    else:
        raise AssertionError("no DRIVE after the latch")
    state = r.mcu.state

    def armed_then_stopping():
        s = state()
        if not hasattr(armed_then_stopping, "n"):
            armed_then_stopping.n = 0
        armed_then_stopping.n += 1
        if armed_then_stopping.n == 2:  # the cycle's second STATE: the board stopping, its duty gone
            return replace(s, mode=Mode.STOPPING, duty_e4=(0, 0, 0, 0))
        return s
    r.mcu.state = armed_then_stopping
    r.cycle(teleop=held(False))
    r.mcu.state = state
    evs = [e for rec in r.recs for e in rec.get("permit_events", ())]
    first = [e for e in evs if e["kind"] == "lidar_unjudgeable_first_duty"]
    assert len(first) == 1 and max(first[0]["duty"]) > 0, evs


def test_latches_of_both_directions_in_one_cycle_each_get_their_first_duty():
    """Codex impl review round 13 P2-5: still rolling forward with reverse asked, both directions' obstacle zeros
    turn unjudgeable in the same cycle -- the reverse latch's first applied duty is recorded too (the second latch
    does not overwrite the first one's wait)."""
    floor = DirFloor({1: (1.0, "ok"), -1: (1.0, "ok")})
    r = armed(drig(floor=floor, duty_cap=0.10))
    rev = {"speed_ratio": -1.0, "curvature_ratio": 0.0, "extra": {"drive_input_released": False}}
    r.run(40, teleop={**rev, "speed_ratio": 1.0})
    floor.table[1], floor.table[-1] = (0.0, "blocked"), (0.0, "blocked")
    r.run(2, teleop=rev)
    floor.table[1], floor.table[-1] = (0.0, "scan_stale"), (0.0, "scan_stale")
    r.run(150, teleop=rev)
    evs = [e for rec in r.recs for e in rec.get("permit_events", ())]
    latched = {e["direction"] for e in evs if e["kind"] == "lidar_unjudgeable"}
    assert latched == {1, -1}, evs
    first = [e for e in evs if e["kind"] == "lidar_unjudgeable_first_duty"]
    assert any(e["direction"] == -1 and max(e["duty"]) < 0 for e in first), evs


def test_a_reversal_being_written_when_the_speed_turns_invalid_is_dropped():
    """Lead 2026-12-05 after the narrow Codex check could not run: the first reverse DRIVE is handed out over a
    measured stand (both MTs, valid speed: no board-side wait); while it is still being written the speed reading
    turns invalid (STATEs 30 ms apart) -- asked again, it is judged against the board's direction before it passed,
    so within REVERSE_HOLD_S of the board's zero it is dropped."""
    from test_teleop_bridge_cycle import MS, encode
    r = armed(drig(floor=Floor("ok", 1.0)))
    r.run(30, teleop=FWD)
    back = {"speed_ratio": -1.0, "curvature_ratio": 0.0}
    half = None
    zero_us = None  # the MCU time since which the board has reported no wheel duty
    for _ in range(100):
        r.cycle(teleop=back, transmit=False)
        st = r.host.state
        if any(st.duty_e4[:2]):
            zero_us = None
        elif zero_us is None:
            zero_us = st.mcu_time_us
        f = r.host.next_frame(r.now)
        while f is not None:
            if any(isinstance(m.message, Drive) and m.message.left_wheel_rad_s < 0 for m in r.dec.feed(f.data, r.now)):
                half = f  # the first reversal: left half written
                break
            _deliver(r, f)
            f = r.host.next_frame(r.now)
        if half is not None:
            break
    assert half is not None, "no reversal was handed out"
    assert zero_us is not None and r.host.state.mcu_time_us - zero_us < rt.REVERSE_HOLD_S * 1e6, zero_us
    r.now += 30 * MS  # the next STATE 30 ms on: the speed reading is invalid
    r.mcu.advance(30_000)
    r.host.on_bytes(encode(r.mcu.state(), 1), r.now)
    r.host.tick(r.now)
    r._pump()  # noqa: SLF001
    r.echo()
    r.teleop(**back)
    rec = r.bridge.cycle(r.now)
    assert rec.get("speed") is None, rec.get("speed")
    assert r.host.voided(half), "the reversal being written was kept after the speed turned invalid"


# ---------------------------------------------------------------- the real truck's R1/L1 lift (hardware-day item 6)
class LiftMcu(DegradeMcu):
    """A DEGRADE MCU whose lift follows the DRIVE's lift target at the board's 0.02 m/s (LIFT_HOLD keeps it)."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.lift, self.lift_target, self.lift_targets = 0.10, 0.10, []

    def receive(self, msg, seq):
        armed_before = self.mode
        super().receive(msg, seq)
        if isinstance(msg, Arm) and self.mode == Mode.ARMED and armed_before != Mode.ARMED:
            self.lift_target = self.lift  # the board's ARM takes the position as its target
        if isinstance(msg, Drive) and self.mode == Mode.ARMED and msg.arm_gen == self.gen and not msg.lift_hold:
            self.lift_target = msg.lift_m
            self.lift_targets.append(msg.lift_m)

    def advance(self, dt_us):
        super().advance(dt_us)
        if self.mode == Mode.ARMED:
            step = 0.02 * dt_us / 1e6
            self.lift += max(-step, min(step, self.lift_target - self.lift))

    def state(self):
        return replace(super().state(), lift_m=self.lift)


def lift_rig(**kw):
    r = armed(drig(mcu=LiftMcu(), **kw))
    r.run(5, teleop=lifting(0, released=True))
    return r


def lifting(d, *, released=None, drive_released=True, speed=0.0):
    return {"speed_ratio": speed, "curvature_ratio": 0.0, "deadman": True,
            "extra": {"lift_dir": d, "lift_input_released": released, "drive_input_released": drive_released}}


def test_r1_raises_the_fork_after_the_wheels_stood_and_the_release_holds_it():
    r = lift_rig()
    r.run(60, teleop=lifting(0, released=True))  # the wheels at 0 for over a second of the board's time
    h0 = r.mcu.lift
    n = len(r.sent)
    r.run(50, teleop=lifting(1, released=False))
    assert r.mcu.lift > h0 + 0.015  # about 1 s at 0.02 m/s
    assert not r.nonzero_sent(n)  # the wheels stay at 0 while the lift moves
    assert r.bridge.lift_view()["state"] == "jog"
    top = r.mcu.lift
    r.run(5, teleop=lifting(0, released=True))
    assert r.bridge.lift_view()["state"] == "hold"
    assert abs(r.mcu.lift - top) < 0.003  # the release holds near where it was let go
    assert r.mcu.lift_targets[-1] == pytest.approx(r.recs[-1]["lift"]["target_m"])


def test_a_press_with_the_drive_held_does_not_lift():
    r = lift_rig()
    r.run(60, teleop=lifting(0, released=True))
    h0 = r.mcu.lift
    r.run(30, teleop=lifting(1, released=False, drive_released=False, speed=1.0))
    assert abs(r.mcu.lift - h0) < 1e-6
    assert r.bridge.lift_view()["why"] == "drive_input"


def test_no_lift_until_the_wheels_have_stood_a_second():
    r = lift_rig()
    r.run(40, teleop=FWD)  # driving
    r.run(10, teleop=lifting(0, released=True))
    h0 = r.mcu.lift
    r.run(20, teleop=lifting(1, released=False))  # 0.4 s after the wheels stopped
    assert abs(r.mcu.lift - h0) < 1e-6 and r.bridge.lift_view()["why"] == "wheels_settling"
    r.run(10, teleop=lifting(0, released=True))  # the press held through the wait does not start it: press again
    r.run(60, teleop=lifting(0, released=True))
    r.run(20, teleop=lifting(1, released=False))
    assert r.mcu.lift > h0 + 0.005


def test_the_operators_lift_off_stops_a_jog_now_and_the_wheels_drive_again():
    r = lift_rig()
    r.run(60, teleop=lifting(0, released=True))
    r.run(20, teleop=lifting(1, released=False))
    r.bridge.set_part_off("lift", True)
    r.run(3, teleop=lifting(1, released=False))
    held = r.mcu.lift
    assert r.bridge.lift_view()["state"] == "hold" and r.bridge.lift_view()["why"] == "lift_off"
    r.run(40, teleop=lifting(1, released=False))
    assert abs(r.mcu.lift - held) < 0.002
    n = len(r.sent)
    r.run(60, teleop=FWD)
    assert r.nonzero_sent(n)  # settled: the drive goes on with the lift off


def test_r1_and_l1_never_jog_outside_degrade_or_before_a_release():
    r = armed(drig(mcu=LiftMcu()))
    r.run(80, teleop=lifting(1, released=False))  # held since the ARM, never released
    assert abs(r.mcu.lift - 0.10) < 1e-6
    plain = Rig(mcu=LiftMcu())
    plain.to_teleop()
    plain.arm()
    plain.run(80, teleop=lifting(1, released=True))
    plain.run(40, teleop=lifting(1, released=False))
    assert abs(plain.mcu.lift - 0.10) < 1e-6 and plain.bridge.lift_view() is None



def test_a_jog_frame_never_goes_after_the_host_revoked_its_arming():
    """Codex impl r1 P1-2: a bridge close's direct DISARM revokes the arming between cycles -- a jog frame the send
    gate is asked about again (a partial write) is refused."""
    r = lift_rig()
    r.run(60, teleop=lifting(0, released=True))
    r.run(5, teleop=lifting(1, released=False))
    core = r.bridge
    jog = core.lift_jog.jog_frames[-1]
    assert core._drive_gate(jog) is None
    r.host.request_disarm(r.now)
    assert core._drive_gate(jog) == "lift_jog"


def test_a_lift_off_waiting_behind_the_cycle_stops_the_jog_now():
    r = lift_rig()
    r.run(60, teleop=lifting(0, released=True))
    r.run(5, teleop=lifting(1, released=False))
    orig = r.bridge.link.begin

    def begin(*a, **k):
        out = orig(*a, **k)
        r.bridge.link.lift_off_held = True
        return out
    r.bridge.link.begin = begin
    r.cycle(teleop=lifting(1, released=False))
    assert r.bridge.lift_view()["state"] == "hold" and r.recs[-1]["lift"]["why"] == "lift_off"


def test_a_settle_timeout_is_recorded_for_the_console():
    r = lift_rig()
    r.run(60, teleop=lifting(0, released=True))
    r.run(10, teleop=lifting(1, released=False))
    r.bridge.lift_jog.events.append({"kind": "lift_settle_timeout", "hold_m": 0.1, "lift_m": 0.1})
    rec = r.cycle(teleop=lifting(0, released=True))
    assert rec["lift_events"][0]["kind"] == "lift_settle_timeout"


def test_a_neutral_queued_before_the_lift_came_back_on_is_not_the_release():
    """Codex impl r3: the console's neutral put in before its parts_set ON, both handled in the same cycle (the parts
    request first) -- the following R1 does not lift; a neutral sent after the ON does let a new press go."""
    r = drig(mcu=LiftMcu(), arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    r.run(5, teleop=lifting(0, released=True))
    r.cycle(teleop=lifting(0, released=True), before=lambda rr: rr.say(
        "parts_set", part="lift", off=True, request_token=tok, request_seq=1))
    r.run(60, teleop=lifting(0, released=True))
    assert r.bridge.part_off["lift"]
    r.cycle(teleop=lifting(0, released=True), before=lambda rr: rr.say(
        "parts_set", part="lift", off=False, request_token=tok, request_seq=2))
    assert not r.bridge.part_off["lift"]
    h0 = r.mcu.lift
    r.run(30, teleop=lifting(1, released=False))
    assert abs(r.mcu.lift - h0) < 1e-6 and r.bridge.lift_jog.need_release
    r.run(2, teleop=lifting(0, released=True))
    r.run(30, teleop=lifting(1, released=False))
    assert r.mcu.lift > h0 + 0.005


# ---------------------------------------------------------------- lift L2a-2: L1 lowers a cut multi-turn lift
CALIB = 0xB5AE16FC


class LowerMcu(LiftMcu):
    """A LiftMcu on a multi-turn image: it reports ``calib`` and records every DRIVE's lowering flag."""

    def __init__(self, calib=CALIB, **kw):
        super().__init__(**kw)
        self.calib, self.lowers, self.raises = calib, [], []

    def receive(self, msg, seq):
        super().receive(msg, seq)
        if isinstance(msg, Drive):
            self.lowers.append(msg.lift_lower)
            self.raises.append(msg.lift_raise)

    def state(self):
        return replace(super().state(), vehicle_calibration=self.calib)


def lower_rig(*, calibration=CALIB, board=True, mcu_calib=CALIB, cut=True):
    r = Rig(mcu=LowerMcu(calib=mcu_calib), arbiter_kw={"speed_unmeasured_ok": True},
            bridge_kw={"parts": parts(), "kff": KFF, "duty_cap": 0.30, "lift_lower_calibration": calibration})
    r.bridge.lift_lower_board = board
    armed(r)
    if cut:
        r.mcu.faults = FaultFlag.LIFT_SENSOR_INVALID
    r.run(60, teleop=lifting(0, released=True))  # the wheels stood for over a second
    return r


def test_l1_lowers_a_cut_multiturn_lift_with_the_wheels_at_zero():
    r = lower_rig()
    assert r.recs[-1]["parts"]["lift"] == "missing"
    assert r.bridge.lift_view()["lower"] == {"available": True, "why": None, "active": False,
                                             "calibration_mismatch": False}
    n, k = len(r.sent), len(r.mcu.lowers)
    r.run(20, teleop=lifting(-1, released=False))
    lowers = [m for _t, m in r.sent[n:] if isinstance(m, Drive) and m.lift_lower]
    assert lowers and all(not m.lift_hold and m.lift_m == 0.0 for m in lowers)  # 0: the board's own duty
    assert any(r.mcu.lowers[k:])
    assert not r.nonzero_sent(n)  # the wheels stay at 0 while lowering
    assert r.bridge.lift_view()["lower"]["active"] and r.recs[-1]["lift"]["mode"] == "lower"
    n = len(r.sent)
    r.run(5, teleop=lifting(0, released=True))  # let go: the next DRIVEs no longer ask
    later = [m for _t, m in r.sent[n:] if isinstance(m, Drive)]
    assert later and not any(m.lift_lower for m in later[1:])
    assert not r.bridge.lift_view()["lower"]["active"]


@pytest.mark.parametrize(("kw", "why"), [
    ({"calibration": None}, "unsupported"),
    ({"board": False}, "board_single_turn"),
    ({"cut": False}, "not_cut"),
])
def test_l1_never_asks_to_lower_where_the_board_would_refuse(kw, why):
    r = lower_rig(**kw)
    n = len(r.sent)
    r.run(20, teleop=lifting(-1, released=False))
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] == why


# ---------------------------------------------------------------- lift by drive time: R1 and L1 without the encoder
def open_rig(press=None, **kw):
    """A board with the open-loop press (``ol=1``) and no multi-turn lift: this vehicle.yaml never lowered before."""
    r = Rig(mcu=LowerMcu(), arbiter_kw={"speed_unmeasured_ok": True},
            bridge_kw={"parts": parts(), "kff": KFF, "duty_cap": 0.30, "lift_lower_calibration": None,
                       "lift_press": press if callable(press) else (lambda: press or LiftPress()), **kw})
    r.bridge.lift_open_board = True
    armed(r)
    r.mcu.faults = FaultFlag.LIFT_SENSOR_INVALID
    r.run(60, teleop=lifting(0, released=True))
    return r


def drives(r, n):
    return [m for _t, m in r.sent[n:] if isinstance(m, Drive)]


def test_r1_raises_and_l1_lowers_a_lift_without_its_encoder_at_the_files_duty():
    r = open_rig(LiftPress(up_duty=0.25, down_duty=0.1))
    v = r.bridge.lift_view()
    assert v["raise"] == {"available": True, "why": None, "active": False, "duty": 0.25} and v["lower"]["available"]
    for way, flag, duty in ((1, "lift_raise", 0.25), (-1, "lift_lower", 0.1)):
        n = len(r.sent)
        r.run(20, teleop=lifting(way, released=False))
        asked = [m for m in drives(r, n) if getattr(m, flag)]
        assert asked and all(m.lift_m == pytest.approx(duty) and not m.lift_hold for m in asked)
        assert not r.nonzero_sent(n)
        v = r.bridge.lift_view()
        assert v["raise"]["active"] == (way > 0) and v["lower"]["active"] == (way < 0)
        n = len(r.sent)
        r.run(5, teleop=lifting(0, released=True))
        assert not any(m.lift_raise or m.lift_lower for m in drives(r, n)[1:])


@pytest.mark.parametrize(("way", "flag"), [(1, "lift_raise"), (-1, "lift_lower")])
def test_a_large_press_duty_climbs_from_its_soft_start_and_every_press_starts_there_again(way, flag):
    r = open_rig(LiftPress(up_duty=0.8, down_duty=0.8))
    for _press in range(2):
        n = len(r.sent)
        r.run(40, teleop=lifting(way, released=False))
        asked = [(t, m.lift_m) for t, m in r.sent[n:] if isinstance(m, Drive) and getattr(m, flag)]
        duties = [d for _t, d in asked]
        assert duties[0] == pytest.approx(0.35, abs=0.03) and duties == sorted(duties)
        assert max(b - a for a, b in zip(duties, duties[1:])) < 0.1 and duties[-1] == pytest.approx(0.8)
        n = len(r.sent)
        r.run(5, teleop=lifting(0, released=True))
        assert not any(m.lift_raise or m.lift_lower for m in drives(r, n)[1:])


def test_the_boards_own_lowering_duty_and_a_motor_wired_the_other_way():
    r = open_rig(LiftPress(up_duty=0.25))
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert [m.lift_m for m in drives(r, n) if m.lift_lower] and all(m.lift_m == 0 for m in drives(r, n) if m.lift_lower)
    r = open_rig(LiftPress(up_duty=0.25, reverse=True))
    n = len(r.sent)
    r.run(10, teleop=lifting(1, released=False))
    assert any(m.lift_lower and m.lift_m == pytest.approx(0.25) for m in drives(r, n))
    assert not any(m.lift_raise for m in drives(r, n)) and r.bridge.lift_view()["raise"]["active"]


def test_turning_the_press_round_needs_a_release():
    r = open_rig()
    r.run(10, teleop=lifting(1, released=False))
    n = len(r.sent)
    r.run(20, teleop=lifting(-1, released=False))
    assert not any(m.lift_lower or m.lift_raise for m in drives(r, n)[1:])
    r.run(3, teleop=lifting(0, released=True))
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert any(m.lift_lower for m in drives(r, n))


def test_the_duty_is_read_again_at_every_arming():
    now = {"press": LiftPress(up_duty=0.15)}
    r = open_rig(lambda: now["press"])
    now["press"] = LiftPress(up_duty=0.2)
    n = len(r.sent)
    r.run(10, teleop=lifting(1, released=False))
    assert {round(m.lift_m, 3) for m in drives(r, n) if m.lift_raise} == {0.15}  # this arming keeps its own
    r.bridge._read_press((99, 1))  # noqa: SLF001 -- the next arming
    assert r.bridge.lift_view()["raise"]["duty"] == 0.2


@pytest.mark.parametrize("way", (1, -1))
def test_a_button_held_through_a_blocker_never_starts_by_itself(way):
    """Codex PR 2 r1 P1-1: held while the wheels settle, the console not saying whether it was released."""
    r = open_rig()
    r.run(30, teleop={**lifting(0, released=True), "speed_ratio": 0.5})
    n = len(r.sent)
    held = lifting(way, released=None)
    r.run(150, teleop=held)
    assert not any(m.lift_raise or m.lift_lower for m in drives(r, n))
    r.run(3, teleop=lifting(0, released=True))
    r.run(10, teleop=held)
    assert any(m.lift_raise or m.lift_lower for m in drives(r, n))


def test_no_press_without_its_settings():
    """Codex PR 2 r1 P1-2: a file never read says nothing about which way the motor turns."""
    r = open_rig(lambda: None)
    n = len(r.sent)
    r.run(20, teleop=lifting(1, released=False))
    assert not any(m.lift_raise or m.lift_lower for m in drives(r, n))
    v = r.bridge.lift_view()
    assert v["raise"]["why"] == v["lower"]["why"] == "lift_timed_unreadable" and v["raise"]["duty"] is None


def test_r1_never_asks_an_older_board_to_raise():
    r = lower_rig()
    n = len(r.sent)
    r.run(20, teleop=lifting(1, released=False))
    assert not any(m.lift_raise for m in drives(r, n))
    assert r.bridge.lift_view()["raise"]["why"] == "board_no_raise"


def test_before_the_start_no_board_is_said_to_be_unable_to_raise():
    """The truck, 2026-12-24: ``board_no_raise`` with an image that raises, only because the link was not open yet."""
    r = lower_rig()
    r.bridge.lift_open_board, r.bridge.lift_lower_board = None, False
    r.run(2)
    assert r.bridge.lift_view()["raise"]["why"] == "not_armed"


def test_l1_lowers_with_a_warning_when_the_board_runs_another_calibration():
    """Plan 2026-12-11-fw-minimal-stops row 25: a multi-turn image with another calibration still lowers (open loop,
    the operator watches); the view says the heights are not to be trusted."""
    r = lower_rig(mcu_calib=CALIB ^ 1)
    n = len(r.sent)
    r.run(20, teleop=lifting(-1, released=False))
    assert any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["calibration_mismatch"] is True


def test_the_operators_lift_off_and_r1_never_lower():
    r = lower_rig()
    n = len(r.sent)
    r.run(20, teleop=lifting(1, released=False))  # R1 on a cut lift: nothing
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    r.bridge.set_part_off("lift", True)
    r.run(1)
    n = len(r.sent)
    r.run(20, teleop=lifting(-1, released=False))
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] == "not_cut"


def test_no_lowering_while_the_drive_is_held_or_the_wheels_settle():
    r = lower_rig()
    r.run(30, teleop=FWD)
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))  # under a second after the wheels stopped
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] in ("wheels_settling", "drive_input")


def test_the_lowering_frames_left_at_the_release_never_reach_the_board():
    """One unwritten cycle only (Codex L2a-2 r1 P2-5): the arming stays inside its deadline, so without the drop the
    first DRIVE written after the release would still lower."""
    r = lower_rig()
    r.run(3, teleop=lifting(-1, released=False))
    r.cycle(teleop=lifting(-1, released=False), transmit=False)  # this cycle's lowering frame stays unwritten
    assert r.bridge._lower_frames  # noqa: SLF001
    r.cycle(teleop=lifting(0, released=True), transmit=False)
    assert not r.bridge._lower_frames  # noqa: SLF001
    n = len(r.mcu.lowers)
    r.run(3, teleop=lifting(0, released=True))
    assert r.mcu.mode == Mode.ARMED  # still armed: what reaches the board is decided by the drop alone
    assert r.mcu.lowers[n:] and not any(r.mcu.lowers[n:])


class RollingLowerMcu(LowerMcu):
    """A LowerMcu whose wheels roll at ``roll`` rad/s with the duty at 0 (pushed, or coasting on a slope)."""

    roll = 0.0

    def advance(self, dt_us):
        super().advance(dt_us)
        for i in (0, 1):
            self.rate[i] += self.roll
            self.counts[i] += self.roll * dt_us / 1e6 * VEH.counts_per_wheel_rev[i] / (2 * math.pi)


def test_no_lowering_while_the_truck_rolls_at_zero_duty():
    """Codex L2a-2 r1 P1-1: the jog's measured stop holds the lowering too -- wheels at duty 0 that still roll."""
    r = Rig(mcu=RollingLowerMcu(), arbiter_kw={"speed_unmeasured_ok": True},
            bridge_kw={"parts": parts(), "kff": KFF, "duty_cap": 0.30, "lift_lower_calibration": CALIB})
    r.bridge.lift_lower_board = True
    armed(r)
    r.mcu.faults = FaultFlag.LIFT_SENSOR_INVALID
    r.run(30, teleop=FWD)
    r.run(120, teleop=lifting(0, released=True))
    assert r.arbiter.stop_confirmed  # measured, standing
    r.mcu.roll = 0.05 / VEH.wheel_radius_m[0]  # about 0.05 m/s with the duty at 0
    r.run(20, teleop=lifting(0, released=True))
    assert not r.arbiter.stop_confirmed
    n = len(r.sent)
    r.run(60, teleop=lifting(-1, released=False))
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] == "stand_unconfirmed"


@pytest.mark.parametrize("interrupt", ["r1_alongside", "lift_off_on"])
def test_a_held_l1_never_restarts_a_lowering_without_a_release(interrupt):
    """Codex L2a-2 r1 P1-2: a press that ended (R1 pressed alongside for a cycle, lift off -> on) does not resume while
    L1 stays down -- the board would take the DRIVE without the bit as a release and lower again; a real release
    (the console's lift_input_released, after the end) starts the next press."""
    r = lower_rig()
    r.run(10, teleop=lifting(-1, released=False))
    assert r.bridge.lift_view()["lower"]["active"]
    if interrupt == "r1_alongside":
        r.cycle(teleop=lifting(0, released=False))  # both buttons: the console sends 0, not released
    else:
        r.bridge.set_part_off("lift", True)
        r.run(2, teleop=lifting(-1, released=False))
        r.bridge.set_part_off("lift", False)
    n = len(r.sent)
    r.run(20, teleop=lifting(-1, released=False))
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] == "release_first"
    r.run(2, teleop=lifting(0, released=True))
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])


def test_one_mt_off_still_needs_the_other_wheel_standing():
    """Codex L2a-2 r2 P1-1: with one MT off the both-wheel stop is not measured, so the wheel still read has to stand
    on its own -- switching the other off while L1 is held never starts the lowering on a rolling truck."""
    r = Rig(mcu=RollingLowerMcu(), arbiter_kw={"speed_unmeasured_ok": True},
            bridge_kw={"parts": parts(), "kff": KFF, "duty_cap": 0.30, "lift_lower_calibration": CALIB})
    r.bridge.lift_lower_board = True
    armed(r)
    r.mcu.faults = FaultFlag.LIFT_SENSOR_INVALID
    r.run(30, teleop=FWD)
    r.run(120, teleop=lifting(0, released=True))
    r.mcu.roll = 0.05 / VEH.wheel_radius_m[0]
    r.run(20, teleop=lifting(0, released=True))
    n = len(r.sent)
    r.run(5, teleop=lifting(-1, released=False))
    r.bridge.set_part_off("mt_right", True)
    r.run(60, teleop=lifting(-1, released=False))
    assert not r.bridge.mt.measured()
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] == "stand_unconfirmed"
    r.mcu.roll = 0.0  # the left wheel stands: a released and pressed L1 lowers with the right MT still off
    r.run(60, teleop=lifting(0, released=True))
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])


def test_l1_held_while_the_lift_is_off_lowers_only_after_a_release():
    """Codex L2a-2 r2 P1-2: L1 pressed while the operator's lift off blocks the lowering, then the lift back on with
    L1 still down: nothing lowers until a release."""
    r = lower_rig()
    r.bridge.set_part_off("lift", True)
    r.run(5, teleop=lifting(-1, released=False))
    r.bridge.set_part_off("lift", False)
    n = len(r.sent)
    r.run(20, teleop=lifting(-1, released=False))
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] == "release_first"
    r.run(2, teleop=lifting(0, released=True))
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])


def test_a_release_carried_by_one_message_lets_the_next_press_lower():
    """Codex L2a-2 r2 P2-3: the message that ends the press is itself the release; the next press lowers."""
    r = lower_rig()
    r.run(10, teleop=lifting(-1, released=False))
    assert r.bridge.lift_view()["lower"]["active"]
    r.cycle(teleop=lifting(0, released=True))
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])


class RawZeroMcu(DegradeMcu):
    """The steering KTH frames arrive and pass the CRC, the axis stays invalid (a raw 0 since boot): the frame counter
    rises every STATE, the CRC error counter does not (``crc`` adds errors instead)."""

    frames = 0
    crc = False

    def state(self):
        self.frames = (self.frames + 20) & 0xFFFF
        errs = self.frames if self.crc else 0
        return replace(super().state(), kth_frames=(self.frames, 0), kth_crc_errors=(errs, 0))


@pytest.mark.parametrize("crc", [False, True])
def test_the_steering_row_names_a_raw_zero_sensor_and_not_a_crc_failure(crc):
    """2026-12-08: the board reads raw 0 since boot as a stuck-low MISO (firmware abs_axis.h); the console says a small
    turn by hand clears it -- only when the frames pass the CRC (a CRC failure is another fault)."""
    mcu = RawZeroMcu()
    mcu.crc = crc
    mcu.faults = FaultFlag.STEER_SENSOR_INVALID
    r = drig(mcu=mcu)
    armed(r)
    r.run(5, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0})
    view = r.bridge.parts_view()
    assert view["raw_zero"] == {"steering": not crc, "lift": False}
    mcu.faults = FaultFlag(0)
    r.run(2, teleop={"speed_ratio": 0.0, "curvature_ratio": 0.0})
    assert r.bridge.parts_view()["raw_zero"]["steering"] is False


def _gap_cycle(r, gap_ms, teleop):
    """One cycle whose only STATE comes ``gap_ms`` after the last (past the speed's dt_max: the speed is void)."""
    from forklift_core.mcu_link.messages import encode

    r.now += gap_ms * 1_000_000
    r.mcu.advance(gap_ms * 1000)
    r.host.on_bytes(encode(r.mcu.state(), 1), r.now)
    r.host.tick(r.now)
    r._pump()  # noqa: SLF001
    r.echo()
    r.teleop(**teleop)
    r.recs.append(r.bridge.cycle(r.now))
    while (f := r.host.next_frame(r.now)) is not None:
        r.host.frame_written(f, r.now)
        for x in r.dec.feed(f.data, r.now):
            r.sent.append((r.now, x.message))
            r.mcu.receive(x.message, f.seq)


def test_a_state_gap_on_a_rolling_truck_never_lowers_with_both_mts_ok():
    """Codex L2a-2 r3 P1-1: both MTs ok but the speed void after a STATE gap -- no measured stand, no lowering."""
    r = Rig(mcu=RollingLowerMcu(), arbiter_kw={"speed_unmeasured_ok": True},
            bridge_kw={"parts": parts(), "kff": KFF, "duty_cap": 0.30, "lift_lower_calibration": CALIB})
    r.bridge.lift_lower_board = True
    armed(r)
    r.mcu.faults = FaultFlag.LIFT_SENSOR_INVALID
    r.run(30, teleop=FWD)
    r.run(120, teleop=lifting(0, released=True))
    r.mcu.roll = 0.05 / VEH.wheel_radius_m[0]
    r.run(20, teleop=lifting(0, released=True))
    assert r.bridge.mt.measured() and not r.arbiter.stop_confirmed
    n = len(r.sent)
    for _ in range(5):
        _gap_cycle(r, 30, lifting(-1, released=False))
        r.cycle(teleop=lifting(-1, released=False))
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] in ("stand_unconfirmed", "release_first")


def test_l1_and_r1_held_while_the_lift_is_off_never_lower_when_r1_alone_lets_go():
    """Codex L2a-2 r3 P1-2: L1 with R1 sends 0 not released; held while the lift is off, then the lift on and R1 let
    go with L1 still down: nothing lowers until a real release."""
    r = lower_rig()
    r.bridge.set_part_off("lift", True)
    r.run(5, teleop=lifting(0, released=False))  # both buttons
    r.bridge.set_part_off("lift", False)
    r.run(2, teleop=lifting(0, released=False))
    n = len(r.sent)
    r.run(20, teleop=lifting(-1, released=False))  # R1 let go, L1 still held
    assert not any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])
    assert r.bridge.lift_view()["lower"]["why"] == "release_first"
    r.run(2, teleop=lifting(0, released=True))
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:])


def test_a_fault_bit_on_the_wheel_not_read_does_not_block_the_others_stand():
    """Codex L2a-2 r3 P2-3: ENCODER_JUMP_R with the right MT out; the left MT ok and standing lets L1 lower."""
    r = lower_rig()
    r.run(30, teleop=FWD)  # the MTs are seen to count
    r.run(120, teleop=lifting(0, released=True))
    r.mcu.faults = FaultFlag.LIFT_SENSOR_INVALID | FaultFlag.ENCODER_JUMP_R
    r.run(60, teleop=lifting(0, released=True))
    assert [w for w in (0, 1) if r.bridge.mt.status(w).state == rt.OK] == [0]
    n = len(r.sent)
    r.run(10, teleop=lifting(-1, released=False))
    assert any(isinstance(m, Drive) and m.lift_lower for _t, m in r.sent[n:]), r.bridge.lift_view()["lower"]
    # the stand judged on the left alone; both wheels judged still see the right's bit
    assert rt.counts_still(r.bridge.samples, PARAMS, wheels=(0,))
    assert not rt.counts_still(r.bridge.samples, PARAMS, wheels=(0, 1))
