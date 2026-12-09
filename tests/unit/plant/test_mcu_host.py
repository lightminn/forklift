"""P0-7 mcu_link host core (docs/plans/2026-11-11-sim-to-real-bringup.md 2.2, P0-7): operator authorization,
freshness, deadline-preserving DRIVE, frame outbox. No I/O here."""

import math

import pytest

from forklift_core.mcu_link.messages import (
    Arm,
    ClearFaults,
    Disarm,
    Drive,
    FaultFlag,
    LinkDecoder,
    McuState,
    Mode,
    RejectReason,
    StateFlag,
    encode,
)
from forklift_core.plant.mcu_host import Blocked, HostConfig, McuLinkHost
from forklift_core.plant.real_vehicle import RearDrive

MS = 1_000_000
BOOT = 0xB007
CFG = HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100, outbox_max=8)


def state(t_us, *, boot=BOOT, mode=Mode.DISARMED, gen=0, flags=StateFlag.DRIVERS_READY, steering=0.01,
          faults=None, reject=RejectReason.NONE, last_rx=0, counts=(0, 0)):
    faults = FaultFlag(0) if faults is None else faults
    return encode(McuState(t_us, boot, gen, last_rx, mode, reject, faults, counts[0], counts[1], 0.0, 0.0,
                           steering, 0.0, (0, 0, 0, 0), (0, 0, 0, 0), (0xC0,) * 4, 0, 0, flags), 1)


def drive_cmd(rate=1.0):
    return RearDrive(0.1, 0.0, rate, rate, 0.0, False)


class Rig:
    """Host + a log of everything, + helpers to drain the outbox as decoded messages."""

    def __init__(self, cfg=CFG):
        self.log = []
        self.host = McuLinkHost(cfg, log=lambda *a: self.log.append(a))
        self.t_us = 1_000_000  # MCU clock
        self.now = 10_000 * MS  # host monotonic ns

    def feed(self, dt_ms=10, **kw):
        self.t_us += dt_ms * 1000
        self.now += dt_ms * MS
        return self.host.on_bytes(state(self.t_us, **kw), self.now)

    def sent(self):
        dec, out = LinkDecoder(), []
        while (f := self.host.next_frame(self.now)) is not None:
            self.host.frame_written(f, self.now)
            out += [r.message for r in dec.feed(f.data, self.now)]
        return out

    def ready(self):
        """Operator arm -> ARMED -> zero DRIVE -> ZERO_SEEN."""
        self.feed()
        assert self.host.request_arm(self.now) is None
        assert [type(m) for m in self.sent()] == [Arm]
        self.feed(mode=Mode.ARMED, gen=1)
        zero = self.sent()
        assert len(zero) == 1 and isinstance(zero[0], Drive)
        self.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
        assert self.host.ready


def kinds(events):
    return [e.kind for e in events]


def test_first_state_and_freshness():
    r = Rig()
    assert not r.host.health(r.now).fresh
    assert "first_state" in kinds(r.feed())
    h = r.host.health(r.now)
    assert h.fresh and h.mode == Mode.DISARMED and h.boot_id == BOOT
    assert not r.host.health(r.now + 51 * MS).fresh


def test_operator_arm_sends_arm_then_one_zero_drive_holding_steering_and_lift():
    r = Rig()
    r.feed(steering=0.042)
    assert r.host.request_arm(r.now) is None
    (arm,) = r.sent()
    assert arm == Arm(BOOT, r.t_us)
    ev = r.feed(mode=Mode.ARMED, gen=1, steering=0.042)
    assert "zero_sent" in kinds(ev)
    (zero,) = r.sent()
    assert (zero.left_wheel_rad_s, zero.right_wheel_rad_s) == (0.0, 0.0)
    assert zero.steering_rad == pytest.approx(0.042) and zero.lift_hold and zero.arm_gen == 1
    assert not r.host.ready  # sending is not readiness
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) == Blocked("zero_pending")
    ev = r.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
    assert "armed_ready" in kinds(ev) and r.host.ready


def test_drive_validity_counts_from_the_echoed_state_receipt_and_never_passes_the_deadline():
    r = Rig()
    r.ready()
    rx = r.now
    echo = r.t_us
    expires = rx + 120 * MS
    r.now += 30 * MS  # sent 30 ms after the STATE arrived: still counted from its receipt
    assert r.host.drive(drive_cmd(), 0.0, True, expires, r.now) is None
    (d,) = r.sent()
    assert d.echo_mcu_time_us == echo and d.valid_after_echo_ms == 106  # 120 ms of MONOTONIC as MCU ms (hostclock v3)
    assert rx + d.valid_after_echo_ms * MS <= expires
    # The cap bounds it even when the decision lives longer.
    assert r.host.drive(drive_cmd(), 0.0, True, rx + 900 * MS, r.now) is None
    assert r.sent()[0].valid_after_echo_ms == 150
    assert r.host.drive(drive_cmd(), 0.0, True, rx + MS // 2, r.now) == Blocked("expired")


@pytest.mark.parametrize("setup,reason", [
    (lambda r: None, "no_state"),
    (lambda r: r.feed(), "not_authorized"),
])
def test_drive_is_blocked_without_authorization(setup, reason):
    r = Rig()
    setup(r)
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) == Blocked(reason)
    assert r.sent() == []


def test_stale_link_revokes_authorization_and_recovery_does_not_restore_it():
    """The MCU may still be ARMED when STATEs come back (Codex P0-7 P1): no DRIVE without a new operator arm."""
    r = Rig()
    r.ready()
    r.now += 60 * MS
    ev = r.host.tick(r.now)
    assert kinds(ev).count("stale") == 1 and "authorization_revoked" in kinds(ev)
    assert r.host.tick(r.now + MS) == []  # once
    ev = r.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
    assert "recovered" in kinds(ev) and not r.host.ready
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) == Blocked("not_authorized")
    assert r.host.request_arm(r.now) == Blocked("disarm_first")  # MCU still ARMED: DISARM, then a new ARM
    assert r.sent() == []


def test_a_restarted_host_seeing_an_armed_mcu_is_not_authorized():
    r = Rig()
    r.feed(mode=Mode.ARMED, gen=7, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
    assert not r.host.ready
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) == Blocked("not_authorized")


@pytest.mark.parametrize("event", ["boot", "gen", "mode", "disconnect"])
def test_authorization_boundaries(event):
    r = Rig()
    r.ready()
    if event == "boot":
        ev = r.feed(boot=BOOT + 1)
        assert "boot_changed" in kinds(ev)
    elif event == "gen":
        ev = r.feed(mode=Mode.ARMED, gen=2, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
    elif event == "mode":
        ev = r.feed(mode=Mode.STOPPING, gen=1)
    else:
        ev = r.host.disconnected(r.now)
    assert "authorization_revoked" in kinds(ev) and not r.host.ready


def test_no_event_sequence_makes_the_host_send_arm_or_clear_faults():
    r = Rig()
    r.ready()
    for kw in (dict(mode=Mode.STOPPING, gen=1), dict(mode=Mode.DISARMED, gen=1),
               dict(mode=Mode.FAULT, gen=1, faults=FaultFlag.DRIVER_FAULT_L),
               dict(mode=Mode.ESTOP, gen=1, faults=FaultFlag.ESTOP_INPUT),
               dict(boot=BOOT + 1, mode=Mode.BOOT), dict(boot=BOOT + 1, mode=Mode.DISARMED)):
        r.feed(**kw)
        r.host.tick(r.now)
    r.now += 500 * MS
    r.host.tick(r.now)
    r.feed(boot=BOOT + 1)
    assert not any(isinstance(m, (Arm, ClearFaults)) for m in r.sent())


def test_arm_request_is_cancelled_by_disarm_and_never_answers_a_late_armed():
    r = Rig()
    r.feed()
    r.host.request_arm(r.now)
    r.host.request_disarm(r.now)
    assert [type(m) for m in r.sent()] == [Disarm]  # the queued ARM was dropped
    r.feed(mode=Mode.ARMED, gen=1)
    assert r.sent() == [] and not r.host.ready


def test_arm_request_times_out():
    r = Rig()
    r.feed()
    r.host.request_arm(r.now)
    r.sent()
    r.now += 310 * MS
    ev = r.host.tick(r.now)
    assert "arm_failed" in kinds(ev)
    r.feed(mode=Mode.ARMED, gen=1)  # too late: ignored
    assert r.sent() == [] and not r.host.ready


def test_arm_rejected_by_the_mcu_fails():
    r = Rig()
    r.feed()
    r.host.request_arm(r.now)
    r.sent()
    # last_rx_seq counts accepted messages only: a refused ARM shows as a new reject reason.
    ev = r.feed(reject=RejectReason.SENSOR_INVALID)
    assert "arm_failed" in kinds(ev) and not r.host.ready


def test_arm_needs_a_finite_steering_reading_for_the_zero_drive():
    r = Rig()
    r.feed()
    r.host.request_arm(r.now)
    r.sent()
    ev = r.feed(mode=Mode.ARMED, gen=1, steering=math.nan)
    # No zero DRIVE without a steering to hold; the MCU is left disarmed rather than armed and unattended.
    assert "arm_failed" in kinds(ev) and r.sent() == [Disarm()]


@pytest.mark.parametrize("mode,reason", [(Mode.ARMED, "disarm_first"), (Mode.FAULT, "latched"),
                                         (Mode.BOOT, "not_disarmed")])
def test_arm_request_needs_a_fresh_disarmed_mcu(mode, reason):
    r = Rig()
    r.feed(mode=mode, gen=3)
    assert r.host.request_arm(r.now) == Blocked(reason)
    r2 = Rig()
    assert r2.host.request_arm(r2.now) == Blocked("no_state")


def test_clear_faults_only_on_request_and_only_when_latched():
    r = Rig()
    r.feed()
    assert r.host.request_clear_faults(r.now) == Blocked("not_latched")
    r.feed(mode=Mode.ESTOP, faults=FaultFlag.ESTOP_INPUT)
    assert r.host.request_clear_faults(r.now) is None
    assert r.sent() == [ClearFaults(BOOT)]


def test_disarm_needs_no_state_and_drops_queued_drive_and_arm():
    r = Rig()
    r.host.request_disarm(r.now)
    assert r.sent() == [Disarm()]
    r.ready()
    r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now)
    r.host.request_disarm(r.now)
    assert r.sent() == [Disarm()] and not r.host.ready


def test_queued_drive_past_its_deadline_is_dropped_not_written():
    r = Rig()
    r.ready()
    r.host.drive(drive_cmd(), 0.0, True, r.now + 20 * MS, r.now)
    r.now += 25 * MS
    assert r.sent() == []
    assert any(entry[0] == "dropped" for entry in r.log)


def test_disconnect_drops_everything_queued():
    r = Rig()
    r.ready()
    r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now)
    r.host.disconnected(r.now)
    assert r.sent() == []
    assert not r.host.health(r.now).fresh


def test_outbox_is_bounded_but_disarm_always_goes():
    r = Rig(HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100, outbox_max=2))
    r.ready()
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) is None
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) is None
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) == Blocked("outbox_full")
    r.host.request_disarm(r.now)
    assert r.sent() == [Disarm()]


def test_out_of_order_and_invalid_states_do_not_refresh_the_link():
    r = Rig()
    r.feed()
    t = r.t_us
    ev = r.host.on_bytes(state(t), r.now + 40 * MS)  # same MCU time again
    assert "state_out_of_order" in kinds(ev)
    assert not r.host.health(r.now + 55 * MS).fresh  # freshness still from the first one
    ev = r.host.on_bytes(state(t + 10_000, boot=0), r.now + 41 * MS)
    assert "state_invalid" in kinds(ev)


def test_split_and_joined_bytes_decode():
    r = Rig()
    a, b = state(1_000_000), state(1_010_000)
    joined = a + b
    ev = r.host.on_bytes(joined[:5], r.now) + r.host.on_bytes(joined[5:], r.now + MS)
    assert kinds(ev).count("first_state") == 1
    assert r.host.health(r.now + MS).mcu_time_us == 1_010_000


def test_mode_fault_and_reject_changes_are_reported_once():
    r = Rig()
    r.feed()
    ev = r.feed(mode=Mode.FAULT, faults=FaultFlag.OVERCURRENT_L, reject=RejectReason.NOT_ARMED)
    assert {"mode_changed", "faults_changed", "reject"} <= set(kinds(ev))
    assert r.feed(mode=Mode.FAULT, faults=FaultFlag.OVERCURRENT_L, reject=RejectReason.NOT_ARMED) == []


def test_seq_wraps_and_every_frame_is_logged_by_stage():
    r = Rig()
    r.host._seq = 0xFFFE  # noqa: SLF001 -- start near the wrap
    dec, seqs = LinkDecoder(), []
    for _ in range(3):
        r.host.request_disarm(r.now)
        f = r.host.next_frame(r.now)
        r.host.frame_written(f, r.now)
        seqs += [x.seq for x in dec.feed(f.data, r.now)]
    assert seqs == [0xFFFE, 0xFFFF, 0]
    stages = [e[0] for e in r.log]
    assert {"queued", "written"} <= set(stages)
    r.host.on_bytes(state(5_000_000), r.now)
    assert "received" in [e[0] for e in r.log]


def test_a_state_arriving_after_a_stale_gap_still_revokes():
    """on_bytes before tick (the adapter's order): the gap is seen on receipt (Codex P0-7 round 2 P1)."""
    r = Rig()
    r.ready()
    ev = r.feed(dt_ms=60, mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
    assert "stale" in kinds(ev) and "authorization_revoked" in kinds(ev) and "recovered" in kinds(ev)
    assert r.host.tick(r.now) == [] and not r.host.ready
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) == Blocked("not_authorized")


@pytest.mark.parametrize("late_ms,ok", [(290, True), (300, True), (301, False)])
def test_arm_deadline_is_checked_before_zero_seen_makes_it_ready(late_ms, ok):
    r = Rig(HostConfig(state_max_age_s=1.0, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100, outbox_max=8))
    r.feed()
    t0 = r.now
    r.host.request_arm(r.now)
    r.sent()
    r.feed(mode=Mode.ARMED, gen=1)
    r.sent()
    r.now = t0 + late_ms * MS - 10 * MS  # feed adds 10 ms
    ev = r.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
    assert r.host.ready is ok
    assert ("armed_ready" in kinds(ev)) is ok


def test_disarm_requests_coalesce_within_the_outbox_bound():
    r = Rig(HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100, outbox_max=2))
    for _ in range(5):
        r.host.request_disarm(r.now)
    assert r.sent() == [Disarm()]


def test_the_queued_disarm_seq_is_the_one_a_request_queued_or_reused_not_one_being_written():
    """6a-2b (Codex impl round 8): a DISARM handed to the adapter is not reused -- the next request queues another, and
    queued_disarm_seq names that one; a second request reuses it."""
    r = Rig()
    r.host.request_disarm(r.now)
    first = r.host.queued_disarm_seq()
    f = r.host.next_frame(r.now)  # being written now
    assert f.kind == "DISARM" and (int(f.seq) & 0xFFFF) == first and r.host.queued_disarm_seq() is None
    r.host.request_disarm(r.now)
    second = r.host.queued_disarm_seq()
    assert second is not None and second != first
    r.host.request_disarm(r.now)
    assert r.host.queued_disarm_seq() == second


def test_a_frame_handed_back_unsent_is_still_subject_to_cancellation():
    """The adapter got EAGAIN before the first byte: the frame goes back and a DISARM still drops it."""
    r = Rig()
    r.ready()
    r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now)
    f = r.host.next_frame(r.now)
    assert f.kind == "DRIVE"
    r.host.unsent(f, r.now)
    r.host.request_disarm(r.now)
    assert r.sent() == [Disarm()]


# --- mcu-link/2 build bits on the send path (Codex PR review P2) ---

def _state_with(flags, mode=None, **kw):
    from forklift_core.mcu_link.messages import Mode as _Mode
    base = dict(mcu_time_us=1_000, boot_id=7, arm_gen=0, last_rx_seq=0, mode=mode or _Mode.DISARMED)
    base.update(kw)
    from forklift_core.mcu_link.messages import FaultFlag as _F, McuState as _S, RejectReason as _R
    return _S(**base, reject_reason=_R.NONE, fault_flags=_F(0), wheel_count_left=0, wheel_count_right=0,
              wheel_rate_left_rad_s=0.0, wheel_rate_right_rad_s=0.0, steering_rad=0.0, lift_m=0.0,
              current_ma=(0, 0, 0, 0), duty_e4=(0, 0, 0, 0), driver_status=(0, 0, 0, 0), rx_errors=0,
              cycle_overruns=0, flags=flags)


def _host_seeing(state, **kw):
    from forklift_core.mcu_link.messages import encode as _encode
    from forklift_core.plant.mcu_host import HostConfig as _HC, McuLinkHost as _H

    h = _H(_HC(state_max_age_s=0.1, cap_ms=150, arm_timeout_s=1.0, zero_valid_ms=100, outbox_max=16), **kw)
    h.on_bytes(_encode(state, 1), 1_000_000)
    return h


@pytest.mark.parametrize("flags,kw,refused", [
    ("HIL_PLANT|OUTPUTS_LOCKED|ESTOP_UNWIRED", {}, "hil_board"),  # the real executor never arms a HIL board
    ("COMMISSION_BUILD", {}, "commission_build"),
    ("OUTPUTS_LOCKED", {}, "outputs_locked"),
    ("ESTOP_UNWIRED", {}, "estop_unwired"),
    ("DRIVERS_READY", {"client": "hil"}, "not_hil_board"),
    ("COMMISSION_BUILD", {"client": "bringup", "allow_locked": True}, "commission_build"),
    ("OUTPUTS_LOCKED", {"client": "bringup"}, "outputs_locked"),
])
def test_a_forbidden_build_is_never_armed(flags, kw, refused):
    from forklift_core.mcu_link.build_policy import Client
    from forklift_core.mcu_link.messages import StateFlag as _SF

    f = _SF(0)
    for name in flags.split("|"):
        f |= _SF[name]
    if "client" in kw:
        kw = {**kw, "client": Client(kw["client"])}
    h = _host_seeing(_state_with(f), **kw)
    blocked = h.request_arm(1_000_001)
    assert blocked is not None and blocked.reason == f"build_refused: {refused}"
    assert h.next_frame(1_000_002) is None  # nothing went out


def test_allowed_builds_arm():
    from forklift_core.mcu_link.build_policy import Client
    from forklift_core.mcu_link.messages import StateFlag as _SF

    for flags, kw in ((_SF.DRIVERS_READY, {}), (_SF.HIL_PLANT | _SF.OUTPUTS_LOCKED | _SF.ESTOP_UNWIRED,
                                                {"client": Client.HIL}),
                      (_SF.OUTPUTS_LOCKED | _SF.HIL_PLANT, {"client": Client.BRINGUP, "allow_locked": True})):
        h = _host_seeing(_state_with(flags), **kw)
        assert h.request_arm(1_000_001) is None


def test_a_build_bit_appearing_while_armed_revokes_and_disarms():
    from forklift_core.mcu_link.messages import Disarm, LinkDecoder, Mode, StateFlag as _SF, encode as _encode

    h = _host_seeing(_state_with(_SF.DRIVERS_READY))
    assert h.request_arm(1_000_001) is None
    while h.next_frame(1_000_002) is not None:
        pass
    events = h.on_bytes(_encode(_state_with(_SF.OUTPUTS_LOCKED, mode=Mode.ARMED, mcu_time_us=2_000, arm_gen=1), 2),
                        1_100_000)
    assert any(e.kind in ("authorization_revoked", "arm_failed") and "build_refused" in str(e.detail) for e in events)
    out = h.next_frame(1_100_001)
    assert out is not None and isinstance(next(iter(LinkDecoder().feed(out.data, 0))).message, Disarm)


def test_a_disconnect_drops_the_half_frame_of_the_old_connection():
    """PR-2a: bytes of a STATE cut by a disconnect must not complete with the new connection's first bytes."""
    r = Rig()
    whole = state(2_000_000)
    r.host.on_bytes(whole[: len(whole) // 2], r.now)
    r.host.disconnected(r.now)
    r.host.on_bytes(whole[len(whole) // 2:], r.now + MS)
    assert r.host.state is None  # the tail did not make a STATE
    r.host.on_bytes(state(2_010_000), r.now + 2 * MS)
    assert r.host.state is not None and r.host.state.mcu_time_us == 2_010_000


# ---- teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md 1.2, 2.1) ----------------------------
from forklift_core.mcu_link.messages import ARM_DEGRADE, ARM_STEER_OFF, PART_FAULTS, STOP_FAULTS  # noqa: E402

NAN = float("nan")


def test_a_degrade_arm_carries_its_flags_and_a_plain_arm_stays_12_bytes():
    r = Rig()
    r.feed()
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) is None
    (arm,) = r.sent()
    assert arm == Arm(BOOT, r.t_us, ARM_DEGRADE)
    p = Rig()
    p.feed()
    assert p.host.request_arm(p.now) is None
    (plain,) = p.sent()
    assert plain.teleop_flags is None


@pytest.mark.parametrize("steering,faults,flags", [
    (NAN, FaultFlag.STEER_SENSOR_INVALID, ARM_DEGRADE),  # no KTH: the MCU cut the axis
    (0.042, FaultFlag(0), ARM_DEGRADE | ARM_STEER_OFF),  # switched off by the operator
    (0.042, FaultFlag.STEER_SENSOR_INVALID, ARM_DEGRADE),  # cut while the last frame still reads
])
def test_a_degrade_arming_drives_steering_zero_when_the_steering_is_unknown(steering, faults, flags):
    r = Rig()
    r.feed(steering=steering, faults=faults)
    assert r.host.request_arm(r.now, teleop_flags=flags) is None
    r.sent()
    ev = r.feed(mode=Mode.ARMED, gen=1, steering=steering, faults=faults)
    assert "zero_sent" in kinds(ev)
    (zero,) = r.sent()
    assert zero.steering_rad == 0.0 and (zero.left_wheel_rad_s, zero.right_wheel_rad_s) == (0.0, 0.0)
    r.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN, steering=steering,
           faults=faults)
    assert r.host.ready and r.host.degrade_arming == (BOOT, 1)
    assert r.host.drive(RearDrive(0.1, 0.5, 1.0, 1.2, 0.3, False), 0.0, True, r.now + 100 * MS, r.now) is None
    (d,) = r.sent()
    assert d.steering_rad == 0.0 and (d.left_wheel_rad_s, d.right_wheel_rad_s) == pytest.approx((1.0, 1.2))


def test_a_degrade_arming_with_a_working_steering_keeps_its_angle():
    r = Rig()
    r.feed(steering=0.042)
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) is None
    r.sent()
    r.feed(mode=Mode.ARMED, gen=1, steering=0.042)
    (zero,) = r.sent()
    assert zero.steering_rad == pytest.approx(0.042)
    r.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN, steering=0.042)
    r.host.drive(RearDrive(0.1, 0.5, 1.0, 1.2, 0.3, False), 0.0, True, r.now + 100 * MS, r.now)
    (d,) = r.sent()
    assert d.steering_rad == pytest.approx(0.3)
    # the cut seen later in the same arming: steering 0 from then on
    r.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN, steering=NAN,
           faults=FaultFlag.STEER_SENSOR_INVALID)
    r.host.drive(RearDrive(0.1, 0.5, 1.0, 1.2, 0.3, False), 0.0, True, r.now + 100 * MS, r.now)
    (d,) = r.sent()
    assert d.steering_rad == 0.0


def test_a_plain_arming_still_refuses_an_unknown_steering():
    r = Rig()
    r.feed(steering=NAN)
    assert r.host.request_arm(r.now) is None
    r.sent()
    ev = r.feed(mode=Mode.ARMED, gen=1, steering=NAN)
    assert "arm_failed" in kinds(ev) and r.host.degrade_arming is None
    assert [type(m) for m in r.sent()] == [Disarm]


def test_a_degrade_arm_may_start_from_a_fault_without_stop_bits():
    r = Rig()
    r.feed(mode=Mode.FAULT, faults=FaultFlag.ENCODER_JUMP_L, reject=RejectReason.LATCHED)
    assert r.host.request_arm(r.now) == Blocked("latched")  # a plain ARM as before
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) is None
    assert r.sent() == [Arm(BOOT, r.t_us, ARM_DEGRADE)]
    # a latch outside the part faults is the MCU's to refuse: the host still sends
    s = Rig()
    s.feed(mode=Mode.FAULT, faults=FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_GAP)
    assert s.host.request_arm(s.now, teleop_flags=ARM_DEGRADE) is None


# the plan's stop bits written out (plan 1.2; Codex impl review P2-6: a list built from the mask under test would lose a
# bit dropped from the mask together with its case)
STOP_BITS = (FaultFlag.OVERCURRENT_L, FaultFlag.OVERCURRENT_R, FaultFlag.OVERCURRENT_M, FaultFlag.OVERCURRENT_H,
             FaultFlag.DRIVER_FAULT_L, FaultFlag.DRIVER_FAULT_R, FaultFlag.DRIVER_FAULT_M, FaultFlag.DRIVER_FAULT_H,
             FaultFlag.ESTOP_INPUT, FaultFlag.CYCLE_OVERRUN, FaultFlag.CURRENT_SENSE_INVALID, FaultFlag.COMMAND_TIMEOUT)


@pytest.mark.parametrize("bit", STOP_BITS)
def test_a_degrade_arm_is_not_sent_over_a_stop_bit(bit):
    r = Rig()
    r.feed(mode=Mode.FAULT, faults=FaultFlag.ENCODER_JUMP_R | bit)
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) == Blocked("latched")
    assert r.sent() == []


def test_a_degrade_arm_is_not_sent_in_estop():
    r = Rig()
    r.feed(mode=Mode.ESTOP, faults=FaultFlag.ESTOP_INPUT)
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) == Blocked("latched")


def test_a_degrade_arm_timeout_names_the_last_reject_reason():
    r = Rig()
    r.feed(mode=Mode.FAULT, faults=FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_STUCK_L, reject=RejectReason.LATCHED)
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) is None
    r.sent()
    ev = []
    for _ in range(40):  # the MCU refuses with the reason it already had: no new answer reaches the host
        ev += r.feed(mode=Mode.FAULT, faults=FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_STUCK_L,
                     reject=RejectReason.LATCHED)
    (failed,) = [e for e in ev if e.kind == "arm_failed"]
    assert failed.detail == {"reason": "arm_timeout", "last_reject": "latched"}


def test_the_part_and_stop_fault_sets():
    assert PART_FAULTS == (FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_JUMP_R
                           | FaultFlag.STEER_SENSOR_INVALID | FaultFlag.LIFT_SENSOR_INVALID)
    assert not PART_FAULTS & (FaultFlag.STEER_OUT_OF_RANGE | FaultFlag.LIFT_OUT_OF_RANGE)
    assert not PART_FAULTS & STOP_FAULTS
    expect = FaultFlag(0)
    for f in STOP_BITS:
        expect |= f
    assert STOP_FAULTS == expect  # exactly the plan's list: no bit added or dropped


def test_the_parts_reading_of_the_first_armed_state_sees_the_arm_it_answers():
    """Codex impl review round 2 P2-1: the on_state callback runs before the host takes the STATE's arming; asked of
    that first ARMED STATE, the host names the DEGRADE ARM it answers (an operator off is unknown steering already),
    and nothing outside a DEGRADE arming of this boot."""
    seen = []
    host = None

    def cb(s, ns):
        seen.append((s.mode, host.steering_unknown(s)))
    r = Rig()
    host = r.host = McuLinkHost(CFG, log=lambda *a: None, on_state=cb)
    r.feed(steering=0.042)
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE | ARM_STEER_OFF) is None
    r.sent()
    r.feed(mode=Mode.ARMED, gen=1, steering=0.042)
    assert seen[-1] == (Mode.ARMED, True)
    r.sent()
    r.feed(mode=Mode.ARMED, gen=1, flags=StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN, steering=0.042)
    assert seen[-1] == (Mode.ARMED, True)
    r.host.request_disarm(r.now)
    r.feed(mode=Mode.DISARMED, gen=1, steering=0.042)
    assert seen[-1] == (Mode.DISARMED, False)
    # a DEGRADE arming with a working steering, and a plain one
    for flags in (ARM_DEGRADE, None):
        q = Rig()
        seen.clear()
        host = q.host = McuLinkHost(CFG, log=lambda *a: None, on_state=cb)
        q.feed(steering=0.042)
        assert q.host.request_arm(q.now, **({} if flags is None else {"teleop_flags": flags})) is None
        q.sent()
        q.feed(mode=Mode.ARMED, gen=1, steering=0.042)
        assert seen[-1] == (Mode.ARMED, False)


def test_a_degrade_arming_revoked_before_its_zero_was_seen_says_so():
    """Codex impl review round 3 P2-5: the board's own command expiry (STOPPING before ZERO_SEEN) revokes with
    mode_stopping; a DEGRADE arming's revoke names whether its zero was seen. A plain arming's detail is unchanged."""
    r = Rig()
    r.feed()
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) is None
    r.sent()
    r.feed(mode=Mode.ARMED, gen=1)
    r.sent()  # the zero DRIVE, never seen by the board
    ev = r.feed(mode=Mode.STOPPING, gen=1)
    (rev,) = [e for e in ev if e.kind == "authorization_revoked"]
    assert rev.detail == {"reason": "mode_stopping", "zero_seen": False}
    p = Rig()
    p.ready()
    ev = p.feed(mode=Mode.STOPPING, gen=1)
    (rev,) = [e for e in ev if e.kind == "authorization_revoked"]
    assert rev.detail == {"reason": "mode_stopping"}


def test_a_degrade_arming_zero_that_expired_unsent_is_reported():
    """Codex impl review round 4 P2-3: the arming zero runs out in the outbox (next_frame drops it and revokes);
    a DEGRADE arming's revoke comes out with the next tick as an arming whose zero was never seen. A plain arming's
    stays silent as before."""
    for flags, expect in ((ARM_DEGRADE, [{"reason": "zero_expired", "zero_seen": False}]), (None, [])):
        r = Rig()
        r.feed()
        assert r.host.request_arm(r.now, **({} if flags is None else {"teleop_flags": flags})) is None
        r.sent()
        r.feed(mode=Mode.ARMED, gen=1)  # the zero DRIVE queued
        r.now += 200 * MS  # the writer stalled past its validity
        assert r.host.next_frame(r.now) is None and not r.host.authorized
        ev = r.host.tick(r.now)
        assert [e.detail for e in ev if e.kind == "authorization_revoked"] == expect
        assert "authorization_revoked" not in kinds(r.host.tick(r.now))  # once


def test_voiding_the_inflight_drive():
    """Codex impl review round 6 P1-2: the host marks the DRIVE the adapter is writing as void (the DEGRADE latch);
    nothing else is voided, and the mark ends with the frame."""
    r = Rig()
    r.ready()
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) is None
    f = r.host.next_frame(r.now)
    assert f.kind == "DRIVE" and not r.host.voided(f)
    assert r.host.void_inflight_drive(r.now, "latch") is True and r.host.voided(f)
    r.host.frame_abandoned(f, 5, r.now)
    assert not r.host.voided(f) and r.host.void_inflight_drive(r.now, "latch") is False


def test_the_arming_zero_in_flight_is_never_voided():
    """Codex impl review round 7 P1-3: the zero DRIVE an ARM waits on (its echo) is finished even when a latch
    voids the DRIVE in flight -- voiding it would leave the arming without ZERO_SEEN."""
    r = Rig()
    r.feed()
    assert r.host.request_arm(r.now, teleop_flags=ARM_DEGRADE) is None
    r.sent()
    r.feed(mode=Mode.ARMED, gen=1)
    f = r.host.next_frame(r.now)
    assert f.kind == "DRIVE" and f.echo is not None
    assert r.host.void_inflight_drive(r.now, "latch") is False and not r.host.voided(f)


def test_a_zero_drive_is_neither_voided_nor_dropped_by_a_nonzero_cut():
    """Codex impl review round 8 P1-1: a held cycle cuts only the nonzero DRIVEs -- the zero a previous held cycle
    queued, in flight or queued, still reaches the board."""
    r = Rig()
    r.ready()
    zero = RearDrive(0.0, 0.0, 0.0, 0.0, 0.0, False)
    assert r.host.drive(zero, 0.0, True, r.now + 100 * MS, r.now) is None
    f = r.host.next_frame(r.now)
    assert f.kind == "DRIVE" and not f.nonzero
    assert r.host.void_inflight_drive(r.now, "motion_held") is False
    assert r.host.drive(zero, 0.0, True, r.now + 100 * MS, r.now) is None
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) is None
    r.host.drop_frames(("DRIVE",), "motion_held", keep_arming_zero=True, nonzero_only=True)
    r.host.frame_written(f, r.now)
    left = []
    while (g := r.host.next_frame(r.now)) is not None:
        r.host.frame_written(g, r.now)
        left.append(g.nonzero)
    assert left == [False]


def test_a_cut_that_keeps_only_given_frames():
    """Codex impl review rounds 9-10 P1-3/P1-1: a held cycle keeps only the zeros held cycles made (the frames
    themselves, not their seqs) -- a DRIVE with zero wheels that moves the steering is cut, queued or in flight, and so
    is a nonzero DRIVE whose seq came round to a kept zero's."""
    r = Rig()
    r.ready()
    steer = RearDrive(0.0, 0.0, 0.0, 0.0, 0.2, False)
    zero = RearDrive(0.0, 0.0, 0.0, 0.0, 0.0, False)
    assert r.host.drive(steer, 0.0, True, r.now + 100 * MS, r.now) is None
    f = r.host.next_frame(r.now)
    assert not f.nonzero
    assert r.host.void_inflight_drive(r.now, "motion_held", keep=()) is True
    r.host.frame_abandoned(f, 5, r.now)
    assert r.host.drive(steer, 0.0, True, r.now + 100 * MS, r.now) is None
    assert r.host.drive(zero, 0.0, True, r.now + 100 * MS, r.now) is None
    kept = r.host.last_queued
    r.host.drop_frames(("DRIVE",), "motion_held", keep_arming_zero=True, keep=(kept,))
    g = r.host.next_frame(r.now)
    assert g is kept and r.host.void_inflight_drive(r.now, "motion_held", keep=(kept,)) is False
    r.host.frame_written(g, r.now)
    r.host._seq = kept.seq  # noqa: SLF001 -- the seq has come round
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) is None
    assert r.host.last_queued.seq == kept.seq and r.host.last_queued is not kept
    r.host.drop_frames(("DRIVE",), "motion_held", keep_arming_zero=True, keep=(kept,))
    assert r.host.next_frame(r.now) is None


def test_the_drive_gate_is_asked_at_hand_out_and_while_writing_but_never_for_the_arming_zero():
    """The DEGRADE session's last check before the board (lead 2026-12-05): a DRIVE the gate refuses when the
    adapter asks for the next frame is dropped unsent; one it refuses while the adapter is writing it reads as voided
    (abandoned with the poison); the arming zero never goes through it."""
    r = Rig()
    asked = []
    r.host.drive_gate = lambda o: asked.append(o.seq) or "refused"
    r.ready()  # the arming zero went out although the gate refuses everything
    assert asked == []
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) is None
    assert r.sent() == [] and len(asked) == 1
    assert any(e[0] == "dropped" and (e[-1] or {}).get("why") == "gate:refused" for e in r.log if len(e) > 1)
    verdict = {"why": None}
    r.host.drive_gate = lambda o: verdict["why"]
    assert r.host.drive(drive_cmd(), 0.0, True, r.now + 100 * MS, r.now) is None
    f = r.host.next_frame(r.now)
    assert f is not None and f.kind == "DRIVE" and not r.host.voided(f)
    verdict["why"] = "permit"  # decided while the adapter writes it
    assert r.host.voided(f)
