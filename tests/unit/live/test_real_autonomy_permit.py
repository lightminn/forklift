"""Design 2026-11-19-real-assembly 7: the real AUTO permit on the real host and port, the MCU faked (FakeMcu): the ARM
asked once after the adoption, ready only through the host's own zero DRIVE, every latch's order, the S10 control
stop, and the rearm conditions."""

import itertools

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.build_policy import Client
from forklift_core.mcu_link.messages import Arm, Disarm, Drive, LinkDecoder, Mode, encode
from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.mcu_host import HostConfig, McuLinkHost
from forklift_core.plant.port import RealPlantPort

from real_loop_rig import FreshMcu
from test_teleop_bridge_cycle import MS, VEH


class Bench:
    def __init__(self, start=True):
        self.now = 50_000 * MS
        self.host = McuLinkHost(HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100,
                                           outbox_max=16), client=Client.REAL)
        self.port = RealPlantPort(self.host, RealKinematics(VEH))
        self.mcu = FreshMcu()  # COMMAND_FRESH while a DRIVE lasts (the S10 stop's confirmation reads it)
        self.dec = LinkDecoder()
        self.sent, self.order, self.written = [], [], []
        self.settled = ("settled", 0)
        self.still = (0, self.mcu.boot)
        self.permit = ra.AutoPermit(self.host, self.port, outstanding=lambda now: self.settled,
                                    stop_since=lambda now: self.still)
        self.collect_raises = False
        self.host._on_state_cb = self.permit.on_state  # noqa: SLF001 -- every STATE, as the loop passes it
        self.permit.bind(transmit=self.transmit, arbiter_stop=lambda reason: self.order.append(("arbiter", reason)),
                         collect=self.collect)
        self.cycle(3)
        if start:
            self.permit.start_session(self.now)
            self.cycle(4)
            assert self.permit.session_started

    def collect(self, reason):
        self.order.append(("collect", reason))
        if self.collect_raises:
            raise RuntimeError("slam stale")

    def transmit(self):
        self.order.append("transmit")
        while (f := self.host.next_frame(self.now)) is not None:
            self.host.frame_written(f, self.now)
            self.written.append((f.seq, self.now))
            self.permit.written(f.kind, f.seq, self.now)
            for r in self.dec.feed(f.data, self.now):
                self.sent.append(r.message)
                self.mcu.receive(r.message, f.seq)

    def cycle(self, n=1, transmit=True):
        for _ in range(n):
            for _ in range(2):
                self.now += 10 * MS
                self.mcu.advance(10_000)
                self.host.on_bytes(encode(self.mcu.state(), 1), self.now)
            self.host.tick(self.now)
            self.permit.tick(self.now)
            if transmit:
                self.transmit()

    def armed_ready(self):
        assert self.permit.adopted(self.now, pre_arm_refusal=None)
        self.cycle(5)
        assert self.permit.state == ra.READY


def test_the_session_starts_with_a_disarm_and_no_arm_before_it_is_answered():
    b = Bench(start=False)
    assert not b.permit.session_started
    assert not b.permit.adopted(b.now, pre_arm_refusal=None)  # before the session's DISARM was answered
    assert b.permit.reason == "pre_arm:session_not_started" and not any(isinstance(m, Arm) for m in b.sent)
    b = Bench(start=False)
    b.permit.start_session(b.now)
    assert isinstance(b.sent[-1], Disarm)
    b.cycle(2)
    assert b.permit.session_started


def test_the_arm_is_asked_once_after_the_adoption_and_ready_comes_through_the_hosts_zero_drive():
    b = Bench()
    assert b.permit.state == ra.OFF and not any(isinstance(m, Arm) for m in b.sent)
    assert b.permit.adopted(b.now, pre_arm_refusal=None) and b.permit.state == ra.ARMING
    assert not b.permit.drive_allowed()
    b.cycle(5)
    assert b.permit.state == ra.READY and b.permit.drive_allowed() and b.permit.armed
    arms = [m for m in b.sent if isinstance(m, Arm)]
    zeros = [m for m in b.sent if isinstance(m, Drive)]
    assert len(arms) == 1 and zeros and zeros[0].left_wheel_rad_s == 0.0 == zeros[0].right_wheel_rad_s
    b.permit.drove(b.now)
    assert b.permit.state == ra.DRIVING


def test_a_pre_arm_refusal_runs_the_full_latch_and_collects_the_mission():
    b = Bench()
    b.order.clear()
    assert not b.permit.adopted(b.now, pre_arm_refusal="stop_unconfirmed")
    assert b.permit.state == ra.LATCHED and b.permit.reason == "pre_arm:stop_unconfirmed"
    assert b.order == ["transmit", ("arbiter", "pre_arm:stop_unconfirmed"), ("collect", "pre_arm:stop_unconfirmed")]
    assert not any(isinstance(m, Arm) for m in b.sent)


def test_an_arm_that_never_answers_latches():
    b = Bench()
    b.mcu.deaf = True
    b.permit.adopted(b.now, pre_arm_refusal=None)
    b.cycle(40)  # past the host's 0.3 s arm timeout
    assert b.permit.state == ra.LATCHED and b.permit.reason == "arm_failed"


def test_a_latch_runs_every_step_even_when_one_raises_and_collects_once():
    b = Bench()
    b.armed_ready()
    b.order.clear()
    b.collect_raises = True
    with pytest.raises(RuntimeError):
        b.permit.latch(b.now, "slam_expired")
    assert b.order == ["transmit", ("arbiter", "slam_expired"), ("collect", "slam_expired")]
    assert isinstance(b.sent[-1], Disarm) and b.permit.state == ra.LATCHED
    b.order.clear()
    b.permit.latch(b.now, "again")  # a latch while latched: the DISARM again, no second stop or collection
    assert b.order == ["transmit"] and b.permit.reason == "slam_expired"
    b.cycle(2)
    assert b.mcu.mode == Mode.DISARMED and not b.permit.armed


def test_a_transmit_failure_still_stops_the_arbiter_and_collects():
    b = Bench()
    b.armed_ready()
    b.order.clear()

    def broken():
        b.order.append("transmit")
        raise OSError("device gone")

    b.permit.bind(transmit=broken, arbiter_stop=lambda r: b.order.append(("arbiter", r)), collect=b.collect)
    with pytest.raises(OSError):
        b.permit.latch(b.now, "link_lost")
    assert b.order == ["transmit", ("arbiter", "link_lost"), ("collect", "link_lost")]
    assert b.permit.state == ra.LATCHED


def test_any_mission_end_leaves_the_authority_through_the_latch():
    b = Bench()
    b.armed_ready()
    b.order.clear()
    b.permit.mission_ended(b.now, "pocket_first_frame")
    assert b.permit.state == ra.LATCHED and b.permit.reason == "mission_end:pocket_first_frame"
    assert ("collect", "mission_end:pocket_first_frame") in b.order


def test_the_watch_stays_on_until_a_disarmed_is_seen_and_with_no_state_at_all():
    b = Bench()
    b.armed_ready()
    b.permit.bind(transmit=None, arbiter_stop=None, collect=None)
    b.permit.latch(b.now, "overspeed")  # not transmitted yet: the MCU is still armed
    assert b.permit.state == ra.LATCHED and b.permit.armed
    b.host._state = None  # a lost link: unknown is not disarmed  # noqa: SLF001
    assert b.permit.armed


def test_a_lost_authorization_latches():
    b = Bench()
    b.armed_ready()
    b.mcu.mode = Mode.DISARMED  # the MCU dropped its arming on its own
    b.cycle(2)
    assert b.permit.state == ra.LATCHED and b.permit.reason == "authorization_revoked"


def queue_stop_frame(b):
    """What 4c's control stop does: a new generation, then the stop frame at the measured lift; its seq."""
    from forklift_core.plant.real_vehicle import RearDrive

    b.port.new_control_generation()
    seq = b.host.skip_seq(0)
    b.host.drive(RearDrive(0.0, 0.0, 0.0, 0.0, 0.0, False), lift_m=0.0, lift_hold=True,
                 expires_ns=b.now + 100 * MS, now_ns=b.now)
    return seq


def test_s10s_control_stop_is_confirmed_by_its_exact_seq_after_its_write_then_disarmed_then_latched():
    b = Bench()
    b.armed_ready()
    seq = queue_stop_frame(b)
    b.permit.control_stop(b.now, seq)
    assert b.permit.state == ra.STOP_PENDING and b.permit.armed
    b.transmit()
    b.cycle(1)
    assert b.permit.state == ra.DISARMING and isinstance(b.sent[-1], Disarm)
    # (the stop's disarm_asked note -- 6a-2b round 7, the seq its DISARM took -- sits between them)
    assert [e.event for e in b.permit.events if e.event != "disarm_asked"][-2] == "control_stop_confirmed"
    asked = [e for e in b.permit.events if e.event == "disarm_asked"]
    assert asked and asked[-1].reason == "s10_stopped" and asked[-1].detail["seq"] is not None
    b.cycle(2)
    assert b.permit.state == ra.LATCHED and b.permit.reason == "s10_stopped" and not b.permit.armed


def test_a_stop_frame_never_written_is_not_confirmed_by_a_later_seq():
    b = Bench()
    b.armed_ready()
    seq = queue_stop_frame(b)
    b.permit.control_stop(b.now, seq)
    b.host.drop_drives("test")  # the frame never goes out
    b.mcu.rx = (seq + 5) & 0xFFFF  # an echo naming a later seq
    b.cycle(6, transmit=False)
    assert b.permit.reason in ("control_stop_unwritten", "control_stop_unauthorized")  # never confirmed: DISARM


def test_an_unconfirmed_control_stop_disarms_after_its_limit():
    b = Bench()
    b.armed_ready()
    b.mcu.ack_frozen = True  # applied, never echoed
    seq = queue_stop_frame(b)
    b.permit.control_stop(b.now, seq)
    b.cycle(6)  # 120 ms
    assert b.permit.reason in ("control_stop_unconfirmed", "control_stop_unauthorized")
    assert b.permit.state in (ra.DISARMING, ra.LATCHED)


def latched(b):
    b.armed_ready()
    b.permit.latch(b.now, "stop")
    b.cycle(3)
    assert b.permit.state == ra.LATCHED and b.mcu.mode == Mode.DISARMED


def test_a_rearm_needs_a_fresh_disarmed_everything_settled_and_a_stop_seen_after():
    b = Bench()
    latched(b)
    b.cycle(10)
    b.settled = ("unknown", None)
    assert b.permit.rearm_refusal(b.now) == "outstanding_unknown"
    b.settled = ("pending", None)
    assert b.permit.rearm_refusal(b.now) == "outstanding_pending"
    b.settled = ("settled", b.now - 50 * MS)
    b.still = None
    assert b.permit.rearm_refusal(b.now) == "stop_unconfirmed"
    b.still = (b.now - 80 * MS, b.mcu.boot)  # standing since before the commands settled
    assert b.permit.rearm_refusal(b.now) == "stop_before_settled"
    b.still = (b.now - 20 * MS, b.mcu.boot + 1)  # another boot's
    assert b.permit.rearm_refusal(b.now) == "stop_before_settled"
    b.still = (b.now - 20 * MS, b.mcu.boot)
    assert b.permit.rearm_refusal(b.now) is None
    b.permit.rearmed(b.now, 5)
    assert b.permit.state == ra.OFF and b.permit.reason is None
    assert b.permit.events[-1].reason == "stop"  # the old reason kept in the events only


def test_a_stale_state_refuses_the_rearm():
    b = Bench()
    latched(b)
    b.cycle(10)
    b.now += 200 * MS  # no STATE since
    assert b.permit.rearm_refusal(b.now) == "state_stale"


def test_only_the_arbiters_rearm_transition_releases_the_latch():
    b = Bench()
    latched(b)
    b.permit.tick(b.now)
    assert b.permit.state == ra.LATCHED  # the inputs back alone do nothing
    b.permit.rearmed(b.now, 3)
    assert b.permit.state == ra.OFF


def test_a_session_disarm_never_written_does_not_start_the_session():
    """Codex 4b P2: a cached DISARMED is not the answer to a DISARM that was not written."""
    b = Bench(start=False)
    b.permit.bind(transmit=None, arbiter_stop=None, collect=None)
    b.permit.start_session(b.now)  # queued, never written
    b.cycle(3, transmit=False)
    assert not b.permit.session_started


def test_after_a_latch_the_watch_waits_for_a_disarmed_received_after_the_disarms_write():
    b = Bench()
    b.permit.adopted(b.now, pre_arm_refusal=None)
    b.transmit()  # the ARM goes out; the MCU is armed, the host's cached STATE still says DISARMED
    b.permit.bind(transmit=None, arbiter_stop=None, collect=None)
    b.permit.latch(b.now, "stop")
    assert b.permit.armed  # its DISARM not written yet
    b.permit.bind(transmit=b.transmit, arbiter_stop=None, collect=None)
    b.transmit()
    assert b.permit.armed  # written, no STATE since
    b.cycle(1)
    assert not b.permit.armed


def test_a_stale_state_never_confirms_the_control_stop():
    b = Bench()
    b.armed_ready()
    seq = queue_stop_frame(b)
    b.permit.control_stop(b.now, seq)
    b.transmit()
    b.now += 60 * MS  # the echo arrives, but the host's state is past its 50 ms freshness by the judging tick
    b.mcu.advance(10_000)
    b.host.on_bytes(encode(b.mcu.state(), 1), b.now - 55 * MS)
    b.permit.tick(b.now)
    assert not any(e.event == "control_stop_confirmed" for e in b.permit.events)


@pytest.mark.parametrize("seq_shift", [-3, +100])
def test_a_disarmed_naming_another_seq_is_not_the_disarms_answer(seq_shift):
    """Codex 4b rounds 3-4: an accepted STATE (its MCU time moving on) that says DISARMED but names another seq --
    an earlier sample of this executor or a larger seq left by an earlier executor -- is not the DISARM's answer."""
    from dataclasses import replace as _r

    b = Bench()
    b.armed_ready()
    b.mcu.deaf = True  # the DISARM is written but the MCU never processes it
    b.permit.latch(b.now, "stop")
    awaited = b.permit._disarm_seq  # noqa: SLF001
    b.now += 5 * MS
    b.mcu.advance(5_000)
    forged = _r(b.mcu.state(), mode=Mode.DISARMED, last_rx_seq=(awaited + seq_shift) & 0xFFFF)
    b.host.on_bytes(encode(forged, 1), b.now)
    assert b.host.state.mode == Mode.DISARMED  # the host took it
    assert b.permit.armed  # but it is not the DISARM's answer
    b.permit.tick(b.now)
    assert b.permit.state == ra.LATCHED and b.permit.armed


def test_a_late_state_of_an_earlier_executor_naming_the_first_seq_does_not_start_the_session():
    """Codex 4b round 5: one exact seq can be an earlier executor's; the session check needs two, far apart."""
    from dataclasses import replace as _r

    b = Bench(start=False)
    b.permit.start_session(b.now)  # the first DISARM written (seq a), the MCU answers it
    b.cycle(1)
    first = b.permit._session["first"]  # noqa: SLF001
    assert first is not None and not b.permit.session_started  # the second DISARM is out now
    b.mcu.deaf = True  # the second is never processed
    b.now += 5 * MS
    b.mcu.advance(5_000)
    late = _r(b.mcu.state(), mode=Mode.DISARMED, last_rx_seq=first)  # an old STATE naming the first seq again
    b.host.on_bytes(encode(late, 1), b.now)
    b.permit.tick(b.now)
    assert not b.permit.session_started


def test_the_session_check_steps_by_at_least_1024():
    b = Bench(start=False)
    b.permit.start_session(b.now)
    seqs = []
    b.cycle(1)
    seqs.append(b.permit._session["first"])  # noqa: SLF001
    b.cycle(2)
    assert b.permit.session_started
    disarms = [q for q, _ in b.written]
    assert ((disarms[-1] - seqs[0]) & 0xFFFF) >= 1024


def test_a_command_timeout_bit_does_not_refuse_the_rearm_but_another_fault_does():
    from forklift_core.mcu_link.messages import FaultFlag

    b = Bench()
    latched(b)
    b.cycle(10)
    b.settled = ("settled", b.now - 50 * MS)
    b.still = (b.now - 20 * MS, b.mcu.boot)
    b.mcu.faults = FaultFlag.COMMAND_TIMEOUT
    b.cycle(1)
    b.still = (b.now - 20 * MS, b.mcu.boot)
    assert b.permit.rearm_refusal(b.now) is None
    b.mcu.faults = FaultFlag.DRIVER_FAULT_L
    b.cycle(1)
    assert b.permit.rearm_refusal(b.now) == "mcu_faults"


def test_an_unanswered_disarm_is_asked_again_every_100_ms_then_the_arbiter_stops_once_and_rearm_waits():
    """4c design 4 7: a DISARM the MCU never takes -- asked again each 100 ms, at 500 ms the arbiter STOPPED and the
    DISARM marked unconfirmed (once, not a latch each tick); no rearm until a DISARMED names the newest DISARM, and a
    late answer clears the mark."""
    b = Bench()
    b.armed_ready()
    b.mcu.deaf = True
    b.order.clear()
    sent_before = len(b.sent)
    b.permit.latch(b.now, "overspeed")
    assert b.order[:2] == ["transmit", ("arbiter", "overspeed")]
    b.cycle(6)  # 120 ms
    disarms = [m for m in b.sent[sent_before:] if isinstance(m, Disarm)]
    assert len(disarms) >= 2 and not b.permit.disarm_unconfirmed
    assert any(e.event == "disarm_retry" for e in b.permit.events)
    assert b.permit.rearm_refusal(b.now) == "disarm_unconfirmed"
    b.cycle(20)  # 520 ms
    assert b.permit.disarm_unconfirmed and b.order.count(("arbiter", "disarm_unconfirmed")) == 1
    b.cycle(10)
    assert b.order.count(("arbiter", "disarm_unconfirmed")) == 1
    assert sum(e.event == "disarm_unconfirmed" for e in b.permit.events) == 1
    assert b.permit.rearm_refusal(b.now) == "disarm_unconfirmed"
    b.mcu.deaf = False
    b.cycle(8)  # the next retry reaches it
    assert not b.permit.disarm_unconfirmed
    assert any(e.event == "disarm_confirmed_late" for e in b.permit.events)
    assert b.permit.rearm_refusal(b.now) != "disarm_unconfirmed"


def test_an_answered_disarm_is_not_asked_again():
    b = Bench()
    b.armed_ready()
    sent_before = len(b.sent)
    b.permit.latch(b.now, "overspeed")
    b.cycle(30)
    assert sum(isinstance(m, Disarm) for m in b.sent[sent_before:]) == 1
    assert not b.permit.disarm_unconfirmed and not any(e.event == "disarm_retry" for e in b.permit.events)


@pytest.mark.parametrize("inject", ["reject", "not_fresh"])
def test_a_stop_named_by_its_seq_but_rejected_or_not_fresh_is_no_confirmation(inject):
    """4c design 4 4 (Codex impl P1-2): the exact seq is not enough -- a reject reason DISARMs at once, a STATE
    without COMMAND_FRESH never confirms."""
    from forklift_core.mcu_link.messages import RejectReason

    b = Bench()
    b.armed_ready()
    if inject == "reject":
        b.mcu.reject = RejectReason(1)
    else:
        b.mcu.fresh_off = True
    seq = queue_stop_frame(b)
    b.permit.control_stop(b.now, seq)
    b.transmit()
    b.cycle(7)
    assert not any(e.event == "control_stop_confirmed" for e in b.permit.events)
    assert b.permit.state in (ra.DISARMING, ra.LATCHED)
    assert b.permit.reason.startswith("control_stop_rejected" if inject == "reject" else "control_stop_un")


def test_a_stop_written_after_its_queue_dwell_is_not_confirmed():
    """Codex 4c impl round 2 P1-3: written 45 ms after it was queued -- whatever echo follows does not count."""
    b = Bench()
    b.armed_ready()
    seq = queue_stop_frame(b)
    b.permit.control_stop(b.now, seq)
    b.permit.written("DRIVE", seq, b.now + 45 * MS)  # the transmitter reports its write 45 ms after the queueing
    b.cycle(1, transmit=False)
    assert b.permit.reason == "control_stop_late_write"
    assert not any(e.event == "control_stop_confirmed" for e in b.permit.events)


def test_a_reject_in_a_batch_is_kept_even_when_a_later_state_of_the_batch_confirms():
    """Codex 4c impl round 2 P1-3: reject -> NONE read at once; the reject still DISARMs as a rejection."""
    from forklift_core.mcu_link.messages import RejectReason, encode

    b = Bench()
    b.armed_ready()
    seq = queue_stop_frame(b)
    b.permit.control_stop(b.now, seq)
    b.transmit()
    b.now += 10 * MS
    b.mcu.advance(10_000)
    b.mcu.reject = RejectReason(1)
    first = encode(b.mcu.state(), 1)
    b.mcu.advance(10_000)
    b.mcu.reject = None
    b.host.on_bytes(first + encode(b.mcu.state(), 1), b.now)
    b.host.tick(b.now)
    b.permit.tick(b.now)
    assert b.permit.reason.startswith("control_stop_rejected")


class _Gate:
    """The console hub's hand-over gate as the permit reads it (plan 2026-12-10-console-hub 3)."""

    opened = False

    def __init__(self, hold):
        self.hold = hold

    def disarm_hold(self, now_ns):
        return self.hold


def test_a_hub_started_session_disarm_waits_while_the_board_still_brakes_then_starts_by_itself():
    b = Bench(start=False)
    b.permit.handover = _Gate("handover:board_stopping")
    b.permit.start_session(b.now)
    b.cycle(5)
    assert not any(isinstance(m, Disarm) for m in b.sent) and not b.permit.session_started
    assert [e.event for e in b.permit.events].count("session_disarm_held") == 1
    b.permit.handover.hold = None
    b.cycle(6)
    assert any(isinstance(m, Disarm) for m in b.sent) and b.permit.session_started


def test_a_held_session_disarm_never_starts_once_the_run_is_closing():
    b = Bench(start=False)
    b.permit.handover = _Gate("handover:no_state")
    b.permit.start_session(b.now)
    b.permit.cancel_session()
    b.permit.handover.hold = None
    b.cycle(5)
    assert not any(isinstance(m, Disarm) for m in b.sent) and not b.permit.session_started


def test_a_latch_before_the_handover_opened_queues_no_disarm_while_the_board_brakes_and_retries_after():
    """Codex PR-1a r1 P1-2: a closing or an emergency latch of a run that never armed must not cut the closed
    console's brake; the latch's retry sends the DISARM once the board left STOPPING."""
    b = Bench(start=False)
    b.permit.handover = _Gate("handover:board_stopping")
    b.permit.latch(b.now, "closing")
    b.cycle(3)
    assert not any(isinstance(m, Disarm) for m in b.sent)
    assert "disarm_held_handover" in [e.event for e in b.permit.events]
    b.permit.handover.hold = None
    for _ in range(int(ra.DISARM_RETRY_S / 0.02) + 3):
        b.cycle()
    assert any(isinstance(m, Disarm) for m in b.sent)


def test_the_operators_console_disarm_is_never_held_by_the_handover():
    """Codex PR-1a r2 P1: an explicit DISARM goes at once even while the board still says ARMED."""
    b = Bench(start=False)
    b.permit.handover = _Gate("handover:board_armed")
    b.permit.latch(b.now, "console_disarm")
    b.cycle()
    assert any(isinstance(m, Disarm) for m in b.sent)
    assert "disarm_held_handover" not in [e.event for e in b.permit.events]


def test_the_operators_disarm_after_an_automatic_latch_goes_at_once():
    """Codex PR-1a r3 P1: a loop_slow latch held its DISARM; the console's disarm then must not be held."""
    b = Bench(start=False)
    b.permit.handover = _Gate("handover:board_armed")
    b.permit.latch(b.now, "loop_slow")
    b.cycle(2)
    assert not any(isinstance(m, Disarm) for m in b.sent)
    b.permit.latch(b.now, "console_disarm")
    b.cycle()
    assert any(isinstance(m, Disarm) for m in b.sent)
