"""Teleop console (e) design 4 (docs/plans/2026-12-07-teleop-video-mode.md): the MCU's own expiry at a video deadline
is the arbiter's stale_video (disarmed, latched until a stand), not STOPPED -- attributed only when the STOPPING's
last received DRIVE was cut by the video deadline, in the same (boot, arm_gen), with COMMAND_TIMEOUT and no other new
fault, on a fresh link. The braking is waited out (no DISARM cuts it); anything abnormal in that wait is today's
STOPPED path, and the MCU is not armed again before a fresh DISARMED of the same generation."""

import math

from forklift_core.live import real_teleop as rt
from forklift_core.mcu_link.messages import Arm, Disarm, Drive, FaultFlag, Mode

from test_teleop_bridge_cycle import FakeMcu, Rig

MS = 1_000_000


class TimeoutMcu(FakeMcu):
    """The firmware's expiry: STOPPING with COMMAND_TIMEOUT set, then DISARMED (a new ARM clears the flag)."""

    def receive(self, msg, seq):
        if isinstance(msg, Arm) and self.mode == Mode.DISARMED and not self.deaf:
            self.faults = FaultFlag(0)
        super().receive(msg, seq)

    def advance(self, dt_us):
        was = self.mode
        super().advance(dt_us)
        if was == Mode.ARMED and self.mode == Mode.STOPPING:
            self.faults |= FaultFlag.COMMAND_TIMEOUT


def video_rig():
    r = Rig(mcu=TimeoutMcu())
    r.to_teleop()
    r.arm()
    assert r.bridge.phase == rt.READY and r.host.ready
    return r


FRAME_AGE_S = 0.30  # deadline = acquired + 0.5 - 0.15 = now + 0.05: the video deadline is the DRIVE's shortest end
frame_ids = iter(range(1, 10_000))


def video(r):
    """Before the bridge's cycle: a frame 0.30 s old registered, then a video command echoing it."""
    def before(rig):
        fid = next(frame_ids)
        rig.arbiter.register_frame(fid, rig.now / 1e9 - FRAME_AGE_S)
        rig.teleop(speed_ratio=1.0, extra={"mode": "video", "frame_echo": {"frame_id": fid}})
    return before


def drive_on_video(r, n=5):
    for _ in range(n):
        r.cycle(before=video(r))
    assert r.nonzero_sent(), "the video command did not drive"
    assert r.bridge._video_cut, "no DRIVE was recorded as cut by the video deadline"


def expire_now(r, extra_fault=FaultFlag(0)):
    """The MCU's own expiry of the DRIVE it received last (its clock ran it out before the host's)."""
    m = r.mcu
    m.mode, m.cmd, m.stop_until = Mode.STOPPING, (0.0, 0.0), m.t_us + 100_000
    m.faults |= FaultFlag.COMMAND_TIMEOUT | extra_fault
    m.deaf = True  # nothing more reaches it until the test says so (a DISARM would cut the braking)


def test_the_mcu_expiry_of_a_video_cut_drive_is_stale_video_and_not_stopped():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    rec = r.cycle()
    a = r.arbiter
    assert a.mode == "TELEOP" and not a.armed and a.preempt_latch == "stale_video", (a.mode, rec)
    assert r.bridge.video_brake is not None and rec.get("video_brake") is True
    assert rec.get("stop") is None


def test_no_disarm_cuts_the_braking_and_a_fresh_disarmed_ends_the_wait():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    braking = []  # what went out in the cycles the bridge was still waiting out the braking
    for _ in range(10):
        n = len(r.sent)
        r.cycle()
        if r.bridge.video_brake is None:
            break
        braking += r.sent[n:]
    assert braking == [] or not any(isinstance(m, Disarm) for _t, m in braking), "a DISARM cut the braking"
    assert r.mcu.mode == Mode.DISARMED  # the MCU ended it itself (afterwards the idle DISARM ping is harmless)
    r.mcu.deaf = False
    r.run(3)
    assert r.bridge.video_brake is None and r.bridge.phase == rt.IDLE
    assert r.arbiter.mode == "TELEOP"


def test_after_the_stand_one_arm_drives_again_with_no_other_message():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    for _ in range(10):
        r.cycle()
    r.mcu.deaf = False
    r.run(40)  # the stand releases the latch on its own (stop_confirmed from fresh encoder speed)
    assert r.arbiter.preempt_latch is None, r.recs[-1]
    arms = r.mcu.arms
    r.arm()
    assert r.mcu.arms == arms + 1 and r.bridge.phase == rt.READY


def test_an_arm_asked_during_the_braking_waits_for_the_disarmed_state():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.cycle()
    r.arbiter.preempt_latch = None  # as the DEGRADE stand waiver could release it early
    r.say("arm")
    n = len(r.sent)
    for _ in range(3):
        r.cycle()
    assert r.mcu.mode == Mode.STOPPING or r.mcu.mode == Mode.DISARMED
    assert not any(isinstance(m, Arm) for _t, m in r.sent[n:]), "ARM went out before a fresh DISARMED"


def test_a_direct_drive_expiring_is_no_video_brake_but_lifts_by_itself_too():
    r = video_rig()
    for _ in range(5):
        r.cycle(teleop={"speed_ratio": 1.0})
    expire_now(r)
    rec = r.cycle()
    assert r.arbiter.mode == "TELEOP" and not r.arbiter.armed and r.bridge.video_brake is None
    assert rec["pause"] == "mcu_stopping" and r.bridge.paused is not None


def test_another_new_fault_with_the_timeout_keeps_todays_stopped():
    r = video_rig()
    drive_on_video(r)
    expire_now(r, FaultFlag.DRIVER_FAULT_L)
    r.cycle()
    assert r.arbiter.mode == "STOPPED" and r.bridge.video_brake is None


def test_a_stopping_without_the_timeout_flag_keeps_todays_stopped():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.mcu.faults = FaultFlag(0)
    r.cycle()
    assert r.arbiter.mode == "STOPPED" and r.bridge.video_brake is None


def test_a_fault_during_the_braking_goes_to_stopped():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.cycle()
    assert r.bridge.video_brake is not None
    r.mcu.faults |= FaultFlag.OVERCURRENT_R
    rec = r.cycle()
    assert r.arbiter.mode == "STOPPED" and r.bridge.video_brake is None and rec.get("stop") == "video_brake_fault"


def test_a_stale_link_during_the_braking_goes_to_stopped():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.cycle()
    assert r.bridge.video_brake is not None
    rec = None
    for _ in range(6):  # no STATE for longer than state_max_age_s
        r.now += 20 * MS
        r.host.tick(r.now)
        rec = r.bridge.cycle(r.now)
        if r.bridge.video_brake is None:
            break
    assert r.arbiter.mode == "STOPPED" and rec.get("stop") == "video_brake_link"


def test_a_braking_that_never_ends_goes_to_stopped():
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.mcu.stop_until = r.mcu.t_us + 10_000_000  # the MCU stays STOPPING
    stop = None
    for _ in range(80):
        rec = r.cycle()
        stop = stop or rec.get("stop")
        if r.bridge.video_brake is None:
            break
    assert r.arbiter.mode == "STOPPED" and stop == "video_brake_timeout"


def test_the_arbiters_own_stale_video_in_the_same_cycle_is_kept():
    r = video_rig()
    drive_on_video(r)  # the last command at T: its video deadline is T + 0.05
    r.cycle()
    r.cycle()  # T + 0.04: the DRIVEs still end at the video deadline
    expire_now(r)
    rec = r.cycle()  # T + 0.06: the arbiter's own deadline passes in the cycle the STOPPING is first seen
    a = r.arbiter
    assert a.mode == "TELEOP" and a.preempt_latch == "stale_video" and r.bridge.video_brake is not None, rec


def test_a_video_cut_drive_is_recorded_with_its_generation():
    r = video_rig()
    drive_on_video(r)
    st = r.host.state
    seqs = [m for _t, m in r.sent if isinstance(m, Drive)]
    assert seqs and all(v[:2] == (st.boot_id, st.arm_gen) for v in r.bridge._video_cut.values())
    assert all(isinstance(v[2], int) for v in r.bridge._video_cut.values())  # each DRIVE's own end


def test_a_disconnect_between_two_cycles_goes_to_stopped():
    """Codex impl r1 P2-3: the link lost and back between two cycles (a fresh STOPPING again) still ends it."""
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.cycle()
    assert r.bridge.video_brake is not None
    r.host.disconnects += 1  # the adapter lost the device and found it again before this cycle
    rec = r.cycle()
    assert r.bridge.video_brake is None and r.arbiter.mode == "STOPPED" and rec.get("stop") == "video_brake_link"


def test_the_arbiter_leaving_teleop_ends_the_braking_with_a_disarm():
    """Codex impl r1 P2-3: a lease run out (PAUSED) is no longer this braking's to wait out."""
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.cycle()
    assert r.bridge.video_brake is not None
    r.arbiter.mode = "PAUSED"
    r.mcu.deaf = False
    n = len(r.sent)
    r.cycle()
    assert r.bridge.video_brake is None and any(isinstance(m, Disarm) for _t, m in r.sent[n:])


def test_a_reused_sequence_number_far_from_its_cut_is_not_video():
    """Codex impl r1 P2-4: a STOPPING whose last DRIVE carries the 16-bit number of an old video cut is today's."""
    r = video_rig()
    drive_on_video(r)
    for k in list(r.bridge._video_cut):
        b, g, _end = r.bridge._video_cut[k]
        r.bridge._video_cut[k] = (b, g, r.now - 5_000 * MS)  # cut 5 s before: another DRIVE under the number now
    expire_now(r)
    rec = r.cycle()
    assert r.bridge.video_brake is None and rec.get("video_brake") is None


def test_a_state_gap_between_two_cycles_goes_to_stopped():
    """Codex impl r2 P2-2: the link went stale and recovered between two cycles, the USB still there."""
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    r.cycle()
    assert r.bridge.video_brake is not None
    r.host.stales += 1
    rec = r.cycle()
    assert r.bridge.video_brake is None and r.arbiter.mode == "STOPPED" and rec.get("stop") == "video_brake_link"


def test_a_state_gap_inside_the_first_stopping_cycle_goes_to_stopped():
    """Codex impl r3 P2-1: the link went stale and recovered within the cycle that first saw the STOPPING -- the
    braking measures from the counts before that cycle's I/O, so the gap ends it."""
    r = video_rig()
    drive_on_video(r)
    expire_now(r)
    link = r.bridge.link
    orig = link.begin

    def begin(*args, **kw):
        r.host.stales += 1  # a STATE gap the host saw while this cycle read the link
        return orig(*args, **kw)

    link.begin = begin
    recs = [r.cycle()]
    link.begin = orig
    recs.append(r.cycle())
    assert r.bridge.video_brake is None and r.arbiter.mode == "STOPPED", recs
    assert any(x.get("stop") == "video_brake_link" for x in recs), recs


def test_a_part_bit_raised_with_the_expiry_or_during_the_braking_keeps_the_braking():
    """Plan 2026-12-11-fw-minimal-stops 2 (Codex plan r2 #5): a newer image raises a part bit (the current watch
    paused, a wheel open loop) and keeps braking -- only the five stop-class bits are another stop."""
    r = video_rig()
    drive_on_video(r)
    expire_now(r, FaultFlag.CURRENT_SENSE_INVALID)
    r.cycle()
    assert r.bridge.video_brake is not None and r.arbiter.mode == "TELEOP"
    r.mcu.faults |= FaultFlag.ENCODER_STUCK_L | FaultFlag.LIFT_OUT_OF_RANGE
    rec = r.cycle()
    assert r.bridge.video_brake is not None and rec.get("stop") is None
    r.mcu.faults |= FaultFlag.STEER_OUT_OF_RANGE  # one of the five
    rec = r.cycle()
    assert r.arbiter.mode == "STOPPED" and rec.get("stop") == "video_brake_fault"


def test_a_wheel_bit_raised_with_the_expiry_keeps_the_braking():
    """Codex impl r1 #1: a newer image puts a stuck or wrong-way wheel open loop and keeps braking -- a plain session's
    invalid speed is no STOP over the board's own STOPPING (its DISARM would cut the braking)."""
    for bit in (FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_POLARITY_R, FaultFlag.STEER_SENSOR_INVALID):
        r = video_rig()
        drive_on_video(r)
        expire_now(r, bit)
        if bit == FaultFlag.STEER_SENSOR_INVALID:
            r.mcu.q = math.nan  # a cut steering's angle (Codex impl r2 #1)
        rec = r.cycle()
        assert r.bridge.video_brake is not None and rec.get("stop") is None, (bit, rec)
        assert not any(isinstance(m, Disarm) for _t, m in r.sent[-3:])


def test_a_part_bit_does_not_excuse_another_feedback_loss_at_the_expiry():
    """Codex impl r3 #1: the part exception holds only when the speed's own reason is that part -- with the delay bound
    gone too, the expiry is today's STOPPED (DISARM sent)."""
    r = video_rig()
    drive_on_video(r)
    expire_now(r, FaultFlag.STEER_SENSOR_INVALID)
    r.mcu.q = math.nan
    r.bridge.delays.delay_s = lambda *_a, **_k: None
    rec = r.cycle()
    assert rec.get("speed_invalid") == "no_delay_bound", rec
    assert r.bridge.video_brake is None and r.arbiter.preempt_latch != "stale_video"
