"""The teleop bridge's cycle (docs/design/2026-11-12-teleop-bridge.md 4-9) against a real McuLinkHost and a small
stand-in MCU (frames decoded, ARM/DRIVE/DISARM applied, counts integrated, expiry -> STOPPING -> DISARMED). The
console speaks through the real Channels/Link. The C firmware core is the end-to-end test's."""

import itertools
import math
from pathlib import Path

import pytest

from forklift_core.live import real_teleop as rt
from forklift_core.live.link import Channels, Link
from forklift_core.mcu_link.build_policy import Client
from forklift_core.mcu_link.messages import (
    Arm, Disarm, Drive, FaultFlag, LinkDecoder, McuState, Mode, RejectReason, StateFlag, encode,
)
from forklift_core.plant.bringup import Sample
from forklift_core.plant.kinematics import RealKinematics, teleop_limit_overrides
from forklift_core.plant.mcu_host import HostConfig, McuLinkHost
from forklift_core.plant.port import RealPlantPort
from forklift_core.plant.real_vehicle import load_real_vehicle
from forklift_core.safety.arbiter import Arbiter, ArbiterConfig
from forklift_core.safety.teleop_drive import TeleopLimits

REPO = Path(__file__).resolve().parents[3]
VEH = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
PARAMS = rt.load_bridge_params(REPO / "config" / "real" / "teleop_bridge.yaml", VEH)
CAP = rt.command_cap_mps(VEH.teleop_speed_limit_mps, PARAMS)
EPOCH = 5
MS = 1_000_000
# the rate guard's rho (D5 3.11) widened so a rig verifies within a second of anchors; the 0.001 default needs a
# baseline of tens of seconds (its own tests: test_rate_guard.py)
TEST_RATE_RHO = 0.05


class FakeMcu:
    """Just enough of the firmware's link behaviour for the bridge's cycle."""

    expiry_faults = FaultFlag(0)  # the bits its command timeout comes with

    def __init__(self, flags=StateFlag.DRIVERS_READY):
        self.t_us, self.boot, self.gen, self.rx = 1_000_000, 0x5151, 0, 0
        self.mode, self.flags0 = Mode.DISARMED, flags
        self.zero_seen = False
        self.cmd = (0.0, 0.0)
        self.deadline_us = None
        self.stop_until = None
        self.counts = [0.0, 0.0]
        self.rate = [0.0, 0.0]
        self.q = 0.0
        self.faults = FaultFlag(0)
        self.extra_rate = 0.0  # a wheel faster than asked (overspeed injection)
        self.deaf = False  # frames are not received (a TX-only cut seen from the MCU)
        self.disarms = 0
        self.arms = 0
        self.arm_delay = 0  # ARM answered this many 10 ms steps late
        self.ack_frozen = False  # frames applied but last_rx_seq no longer updated (no round-trip anchor)
        self.clock_scale = 1.0  # the MCU clock's rate against the host's (D5 3.11)
        self._arm_due = None
        self.current_ma = (0, 0, 0, 0)  # motor currents L, R, M, H (the safety watch's input)
        self.stuck = None  # a wheel index that does not turn whatever is asked (the safety watch's injection)

    def receive(self, msg, seq):
        if self.deaf:
            return
        if isinstance(msg, Arm) and self.arm_delay and self._arm_due is None:
            self._arm_due = (self.arm_delay, seq)
            return
        if isinstance(msg, Arm):
            if self.mode == Mode.DISARMED:
                self.gen += 1
                self.mode, self.zero_seen, self.cmd = Mode.ARMED, False, (0.0, 0.0)
                self.deadline_us = self.t_us + 200_000
                self.arms += 1
                self.rx = seq
        elif isinstance(msg, Disarm):
            self.disarms += 1
            if self.mode in (Mode.ARMED, Mode.STOPPING):
                self.mode, self.cmd = Mode.DISARMED, (0.0, 0.0)
            self.rx = seq
        elif isinstance(msg, Drive) and self.mode == Mode.ARMED and msg.arm_gen == self.gen:
            nonzero = msg.left_wheel_rad_s != 0.0 or msg.right_wheel_rad_s != 0.0
            if nonzero and not self.zero_seen:
                return
            self.zero_seen = True
            self.cmd = (msg.left_wheel_rad_s, msg.right_wheel_rad_s)
            self.q = msg.steering_rad
            self.deadline_us = msg.echo_mcu_time_us + msg.valid_after_echo_ms * 1000
            if not self.ack_frozen:
                self.rx = seq

    def advance(self, dt_us):
        self.t_us += int(round(dt_us * self.clock_scale))
        if self._arm_due is not None:
            n, seq = self._arm_due
            if n <= 1:
                self._arm_due, delay, self.arm_delay = None, self.arm_delay, 0
                self.receive(Arm(self.boot, self.t_us), seq)
                self.arm_delay = delay
            else:
                self._arm_due = (n - 1, seq)
        if self.mode == Mode.ARMED and self.deadline_us is not None and self.t_us > self.deadline_us:
            self.mode, self.cmd, self.stop_until = Mode.STOPPING, (0.0, 0.0), self.t_us + 100_000
            self.faults = FaultFlag(self.faults) | self.expiry_faults
        if self.mode == Mode.STOPPING and self.t_us >= self.stop_until:
            self.mode = Mode.DISARMED
        target = self.cmd if self.mode == Mode.ARMED else (0.0, 0.0)
        for i in (0, 1):
            self.rate[i] = 0.0 if i == self.stuck else target[i] + (self.extra_rate if target[i] else 0.0)
            self.counts[i] += self.rate[i] * dt_us / 1e6 * VEH.counts_per_wheel_rev[i] / (2 * math.pi)

    def state(self):
        flags = self.flags0 | (StateFlag.ZERO_SEEN if self.zero_seen and self.mode == Mode.ARMED else StateFlag(0))
        return McuState(self.t_us, self.boot, self.gen, self.rx, self.mode, RejectReason.NONE, self.faults,
                        _i32(self.counts[0]), _i32(self.counts[1]),
                        self.rate[0], self.rate[1], self.q, 0.0, self.current_ma, (0,) * 4, (0xC0,) * 4, 0, 0, flags)


def _i32(c):
    return (int(round(c)) + 2**31) % 2**32 - 2**31


def open_floor(curvatures, direction, check):
    return 1.0, "ok"


class Rig:
    def __init__(self, *, safety=None, floor=open_floor, mcu_flags=StateFlag.DRIVERS_READY,
                 rate_rho=None, watch=None, mcu=None, bridge_kw=None, arbiter_kw=None, veh=None, cap=None,
                 limit_mps=None):
        self.now = 50_000 * MS
        tokens = itertools.count(1)
        veh = VEH if veh is None else veh
        limits = rt.real_teleop_limits(TeleopLimits(**teleop_limit_overrides(RealKinematics(veh))),
                                       CAP if cap is None else cap)
        self.arbiter = Arbiter(EPOCH, ArbiterConfig(tick_s=0.02, teleop_limits=limits, **(arbiter_kw or {})),
                               lambda: f"t{next(tokens)}")
        self.channels = Channels()
        self.link = Link(self.arbiter, self.channels, tick_period_s=0.05, state_period_s=0.1)
        self.tap = LinkDecoder()
        self.bridge = None
        self.host = McuLinkHost(HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100,
                                           outbox_max=16), client=Client.REAL,
                                on_state=lambda s, ns: self.bridge.add_sample(Sample(ns, s)),
                                log=self._log)
        self.kin = RealKinematics(veh)
        self.port = RealPlantPort(self.host, self.kin)
        provider = (lambda now: safety) if safety is not None else (lambda now: rt.bench_safety())
        self.bridge = rt.TeleopBridge(link=self.link, host=self.host, port=self.port, kinematics=self.kin,
                                      params=PARAMS, limit_mps=veh.teleop_speed_limit_mps if limit_mps is None else limit_mps,
                                      floor_permit=floor,
                                      safety_provider=provider,
                                      rate_rho=TEST_RATE_RHO if rate_rho is None else rate_rho,
                                      safety_watch=watch, **(bridge_kw or {}))
        self.mcu = FakeMcu(mcu_flags) if mcu is None else mcu
        self.dec = LinkDecoder()
        self.sent = []  # (now_ns, message) written to the MCU
        self.seq = itertools.count(1)
        self.tick = None
        self.lease = None
        self.channels.connect("c1", "op", control=True)
        self.recs = []
        self.replies = []

    def _log(self, what, now_ns, data, info):
        if what == "written" and info is not None:
            self.bridge.frame_written(info["seq"], now_ns)

    def say(self, kind, **fields):
        msg = {"t": kind, "request_id": f"r{next(self.seq)}", "session_epoch": EPOCH, **fields}
        if self.lease is not None:
            msg.setdefault("lease_id", self.lease)
        msg.setdefault("control_gen", self.arbiter.control_gen)
        self.channels.message("c1", "op", msg)

    def _pump(self):
        for conn, msg in self.channels.take_out():
            if msg.get("t") == "tick":
                self.tick = msg
            elif "request_id" in msg or msg.get("t") in ("ack", "nack"):
                self.replies.append(msg)

    def _replies(self):
        self._pump()
        out, self.replies = self.replies, []
        return out

    def echo(self):
        if self.tick is not None and self.lease is not None:
            self.channels.message("c1", "op", {"t": "echo", "session_epoch": EPOCH, "lease_id": self.lease,
                                               "echo": {"state_seq": self.tick["state_seq"],
                                                        "token": self.tick["token"]}})

    def teleop(self, speed_ratio=1.0, curvature_ratio=0.0, deadman=True, client=None, extra=None):
        a = self.arbiter
        msg = {
            "t": "teleop", "session_epoch": EPOCH, "lease_id": self.lease, "control_gen": a.control_gen,
            "arm_gen": a.arm_gen, "seq": next(self.seq), "mode": "direct", "lift_dir": 0, "deadman": deadman,
            "speed_ratio": speed_ratio, "curvature_ratio": curvature_ratio,
            "echo": {"state_seq": self.tick["state_seq"], "token": self.tick["token"]}}
        if client is not None:
            msg["client"] = client
        msg.update(extra or {})
        self.channels.message("c1", "op", msg)

    def cycle(self, *, echo=True, transmit=True, teleop=None, before=None):
        """20 ms: two MCU STATEs received, the bridge's cycle, then transmit (design 5's order)."""
        for _ in range(2):
            self.now += 10 * MS
            self.mcu.advance(10_000)
            self.host.on_bytes(encode(self.mcu.state(), 1), self.now)
        self.host.tick(self.now)
        self._pump()  # the console reads the newest tick before it answers (its echo and its teleop name it)
        if echo:
            self.echo()
        if teleop is not None:
            self.teleop(**teleop)
        if before is not None:
            before(self)
        rec = self.bridge.cycle(self.now)
        self.recs.append(rec)
        if transmit:
            while (f := self.host.next_frame(self.now)) is not None:
                self.host.frame_written(f, self.now)
                for r in self.dec.feed(f.data, self.now):
                    self.sent.append((self.now, r.message))
                    self.mcu.receive(r.message, f.seq)
        return rec

    def run(self, n, **kw):
        for _ in range(n):
            rec = self.cycle(**kw)
        return rec

    def grant(self):
        self.run(3, echo=False)
        self.say("lease_request")
        self.cycle(echo=False)
        rep = [m for m in self._replies() if m.get("lease_id")]
        self.lease = rep[-1]["lease_id"]
        self.run(30)
        self._replies()

    def to_teleop(self):
        self.grant()
        self.say("mode_request", to="TELEOP")
        self.run(3)
        assert self.arbiter.mode == "TELEOP", (self.arbiter.mode, self._replies())

    def arm(self):
        self.say("arm")
        self.run(15)

    def nonzero_sent(self, since=0):
        return [m for t, m in self.sent[since:] if isinstance(m, Drive)
                and (m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0)]


def armed_rig(**kw):
    r = Rig(**kw)
    r.to_teleop()
    r.arm()
    assert r.bridge.phase == rt.READY and r.host.ready, (r.bridge.phase, r.recs[-1])
    return r


def goes_on(r, cycles=100):
    """The pause lifts by itself at the confirmed stand; one ``arm`` and the truck drives. Nobody pressed anything."""
    for _ in range(cycles):
        if r.arbiter.preempt_latch is None and r.arbiter.stop_confirmed:
            break
        r.cycle()
    assert r.arbiter.mode == "TELEOP" and r.arbiter.preempt_latch is None, (r.arbiter.mode, r.arbiter.preempt_latch)
    r.arm()
    assert r.bridge.phase == rt.READY and r.bridge.paused is None, (r.bridge.phase, r.recs[-1])
    assert any(x.get("resumed") for x in r.recs[-15:])
    n = len(r.sent)
    r.run(10, teleop={"speed_ratio": 0.3})
    assert r.nonzero_sent(n)


# --- arming ------------------------------------------------------------------------------------------------------

def test_an_operator_arm_arms_the_mcu_once_and_reaches_ready():
    r = armed_rig()
    assert r.mcu.arms == 1 and [type(m) for _t, m in r.sent].count(Arm) == 1
    r.run(20)
    assert r.mcu.arms == 1  # never again by itself


def test_on_the_raw_clock_the_bridge_arms_and_drives_with_the_strict_bound():
    """hostclock v3: with the link's RAW lookup (identity here: no slew) the delay bound is strict -- its drift
    allowance the rate guard's bound until verified, its bounds widened to MONOTONIC lengths -- and the bridge still
    arms, verifies the rate and drives under the cap."""
    r = armed_rig(bridge_kw={"raw_of": lambda ns: ns})
    assert r.bridge.delays.raw_of is not None and r.bridge._elapsed_scale() > 1.0
    for _ in range(40):
        r.cycle(teleop={"speed_ratio": 1.0})
    drives = r.nonzero_sent()
    assert drives, r.recs[-1]
    assert max(abs(m.left_wheel_rad_s) for m in drives) * VEH.wheel_radius_m[0] <= CAP + 1e-6
    assert r.bridge.delays.terms(r.bridge.samples[-1])["clock"] == "raw"


def test_slam_off_teleop_drives_under_the_cap_and_the_bound():
    """Lead decision: without SLAM the teleop opens (autonomy stays closed); the bench picture has slam False."""
    r = armed_rig()
    assert r.bridge.safety_provider(0.0)["frame"]["slam"] is False
    for _ in range(40):
        r.cycle(teleop={"speed_ratio": 1.0})
    drives = r.nonzero_sent()
    assert drives, r.recs[-1]
    rad = max(abs(m.left_wheel_rad_s) for m in drives)
    assert rad * VEH.wheel_radius_m[0] <= CAP + 1e-6
    assert r.recs[-1]["speed"]["bound"] <= VEH.teleop_speed_limit_mps
    assert r.recs[-1]["speed"]["signed"] > 0.05


def test_auto_is_invalid_and_missions_unsupported():
    r = Rig()
    r.grant()
    r.say("mode_request", to="AUTO")
    r.run(2)
    reps = r._replies()
    assert any(m.get("t") == "reject" and m.get("reason") == "invalid" for m in reps), reps
    assert r.arbiter.mode != "AUTO"


@pytest.mark.parametrize("change", [
    {"recovery_required": True},
    {"load": {"loaded": True}},
    {"fork_in_pocket": {"value": True, "relation": "carrying"}},
    {"recovery_required": True, "fork_in_pocket": {"value": True, "relation": "constrained"},
     "recovery": {"stage": "in_pocket", "grounded": True, "evidence": True, "aligned": True}},
])
def test_the_real_truck_refusals_send_no_nonzero_drive(change):
    r = Rig(safety={**rt.bench_safety(), **change})
    r.grant()
    r.say("mode_request", to="TELEOP")
    r.run(3)
    r.say("arm")
    for _ in range(30):
        r.cycle(teleop={"speed_ratio": 1.0} if r.arbiter.mode == "TELEOP" and r.arbiter.armed else None)
    assert r.nonzero_sent() == []


def test_an_unknown_safety_picture_sends_no_nonzero_drive():
    """The bridge's own picture is never unknown now (no start statement, 2026-12-07); a provider that gives none
    still keeps teleop closed."""
    r = Rig()
    r.bridge.safety_provider = lambda now: None
    r.grant()
    r.say("mode_request", to="TELEOP")
    r.say("arm")
    r.run(30)
    assert r.arbiter.mode != "TELEOP" and r.nonzero_sent() == [] and r.mcu.arms == 0


def test_without_a_scan_the_floor_permit_is_zero_and_nothing_moves():
    r = armed_rig(floor=lambda c, d, v: (0.0, "no_scan"))
    for _ in range(30):
        r.cycle(teleop={"speed_ratio": 1.0})
    assert r.nonzero_sent() == []


# --- stopping -------------------------------------------------------------------------------------------------------

def test_an_operator_stop_disarms_at_once_and_no_older_drive_goes_out_after_it():
    r = armed_rig()
    r.run(10, teleop={"speed_ratio": 1.0})
    n = len(r.sent)
    r.channels.message("c1", "op", {"t": "stop", "session_epoch": EPOCH, "request_id": "s1"})
    r.cycle(teleop=None)
    after = r.sent[n:]
    assert any(isinstance(m, Disarm) for _t, m in after)
    assert r.nonzero_sent(n) == []  # the queued nonzero DRIVE was dropped before the transmit
    assert r.arbiter.mode == "STOPPED"


def test_an_overspeed_bound_stops_and_disarms():
    r = armed_rig()
    r.mcu.extra_rate = 2.0  # +0.25 m/s on top of what was asked (past the 0.5 m/s limit of 2026-12-08)
    for _ in range(100):  # the 0.5 m/s teleop cap (2026-12-08) takes longer to reach
        rec = r.cycle(teleop={"speed_ratio": 1.0})
        if rec.get("stop"):
            break
    assert r.arbiter.mode == "STOPPED" and any(isinstance(m, Disarm) for _t, m in r.sent)
    over = [x for x in r.recs if x.get("stop") == "overspeed"]
    assert over and over[0]["speed"]["bound"] > VEH.teleop_speed_limit_mps


def test_an_invalid_speed_while_driving_is_a_stop_not_only_a_latch():
    r = armed_rig()
    r.run(10, teleop={"speed_ratio": 1.0})
    r.mcu.faults = FaultFlag.ENCODER_GAP
    r.cycle(teleop={"speed_ratio": 1.0})
    assert r.arbiter.mode == "STOPPED"
    assert any(isinstance(m, Disarm) for _t, m in r.sent)


def test_an_mcu_stopping_is_let_run_out_before_the_disarm():
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 1.0})
    r.mcu.deaf = True  # the MCU hears nothing more: its deadline expires
    disarms_before = r.mcu.disarms
    seen_stopping = False
    for _ in range(30):
        rec = r.cycle(teleop={"speed_ratio": 1.0})
        if r.mcu.mode == Mode.STOPPING:
            seen_stopping = True
            assert not any(isinstance(m, Disarm) for _t, m in r.sent[-3:]), "a DISARM cut the STOPPING"
    assert seen_stopping and r.arbiter.mode == "STOPPED"
    r.mcu.deaf = False
    r.run(5)
    assert r.bridge.phase in (rt.IDLE, rt.DISARMING) and r.mcu.disarms >= disarms_before


def test_an_operator_stop_during_the_mcu_stopping_disarms_at_once():
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 1.0})
    r.mcu.deaf = True
    for _ in range(30):
        r.cycle()
        if r.mcu.mode == Mode.STOPPING:
            break
    assert r.bridge.mcu_wait is not None
    r.mcu.deaf = False
    n = len(r.sent)
    r.channels.message("c1", "op", {"t": "stop", "session_epoch": EPOCH, "request_id": "s2"})
    r.cycle()
    assert any(isinstance(m, Disarm) for _t, m in r.sent[n:])


def test_a_reconnect_does_not_rearm():
    r = armed_rig()
    r.host.disconnected(r.now)
    r.run(3)
    assert r.arbiter.mode == "TELEOP" and not r.arbiter.armed
    arms = r.mcu.arms
    r.run(30)
    assert r.mcu.arms == arms  # whoever drives asks for the arm, the link does not
    goes_on(r)


# --- arming conditions ----------------------------------------------------------------------------------------------

def test_disarm_and_arm_in_one_cycle_disarm_the_mcu_then_arm_it_again():
    r = armed_rig()
    gen0 = r.mcu.gen
    r.say("disarm")
    r.say("arm")
    r.run(30)
    assert r.mcu.disarms >= 1 and r.mcu.arms == 2 and r.mcu.gen == gen0 + 1
    assert r.bridge.phase == rt.READY


def test_a_new_arm_while_rolling_waits_for_a_stand():
    r = armed_rig()
    r.run(15, teleop={"speed_ratio": 1.0})
    arms_before = r.mcu.arms
    r.say("disarm")
    r.say("arm")
    recs = [r.cycle() for _ in range(60)]
    armed_at = [k for k, x in enumerate(recs) if x.get("arm") is not None]
    assert armed_at and r.mcu.arms == arms_before + 1
    k = armed_at[0]
    assert recs[k]["arm_still"] is True  # the ARM went out on a measured stand
    assert any(x.get("arm_wait") == "not_standing" for x in recs[:k])  # and not while still rolling


def test_a_late_arm_answer_is_waited_for_not_refused():
    """Codex impl P2-4: the host's ARM pending is not a revoke."""
    r = Rig()
    r.mcu.arm_delay = 6  # 60 ms
    r.to_teleop()
    r.arm()
    assert r.bridge.phase == rt.READY and r.mcu.arms == 1
    assert not any(str(x.get("stop", "")).startswith("mcu_arm_refused") for x in r.recs)


def test_a_locked_board_is_never_armed():
    r = Rig(mcu_flags=StateFlag.DRIVERS_READY | StateFlag.OUTPUTS_LOCKED)
    r.to_teleop()
    r.arm()
    assert r.mcu.arms == 0 and r.arbiter.mode == "STOPPED"
    assert any(str(x.get("stop", "")).startswith("mcu_arm_refused") for x in r.recs)


# --- the output gate ------------------------------------------------------------------------------------------------

def test_a_drive_never_lives_past_the_teleop_deadline_or_the_lease():
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 1.0})
    a = r.arbiter
    written = r.host.drive_traffic()["written"]
    last = written[-1]
    assert last["nonzero"]
    assert last["expires_ns"] <= int(a.teleop["deadline"] * 1e9)
    assert last["expires_ns"] <= int((a.lease.renewed_mono + a.config.lease_timeout_s) * 1e9)


def test_released_deadman_holds_the_measured_steering():
    r = armed_rig()
    r.run(10, teleop={"speed_ratio": 0.0, "curvature_ratio": 1.0})  # presteer
    q_turned = r.mcu.q
    assert abs(q_turned) > 1e-3
    r.run(5, teleop={"speed_ratio": 0.0, "curvature_ratio": -1.0, "deadman": False})
    last = [m for _t, m in r.sent if isinstance(m, Drive)][-1]
    assert last.steering_rad == pytest.approx(r.bridge.reading.steering_rad, abs=1e-6)
    assert last.left_wheel_rad_s == 0.0


def test_a_port_refusal_disarms_and_goes_on_when_armed_again():
    r = armed_rig()
    from forklift_core.plant.port import PortResult

    r.port.command = lambda cmd, now_ns: PortResult("blocked", "outbox_full")
    rec = r.cycle(teleop={"speed_ratio": 1.0})
    assert rec["pause"] == "port_blocked:outbox_full" and r.arbiter.mode == "TELEOP" and not r.arbiter.armed
    r.port.command = RealPlantPort.command.__get__(r.port)
    r.cycle()
    assert any(isinstance(m, Disarm) for _t, m in r.sent)
    goes_on(r)


def test_an_unasked_backward_motion_cuts_a_forward_request():
    """Codex P1-1 / the core's rule: the encoder interval at a stand spans both directions at the bound; a rear that
    does not allow that bound stops a forward request (a hold), whatever the forward permission."""
    r = armed_rig(floor=lambda c, d, v: (1.0, "ok") if d > 0 else (0.0, "blocked_behind"))
    n = len(r.sent)
    recs = [r.cycle(teleop={"speed_ratio": 1.0}) for _ in range(5)]
    assert all(x.get("direction_cut") == "blocked_behind" for x in recs if x["target_mps"] != 0.0)
    assert any(x["target_mps"] != 0.0 for x in recs) and r.nonzero_sent(n) == []


def test_a_rear_that_allows_the_bound_lets_forward_go():
    r = armed_rig(floor=lambda c, d, v: (1.0, "ok") if d > 0 else (0.05, "near_behind"))
    n = len(r.sent)
    for _ in range(10):
        r.cycle(teleop={"speed_ratio": 1.0})
    assert r.nonzero_sent(n)


def test_no_truth_is_read(monkeypatch):
    from forklift_core.safety import truth_access

    def boom(*a, **k):
        raise AssertionError("truth read")

    monkeypatch.setattr(truth_access.SafetySpeed, "exact", classmethod(lambda cls, v: boom()))
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 1.0})
    assert r.nonzero_sent()


def test_an_operator_stop_in_the_cycle_the_mcu_stopping_is_first_seen_disarms_at_once():
    """Codex impl P1-3."""
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 1.0})
    r.mcu.deaf = True
    sent = {"done": False}

    def stop_when_stopping(rig):
        if not sent["done"] and rig.mcu.mode == Mode.STOPPING:
            rig.channels.message("c1", "op", {"t": "stop", "session_epoch": EPOCH, "request_id": "s3"})
            sent["done"] = True

    for _ in range(30):
        n = len(r.sent)
        rec = r.cycle(before=stop_when_stopping)
        if sent["done"]:
            break
    assert sent["done"] and r.bridge.mcu_wait is None and rec.get("disarm")
    assert any(isinstance(m, Disarm) for _t, m in r.sent[n:])


def test_a_steering_only_command_never_outlives_the_teleop_deadline():
    """Codex impl P2-5: a presteer at zero wheel speed is still an active teleop command."""
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 0.0, "curvature_ratio": 1.0})
    last = [m for _t, m in r.sent if isinstance(m, Drive)][-1]
    assert last.left_wheel_rad_s == 0.0 and abs(last.steering_rad) > 0.0
    deadline_ns = int(r.arbiter.teleop["deadline"] * 1e9)
    expiry = r.host.drive_traffic()["written"][-1]["expires_ns"]
    assert expiry <= deadline_ns


def test_the_direction_check_covers_the_curvature_the_steering_holds():
    """Codex impl P1-2: the rear is closed only on near-straight arcs; the target curvature is large but the
    steering still holds a small one -- the check must see it."""
    def floor(curvs, d, v):
        if d < 0 and any(abs(k) < 0.1 for k in curvs):
            return 0.0, "blocked_behind_straight"
        return 1.0, "ok"

    r = armed_rig(floor=floor)
    n = len(r.sent)
    recs = [r.cycle(teleop={"speed_ratio": 1.0, "curvature_ratio": 1.0}) for _ in range(5)]
    assert r.nonzero_sent(n) == [] and any(x.get("direction_cut") for x in recs)


def test_states_the_host_rejects_never_reach_the_speed():
    """Codex impl P2-7."""
    from dataclasses import replace

    r = armed_rig()
    last = r.bridge.samples[-1]
    bad = r.mcu.state()
    r.host.on_bytes(encode(replace(bad, boot_id=0), 1), r.now + 1)
    r.host.on_bytes(encode(replace(bad, mcu_time_us=last.state.mcu_time_us - 50_000), 1), r.now + 2)
    assert r.bridge.samples[-1] is last
    good = replace(bad, mcu_time_us=last.state.mcu_time_us + 10_000)
    r.host.on_bytes(encode(good, 1), r.now + 3)
    assert r.bridge.samples[-1].state == good  # an accepted one does arrive


@pytest.mark.parametrize("offset_ns,case", [(-1, "preempt"), (0, "hold"), (1, "hold"), (999_999, "hold"),
                                            (5_000_000, "follow")])
def test_a_teleop_command_steers_only_before_its_deadline(offset_ns, case):
    """Codex re-review P2: past the deadline the arbiter preempts; at it, or with less life than the link's 1 ms
    validity step, the old steering target is not renewed -- the steering is held where it is measured; with life
    left, it is followed and the frame's expiry stays within the deadline."""
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 0.0, "curvature_ratio": 1.0})
    a = r.arbiter
    nxt = r.now + 20 * MS  # the next cycle's time
    a.teleop["deadline"] = (nxt + offset_ns) / 1e9
    n = len(r.sent)
    rec = r.cycle(echo=True, teleop=None)
    drives = [m for _t, m in r.sent[n:] if isinstance(m, Drive)]
    if case == "preempt":
        # the arbiter preempts the missed deadline (its latch goes again at once on the confirmed stand): disarmed,
        # the MCU disarmed, no frame renews the old target
        assert not rec["armed"] and any(e.get("event") == "disarm" or e.get("reason") for e in a.events[-4:])
        assert any(isinstance(m, Disarm) for _t, m in r.sent[n:]) and drives == []
    elif case == "hold":
        assert r.bridge.holding and drives and rec.get("stop") is None
        assert drives[-1].steering_rad == pytest.approx(r.bridge.reading.steering_rad, abs=1e-9)
    else:
        assert not r.bridge.holding and drives and rec.get("stop") is None
        assert r.host.drive_traffic()["written"][-1]["expires_ns"] <= nxt + offset_ns


def test_the_final_output_after_a_stop_is_a_preempt_zero():
    r = armed_rig()
    r.mcu.extra_rate = 2.0  # past the 0.5 m/s limit
    for _ in range(100):  # the 0.5 m/s teleop cap (2026-12-08) takes longer to reach
        rec = r.cycle(teleop={"speed_ratio": 1.0})
        if rec.get("stop") == "overspeed":
            break
    out = rec["_out"]
    assert (out.mode, out.stop_kind, out.source, out.speed_mps, out.armed) == ("STOPPED", "preempt", "zero", 0.0,
                                                                                False)
    assert rec["mode"] == "STOPPED" and rec["armed"] is False


# --- the DISARM ping and the round-trip anchors (lead 2026-11-12) ----------------------------------------------------

def _frames_after(r, n):
    return [type(m).__name__ for _t, m in r.sent[n:]]


def test_no_ping_disarm_goes_out_after_the_arm_and_the_arm_is_not_revoked():
    """A ping queued but not yet written when the operator arms: it goes out ahead of the ARM (harmless on a disarmed
    MCU), never after it; no ping is made while the ARM is pending or armed; the ARM is not revoked."""
    r = Rig()
    r.to_teleop()
    for _ in range(40):  # wait until a ping is due, then let it queue without writing it
        if r.bridge.last_ping_ns is not None and r.now + 20 * MS - r.bridge.last_ping_ns >= r.bridge.PING_NS:
            break
        r.cycle()
    n = len(r.sent)
    rec = r.cycle(transmit=False)
    assert rec.get("ping") and [o.kind for o in r.host._outbox] == ["DISARM"]  # queued, unwritten
    r.say("arm")
    recs = [r.cycle() for _ in range(30)]
    frames = _frames_after(r, n)
    assert "Arm" in frames
    first_arm = frames.index("Arm")
    assert "Disarm" in frames[:first_arm] and "Disarm" not in frames[first_arm:], frames
    assert not any(x.get("ping") for x in recs if x["phase"] != "idle")
    assert r.bridge.phase == rt.READY and r.host.ready and r.mcu.arms == 1


def test_a_ping_in_the_cycle_before_the_arm_does_not_revoke_it():
    r = Rig()
    r.to_teleop()
    for _ in range(40):
        rec = r.cycle()
        if rec.get("ping"):
            break
    assert rec.get("ping")
    r.say("arm")  # the next cycle arms right after the ping went out
    r.run(25)
    assert r.bridge.phase == rt.READY and r.host.ready
    assert not any(str(x.get("stop", "")).startswith("mcu_") for x in r.recs)


def test_while_armed_the_drives_keep_the_anchor_fresh_without_pings():
    r = armed_rig()
    recs = [r.cycle(teleop={"speed_ratio": 0.5}) for _ in range(150)]  # 3 s
    assert not any(x.get("ping") for x in recs)
    delays = [x["delay_s"] for x in recs]
    assert all(d is not None and d < 0.03 for d in delays), max(d or 1 for d in delays)


def test_no_anchor_for_two_seconds_invalidates_the_speed_and_it_stands():
    """The MCU applies the DRIVEs but stops acknowledging them: after 2 s no anchor is recent enough -- no delay
    bound, no safety speed: it stands, disarmed, until the board acknowledges again and somebody arms."""
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 0.5})
    r.mcu.ack_frozen = True
    # the drift allowance a verified rate gives in operation (rho 0.001); the rig's wide TEST_RATE_RHO would let the
    # allowance cross the age before the anchors run out (no new anchor arrives to change it back)
    r.bridge.rate.range = (1 - rt.RATE_RHO_MAX, 1 + rt.RATE_RHO_MAX)
    r.bridge.rate.rho_max = r.bridge.delays.drift_max = rt.RATE_RHO_MAX
    t0 = r.now
    stopped_at = None
    for _ in range(200):
        rec = r.cycle(teleop={"speed_ratio": 0.5})
        if rec.get("pause"):
            stopped_at = r.now
            break
    assert rec["pause"] == "speed_invalid" and rec["speed_invalid"] == "no_delay_bound"
    assert 2.0e9 <= stopped_at - t0 <= 2.2e9
    assert any(isinstance(m, Disarm) for _t, m in r.sent[-5:])
    r.mcu.ack_frozen = False
    goes_on(r)


def test_an_older_state_after_a_reconnect_is_dropped_and_the_session_rechecked():
    """Codex re-review 7 P2: the host forgets its last STATE on a disconnect; the bridge keeps each boot's newest MCU
    time and drops an older STATE, and a lost link restarts the session check."""
    from dataclasses import replace

    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 0.5})
    newest = r.bridge.samples[-1]
    assert r.bridge.delays.verified
    r.host.disconnected(r.now)
    old = replace(newest.state, mcu_time_us=newest.state.mcu_time_us - 200_000)
    r.host.on_bytes(encode(old, 1), r.now + 1)  # the host takes it: it forgot its last STATE
    assert r.host.state == old and r.bridge.samples[-1] is newest and r.bridge.dropped_old >= 1
    r.cycle()
    assert not r.bridge.delays.verified  # a lost link: the session is checked again


def test_the_session_check_steps_far():
    r = Rig()
    r.cycle(echo=False)
    r.cycle(echo=False)
    a, b = r.bridge.delays._step
    assert rt.STEP_MIN <= (b - a) % 0x10000 <= 0x10000 - rt.STEP_MIN


# --- D5: rate guard, slow loop, records (docs/design/2026-11-15-d5-link-gap-mcu-time.md 3.11, 3.12, 10) -----------

def test_the_arm_waits_for_the_clock_rate_verdict():
    r = Rig(rate_rho=rt.RATE_RHO_MAX)  # the operating rho: tens of seconds of baseline
    r.to_teleop()
    r.arm()
    assert r.bridge.phase == rt.IDLE and r.recs[-1]["arm_wait"] == "clock_rate_unverified"
    assert not any(isinstance(m, Arm) for _t, m in r.sent) and r.bridge.rate.progress_s() is not None


def test_a_clock_out_of_range_refuses_the_arm_for_the_boot():
    r = Rig()
    r.mcu.clock_scale = 1.2
    r.to_teleop()
    r.arm()
    assert r.bridge.rate.verdict == rt.RATE_OUT and r.recs[-1]["arm_wait"] == "clock_rate"
    assert not any(isinstance(m, Arm) for _t, m in r.sent)


def test_a_rate_found_out_of_range_while_armed_disarms():
    r = armed_rig()
    r.mcu.clock_scale = 1.5
    for _ in range(400):
        rec = r.cycle(teleop={"speed_ratio": 0.3})
        if rec.get("stop") == "clock_rate":
            break
    assert rec.get("stop") == "clock_rate" and rec.get("disarm") == "clock_rate"
    r.run(3)
    assert any(isinstance(m, Disarm) for _t, m in r.sent[-5:]) and not r.host.authorized


def _late_cycle(r, extra_ms, **kw):
    """The bridge's cycle starts ``extra_ms`` late; the MCU kept sending meanwhile."""
    for _ in range(extra_ms // 10):
        r.now += 10 * MS
        r.mcu.advance(10_000)
        r.host.on_bytes(encode(r.mcu.state(), 1), r.now)
    return r.cycle(**kw)


def test_five_cycles_over_80_ms_within_a_second_make_the_armed_truck_stand():
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 0.3})
    recs = [_late_cycle(r, 30, teleop={"speed_ratio": 0.3}) for _ in range(12)]  # 50 ms each: 41 ended a survey (2026-12-23)
    assert not any(x.get("stop") for x in recs) and recs[-1]["cycle_gap_ms"] == pytest.approx(50.0)
    recs = [_late_cycle(r, 80, teleop={"speed_ratio": 0.3}) for _ in range(4)]
    assert not any(x.get("stop") for x in recs) and recs[-1]["cycle_gap_ms"] == pytest.approx(100.0)
    rec = _late_cycle(r, 80, teleop={"speed_ratio": 0.3})
    assert rec.get("pause") == "loop_slow" and r.arbiter.mode == "TELEOP" and not r.arbiter.armed
    goes_on(r)


def test_one_slow_cycle_is_carried_by_the_real_gap_not_stopped():
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 0.3})
    rec = _late_cycle(r, 60, teleop={"speed_ratio": 0.3})
    assert not rec.get("stop") and r.bridge._step_s() == pytest.approx(0.08)
    assert r.bridge._decision_gap_s() == pytest.approx(0.08)
    rec = _late_cycle(r, 280, teleop={"speed_ratio": 0.3})
    assert r.bridge._step_s() == pytest.approx(rt.SLEW_DT_MAX_S)


def test_the_cycle_record_tail_is_bounded():
    r = armed_rig()
    r.run(rt.RECORDS_TAIL + 30)
    assert len(r.bridge.records) == rt.RECORDS_TAIL


def test_a_disconnect_forgets_the_rate_and_the_anchors():
    r = armed_rig()
    lo, hi = r.bridge.rate.range
    assert r.bridge.rate.verdict == rt.RATE_VERIFIED
    assert r.bridge.delays.drift_max == pytest.approx(max(r.bridge.delays.base_drift, 1 - lo, hi - 1))
    r.bridge.on_disconnect()
    assert r.bridge.rate.verdict == rt.RATE_UNVERIFIED and not r.bridge.delays.verified
    assert r.bridge.delays.drift_max == r.bridge.delays.base_drift



def test_after_a_reconnect_nothing_moves_until_the_rate_is_verified_again_and_the_operator_rearms():
    """Codex impl review P1 (D5): between a reconnect and the new rate verdict the delay bound runs on premise A3's
    allowance -- the pre-D5 value -- but no DRIVE can move the truck then: the disconnect revoked the authorization,
    the output is zero outside READY, and a new arm waits for the verdict."""
    r = armed_rig()
    r.run(5, teleop={"speed_ratio": 0.5})
    before = len(r.sent)
    r.host.disconnected(r.now)
    r.bridge.on_disconnect()
    recs = r.run(1, teleop={"speed_ratio": 0.5}) and r.recs[-1:]
    for _ in range(10):
        recs.append(r.cycle(teleop={"speed_ratio": 0.5}))
    assert r.bridge.rate.verdict == rt.RATE_UNVERIFIED
    assert not r.nonzero_sent(before) and r.bridge.phase != rt.READY and not r.host.authorized
    assert all(x["applied_mps"] == 0.0 for x in recs)



def test_the_record_carries_the_teleop_age_and_the_consoles_own_state():
    """R2-3 (b): every cycle with an accepted teleop names how long ago it came and what the console said of itself
    (its send gap, whether its page was visible and focused) -- so a void can be put down to the console's pause."""
    r = armed_rig()
    client = {"vis": "visible", "focus": True, "gap_ms": 34.5}
    for _ in range(3):
        rec = r.cycle(teleop={"speed_ratio": 0.0, "client": client})
    assert rec["teleop_age_ms"] is not None and 0 <= rec["teleop_age_ms"] <= 30
    assert rec["teleop_client"] == client
    rec = r.cycle()  # no teleop this cycle: the age grows
    assert rec["teleop_age_ms"] >= 20
    rec = r.cycle(teleop={"speed_ratio": 0.0, "client": {"vis": "x", "focus": "yes", "gap_ms": -1, "extra": 1}})
    assert rec["teleop_client"] == {"vis": None, "focus": None, "gap_ms": None}  # cleaned, never trusted as is


def test_a_teleop_without_a_client_field_still_drives():
    r = armed_rig()
    rec = r.cycle(teleop={"speed_ratio": 0.0})
    assert rec["teleop_client"] is None and rec["teleop_age_ms"] is not None


def test_delay_terms_add_up_to_the_bound():
    from forklift_core.live.real_teleop import DelayBound
    from forklift_core.mcu_link.messages import FaultFlag, McuState, Mode, RejectReason, StateFlag
    from forklift_core.plant.bringup import Sample

    db = DelayBound()
    # two anchors (offset, receipt, MCU time, bound, boot) in reach; the second gives the smaller bound
    db._anchors = [(5_000_000, 1_000_000_000, 995_000_000, 12_000_000, 7),
                   (6_000_000, 1_010_000_000, 1_004_000_000, 9_000_000, 7)]
    st = McuState(1_020_000, 7, 1, 0, Mode.ARMED, RejectReason.NONE, FaultFlag(0), 0, 0, 0.0, 0.0, 0.0, 0.0,
                  (0, 0, 0, 0), (0, 0, 0, 0), (0xC0,) * 4, 0, 0, StateFlag.DRIVERS_READY | StateFlag.ZERO_SEEN)
    smp = Sample(1_030_000_000, st)
    t = db.terms(smp)
    assert t["anchors"] == 2 and t["anchor_bound_ms"] == 9.0 and t["anchor_age_ms"] == 20.0
    # the terms are rounded to the microsecond for the record
    assert abs(t["anchor_bound_ms"] + t["offset_diff_ms"] + t["drift_ms"] - db.delay_s(smp) * 1e3) < 2e-3
    assert DelayBound().terms(smp) is None
    before = (list(db._anchors), db.drift_max, db.delay_s(smp))
    db.terms(smp)
    assert (list(db._anchors), db.drift_max, db.delay_s(smp)) == before  # reading the terms changes nothing


def test_recording_the_delay_terms_changes_no_decision_and_no_frame(monkeypatch):
    """The diagnostics only add a record field: two identical armed runs, one with the terms switched off, send the
    same frames and record the same values (lead 2026-11-16: the diagnostics PR must not move a judgement)."""
    def drive(rig):
        for i in range(40):
            rig.cycle(teleop={"speed_ratio": 1.0 if i < 30 else 0.0})
        return rig

    a = drive(armed_rig())
    monkeypatch.setattr(rt.DelayBound, "terms", lambda self, sample: None)
    b = drive(armed_rig())
    assert [m for _t, m in a.sent] == [m for _t, m in b.sent]
    strip = [{k: v for k, v in x.items() if k != "delay_terms"} for x in a.recs]
    assert strip == [{k: v for k, v in x.items() if k != "delay_terms"} for x in b.recs]
    assert any("delay_terms" in x for x in a.recs) and not any(x.get("delay_terms") for x in b.recs)


# --- the real truck's safety watch (docs/design/2026-11-16-real-safety-watch.md) ---------------------------------

def _watch():
    from forklift_core.safety.real_watch import SafetyWatch, load_watch_config
    cfg = load_watch_config(REPO / "config" / "real" / "safety_watch.yaml")
    return SafetyWatch(cfg, wheel_radius_m=VEH.wheel_radius_m)


def test_the_watch_never_trips_in_normal_teleop_with_turns_and_reversal():
    r = armed_rig(watch=_watch())
    for k in range(150):
        cmd = {"speed_ratio": 1.0, "curvature_ratio": 1.0 if 40 <= k < 80 else 0.0}
        if k >= 100:
            cmd = {"speed_ratio": -1.0, "curvature_ratio": -1.0}
        r.cycle(teleop=cmd)
    assert not [x for x in r.recs if (x.get("watch") or {}).get("trip")], r.recs[-1]
    assert r.arbiter.mode == "TELEOP" and r.nonzero_sent()


def test_a_held_overcurrent_stops_disarms_and_is_counted():
    r = armed_rig(watch=_watch())
    r.run(10, teleop={"speed_ratio": 1.0})
    r.mcu.current_ma = (6500, 500, 200, 0)
    short = r.run(20, teleop={"speed_ratio": 1.0})  # 0.4 s: under the hold
    assert short.get("stop") is None and "watch_current" in short["watch"]["pending"]
    for _ in range(10):
        rec = r.cycle(teleop={"speed_ratio": 1.0})
        if rec.get("stop"):
            break
    assert rec["stop"] == "watch_current" and rec["watch"]["trip"] == "watch_current"
    assert rec["watch"]["counts"] == {"watch_current": 1} and rec["watch"]["current_channel"] == 0
    n = len(r.sent)
    r.run(5, teleop={"speed_ratio": 1.0})
    assert r.arbiter.mode == "STOPPED" and r.nonzero_sent(n) == []
    assert any(isinstance(m, Disarm) for _t, m in r.sent)


def test_a_current_under_the_limit_never_stops():
    r = armed_rig(watch=_watch())
    r.mcu.current_ma = (2900, 2900, 2900, 2900)
    r.run(80, teleop={"speed_ratio": 1.0})
    assert r.arbiter.mode == "TELEOP" and not any(x.get("stop") for x in r.recs)


def test_one_wheel_that_does_not_turn_warns_on_the_wheel_watch_and_keeps_driving():
    """User 2026-12-05 (lead item 5): the wheel watch warns and records, it does not stop the truck."""
    r = armed_rig(watch=_watch())
    r.mcu.stuck = 0
    r.run(80, teleop={"speed_ratio": 1.0})
    warned = [x for x in r.recs if (x.get("watch") or {}).get("warn") == "watch_wheel"]
    assert warned and warned[0]["watch"]["wheel"] == 0 and warned[0]["watch"]["counts"]["watch_wheel"] >= 1
    assert not any(x.get("stop") for x in r.recs) and r.arbiter.mode == "TELEOP"
    n = len(r.sent)
    r.run(5, teleop={"speed_ratio": 1.0})
    assert r.nonzero_sent(n)


def test_a_stuck_wheel_with_a_held_overcurrent_still_stops_on_the_current_watch():
    r = armed_rig(watch=_watch())
    r.mcu.stuck = 0
    r.run(10, teleop={"speed_ratio": 1.0})
    r.mcu.current_ma = (6500, 500, 200, 0)
    for _ in range(60):
        rec = r.cycle(teleop={"speed_ratio": 1.0})
        if rec.get("stop"):
            break
    assert rec["stop"] == "watch_current" and r.arbiter.mode == "STOPPED"


def test_without_a_watch_nothing_is_recorded():
    r = armed_rig()
    r.mcu.current_ma = (9000, 0, 0, 0)
    r.run(60, teleop={"speed_ratio": 1.0})
    assert not any("watch" in x for x in r.recs) and r.arbiter.mode == "TELEOP"


def test_an_invalid_current_sense_state_earlier_in_the_cycle_still_resets_the_hold():
    """Codex impl r1 #2 (plan 2026-12-11-fw-minimal-stops 2): the watch judges the cycle's newest STATE, but an older
    one of the same cycle reporting CURRENT_SENSE_INVALID (the bridge's on_state calls note_state) is not judged and
    restarts the hold -- a flapping sense never adds up a hold across its invalid samples."""
    from types import SimpleNamespace
    from forklift_core.mcu_link.messages import FaultFlag
    r = armed_rig(watch=_watch())
    r.run(10, teleop={"speed_ratio": 1.0})
    r.mcu.current_ma = (6500, 500, 200, 0)
    invalid = SimpleNamespace(fault_flags=int(FaultFlag.CURRENT_SENSE_INVALID))
    for _ in range(60):  # 1.2 s, over twice the hold
        r.bridge.note_state(invalid)
        rec = r.cycle(teleop={"speed_ratio": 1.0})
        assert rec.get("stop") is None, rec
    # without the invalid STATEs the hold runs out and the watch stops as before
    for _ in range(40):
        rec = r.cycle(teleop={"speed_ratio": 1.0})
        if rec.get("stop"):
            break
    assert rec["stop"] == "watch_current"


# --- the wheels' split behind the loose link (2026-12-22: three current stops at full lock) --------------------------

class EndedMcu(FakeMcu):
    """The mechanism ends at +-36 deg, whatever angle is asked."""

    def receive(self, msg, seq):
        super().receive(msg, seq)
        self.q = max(-math.radians(36.0), min(math.radians(36.0), self.q))


def _split_rig():
    from forklift_core.plant import steer_link

    r = armed_rig(mcu=EndedMcu())
    r.bridge.wheel_split = steer_link.WheelSplit(steer_link.load(use="loose"), VEH.steering.wheelbase_m)
    return r


def _rolled(m):
    left, right = m.left_wheel_rad_s * VEH.wheel_radius_m[0], m.right_wheel_rad_s * VEH.wheel_radius_m[1]
    return 2 * (right - left) / ((left + right) * VEH.track_m), (left + right) / 2


@pytest.mark.parametrize("side", (1.0, -1.0))
def test_at_full_lock_the_wheels_are_asked_for_the_turn_the_truck_makes(side):
    """The counts of the open-loop drives at full lock rolled about 0.55 1/m; the commanded angle asks about 1.5."""
    asked = {}
    for name, r in (("command", armed_rig(mcu=EndedMcu())), ("split", _split_rig())):
        for _ in range(150):
            rec = r.cycle(teleop={"speed_ratio": 1.0, "curvature_ratio": side})
        m = r.nonzero_sent()[-1]
        asked[name] = (*_rolled(m), m.steering_rad, rec.get("wheel_split_inv_m"))
    assert side * asked["command"][0] > 1.3 and asked["command"][3] is None
    assert 0.45 <= side * asked["split"][0] <= 0.551
    assert asked["split"][1] == pytest.approx(asked["command"][1], rel=0.02)  # the same speed of the axle's middle
    assert asked["split"][2] == asked["command"][2]  # and the same steering
    assert asked["split"][3] == pytest.approx(asked["split"][0], abs=1e-3)


def test_straight_on_the_split_stays_small_and_a_missing_steering_leaves_the_commands():
    r = _split_rig()
    for _ in range(60):
        r.cycle(teleop={"speed_ratio": 1.0, "curvature_ratio": 0.0})
    assert abs(_rolled(r.nonzero_sent()[-1])[0]) < 0.06  # the table's own offset at motor 0
    assert r.bridge.wheel_split.curvature(None) is None and r.bridge.wheel_split.curvature(math.nan) is None


# --- stops that pass (keep-going audit A2) -----------------------------------------------------------------------

def _silent(r, ms, **kw):
    """The board is not heard and hears nothing for ``ms``: the cable, or the Jetson late."""
    out = []
    for _ in range(ms // 20):
        r.now += 20 * MS
        r.mcu.advance(20_000)
        r.host.tick(r.now)
        r._pump()
        r.echo()
        out.append(r.bridge.cycle(r.now))
        r.recs.append(out[-1])
        while (f := r.host.next_frame(r.now)) is not None:
            r.host.frame_written(f, r.now)
    return out


@pytest.mark.parametrize("ms", (60, 100, 300, 1000, 9000, 15_000, 60_000))
def test_a_link_lost_for_a_while_stops_the_truck_and_it_goes_on_when_the_link_is_back(ms):
    """One STATE's wait to a minute, over the ten seconds after which a truck not seen standing was a failed stop:
    the board ends its own outputs, nobody presses, the driver's ``arm`` starts it again."""
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    _silent(r, ms)
    assert r.arbiter.mode == "TELEOP" and not any(x.get("stop") for x in r.recs), [x.get("stop") for x in r.recs][-3:]
    if ms >= 300:
        assert r.mcu.mode in (Mode.STOPPING, Mode.DISARMED) and not r.arbiter.armed and r.bridge.paused is not None
    arms = r.mcu.arms
    r.run(30)
    assert r.mcu.arms == arms  # it waits for whoever drives: the bridge never arms by itself
    if not r.arbiter.armed:
        goes_on(r)


def test_a_gap_in_the_states_over_before_the_next_cycle_goes_on_too():
    """Codex: 60 ms without a STATE, the board still ARMED on its last DRIVE, the link fresh again in the same read."""
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    r.now += 60 * MS
    r.mcu.advance(60_000)
    rec = r.cycle(teleop={"speed_ratio": 0.5})
    assert not r.host.authorized and not rec.get("stop") and rec["pause"], rec
    assert r.arbiter.mode == "TELEOP" and not r.arbiter.armed
    goes_on(r)


def _board_expires(r, extra=FaultFlag(0)):
    """The board's own end for want of commands: only the outgoing half is lost, its STATEs keep coming."""
    r.mcu.deaf, r.mcu.expiry_faults = True, FaultFlag.COMMAND_TIMEOUT | extra
    for _ in range(40):
        r.cycle(teleop={"speed_ratio": 0.5} if r.arbiter.armed else None)
    r.mcu.deaf = False


def test_the_boards_command_timeout_goes_on_by_itself():
    """User 2026-12-24: the commands late once, the board stops at once as before; when it is well again the truck
    goes on without a person."""
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    _board_expires(r)
    assert r.arbiter.mode == "TELEOP" and not r.arbiter.armed and not any(x.get("stop") for x in r.recs)
    assert r.bridge.paused["why"].startswith("mcu_stopping")
    goes_on(r)


@pytest.mark.parametrize("bit", (FaultFlag(0), FaultFlag.OVERCURRENT_L))
def test_the_lease_run_out_in_the_cycle_the_board_timed_out_locks_nobody_out(bit):
    """Whoever drives silent past the lease (an explorer's process standing still): the board's timeout and the lease's
    end came in one cycle, and that was STOPPED -- a person's -- where the lease is kept and offered again."""
    from dataclasses import replace

    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    r.mcu.deaf, r.mcu.expiry_faults = True, FaultFlag.COMMAND_TIMEOUT | bit

    def expires(r):
        if r.host.state.mode == Mode.STOPPING and r.arbiter.lease is not None:
            r.arbiter.lease = replace(r.arbiter.lease, renewed_mono=-1e9)

    while r.arbiter.lease is not None:
        r.cycle(echo=False, teleop={"speed_ratio": 0.5}, before=expires)
    r.mcu.deaf = False
    assert not r.arbiter.armed and r.recs[-1].get("stop" if bit else "pause") == "mcu_stopping", r.recs[-1]
    r.run(60)
    assert r.arbiter.mode == ("STOPPED" if bit else "PAUSED")


@pytest.mark.parametrize("bit", (FaultFlag.OVERCURRENT_L, FaultFlag.DRIVER_FAULT_R, FaultFlag.ESTOP_INPUT,
                                 FaultFlag.STEER_OUT_OF_RANGE, FaultFlag.CYCLE_OVERRUN))
def test_a_stop_of_the_boards_own_beside_the_timeout_stays_a_persons(bit):
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    _board_expires(r, bit)
    assert r.arbiter.mode == "STOPPED" and r.bridge.paused is None


@pytest.mark.parametrize("mode", (Mode.ESTOP, Mode.FAULT))
def test_an_estop_or_a_fault_while_it_waits_makes_it_a_persons(mode):
    """The link lost, then the button pressed: released, the truck does not leave by itself."""
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    _silent(r, 400)
    assert r.arbiter.mode == "TELEOP"
    r.mcu.mode, r.mcu.faults = mode, FaultFlag.ESTOP_INPUT if mode == Mode.ESTOP else FaultFlag.OVERCURRENT_L
    r.run(3)
    assert r.arbiter.mode == "STOPPED"
    r.mcu.mode, r.mcu.faults = Mode.DISARMED, FaultFlag(0)
    r.run(60)
    assert r.arbiter.mode == "STOPPED"


def test_the_operators_stop_while_it_waits_is_kept():
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    _silent(r, 400)
    r.say("stop")
    r.run(60)
    assert r.arbiter.mode == "STOPPED" and r.bridge.paused is None
    r.arm()
    assert not r.arbiter.armed


def test_the_bridges_hold_stands_it_whatever_arms_and_lifts_with_the_hold():
    """The goto's page away (``hold_for``): disarmed at once, an arm meanwhile is taken back, then as any pause."""
    r = armed_rig()
    r.run(20, teleop={"speed_ratio": 0.5})
    r.bridge.hold_for = "goto_watch_lost"
    rec = r.cycle(teleop={"speed_ratio": 0.5})
    assert rec["pause"] == "goto_watch_lost" and r.arbiter.mode == "TELEOP" and not r.arbiter.armed
    r.run(100)
    n = len(r.sent)
    r.say("arm")
    r.run(60, teleop={"speed_ratio": 0.5})
    assert r.nonzero_sent(n) == [] and not r.arbiter.armed
    r.bridge.hold_for = None
    goes_on(r)


def test_the_pause_is_told_and_so_is_the_going_on():
    from forklift_core.live import stop_why

    def line(**kw):
        return stop_why.why_view(mcu_mode=Mode.DISARMED, fault_flags=0, mode="TELEOP", stop=None, arm_wait=None, **kw)

    assert "스스로 이어 갑니다" in line(pause=("mcu_link", "auto"))["text"]
    assert "무장하면 이어 갑니다" in line(pause=("mcu_link", "hand"))["text"]
    assert line(pause=("mcu_link", "resumed"))["text"].startswith("통신이 돌아와 다시 출발합니다")
    assert line(pause=("steering_invalid", "resumed"))["text"].startswith("다시 출발합니다")
    assert line(pause=None) is None
