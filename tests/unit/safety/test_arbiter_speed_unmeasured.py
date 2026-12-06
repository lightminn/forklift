"""Teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md 2.3): a fresh MCU STATE whose speed is not
measured is feedback when ``speed_unmeasured_ok`` (the bridge's DEGRADE); the stand is never confirmed then, the
entry and the rearm take the ``speed_unmeasured`` waiver, and a returning measurement starts the stop history anew.
Off (every other user): exactly as before."""

import itertools

from forklift_core.mission.commands import Context, MissionCommands
from forklift_core.safety.arbiter import Arbiter, ArbiterConfig, Feedback

EPOCH = 7
DT = 1 / 120
SAFE = {"load": {"loaded": False}, "fork_in_pocket": {"value": False}, "near": None,
        "frame": {"hold": "none", "slam": True}, "mission": {"phase": "observe"}}


class Rig:
    def __init__(self, ok=True):
        counter = itertools.count(1)
        self.m = MissionCommands()
        self.a = Arbiter(EPOCH, ArbiterConfig(speed_unmeasured_ok=ok), lambda: f"tok{next(counter)}", mission=self.m)
        self.t = 0.0
        self.speed = 0.0
        self.measured = True
        self.a.connect("op", 0.0)
        reply = self.a.handle("op", {"t": "lease_request", "request_id": "L", "session_epoch": EPOCH}, 0.0)
        self.lease = reply["lease_id"]
        self.n = itertools.count()

    def msg(self, kind, **fields):
        return {"t": kind, "request_id": f"r{next(self.n)}", "session_epoch": EPOCH, "lease_id": self.lease,
                "control_gen": self.a.control_gen, **fields}

    def cycle(self, *msgs, feedback=True):
        self.t += DT
        a = self.a
        a.tick(self.t)
        a.handle("op", {"t": "echo", "session_epoch": EPOCH, "lease_id": self.lease,
                        "echo": {"state_seq": a.ticks.state_seq, "token": a.ticks._sent[a.ticks.state_seq][0]}},
                 self.t)
        fb = Feedback(self.t, self.speed if self.measured else None, speed_measured=self.measured)
        a.observe(self.t, fb if feedback else None)
        out = [a.handle("op", msg, self.t) for msg in msgs]
        a.resolve(self.t, self.m.apply(self.t, Context(stop_kind=a.mission_context(self.t))))
        self.out = a.step(self.t, SAFE, (0.0, 0.0))
        return out

    def run(self, seconds, **kw):
        for _ in range(int(round(seconds / DT))):
            self.cycle(**kw)


def test_an_unmeasured_speed_is_feedback_with_the_setting_and_the_stand_stays_unconfirmed():
    r = Rig()
    r.measured = False
    r.run(0.5)
    a = r.a
    assert a.feedback_ok and not a.stop_confirmed and a.speed_unmeasured
    assert a.stand_waiver() == "speed_unmeasured"
    (reply,) = r.cycle(r.msg("mode_request", to="TELEOP"))
    assert reply["t"] == "ack" and a.mode == "TELEOP"
    assert any(e.get("event") == "stand_unmeasured" for e in a.events)
    assert not a._stand_unconfirmed  # the lower-only waiver's drive hold is not taken
    r.run(0.2)
    assert r.out.policy.drive_allowed and r.out.policy.reason != "speed_unmeasured"
    assert a.preempt_latch is None


def test_without_the_setting_an_unmeasured_speed_is_no_feedback_as_before():
    r = Rig(ok=False)
    r.run(0.5)
    r.cycle(r.msg("mode_request", to="TELEOP"))
    assert r.a.mode == "TELEOP"
    r.measured = False
    r.cycle()
    assert not r.a.feedback_ok and r.a.preempt_latch == "no_feedback" and not r.a.speed_unmeasured
    assert r.a.stand_waiver() is None


def test_no_not_stopped_fault_while_unmeasured_and_the_count_restarts_with_the_measurement():
    r = Rig()
    r.cycle(r.msg("mode_request", to="PAUSED"))
    r.measured = False
    r.run(11.0)  # past not_stopped_s, never measured
    assert r.a.mode == "PAUSED" and r.a.stopping_since is None
    r.measured, r.speed = True, 0.3  # measured again, moving: the 10 s count starts now
    r.run(9.0)
    assert r.a.mode == "PAUSED"
    r.run(1.5)
    assert r.a.mode == "STOPPED" and r.a.events[-1]["reason"] == "not_stopped"


def test_a_returning_measurement_needs_a_fresh_stand():
    r = Rig()
    r.run(0.5)
    assert r.a.stop_confirmed
    r.measured = False
    r.run(0.5)
    r.measured = True
    r.cycle()
    assert not r.a.stop_confirmed  # the history from before the unmeasured stretch is not used
    r.run(0.5)
    assert r.a.stop_confirmed


def test_a_rearm_takes_the_unmeasured_waiver():
    r = Rig()
    r.cycle({"t": "stop", "request_id": "S1"})
    assert r.a.mode == "STOPPED"
    r.measured = False
    r.run(0.2)
    (reply,) = r.cycle(r.msg("rearm"))
    assert reply["t"] == "ack" and r.a.mode == "PAUSED"
    assert r.a.events[-1] == {"t": r.t, "event": "stand_unmeasured", "reason": "rearm"}


def test_a_no_feedback_latch_is_released_by_the_unmeasured_waiver_without_the_lower_only_hold():
    r = Rig()
    r.run(0.5)
    r.cycle(r.msg("mode_request", to="TELEOP"))
    r.cycle(feedback=False)
    assert r.a.preempt_latch == "no_feedback"
    r.measured = False
    r.cycle()
    assert r.a.preempt_latch is None and not r.a._stand_unconfirmed
    released = [e for e in r.a.events if e.get("event") == "latch_released"]
    assert released[-1]["stand_waiver"] == "speed_unmeasured"
