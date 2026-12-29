"""The autonomous transport without the lift's encoder (docs/plans/2026-12-17-lift-by-drive-time.md 4) on the fake
truck: the forks' true height is the fake's own, never read by the loop."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

import real_loop_rig
from forklift_core.live.real_loop import lift_of
from forklift_core.live.timed_lift import TimedLift
from forklift_core.mcu_link.messages import Drive, FaultFlag, Mode
from forklift_core.plant.lift_timed import LiftTimedTable
from real_loop_rig import FreshMcu, Rig

TABLE = LiftTimedTable(up_mps=0.04, down_mps=0.05, top_m=0.28, start_delay_s=0.1)


class OpenLoopMcu(FreshMcu):
    """A board whose lift sensor does not read: no target is followed, a press runs the motor for at most 3 s."""

    up, down, reads_until_us, cut_low_s, cut_up_s = 1.0, 1.0, None, None, None
    way, on_us, off, duty = 0, 0, False, 0.0
    least = 0.0  # the forks go down no further: the floor, or a support under them

    def receive(self, msg, seq):
        super().receive(msg, seq)
        if isinstance(msg, Drive) and self.mode == Mode.ARMED and msg.arm_gen == self.gen:
            way = 1 if msg.lift_raise else -1 if msg.lift_lower else 0
            if way and (msg.left_wheel_rad_s or msg.right_wheel_rad_s):
                raise AssertionError("a press with the wheels turning")
            if way != self.way:
                self.way, self.on_us, self.off = way, 0, False
            self.duty = float(msg.lift_m) if way else 0.0

    @property
    def reads(self):
        return self.reads_until_us is not None and self.t_us < self.reads_until_us

    def advance(self, dt_us):
        before = self.lift
        super().advance(dt_us)
        if self.reads:
            return  # the target is followed, as with the encoder
        self.lift = before
        if self.mode != Mode.ARMED or self.deadline_us is None or self.t_us > self.deadline_us:
            self.way = 0
        if self.way and not self.off:
            if self.on_us >= 100_000:
                v = TABLE.up_mps * self.up if self.way > 0 else -TABLE.down_mps * self.down
                self.lift = max(self.least, self.lift + v * dt_us / 1e6)
            self.on_us += dt_us
            cut_s = self.cut_low_s if self.way < 0 else self.cut_up_s
            self.off = self.on_us >= 3_000_000 or (cut_s is not None and self.on_us >= cut_s * 1e6)

    def state(self):
        st = super().state()
        if self.reads:
            return st
        h = 0 if not self.way or self.off else round(self.way * max(abs(self.duty), 0.06) * 1e4)
        return replace(st, lift_m=math.nan, fault_flags=FaultFlag(int(st.fault_flags)) | FaultFlag.LIFT_SENSOR_INVALID,
                       duty_e4=(*st.duty_e4[:3], h))


def rig(monkeypatch, counted=0.0, rig_args=None, **mcu):
    """``counted``: the height the estimate stands at, the forks on the floor (a last mission stopped with them up)."""
    monkeypatch.setattr(real_loop_rig, "FreshMcu", OpenLoopMcu)
    r = Rig(**(rig_args or dict(frames=True, operator="confirm_all", full_transport=True)))
    for k, v in mcu.items():
        setattr(r.mcu, k, v)
    r.loop.timed_lift = TimedLift(TABLE)
    r.loop.timed_lift.est.set_height(counted)
    r.port.lift_of = lambda state: lift_of(r.loop, state)
    hooks = object.__getattribute__(r.core.hooks, "_base")
    hooks._lift_m = lambda: math.nan if r.host.state is None else lift_of(r.loop, r.host.state)  # noqa: SLF001
    hooks._lift_drive = r.loop.lift_drive  # noqa: SLF001
    r.permit.lift_estimated = lambda: r.loop.timed_lift.active
    r.start()
    return r


def run(r, limit=20000):
    """Every tick's (phase, true height), to the mission's end."""
    r.submit()
    seen = []
    for _ in range(limit):
        rec = r.tick()
        seen.append((r.core.ms.phase, r.mcu.lift, rec))
        if r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"):
            return seen
    raise AssertionError(f"not over: {r.core.ms.phase} {r.loop.records[-1]}")


@pytest.mark.parametrize("up,down", [(1.0, 1.0), (1.15, 0.85), (0.85, 1.15), (0.85, 0.85)])
def test_the_transport_ends_without_the_encoder_and_with_speeds_off_by_15_percent(monkeypatch, up, down):
    r = rig(monkeypatch, up=up, down=down)
    seen = run(r)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [kind for kind, _ in r.asked] == ["lifted", "settled", "withdrawn"]
    target = r.core.options.scenario.lift_height_m if hasattr(r.core.options.scenario, "lift_height_m") else None
    carried = [h for p, h, _ in seen if p == "transport"]
    assert min(carried) > 0.04 and max(carried) - min(carried) < 1e-9, target  # raised, and nothing ran on the way
    assert max(h for p, h, _ in seen if p in ("withdraw", "settle", "return_home")) < 0.005  # on the floor to leave
    assert r.loop.lift_view()["height_m"] == 0.0


def test_the_encoder_lost_on_the_way_goes_on_from_the_height_last_read(monkeypatch):
    r = rig(monkeypatch, reads_until_us=10**12)
    r.submit()
    for _ in range(20000):
        r.tick()
        if r.core.ms.phase == "transport":
            break
    assert r.loop.timed_lift.active is False and r.loop.lift_view() is None
    at = r.mcu.lift
    r.mcu.reads_until_us = r.mcu.t_us
    for _ in range(20000):
        r.tick()
        if r.core.commands.status != "running":
            break
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert at > 0.04 and r.mcu.lift < 0.005 and r.loop.timed_lift.lost


def test_a_lowering_the_board_ends_early_is_left_to_the_operator(monkeypatch):
    r = rig(monkeypatch, cut_low_s=0.15)
    warned = []
    r.loop.events = lambda row: warned.append(row)
    seen = run(r)
    assert "settled" in [kind for kind, _ in r.asked]
    assert r.mcu.lift > 0.012 and not any(p == "withdraw" for p, _, _ in seen)  # they saw it still up: not pulled out
    assert any(w.get("kind") == "lift_drive_short" for w in r.loop.warnings) or \
        any(w.get("kind") == "lift_drive_short" for w in warned)


def test_a_lowering_cut_by_late_maps_goes_on_to_the_floor(monkeypatch):
    """HIL 1166799 (2026-12-23): the obstacle map late 20 times in the lowering, each wait cut a press and was counted;
    the drive ended with the pallet 12 cm up and the forks were pulled out of it."""
    r = rig(monkeypatch)
    ready = r.loop._ready  # noqa: SLF001

    def late(now, stage, **k):
        why = ready(now, stage, **k)
        held = r.core.ms.phase == "lower" and r.now % 500_000_000 >= 400_000_000  # 0.1 s in every 0.5
        return "wait:layer_overdue" if why is None and held else why

    r.loop._ready = late  # noqa: SLF001
    seen = run(r)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert max(h for p, h, _ in seen if p in ("withdraw", "settle", "return_home")) < 0.005
    assert sum(1 for (_, _, a), (_, _, b) in zip(seen, seen[1:]) if a.branch != "wait" and b.branch == "wait"
               and b.phase == "lower") > 5, "too few waits to have cut the presses the old count allowed"


def test_a_raise_whose_stand_closes_holds_its_press_too(monkeypatch):
    """Codex 2026-12-23 r1 P2: the raise's and the settle's own stand ends the press as any wait does."""
    r = rig(monkeypatch)
    r.submit()
    while not (r.loop.timed_lift._drive or {}).get("ran"):  # noqa: SLF001
        r.tick()
    d = r.loop.timed_lift._drive  # noqa: SLF001
    r.core.ms.phase = "raise_pick"
    for open_, held in ((True, False), (False, True)):
        d["held"] = False
        r.core.state["raise_pick"] = {"open": open_}
        r.loop._timed_lift_frame(r.loop._t(r.now))  # noqa: SLF001
        assert d["held"] == held


def test_forks_that_never_rose_are_not_called_lifted(monkeypatch):
    r = rig(monkeypatch, up=0.0)
    seen = run(r)
    assert ("lifted" in [k for k, _ in r.asked]) and not any(p in ("extract", "transport") for p, _, _ in seen)


def lose(r, phase, height):
    """The mission to ``phase``, then the encoder gone with ``height`` as its last reading."""
    r.submit()
    for _ in range(20000):
        r.tick()
        if r.core.ms.phase == phase and (phase != "insert" or r.core.cargo.relation == "constrained"):
            break
    r.mcu.lift = r.mcu.lift_target = height
    r.tick(3)
    r.mcu.reads_until_us = r.mcu.t_us
    return len(r.transport.sent)


def test_no_press_goes_out_inside_the_pocket(monkeypatch):
    """Codex PR 3 round 1 P1: 4.9 mm read when the encoder went in the insert lowered the forks in the pocket."""
    r = rig(monkeypatch, reads_until_us=10**12)
    k = lose(r, "insert", 0.0049)
    for _ in range(3000):
        r.tick()
        if r.core.ms.phase != "insert":
            break
    assert r.core.ms.phase == "lift" and r.loop.timed_lift.active
    assert not any(m.lift_raise or m.lift_lower for m in r.loop_drives(k)[:-3])


def test_the_forks_are_never_raised_while_setting_down(monkeypatch):
    """Codex PR 3 round 1 P1: a last reading a little under 0 in the lowering raised the forks."""
    r = rig(monkeypatch, reads_until_us=10**12)
    k = lose(r, "lower", -0.0049)
    for _ in range(20000):
        r.tick()
        if r.core.commands.status != "running":
            break
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert not any(m.lift_raise for m in r.loop_drives(k))


def test_a_raise_that_goes_nowhere_still_asks_the_operator(monkeypatch):
    """Codex PR 3 round 1 P2: the drive's end opens the question (plan 4), with the estimate as it is."""
    r = rig(monkeypatch)
    monkeypatch.setattr(OpenLoopMcu, "state", (lambda inner: lambda self: replace(inner(self), duty_e4=(0, 0, 0, 0)))(
        OpenLoopMcu.state))
    r.submit()
    for _ in range(20000):
        r.tick()
        if r.asked or r.core.commands.status != "running" and r.core.ms.phase == "lift":
            break
    assert r.asked and r.asked[0][0] == "lifted" and r.loop.timed_lift.short


def test_the_truck_rearms_and_carries_again_without_the_encoder(monkeypatch):
    """Codex PR 3 round 1 P2: the missing sensor's fault stands while DISARMED; the rearm refused it."""
    r = rig(monkeypatch)
    run(r)
    r.tick(100)
    assert r.permit.state == "LATCHED" and r.permit.rearm_refusal(r.now) != "mcu_faults"
    r.permit.lift_estimated = lambda: False
    assert r.permit.rearm_refusal(r.now) == "mcu_faults"


def test_a_start_counts_from_the_floor_whatever_the_last_mission_left(monkeypatch):
    """Codex PR 3 round 2 P1: a stop with the forks up, lowered by hand, then the next mission."""
    r = rig(monkeypatch, counted=0.08)
    r.loop.timed_lift._drive = {"goal": 0.08, "way": 1, "ended": True}  # noqa: SLF001
    run(r)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert any(m.lift_raise for m in r.loop_drives())


@pytest.mark.parametrize("counted", [0.0, 0.08])
def test_the_count_starting_again_is_not_a_lift_that_moved(monkeypatch, counted):
    """Codex PR 3 round 3: the zero moved under the operator's start check, and the mission ended before its ARM."""
    import test_real_loop_u3b2 as u

    r = rig(monkeypatch, counted=counted, rig_args=dict(real_requests=True, operating=True, no_depth=True))
    r.console_out.clear()
    r.loop.run_deadline_ns = r.now + int(1000 * 1e9)
    r.events = []
    r.loop.events = r.events.append
    pid, rev = u.register(r)
    u.bypass_d5(r)
    reply, _ = u.ask(r, "operator_start", pallet_id=pid, targets_revision=rev, register_serial=r.serial,
                     still_serial=u.still(r))
    assert reply["t"] == "ack", reply
    reply = u.submit(r, rev)
    assert reply["t"] == "ack", reply
    for _ in range(400):
        r.tick()
        if r.permit.state == "DRIVING" or r.core.commands.status not in ("accepted", "preparing", "running"):
            break
    assert r.permit.state == "DRIVING" and r.core.commands.status == "running", r.core.commands.end_reason
    assert r.loop.timed_lift.height_m == 0.0


# ---------------------------------------------------------------- docs/plans/2026-12-25-fewer-presses.md: the three
# questions answered by the vehicle itself where it can tell
def self_checked(monkeypatch, floor_amps=5.4, held_at=0.0, out=True, **mcu):
    plan = real_loop_rig.Plan()
    if out:  # the truck's own 0.55 m, not the rig's 0.30 m, which leaves the tips 7 cm in
        plan.withdraw = real_loop_rig.Path_(1.5, 0.95, -1)
        plan.return_home = real_loop_rig.Path_(0.95, 0.0, -1)
    r = rig(monkeypatch, rig_args=dict(plan=plan, frames=True, operator="confirm_all", full_transport=True,
                                       core_options={"real_transport_core": True}), **mcu)
    plain = OpenLoopMcu.state

    def state(self):
        s = plain(self)
        amps = 0.0 if not s.duty_e4[3] else floor_amps if self.way < 0 and self.lift <= max(held_at, self.least) else 0.6
        return replace(s, current_ma=(0, 0, 0, round(1000 * amps)))

    monkeypatch.setattr(OpenLoopMcu, "state", state)
    r.loop.self_checks = True
    object.__getattribute__(r.core.hooks, "_base")._operator = r.loop.operator_check  # noqa: SLF001
    r.told = []
    r.loop.events = lambda row: r.told.append(row) if row.get("t") == "self_check" else None
    return r


def until_asked_or_over(r, limit=20000):
    r.submit()
    waited, r.shown = 0, set()
    for _ in range(limit):
        r.tick()
        open_ = r.loop.real_status(r.now)["operator_request"]
        waited = waited + 1 if open_ is not None else 0
        r.shown |= set() if open_ is None else {open_["serial"]}
        if waited > 50 or r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"):
            return
    raise AssertionError(r.core.ms.phase)


def test_the_whole_job_asks_nobody(monkeypatch):
    r = self_checked(monkeypatch)
    until_asked_or_over(r)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete"), r.core.operator_open()
    assert [(e["kind"], e["how"]) for e in r.told] == [("lifted", "not_checked"), ("settled", "current"),
                                                       ("withdrawn", "distance")]
    assert r.mcu.lift < 0.005
    assert [c["how"] for c in r.loop.real_status(r.now)["self_checks"]] == ["not_checked", "current", "distance"]


def test_a_current_that_never_rises_is_lowered_once_more_and_then_the_person_is_asked(monkeypatch):
    r = self_checked(monkeypatch, floor_amps=0.6)
    until_asked_or_over(r)
    assert r.loop.real_status(r.now)["operator_request"]["kind"] == "settled"
    assert [(e["kind"], e["how"]) for e in r.told] == [("lifted", "not_checked"), ("settled", "again"), ("settled", "person")]
    assert r.shown == {r.told[-1]["serial"]}  # not for the moment before it was lowered again


def test_a_lowering_held_high_up_is_lowered_once_more_and_then_told_and_gone_on_from(monkeypatch):
    r = self_checked(monkeypatch, held_at=0.08)
    monkeypatch.setattr(OpenLoopMcu, "down", 1.0)
    until_asked_or_over(r)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete"), r.core.operator_open()
    assert [e["how"] for e in r.told] == ["not_checked", "again", "current_off", "distance"] and not r.shown
    assert r.told[2]["off_m"] > 0.05 and r.told[2]["on_m"] == 0.0


def test_forks_still_in_by_the_distance_are_the_persons_to_see(monkeypatch):
    r = self_checked(monkeypatch, out=False)
    until_asked_or_over(r)
    assert r.loop.real_status(r.now)["operator_request"]["kind"] == "withdrawn"


@pytest.mark.parametrize("stand, answer", [(("target",), "confirm"), (("residual", 13), None)])
def test_a_lift_encoder_that_reads_short_of_the_height_is_the_persons_to_see(monkeypatch, stand, answer):
    r = self_checked(monkeypatch)
    monkeypatch.setattr(r.loop, "lift_drive", lambda: None)
    r.core._operator["lift_memo"] = (1.0, stand)  # noqa: SLF001 -- as the raise's own judgement left it this tick
    assert r.loop._self_check({"kind": "lifted", "serial": 1, "mission_id": "M"}) == answer  # noqa: SLF001
    assert r.told[-1]["how"] == ("measured" if answer else "person")


def test_a_raise_that_ended_short_goes_on_once_before_the_person_is_asked(monkeypatch):
    """Codex 2026-12-29: too low over a high platform, the rest of the raise was never driven; the person was called at once."""
    r, tried = self_checked(monkeypatch), []
    drive = SimpleNamespace(short=True, height_m=0.17, error_m=0.02, landed_m=None, again=lambda: tried.append(1) or True)
    monkeypatch.setattr(r.loop, "lift_drive", lambda: drive)
    ask = {"kind": "lifted", "mission_id": "M", "phase_started": 1.0, "drop_room_m": -0.05}
    assert r.loop._self_check({**ask, "serial": 1}) is None and tried == [1] and r.told[-1]["how"] == "again"  # noqa: SLF001
    assert r.loop._self_check({**ask, "serial": 2}) is None and tried == [1] and r.told[-1]["how"] == "person"  # noqa: SLF001
    drive.short = False  # driven to its end, and still low: theirs
    assert r.loop._self_check({**ask, "serial": 3, "phase_started": 2.0}) is None and tried == [1]  # noqa: SLF001
