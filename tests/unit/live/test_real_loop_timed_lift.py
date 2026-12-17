"""The autonomous transport without the lift's encoder (docs/plans/2026-12-17-lift-by-drive-time.md 4) on the fake
truck: the forks' true height is the fake's own, never read by the loop."""

import math
from dataclasses import replace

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

    up, down, reads_until_us, cut_low_s = 1.0, 1.0, None, None
    way, on_us, off, duty = 0, 0, False, 0.0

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
                self.lift = max(0.0, self.lift + v * dt_us / 1e6)
            self.on_us += dt_us
            self.off = self.on_us >= 3_000_000 or (self.way < 0 and self.cut_low_s is not None
                                                   and self.on_us >= self.cut_low_s * 1e6)

    def state(self):
        st = super().state()
        if self.reads:
            return st
        h = 0 if not self.way or self.off else round(self.way * max(abs(self.duty), 0.06) * 1e4)
        return replace(st, lift_m=math.nan, fault_flags=FaultFlag(int(st.fault_flags)) | FaultFlag.LIFT_SENSOR_INVALID,
                       duty_e4=(*st.duty_e4[:3], h))


def rig(monkeypatch, **mcu):
    monkeypatch.setattr(real_loop_rig, "FreshMcu", OpenLoopMcu)
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    for k, v in mcu.items():
        setattr(r.mcu, k, v)
    r.loop.timed_lift = TimedLift(TABLE)
    r.port.lift_of = lambda state: lift_of(r.loop, state)
    hooks = object.__getattribute__(r.core.hooks, "_base")
    hooks._lift_m = lambda: math.nan if r.host.state is None else lift_of(r.loop, r.host.state)  # noqa: SLF001
    hooks._lift_drive = r.loop.lift_drive  # noqa: SLF001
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
    run(r)
    assert "settled" in [kind for kind, _ in r.asked]
    assert any(w.get("kind") == "lift_drive_short" for w in r.loop.warnings) or \
        any(w.get("kind") == "lift_drive_short" for w in warned)
