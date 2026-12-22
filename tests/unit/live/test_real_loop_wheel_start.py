"""The operating loop on wheels that stick (docs/validation/2026-12-22-low-speed-start/README.md): the mission's slow
phases start from a stand without the wheel watch's emergency or a stall, a dead wheel is still the emergency, and
without ``RealLoop.wheel_start`` nothing changes."""

from __future__ import annotations

import math

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.wheel_start import WheelStart
from forklift_core.mcu_link.messages import FaultFlag, Mode
from forklift_core.safety.real_watch import SafetyWatch, load_watch_config

from real_loop_rig import ROOT, VEH, FreshMcu, Rig
from wheel_friction import StickyWheel


class StickyMcu(FreshMcu):
    """The rig's MCU with the board's wheel PI on sticking wheels instead of wheels that take their rate at once."""

    def stick(self, *wheels):
        self.wheels = wheels
        return self

    def advance(self, dt_us):
        before = list(self.counts)
        super().advance(dt_us)  # the clock, the validity, the lift
        for i, w in enumerate(self.wheels):
            if self.mode == Mode.DISARMED:
                w.reset()
            for _ in range(int(dt_us) // 1000):
                w.step(self.cmd[i] if self.mode == Mode.ARMED else 0.0)
            self.rate[i] = w.measured
            self.counts[i] = before[i] + (w.read - getattr(w, "told", 0.0)) * VEH.counts_per_wheel_rev[i] / (2 * math.pi)
            w.told = w.read

    def state(self):
        from dataclasses import replace

        st = super().state()
        bits = FaultFlag(0)
        for w, bit in zip(self.wheels, (FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_STUCK_R), strict=True):
            if w.open_loop:
                bits |= bit
        return replace(st, duty_e4=(*(int(round(w.duty * 1e4)) for w in self.wheels), 0, 0),
                       fault_flags=st.fault_flags | bits)


def rig(*wheels, wheel_start=True, speed_cap=None):
    watch = SafetyWatch(load_watch_config(ROOT / "config/real/safety_watch.yaml"), wheel_radius_m=VEH.wheel_radius_m)
    r = Rig(frames=True, operator="confirm_all", watch=watch)
    mcu = StickyMcu().stick(*wheels)
    r.mcu = r.transport.mcu = mcu
    if speed_cap is not None:
        r.loop._speed_cap = lambda: speed_cap  # noqa: SLF001 -- a supervised mission's
    r.loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev) \
        if wheel_start else None
    r.rows = []
    r.loop.events = r.rows.append
    r.start()
    r.submit()
    return r


def run(r, until, limit=6000):
    for _ in range(limit):
        rec = r.tick()
        if rec.branch == "emergency" or until(rec):
            return rec
    raise AssertionError(f"not reached: {r.core.ms.phase} {rec}")


def lifting(r):
    return lambda rec: r.core.ms.phase == "lift"


@pytest.mark.parametrize("cap", [None, 0.06])
@pytest.mark.parametrize("breaks", [(0.06, 0.076), (0.10, 0.10)])
def test_the_mission_drives_to_the_lift_on_sticking_wheels(breaks, cap):
    r = rig(*(StickyWheel(b) for b in breaks), speed_cap=cap)
    rec = run(r, lifting(r))
    assert rec.branch != "emergency", (rec, r.rows[-3:])
    starts = [x for x in r.rows if x["t"] == "wheel_start"]
    assert starts and all(len(x["wheels"]) == 2 for x in starts)
    assert not [x for x in r.rows if x["t"] == "wheel_dead"]
    raised = [x for x in r.rows if x["t"] == "frame_queued" and x.get("wheel_start")]
    drives = [x["speed_mps"] for x in r.rows if x["t"] == "frame_queued" and x["purpose"] == "drive"]
    top = 0.09 if cap is None else cap
    assert raised and max(x["speed_mps"] for x in raised) == pytest.approx(top)
    assert max(drives) <= 0.1 + 1e-9 if cap is None else max(drives) <= cap + 1e-9


def test_without_it_the_wheel_watch_ends_a_normal_start():
    r = rig(StickyWheel(0.10), StickyWheel(0.10), wheel_start=False, speed_cap=0.06)
    rec = run(r, lifting(r))
    assert (rec.branch, rec.reason) == ("emergency", "watch:watch_wheel")
    assert not [x for x in r.rows if x.get("wheel_start") or x["t"].startswith("wheel_")]


@pytest.mark.parametrize("dead", [dict(encoder=False), dict(motor=False)])
def test_a_dead_wheel_is_still_the_emergency(dead):
    r = rig(StickyWheel(0.06), StickyWheel(0.06, **dead), speed_cap=0.06)
    rec = run(r, lifting(r))
    assert (rec.branch, rec.reason) == ("emergency", "watch:watch_wheel")
    assert r.permit.state in (ra.DISARMING, ra.LATCHED)
    (row,) = [x for x in r.rows if x["t"] == "wheel_dead"]
    assert row["wheel"] == 1 and row["bypassed"] is False


def test_the_operators_bypass_of_the_wheel_watch_covers_the_start_too():
    r = rig(StickyWheel(0.06), StickyWheel(0.06, motor=False), speed_cap=0.06)
    r.loop.bypass.add("watch_wheel")
    for _ in range(400):
        rec = r.tick()
        if [x for x in r.rows if x["t"] == "wheel_dead"]:
            break
    (row,) = [x for x in r.rows if x["t"] == "wheel_dead"]
    assert row["bypassed"] is True and rec.reason != "watch:watch_wheel"


def test_the_permissions_own_limit_bounds_the_start():
    r = rig(StickyWheel(0.10), StickyWheel(0.10))
    r.core.obstacle["layer"].limit = lambda *a, **k: (0.04, "slowed")
    for _ in range(300):
        r.tick()
    sent = [x["speed_mps"] for x in r.rows if x["t"] == "frame_queued" and x["purpose"] == "drive"]
    assert sent and max(sent) <= 0.04 + 1e-9


def test_the_stall_windows_are_told_to_wait_while_the_wheels_start():
    r = rig(StickyWheel(0.10), StickyWheel(0.10), speed_cap=0.06)
    seen = []
    monitor = r.core.hooks.cusp_monitor() if hasattr(r.core.hooks, "cusp_monitor") else None
    if monitor is None or not hasattr(monitor, "note_request"):
        pytest.skip("this rig has no real cusp monitor")
    note = monitor.note_request
    monitor.note_request = lambda v, d, held=False: (seen.append((v, held, r.loop.wheel_start.starting)), note(v, d, held))
    for _ in range(200):
        r.tick()
    assert any(h for v, h, s in seen if v and s) and not any(h for v, h, s in seen if v and not s)
