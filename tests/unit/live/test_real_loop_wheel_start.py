"""The operating loop on wheels that stick (docs/validation/2026-12-22-low-speed-start/README.md): the mission's slow
phases start from a stand without the wheel watch's emergency or a stall, a dead wheel is still the emergency, and
without ``RealLoop.wheel_start`` nothing changes."""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.wheel_start import RUNNING, STARTING, WheelStart
from forklift_core.mcu_link.messages import FaultFlag, Mode
from forklift_core.safety.real_watch import SafetyWatch, load_watch_config

from real_loop_rig import ROOT, VEH, FreshMcu, Rig
from test_real_loop_c_relook import depth_ahead  # noqa: F401 -- every read here sees the way ahead, as the camera does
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


def rig(*wheels, wheel_start=True, speed_cap=None, **kw):
    watch = SafetyWatch(load_watch_config(ROOT / "config/real/safety_watch.yaml"), wheel_radius_m=VEH.wheel_radius_m)
    r = Rig(frames=True, operator="confirm_all", watch=watch, **kw)
    mcu = StickyMcu().stick(*wheels)
    r.mcu = r.transport.mcu = mcu
    if speed_cap is not None:
        r.loop._speed_cap = lambda: speed_cap  # noqa: SLF001 -- a supervised mission's
    r.loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev) \
        if wheel_start else None
    r.asked = []  # (the phase and the direction the wheels were in, the mission's speed, the speed sent)
    if wheel_start:
        ws, command = r.loop.wheel_start, r.loop.wheel_start.command

        def seen(speed, **kw):
            before = (ws.phase, ws.sign)
            out = command(speed, **kw)
            r.asked.append((*before, speed, out))
            return out

        ws.command = seen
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
    drives = [x["speed_mps"] for x in r.rows if x["t"] == "frame_queued" and x["purpose"] == "drive"
              and not x.get("wheel_start")]
    # lead 2026-12-22: 0.09 at the start in a supervised mission too; every other DRIVE keeps that mission's cap
    assert raised and max(x["speed_mps"] for x in raised) == pytest.approx(0.09)
    assert max(drives) <= (0.1 if cap is None else cap) + 1e-9
    assert len(raised) < 0.5 * len(drives)  # the start alone, not the way
    turning = [(v, out) for phase, sign, v, out in r.asked if phase == RUNNING and v * sign > 0]
    assert len(turning) > 100 and all(v == out for v, out in turning)  # by the wheels' own phase, not the row's mark


def test_without_it_a_normal_start_never_gets_away():
    """The wheel watch's end of the mission until 2026-12-30; now both wheels standing arm anew, and then call a person."""
    r = rig(StickyWheel(0.10), StickyWheel(0.10), wheel_start=False, speed_cap=0.06, full_transport=True, reloc=True, real_layer=True)
    for _ in range(6000):
        r.tick()
        if r.arbiter.operator_wait is not None or r.core.ms.phase == "lift" or r.core.commands.status == "idle":
            break
    assert r.core.ms.phase != "lift" and r.core.commands.status == "running"
    assert r.arbiter.operator_wait.reason == "wheels_stand"
    assert [x["n"] for x in r.rows if x["t"] == "wheels_stand"] == [1, 2, 3]
    assert not [x for x in r.rows if x.get("wheel_start") or x["t"] == "wheel_start"]


@pytest.mark.parametrize("dead", [dict(encoder=False), dict(motor=False)])
def test_a_dead_wheel_is_still_the_emergency(dead):
    r = rig(StickyWheel(0.06), StickyWheel(0.06, **dead), speed_cap=0.06)
    rec = run(r, lifting(r))
    # at the start's 0.09 the board's own ENCODER_STUCK comes first, and that flag breaks the odometry too
    assert rec.branch == "emergency" and rec.reason in ("watch:watch_wheel", "odometry_break:wheel_stuck_r"), rec
    assert r.permit.state in (ra.DISARMING, ra.LATCHED)
    (row,) = [x for x in r.rows if x["t"] == "wheel_dead"]
    assert row["wheel"] == 1 and row["bypassed"] is False and row["other_m"] < 0.05


@pytest.mark.parametrize("breaks", [(0.045, 0.10), (0.10, 0.045)])
def test_a_supervised_start_on_unlike_wheels_turns_the_truck_little(breaks):
    """Lead 2026-12-22: with the start held to that mission's 0.06 m/s one wheel rolled 53 mm before the other."""
    r = rig(*(StickyWheel(b) for b in breaks), speed_cap=0.06)
    rec = run(r, lifting(r))
    assert rec.branch != "emergency", (rec, r.rows[-3:])
    starts = [x for x in r.rows if x["t"] == "wheel_start"]
    assert starts and max(abs(w["other_m"]) for x in starts for w in x["wheels"]) < 0.03, starts


def test_the_operators_bypass_of_the_wheel_watch_covers_the_start_too():
    r = rig(StickyWheel(0.06), StickyWheel(0.06, motor=False), speed_cap=0.06)
    r.loop.bypass.add("watch_wheel")
    for _ in range(400):
        rec = r.tick()
        if [x for x in r.rows if x["t"] == "wheel_dead"]:
            break
    (row,) = [x for x in r.rows if x["t"] == "wheel_dead"]
    assert row["bypassed"] is True and rec.reason != "watch:watch_wheel"


@pytest.mark.parametrize("ticks", [8, 13, 16, 19, 25])
@pytest.mark.parametrize("breaks", [(0.06, 0.09), (0.09, 0.09)])
def test_going_on_after_a_short_hold_of_the_permission_is_no_fault(breaks, ticks):
    r = rig(*(StickyWheel(b) for b in breaks), speed_cap=0.06)
    layer, k = r.core.obstacle["layer"], [0]
    limit = layer.limit

    def held(*a, **kw):
        return (0.0, "blocked") if 0 < k[0] <= ticks else limit(*a, **kw)

    layer.limit = held
    run(r, lambda rec: bool([x for x in r.rows if x["t"] == "wheel_start"]))
    for _ in range(60):  # past the settling
        r.tick()
    for _ in range(ticks + 150):
        k[0] += 1
        rec = r.tick()
        assert rec.branch != "emergency", (k[0], rec, r.rows[-3:])
    zeros = [x for x in r.rows if x["t"] == "frame_queued" and x["speed_mps"] == 0.0]
    assert len(zeros) >= ticks - 2 and not [x for x in r.rows if x["t"] == "wheel_dead"]


def test_a_start_does_not_carry_on_when_the_mission_asks_nothing_any_more():
    """Codex r1 P1: the slew's way down to a request of zero is no start -- raised, it never came down."""
    r = rig(StickyWheel(0.076), StickyWheel(0.076), speed_cap=0.06)
    for _ in range(600):
        r.tick()
        if [x for x in r.rows if x["t"] == "frame_queued" and x["purpose"] == "drive" and x["speed_mps"]]:
            break
    assemble = r.core.assemble_command
    r.core.assemble_command = lambda t, dt, v, *a, **kw: assemble(t, dt, 0.0, *a, **kw)
    n, before = len(r.rows), [w.read for w in r.mcu.wheels]
    for _ in range(60):
        r.tick()
    sent = [x["speed_mps"] for x in r.rows[n:] if x["t"] == "frame_queued"]
    assert all(b <= a + 1e-9 for a, b in zip(sent, sent[1:])) and sent[-1] == 0.0, sent
    assert not [x for x in r.rows[n:] if x.get("wheel_start") and x["t"] == "frame_queued"]
    assert all(abs(w.read - b) * VEH.wheel_radius_m[0] < 0.002 for w, b in zip(r.mcu.wheels, before))


@pytest.mark.parametrize("cap", [None, 0.06])
def test_the_permissions_own_limit_bounds_the_start(cap):
    r = rig(StickyWheel(0.10), StickyWheel(0.10), speed_cap=cap)
    r.core.obstacle["layer"].limit = lambda *a, **k: (0.04, "slowed")
    for _ in range(300):
        r.tick()
    sent = [x["speed_mps"] for x in r.rows if x["t"] == "frame_queued" and x["purpose"] == "drive"]
    assert sent and max(sent) <= 0.04 + 1e-9


def test_beside_a_rack_a_start_cut_for_its_own_speed_is_begun_again_slower():
    """docs/plans/2026-12-31-cusp-ends.md 4: the permission walks the stop of the speed it is asked for. Asked for the
    tracker's 0.063 it met nothing and allowed 0.089; the start went out at 0.85 of that, was asked for at the next tick,
    met the rack and was cut by 0.069 -- 1286 times, until the wheels' watch took it for wheels that do not turn and called
    a person (aisle 2.40 m, seed 72)."""
    r = rig(StickyWheel(0.05), StickyWheel(0.05))
    asked = []

    def limit(t, *, cap_mps, **k):
        asked.append(cap_mps)
        return (0.0887, "ok") if cap_mps < 0.07 else (0.0694, "occupied")

    r.core.obstacle["layer"].limit = limit
    r.core.obstacle.update(dumps=4, dumped_phases={"approach", "insert"})  # the rig's layer has no cells to write down
    before = [w.read for w in r.mcu.wheels]
    for _ in range(600):
        for tracker in r.core.trackers.values():
            tracker.config = replace(tracker.config, cruise_speed_mps=0.063)
        assert r.tick().branch != "emergency", r.rows[-3:]
        if r.core.ms.phase == "insert":
            break
    cuts = [x for x in r.rows if x["t"] == "frame_queued" and x.get("hold_why") == "hold:occupied"]
    driven = [abs(w.read - b) * VEH.wheel_radius_m[0] for w, b in zip(r.mcu.wheels, before)]
    assert max(asked) > 0.07 and min(driven) > 0.10, (max(asked), driven)
    assert not [x for x in r.rows if x["t"] == "wheels_stand"], len(cuts)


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


@pytest.mark.parametrize("near", [True, False])
def test_a_relooks_move_from_bs_stand_is_made_whatever_its_start(near, monkeypatch):
    """Codex 2026-12-22 P1: at B's stand the sweep fits the supervised speed only; a start at 0.09 m/s there left a
    later piece of the 0.10 m back refused (``b_sweep_bound``). B's own start, far from the pallet, keeps 0.09.
    ``near``: the lens already where it reads for sure, so the move is back; else it is ahead (2026-12-23-c-near-read)."""
    from forklift_core.live import real_loop as rl_mod
    from test_real_loop_b_mission import b_registered, b_rig, confirm, ended, run_until
    from test_real_loop_c_observe import c_grid
    from test_real_loop_c_relook import relook_through
    from test_real_loop_recognition import PID, submit_

    from real_loop_rig import Plan

    r = b_rig(rig_kw={"real_layer": True, "core_options": {"real_c_relook": True}})
    loop = r.loop
    loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev)
    r.mcu.__class__ = StickyMcu
    r.mcu.stick(StickyWheel(0.045), StickyWheel(0.095))
    delay = loop.delay_bound.delay_s
    loop.delay_bound.delay_s = lambda smp: None if (d := delay(smp)) is None else max(0.028, d)  # the truck's 27.8 ms
    reg = b_registered(r)
    r.plan = Plan(approach_to=loop._b_inputs_for(PID)["stand"][0])  # noqa: SLF001 -- the stand the loop itself asks for
    r.got = []
    loop.events = r.got.append
    confirm(r, reg)
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["t"] == "ack"
    run_until(r, lambda: ended(r))
    run_until(r, lambda: loop.recognition.handoff is not None)

    def starts(rows):
        return [abs(x["speed_mps"]) for x in rows if x["t"] == "frame_queued" and x.get("wheel_start")]

    assert max(starts(r.got)) == pytest.approx(0.09)
    seen = len(r.got)
    r.face0 = [float(v) for v in loop.recognition.handoff["b_face_base"]]
    loop.recognition.s.n_c = 3
    loop.c_grid = (c_grid(), 0.25)
    if near:
        monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    done, fast = [seen], []

    def on_tick(r_, rl):
        """Faster than the supervised speed only from where the stop from it, as the encoders may read it, is clear."""
        for x in r_.got[done[0]:]:
            if x["t"] == "frame_queued" and x["purpose"] == "drive" and abs(x["speed_mps"]) > 0.06 + 1e-9:
                fast.append(loop._b_sweep_at(max(0.09, abs(x["speed_mps"])) + loop.B_PREVIEW_SPEED_SLACK_MPS))  # noqa: SLF001
        done[0] = len(r_.got)

    end = relook_through(r, [False, True], on_tick=on_tick)
    assert end["state"] == "read" and end["moves"] == 1, end
    assert (end["steps"] == [pytest.approx(-0.10)]) if near else end["steps"][0] > 0.03, end
    assert set(fast) <= {None}, fast
    assert not [x for x in r.got[seen:] if "b_sweep_bound" in str(x) or "approach_speed" in str(x)], \
        "a piece refused on the way"
    assert max(abs(x["speed_mps"]) for x in r.got[seen:] if x["t"] == "frame_queued" and x["purpose"] == "drive") \
        <= (0.09 if near else loop.NEAR_STEP_MPS) + 1e-9  # nearer to read: up to 0.15 since 2026-12-30 (#1373)


@pytest.mark.parametrize("why", [None, "b_sweep_bound"])
def test_bs_start_is_faster_only_where_the_stop_from_it_is_clear(why):
    from test_real_loop_b_mission import b_registered, b_rig, confirm

    from real_loop_rig import Plan
    from test_real_loop_recognition import PID, submit_

    r = b_rig(rig_kw={"real_layer": True})
    loop, got = r.loop, []
    loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev)
    reg = b_registered(r)
    r.plan = Plan(approach_to=loop._b_inputs_for(PID)["stand"][0])  # noqa: SLF001
    loop.events = got.append
    loop._b_sweep_at = lambda v: why if v > 0.09 else None  # noqa: SLF001 -- the start's own question only
    confirm(r, reg)
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["t"] == "ack"
    for _ in range(600):
        r.tick()
        drives = [abs(x["speed_mps"]) for x in got if x["t"] == "frame_queued" and x["purpose"] == "drive"]
        if len(drives) > 20:
            break
    assert len(drives) > 20 and (max(drives) > 0.06 + 1e-9) is (why is None), drives


def test_a_restart_near_bs_stand_is_not_cut_by_its_own_command():
    """Codex 2026-12-22 P1: held 45 mm before the stand and let go, a start at the whole of the permission's falling
    limit was over it at the next tick (``residual_over_allowed``) and begun again until the watch read a dead wheel."""
    import dataclasses

    from test_real_loop_b_mission import b_registered, b_rig, confirm, ended
    from test_real_loop_recognition import PID, submit_

    from real_loop_rig import Plan

    r = b_rig(rig_kw={"real_layer": True})
    loop = r.loop
    loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev)
    seen, revision, rear = r.ranges.rows[PID]  # 0.14 m farther than the rig's: room for a way to the stand
    r.ranges.rows[PID] = (dataclasses.replace(seen, x=seen.x + 0.14), revision, rear)
    r.reads.ahead += 0.14
    r.mcu.__class__ = StickyMcu
    r.mcu.stick(StickyWheel(0.06), StickyWheel(0.076))  # the recorded two
    reg = b_registered(r)
    stand = loop._b_inputs_for(PID)["stand"][0]  # noqa: SLF001
    r.plan = Plan(approach_to=stand)
    limit, held = r.layer.limit, []

    def blocked_a_while(t, **kw):
        if not held and stand - loop.odom_pose[0] <= 0.045:
            held.append(t)
        return (0.0, "blocked") if held and t - held[0] < 0.6 else limit(t, **kw)

    r.layer.limit = blocked_a_while
    confirm(r, reg)
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["t"] == "ack"
    cut = 0
    for _ in range(3000):
        rec = r.tick()
        assert rec.branch != "emergency", rec
        cut += bool(held) and "residual_over_allowed" in str(r.core.last_permission)
        if ended(r):
            break
    assert held and r.core.commands.end_reason == "approach_only_done" and cut == 0, (r.core.commands.end_reason, cut)


def test_the_tick_that_goes_over_to_the_next_leg_starts_nothing_the_old_way(monkeypatch):
    """A tracker's slew to a leg's end can leave 8.7e-18 m/s of the old leg's way on the tick that goes over to the next
    one (0.06 m/s down at 0.3 m/s^2). The way left is the next leg's by then: with a wheel standing in the last
    millimetres (a start again; turning wheels raise nothing) it was sent as 0.09 m/s, backwards."""
    from dataclasses import replace
    from types import SimpleNamespace

    from test_real_loop_cusp_presteer import cusp_rig
    from test_real_loop_stop_replan import ENDED, drives_since, run_until

    r = cusp_rig(xc=1.4, x1=1.9)
    ws = r.loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev)
    follow, command, over, asked = r.core.follow, ws.command, [], []

    def followed(*a, **kw):
        tr = r.core.trackers.get("transport") if r.core.ms.phase == "transport" else None
        leg = None if tr is None else tr.leg_index
        out = follow(*a, **kw)
        if tr is not None and tr.leg_index == 1 and leg == 0:
            assert abs(out.tracking.speed_mps) < 1e-12
            over.append(len(r.transport.sent))
            assert ws.phase == RUNNING and ws.sign == -1
            ws.phase = STARTING  # stood 0.3 s at a slow speed before the end
            out = SimpleNamespace(**{**vars(out), "tracking": replace(out.tracking, speed_mps=-8.7e-18)})
        return out

    def seen(speed, **kw):
        asked.append((len(over), ws.phase, speed, command(speed, **kw)))
        return asked[-1][-1]

    monkeypatch.setattr(r.core, "follow", followed)
    monkeypatch.setattr(ws, "command", seen)
    run_until(r, lambda rec: bool(over) or r.core.commands.status in ENDED)
    assert over
    k = over[0]
    run_until(r, lambda rec: any(m.left_wheel_rad_s > 0.0 for m in drives_since(r, k)) or r.core.commands.status in ENDED)
    after = [m.left_wheel_rad_s for m in drives_since(r, k)]
    assert after[-1] > 0.0 and min(after) > -1e-6, after
    first = next(a for a in asked if a[0])
    assert abs(first[2]) < 1e-12 and first[1] == STARTING, first  # the residual got as far as the start


class OffWheel(StickyWheel):
    """One that for a while turns off its asked speed by ``off_mps`` (the way it was asked), whatever the board does."""

    off_mps = 0.0

    def step(self, target, dt=0.001):
        super().step(target, dt)
        if self.off_mps and target:
            self.rate = target + math.copysign(1.0, target) * self.off_mps / min(VEH.wheel_radius_m)


@pytest.mark.parametrize("operating, off_mps, ends", [
    (True, -0.06, False), (True, 0.085, False), (True, 0.14, True), (False, -0.06, True), (False, 0.085, True)])
def test_wheels_a_little_off_their_asked_speed_drive_on_in_the_operating_run(operating, off_mps, ends):
    """Scenario round of 2026-12-30: eight of 93 loaded runs ended ``watch:watch_wheel`` with both wheels turning 5 to 6 cm/s
    slower than asked; the truck's own, going back loaded, ran 8.5 cm/s faster for half a second (2026-12-29 21:20)."""
    r = rig(OffWheel(0.06), OffWheel(0.06))
    r.loop.wheel_off_goes_on = operating
    ws = r.loop.wheel_start
    run(r, lambda rec: ws.phase == RUNNING and not ws.watch_waits() and abs(ws._target) > 0.095)  # noqa: SLF001
    for w in r.mcu.wheels:
        w.off_mps = off_mps
    rec = None
    for _ in range(35):  # 0.7 s
        rec = r.tick()
        if rec.branch == "emergency":
            break
        # what the permission stops the truck for is never less than what its wheels do (core ``_possible_motion``)
        assert max(r.core._possible_motion(r.loop.speed)[0].values()) >= abs(r.mcu.rate[0]) * min(VEH.wheel_radius_m) - 0.01  # noqa: SLF001
    assert (rec.branch == "emergency") == ends, rec
    if ends:
        assert rec.reason == "watch:watch_wheel"
        return
    for w in r.mcu.wheels:
        w.off_mps = 0.0
    rec = run(r, lifting(r))
    assert rec.branch != "emergency", (rec, r.rows[-3:])
    told = [x for x in r.rows if x.get("kind") == "wheel_off"]
    assert len(told) == 1 and told[0]["off_mps"] == pytest.approx(off_mps, abs=0.02)
