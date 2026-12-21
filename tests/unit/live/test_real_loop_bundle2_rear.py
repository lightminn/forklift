"""Refusal bundle 2 (docs/plans/2026-12-07-refusal-bundle2-start-placement.md 6, Codex impl r2 P2-4): an operating A
approach whose adopted path backs up first goes out with its ``case_a_path`` warning, and the reverse is still the
layer's per-gear permission at the MCU boundary -- with the cells behind the truck occupied, or never seen, no moving
reverse DRIVE is written; once they are clear and seen, the reverse goes out, and at the gear change a zero DRIVE
and a standstill come before the first forward DRIVE. On the fake truck with a real RealLayer (a few seconds each)."""

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from real_loop_rig import CuspPath, Path_, Plan, Rig
from test_real_loop_bundle2 import _started_of, submit, warned

ROOT = Path(__file__).resolve().parents[3]


class ReverseFirst(Plan):
    """The approach backs up 0.4 m from the start, then drives forward to the insert (case C's shape)."""

    def __init__(self):
        super().__init__()
        self.approach = CuspPath(0.0, -0.4, 2.0, -1)
        self.insert = Path_(2.0, 2.3)


def rig(scan_edit=None, extra_boxes=()):
    """test_real_loop_bundle2's operating rig with the production adoption hook, on a real layer -- the fake LiDAR's
    edit and boxes set before the session's first revolution."""
    box: dict = {}
    r = Rig(frames=True, real_requests=True, operating=True, real_layer=True, plan=ReverseFirst(),
            started_of=_started_of(box))
    box["loop"] = r.loop
    r.scan_edit, r.extra_boxes = scan_edit, tuple(extra_boxes)
    r.start()
    r.console_out.clear()
    r.loop.run_deadline_ns = r.now + int(1000 * 1e9)
    r.rows = []
    r.loop.events = r.rows.append
    return r


def behind(d, half=0.15):
    """A box ``d`` behind the start's rear axle (the rig starts at the origin, heading +x)."""
    return (-d, 0.0, half, half)


def reverse_moving(drives):
    return [d for d in drives if (d.left_wheel_rad_s or 0.0) < 0.0 or (d.right_wheel_rad_s or 0.0) < 0.0]


def _ticks_until(r, cond, limit):
    for _ in range(limit):
        r.tick()
        if cond():
            return True
    return False


def _rear_blind(scan):
    """The beams looking backwards from the truck (over 120 deg off its heading, the sensor's own turn counted) give no
    reading: the cells behind are never seen."""
    import dataclasses

    layer = yaml.safe_load((ROOT / "config/real/obstacle_layer_real.yaml").read_text(encoding="utf-8"))
    turn = math.radians(next(s["yaw_deg"] for s in layer["sensors"] if s["name"] == "lidar"))
    off = np.abs((np.asarray(scan.angles_rad) + turn + math.pi) % (2 * math.pi) - math.pi)
    valid = np.asarray(scan.valid, bool) & (off <= math.radians(120.0))
    return dataclasses.replace(scan, valid=valid)


def _held_then_released(r, clear):
    """The mission adopted with its reverse warning, ARM written, and only zero DRIVEs for 4 s; then ``clear()`` and
    a moving reverse DRIVE written."""
    assert submit(r)["t"] == "ack"
    mid = r.core.commands.mission_id
    assert _ticks_until(r, lambda: bool(warned(r, "case_a_path")), 400), r.core.commands.status
    w = warned(r, "case_a_path")
    assert w[0]["mission_id"] == mid and w[0]["reverse_m"] > 0.3, w
    assert w[0]["reverse_runs_m"] and sum(w[0]["reverse_runs_m"]) == pytest.approx(w[0]["reverse_m"]), w  # ws1 30229
    assert _ticks_until(r, lambda: any(k == "ARM" for _, k, _, _ in r.transport.sent), 600), r.core.commands.status
    since = len(r.transport.sent)
    r.tick(200)  # 4 s on the 20 ms rig clock
    drives = r.loop_drives(since)
    assert drives, "no DRIVE written while held"
    assert not reverse_moving(drives), [(d.left_wheel_rad_s, d.right_wheel_rad_s) for d in drives][:5]
    assert r.core.commands.mission_id == mid and r.core.commands.status not in ("done", "failed", "aborted")
    clear()
    since = len(r.transport.sent)
    assert _ticks_until(r, lambda: bool(reverse_moving(r.loop_drives(since))), 600), \
        "the reverse never went out once the rear was clear"
    # the gear change (plan 6, Codex impl r1 P2-5 / r4): after the reverse leg a zero DRIVE goes out and the truck
    # stands before the first forward DRIVE
    speeds = []
    before = [len(r.loop_drives(since))]

    def forward_after_reverse():
        sent = r.loop_drives(since)
        # the drives written before this tick, with the speed this tick read (it is read before the tick's send:
        # Codex impl r6 P2 -- pairing it with the count after the send let the last reverse tick's sample in)
        speeds.append((before[0], r.loop.speed.signed_mps))
        before[0] = len(sent)
        last_back = max((i for i, d in enumerate(sent) if d in reverse_moving([d])), default=None)
        return last_back is not None and any(
            (d.left_wheel_rad_s or 0.0) > 0.0 for d in sent[last_back + 1:])

    assert _ticks_until(r, forward_after_reverse, 1500), "no forward DRIVE after the reverse leg"
    sent = r.loop_drives(since)
    last_back = max(i for i, d in enumerate(sent) if d in reverse_moving([d]))
    first_fwd = next(i for i in range(last_back + 1, len(sent)) if (sent[i].left_wheel_rad_s or 0.0) > 0.0)
    assert any(not (d.left_wheel_rad_s or d.right_wheel_rad_s) for d in sent[last_back + 1:first_fwd]), \
        "no zero DRIVE at the gear change"
    # the truck stood between the legs: speeds read on ticks that began after the last reverse DRIVE was written and
    # no later than the tick that wrote the first forward one (Codex impl r5 / r6 P2)
    between = [v for n, v in speeds if last_back + 1 <= n <= first_fwd]
    assert between and min(abs(v) for v in between) <= 0.005, between[:10]


def test_an_occupied_rear_holds_the_approachs_reverse_at_the_mcu():
    r = rig(extra_boxes=(behind(0.35),))

    def clear():
        r.extra_boxes = ()

    _held_then_released(r, clear)


def test_an_unseen_rear_holds_the_approachs_reverse_at_the_mcu():
    r = rig(scan_edit=_rear_blind)

    def clear():
        r.scan_edit = None

    _held_then_released(r, clear)


def test_a_reversing_approach_is_shown_five_seconds_before_the_truck_arms_and_then_goes_by_itself():
    """Lead 2026-12-17: the operator sees that the truck backs up before it moves; nothing more is asked of them."""
    r = rig()
    assert submit(r)["t"] == "ack"
    assert _ticks_until(r, lambda: bool(warned(r, "case_a_path")), 400), r.core.commands.status
    assert warned(r, "case_a_path")[0]["starts_after_s"] == 5.0
    armed = lambda: any(k == "ARM" for _, k, _, _ in r.transport.sent)  # noqa: E731
    r.tick(245)  # 4.9 s on the 20 ms rig clock
    assert not armed() and r.core.commands.status == "running"
    assert _ticks_until(r, armed, 60), r.core.commands.status
    since = len(r.transport.sent)
    assert _ticks_until(r, lambda: bool(reverse_moving(r.loop_drives(since))), 600)


def _shown(r):
    """Submitted, and the reversing approach's view put on the console's channel."""
    assert submit(r)["t"] == "ack"
    assert _ticks_until(r, lambda: any(x.get("t") == "case_a_view_published" for x in r.rows), 400)


def _armed(r):
    return any(k == "ARM" for _, k, _, _ in r.transport.sent)


def test_the_five_seconds_run_from_the_view_put_on_the_channel_not_from_the_adoption():
    """Codex 2026-12-17: a status that could not go out for a while must not eat the notice."""
    r = rig()
    assert submit(r)["t"] == "ack"
    put = r.loop.channels.put

    def refuse(_to, msg, *a, **k):
        if isinstance(msg, dict) and msg.get("t") == "real_status":
            raise RuntimeError("channel")
        return put(_to, msg, *a, **k)

    r.loop.channels.put = refuse
    assert _ticks_until(r, lambda: bool(warned(r, "case_a_path")), 400)
    r.tick(400)  # 8 s unseen
    assert not _armed(r) and r.core.commands.status == "running"
    r.loop.channels.put = put
    r.tick(240)
    assert not _armed(r)
    assert _ticks_until(r, lambda: _armed(r), 60)


def test_the_notice_is_no_work_time_and_the_lift_ramp_stands_still():
    r = rig()
    _shown(r)
    r.core.ms.lift_command = 0.04
    waits = r.core.commands.waits
    r.tick(200)
    assert r.core.ms.lift_command == 0.04 and waits and waits[-1][1] is None and not _armed(r)
    assert _ticks_until(r, lambda: r.permit.state == "DRIVING", 400), r.permit.state


def test_a_pause_during_the_notice_ends_the_mission_and_frees_the_next_submit():
    """Codex 2026-12-17: paused before its ARM the mission was neither collected by the permit nor ended."""
    r = rig()
    _shown(r)
    r.say("mission_pause", mission_id=r.core.commands.mission_id)
    r.tick(5)
    assert r.core.commands.status == "idle", r.core.commands.status  # ended and collected, not left paused
    assert r.permit.reason == "unsupported:mission_paused" and not _armed(r)


def test_a_view_that_goes_out_just_inside_the_holds_limit_still_gets_its_notice(monkeypatch):
    """Codex 2026-12-17: the limit is for getting the view out; the seconds after it are not cut by it."""
    from forklift_core.live import real_loop as rl

    monkeypatch.setattr(rl, "RATE_HOLD_S", 2.0)  # shorter than the notice itself
    r = rig()
    _shown(r)
    assert _ticks_until(r, lambda: _armed(r), 300), (r.core.commands.status, r.core.commands.end_reason)


def test_a_view_that_never_goes_out_ends_the_mission_with_its_reason(monkeypatch):
    from forklift_core.live import real_loop as rl

    monkeypatch.setattr(rl, "RATE_HOLD_S", 2.0)
    r = rig()
    assert submit(r)["t"] == "ack"
    put = r.loop.channels.put

    def refuse(_to, msg, *a, **k):
        if isinstance(msg, dict) and msg.get("t") == "real_status":
            raise RuntimeError("channel")
        return put(_to, msg, *a, **k)

    r.loop.channels.put = refuse
    assert _ticks_until(r, lambda: r.core.commands.end_reason is not None, 600)
    assert r.core.commands.end_reason == "reverse_notice_unpublished" and not _armed(r)


def test_the_parents_frame_read_limit_does_not_run_during_the_notice(monkeypatch):
    from forklift_core.live import real_loop as rl
    from forklift_core.live.real_recognition_feed import ParentReadGate

    monkeypatch.setattr(rl, "PARENT_READ_HOLD_S", 1.0)
    r = rig()
    r.loop.parent_read_gate = gate = ParentReadGate()
    r.tick()
    assert gate.enter()  # a fallback frame read began while disarmed
    _shown(r)
    r.tick(200)  # 4 s of the notice, past the read's own limit
    assert r.core.commands.status == "running", r.core.commands.end_reason
    gate.leave()
    assert _ticks_until(r, lambda: _armed(r), 100)


def test_the_clocks_limit_still_counts_after_the_notice_went_out(monkeypatch):
    """Codex 2026-12-17: a verdict that comes on the first tick past the limit ends the mission as without a notice."""
    from test_real_loop_rate import _Waiting

    from forklift_core.live import real_loop as rl

    monkeypatch.setattr(rl, "RATE_HOLD_S", 7.0)
    r = rig()
    assert submit(r)["t"] == "ack"
    clock = _Waiting()
    clock.on_sample, clock.guard = (lambda: False), SimpleNamespace(verdict="unverified")
    r.loop.rate = clock
    assert _ticks_until(r, lambda: any(x.get("t") == "case_a_view_published" for x in r.rows), 400)
    r.tick(300)  # 6 s: the notice is over, the clock alone holds
    mid, since, _ = r.loop._rate_hold  # noqa: SLF001
    r.loop._rate_hold = (mid, since - int(1.5e9), False)  # noqa: SLF001 -- the limit has just passed
    clock.pending = False
    r.tick(2)
    assert r.core.commands.end_reason == "clock_rate_unverified" and not _armed(r)


def test_the_start_retrys_limit_runs_through_the_notice():
    """#973's 30 s count from the first failure; only the clock's and the hand-over's holds start them again."""
    from forklift_core.live import real_loop as rl

    r = rig()
    _shown(r)
    now = r.now
    r.loop._start_failed(now, now / 1e9, rl.SLAM_OLD)  # noqa: SLF001
    r.tick(100)  # 2 s of the notice
    assert r.loop._start_retry is not None and r.loop._start_retry["since_ns"] == now  # noqa: SLF001


def test_the_view_carries_the_reverse_however_many_warnings_follow():
    """Codex 2026-12-17: the status keeps the last few warnings; what the operator is told before the ARM is not one."""
    r = rig()
    _shown(r)
    for i in range(20):
        r.loop.warn(1.0, "scan_sparse", {}, key=i)
    r.console_out.clear()
    r.tick(60)
    sent = [m for m in r.console_out if m.get("t") == "real_status"]
    assert sent and not any(w["kind"] == "case_a_path" for w in sent[-1]["warnings"])
    back = sent[-1]["case_a_view"]["reverse"]
    assert back["reverse_m"] > 0.3 and back["starts_after_s"] == 5.0 and back["reverse_after_m"] == pytest.approx(0.0, abs=0.01)


@pytest.mark.parametrize("clock_late", [False, True])
def test_a_view_that_goes_out_on_the_last_tick_of_the_limit_gets_its_notice(monkeypatch, clock_late):
    """Codex 2026-12-17: in time is judged where the view went out; a clock verified only after the limit still is not."""
    from test_real_loop_rate import _Waiting

    r = rig()
    assert submit(r)["t"] == "ack"
    if clock_late:
        clock = _Waiting()
        clock.on_sample, clock.guard = (lambda: False), SimpleNamespace(verdict="unverified")
        r.loop.rate = clock
    put = r.loop.channels.put

    def refuse(_to, msg, *a, **k):
        if isinstance(msg, dict) and msg.get("t") == "real_status":
            raise RuntimeError("channel")
        return put(_to, msg, *a, **k)

    r.loop.channels.put = refuse
    assert _ticks_until(r, lambda: r.loop._rate_hold is not None, 400)  # noqa: SLF001
    r.loop.channels.put = put
    from forklift_core.live import real_loop as rl

    mid, _, over = r.loop._rate_hold  # noqa: SLF001
    r.loop._rate_hold = (mid, r.now + int(0.03e9) - int(rl.RATE_HOLD_S * 1e9), over)  # noqa: SLF001 -- one tick left
    r.tick()
    assert any(x.get("t") == "case_a_view_published" for x in r.rows)
    if clock_late:
        clock.pending = False
        r.tick(2)
        assert r.core.commands.end_reason == "clock_rate_unverified" or r.core.commands.status != "running"
        return
    assert _ticks_until(r, lambda: _armed(r), 300), (r.core.commands.status, r.core.commands.end_reason)


def test_the_notice_counts_from_the_recorded_time_the_view_went_out():
    """Codex 2026-12-17: the record, the five seconds and the limit read one time, the one after the status went out."""
    r = rig()
    assert submit(r)["t"] == "ack"
    put, late = r.loop.channels.put, {"ns": 0}
    clock = r.loop.clock
    r.loop.clock = lambda: clock() + late["ns"]

    def slow(_to, msg, *a, **k):
        put(_to, msg, *a, **k)
        late["ns"] = int(5e6) if isinstance(msg, dict) and msg.get("case_a_view") else 0

    r.loop.channels.put = slow
    assert _ticks_until(r, lambda: any(x.get("t") == "case_a_view_published" for x in r.rows), 400)
    out = next(x for x in r.rows if x.get("t") == "case_a_view_published")["mono_ns"]
    assert r.loop._reverse_notice[1] == out  # noqa: SLF001
