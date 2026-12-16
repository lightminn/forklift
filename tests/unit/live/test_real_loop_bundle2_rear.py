"""Refusal bundle 2 (docs/plans/2026-12-07-refusal-bundle2-start-placement.md 6, Codex impl r2 P2-4): an operating A
approach whose adopted path backs up first goes out with its ``case_a_path`` warning, and the reverse is still the
layer's per-gear permission at the MCU boundary -- with the cells behind the truck occupied, or never seen, no moving
reverse DRIVE is written; once they are clear and seen, the reverse goes out, and at the gear change a zero DRIVE
and a standstill come before the first forward DRIVE. On the fake truck with a real RealLayer (a few seconds each)."""

import math

import numpy as np

from real_loop_rig import CuspPath, Path_, Plan, Rig
from test_real_loop_bundle2 import _started_of, submit, warned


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
    """The beams looking backwards (|angle| > 120 deg) give no reading: the cells behind are never seen."""
    import dataclasses

    valid = np.asarray(scan.valid, bool) & (np.abs(np.asarray(scan.angles_rad)) <= math.radians(120.0))
    return dataclasses.replace(scan, valid=valid)


def _held_then_released(r, clear):
    """The mission adopted with its reverse warning, ARM written, and only zero DRIVEs for 4 s; then ``clear()`` and
    a moving reverse DRIVE written."""
    assert submit(r)["t"] == "ack"
    mid = r.core.commands.mission_id
    assert _ticks_until(r, lambda: bool(warned(r, "case_a_path")), 400), r.core.commands.status
    w = warned(r, "case_a_path")
    assert w[0]["mission_id"] == mid and w[0]["reverse_m"] > 0.3, w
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
