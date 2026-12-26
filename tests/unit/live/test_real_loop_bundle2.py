"""Refusal bundle 2 (docs/plans/2026-12-07-refusal-bundle2-start-placement.md): on the operating run an accuracy shortfall
at the start or the placement is a warning -- one screen line (``real_status.warnings``) and one record row -- and the
run goes on; a missing pose, a structural path refusal and the drift since the adopted plan's start stay refusals."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import real_run as rr
from forklift_core.live.real_assembly import RealRequireFailed

from real_loop_rig import PALLET, Rig
from test_real_loop_console import ask


def _started_of(box):
    """The production adoption hook (``real_run._case_a_started``) on the rig's start and placement."""
    return lambda geometry: rr._case_a_started(SimpleNamespace(  # noqa: SLF001
        cfg=SimpleNamespace(start_rear=(0.0, 0.0, 0.0), check_pallet_pose=PALLET), geometry=geometry), box)


def rig(adopt=False, **kw):
    box: dict = {}
    if adopt:
        kw["started_of"] = _started_of(box)
    r = Rig(frames=True, real_requests=True, operating=True, **kw)
    box["loop"] = r.loop
    r.start()
    r.console_out.clear()
    r.loop.run_deadline_ns = r.now + int(1000 * 1e9)
    r.rows = []
    r.loop.events = r.rows.append
    return r


def register(r, pose=PALLET):
    pid = next(iter(r.core.targets.pallets))
    reply, _ = ask(r, "pallet_register", pallet_id=pid, pose=list(pose))
    assert reply["t"] == "ack", reply
    r.tick(30)
    ask(r, "operator_start")
    return reply["targets_revision"]


def submit(r, pose=PALLET):
    rev = register(r, pose)
    reply, _ = ask(r, "mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=rev)
    return reply


def warned(r, kind):
    return [w for w in r.rows if w.get("t") == "warning" and w["kind"] == kind]


def shift_rear(r, dx=0.0, dy=0.0, dyaw=0.0):
    """The control pose moved (``_rear_now``), not the tape start: the truck pushed after the plan was made."""
    tick = object.__getattribute__(r.core.hooks, "_base")._tick  # noqa: SLF001 -- under the fail-closed wrapper
    orig = tick.slam_rear
    tick.slam_rear = lambda t: np.asarray(orig(t), dtype=float) + np.array([dx, dy, dyaw])


# --- the submit ----------------------------------------------------------------------------------------------------
def test_a_pallet_off_the_approved_placement_is_accepted_with_its_warning():
    r = rig()
    reply = submit(r, (PALLET[0] + 0.11, PALLET[1], PALLET[2]))
    assert reply["t"] == "ack", reply
    w = warned(r, "case_a_placement")
    assert len(w) == 1 and w[0]["mission_id"] == r.core.commands.mission_id and w[0]["pallet_id"] == "P-S10"
    assert w[0]["request_id"] == reply["request_id"]
    assert w[0]["d_m"] == pytest.approx(0.11) and w[0]["tol_m"] == pytest.approx(0.10)
    assert any(x["kind"] == "case_a_placement" for x in r.loop.real_status(r.now)["warnings"])


def test_a_start_residual_is_accepted_with_its_warning_whatever_the_bypass():
    r = rig()
    ask(r, "check_bypass", check="start_pose", on=True)
    r.tick(2)
    r.loop.start_rear = (r.loop.start_rear[0] - 0.2, r.loop.start_rear[1], r.loop.start_rear[2])  # truck 0.2 m off
    reply = submit(r)
    assert reply["t"] == "ack", reply
    w = warned(r, "start_off_tape")
    assert len(w) == 1 and w[0]["where"] == "submit" and w[0]["start_m"] == pytest.approx(0.2)
    assert w[0]["request_id"] == reply["request_id"] and w[0]["mission_id"] == r.core.commands.mission_id


def test_no_start_pose_still_refuses_the_submit():
    r = rig()
    r.loop.start_rear = None
    reply = submit(r)
    assert reply["t"] == "reject" and reply["reason"] == "case_a:start_unknown", reply


def test_a_refused_submit_warns_nothing():
    r = rig()
    r.loop.run_deadline_ns = r.now + int(200 * 1e9)  # run_time_short refuses it
    reply = submit(r, (PALLET[0] + 0.11, PALLET[1], PALLET[2]))
    assert reply["t"] == "reject", reply
    assert not warned(r, "case_a_placement") and not warned(r, "start_off_tape")


def test_the_accepted_submit_of_a_batch_carries_the_warning():
    """Plan 2.1 (Codex plan round 2 P2-3): the first submit refused on an old revision, the second accepted -- the
    placement warning names the second's mission and request."""
    r = rig()
    rev = register(r, (PALLET[0] + 0.11, PALLET[1], PALLET[2]))
    old = r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=rev - 1)
    new = r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=rev)
    r.tick()
    w = warned(r, "case_a_placement")
    assert r.core.commands.mission_id is not None and len(w) == 1, (w, r.core.commands.log[-3:])
    assert w[0]["request_id"] == new != old and w[0]["mission_id"] == r.core.commands.mission_id


# --- the drive -----------------------------------------------------------------------------------------------------
def _pending_run(drift_m: float):
    r = rig()
    ask(r, "check_bypass", check="start_pose", on=True)
    r.tick(2)
    reply = submit(r)
    assert reply["t"] == "ack", reply
    assert r.core.commands.status in ("accepted", "preparing")  # the plan not ready yet: the drift lands in the wait
    r.loop.start_rear = (r.loop.start_rear[0] - drift_m, r.loop.start_rear[1], r.loop.start_rear[2])
    permits = []
    for _ in range(600):
        r.tick()
        permits.append(r.permit.state)
    return r, set(permits)


def test_a_start_left_while_the_plan_is_pending_arms_and_drives_with_a_warning():
    """Plan 6 (the old 281-303 refusal): the tape residual alone arms and drives, with one start_off_tape."""
    r, permits = _pending_run(0.2)
    assert {"ARMING", "DRIVING"} <= permits, sorted(permits)
    w = warned(r, "start_off_tape")
    assert len(w) == 1 and w[0]["where"] == "prepare", w
    _r, control = _pending_run(0.0)
    assert {"ARMING", "DRIVING"} <= control and not warned(_r, "start_off_tape")


def _until(r, cond, n=800):
    for _ in range(n):
        if cond():
            return True
        r.tick()
    return cond()


def test_a_residual_first_seen_at_the_arm_written_in_two_parts_is_warned_once_written():
    """Plan 1.1 #4: the ARM's first bytes out, the tape residual appears, its continuation judged and written whole --
    one start_off_tape with where=arm (the judgement itself never warns)."""
    r = rig()
    assert submit(r)["t"] == "ack"
    host = r.host
    orig = host.next_frame

    def next_frame(now_ns):
        f = orig(now_ns)
        if f is not None and f.kind == "ARM" and not getattr(r, "_split", False):
            r._split = True
            r.transport.stall = True  # the ARM's first bytes only
        return f

    host.next_frame = next_frame
    assert _until(r, lambda: getattr(r, "_split", False) and r.transport._cur is not None)  # noqa: SLF001
    assert not warned(r, "start_off_tape")
    r.loop.start_rear = (r.loop.start_rear[0] - 0.2, r.loop.start_rear[1], r.loop.start_rear[2])
    r.transport.stall = False
    r.tick()
    w = warned(r, "start_off_tape")
    assert len(w) == 1 and w[0]["where"] == "arm", w


def test_a_residual_noted_at_the_arms_first_bytes_survives_its_continuation():
    """Codex impl r1 P2-2: 0.11 m off at the ARM's first bytes, back within tolerance at its continuation -- the frame
    written whole still leaves its start_off_tape (where=arm)."""
    r = rig()
    assert submit(r)["t"] == "ack"
    host = r.host
    orig = host.next_frame

    def next_frame(now_ns):
        f = orig(now_ns)
        if f is not None and f.kind == "ARM" and not getattr(r, "_split", False):
            r._split = True
            r.loop.start_rear = (r.loop.start_rear[0] - 0.11, r.loop.start_rear[1], r.loop.start_rear[2])
            r.transport.stall = True  # judged 0.11 m off, its first bytes only
        return f

    host.next_frame = next_frame
    assert _until(r, lambda: getattr(r, "_split", False) and r.transport._cur is not None)  # noqa: SLF001
    r.loop.start_rear = (r.loop.start_rear[0] + 0.11, r.loop.start_rear[1], r.loop.start_rear[2])  # back on the tape
    r.transport.stall = False
    r.tick()
    w = warned(r, "start_off_tape")
    assert len(w) == 1 and w[0]["where"] == "arm" and w[0]["start_m"] == pytest.approx(0.11), w


def test_a_residual_first_seen_after_the_arm_is_warned_at_the_first_drive():
    r = rig()
    assert submit(r)["t"] == "ack"
    assert _until(r, lambda: any(x.get("t") == "frame_written" and x["kind"] == "ARM" for x in r.rows))
    r.loop.start_rear = (r.loop.start_rear[0] - 0.2, r.loop.start_rear[1], r.loop.start_rear[2])
    assert _until(r, lambda: r.loop._moved_for == r.core.commands.mission_id)  # noqa: SLF001
    w = warned(r, "start_off_tape")
    assert len(w) == 1 and w[0]["where"] == "first_drive", w


def test_no_pose_at_the_arm_still_refuses_it():
    r = rig()
    assert submit(r)["t"] == "ack"
    loop = r.loop
    orig = loop._control_and_output  # noqa: SLF001

    def no_pose(now_ns, t, rec):
        orig(now_ns, t, rec)
        loop._rear_now = None  # noqa: SLF001

    loop._control_and_output = no_pose  # noqa: SLF001
    _until(r, lambda: r.core.commands.status not in ("accepted", "preparing", "running"), 600)
    assert r.core.commands.end_reason == "real:first_byte:not_at_start", r.core.commands.end_reason
    assert [g["verdict"] for g in r.rows if g.get("t") == "gate" and g["kind"] == "ARM"] == ["not_at_start:alarm"]


@pytest.mark.parametrize("dx, dy, dyaw", [(0.0, 0.2, 0.0), (0.2, 0.0, 0.0), (0.0, 0.0, math.radians(10.0))],
                         ids=["sideways", "along", "yaw"])
def test_a_drift_after_the_adoption_refuses_the_first_moving_drive(dx, dy, dyaw):
    """Plan 1.2: the truck pushed between the adoption and its first moving DRIVE -- sideways, along the path (which a
    nearest-segment deviation would not see) or turned in place -- ends the mission ``not_at_plan_start`` with the
    figures on the refusing frame's gate row and one warning."""
    r = rig(adopt=True)
    assert submit(r)["t"] == "ack"
    mid = r.core.commands.mission_id
    assert _until(r, lambda: r.loop._plan_start_rear is not None and r.loop._plan_start_rear[0] == mid)  # noqa: SLF001
    assert r.loop._moved_for != mid  # noqa: SLF001
    shift_rear(r, dx, dy, dyaw)
    _until(r, lambda: any(str(g.get("verdict", "")).startswith("not_at_plan_start") for g in r.rows
                          if g.get("t") == "gate"), 400)
    gate = [g for g in r.rows if g.get("t") == "gate" and str(g.get("verdict", "")).startswith("not_at_plan_start")]
    assert gate and set(gate[0]["figures"]) == {"moved_m", "yaw_deg", "tol_m", "tol_deg"}, gate
    assert len(warned(r, "not_at_plan_start")) == 1
    assert r.loop._moved_for != mid  # noqa: SLF001


def test_a_drift_at_a_half_written_first_drive_refuses_its_continuation():
    """Plan 1.2 / 6: the first moving DRIVE's first bytes out, the truck then pushed 0.2 m -- the continuation is
    refused ``not_at_plan_start`` (the half frame abandoned: link_stuck), the figures on that refusing gate row."""
    r = rig(adopt=True)
    orig = r.loop._book  # noqa: SLF001

    def book(now_ns, seq, speed, *a, **k):
        if speed != 0.0 and k.get("steer") is not None and not getattr(r, "_stalled", False):
            r._stalled = True
            r.transport.stall = True
        return orig(now_ns, seq, speed, *a, **k)

    r.loop._book = book  # noqa: SLF001
    assert submit(r)["t"] == "ack"
    mid = r.core.commands.mission_id
    assert _until(r, lambda: r.transport.partial_frame is not None and getattr(r, "_stalled", False))
    shift_rear(r, dy=0.2)
    r.transport.stall = False
    _until(r, lambda: r.transport.resyncs > 0, 50)
    gate = [g for g in r.rows if g.get("t") == "gate" and str(g.get("verdict", "")).startswith("not_at_plan_start")]
    assert gate and gate[0]["continuing"] is True and gate[0]["figures"]["moved_m"] == pytest.approx(0.2, abs=0.02)
    assert r.loop._moved_for != mid and len(warned(r, "not_at_plan_start")) == 1  # noqa: SLF001


def test_the_view_keeps_a_short_reverse_piece_past_the_pose_cap():
    """Codex impl r1 P3-2: a 30 m approach with a 4 cm reverse piece -- past the 400-pose cap the reverse sample and
    its neighbour stay."""
    from forklift_core.live import real_case_a as rca

    r = rig()
    xs = list(np.arange(0.0, 15.0, 0.02))
    xy = [(x, 0.0) for x in xs] + [(xs[-1] - 0.04, 0.0)] + [(xs[-1] - 0.04 + 0.02 * (i + 1), 0.0) for i in range(750)]
    dirs = [1] * len(xs) + [-1] + [1] * 750
    plan = SimpleNamespace(approach=_stage(xy, dirs), insert=_stage([(30.0, 0.0), (30.3, 0.0)]))
    check = rca.path_check(plan, ((0.0, 0.0), (30.3, 0.0)), d5_lead_m=1.0)
    r.loop.case_a_adopted(0.0, plan, check, ((0.0, 0.0), (30.3, 0.0)))
    poses = r.loop.case_a_view["poses"]
    assert len(poses) <= 400 and sum(1 for p in poses if p[2] < 0) == 1


def test_a_status_that_fails_to_go_out_holds_the_first_moving_drive():
    """Codex impl r2 P2-2: the status carrying the adopted path fails to be made -- the first moving DRIVE waits
    (``case_a_view_unsent``) and nothing moving is written; once a status with the view goes out, it drives."""
    r = rig(adopt=True)
    orig = r.loop.real_status
    state = {"fail": True, "sent_at": None}

    def real_status(now_ns):
        if state["fail"] and r.loop.case_a_view is not None:
            raise RuntimeError("status failed")
        out = orig(now_ns)
        if out.get("case_a_view") is not None and state["sent_at"] is None:
            state["sent_at"] = len(r.transport.sent)
        return out

    r.loop.real_status = real_status
    assert submit(r)["t"] == "ack"
    assert _until(r, lambda: r.loop.case_a_view is not None)
    r.tick(150)
    assert not [d for d in r.loop_drives() if d.left_wheel_rad_s or d.right_wheel_rad_s]
    assert any(g.get("t") == "gate" and g.get("verdict") == "case_a_view_unsent:wait" for g in r.rows)
    state["fail"] = False
    assert _until(r, lambda: any(d.left_wheel_rad_s or d.right_wheel_rad_s for d in r.loop_drives()), 300)
    assert state["sent_at"] is not None
    early = [m for _, k, _, m in r.transport.sent[:state["sent_at"]] if k == "DRIVE"
             and (m.left_wheel_rad_s or m.right_wheel_rad_s)]
    assert not early, "a moving DRIVE went out before the view's status"


def test_the_view_cap_holds_even_past_400_gear_changes():
    """Codex impl r2 P3-2: a path that changes gear at every sample -- the view still has at most 400 poses, the first
    and the last kept."""
    from forklift_core.live import real_case_a as rca

    r = rig()
    xy = [(0.02 * i, 0.0) for i in range(1200)]
    dirs = [1 if i % 2 == 0 else -1 for i in range(1200)]
    plan = SimpleNamespace(approach=_stage(xy, dirs), insert=_stage([(24.0, 0.0), (24.3, 0.0)]))
    check = rca.path_check(plan, ((0.0, 0.0), (24.3, 0.0)), d5_lead_m=0.0)
    r.loop.case_a_adopted(0.0, plan, check, ((0.0, 0.0), (24.3, 0.0)))
    poses = r.loop.case_a_view["poses"]
    assert len(poses) <= 400 and poses[0][:2] == [0.0, 0.0] and poses[-1][0] == pytest.approx(24.3)
    assert sum(1 for p in poses if p[2] < 0) >= 100  # the reverse pieces still drawn (Codex impl r3 P3)


def test_a_plan_made_off_the_tape_drives():
    """Plan 1.2: planned from where the truck stands (off the tape from the start) -- the plan's start is that pose,
    so the recheck passes; the tape residual is a warning."""
    r = rig(adopt=True)
    r.loop.start_rear = (r.loop.start_rear[0] - 0.2, r.loop.start_rear[1], r.loop.start_rear[2])
    assert submit(r)["t"] == "ack"
    mid = r.core.commands.mission_id
    assert _until(r, lambda: r.loop._moved_for == mid)  # noqa: SLF001
    assert warned(r, "start_off_tape") and not warned(r, "not_at_plan_start")


def test_the_adopted_view_is_published_before_the_first_moving_drive():
    """Plan 4: the case-A view goes on the channel (its record row) before the mission's first moving DRIVE is
    written; it carries the mission id and clears when the mission ends."""
    r = rig(adopt=True)
    assert submit(r)["t"] == "ack"
    mid = r.core.commands.mission_id
    assert _until(r, lambda: r.loop._moved_for == mid)  # noqa: SLF001
    pub = [i for i, x in enumerate(r.rows) if x.get("t") == "case_a_view_published" and x["mission_id"] == mid]
    moving = [i for i, x in enumerate(r.rows) if x.get("t") == "frame_written" and x["kind"] == "DRIVE"]
    assert pub and moving and pub[0] < moving[-1]
    view = r.loop.real_status(r.now)["case_a_view"]
    assert view["mission_id"] == mid and view["poses"][0][:2] == [0.0, 0.0] and view["replanned_since"] is False
    r.core.commands.terminate("cancelled", 0.0, "test")
    assert r.loop.real_status(r.now)["case_a_view"] is None


# --- the adoption (real_run._case_a_started) ------------------------------------------------------------------------
def _stage(xy, dirs=None):
    poses = np.array([[x, y, 0.0] for x, y in xy])
    return SimpleNamespace(poses=poses, directions=np.array(dirs if dirs is not None else [1] * len(xy)))


class _Loop:
    check_pallet_pose = (3.0, 0.0, 0.0)  # the assembly gives it S10-A's, a placing on the map its own
    case_a_no_room = None

    def __init__(self):
        self.calls = []

    def case_a_adopted(self, t, plan, check, seg):
        self.calls.append((check.refusals, check.warnings, dict(check.figures)))


def _started(alignment=0.8):
    loop = _Loop()
    prep = SimpleNamespace(cfg=SimpleNamespace(start_rear=(0.0, 0.0, 0.0), check_pallet_pose=(3.0, 0.0, 0.0)),
                           geometry=SimpleNamespace(inserted_offset_m=1.0, alignment_straight_m=alignment))
    return rr._case_a_started(prep, {"loop": loop}), loop  # noqa: SLF001


def test_a_corridor_breach_or_an_approach_reverse_is_adopted_with_a_warning():
    started, loop = _started(alignment=0.1)
    started(0.0, {}, SimpleNamespace(approach=_stage([(0.0, 0.0), (1.0, 0.2)]),
                                     insert=_stage([(1.0, 0.0), (2.0, 0.0)])), None)
    started(0.0, {}, SimpleNamespace(approach=_stage([(0.0, 0.0), (0.5, 0.0), (0.4, 0.0), (1.0, 0.0)], [1, 1, -1, 1]),
                                     insert=_stage([(1.0, 0.0), (2.0, 0.0)])), None)
    assert loop.calls[0][1] == ["case_a:approach_outside_corridor"]
    assert loop.calls[1][1] == ["case_a:approach_reverse"] and loop.calls[1][2]["reverse_m"] == pytest.approx(0.1)


def test_the_corridor_is_to_where_the_pallet_is_placed_now():
    """Map placement D6: not to S10-A's spot, which the pallet left."""
    started, loop = _started(alignment=0.1)
    straight = SimpleNamespace(approach=_stage([(0.0, 0.0), (1.0, 0.5)]), insert=_stage([(1.0, 0.5), (2.0, 1.0)]))
    started(0.0, {}, straight, None)
    loop.check_pallet_pose = (3.0, 1.0, 0.0)
    started(0.0, {}, straight, None)
    assert "case_a:approach_outside_corridor" in loop.calls[0][1] and loop.calls[1][1] == []
    loop.check_pallet_pose = None
    with pytest.raises(RealRequireFailed, match="case_a:placement_unset"):
        started(0.0, {}, straight, None)


@pytest.mark.parametrize("approach, insert, why", [
    ([(0.0, 0.0), (1.0, 0.0)], [(1.0, 0.0), (1.5, 0.0), (1.4, 0.0)], "case_a:insert_reverse"),
    ([(0.0, 0.0), (0.5, 0.0), (0.4, 0.0), (1.0, 0.0)], [(1.0, 0.0), (2.0, 0.0)], "case_a:approach_reverse_in_d5_lead"),
])
def test_a_structural_path_refusal_still_raises(approach, insert, why, ):
    dirs = [1] + [1 if b[0] >= a[0] else -1 for a, b in zip(approach, approach[1:])]
    idirs = [1] + [1 if b[0] >= a[0] else -1 for a, b in zip(insert, insert[1:])]
    started, loop = _started(alignment=0.8)  # 0.8 + 0.2 lead: the reverse ending 0.6 m before the end is within
    with pytest.raises(RealRequireFailed, match=why):
        started(0.0, {}, SimpleNamespace(approach=_stage(approach, dirs), insert=_stage(insert, idirs)), None)
    assert loop.calls == []
    # what the console says of it (lead 2026-12-17): the way back the truck lacks, and how far a push does it. The second
    # plan's longer straight (0.8 m -> 1.01 m) backs off that much further than the first's 0.1 m
    assert loop.case_a_no_room == (None if "insert" in why else
                                   {"need_m": pytest.approx(0.31), "push_m": pytest.approx(0.1), "pallets": []})


def test_in_a_narrow_aisle_the_straight_alone_is_asked_of_the_first_way():
    """The block opposite stands where the first frame's lead would begin: the way the HIL drove, its last reverse 0.3 m before the end,
    was refused by the real truck's adoption alone (Codex 2026-12-27)."""
    near = SimpleNamespace(approach=_stage([(0.0, 0.0), (0.8, 0.0), (0.7, 0.0), (1.0, 0.0)], [1, 1, -1, 1]),
                           insert=_stage([(1.0, 0.0), (2.0, 0.0)]))
    for narrow in (False, True):
        loop = _Loop()
        prep = SimpleNamespace(cfg=SimpleNamespace(start_rear=(0.0, 0.0, 0.0), check_pallet_pose=(3.0, 0.0, 0.0)),
                               geometry=SimpleNamespace(inserted_offset_m=1.0, alignment_straight_m=0.25),
                               planner=SimpleNamespace(spot_turns=narrow))
        started = rr._case_a_started(prep, {"loop": loop})  # noqa: SLF001
        if narrow:
            started(0.0, {}, near, None)
            assert loop.calls[0][0] == []
        else:
            with pytest.raises(RealRequireFailed, match="approach_reverse_in_d5_lead"):
                started(0.0, {}, near, None)


def test_the_pallets_that_took_the_second_plans_way_back_are_told_and_a_taken_one_is_marked():
    """Codex 2026-12-17: one put down behind the truck, and the page said to push the truck back into it."""
    near = SimpleNamespace(approach=_stage([(0.0, 0.0), (0.5, 0.0), (0.4, 0.0), (1.0, 0.0)], [1, 1, -1, 1]),
                           insert=_stage([(1.0, 0.0), (2.0, 0.0)]))
    started, loop = _started(alignment=0.8)
    loop.core = SimpleNamespace(state={"async_plans": [{"lead_retry": {"taken": False, "blocking_pallets": ["P-2"]}}]})
    with pytest.raises(RealRequireFailed):
        started(0.0, {}, near, None)
    assert loop.case_a_no_room["pallets"] == ["P-2"]
    started, loop = _started(alignment=0.1)
    loop.core = SimpleNamespace(state={"async_plans": [{"lead_retry": {"taken": True}}]})
    started(0.0, {}, near, None)
    assert loop.calls[0][2]["planned_again"] is True


# --- the record's obj (plan 1.5) ------------------------------------------------------------------------------------
def test_the_record_row_keeps_numbers_and_cuts_what_is_too_big():
    row = rr.record_row("pocket", {"d": 1.5, "n": 3, "ok": True, "none": None, "f": np.float64(2.0),
                                   "other": {1, 2}.__class__.__name__, "obj": SimpleNamespace(a=1), "nan": math.nan})
    assert row["obj"]["d"] == 1.5 and row["obj"]["n"] == 3 and row["obj"]["ok"] is True and row["obj"]["none"] is None
    assert row["obj"]["f"] == 2.0 and row["obj"]["obj"] == "namespace(a=1)" and row["obj"]["nan"] == "nan"
    long = rr.record_row("x", list(range(100)))
    assert len(long["obj"]) == 65 and long["obj"][-1] == {"truncated": True}
    deep = rr.record_row("x", [[[[[1]]]]])
    assert deep["obj"] == [[[[{"truncated": True}]]]]
    text = rr.record_row("x", "a" * 2000)
    assert text["obj"]["truncated"] is True and len(text["obj"]["text"]) == 1024
    big = rr.record_row("x", {str(i): "b" * 1000 for i in range(20)})
    assert big["obj"]["truncated"] is True and big["obj"]["bytes"] > 8192
    cyc = []
    cyc.append(cyc)
    bad = rr.record_row("x", cyc)
    assert bad["obj_error"] == "ValueError" and "obj" not in bad
