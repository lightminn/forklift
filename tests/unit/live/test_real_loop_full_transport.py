"""Transport plan PR-a (docs/plans/2026-12-03-real-full-pipeline.md): the full transport mission on the fake truck --
S10's stop at the carry height off, the operator's lifted / settled / withdrawn answers, to complete."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_loop import mission_done
from forklift_core.mcu_link.messages import Disarm, Drive, Mode

from real_loop_rig import Rig


def run_until(r, cond, limit=20000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} status {r.core.commands.status} "
                         f"end {r.core.commands.end_reason} permit {r.permit.state} last {r.loop.records[-1]}")


def transport_rig(**kw):
    r = Rig(frames=True, operator="confirm_all", full_transport=True, **kw)
    r.start()
    r.submit()
    return r


def stages(r):
    return [e["to"] for e in r.core.state["transitions"]]


def test_the_full_transport_mission_runs_to_complete_and_ends_done_through_the_latch():
    """PR-a 8: complete ends the mission ``done`` in the same tick -- wheels 0 from then on, collected once, the
    authority left through the common latch (DISARM), the result ``mission_done``."""
    r = transport_rig()
    run_until(r, lambda rec: r.core.ms.phase == "complete")
    k = len(r.transport.sent)
    assert r.core.commands.status == "done" and r.core.commands.end_reason == "complete"
    assert stages(r) == ["approach", "insert", "lift", "extract", "transport", "lower", "withdraw", "settle",
                         "return_home", "home_settle", "complete"]
    assert [kind for kind, _ in r.asked] == ["lifted", "settled", "withdrawn"]
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    sent = [m for _, _, _, m in r.transport.sent[k - 1:]]
    drives = [m for m in sent if isinstance(m, Drive)]
    assert all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in drives)  # nothing moving after complete
    assert any(isinstance(m, Disarm) for m in sent) and r.mcu.mode == Mode.DISARMED
    results = r.loop.session.results
    assert [(e["outcome"], e["reason"]) for e in results] == [("done", "complete")]
    assert mission_done(results)
    assert r.core.field_recovery is None  # a delivered pallet opens no field recovery


def test_mission_done_is_a_done_result_whose_collection_held():
    assert mission_done([{"outcome": "done", "reason": "complete"}])
    assert not mission_done([])
    assert not mission_done([{"outcome": "recovery_required", "reason": "s10_lifted"}])
    assert not mission_done([{"outcome": "done", "reason": "complete", "collect_failed": "RuntimeError:x"}])
    # the session's last mission decides (an earlier done does not stand for a later failure)
    assert not mission_done([{"outcome": "done", "reason": "complete"}, {"outcome": "failed", "reason": "x"}])


# --- PR-a 3: the real cusp monitor on the loop ------------------------------------------------------------------------
from real_loop_rig import CuspPath  # noqa: E402


def test_a_normal_cusp_in_the_transport_and_the_return_passes_to_complete():
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1),
                   "return_home": lambda rear: CuspPath(float(rear[0]), -0.1, 0.0, -1)}
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert r.core.hooks.cusp_monitor().records == []


def test_a_heading_miss_at_a_transport_cusp_stands_on_sent_zero_frames_then_ends_cusp_off_tolerance():
    """0.2 rad asked at the cusp, about 0.12 left on arrival (the tracker's cusp tolerance 0.05; a smaller miss the
    tracker steers out before the cusp): the tracker fails, the monitor holds; the loop
    sends wait frames (wheels 0), counts 5 s of a measured stand from the first one written, warns and ends -- no
    exception, no emergency."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.2)}
    events = []
    r.loop.events = events.append
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.hooks.cusp_monitor().stop is not None)
    stop = r.core.hooks.cusp_monitor().stop
    assert stop["reason"] == "failed" and stop["phase"] == "transport" and stop["yaw_error_rad"] > 0.05
    k, t0 = len(r.transport.sent), r.loop._t(r.now)  # noqa: SLF001
    run_until(r, lambda rec: r.core.commands.status != "running")
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert 5.0 <= r.loop._t(r.now) - t0 <= 6.0  # noqa: SLF001 -- the stand from the first zero frame written
    drives = [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)]
    assert drives and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in drives)
    warn = [e for e in events if e.get("t") == "warning"]
    assert [w["kind"] for w in warn] == ["cusp_off_tolerance"] and warn[0]["yaw_error_rad"] == stop["yaw_error_rad"]
    assert not any(rec.branch == "emergency" for rec in r.loop.records)
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert [(e["outcome"], e["reason"]) for e in r.loop.session.results] == [("failed", "cusp_off_tolerance")]


def test_an_obstacle_stop_just_before_a_transport_cusp_is_the_layers_and_the_transport_completes_after_it():
    """Codex PR-a independent round 1 P2-2: 4 cm before a cusp the obstacle permission holds the truck at zero for
    4 s (its own stop, not a cusp stall); once it lets go the transport goes on through the cusp to complete."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1)}
    blocked = {"on": False}
    perm = r.core.permission

    def permission(*a, **k):
        res = perm(*a, **k)
        if blocked["on"]:
            res.allowed, res.why, res.requested_speed = 0.0, "occupied", 0.0
        return res
    r.core.permission = permission
    r.start()
    r.submit()

    def near(rec):
        tr = r.core.trackers.get("transport") if r.core.ms.phase == "transport" else None
        return tr is not None and int(tr.leg_end_index) != len(tr.path_arrays()[0]) - 1 \
            and tr.leg_remaining_m() < 0.04
    run_until(r, near)
    blocked["on"] = True
    r.tick(200)
    assert r.core.hooks.cusp_monitor().stop is None
    blocked["on"] = False
    run_until(r, lambda rec: r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert r.core.hooks.cusp_monitor().records == []


def test_a_creeping_stall_before_a_transport_cusp_stands_on_zero_then_ends_cusp_off_tolerance():
    """PR-a 2: the wheels stop turning 4 cm before a cusp while the tracker keeps asking a creep -- after 2 s without
    1 cm of progress the monitor holds (``no_progress``), the loop sends wheels 0 at once, stands 5 s on sent zero
    frames and ends ``cusp_off_tolerance`` -- no exception, no emergency."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1)}
    frozen = {"on": False}
    orig = r.mcu.advance

    def advance(dt_us):  # both wheels held (as against a kerb): the counts and rates do not move
        counts = list(r.mcu.counts)
        orig(dt_us)
        if frozen["on"]:
            r.mcu.counts, r.mcu.rate = counts, [0.0, 0.0]
    r.mcu.advance = advance
    events = []
    r.loop.events = events.append
    r.start()
    r.submit()

    def near(rec):
        tr = r.core.trackers.get("transport") if r.core.ms.phase == "transport" else None
        return tr is not None and int(tr.leg_end_index) != len(tr.path_arrays()[0]) - 1 \
            and tr.leg_remaining_m() < 0.04
    run_until(r, near)
    frozen["on"] = True
    k, t0 = len(r.transport.sent), r.loop._t(r.now)  # noqa: SLF001
    for _ in range(400):
        k_tick = len(r.transport.sent)
        r.tick()
        if r.core.hooks.cusp_monitor().stop is not None:
            break
    stop = r.core.hooks.cusp_monitor().stop
    assert stop is not None and stop["reason"] == "no_progress" and stop["phase"] == "transport"
    # the detection tick's own output: wheels 0 on both sides (Codex transport round 23 P1)
    on_tick = [m for _, _, _, m in r.transport.sent[k_tick:] if isinstance(m, Drive)]
    assert on_tick and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in on_tick), on_tick
    t_stop, k_stop = r.loop._t(r.now), k_tick  # noqa: SLF001
    # the 2 s window may already hold the last millimetres of the slow approach before the freeze
    assert 1.5 <= t_stop - t0 <= 2.5
    creep = [m for _, _, _, m in r.transport.sent[k:k_stop] if isinstance(m, Drive) and m.left_wheel_rad_s]  # before
    assert creep, "the tracker kept asking while held"
    run_until(r, lambda rec: r.core.commands.status != "running")
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert 5.0 <= r.loop._t(r.now) - t_stop <= 6.0  # noqa: SLF001
    drives = [m for _, _, _, m in r.transport.sent[k_stop:] if isinstance(m, Drive)]
    assert drives and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in drives)
    assert [e["kind"] for e in events if e.get("t") == "warning"] == ["cusp_off_tolerance"]
    assert not any(rec.branch == "emergency" for rec in r.loop.records)


LOADED_PHASES = ("lift", "extract", "transport", "lower")  # the core's _refresh_for_new_leg list


def test_one_loaded_state_reaches_every_permit_layer_and_slam_site_and_matches_the_core_phase_list():
    """PR-a 4: the loop's ``loaded()`` (the cargo's permit outline) is the one value the permission, its watch, the
    paused tick, the live leg, the stall step, the SLAM replies, the layer refresh and the core's ``hooks.loaded`` see;
    on the normal path it is the core's own phase list."""
    r = transport_rig()
    core, seen = r.core, []

    def spy(name, pos):
        fn = getattr(core, name)

        def wrapped(*a, **k):
            seen.append((name, core.ms.phase, bool(a[pos])))
            return fn(*a, **k)
        setattr(core, name, wrapped)

    for name, pos in (("permission", 4), ("permission_watch", 3), ("paused_tick", 3), ("live_leg", 2),
                      ("docking_and_stall", 5), ("slam_replies", 2)):
        spy(name, pos)
    # the layer key's loaded part (the rig's full run has no real layer: its synthetic scan would see the carried
    # pallet -- the HIL completion test keeps the pallet out of the scan plane)
    layer_ctx = r.loop._layer_context
    r.loop._layer_context = lambda: (lambda c: (seen.append(("layer", core.ms.phase, bool(c[2]))), c)[1])(layer_ctx())
    hooks_loaded = []

    def step(rec):
        hooks_loaded.append((core.ms.phase, bool(core.hooks.loaded())))
        r.loop._layer_context()
        return core.ms.phase == "complete"
    run_until(r, step)
    wrong = [s for s in seen if s[2] != (s[1] in LOADED_PHASES)]
    assert not wrong, wrong[:5]
    assert all(v == (p in LOADED_PHASES) for p, v in hooks_loaded)
    assert {("permission", "transport", True), ("live_leg", "transport", True), ("layer", "transport", True)} \
        <= set(seen)
    assert r.loop.loaded() is False  # complete: the forks are empty


def test_a_live_leg_plan_wait_stays_open_until_its_answer_and_leaves_the_work_time():
    """PR-a 12 (transport plan 13th round P2-2): the loop closes only the ARM wait it opened when the permit is ready;
    the core's plan wait (a live leg's request) stays open until the answer is adopted, so it is out of
    ``work_elapsed``."""
    r = transport_rig()
    r.live_leg_hold_ticks = 50  # 1 s at the 20 ms tick
    cmds = r.core.commands
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.core.pending is not None)
    begin = cmds.waits[-1][0]
    run_until(r, lambda rec: r.core.pending is None)
    span = cmds.waits[-1]
    assert span[0] == begin and span[1] is not None and span[1] - begin >= 0.99
    assert cmds.work_elapsed(begin, span[1]) == 0.0
    # the ARM wait of the first adoption closed once the permit was ready
    assert r.permit.state in (ra.READY, ra.DRIVING)


def hold_rig():
    """A 1.34 m hold (approach 0.69 m + insert 0.65 m) and a 0.65 m extract on the real SLAM tracker."""
    from real_loop_rig import Plan

    return transport_rig(reloc=True, plan=Plan(0.69, 1.34))


def test_the_hold_limit_covers_the_extract_until_the_release_then_returns_to_the_base():
    """PR-a 5: past the extract entry the hold's limit is max(1.5, h0 + L_extract + 0.05) for that hold -- the tracker
    and every readiness check read it, no hold_too_long over a 1.34 m + 0.65 m hold; the release gives the base back;
    the first extension past the base is one record line."""
    r = hold_rig()
    seen, keys = [], {}

    def step(rec):
        if r.core.ms.phase == "extract":
            keys.setdefault("extract", r.loop._hold_key())
            seen.append((r.loop.hold_limit_now(), r.tracker.hold_limit_m, r.tracker.hold_travel_m))
        return "extract" in keys and r.loop._hold_key() != keys["extract"]  # released (a new hold may follow)
    run_until(r, step)
    r.tick()  # the tracker takes the limit at its next read
    assert r.core.commands.end_reason is None and r.permit.state in (ra.READY, ra.DRIVING)
    lim = seen[-1][0]
    assert lim == pytest.approx(1.33 + 0.65 + 0.05, abs=0.03) and all(a == b for a, b, _ in seen)
    assert max(h for _, _, h in seen) > ra.HOLD_MAX_M
    rows = [w for w in r.loop.warnings if w["kind"] == "hold_extract_allowance"]
    assert len(rows) == 1 and rows[0]["limit_m"] == pytest.approx(lim)
    assert rows[0]["extract_m"] == pytest.approx(0.65, abs=1e-6) and rows[0]["h0_m"] == pytest.approx(1.33, abs=0.03)
    assert r.loop.hold_limit_now() == ra.HOLD_MAX_M == r.tracker.hold_limit_m


def test_an_authority_stop_in_the_extract_gives_the_hold_its_base_limit_back():
    r = hold_rig()
    run_until(r, lambda rec: r.core.ms.phase == "extract" and r.loop.hold_limit_now() > ra.HOLD_MAX_M)
    r.permit.latch(r.now, "test_stop")
    assert r.loop.hold_limit_now() == ra.HOLD_MAX_M


def test_a_new_hold_at_the_same_pose_after_the_release_does_not_get_the_old_allowance():
    """PR-a 5 (Codex transport plan round 17 P1): the hold's key carries the tracker's release count -- a hold begun
    again at the very pose the extended one began at is a new hold, at the base limit."""
    r = hold_rig()
    keys = {}

    def step(rec):
        if r.core.ms.phase == "extract":
            keys.setdefault("extract", r.loop._hold_key())
        return "extract" in keys and r.loop._hold_key() != keys["extract"]
    run_until(r, step)
    assert r.tracker.mode == "holding"  # the delivery's hold, begun in the transport
    r.tracker._hold_start = keys["extract"][-1]  # as if it began where the extended one did
    assert r.loop.hold_limit_now() == ra.HOLD_MAX_M


def test_the_release_wait_ticks_are_wait_frames_and_keep_the_allowance():
    """PR-a 5 (Codex transport plan round 17 P2): the hold's deferred release stands on wait frames (wheels 0 at once,
    the old queue dropped: no continuation of an earlier moving DRIVE) while the extract's allowance holds."""
    r = hold_rig()
    orig, seen = r.core.release_gate, []

    def gate(t, rear, **kw):
        res = orig(t, rear, **kw)
        seen.append(bool(res.releasing))
        return res
    r.core.release_gate = gate
    rows = []

    def step(rec):
        if seen and seen[-1]:
            rows.append((r.loop._wait_reason, r.loop.hold_limit_now(), [b for b in rec.seqs]))
        return r.core.ms.phase == "lower"
    run_until(r, step)
    assert len(rows) >= 2
    assert all(w == "slam_release" for w, _, _ in rows)
    assert all(lim > ra.HOLD_MAX_M for _, lim, _ in rows[:-1])


def test_the_tick_that_schedules_the_release_already_stands_on_a_wait_frame():
    """PR-a 5 (Codex transport plan round 18 P2): the extract -> transport transition schedules the release late in
    its tick; that very tick's output is the wait frame too (wheels 0 in what it writes, no earlier DRIVE continued)."""
    r = hold_rig()
    hits = []

    def step(rec):
        before = step.pending
        step.pending = (r.core.slam or {}).get("pending_release")
        if before is None and step.pending is not None:
            sent = {seq: m for _, _, seq, m in r.transport.sent}
            hits.append((r.loop._wait_reason, [sent.get(s) for s in rec.seqs]))
        return bool(hits)
    step.pending = None
    run_until(r, step)
    why, frames = hits[0]
    assert why == "slam_release"
    drives = [m for m in frames if isinstance(m, Drive)]
    assert drives, frames  # a DRIVE really written on that tick (Codex round 19 P2: not vacuously all-zero)
    assert all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in drives)


def test_a_half_moving_drive_before_the_release_is_never_finished_by_its_wait_frames():
    """PR-a 5 (Codex transport plan round 19 P2): the extract's last moving DRIVE left half written (its first bytes
    only) is not finished by what follows -- the extract's end brakes on zero DRIVEs and the release's wait frames
    drop the old queue, so the half frame either is abandoned (the link reset, the stop side) or never completes."""
    def last_moving_tick():
        r = hold_rig()
        n, pending, last = 0, None, None
        while True:
            k = len(r.transport.sent)
            r.tick()
            n += 1
            if any(isinstance(m, Drive) and m.left_wheel_rad_s for _, _, _, m in r.transport.sent[k:]):
                last = n
            before, pending = pending, (r.core.slam or {}).get("pending_release")
            if before is None and pending is not None:
                return last, n
            assert n < 8000
    m, n = last_moving_tick()
    assert m is not None and m < n
    r = hold_rig()
    for _ in range(m - 1):
        r.tick()
    r.transport.stall = True  # the extract's last moving DRIVE: only its first bytes out
    r.tick()
    half = r.transport.partial_frame
    assert half is not None and getattr(half, "nonzero", False), half
    r.transport.stall = False
    k = len(r.transport.sent)
    for _ in range(n - m + 5):
        r.tick()
    finished = [seq for _, _, seq, _m in r.transport.sent[k:] if seq == (int(half.seq) & 0xFFFF)]
    assert not finished, (finished, r.loop.records[-1])
    assert r.transport.resyncs >= 1, r.loop.records[-1]  # abandoned with the link reset (the stop side)


def test_a_live_legs_plan_wait_keeps_the_obstacle_watch_each_tick():
    """Codex PR-a independent round 3 P2-1: the cusp watch's obstacle note must not cut the permission's plan-wait
    branch -- standing in a live leg's plan wait, the watch is asked every tick (the console's limit and reason)."""
    r = transport_rig()
    r.live_leg_hold_ticks = 50
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.core.pending is not None)
    calls, watch = [], r.core.permission_watch

    def permission_watch(*a, **k):
        calls.append(r.now)
        return watch(*a, **k)
    r.core.permission_watch = permission_watch
    r.tick(3)
    assert r.core.pending is not None and len(calls) == 3


def test_the_withdrawn_check_opens_on_the_measured_stand_whatever_the_speed_bound(monkeypatch):
    """HIL full transport (ws1, 2026-12-06): standing after the withdrawal, the encoder speed's bound never fell under
    0.01 m/s -- its acceleration x (half interval + age) alone is 0.0166 m/s at 20 ms of age, and the HIL's measured
    delay is 28 ms -- so the withdrawn check never asked and the run stood in settle until its deadline. The real
    truck stands on its measured stand (``slam["stop_now"]``, as the SLAM-off standing); the transport completes."""
    from dataclasses import replace

    from forklift_core.live import real_loop as rl

    orig = rl.encoder_speed

    def encoder_speed(*a, **k):
        reading = orig(*a, **k)
        sp = reading.speed
        if not sp.valid:
            return reading
        return replace(reading, speed=replace(sp, bound_mps=max(float(sp.bound_mps), 0.021)))
    monkeypatch.setattr(rl, "encoder_speed", encoder_speed)
    r = transport_rig()
    run_until(r, lambda rec: r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_slow_adoption_tick_while_standing_is_the_emergency():
    """HIL full transport (ws1 job 24833): standing in a live leg's plan wait, the tick that took the answer ran past
    the STATE's 50 ms age at the hold's first byte. That stays ① (the stop side, Codex PR-a independent round 1: a
    wait there could not outlive the host's own receipt gap at the next tick, and held a correcting axis on); slow
    ticks are taken on at their cause (the run's frozen start-up heap and bounded records)."""
    MS = 1_000_000
    r = transport_rig()
    r.live_leg_hold_ticks = 50
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.core.pending is not None)
    job = r.core.pending.job
    run_until(r, lambda rec: job in r.jobs.answers)
    r.tick_cost_ns = 52 * MS
    rec = r.tick()
    assert rec.branch == "emergency" and "measurement_stale" in str(rec.reason), (rec.branch, rec.reason)


def test_a_b_approach_done_is_not_the_sessions_end():
    """PR-c2 C6 (Cx-P1-3, Ay-6): the full transport's end binds to a collected ``complete``; B's ``approach_only_done``
    keeps the session open for C."""
    assert not mission_done([{"outcome": "done", "reason": "approach_only_done"}])
    assert mission_done([{"outcome": "done", "reason": "approach_only_done"}, {"outcome": "done", "reason": "complete"}])
