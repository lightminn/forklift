"""Transport plan PR-c1 C1 (docs/plans/2026-12-03-real-full-pipeline.md, PR-c rows): in the
stretches where the obstacle permission does not act (extract, the non-certified withdraw, the transport's delivery
straight) the real loop applies the same tick's layer limit last, as the final DRIVE cap; a zero there is an obstacle
hold on a wait frame, not a zero ``_auto_drive`` that can still carry the previous motion."""

from real_loop_rig import Rig

ON = {"real_transport_core": True, "real_stop_replans": 2,
      "cusp_heading_pending_phases": ("transport", "return_home"), "cusp_heading_pending_rad": 0.08,
      "real_cusp_release_rad": 0.070, "real_cusp_release_phases": ("return_home",)}
ENDED = ("done", "failed", "cancelled", "recovery_required")


def run_until(r, cond, limit=20000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} status {r.core.commands.status} "
                         f"end {r.core.commands.end_reason}")


def capped_rig(phase, options=ON):
    """The full transport on the fake truck with the layer's answer zeroed (``occupied``) in ``phase`` while
    ``blocked['on']``."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=options)
    blocked = {"on": False}
    perm = r.core.permission

    def permission(*a, **k):
        res = perm(*a, **k)
        if blocked["on"] and r.core.ms.phase == phase:
            res.allowed, res.why = 0.0, "occupied"
        return res
    r.core.permission = permission
    r.start()
    r.submit()
    return r, blocked


def moving(drives):
    return [m for m in drives if m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0]


def test_a_zero_layer_limit_in_the_extract_stands_the_truck_on_wait_frames():
    r, blocked = capped_rig("extract")
    run_until(r, lambda rec: r.core.ms.phase == "extract" and abs(r.loop.speed.signed_mps) > 0.01)
    blocked["on"] = True
    r.tick(5)  # the slew's last output and the stop
    k = len(r.transport.sent)
    r.tick(100)
    assert r.core.ms.phase == "extract"
    assert not moving(r.loop_drives(k)), "the extract went on under a zero layer limit"
    assert r.loop.records[-1].reason == "cap_zero" or r.loop._wait_reason == "cap_zero"  # noqa: SLF001
    blocked["on"] = False
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_without_the_transport_core_the_extract_keeps_its_old_behaviour():
    """The option off: the layer's zero does not reach the extract's output (as before PR-c1)."""
    r, blocked = capped_rig("extract", options={})
    run_until(r, lambda rec: r.core.ms.phase == "extract" and abs(r.loop.speed.signed_mps) > 0.01)
    blocked["on"] = True
    k = len(r.transport.sent)
    r.tick(20)
    assert moving(r.loop_drives(k))


def test_a_tick_that_enters_a_c1_stretch_moves_only_under_that_ticks_key():
    """Codex PR-c round 1 P1-1: on every tick that enters a C1 stretch (lift -> extract, lower -> withdraw, ...) a
    moving frame goes out only with the limit asked under that tick's final (phase, key) -- the phase steps before the
    permission is asked, so the entering tick is asked under the new phase; the mission still completes."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    r.start()
    r.submit()
    entered = []
    prev = r.core.ms.phase
    for _ in range(20000):
        k = len(r.transport.sent)
        r.tick()
        ph = r.core.ms.phase
        if ph != prev and r.loop._c1_stretch():  # noqa: SLF001
            entered.append((prev, ph, r.loop._c1_key, bool(moving(r.loop_drives(k)))))  # noqa: SLF001
        prev = ph
        if r.core.commands.status in ENDED:
            break
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert ("lift", "extract") in [(a, b) for a, b, _, _ in entered], entered
    for a, b, key, mv in entered:
        assert key == (b, None) or not mv, (a, b, key, mv)


def test_a_key_change_after_the_permission_waits_for_the_new_keys_answer():
    """A layer key that changes after the tick's permission was asked (``live_leg`` installing a leg) leaves no limit
    under the final key: that tick stands on a ``cap_key_wait`` wait frame, the next tick asks again and goes on."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    key = {"n": 0}
    r.loop._layer_key = lambda: key["n"]  # noqa: SLF001
    leg = r.core.live_leg
    bump = {"on": False}

    def live_leg(*a, **kw):
        if bump["on"]:
            key["n"] += 1
            bump["on"] = False
        return leg(*a, **kw)
    r.core.live_leg = live_leg
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "extract" and abs(r.loop.speed.signed_mps) > 0.01)
    bump["on"] = True
    k = len(r.transport.sent)
    r.tick()
    assert r.loop._wait_reason == "cap_key_wait"  # noqa: SLF001
    assert not moving(r.loop_drives(k))
    k = len(r.transport.sent)
    r.tick(3)
    assert moving(r.loop_drives(k)), "the next tick, asked under the new key, did not go on"
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def _extract_moving(options=ON):
    r, blocked = capped_rig("extract", options)
    run_until(r, lambda rec: r.core.ms.phase == "extract" and abs(r.loop.speed.signed_mps) > 0.01)
    return r, blocked


def test_an_unsent_moving_drive_is_swapped_for_the_wait_frame_on_a_zero_cap():
    """C1 (f), Codex PR-c round 2 P2-1: a moving DRIVE whose first byte met EAGAIN stays unsent; the next tick's zero
    cap sets the loop's own wait reason (``cap_zero``) and the frame that goes out is the wait frame -- the held
    moving DRIVE never follows it."""
    r, blocked = _extract_moving()
    r.transport.eagain = {"DRIVE"}
    k = len(r.transport.sent)
    r.tick()
    assert not r.loop_drives(k), "the EAGAIN tick wrote a DRIVE"
    r.transport.eagain = set()
    blocked["on"] = True
    r.tick()
    assert r.loop._wait_reason == "cap_zero"  # noqa: SLF001
    drives = r.loop_drives(k)
    assert drives and not moving(drives), drives


def test_a_partly_written_moving_drive_is_not_finished_on_a_zero_cap():
    """C1 (f): a moving DRIVE whose first bytes went out and then stalled is not finished once the cap is zero -- the
    started frame meets the gate again, is refused and abandoned (the link reopened), and the first frame after it is
    the DISARM (the existing ``link_stuck`` stop); no moving DRIVE follows."""
    r, blocked = _extract_moving()
    r.transport.stall = True
    r.tick()
    partial = r.transport.partial_frame
    assert partial is not None and partial.kind == "DRIVE"
    blocked["on"] = True
    r.transport.stall = False
    k = len(r.transport.sent)
    r.tick(10)
    sent = [(kind, seq) for _, kind, seq, _ in r.transport.sent[k:]]
    assert (partial.kind, partial.seq) not in sent, "the half-written moving DRIVE was finished under a zero cap"
    assert r.transport.resyncs == 1 and sent and sent[0][0] == "DISARM", sent
    assert not moving(r.loop_drives(k))


def test_a_zero_cap_gives_one_cause_row_per_change_not_per_scan():
    """C2a: entering a zero cap in a C1 stretch gives one ``cap_zero`` row (check, direction, reason, key, newest scan,
    the tick's final send); holding at zero over newer scans adds none; a changed reason adds one; a key wait gives its
    own row."""
    r, blocked = _extract_moving()
    r.events = []
    r.loop.events = r.events.append
    perm = r.core.permission
    why = {"v": "occupied"}

    def permission(*a, **kw):
        res = perm(*a, **kw)
        if blocked["on"]:
            res.allowed, res.why = 0.0, why["v"]
        return res
    r.core.permission = permission
    blocked["on"] = True
    r.tick(20)  # the stop: the winning check may change once while the truck slows (one direction -> both)
    rows = [e for e in r.events if e.get("t") == "cap_zero"]
    assert 1 <= len(rows) <= 2, rows
    row = rows[0]
    assert row["reason"] == "occupied" and row["phase"] == "extract"
    assert {"check", "direction", "key", "scan_s", "sent"} <= set(row), row
    assert row["sent"] == "wait:cap_zero", row
    n = len(rows)
    r.tick(60)  # standing at zero over newer scans: no row
    assert len([e for e in r.events if e.get("t") == "cap_zero"]) == n
    why["v"] = "unknown"
    r.tick(20)
    rows = [e for e in r.events if e.get("t") == "cap_zero"]
    assert len(rows) == n + 1 and rows[-1]["reason"] == "unknown", rows
    key = {"n": 0}
    r.loop._layer_key = lambda: key["n"]  # noqa: SLF001
    leg = r.core.live_leg

    def live_leg(*a, **kw):
        key["n"] += 1
        r.core.live_leg = leg
        return leg(*a, **kw)
    r.core.live_leg = live_leg
    r.tick()
    rows = [e for e in r.events if e.get("t") == "cap_zero"]
    assert rows[-1]["reason"] == "cap_key_wait" and rows[-1]["check"] == "key_wait", rows
    blocked["on"] = False
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_reinstall_is_suppressed_only_under_the_same_layer_key():
    """Codex PR-c1 impl round 4 P2: standing at zero, a re-install of the same zero (``snapshot_installing``, one per
    scan) under the same layer key adds no row; under a new key it is that key's own row (the plan's key-change rule)."""
    r = Rig(frames=True)
    loop = r.loop

    def note(key):
        loop._cap_zero_row = None  # noqa: SLF001
        loop._cap_zero_note(1.0, key)  # noqa: SLF001
        return loop._cap_zero_row  # noqa: SLF001
    assert note(("layer", 1, "occupied", "k1"))["reason"] == "occupied"
    assert note(("layer", 1, "snapshot_installing", "k1")) is None
    row = note(("layer", 1, "snapshot_installing", "k2"))
    assert row is not None and row["reason"] == "snapshot_installing" and row["key"] == repr("k2"), row
    assert note(("layer", 1, "snapshot_installing", "k2")) is None


def test_a_loaded_stop_in_the_transport_gives_one_loaded_stop_row():
    """C2b: a zero layer limit while loaded and moving in the transport gives one ``loaded_stop`` row with the stop
    measured to standstill against the permission's model (a record: the run goes on); the loaded leg ends record their
    deceleration."""
    r, blocked = capped_rig("transport")
    r.events = []
    r.loop.events = r.events.append
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.loop.loaded()
              and abs(r.loop.speed.signed_mps) > 0.05)
    blocked["on"] = True
    r.tick(60)
    rows = [e for e in r.events if e.get("t") == "loaded_stop"]
    assert len(rows) == 1, rows
    assert rows[0]["verdict"] in ("within", "over") and rows[0]["distance_m"] is not None, rows
    assert rows[0]["speed_mps"] > 0.05 and rows[0]["sent"] in ("wheel0", "drive0"), rows
    blocked["on"] = False
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [e for e in r.events if e.get("t") == "loaded_leg_end"], "no loaded leg end recorded"


def test_a_head_that_returns_before_the_speed_gives_the_loaded_stop_no_valid_speed():
    """Codex PR-c1 impl round 5 P2: a tick whose receive fails returns before it computes the speed -- the last
    tick's (valid) speed is not this tick's evidence: the loaded stop is told it has none."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.loop.speed.valid)
    assert r.loop._speed_now  # noqa: SLF001
    seen = []
    step = r.loop._loaded_stop.step  # noqa: SLF001

    def spy(*a, **kw):
        seen.append(kw["speed_valid"])
        return step(*a, **kw)
    r.loop._loaded_stop.step = spy  # noqa: SLF001
    receive = r.transport.receive

    def fail(*a, **kw):
        r.transport.receive = receive
        raise OSError("rx")
    r.transport.receive = fail
    r.tick()
    assert r.loop.speed.valid and not r.loop._speed_now  # noqa: SLF001 -- the last tick's speed stands, unused
    assert seen == [False], seen


def test_a_tick_failing_before_its_head_gives_the_loaded_stop_no_valid_speed():
    """Codex PR-c1 impl round 6 P2: the recovery step runs before the head -- an exception there leaves the tick
    without its own speed too; the emergency tick's loaded stop is told it has none."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.loop.speed.valid)
    seen = []
    step = r.loop._loaded_stop.step  # noqa: SLF001

    def spy(*a, **kw):
        seen.append(kw["speed_valid"])
        return step(*a, **kw)
    r.loop._loaded_stop.step = spy  # noqa: SLF001

    def fail(*a, **kw):
        raise RuntimeError("recovery")
    r.loop._recovery_tick = fail  # noqa: SLF001
    r.tick()
    assert seen and not any(seen), seen
