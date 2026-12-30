"""Row 10 (docs/plans/2026-12-17-start-retry.md): before any ARM byte went out, a passing failure of the start is tried
again standing, 30 s at most; everything else ends the mission as before."""
import dataclasses

import pytest
from real_loop_rig import MS, Rig

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_loop as rl
from forklift_core.mcu_link.messages import Arm, Drive, RejectReason


@pytest.fixture(autouse=True)
def half_a_second(monkeypatch):
    """The rules here are tried at a limit of 0.5 s on the pose's age, whatever the run's is (1.0 s since 2026-12-28)."""
    monkeypatch.setattr(ra, "SLAM_MAX_AGE_S", 0.5)

LIMIT_S = rl.START_RETRY_S


def rig(**kw):
    r = Rig(frames=True, operator="confirm_all", **kw)
    r.rows = []
    r.loop.events = r.rows.append
    r.start()
    return r


def run_until(r, cond, limit=3000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: {r.permit.state} {r.permit.reason} {r.core.commands.status} {r.loop.records[-1]}")


def arms(r):
    return [m for _, _, _, m in r.transport.sent if isinstance(m, Arm)]


def old_at_first_byte(r, times):
    """The pose reply reads 0.6 s old to the ARM's own judgement (after the readiness there passed), ``times`` times."""
    plain, ready, transmit = r.loop.evidence, r.loop._ready, r.loop._transmit  # noqa: SLF001
    left, on = [times], {"sending": False, "judged": False}

    def ready_(ns, kind, **kw):
        why = ready(ns, kind, **kw)
        on["judged"] = on["sending"] and why is None and r.permit.state == ra.ARMING and not arms(r)
        return why

    def slam(ns):
        sl = plain.slam(ns)
        if not on["judged"] or left[0] <= 0:
            return sl
        on["judged"] = False
        left[0] -= 1
        return dataclasses.replace(sl, pose_reply_ns=ns - int(0.6e9))

    def transmit_(*a, **kw):
        on["sending"] = True
        try:
            return transmit(*a, **kw)
        finally:
            on["sending"] = on["judged"] = False

    r.loop.evidence = dataclasses.replace(plain, slam=slam)
    r.loop._ready, r.loop._transmit = ready_, transmit_  # noqa: SLF001
    return left


def test_a_pose_aged_at_the_first_byte_is_tried_again():
    r = rig()
    left = old_at_first_byte(r, 3)
    r.submit()
    run_until(r, lambda rec: left[0] == 0)
    assert not arms(r) and r.permit.state == ra.OFF and r.core.commands.status == "running"
    assert not [m for _, _, _, m in r.transport.sent if isinstance(m, Drive)]
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"] and len(arms(r)) == 1
    rows = [e for e in r.rows if e.get("t") == "arm_retry"]
    assert [e["event"] for e in rows] == ["start", "end"] and rows[0]["why"] == "arm_slam_stale"
    assert rows[1]["why"] == "armed" and rows[1]["tries"] == 3
    assert len([w for w in r.loop.warnings if w["kind"] == "arm_retry"]) == 1


@pytest.mark.parametrize("cost_ms", [68, 200])
def test_a_tick_too_long_to_ask_the_arm_is_tried_again(cost_ms):
    """The loaded HIL of 2026-12-28: the tick that takes the mission on took 68 ms, and its late ARM ended the mission."""
    r = rig()
    left, transmit = [3], r.loop._transmit  # noqa: SLF001

    def transmit_(*a, **kw):
        if r.permit.state == ra.ARMING and not arms(r) and left[0] > 0:
            left[0] -= 1
            r.now += cost_ms * MS
        return transmit(*a, **kw)

    r.loop._transmit = transmit_  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: left[0] == 0)
    assert not arms(r) and r.permit.state == ra.OFF and r.core.commands.status == "running", r.permit.reason
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"] and len(arms(r)) == 1
    rows = [e for e in r.rows if e.get("t") == "arm_retry"]
    assert [e["event"] for e in rows] == ["start", "end"] and rows[0]["why"] == "arm_tick_late"


def test_an_arm_whose_evidence_took_too_long_to_read_is_tried_again():
    """The loaded HIL of 2026-12-30: the evidence of a short move's ARM took more than 5 ms to read, once, and the mission ended
    (``first_byte:evidence_slow``) with no byte sent and the truck standing."""
    r = rig()
    ready, left = r.loop._ready, [3]  # noqa: SLF001

    def slow(ns, kind, **kw):
        if kw.get("observed_ns") is not None and r.permit.state == ra.ARMING and not arms(r) and left[0] > 0:
            left[0] -= 1
            r.now += 6 * MS
        return ready(ns, kind, **kw)

    r.loop._ready = slow  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: left[0] == 0)
    assert not arms(r) and r.permit.state == ra.OFF and r.core.commands.status == "running", r.permit.reason
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"] and len(arms(r)) == 1
    rows = [e for e in r.rows if e.get("t") == "arm_retry"]
    assert [e["event"] for e in rows] == ["start", "end"] and rows[0]["why"] == "arm_evidence_slow"


def test_an_alarm_read_slowly_at_the_arm_is_an_alarm():
    """Codex 2026-12-30: what the slow read found is not passed over."""
    r = rig()
    ready, left = r.loop._ready, [1]  # noqa: SLF001

    def slow(ns, kind, **kw):
        if kw.get("observed_ns") is not None and r.permit.state == ra.ARMING and left[0] > 0:
            left[0] -= 1
            r.now += 6 * MS
            return "slam:mode_lost"
        return ready(ns, kind, **kw)

    r.loop._ready = slow  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: r.loop.session.results)
    assert left == [0] and not arms(r) and r.core.commands.status == "cancelled"


def test_a_wait_first_seen_at_the_first_byte_is_tried_again():
    r = rig()
    ready, seen = r.loop._ready, [0]  # noqa: SLF001

    def once(ns, kind, **kw):
        if r.permit.state == ra.ARMING and seen[0] < 2:
            seen[0] += 1
            return "wait:scan_old"
        return ready(ns, kind, **kw)

    r.loop._ready = once  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: r.loop.session.results)
    assert seen[0] == 2 and [e["reason"] for e in r.loop.session.results] == ["s10_lifted"] and len(arms(r)) == 1


@pytest.mark.parametrize("why", ["outstanding", "not_still"])
def test_a_condition_before_the_arm_is_waited_for(why):
    r = rig()
    plain, bad = r.loop._pre_arm_refusal, [True]  # noqa: SLF001
    r.loop._pre_arm_refusal = lambda ns: why if bad[0] else plain(ns)  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None)  # noqa: SLF001
    r.tick(100)
    assert r.permit.state == ra.OFF and not arms(r) and r.core.commands.status == "running"
    worked, lift = r.core.commands.work_elapsed(0.0, r.loop.records[-1].t), r.core.ms.lift_command
    r.tick(100)
    assert r.core.commands.work_elapsed(0.0, r.loop.records[-1].t) == pytest.approx(worked, abs=1e-6)
    assert r.core.ms.lift_command == lift
    bad[0] = False
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]


def test_it_ends_after_its_time_also_while_another_wait_keeps_the_arm_back():
    r = rig()
    r.loop._pre_arm_refusal = lambda ns: "outstanding"  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None)  # noqa: SLF001
    t0, ready = r.now, r.loop._ready  # noqa: SLF001
    r.tick(50)
    r.loop._ready = lambda ns, kind, **kw: "wait:scan_old"  # noqa: SLF001
    rec = run_until(r, lambda rec: rec.branch == "emergency", 2000)
    r.loop._ready = ready  # noqa: SLF001
    assert "outstanding" in rec.reason and (r.now - t0) / 1e9 == pytest.approx(LIMIT_S, abs=0.1)
    r.tick(5)
    assert not arms(r) and r.core.commands.status not in ("running", "accepted", "preparing")
    assert r.loop._start_retry is None  # noqa: SLF001


@pytest.mark.parametrize("before", ["first_byte", "pre_arm"])
@pytest.mark.parametrize("how", ["stop", "lease", "latch"])
def test_an_end_during_the_retries_is_at_once(how, before):
    r = rig()
    if before == "first_byte":
        old_at_first_byte(r, 10**6)
    else:
        plain = r.loop._pre_arm_refusal  # noqa: SLF001
        r.loop._pre_arm_refusal = lambda ns: plain(ns) or "outstanding"  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None and r.loop._start_retry["tries"] >= 3)  # noqa: SLF001
    if how == "stop":
        r.say("stop")
    elif how == "lease":
        r.channels.disconnect("c1", "op")
        r.lease = None
    else:
        r.loop._ready = lambda ns, kind, **kw: "slam:lost"  # noqa: SLF001
    r.tick(6)
    assert r.permit.state == ra.LATCHED and not arms(r)
    assert r.core.commands.status not in ("running", "accepted", "preparing", "paused")
    assert len(r.loop.session.results) == 1 and r.loop._start_retry is None  # noqa: SLF001
    assert not [w for w in r.core.commands.waits if w[1] is None]


@pytest.mark.parametrize("layer", [False, True])
@pytest.mark.parametrize("head_s", [0.497, 0.6])
def test_a_pose_that_ages_on_the_plain_slam_path_is_tried_again(head_s, layer):
    """The readiness itself calls it stale: at the write (0.497 s at the tick's head) or before the ARM is asked."""
    r = rig(real_layer=True) if layer else rig()
    plain, cycle, head, on = r.loop.evidence, r.loop.cycle, {"ns": None}, [True]

    def cycle_(now_ns):
        head["ns"] = int(now_ns)
        return cycle(now_ns)

    def slam(ns):
        sl = plain.slam(ns)
        running = on[0] and r.core.commands.status == "running"
        return dataclasses.replace(sl, pose_reply_ns=head["ns"] - int(head_s * 1e9)) if running else sl

    r.loop.cycle, r.loop.evidence = cycle_, dataclasses.replace(plain, slam=slam)
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None and r.loop._start_retry["tries"] >= 5)  # noqa: SLF001
    assert not arms(r) and r.core.commands.status == "running" and r.permit.state == ra.OFF
    on[0] = False
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]


def quiet_slam_before_the_arm():
    """The real tracker, its link silent from the tick the ARM would go out on: the pose itself ages."""
    r = rig(reloc=True, real_layer=True)
    plain = r.loop._pre_arm_refusal  # noqa: SLF001
    r.loop._pre_arm_refusal = lambda ns: plain(ns) or "outstanding"  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None)  # noqa: SLF001
    r.slam.auto = False
    r.loop._pre_arm_refusal = lambda ns: plain(ns) or ("outstanding" if r.slam.auto is False else None)  # noqa: SLF001
    return r


def test_the_trackers_own_old_pose_is_read_closed_while_the_start_stands():
    r = quiet_slam_before_the_arm()
    r.tick(100)  # 2 s, well past SLAM_MAX_AGE_S
    assert not arms(r) and r.core.commands.status == "running" and r.permit.state == ra.OFF
    assert r.loop._start_retry["why"] == "slam:stale"  # noqa: SLF001
    r.slam.auto = True
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 400)
    assert len(arms(r)) == 1 and not r.loop._stale_read  # noqa: SLF001


def test_a_silent_tracker_ends_at_the_limit():
    r = quiet_slam_before_the_arm()
    t0 = r.now
    rec = run_until(r, lambda rec: rec.branch == "emergency", 2000)
    assert "slam:stale" in rec.reason and (r.now - t0) / 1e9 == pytest.approx(LIMIT_S, abs=0.2)


def test_the_limit_does_not_run_while_the_clock_rate_holds_the_arm():
    """The hold has its own, longer limit: one old pose at its start does not end the mission 30 s later."""
    r = rig(reloc=True, real_layer=True)
    r.loop.rate.waiting = lambda: holding[0]
    r.loop.rate.strict, holding = True, [True]
    r.submit()
    run_until(r, lambda rec: r.loop._rate_hold is not None)  # noqa: SLF001
    r.slam.auto = False
    run_until(r, lambda rec: r.loop._start_retry is not None, 100)  # noqa: SLF001
    r.slam.auto = True
    r.tick(round((LIMIT_S + 5.0) * 1e9 / r.step_ns))
    assert r.core.commands.status == "running" and r.permit.state == ra.OFF and not arms(r)
    holding[0] = False
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 200)


def test_the_limit_is_judged_again_at_the_first_byte():
    r = rig()
    left = old_at_first_byte(r, 10**6)
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None)  # noqa: SLF001
    left[0] = 0
    judged = []
    transmit = r.loop._transmit  # noqa: SLF001

    def late(now_ns, **kw):
        if r.permit.state == ra.ARMING and not arms(r):  # asked in time, its first byte after the limit
            r.loop._start_retry["since_ns"] = now_ns - int(LIMIT_S * 1e9) - 1  # noqa: SLF001
            judged.append(now_ns)
        return transmit(now_ns, **kw)

    r.loop._transmit = late  # noqa: SLF001
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, 20)
    assert judged and not arms(r) and "arm_slam_stale" in r.permit.reason


def test_an_arm_begun_in_time_is_written_to_its_end():
    """The limit holds for the first byte only: a half-written ARM past it goes on, no ``link_stuck``."""
    r = rig()
    left = old_at_first_byte(r, 10**6)
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None)  # noqa: SLF001
    left[0], r.transport.stall = 0, True
    run_until(r, lambda rec: r.transport.partial_frame is not None)
    assert r.transport.partial_frame.kind == "ARM"
    r.loop._start_retry["since_ns"] = r.now - int(LIMIT_S * 1e9)  # noqa: SLF001 -- passed before the rest goes out
    r.transport.stall = False
    r.tick(3)
    assert r.permit.state != ra.LATCHED and len(arms(r)) == 1 and r.transport.resyncs == 0


def test_a_tilt_watch_with_no_reference_that_lasts_starts_without_it():
    """The first reason passed, then the IMU's own wait lasted: until 2026-12-28 that ended the start."""
    r = rig(imu=True)
    plain, bad = r.loop._pre_arm_refusal, [True]  # noqa: SLF001
    r.loop._pre_arm_refusal = lambda ns: "outstanding" if bad[0] else plain(ns)  # noqa: SLF001
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None)  # noqa: SLF001
    r.imu.paused, bad[0] = True, False
    r.loop.imu_watch.baseline = lambda since: (None, "imu_no_baseline")
    run_until(r, lambda rec: r.core.commands.status == "idle", 2500)
    assert r.core.commands.end_reason == "s10_lifted"
    assert [w["why"] for w in r.rows if w.get("t") == "warning" and w["kind"] == "imu_watch_off"] == ["imu_no_baseline"]


def test_the_records_refusal_beside_a_passing_failure_ends():
    assert rl._ranked(("arm_slam_stale", "retry"), "recovery_open", kind="ARM", booked_kind=None, booked_speed=None,
                      continuing=False) == ("arm_wait:wait:recovery_record", "alarm")  # noqa: SLF001
    for reason in ("ok", "busy"):
        assert rl._ranked(("arm_slam_stale", "retry"), reason, kind="ARM", booked_kind=None,  # noqa: SLF001
                          booked_speed=None, continuing=False) == ("arm_slam_stale", "retry")


def test_an_arm_whose_byte_went_out_is_not_withdrawn():
    r = rig()
    r.submit()
    run_until(r, lambda rec: arms(r) and r.permit.state == ra.ARMING)
    assert r.permit.withdraw_arm(r.now, "late") is False and r.permit.state == ra.ARMING


def test_one_unanswered_arm_is_asked_again():
    r = rig()
    take, unheard = r.mcu.receive, []

    def deaf_once(msg, seq):
        if isinstance(msg, Arm) and not unheard:
            return unheard.append(msg)
        return take(msg, seq)

    r.mcu.receive = deaf_once
    r.submit()
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"] and unheard


def test_after_a_refused_arm_the_same_registration_starts_again():
    """``arm_failed`` ends the mission, nothing else: the stop released and [start] pressed, the pallet and the
    destination as they were registered (lead 2026-12-17)."""
    r = rig()
    take, refused = r.mcu.receive, []

    def refuse_once(msg, seq):
        if isinstance(msg, Arm) and not refused:
            r.mcu.reject = RejectReason.DRIVER_NOT_READY
            return refused.append(msg)
        r.mcu.reject = None
        return take(msg, seq)

    r.mcu.receive = refuse_once
    r.submit()
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["real:arm_failed"] and r.permit.state == ra.LATCHED
    targets = r.core.targets
    pallets, destinations, rev = dict(targets.pallets), dict(targets.destinations), targets.revision
    r.tick(60)
    r.say("rearm")
    r.tick(30)
    assert r.arbiter.mode == "PAUSED" and r.permit.state == ra.OFF
    assert (dict(targets.pallets), dict(targets.destinations), targets.revision) == (pallets, destinations, rev)
    r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=rev)
    run_until(r, lambda rec: len(r.loop.session.results) == 2)
    assert r.loop.session.results[1]["reason"] == "s10_lifted"
