"""docs/design/2026-11-19-real-safety-wiring.md 4 (stage 5b) on the fake truck: the IMU watch gates the ARM on a
steady baseline (a short wait while it gathers, one deadline per mission), freezes it before the ARM, and a lost or
tilted IMU while armed is the emergency -- at the tick head and at the first byte."""

import math

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_loop as rl
from forklift_core.mcu_link.messages import Arm, Drive

from real_loop_rig import Rig
from test_teleop_bridge_cycle import MS


def run_until(r, cond, limit=3000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: {r.loop.records[-1]}")


def rig(**kw):
    r = Rig(frames=True, operator=[(1, "confirm")], imu=True, **kw)
    r.start()
    return r


def tilted(deg):
    a = math.radians(deg)
    return (9.81 * math.sin(a), 0.0, 9.81 * math.cos(a))


def driving():
    r = rig()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and rec.branch == "auto")
    return r


def test_required_needs_the_watch_and_its_source():
    from forklift_core.live.real_loop import RealLoop

    from forklift_core.live.real_assembly import Watches

    w = rig().loop
    required = Watches(w.watch, w.imu_watch, "required")
    with pytest.raises(ValueError, match="imu_required"):  # the assembled watches without a source
        RealLoop.__init__(object.__new__(RealLoop), **_loop_kwargs(watches=required, imu_source=None))
    with pytest.raises(ValueError, match="imu_required"):  # required, the IMU watch dropped
        RealLoop.__init__(object.__new__(RealLoop), **_loop_kwargs(watches=Watches(w.watch, None, "required"),
                                                                   imu_source=None))


def _loop_kwargs(**over):
    """The rig's RealLoop arguments, with some replaced (the constructor's own refusal checked)."""
    import inspect

    r = rig()
    loop = r.loop
    names = [p for p in inspect.signature(type(loop).__init__).parameters if p != "self"]
    kw = {}
    for n in names:
        if hasattr(loop, n):
            kw[n] = getattr(loop, n)
    kw.update(core=r.core, session=loop.session, permit=r.permit, port=r.port, host=r.host, link=r.link,
              channels=r.channels, transport=r.transport, params=loop.params, odometry=loop.odometry,
              kinematics=loop.kin, max_speed_mps=0.15, start_ns=loop.start_ns, slam_source=loop.slam_source,
              evidence=loop.evidence, base_scenario=loop.base_scenario, wait_pose=None)
    kw.update(over)
    return {k: v for k, v in kw.items() if k in names}


def test_the_baseline_is_frozen_before_the_arm_and_s10_runs():
    r = rig()
    r.submit()
    run_until(r, lambda rec: r.mcu.arms > 0)
    assert r.loop.imu_watch.armed
    run_until(r, lambda rec: r.permit.state == ra.LATCHED and r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]
    assert not r.loop.imu_watch.armed


def test_a_start_whose_samples_never_come_goes_without_the_tilt_watch_and_says_so():
    """The lead, 2026-12-28: no baseline to the end is no refusal but a truck without its tilt watch, as before it had one."""
    r = rig()
    rows = []
    r.loop.events = rows.append
    r.imu.paused = True
    r.submit()
    run_until(r, lambda rec: r.core.commands.status == "running" and r.core.commands.adopted_id is not None)
    first = r.now
    r.tick(5)
    assert r.permit.state == ra.OFF and r.mcu.arms == 0 and r.loop.adopted_for is None
    run_until(r, lambda rec: r.mcu.arms > 0, limit=400)
    assert rl.IMU_WAIT_S - 0.1 <= (r.now - first) / 1e9 <= rl.IMU_WAIT_S + 0.5 and not r.loop.imu_watch.armed
    assert r.loop.imu_off == "imu_no_baseline"
    run_until(r, lambda rec: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]
    assert [w["why"] for w in r.loop.warnings if w["kind"] == "imu_watch_off"] == ["imu_no_baseline"]
    assert [e["event"] for e in rows if e.get("t") == "imu_watch"] == ["off"]


def test_a_baseline_that_comes_in_time_arms():
    r = rig()
    r.imu.paused = True
    r.submit()
    run_until(r, lambda rec: r.core.commands.status == "running" and r.core.commands.adopted_id is not None)
    r.tick(5)
    r.imu.paused = False
    run_until(r, lambda rec: r.mcu.arms > 0, limit=40)


@pytest.mark.parametrize("ms", [100, 600, 5000, None])
def test_an_unsteady_stand_waits_for_the_arm_and_goes_once_it_is_steady(ms):
    """A truck touched as it starts: nothing is sent meanwhile, and the start goes on (``START_RETRY_S`` at most)."""
    r = rig()
    flip = {"k": 0}
    src = r.imu.samples

    def wobble(now_ns, limit):
        out = src(now_ns, limit)
        res = []
        for ns, a in out:
            flip["k"] += 1
            res.append((ns, tilted(6) if flip["k"] % 2 and (ms is None or ns < flip["until"]) else a))
        return res

    r.imu.samples = wobble  # the stand's samples alternate 0 and 6 deg (each 3 deg off the mean > 2 deg spread)
    r.submit()
    if ms is not None:
        flip["until"] = r.now + 10**9 + ms * 10**6
        run_until(r, lambda rec: r.mcu.arms > 0, limit=600)
        assert r.now >= flip["until"]
        return
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=2000)
    assert "imu_baseline_unsteady" in rec.reason and r.mcu.arms == 0


def test_a_held_tilt_while_driving_is_the_emergency():
    r = driving()
    r.imu.accel = tilted(12)
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=40)
    assert "watch_tilt" in rec.reason
    assert r.permit.state in (ra.DISARMING, ra.LATCHED)


def test_a_failing_source_is_missing_samples_not_a_crash():
    r = driving()
    r.imu.fail = True
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=20)
    assert "imu_late" in rec.reason and r.permit.state == ra.REARMING


def test_the_first_byte_judges_the_imu_inside_its_budget():
    """A tilt hold completed by samples arriving after the tick head stops the frame at the first byte."""
    r = driving()
    w = r.loop.imu_watch
    orig = w.judge
    calls = {"n": 0}

    def judge(now_ns):
        calls["n"] += 1
        # the head's read passes; the first byte's read (later, inside the send) trips
        return "watch_tilt" if now_ns > r.now else orig(now_ns)

    w.judge = judge
    r.tick_cost_ns = 5 * MS
    k = len(r.transport.sent)
    rec = r.tick()
    moving = [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)
              and (m.left_wheel_rad_s or m.right_wheel_rad_s)]
    assert not moving and calls["n"] >= 2
    assert r.permit.state in (ra.DISARMING, ra.LATCHED)
    assert not [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Arm)]


def test_a_baseline_that_gathers_late_arms_the_same_mission():
    r = rig()
    r.imu.paused = True
    r.submit()
    run_until(r, lambda rec: r.loop._start_retry is not None)  # noqa: SLF001
    r.tick(100)
    assert r.mcu.arms == 0 and r.core.commands.status == "running"
    r.imu.paused = False
    run_until(r, lambda rec: r.permit.state == ra.DRIVING)
    assert r.mcu.arms == 1 and r.loop.imu_watch.armed


def test_an_existing_pre_arm_refusal_latches_at_once_even_while_the_imu_gathers():
    """5b design round 3 P2-2: mcu_not_disarmed is judged before the IMU's wait."""
    r = rig()
    r.imu.paused = True  # the baseline would wait
    r.loop._pre_arm_refusal = lambda now_ns: "mcu_not_disarmed"  # noqa: SLF001
    r.submit()
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=400)
    assert "mcu_not_disarmed" in rec.reason and r.mcu.arms == 0


def test_samples_are_read_up_to_the_clock_at_the_read():
    """5b design round 3 P2-3: the read's own instant bounds the samples (not the tick's start), so a sample taken
    after the tick began is not thrown away as future."""
    r = rig()
    seen = []
    src = r.imu.samples

    def spy(upto_ns, limit):
        seen.append(upto_ns)
        return src(upto_ns, limit)

    r.imu.samples = spy
    r.tick_cost_ns = 6 * MS
    r.tick()
    assert seen and all(u >= r.now + 6 * MS for u in seen)
    assert r.loop.imu_watch.counts["future"] == 0


def test_a_sample_with_a_broken_time_is_dropped_alone():
    """5b round 4 P2-2: a NaN acquisition time drops that sample, not the watch."""
    r = driving()
    src = r.imu.samples

    def with_nan(upto_ns, limit):
        out = src(upto_ns, limit)
        return out[:1] + [(float("nan"), (0.0, 0.0, 9.81))] + out[1:]

    r.imu.samples = with_nan
    recs = [r.tick() for _ in range(10)]
    assert all(x.branch != "emergency" for x in recs) and r.permit.state == ra.DRIVING
    assert r.loop.imu_watch.counts["not_finite"] >= 10


@pytest.mark.parametrize("lost, why", [(16, "imu_not_level"), (24, "imu_not_level")])
def test_a_pose_changed_behind_a_short_gap_in_the_stand_refuses_the_arm(lost, why):
    """5b rounds 4-6 P1: level, an 80 or 120 ms IMU gap (within and over the gap limit), then 14 deg in the same stand -- not a baseline."""
    r = rig()
    src = r.imu.samples
    state = {"n": 0}

    def changed(upto_ns, limit):
        out = []
        for ns, a in src(upto_ns, limit):
            state["n"] += 1
            if 40 <= state["n"] < 40 + lost:
                continue
            out.append((ns, tilted(14) if state["n"] >= 40 + lost else a))
        return out

    r.tick(5)  # the stand's level samples first
    r.imu.samples = changed
    r.submit()
    rec = run_until(r, lambda rec: rec.branch == "emergency" or r.mcu.arms > 0, limit=400)
    assert r.mcu.arms == 0 and why in rec.reason  # the two poses read as one stand, or where it stands now


def test_sample_times_stay_integers_and_a_non_integer_time_is_dropped_alone():
    """5b round 5 P2: host ns past 2**53 keep their precision; a float or a huge value is that sample's fault."""
    r = driving()
    src = r.imu.samples

    def odd(upto_ns, limit):
        out = src(upto_ns, limit)
        return out + [(1.5e18, (0.0, 0.0, 9.81)), ("x", (0.0, 0.0, 9.81))]

    r.imu.samples = odd
    recs = [r.tick() for _ in range(10)]
    assert all(x.branch != "emergency" for x in recs)
    assert r.loop.imu_watch.counts["not_finite"] >= 20


def test_an_integer_time_past_two_to_the_53_goes_through_the_read_exactly():
    """5b round 6 P3: 2**53 + 3 through the source and _pull_imu, at the read's own bound -- not rounded to future."""
    from types import SimpleNamespace

    r = rig()
    loop = r.loop
    stamp = 2 ** 53 + 3
    loop.imu_source = SimpleNamespace(samples=lambda upto, limit: [(stamp, (0.0, 0.0, 9.81))])
    loop.imu_watch.samples.clear()
    loop._pull_imu(stamp)  # noqa: SLF001
    assert loop.imu_watch.samples[-1][0] == stamp and loop.imu_watch.counts["future"] == 0


def test_a_move_before_the_arm_is_answered_ends_it_before_any_drive():
    """5b round 6 P2-1 on the loop: a 3 deg sample while ARMING is watch_imu_moved, no moving DRIVE."""
    r = rig()
    r.mcu.arm_delay = 6  # the ARM answered 60 ms late
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.ARMING, limit=400)
    r.imu.accel = tilted(3)
    k = len(r.transport.sent)
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=10)
    assert "watch_imu_moved" in rec.reason
    assert not [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)
                and (m.left_wheel_rad_s or m.right_wheel_rad_s)]


def test_samples_of_the_arming_read_on_the_ready_tick_meet_the_arming_rule():
    """5b round 7 P2-1: 3 deg samples taken while ARMING and read with the READY answer trip watch_imu_moved."""
    r = rig()
    r.mcu.arm_delay = 4
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.ARMING, limit=400)
    src = r.imu.samples
    held = []

    def hold(upto_ns, limit):
        out = src(upto_ns, limit)
        if r.permit.state == ra.ARMING:
            held.extend((ns, tilted(3)) for ns, _ in out)  # taken now, delivered later
            return []
        out, held[:] = held + out, []
        return out[:limit]

    r.imu.samples = hold
    k = len(r.transport.sent)
    rec = run_until(r, lambda rec: rec.branch == "emergency" or rec.branch == "auto", limit=40)
    assert rec.branch == "emergency" and "watch_imu_moved" in rec.reason, rec
    assert not [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)
                and (m.left_wheel_rad_s or m.right_wheel_rad_s)]


def held_at_read(r, k, ms, accel=None):
    """The whole program stands still for ``ms`` just before the tick's ``k``-th read of the IMU: neither the reader nor the
    loop has anything of that time but the sample as it goes on."""
    orig, calls = r.loop._pull_imu, {"n": 0}  # noqa: SLF001

    def pull(*a, **kw):
        calls["n"] += 1
        if calls["n"] == k:
            r.tick_cost_ns = ms * MS
            r.imu.next_ns += (ms - 5) * MS
            r.imu.accel = accel or r.imu.accel
        return orig(*a, **kw)

    r.loop._pull_imu = pull  # noqa: SLF001
    rec = r.tick()
    assert calls["n"] >= k
    r.loop._pull_imu, r.tick_cost_ns = orig, 0  # noqa: SLF001
    r.now += ms * MS
    return rec


@pytest.mark.parametrize("k", [1, 2])  # the tick's own read, the one at the first byte
def test_a_program_that_stood_still_within_the_tick_is_late_and_no_lost_imu(k):
    """HIL 2026-12-27 (asm3 relook_stop): stopped for 0.3 s between the tick's start and its read of the IMU, the program took
    its own gap for a lost IMU and called a person; before or after that instant it arms anew by itself."""
    r = driving()
    r.tick(40)
    arms = r.mcu.arms
    held_at_read(r, k, 300)
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running", r.loop.records[-1]
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, limit=200)
    assert r.mcu.arms == arms + 1


def test_a_tilt_seen_after_the_program_stood_still_is_the_emergency():
    r = driving()
    r.tick(40)
    held_at_read(r, 1, 80, tilted(12))
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=40)
    assert "watch_tilt" in rec.reason and r.permit.state in (ra.DISARMING, ra.LATCHED)


def test_samples_missing_before_the_tick_began_are_the_imus_however_late_the_tick():
    r = driving()
    r.tick(40)
    last = r.now + 5 * MS  # between two ticks: 95 ms old at one tick's start, 115 ms at the next
    r.imu.samples = lambda upto_ns, limit: [(last, r.imu.accel)]
    r.tick(5)
    assert r.permit.state == ra.DRIVING
    r.imu.next_ns = 0
    rec = held_at_read(r, 1, 80)
    assert rec.reason == "imu_late" and r.permit.state == ra.REARMING


def test_a_move_while_the_program_stood_still_before_the_arm_was_answered_is_a_move():
    r = rig()
    r.mcu.arm_delay = 6
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.ARMING, limit=400)
    rec = held_at_read(r, 1, 300, tilted(4))
    assert "watch_imu_moved" in rec.reason and r.permit.state in (ra.DISARMING, ra.LATCHED)
