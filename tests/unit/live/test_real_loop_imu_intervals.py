"""PR 7 design 5 (7b) on the fake truck: the loop takes ``(gen, lo, hi, accel)`` samples beside the 5b point
samples, asks a source with ``generation()`` for its current generation after each uncapped read (a restart with no
new sample still reaches the watch), and the run's IMU guard keeps that call behind it."""

from types import SimpleNamespace

import pytest
from test_real_loop_imu import held_at_read, rig, run_until
from test_teleop_bridge_cycle import MS

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_run as rr
from forklift_core.safety.real_watch import ImuWatch

G = (0.0, 0.0, 9.81)


def fresh_watch(loop):
    loop.imu_watch = ImuWatch(loop.imu_watch.cfg)
    return loop.imu_watch


def test_interval_samples_reach_the_watch_with_their_interval_and_generation():
    r = rig()
    loop = r.loop
    w = fresh_watch(loop)
    at = 10_000 * MS
    loop.imu_source = SimpleNamespace(samples=lambda upto, limit: [(4, upto - 10 * MS, upto, G)])
    loop._pull_imu(at)  # noqa: SLF001
    hi, _unit, lo, gen, _serial = w.samples[-1]
    assert (hi, lo, gen) == (at, at - 10 * MS, 4)


def test_point_samples_still_go_in_as_points_without_a_generation():
    r = rig()
    loop = r.loop
    w = fresh_watch(loop)
    loop.imu_source = SimpleNamespace(samples=lambda upto, limit: [(upto, G)])
    loop._pull_imu(7 * MS)  # noqa: SLF001
    hi, _unit, lo, gen, _serial = w.samples[-1]
    assert (hi, lo, gen) == (7 * MS, 7 * MS, None)


def test_interval_times_that_are_not_integers_are_that_samples_fault():
    r = rig()
    loop = r.loop
    w = fresh_watch(loop)
    bad = [(1, 1.0e9, 2 * 10**9, G), (1, 1, "x", G), (True, 1, 2, G), (1, 2, 3), (1, 3 * MS, 4 * MS, G)]
    loop.imu_source = SimpleNamespace(samples=lambda upto, limit: bad)
    loop._pull_imu(5 * MS)  # noqa: SLF001
    assert w.counts["not_finite"] == 4 and w.counts["valid"] == 1


def test_a_restart_with_no_new_sample_ends_a_drive_on_the_next_read():
    """design 5's second test on the loop: the previous sample still fresh (stale would take 100 ms, five ticks),
    the source reports a new generation and gives nothing -- imu_late at once."""
    r = rig()
    src = r.imu.samples
    gen = [1]
    r.loop.imu_source = SimpleNamespace(
        samples=lambda upto, limit: [(gen[0], ns, ns, a) for ns, a in src(upto, limit)],
        generation=lambda: gen[0])
    fresh_watch(r.loop)  # the rig's start fed it point samples: this source's samples from here on
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and rec.branch == "auto")
    for _ in range(5):
        assert r.tick().branch != "emergency"
    r.imu.paused = True
    gen[0] = 2
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=2)
    assert "imu_late" in rec.reason and r.permit.state == ra.REARMING


@pytest.mark.parametrize("k", [1, 2])
def test_the_new_generation_of_a_program_that_stood_still_itself_is_its_late_tick(k):
    """The real source (HIL 2026-12-27, 11 of 60): a receive gap of 0.1 s is a new generation, so a program stopped for 0.3 s
    within its tick finds one behind it. In time, a new generation is the emergency (the test above)."""
    r = rig()
    src, t0 = r.imu.samples, []
    r.loop.imu_source = SimpleNamespace(
        samples=lambda upto, limit: [(1 + bool(t0 and ns >= t0[0]), ns, ns, a) for ns, a in src(upto, limit)],
        generation=lambda: 1 + bool(t0 and r.now + r.tick_cost_ns >= t0[0]))
    fresh_watch(r.loop)
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and rec.branch == "auto")
    r.tick(40)
    t0.append(r.now + 300 * MS)
    held_at_read(r, k, 300)
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running", r.loop.records[-1]
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, limit=200)


def test_a_capped_read_leaves_the_new_generation_for_after_the_older_samples():
    """64 old-generation samples still waiting: the generation is not noted until they are in (a flip back and
    forth would drop the baseline twice)."""
    r = rig()
    loop = r.loop
    w = fresh_watch(loop)
    waiting = [(1, k * MS, k * MS, G) for k in range(1, 100)]

    def samples(upto, limit):
        out = [s for s in waiting if s[2] <= upto][:limit]
        del waiting[: len(out)]
        return out

    loop.imu_source = SimpleNamespace(samples=samples, generation=lambda: 2)
    loop._pull_imu(200 * MS)  # noqa: SLF001
    assert loop.imu_backlog and w.counts["generation"] == 0 and len(w.samples) == 64
    loop._pull_imu(200 * MS)  # noqa: SLF001
    assert not loop.imu_backlog and w.counts["generation"] == 1 and not w.samples


def test_a_failing_generation_call_leaves_the_samples_in():
    r = rig()
    loop = r.loop
    w = fresh_watch(loop)

    def boom():
        raise OSError("gone")

    loop.imu_source = SimpleNamespace(samples=lambda upto, limit: [(1, upto, upto, G)], generation=boom)
    loop._pull_imu(5 * MS)  # noqa: SLF001
    assert w.counts["valid"] == 1


def test_the_imu_guard_keeps_a_sources_generation_behind_it():
    marks = []
    plain = SimpleNamespace(samples=lambda upto, limit: [])
    assert not hasattr(rr._ImuGuard(plain, marks.append), "generation")  # noqa: SLF001
    assert rr._ImuGuard(SimpleNamespace(samples=plain.samples, generation=lambda: 3),  # noqa: SLF001
                        marks.append).generation() == 3

    def fatal():
        raise rr.SourceFatal("usb gone")

    guard = rr._ImuGuard(SimpleNamespace(samples=plain.samples, generation=fatal), marks.append)  # noqa: SLF001
    with pytest.raises(rr.SourceFatal):
        guard.generation()
    assert marks == ["imu:usb gone"]


# --- Codex 7b round 1 ------------------------------------------------------------------------------------------------
def _driving_on(make_source):
    """A drive on a source built from the rig's FakeImu (``make_source(samples) -> source``)."""
    r = rig()
    r.loop.imu_source = make_source(r.imu.samples)
    fresh_watch(r.loop)
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and rec.branch == "auto")
    return r


def _moving(r, k):
    return [m for _, kind, _, m in r.transport.sent[k:]
            if kind == "DRIVE" and (m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0)]


def test_a_failing_sample_read_still_asks_the_generation():
    """P1-1: the samples raise, the generation moved -- imu_late, no moving DRIVE after it."""
    state = {"gen": 1, "fail": False}

    def make(src):
        def samples(upto, limit):
            if state["fail"]:
                raise OSError("read")
            return [(state["gen"], ns, ns, a) for ns, a in src(upto, limit)]
        return SimpleNamespace(samples=samples, generation=lambda: state["gen"])

    r = _driving_on(make)
    state["fail"], state["gen"] = True, 2
    k = len(r.transport.sent)
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=2)
    assert "imu_late" in rec.reason and r.permit.state == ra.REARMING and not _moving(r, k)


def test_a_generation_that_cannot_be_asked_holds_every_moving_drive():
    """P1-1: the samples come, the generation call fails -- the frame waits (wait:imu_generation)."""
    state = {"fail": False}

    def gen():
        if state["fail"]:
            raise OSError("usb")
        return 1

    r = _driving_on(lambda src: SimpleNamespace(
        samples=lambda upto, limit: [(1, ns, ns, a) for ns, a in src(upto, limit)], generation=gen))
    state["fail"] = True
    k = len(r.transport.sent)
    recs = [r.tick() for _ in range(3)]
    assert not _moving(r, k) and any(x.reason == "wait:imu_generation" for x in recs), recs
    state["fail"] = False
    run_until(r, lambda rec: rec.branch == "auto", limit=20)  # back once it can be asked


def test_two_generations_in_one_batch_through_the_read_end_the_drive():
    """design 5's first test through _pull_imu: one batch, 5 ms apart, only the producer restarted."""
    state = {"split": False}

    def make(src):
        def samples(upto, limit):
            out = src(upto, limit)
            if not state["split"]:
                return [(1, ns, ns, a) for ns, a in out]
            half = len(out) // 2
            return [(1 if i < half else 2, ns, ns, a) for i, (ns, a) in enumerate(out)]
        return SimpleNamespace(samples=samples, generation=lambda: 2 if state["split"] else 1)

    r = _driving_on(make)
    state["split"] = True
    k = len(r.transport.sent)
    rec = run_until(r, lambda rec: rec.branch == "emergency", limit=2)
    assert "imu_late" in rec.reason and r.permit.state == ra.REARMING and not _moving(r, k)


def test_no_baseline_is_frozen_while_samples_wait_or_the_generation_is_unknown():
    """P2: the ARM gate waits on a capped read or an unknown generation, within the mission's one deadline."""
    r = rig()
    loop = r.loop
    loop.imu_backlog = True
    assert loop._imu_arm_gate(r.now, "m1") == ("wait", "imu_backlog")  # noqa: SLF001
    loop.imu_backlog, loop.imu_gen_unknown = False, True
    assert loop._imu_arm_gate(r.now, "m1") == ("wait", "imu_generation")  # noqa: SLF001
    late = r.now + int(loop.imu_watch.cfg.baseline_wait_s * 1e9) + 1
    assert loop._imu_arm_gate(late, "m1") == ("refuse", "imu_generation")  # noqa: SLF001


def test_a_source_that_stops_a_read_at_its_own_cost_cap_is_a_capped_read():
    r = rig()
    loop = r.loop
    fresh_watch(loop)
    loop.imu_source = SimpleNamespace(samples=lambda upto, limit: [], last_read_capped=True,
                                      generation=lambda: 9)
    loop._pull_imu(5 * MS)  # noqa: SLF001
    assert loop.imu_backlog and loop.imu_watch.counts["generation"] == 0  # the generation waits for the rest
    assert rr._ImuGuard(loop.imu_source, print).last_read_capped is True  # noqa: SLF001


# --- Codex 7b round 2 ------------------------------------------------------------------------------------------------
def test_a_baseline_ready_only_after_the_missions_deadline_is_refused():
    """P2: the wait began on an unknown generation; the first good read comes after the 0.5 s deadline."""
    r = rig()
    loop = r.loop
    loop.imu_gen_unknown = True
    assert loop._imu_arm_gate(r.now, "m1")[0] == "wait"  # noqa: SLF001
    loop.imu_gen_unknown = False
    late = r.now + int(loop.imu_watch.cfg.baseline_wait_s * 1e9) + 20 * MS
    loop.still_since_ns = r.now - 10**9
    loop.imu_watch.baseline = lambda since: ("base", None)
    assert loop._imu_arm_gate(late, "m1") == ("refuse", "imu_wait_expired")  # noqa: SLF001
    assert loop._imu_arm_gate(late, "m2") == ("ok", "base")  # noqa: SLF001 -- a mission that never waited


def test_a_source_fatal_from_the_capped_flag_is_marked_and_holds_the_frame():
    marks = []

    class Src:
        def samples(self, upto, limit):
            return []

        @property
        def last_read_capped(self):
            raise rr.SourceFatal("usb gone")

    assert rr._ImuGuard(Src(), marks.append).last_read_capped is True  # noqa: SLF001
    assert marks == ["imu:usb gone"]


def test_the_arm_deadline_is_judged_on_the_clock_read_before_the_freeze():
    """Codex 7b round 3 P1-2: the tick started 1 ms before the deadline, the clock now reads 1 ms after it."""
    r = rig()
    loop = r.loop
    loop.imu_gen_unknown = True
    assert loop._imu_arm_gate(r.now, "m1")[0] == "wait"  # noqa: SLF001
    until = loop._imu_wait_until["m1"]  # noqa: SLF001
    loop.imu_gen_unknown = False
    loop.imu_watch.baseline = lambda since: ("base", None)
    loop.clock = lambda: until + MS
    assert loop._imu_arm_gate(until - MS, "m1") == ("refuse", "imu_wait_expired")  # noqa: SLF001
