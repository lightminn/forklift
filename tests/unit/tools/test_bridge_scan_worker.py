"""The teleop scan permit's layer on a worker (docs/plans/2026-12-07-teleop-scan-worker.md): the cycle hands the
scans over and judges on the newest published snapshot; the refresh never runs in the cycle; a dead or lagging worker
closes the permit; the lag is in the stopping model."""

from __future__ import annotations

import threading
import time

import pytest
import yaml

import test_bridge_scan as tb

bs = tb.bs
MS = tb.MS


class Held:
    """A worker that runs a job only when the test says so (the asynchrony made explicit)."""

    alive = True
    error = None

    def __init__(self):
        self.jobs, self.result = [], None

    def submit(self, job):
        self.jobs.append(job)

    def run(self):
        jobs, self.jobs = self.jobs, []
        if jobs:
            self.result = bs.run_jobs(jobs)

    def latest(self):
        return self.result

    def close(self):
        pass


def test_the_permit_opens_only_on_a_published_snapshot_and_the_cycle_never_refreshes():
    held = Held()
    w = tb.World(worker=held)
    w.step(25)
    assert w.permit.snapshot is None and w.permit.health() == "layer_pending" and w.ask()[0] == 0.0
    assert held.jobs and all(isinstance(j, bs.LayerJob) for j in held.jobs)
    assert w.permit.layer.snapshot is None  # nothing refreshed in the cycle
    held.run()
    w.step(1, scans=False)
    lim, why = w.ask()
    assert lim > 0.0, why
    assert w.permit.snap_last_s.get(bs.SENSOR) is not None


def test_scans_handed_over_while_the_worker_is_busy_all_go_into_the_next_refresh():
    held = Held()
    w = tb.World(worker=held)
    w.step(35)  # several scans, several jobs  # the yaw-rate gate needs STATEs over a scan's whole timing window first (about 0.35 s; Codex #869 r4 P2)
    jobs = list(held.jobs)
    assert len(jobs) >= 3
    held.run()
    w.step(1, scans=False)
    assert held.result.scans == sum(len(j.scans) for j in jobs) == w.permit.scans_used
    assert w.permit.status()["layer"]["refreshes"] == 1


def test_a_result_of_an_old_layer_is_never_used():
    held = Held()
    w = tb.World(worker=held)
    w.step(25)
    w.permit._new_layer()  # a restart (a break, a coast) before the worker published
    held.run()
    w.step(1, scans=False)
    assert w.permit.snapshot is None and w.ask()[0] == 0.0


def test_a_stuck_worker_closes_the_permit_once_the_snapshot_is_past_its_age_limit():
    """Lead 2026-12-07 (Jetson): the published snapshot judges while its scan is within sensor_timeout_s +
    layer_budget_s; behind the budget the lag is counted, and past the limit with a scan in work it is 0."""
    held = Held()
    w = tb.World(worker=held)
    w.step(35)  # the yaw-rate gate's warm-up (Codex #869 r4 P2)
    held.run()
    w.step(1, scans=False)
    assert w.ask()[0] > 0.0
    w.step(int(w.permit.layer_budget_s / 0.02) + 2)  # behind the budget, the snapshot still young enough
    assert w.permit.health() is None and w.ask()[0] > 0.0
    assert w.permit.status()["layer"]["lag_events"] >= 1
    limit = w.permit.layer.permission.config.sensor_timeout_s
    while w.host / 1e9 - w.permit.snap_last_s[bs.SENSOR] <= limit:
        w.step(1)
    assert w.permit.health() == "layer_pending" and w.ask() == (0.0, "layer_pending")
    held.run()
    w.step(1, scans=False)
    assert w.permit.health() is None and w.ask()[0] > 0.0


def test_a_dead_worker_closes_the_permit():
    class Dead(Held):
        alive = False
        error = "RuntimeError: boom"

    w = tb.World(worker=Dead())
    w.step(25)
    assert w.permit.health() == "layer_worker_dead" and w.ask() == (0.0, "layer_worker_dead")


def test_the_thread_worker_publishes_and_an_exception_ends_it():
    w = tb.World()  # inline, to build a layer and a job
    w.step(25)
    p = w.permit
    job = bs.LayerJob(p.layer, p.generation, (), p.now_ns, p.now_ns / 1e9, tuple(p.pose))
    t = bs.LayerThread()
    try:
        t.submit(job)
        end = time.monotonic() + 5.0
        while t.latest() is None and time.monotonic() < end:
            time.sleep(0.01)
        assert t.latest() is not None and t.latest().generation == p.generation and t.alive
        t.submit(bs.LayerJob(None, p.generation, (), 0, 0.0, (0.0, 0.0, 0.0)))  # no layer: the refresh raises
        end = time.monotonic() + 5.0
        while t.alive and time.monotonic() < end:
            time.sleep(0.01)
        assert not t.alive and t.error is not None
    finally:
        t.close()


def test_the_budget_is_in_the_stopping_model_and_the_use_age_not_the_placement():
    raw = yaml.safe_load(tb.CONFIG.read_text())
    budget = float(raw["bridge"]["layer_budget_s"])
    w = tb.World()
    p = w.permit
    cfg = p.layer.permission.config
    assert cfg.stopping.latency_s == pytest.approx(float(raw["permission"]["latency_s"]) + budget)
    assert cfg.evidence_max_age_s == pytest.approx(float(raw["grid"]["free_max_age_s"]) + budget)
    assert cfg.sensor_timeout_s == pytest.approx(float(raw["permission"]["sensor_timeout_s"]) + budget)
    # where a scan goes is its own pose at its own time, interpolated in the cycle: the worker's lag is not in it
    want_dt = 2 * float(raw["bridge"]["scan_period_s"]) + float(raw["bridge"]["state_delay_s"])
    assert p.timing["dt_s"] == pytest.approx(want_dt)


def test_the_cycle_does_not_wait_on_a_slow_refresh():
    """The thread worker: a refresh made slow (80 ms, as on the Jetson) never lengthens poll."""
    w = tb.World(worker=bs.LayerThread())
    lay = w.permit.layer
    orig = lay.refresh

    def slow(*a, **k):
        time.sleep(0.08)
        return orig(*a, **k)

    lay.refresh = slow
    try:
        worst = 0.0
        for _ in range(30):
            t0 = time.perf_counter()
            w.step(1)
            worst = max(worst, time.perf_counter() - t0)
        assert worst < 0.04, worst
        end = time.monotonic() + 5.0
        while w.permit.worker.latest() is None and time.monotonic() < end:
            time.sleep(0.01)
        w.step(1, scans=False)
        assert w.permit.snapshot is not None
    finally:
        w.permit.close()


# ---------------------------------------------------------------- Codex plan review P2 (the final output held at 0)
def test_plan_p2_1_a_scan_being_computed_holds_zero_not_no_snapshot():
    """Before the first result (start, or a new layer) a handed-over scan is layer_pending: 0, never no_snapshot,
    which DEGRADE turns into the operator's cap -- the scan may show the box ahead."""
    from forklift_core.live import real_teleop as rt

    held = Held()
    w = tb.World([tb.BOX_AHEAD], worker=held)
    w.step(25)
    assert w.ask() == (0.0, "layer_pending") and not rt.unjudgeable("layer_pending")
    held.run()
    w.step(1, scans=False)
    assert w.ask(1)[0] == 0.0 and w.ask(1)[1] != "layer_pending"  # the box, judged
    w.permit._new_layer()
    w.step(5)  # a scan of the new layer handed over, not yet computed
    assert w.ask() == (0.0, "layer_pending")


def test_plan_p2_2_an_aged_out_snapshot_with_a_newer_scan_in_work_holds_zero():
    held = Held()
    w = tb.World([tb.BOX_AHEAD], worker=held)
    w.permit.layer_budget_s = 10.0  # the lag rule apart: only the snapshot's age is at stake here
    w.step(25)
    held.run()
    w.step(1, scans=False)
    assert w.ask(1)[0] == 0.0
    timeout = w.permit.layer.permission.config.sensor_timeout_s
    w.step(int(timeout / 0.02) + 6)  # scans handed over, none computed: the published scan ages past the timeout
    assert w.permit.health() == "layer_pending" and w.ask(1) == (0.0, "layer_pending")


def test_a_result_first_read_past_the_budget_is_counted_and_judged_while_its_scan_is_young():
    """Lead 2026-12-07 (replaces Codex plan P2-3's closing): closing on a late first use made the permit flicker on
    the Jetson; the late read is counted for the record, the snapshot's age decides."""
    held = Held()
    w = tb.World(worker=held)
    w.step(25)
    held.run()
    w.step(1, scans=False)
    assert w.ask()[0] > 0.0
    while not held.jobs:
        w.step(1)  # one scan handed over
    w.step(int(w.permit.layer_budget_s / 0.02) + 1, scans=False)
    before = w.permit.status()["layer"]["lag_events"]
    held.run()  # published late: its input is past the budget at first use
    w.step(1, scans=False)
    assert w.permit._late and w.permit.status()["layer"]["lag_events"] > before
    assert w.permit.health() is None and w.ask()[0] > 0.0


def test_a_dead_worker_is_unjudgeable_for_degrade_as_a_lost_lidar():
    from forklift_core.live import real_teleop as rt

    assert rt.unjudgeable("layer_worker_dead") and not rt.unjudgeable("layer_lag")


# ---------------------------------------------------------------- Codex review r2 P2
def test_r2_p2_1_a_scan_in_work_comes_before_scan_stale_in_degrade():
    """DEGRADE: the newest handed-over scan aged past the sensor timeout while it is still computed is layer_pending
    (0), never scan_stale -- that is the operator's cap over a result that may show the box."""
    from forklift_core.live import real_teleop as rt
    from test_bridge_scan_degrade import DWorld

    held = Held()
    w = DWorld([tb.BOX_AHEAD])
    w.permit.worker = held
    w.dstep(25)
    held.run()
    w.dstep(1, scans=False)
    while not held.jobs:
        w.dstep(1)  # one scan handed over, not computed
    timeout = w.permit.layer.permission.config.sensor_timeout_s
    w.permit.last_used_s = w.host / 1e9 - timeout - 0.01  # measured long ago, handed over late
    w.permit.snap_last_s = {bs.SENSOR: w.permit.last_used_s - 0.1}
    assert w.permit.health() == "layer_pending" and not rt.unjudgeable("layer_pending")
    assert w.ask() == (0.0, "layer_pending")
    held.run()
    w.dstep(1, scans=False)
    assert w.permit.health() == "scan_stale"  # computed: the stale scan is unjudgeable again, as before the worker


def test_r2_p2_2_first_use_is_timed_at_the_read_not_at_the_cycle_start():
    """A result published while the cycle runs, read 30 ms in, past the budget though the cycle began inside it."""
    import itertools

    class Late(Held):
        auto = False

        def latest(self):
            if self.auto:
                self.run()
            return self.result

    held = Late()
    w = tb.World(worker=held)
    w.step(25)
    held.run()
    w.step(1, scans=False)
    assert w.ask()[0] > 0.0
    while not held.jobs:
        w.step(1)  # handed over at w.host
    w.step(round(w.permit.layer_budget_s / 0.02) - 2, scans=False)
    held.auto = True
    w.permit._clock = itertools.count(0, 30_000_000).__next__  # each read 30 ms later in the cycle
    before = w.permit.lag_events
    w.step(1, scans=False)  # the cycle starts 20 ms inside the budget; the result is read 10 ms past it
    assert w.permit._late and w.permit.lag_events > before  # counted at the read (judged on: the age decides)


def test_r2_p2_3_a_dead_thread_worker_holds_no_jobs_and_the_permit_hands_none_over():
    w = tb.World()
    w.step(25)
    p = w.permit
    job = bs.LayerJob(p.layer, p.generation, (), p.now_ns, p.now_ns / 1e9, tuple(p.pose))
    t = bs.LayerThread()
    bad = bs.LayerJob(None, 0, (), 0, 0.0, (0.0, 0.0, 0.0))  # its run raises
    t.submit(bad)
    deadline = time.monotonic() + 5.0
    while t.alive and time.monotonic() < deadline:
        time.sleep(0.01)
    assert not t.alive and t.error
    for _ in range(5):
        t.submit(job)
    assert t._jobs == []

    class Dead(Held):
        alive = False
        error = "RuntimeError: boom"

    d = Dead()
    w2 = tb.World(worker=d)
    w2.step(25)
    assert d.jobs == [] and len(w2.permit._pending) == 0
    assert w2.ask() == (0.0, "layer_worker_dead")


# ---------------------------------------------------------------- Jetson 2026-12-07 timing (teleop_20261207_205459)
class Slow(Held):
    """A worker that publishes each job ``delay_ms`` after its handover (the Jetson: about 80 ms to first read)."""

    def __init__(self, delay_ms):
        super().__init__()
        self.delay_ns = int(delay_ms * MS)

    def tick(self, now_ns):
        due = [j for j in self.jobs if now_ns - j.input_ns >= self.delay_ns]
        if due:
            self.jobs = [j for j in self.jobs if j not in due]
            self.result = bs.run_jobs(due)


def _jetson_world(monkeypatch, boxes=(), *, degrade=False, lag_ms=120, delay_ms=80):
    """Scans every 100 ms received lag_ms after their stamp (the bridge places them a period earlier: about 220 ms
    old at handover), published delay_ms later: the published scan is 300-400 ms old at use, as on the Jetson."""
    real_scan = tb.scan
    monkeypatch.setattr(tb, "scan", lambda *a, **k: real_scan(*a, **{**k, "lag_ms": lag_ms}))
    slow = Slow(delay_ms)
    if degrade:
        from test_bridge_scan_degrade import DWorld

        w = DWorld(list(boxes))
        w.permit.worker = slow
        stepper = w.dstep
    else:
        w = tb.World(list(boxes), worker=slow)
        stepper = w.step

    def step(n=1):
        for _ in range(n):
            stepper(1)
            slow.tick(w.host)
            w.permit._take()

    return w, step


@pytest.mark.parametrize("delay_ms", [80, 182])
def test_jetson_timing_keeps_an_open_floor_open_between_results(monkeypatch, delay_ms):
    """The 3e29279a flicker: between results the permit went to layer_pending / layer_lag. With the age limit at
    sensor_timeout_s + layer_budget_s it stays open on every cycle, at the Jetson's p50 and at its maximum delay."""
    w, step = _jetson_world(monkeypatch, delay_ms=delay_ms)
    step(40)  # the yaw-rate gate needs STATEs over a scan's whole timing window first (about 0.35 s; Codex #869 r4 P2)
    assert w.permit.snapshot is not None
    for _ in range(250):  # 5 s
        step()
        lim, why = w.ask()
        assert lim > 0.0, (why, w.host / 1e9 - w.permit.snap_last_s.get(bs.SENSOR))


def test_jetson_timing_never_gives_degrade_the_cap_over_a_box(monkeypatch):
    from forklift_core.live import real_teleop as rt

    w, step = _jetson_world(monkeypatch, [tb.BOX_AHEAD], degrade=True)
    step(30)
    for _ in range(250):
        step()
        lim, why = w.ask()
        assert lim == 0.0 and not rt.unjudgeable(why), why


def test_a_scan_published_360_ms_old_is_judged_not_stale(monkeypatch):
    """Codex r3 P2-1: adapter 145 ms, bridge 35 ms, first read 80 ms -- the published scan is 360 ms old. Within the
    age limit it is judged (DEGRADE: the box's 0, never scan_stale's cap)."""
    from forklift_core.live import real_teleop as rt

    w, step = _jetson_world(monkeypatch, [tb.BOX_AHEAD], degrade=True, lag_ms=145, delay_ms=115)
    step(30)
    for _ in range(100):
        step()
        lim, why = w.ask()
        assert lim == 0.0 and not rt.unjudgeable(why), why
