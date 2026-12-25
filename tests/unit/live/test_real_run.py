"""PR 6a-2b (docs/design/2026-11-20-real-hil-6a.md 10.1-10.3): the one run assembly -- the configuration through the
dry assembly's loaders, the refusals per reason, and S10-A through ``assemble_run`` itself on a fake clock (the rig's
fake MCU behind a transport that says it verified a HIL board; the plan worker run inline, the layer's worker
synchronous -- the only things replaced), plus the record and the scheduler."""

from __future__ import annotations

import collections
import dataclasses
import itertools
import math
import pickle
import threading
from types import SimpleNamespace

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_run as rr
from forklift_core.live.real_assembly import AssemblyRefused
from forklift_core.live.real_channels import RealChannels
from forklift_core.live.real_layer import ManualWorker
from forklift_core.live.real_loop import real_host
from forklift_core.mcu_link.build_policy import Client
from forklift_core.mcu_link.messages import StateFlag
from forklift_core.safety.arbiter import REAL_LEASED

from real_loop_rig import MS, FakeTransport, FreshMcu

HIL_YAML = rr.REPO / "config/real/s10a_hil.yaml"
START = 10_000 * MS
HIL_FLAGS = StateFlag.DRIVERS_READY | StateFlag.HIL_PLANT | StateFlag.OUTPUTS_LOCKED


class InlineJobs:
    """The plan worker's jobs computed at submit (the worker module's own job function, its payload pickled)."""

    alive = True

    def __init__(self):
        self.done, self.n, self.closed = {}, 0, False

    def submit(self, name, payload):
        from forklift_core.planning.plan_worker import _run

        self.n += 1
        name_, payload_ = pickle.loads(pickle.dumps((name, payload)))
        try:
            self.done[self.n] = (True, _run(name_, payload_))
        except Exception as err:  # noqa: BLE001
            self.done[self.n] = (False, str(err))
        return self.n

    def poll(self, job):
        return self.done.pop(job, None)

    def discard(self, job):
        self.done.pop(job, None)

    def close(self):
        self.closed = True


class SyncWorker(ManualWorker):
    def submit(self, job, fn):
        self.done.append((job, fn(job)))


class HilFake(FakeTransport):
    """The rig's fake MCU link, presenting itself as a verified HIL board (the loop TTY transport's own check)."""

    fake_mcu = False

    def __init__(self, mcu):
        super().__init__(mcu)
        self.hil_plant, self.hil_boot, self.lost = True, mcu.boot, None


@pytest.fixture(scope="module")
def base_prep():
    return rr.prepare_run(rr.RunPaths(s10a=HIL_YAML), clock=lambda: START, jobs_factory=InlineJobs, epoch=9)


class Run:
    def __init__(self, base, **kw):
        self.now = START
        self.prep = dataclasses.replace(base, channels=RealChannels(), jobs=InlineJobs())
        self.host = real_host(rr.RUN_HOST_CFG, client=Client.HIL, initial_seq=0xFB80)
        self.mcu = FreshMcu(flags=HIL_FLAGS)
        self.transport = HilFake(self.mcu)
        self.events: list = []
        self.sources = rr.make_hil_sources(self.prep, self.host, self.transport)
        for k, v in kw.items():
            setattr(self.sources, k, v)
        self.run = rr.assemble_run(self.prep, self.sources, events=self.events.append, clock=lambda: self.now,
                                   layer_worker=SyncWorker())
        self.loop = self.run.loop
        self.arbiter = self.loop.link.a
        self.channels = self.prep.channels
        self.channels.connect("c1", "op", control=True, token=900_001)
        self.lease, self.out = None, []
        self._seq, self._rid = itertools.count(1), itertools.count(1)

    def tick(self, n=1):
        rec = None
        for _ in range(n):
            self.now += 20 * MS
            rec = self.loop.cycle(self.now)
            got = self.channels.take_out()
            self.out.extend(m for _, m in got if m.get("t") != "tick")
            ticks = [m for _, m in got if m.get("t") == "tick"]
            if ticks and self.lease is not None:
                last = ticks[-1]
                self.channels.message("c1", "op", {"t": "echo", "session_epoch": 9, "lease_id": self.lease,
                                                   "echo": {"state_seq": last["state_seq"], "token": last["token"]}})
        return rec

    def say(self, kind_, /, **fields):
        msg = {"t": kind_, "request_id": f"q{next(self._rid)}", "session_epoch": 9,
               "control_gen": self.arbiter.control_gen, **fields}
        if self.lease is not None:
            msg.setdefault("lease_id", self.lease)
        if kind_ in REAL_LEASED or kind_ == "recovery":
            msg.setdefault("request_token", 900_001)
            msg.setdefault("request_seq", next(self._seq))
        self.channels.message("c1", "op", msg)
        return msg["request_id"]

    def ask(self, kind_, /, **fields):
        rid = self.say(kind_, **fields)
        self.tick()
        mine = [m for m in self.out if m.get("request_id") == rid]
        assert mine, (kind_, self.out[-5:])
        return mine[0]

    def until(self, cond, limit):
        for _ in range(limit):
            rec = self.tick()
            if cond(rec):
                return rec
        raise AssertionError(f"not reached: {self.loop.records[-1]}")

    def start(self):
        self.tick(2)
        self.run.start_session(self.now)
        self.tick(6)
        assert self.loop.permit.session_started
        self.tick(3)
        self.say("lease_request")
        self.tick()
        self.lease = self.arbiter.lease.lease_id


def test_the_hil_configuration_prepares_with_the_dry_loaders(base_prep):
    p = base_prep
    assert p.check_plan == "success" and p.map_id == "hil-s10a-1" and p.cfg.start_rear == (0.0, 0.0, 0.0)
    assert p.budget_s == 0.20 and p.overdue_end_s == 10.0  # config/real/obstacle_layer.yaml (10.9)
    assert p.layer_cfg["bridge"]["scan_period_s"] == 0.1 and p.layer_cfg["bridge"]["state_delay_s"] == 0.03
    assert p.rear_offset_m > 0 and p.body_front_m > 0 and set(p.hashes) >= {"s10a", "layer", "budget"}
    # the pallet is no obstacle in the planning occupancy; the separate obstacle beside it is (10.6)
    occ = p.occupancy
    assert not occ.occupied[occ.cell_of(2.6, 0.0)] and occ.occupied[occ.cell_of(2.6, 1.4)]


def test_s10_a_runs_through_the_production_assembly(base_prep):
    r = Run(base_prep)
    r.start()
    reply = r.ask("check_bypass", check="d5_pocket", on=True)
    assert reply["t"] == "ack", reply
    r.tick()
    reply = r.ask("pallet_register", pallet_id="P-S10", pose=[2.6, 0.0, 0.0])
    assert reply["t"] == "ack", reply
    rev = reply["targets_revision"]
    r.tick(30)
    assert r.ask("operator_start")["t"] == "ack"
    r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=rev)
    r.until(lambda rec: r.loop.core.operator_open() is not None or r.loop.permit.state == ra.LATCHED, 12000)
    op = r.loop.core.operator_open()
    assert op is not None, (r.loop.core.commands.end_reason, r.loop.permit.reason)
    assert r.ask("operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")["t"] == "ack"
    r.until(lambda rec: r.loop.permit.state == ra.LATCHED and r.loop.session.results, 4000)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]
    assert r.mcu.lift > 0.15  # the model's lift followed the DRIVEs
    kinds = {e["t"] for e in r.events}
    assert {"frame_queued", "frame_written"} <= kinds


def test_closing_confirms_a_disarm_within_one_second(base_prep):
    r = Run(base_prep)
    r.start()

    def sleep(s):
        r.now += int(s * 1e9)

    r.run.clock = lambda: r.now
    assert r.run.close(sleep=sleep) == "confirmed"
    assert r.loop.closing and r.loop.closing_disarms and r.loop.closing_confirmed_ns is not None


def test_closing_without_the_disarm_reaching_the_model_is_unconfirmed(base_prep):
    r = Run(base_prep)
    r.start()
    r.transport.mcu.receive = lambda msg, seq: None  # nothing reaches the model; its DISARMED STATEs go on

    def sleep(s):
        r.now += int(s * 1e9)

    assert r.run.close(sleep=sleep) == "disarm_unconfirmed"


@pytest.mark.parametrize("change,reason", [
    (lambda s: setattr(s, "client", Client.REAL), "precondition:C1:board:no_state"),  # U3e-2: S10's judgement itself
    (lambda s: setattr(s.transport, "hil_plant", False), "hil_check_not_held"),
    (lambda s: setattr(s.transport, "fake_mcu", True), "transport_fake_mcu"),
    (lambda s: setattr(s.slam, "map_id", "other"), "slam_map_mismatch:other"),
    (lambda s: setattr(s.scans, "sensor", "lidar2"), "scan_sensor_unknown:lidar2"),
    (lambda s: setattr(s, "imu", None), "imu_required"),
    (lambda s: setattr(s, "host", SimpleNamespace(client=Client.REAL)), "host_client_mismatch:Client.REAL"),
])
def test_assembly_refusals_by_reason(base_prep, change, reason):
    prep = dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs())
    host = real_host(rr.RUN_HOST_CFG, client=Client.HIL)
    tr = HilFake(FreshMcu(flags=HIL_FLAGS))
    sources = rr.make_hil_sources(prep, host, tr)
    change(sources)
    with pytest.raises(AssemblyRefused) as err:
        rr.assemble_run(prep, sources, layer_worker=SyncWorker())
    assert reason in err.value.reasons


def test_a_hil_scene_not_starting_at_the_origin_is_refused(tmp_path):
    import yaml

    d = yaml.safe_load(HIL_YAML.read_text())
    d["start_rear"] = [0.2, 0.0, 0.0]
    p = tmp_path / "s.yaml"
    p.write_text(yaml.safe_dump(d))
    with pytest.raises(AssemblyRefused) as err:
        rr.prepare_run(rr.RunPaths(s10a=p), jobs_factory=InlineJobs)
    assert "hil_start_not_zero" in err.value.reasons


def test_a_file_without_a_hil_scene_is_refused_for_a_hil_run(tmp_path):
    import yaml

    d = yaml.safe_load(HIL_YAML.read_text())
    d.pop("hil")
    p = tmp_path / "s.yaml"
    p.write_text(yaml.safe_dump(d))
    with pytest.raises(AssemblyRefused) as err:
        rr.prepare_run(rr.RunPaths(s10a=p), jobs_factory=InlineJobs)
    assert "hil_scene_missing" in err.value.reasons


def test_the_plan_worker_start_is_cancelled_and_closed_by_the_side_that_comes_second(base_prep):
    gate, made = threading.Event(), []

    class Slow(InlineJobs):
        def __init__(self):
            super().__init__()
            gate.wait(5)
            made.append(self)

    stop = threading.Event()
    th = threading.Thread(target=lambda: (stop.wait(0.2), stop.set()))
    th.start()
    with pytest.raises(rr.RunCancelled):
        rr.prepare_run(rr.RunPaths(s10a=HIL_YAML), jobs_factory=Slow, stop=stop)
    gate.set()
    th.join()
    for _ in range(100):
        if made:
            break
        threading.Event().wait(0.02)
    threading.Event().wait(0.05)
    assert made and made[0].closed  # finished after the cancel: the starting thread closed it


def test_the_record_never_waits_and_says_when_it_lost_rows(tmp_path):
    """A writer held back while the queue (2 rows) overflows: put() returns at once, the loss is ``queue_full`` and the
    record is not complete; the end row still reaches the file."""
    gate = threading.Event()

    class Slow:
        def __init__(self):
            self.f = open(tmp_path / "r.jsonl", "w")

        def write(self, s):
            gate.wait(5)
            self.f.write(s)

        def flush(self):
            self.f.flush()

        def close(self):
            self.f.close()

    rec = rr.RunRecord(tmp_path / "r.jsonl", maxsize=2, opener=lambda p, m: Slow())
    for i in range(50):
        rec.put({"t": "x", "i": i})
    assert rec.incomplete == "queue_full"
    gate.set()
    assert rec.close({"t": "end"}) is False
    lines = (tmp_path / "r.jsonl").read_text().splitlines()
    assert lines and '"t": "end"' in lines[-1] and '"record_incomplete": "queue_full"' in lines[-1]


def test_a_failing_writer_is_told_and_fails_the_record(tmp_path):
    class Bad:
        def write(self, s):
            raise OSError("disk")

        def flush(self):
            pass

        def close(self):
            pass

    rec = rr.RunRecord(tmp_path / "r.jsonl", opener=lambda p, m: Bad())
    rec.put({"t": "x"})
    ok = rec.close({"t": "end"})
    assert not ok and rec.failed and "disk" in rec.failed


class FakeClockLoop:
    def __init__(self, costs_ms):
        self.now, self.starts, self.costs = 0, [], list(costs_ms)
        self.fatal_source, self.records = None, []

    def cycle(self, now):
        self.starts.append(now)
        self.now += int((self.costs.pop(0) if self.costs else 1) * MS)
        return SimpleNamespace(t=0, start_interval_s=None, branch="", reason=None, seqs=[], phase=None, permit=None,
                               elapsed_s=None, notes=[])


def _sched(costs, duration_s=0.2, stop_after=None):
    loop = FakeClockLoop(costs)
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.sources, run.end_reason, run.ticks = loop, SimpleNamespace(transport=SimpleNamespace(lost=None)), \
        None, 0
    run.clock = lambda: loop.now
    stop = threading.Event()

    def sleep(s):
        loop.now += int(round(s * 1e9))
        if stop_after is not None and len(loop.starts) >= stop_after:
            stop.set()

    why = run.run(duration_s, stop=stop, sleep=sleep)
    return loop.starts, why


@pytest.mark.parametrize("operating, full, ends_s", [(True, True, 0.3), (True, False, 0.1), (False, True, 0.1)])
def test_an_operating_run_whose_time_is_up_finishes_the_transport_under_way(operating, full, ends_s):
    """Lead, 2026-12-17: never closed with the pallet on the forks. The mission keeps its deadline off every gate from
    its start on, the ticks keep their 20 ms, and the run closes once it has ended; a signal still ends it at once."""
    loop = FakeClockLoop([])
    loop.operating, seen, stop = operating, [], threading.Event()
    loop.mission_to_finish = lambda: 0.04 * 1e9 <= loop.now < 0.3 * 1e9
    cycle = loop.cycle
    loop.cycle = lambda now: seen.append((now, loop.run_deadline_ns)) or cycle(now)
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.sources, run.end_reason, run.ticks = loop, SimpleNamespace(transport=SimpleNamespace(lost=None)), None, 0
    run.prep = SimpleNamespace(paths=SimpleNamespace(full_transport=full, one_mission=False))
    loop.session = SimpleNamespace(results=[])
    run.clock = lambda: loop.now

    def sleep(s):
        loop.now += int(round(s * 1e9))

    assert run.run(0.1, stop=stop, sleep=sleep) == "deadline"
    assert loop.run_ends_ns == 0.1 * 1e9 and abs(loop.now / 1e9 - ends_s) < 0.021
    assert [b - a for (a, _), (b, _) in zip(seen, seen[1:])] == [20 * MS] * (len(seen) - 1)
    late = [d for t, d in seen if 0.04 * 1e9 < t]
    assert set(late) == ({None} if ends_s > 0.1 else {0.1 * 1e9})
    if ends_s > 0.1:
        loop.now, loop.mission_to_finish = 0, lambda: True
        run.clock = lambda: loop.now
        loop.cycle = lambda now: (stop.set() if now > 0.2 * 1e9 else None) or cycle(now)
        assert run.run(0.1, stop=stop, sleep=sleep) == "signal"


def test_the_schedule_keeps_the_20_ms_boundaries():
    starts, why = _sched([1] * 20, 0.1)
    assert why == "deadline" and starts[:5] == [0, 20 * MS, 40 * MS, 60 * MS, 80 * MS]


def test_a_tick_ending_exactly_on_a_boundary_skips_it():
    starts, _ = _sched([20, 1, 1], 0.1)
    assert starts[1] == 40 * MS  # the boundary at 20 ms was reached by the tick itself: skipped, not run late


def test_slow_ticks_skip_one_boundary_each():
    starts, _ = _sched([22, 23, 25, 1], 0.2)
    assert [b - a for a, b in zip(starts, starts[1:])][:3] == [40 * MS, 40 * MS, 40 * MS]


def test_a_stop_during_the_sleep_ends_at_the_next_wake():
    starts, why = _sched([1] * 50, 1.0, stop_after=3)
    assert why == "signal" and len(starts) == 3


# --- Codex impl round 1 ---------------------------------------------------------------------------------------------
def test_the_safety_speed_takes_the_newest_states_delay_bound(base_prep):
    """P1-1: the encoder speed's age adds the newest STATE's own round-trip bound; unknown -> no safety speed."""
    from forklift_core.live.real_teleop import encoder_speed

    r = Run(base_prep)
    r.start()
    st = r.loop.samples[-1].state
    bound = r.loop._sample_delay[(int(st.boot_id), int(st.mcu_time_us))][1]  # noqa: SLF001
    assert bound is not None and r.loop._speed_delay_s() == bound  # noqa: SLF001
    r.loop._sample_delay.clear()  # noqa: SLF001
    assert r.loop._speed_delay_s() is None  # noqa: SLF001
    reading = encoder_speed(list(r.loop.samples), r.now, r.loop.params, r.loop.steering_ok, None)
    assert not reading.speed.valid


def test_a_dead_plan_worker_is_worker_dead_and_one_without_liveness_is_refused(base_prep):
    """P1-2: the readiness reads the plan worker's own liveness; a jobs object without it is not assembled."""
    r = Run(base_prep)
    r.start()
    assert r.loop.evidence.worker_ok(r.now)
    r.prep.jobs.alive = False
    assert not r.loop.evidence.worker_ok(r.now)
    prep = dataclasses.replace(base_prep, channels=RealChannels(), jobs=SimpleNamespace(close=lambda: None))
    host = real_host(rr.RUN_HOST_CFG, client=Client.HIL)
    sources = rr.make_hil_sources(prep, host, HilFake(FreshMcu(flags=HIL_FLAGS)))
    with pytest.raises(AssemblyRefused) as err:
        rr.assemble_run(prep, sources, layer_worker=SyncWorker())
    assert "plan_worker_no_liveness" in err.value.reasons


def test_the_plan_workers_liveness_follows_its_permanent_failure():
    from forklift_core.planning.plan_worker import PlanWorker

    w = PlanWorker.__new__(PlanWorker)
    w._lock, w._dead, w._replacing = threading.Lock(), None, False  # noqa: SLF001
    w._thread = SimpleNamespace(is_alive=lambda: True)  # noqa: SLF001
    w._stopping = threading.Event()  # noqa: SLF001
    assert w.alive
    w._dead = "plan worker restart failed"  # noqa: SLF001
    assert not w.alive


def test_the_snapshot_view_compares_the_installed_results_own_correction(base_prep):
    """P2: the installed result's correction, not the applied one, is the view's installed correction."""
    r = Run(base_prep)
    r.start()
    r.tick(10)
    layer = r.run.layer
    assert layer.installed_correction() is not None
    layer._installed["correction"] = (0.5, 0.0, 0.0)  # noqa: SLF001 -- made with another correction
    view = r.loop.evidence.snapshot(r.now)
    assert view.installed_correction == (0.5, 0.0, 0.0) and view.applied_correction == (0.0, 0.0, 0.0)


def test_a_hold_is_owned_by_the_generation_it_began_in(base_prep):
    r = Run(base_prep)
    r.start()
    core = r.loop.core
    core.hold_mission_id = "m1"
    tracker = core.slam["tracker"]
    tracker.mode = "holding"
    core.commands.mission_gen += 3  # a pause within the mission: still its hold
    core.commands.mission_id = "m1"
    ev = r.loop.evidence
    assert ev.slam(r.now).hold_mission_gen == "m1" == ev.mission_gen(r.now)
    core.commands.mission_id = "m2"  # another mission: not its hold
    assert ev.slam(r.now).hold_mission_gen != ev.mission_gen(r.now)
    tracker.mode = "tracking"
    assert ev.slam(r.now).hold_mission_gen is None


def test_a_confirmation_after_the_closing_second_is_unconfirmed(base_prep):
    """P2: a closing tick begun before the end whose confirmation lands after it is late."""
    r = Run(base_prep)
    r.start()

    def sleep(s):
        r.now += int(s * 1e9)

    r.run.clock = lambda: r.now
    real_cycle = r.loop.cycle

    def late_cycle(now):
        rec = real_cycle(now)
        if r.loop.closing_confirmed_ns is not None:
            r.loop.closing_confirmed_ns = r.loop.closing_started_ns + int(1e9) + 1
        return rec

    r.loop.cycle = late_cycle
    assert r.run.close(sleep=sleep) == "disarm_unconfirmed"


def test_a_record_without_a_file_or_without_its_end_row_is_not_complete(tmp_path):
    rec = rr.RunRecord(None)
    rec.put({"t": "x"})
    assert rec.close({"t": "end"}) is False
    rec = rr.RunRecord(tmp_path / "r.jsonl")
    rec._finish.set()  # noqa: SLF001 -- the writer stops on an empty queue before the end row comes
    rec._thread.join(5)  # noqa: SLF001
    assert rec.close({"t": "end"}, timeout_s=0.5) is False and not rec.end_written


def test_a_full_queue_at_the_end_still_lets_the_writer_finish_and_close(tmp_path):
    """Round 3 P3: the end row is the last item; with no slot for it the close fails in time and the writer, once
    released, ends on the finish flag and closes its file."""
    gate, closed = threading.Event(), []

    class Slow:
        def write(self, s):
            gate.wait(5)

        def flush(self):
            pass

        def close(self):
            closed.append(True)

    rec = rr.RunRecord(tmp_path / "r.jsonl", maxsize=1, opener=lambda p, m: Slow())
    rec.put({"t": "a"})
    rec.put({"t": "b"})  # the writer holds a, b fills the one slot
    assert rec.close({"t": "end"}, timeout_s=0.2) is False
    gate.set()
    rec._thread.join(5)  # noqa: SLF001
    assert not rec._thread.is_alive() and closed  # noqa: SLF001


def test_no_imu_source_under_the_imu_none_policy(base_prep):
    from forklift_core.live.real_assembly import Watches

    prep = dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs(),
                               watches=Watches(base_prep.watches.safety, None, "none"))
    host = real_host(rr.RUN_HOST_CFG, client=Client.HIL)
    sources = rr.make_hil_sources(prep, host, HilFake(FreshMcu(flags=HIL_FLAGS)))
    assert sources.imu is None
    run = rr.assemble_run(prep, sources, layer_worker=SyncWorker())
    assert run.loop.imu_source is None


def test_a_slam_reply_iteration_failure_is_the_runs_fatal_source(base_prep):
    """P3: the guard covers the source's iteration too, not only its call."""
    r = Run(base_prep)
    r.start()

    def broken():
        yield from ()
        raise OSError("socket")

    r.sources.slam.replies = lambda now: broken()
    rec = r.tick()
    assert r.loop.fatal_source is not None and "slam:replies" in r.loop.fatal_source and rec.branch == "emergency"


def test_a_hil_run_casts_the_scene_obstacles_with_a_bundle_too(base_prep, tmp_path, monkeypatch):
    """P2: the HIL scene's fixed obstacles are read whatever map the run plans on."""
    monkeypatch.setattr(rr, "read_map", lambda bundle, cfg: (cfg.map_id, base_prep.occupancy))
    prep = rr.prepare_run(rr.RunPaths(s10a=HIL_YAML, map_bundle=tmp_path), clock=lambda: START,
                          jobs_factory=InlineJobs)
    assert prep.obstacles == [(2.6, 1.4, 0.3, 0.2, 0.0)]


# --- Codex impl round 2 ---------------------------------------------------------------------------------------------
def test_a_plan_worker_replacing_a_dead_process_is_not_alive():
    from forklift_core.planning.plan_worker import PlanWorker

    w = PlanWorker.__new__(PlanWorker)
    w._lock, w._dead, w._replacing = threading.Lock(), None, True  # noqa: SLF001
    w._thread = SimpleNamespace(is_alive=lambda: True)  # noqa: SLF001
    w._stopping = threading.Event()  # noqa: SLF001
    assert not w.alive
    w._replacing = False  # noqa: SLF001
    assert w.alive


def test_an_imu_batch_failing_while_iterated_with_source_fatal_ends_the_run(base_prep):
    r = Run(base_prep)
    r.start()

    def gen(upto, limit):
        yield (int(upto) - 1_000_000, (0.0, 0.0, 9.81))
        raise rr.SourceFatal("imu link gone")

    r.sources.imu.samples = gen
    rec = r.tick()
    assert r.loop.fatal_source is not None and "imu" in r.loop.fatal_source and rec.branch == "emergency"


def test_a_depth_check_is_registered_with_its_region_only_for_a_frame_of_this_moment(base_prep):
    """Round 2 P1-1, round 3 P1 (design 10.5 P1-4): the check is built from the very frame the core judged (handed to
    the builder), registered before the hook sets its region as the layer's exemption; a frame of another mission
    generation, or a build for another frame than the judged one, registers nothing."""
    from forklift_core.live.real_assembly import RealRequireFailed

    class Check:
        valid, invalid_reason = True, None

        def __init__(self, frame):
            self.frame = frame

        def region_control(self):
            return (2.6, 0.0, 1.8, 0.8, 0.0)

    frame = {"f": None}
    depth = SimpleNamespace(frames=lambda now: [], pocket_frame=lambda: frame["f"],
                            pocket_check=lambda *a, frame: Check(frame))
    r = Run(base_prep, depth=depth)
    r.start()
    core = r.loop.core
    hooks = core.hooks

    def make(gen, stamp):
        return SimpleNamespace(mission_gen=gen, phase=core.ms.phase, correction=(0.0, 0.0, 0.0), stamp_s=stamp)

    frame["f"] = make(core.commands.mission_gen + 1, 9.95)
    hooks.known_pocket_frame()
    with pytest.raises(RealRequireFailed):
        hooks.build_pocket_check(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 9.95)
    assert core.pocket["check"] is None and r.run.layer.exempt is None
    judged = make(core.commands.mission_gen, 9.95)
    frame["f"] = judged
    hooks.known_pocket_frame()  # the core judges this frame
    frame["f"] = make(core.commands.mission_gen, 8.00)  # the source now holds another one
    with pytest.raises(RealRequireFailed):
        hooks.build_pocket_check(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 8.00)  # not the judged frame
    assert core.pocket["check"] is None
    hooks.build_pocket_check(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 9.95)
    assert core.pocket["check"].frame is judged and r.run.layer.exempt == (2.6, 0.0, 1.8, 0.8, 0.0)


def test_a_writer_stuck_in_a_write_does_not_hold_the_close_past_its_deadline(tmp_path):
    gate = threading.Event()

    class Stuck:
        def write(self, s):
            gate.wait(10)

        def flush(self):
            pass

        def close(self):
            pass

    rec = rr.RunRecord(tmp_path / "r.jsonl", opener=lambda p, m: Stuck())
    rec.put({"t": "x"})
    import time as _t

    t0 = _t.monotonic()
    assert rec.close({"t": "end"}, timeout_s=0.2) is False
    assert _t.monotonic() - t0 < 1.0
    gate.set()


def test_the_hold_records_the_mission_it_began_in(base_prep):
    r = Run(base_prep)
    r.start()
    core = r.loop.core
    core.commands.mission_id = "m7"
    core.hold_slam(r.loop._t(r.now), held_frame_pallet=False)  # noqa: SLF001
    assert core.hold_mission_id == "m7" and core.slam["tracker"].mode == "holding"
    assert r.loop.evidence.slam(r.now).hold_mission_gen == "m7"


def test_a_file_changed_while_preparing_is_refused(monkeypatch):
    """Codex unlock U1 review P1-2: the run and the operating preconditions judge the same bytes -- a settings file that
    changes between the start and the end of the preparation refuses it."""
    calls = {"n": 0}
    real_sha = rr._sha

    def sha(path):
        calls["n"] += 1
        h = real_sha(path)
        return h if calls["n"] <= len(rr._hashed_files(rr.RunPaths(s10a=HIL_YAML))) else "changed" + h[7:]

    monkeypatch.setattr(rr, "_sha", sha)
    with pytest.raises(AssemblyRefused) as err:
        rr.prepare_run(rr.RunPaths(s10a=HIL_YAML), jobs_factory=InlineJobs)
    assert any(r.startswith("files_changed_while_preparing:") for r in err.value.reasons)


def test_an_unparsable_vehicle_file_is_still_a_structured_refusal(tmp_path):
    """Codex unlock U1 review round 4 P2: the chassis hash read at the start never escapes a YAML error."""
    bad = tmp_path / "vehicle.yaml"
    bad.write_text("chassis_model: [unclosed\n")
    with pytest.raises(AssemblyRefused):
        rr.prepare_run(rr.RunPaths(s10a=HIL_YAML, vehicle=bad), jobs_factory=InlineJobs)


def test_full_transport_reaches_the_core_options_and_a_replay_refuses_it(base_prep, tmp_path):
    """Transport plan PR-a 1 / PR-c2 C6: ``RunPaths.full_transport`` turns S10's stop at the carry height off (the CLI
    resolves it; ``RunPaths`` itself keeps S10 unless told); a replay carries no unloading or return and refuses it."""
    assert Run(base_prep).loop.core.options.s10_stop_at_lift is True
    full = dataclasses.replace(base_prep, paths=dataclasses.replace(base_prep.paths, full_transport=True))
    assert Run(full).loop.core.options.s10_stop_at_lift is False
    with pytest.raises(AssemblyRefused) as err:
        rr.prepare_run(rr.RunPaths(s10a=HIL_YAML, replay=tmp_path / "r.jsonl", full_transport=True),
                       jobs_factory=InlineJobs)
    assert err.value.reasons == ["full_transport_not_in_replay"]


def test_the_reference_plan_legs_set_the_full_transport_run_time_margin(base_prep):
    """Transport plan PR-a 10: prep keeps the reference plan's leg lengths; the submit margin is S10's without the
    full transport and ``full_transport_budget_s`` of those legs with it."""
    from forklift_core.live import real_case_a as rca

    legs = base_prep.check_legs_m
    assert set(rca.FULL_TRANSPORT_LEGS) <= set(legs) and all(legs[k] > 0 for k in rca.FULL_TRANSPORT_LEGS)
    assert rr.run_time_budget_s(base_prep) == 300.0
    full = dataclasses.replace(base_prep, paths=dataclasses.replace(base_prep.paths, full_transport=True))
    d = base_prep.data
    # the operating run's bypasses (d5_pocket without a depth source, slam, f1) cap every leg at the declared speed:
    # the margin is reckoned at the slower of the stage speed and that cap (Codex transport plan round 16 P2)
    from forklift_core.live.real_loop import DECLARED_SPEED_MPS

    slow = {k: min(float(v), DECLARED_SPEED_MPS) for k, v in d["speeds"].items()}
    assert rr.run_time_budget_s(full) == pytest.approx(rca.full_transport_budget_s(
        300.0, legs, slow, lift_target_m=d["lift_target_m"], lift_rate_mps=d["lift_rate_mps"]))
    assert rr.run_time_budget_s(full) > 300.0 + 3 * 60.0


def test_the_full_transport_exit_needs_the_mission_done():
    """Transport plan PR-a 8: S10's rule unchanged (a confirmed closing at the deadline or a signal); the full transport
    also needs its last mission done, else ``deadline_before_done``."""
    done = [{"outcome": "done", "reason": "complete"}]
    ok = ("deadline", "signal")
    assert rr.exit_verdict("confirmed", "deadline", [], ok, full_transport=False) == (rr.EXIT_OK, "deadline")
    assert rr.exit_verdict("confirmed", "deadline", done, ok, full_transport=True) == (rr.EXIT_OK, "deadline")
    assert rr.exit_verdict("confirmed", "deadline", [], ok, full_transport=True) == (1, "deadline_before_done")
    assert rr.exit_verdict("confirmed", "signal", [{"outcome": "failed"}], ok,
                           full_transport=True) == (1, "deadline_before_done")
    assert rr.exit_verdict("disarm_unconfirmed", "deadline", done, ok, full_transport=True)[0] == 1
    assert rr.exit_verdict("confirmed", "exception:X", done, ok, full_transport=True) == (1, "exception:X")


@pytest.mark.parametrize("full", [False, True])
def test_the_full_transport_hil_scan_leaves_the_pallet_out_from_the_extract(base_prep, full):
    """Transport plan PR-a 11 (the completion condition of PR-c 5 brought forward; Codex round 21 P2): the synthetic
    LiDAR's pallet box is fixed, and the carried pallet's front stops 5 cm short of it at the extract's end -- so in
    the full transport the box leaves the scan when the mission enters the extract (after its ``lifted`` answer) and
    stays out after the lowering. ``loaded()`` alone is no cue: it holds while lifting and after a recovery restore.
    S10 casts it as before. Judged on the cast beams, not only the box list."""
    prep = dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs(),
                               paths=dataclasses.replace(base_prep.paths, full_transport=full))
    host = real_host(rr.RUN_HOST_CFG, client=Client.HIL)
    sources = rr.make_hil_sources(prep, host, HilFake(FreshMcu(flags=HIL_FLAGS)))
    x, y, _ = prep.cfg.check_pallet_pose
    loop = SimpleNamespace(loaded=lambda: loop.is_loaded, is_loaded=False, odom_pose=(0.0, 0.0, 0.0),
                           core=SimpleNamespace(ms=SimpleNamespace(phase="approach")),
                           odom_listeners=[])  # PR-c1 C5: the moving pallet's settled hook (none fires here)
    for fn in sources.on_assembled:
        fn(loop)
    face = float(x) - prep.cfg.pallet_depth_m / 2 - rr.lidar_mount(prep)[0]

    import numpy as np

    def pallet_seen() -> bool:
        scan = sources.scans._cast(0.0, 0.1)
        ahead = int(np.argmax(np.cos(scan.angles_rad + rr.lidar_mount(prep)[2])))  # the sensor sits turned round
        return bool(abs(scan.ranges_m[ahead] - face) < 0.02)

    assert pallet_seen()
    for phase, loaded in (("lift", True), ("approach", True)):  # lifting; a recovery restore's unknown outline
        loop.core.ms.phase, loop.is_loaded = phase, loaded
        assert pallet_seen(), phase
    loop.core.ms.phase = "extract"
    assert pallet_seen() is (not full)
    for phase, loaded in (("transport", True), ("lower", True), ("withdraw", False), ("return_home", False)):
        loop.core.ms.phase, loop.is_loaded = phase, loaded
        assert pallet_seen() is (not full), phase
    assert all(tuple(b) in sources.scans.boxes for b in prep.obstacles)


@pytest.mark.parametrize("full", [False, True])
def test_the_full_transport_run_ends_itself_once_its_mission_is_done(full):
    """Transport plan PR-a 8 (Codex round 22 P1): the full transport's run ends on its own (``mission_done``, the
    closing DISARM path) once its last mission's ``done`` was collected; S10 keeps running to its deadline. A failed
    or uncollected end does not end it."""
    from forklift_core.live.real_run import RealRun

    results: list = []
    tr = SimpleNamespace(lost=None, revoked=None, ownership=None)
    run = SimpleNamespace(sources=SimpleNamespace(transport=tr, replay=None),
                          loop=SimpleNamespace(fatal_source=None, session=SimpleNamespace(results=results)),
                          prep=SimpleNamespace(paths=SimpleNamespace(full_transport=full)))
    assert RealRun.stop_reason(run, 0, 10**12, None) is None
    results.append({"outcome": "done", "reason": "complete", "collect_failed": "x"})
    assert RealRun.stop_reason(run, 0, 10**12, None) is None
    results.append({"outcome": "failed", "reason": "cusp_off_tolerance"})
    assert RealRun.stop_reason(run, 0, 10**12, None) is None
    results.append({"outcome": "done", "reason": "complete"})
    assert RealRun.stop_reason(run, 0, 10**12, None) == ("mission_done" if full else None)
    ok = ("deadline", "signal", "mission_done")
    assert rr.exit_verdict("confirmed", "mission_done", results, ok, full_transport=True) == (rr.EXIT_OK, "mission_done")


@pytest.mark.parametrize("state, want", [("closed", (0, "mission_done")), ("durable", (1, "insert_record_open")),
                                         ("pending", (1, "insert_record_open"))])
def test_a_full_transport_whose_insert_record_stayed_open_is_not_done(state, want):
    """Codex PR-a independent round 1 P2-1: the withdrawn close failed, so the record stays open and the next claim
    restores it as a field recovery -- the run is not done, whatever the mission said."""
    done, ok = [{"outcome": "done", "reason": "complete"}], ("deadline", "signal", "mission_done")
    ir = {"recovery_id": "r1", "mission_id": "m1", "state": state}
    assert rr.exit_verdict("confirmed", "mission_done", done, ok, full_transport=True, insert_record=ir) == want
    assert rr.exit_verdict("confirmed", "mission_done", done, ok, full_transport=True, insert_record=None) \
        == (0, "mission_done")  # no insert record of this claim: nothing to close


def test_a_full_transport_whose_withdrawn_close_is_still_unanswered_says_so():
    """Codex PR-a independent round 3 P2-2: the close's answer not read within the end's wait is not an open record --
    exit 1 all the same, under ``record_close_unresolved``."""
    done, ok = [{"outcome": "done", "reason": "complete"}], ("deadline", "signal", "mission_done")
    ir = {"recovery_id": "r1", "mission_id": "m1", "state": "durable"}
    assert rr.exit_verdict("confirmed", "mission_done", done, ok, full_transport=True, insert_record=ir,
                           closes_under_way=["r1"]) == (1, "record_close_unresolved")
    assert rr.exit_verdict("confirmed", "mission_done", done, ok, full_transport=True, insert_record=ir,
                           closes_under_way=["r0"]) == (1, "insert_record_open")


def _prep_with_site(site):
    return SimpleNamespace(start_ns=1, hashes={}, map_id="m", epoch=1, check_plan={}, kernels={}, site=site)


def test_the_site_warnings_go_into_the_head_row_and_one_line_each():
    """A survey map judged short of a quality check is used with a warning (lead 2026-12-05, the map session's split:
    ``SiteBundle.warnings``, each ``{"what", "source", figures...}``): the head row keeps them whole and the CLI shows
    ``site_warning:<what>[:<which>]`` once each. A bundle without the field (before that split) has none."""
    ws = [{"what": "fit_not_ok", "source": "survey", "position_max_m": 0.07},
          {"what": "config_changed", "source": "c6", "which": "lidar", "survey": "abc", "now": "def"}]
    prep = _prep_with_site(SimpleNamespace(warnings=ws))
    row = rr.header_row(prep, synthetic=False)
    assert row["site_warnings"] == ws and row["site_warnings"] is not ws
    assert rr.site_warning_lines(prep) == ["site_warning:fit_not_ok", "site_warning:config_changed:lidar"]
    for site in (None, SimpleNamespace()):
        p = _prep_with_site(site)
        assert rr.header_row(p, synthetic=True)["site_warnings"] == [] and rr.site_warning_lines(p) == []


def test_the_run_record_carries_the_process_pauses(monkeypatch):
    """HIL full transport (ws1 job 24841): one transport tick of 44.7 ms in 8497 (p99 1.7 ms) and the next start 60 ms
    on -- loop_slow. The record could not say what stopped the process; the run puts the pause probe's rows (garbage
    collections past 5 ms, loop gaps past 30 ms, record_sync's PauseProbe) into the run record, the gc callback
    installed and the earlier pauses dropped at the start."""
    from forklift_core.plant import record_sync as rs

    probe = rs.PauseProbe()
    probe.note("gc", 1, 9.0, {"generation": 2})  # before the run: not this record's
    monkeypatch.setattr(rs, "PROBE", probe)
    loop = FakeClockLoop([1, 1, 45, 1, 1])
    loop.odom_pose, loop.permit = (0.0, 0.0, 0.0), SimpleNamespace(events=[])
    cycle_ = loop.cycle

    def cycle(now):
        out = cycle_(now)
        if len(loop.starts) == 3:
            probe.note("gc", now + 2 * MS, 41.5, {"generation": 2, "collected": 7})
        return out
    loop.cycle = cycle
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.sources, run.end_reason, run.ticks = loop, SimpleNamespace(transport=SimpleNamespace(lost=None)), \
        None, 0
    run.layer = None
    run.clock = lambda: loop.now
    rows = []
    record = SimpleNamespace(put=rows.append, failed=None)

    def sleep(s):
        loop.now += int(round(s * 1e9))
    run.run(0.12, record=record, sleep=sleep)
    pauses = [r for r in rows if r.get("t") == "pause"]
    assert probe._gc_installed  # noqa: SLF001
    assert [(p["kind"], p["ms"], p["generation"]) for p in pauses if p["kind"] == "gc"] == [("gc", 41.5, 2)]
    assert any(p["kind"] == "loop_gap" and p["ms"] >= 60 for p in pauses)  # the 45 ms tick's next start


@pytest.mark.parametrize("lost", [False, True])
def test_the_pauses_left_at_the_runs_end_go_into_the_record_at_the_closing(monkeypatch, lost):
    """Codex transport round 42 P2: a pause in the last sleep (a collection, the start gap) is noted after the run's
    last drain; the closing puts what is left into the record once its DISARM is handled, on every way out of it."""
    from forklift_core.plant import record_sync as rs

    probe = rs.PauseProbe()
    monkeypatch.setattr(rs, "PROBE", probe)
    probe.note("gc", 5, 41.5, {"generation": 2})
    rows = []
    record = SimpleNamespace(put=rows.append, failed=None)
    loop = SimpleNamespace(closing_confirmed_ns=1, closing_started_ns=0, begin_closing=lambda now, why: None)
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.end_reason = loop, "deadline"
    run.sources = SimpleNamespace(transport=SimpleNamespace(lost="gone" if lost else None))
    run.clock = lambda: 0
    run.close(record=record, sleep=lambda s: None)
    assert [(r["kind"], r["ms"]) for r in rows if r.get("t") == "pause"] == [("gc", 41.5)]


def test_the_runs_loop_keeps_a_bounded_tick_record(base_prep):
    """HIL full transport (ws1 job pytest-62): the generation-2 collections grew 27 -> 45 ms over 500 s, the last
    one past the STATE's age at a first byte. The loop kept every tick's record (3 objects a tick, 50 a second); the
    run's loop keeps the newest RUN_RECORDS_KEPT."""
    r = Run(base_prep)
    assert isinstance(r.loop.records, collections.deque) and r.loop.records.maxlen == rr.RUN_RECORDS_KEPT == 3000


def test_a_run_asked_to_freeze_collects_and_freezes_before_its_first_tick(monkeypatch):
    """The start-up's objects out of every later collection's traversal (Codex transport round 42: once, after the
    warm-up, before the first tick): gc.collect() then gc.freeze(), only when the tool asks (``freeze_gc``)."""
    import gc

    calls = []
    loop = FakeClockLoop([1, 1])

    def collect(*a):
        calls.append("collect")
        loop.now += 45 * MS  # a start-up collection of 45 ms (Codex transport round 44 P2)
        return 0
    monkeypatch.setattr(gc, "collect", collect)
    monkeypatch.setattr(gc, "freeze", lambda: calls.append("freeze"))
    cycle_ = loop.cycle
    loop.cycle = lambda now: (calls.append("tick"), cycle_(now))[1]
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.sources, run.end_reason, run.ticks = loop, SimpleNamespace(transport=SimpleNamespace(lost=None)), \
        None, 0
    run.clock = lambda: loop.now

    def sleep(s):
        loop.now += int(round(s * 1e9))
    run.freeze_gc = True
    run.run(0.03, sleep=sleep)
    assert calls[:3] == ["collect", "freeze", "tick"]
    assert loop.starts[0] == 45 * MS and len(loop.starts) == 2  # the run's time and boundaries after the collection
    calls.clear()
    run.freeze_gc = False
    loop.now = 0
    run.run(0.03, sleep=sleep)
    assert "freeze" not in calls


def test_what_a_run_keeps_leaves_the_collections_too(monkeypatch):
    """Mock day 2026-12-17: every one of the 41 tick intervals over 30 ms was a whole collection, each longer than the last as
    the run kept more (5 ms at 5 minutes, 38 ms at 40). What outlives a few seconds is frozen too."""
    import gc

    kept, whole = [], []
    loop = FakeClockLoop([1] * 1500)
    cycle_ = loop.cycle

    def cycle(now):
        kept.extend([] for _ in range(200))  # 300,000 over the run; a whole collection of them all is the long pause
        return cycle_(now)
    loop.cycle = cycle
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.sources, run.end_reason, run.ticks = loop, SimpleNamespace(transport=SimpleNamespace(lost=None)), \
        None, 0
    run.clock = lambda: loop.now

    def sleep(s):
        loop.now += int(round(s * 1e9))
        whole.append(len(gc.get_objects(generation=2)))
    run.freeze_gc = True
    try:
        run.run(30.0, sleep=sleep)
        assert len(kept) == 300_000 and max(whole) < 80_000, (len(kept), max(whole))  # at most ~5 s of them
    finally:
        gc.unfreeze()


def test_the_record_tells_the_process_memory_once_a_minute_on_a_ticks_own_row(monkeypatch):
    """What was frozen in a dead cycle is never freed (lead 2026-12-18): the record shows how fast the process grows, with no
    row of its own (a full queue drops one, and a record short of any row is no whole record)."""
    import gc

    loop = FakeClockLoop([1] * 7000)
    monkeypatch.setattr(rr, "tick_row", lambda rec, now: {"t": "tick", "ns": now})
    loop.odom_pose, loop.permit = (0.0, 0.0, 0.0), SimpleNamespace(events=[])
    run = rr.RealRun.__new__(rr.RealRun)
    run.loop, run.end_reason, run.ticks, run.layer = loop, None, 0, None
    run.sources = SimpleNamespace(transport=SimpleNamespace(lost=None))
    run.clock = lambda: loop.now
    rows = []
    run.freeze_gc = True

    def sleep(s):
        loop.now += int(round(s * 1e9))
    try:
        run.run(125.0, sleep=sleep, record=SimpleNamespace(put=rows.append, failed=None))
    finally:
        gc.unfreeze()
    told = [r for r in rows if "rss_mb" in r]
    assert [round(r["ns"] / 1e9) for r in told] == [60, 120] and all(10 < r["rss_mb"] < 100_000 for r in told)
    assert {r["t"] for r in rows} <= {"tick", "pause"}


# --- PR-c2 D3 / C10: the session's deadline when --duration-s is omitted --------------------------------------------
def _full(prep):
    return dataclasses.replace(prep, paths=dataclasses.replace(prep.paths, full_transport=True))


def test_an_omitted_duration_is_an_hour_and_an_explicit_one_the_operators_choice():
    """Map placement D7: what the session carries is placed while it runs."""
    assert rr.session_duration(requested_s=None) == {"requested_s": None, "applied_s": 3600.0}
    assert rr.session_duration(requested_s=90) == {"requested_s": 90.0, "applied_s": 90.0}


def test_the_mission_budget_is_reckoned_for_what_is_placed(base_prep):
    """D7: the settings' own places take their plan's legs, others the straight lines, nothing placed no legs."""
    full, cfg, g = _full(base_prep), base_prep.cfg, base_prep.geometry
    assert rr.leg_lengths_m(full, cfg.check_pallet_pose, cfg.destination) == full.check_legs_m
    turned = (*cfg.destination[:2], cfg.destination[2] + math.tau)  # the same heading written another way
    assert rr.leg_lengths_m(full, cfg.check_pallet_pose, turned) == full.check_legs_m
    pallet = (cfg.wait_pose[0] + 3.0, cfg.wait_pose[1] + 4.0, 0.0)
    drop = (pallet[0], pallet[1] - 4.0, 0.0)
    assert rr.leg_lengths_m(full, pallet, drop) == pytest.approx(
        {"extract": g.extraction_m, "transport": 4.0, "withdraw": g.withdrawal_m, "return_home": 3.0})
    far = (drop[0] + 40.0, drop[1], 0.0)
    assert rr.run_time_budget_s(full, pallet, far) > rr.run_time_budget_s(full, pallet, drop)
    failed = dataclasses.replace(full, check_plan_ok=False, check_legs_m={"approach": 1.0})
    assert rr.run_time_budget_s(failed) > 300.0  # a reference plan that stopped half way
    empty = dataclasses.replace(full, cfg=dataclasses.replace(cfg, check_pallet_pose=None, destination=None),
                                check_plan_ok=None, check_legs_m={})
    assert 300.0 < rr.run_time_budget_s(empty) < rr.run_time_budget_s(empty, pallet, drop)


def test_a_hil_run_needs_both_places(tmp_path):
    import yaml

    d = yaml.safe_load(HIL_YAML.read_text())
    d["check_pallet_pose"] = d["destination"]["pose"] = None
    (tmp_path / "s.yaml").write_text(yaml.safe_dump(d))
    with pytest.raises(AssemblyRefused) as err:
        rr.prepare_run(rr.RunPaths(s10a=tmp_path / "s.yaml"), jobs_factory=InlineJobs)
    assert {"check_pallet_pose_unset", "destination_unset"} <= set(err.value.reasons)


# --- PR-c2 exit contract: the operating run's verdict and the one final verdict for the CLI and the console ---------
DONE = [{"outcome": "done", "reason": "complete"}]
CLOSED = {"recovery_id": "r1", "state": "closed"}


def test_the_operating_full_transport_exits_0_only_on_mission_done_with_its_record_closed():
    ok = ("mission_done",)
    v = rr.exit_verdict
    assert v("confirmed", "mission_done", DONE, ok, full_transport=True, insert_record=CLOSED, operating=True) == (
        rr.EXIT_OK, "mission_done")
    # the end cause is kept by the caller; the verdict says why it is no success
    for reason in ("deadline", "signal", "idle"):
        assert v("confirmed", reason, [], ok, full_transport=True, insert_record=None, operating=True) == (
            1, reason)
        assert v("confirmed", reason, [{"outcome": "done", "reason": "approach_only_done"}], ok,
                 full_transport=True, insert_record=None, operating=True)[0] == 1
    # an A/C complete without an insert record is no success on the operating client (the HIL helper's leniency)
    assert v("confirmed", "mission_done", DONE, ok, full_transport=True, insert_record=None, operating=True) == (
        1, "insert_record_missing")
    assert v("confirmed", "mission_done", DONE, ok, full_transport=True, insert_record=None) == (rr.EXIT_OK,
                                                                                                "mission_done")
    open_ = {"recovery_id": "r1", "state": "durable"}
    assert v("confirmed", "mission_done", DONE, ok, full_transport=True, insert_record=open_, operating=True) == (
        1, "insert_record_open")
    assert v("confirmed", "mission_done", DONE, ok, full_transport=True, insert_record=open_,
             closes_under_way=("r1",), operating=True) == (1, "record_close_unresolved")
    assert v("unconfirmed", "mission_done", DONE, ok, full_transport=True, insert_record=CLOSED, operating=True)[0] == 1


def test_the_operating_verdict_names_not_done_and_keeps_the_end_cause():
    end = {"reason": "deadline"}
    code = rr.operating_verdict(end, "confirmed", "deadline", [], mode="full", insert_record=None,
                                closes_under_way=())
    assert code == 1 and end == {"reason": "deadline", "verdict": "not_done"}
    end = {"reason": "mission_done"}
    assert rr.operating_verdict(end, "confirmed", "mission_done", DONE, mode="full", insert_record=CLOSED,
                                closes_under_way=()) == 0
    assert end["verdict"] == "done"
    # S10 as before: a confirmed closing at the deadline or a signal
    for reason, want in (("deadline", 0), ("signal", 0), ("revoked:x", 1)):
        end = {"reason": reason}
        assert rr.operating_verdict(end, "confirmed", reason, [], mode="s10", insert_record=None,
                                    closes_under_way=()) == want
    end = {"reason": "deadline", "end_fields_error": "x"}
    assert rr.operating_verdict(end, "confirmed", "deadline", [], mode="s10", insert_record=None,
                                closes_under_way=()) == 1


@pytest.mark.parametrize("record_ok,extra,want", [
    (True, {}, (0, "done")),
    (False, {}, (rr.EXIT_RECORD, "record_incomplete")),
    (True, {"camera_close_failed": "OSError: x"}, (1, "camera_close_failed")),
    (True, {"release_timeout": True}, (1, "release_timeout")),
    (False, {"release_timeout": True}, (rr.EXIT_RECORD, "record_incomplete")),
])
def test_one_final_verdict_for_the_cli_and_the_console(record_ok, extra, want):
    end = {"reason": "mission_done", "verdict": "done", **extra}
    assert rr.final_verdict(0, record_ok, end) == {"exit": want[0], "verdict": want[1], "reason": "mission_done",
                                                    "record_complete": record_ok, "claim_released": None,
                                                    "insert_record": None, "last_result": None,
                                                    "inside_free_unapproved": None, "closing": None,
                                                    "end_snapshot": None, "stall_warnings": None,
                                                    "slam_end": None}


def test_the_final_verdict_carries_the_end_snapshot_the_closing_and_the_stall_evidence():
    # #23 C3: what the console's handoff for a return the run deadline ended reads
    snap = {"cause": "deadline", "mission_id": 2, "phase": "return_home", "status": "running", "withdrawn": True,
            "latched_in_mission": False, "emergency_queued": False, "time_s": 500.0}
    end = {"reason": "deadline", "verdict": "not_done", "closing": "confirmed", "end_snapshot": snap,
           "stall_warnings": 3}
    out = rr.final_verdict(1, True, end)
    assert (out["closing"], out["end_snapshot"], out["stall_warnings"]) == ("confirmed", snap, 3)


def test_the_final_verdict_names_the_last_mission_result():
    # Codex PR-c2 impl round 5 P2: the console offers the return's teleop finish from the end cause it is shown
    end = {"reason": "signal", "results": [{"outcome": "done", "reason": "complete", "mission_id": 1},
                                           {"outcome": "cancelled", "reason": "x in return_home", "mission_id": 2}]}
    assert rr.final_verdict(1, True, end)["last_result"] == {"outcome": "cancelled", "reason": "x in return_home"}
    end["inside_free_unapproved"] = ["loaded", "unloaded"]  # round 6 P2: the states row 4b could not free at the start
    assert rr.final_verdict(1, True, end)["inside_free_unapproved"] == ["loaded", "unloaded"]


def test_a_body_failure_stays_the_final_verdict():
    end = {"reason": "deadline", "verdict": "not_done"}
    assert rr.final_verdict(1, True, end)["exit"] == 1 and rr.final_verdict(1, True, end)["verdict"] == "not_done"


def test_the_steer_play_casts_the_lidar_from_the_wheel_side_truth(base_prep):
    """Real play PR-2b (Codex r1 P2): with ``steer_play`` the loop feeds every STATE to the truth and the synthetic
    LiDAR reads the truth's pose, not the loop's; without it the LiDAR stays on the loop's pose."""
    r = Run(base_prep)
    assert r.sources.hil_truth is None
    assert r.sources.scans.odom_pose() == r.loop.odom_pose
    prep = dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs())
    host = real_host(rr.RUN_HOST_CFG, client=Client.HIL, initial_seq=0xFB80)
    sources = rr.make_hil_sources(prep, host, HilFake(FreshMcu(flags=HIL_FLAGS)), steer_play="0.04:0.03:0.02")
    run = rr.assemble_run(prep, sources, events=[].append, clock=lambda: START, layer_worker=SyncWorker())
    truth = sources.hil_truth
    now = START
    for _ in range(5):
        now += 20 * MS
        run.loop.cycle(now)
    assert truth.states > 0 and truth.wheel_rad is not None
    truth.odometry.pose = (1.0, 0.5, 0.3)  # the truth parted from the loop
    assert sources.scans.odom_pose() == (1.0, 0.5, 0.3) != tuple(run.loop.odom_pose)


def test_the_runs_plan_worker_searches_with_the_runs_kernels(monkeypatch):
    """A new interpreter takes the reference ones unless told: on the truck each search was five times slower for it."""
    from forklift_core import kernels
    from forklift_core.planning import plan_worker

    told, said = [], InlineJobs()
    said.route_search = "python"  # its own answer: the run's process may have what the worker's did not get
    monkeypatch.setattr(plan_worker, "PlanWorker", lambda **kw: told.append(kw) or said)
    before = kernels.mode()
    try:
        prep = rr.prepare_run(rr.RunPaths(s10a=HIL_YAML), clock=lambda: START, epoch=9)
        assert told[0]["env"]["FORKLIFT_KERNELS"] == kernels.mode() != "reference"
        assert prep.kernels["route_search"] == "python"
    finally:
        kernels.set_mode(before)
