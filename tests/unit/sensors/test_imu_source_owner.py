"""5b-2b (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.3): the IMU delay bound's engineering approval
(``imu_timing_approval``, a loader of its own -- ``ImuSourceConfig`` and the replay header keys stay as they are) and
the operating source's reads of the owner's lock-free loss probe (``generation()`` and ``samples()``)."""

import threading
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from forklift_core.sensors.imu_source import (
    IMU_YAML,
    WRAP_US,
    ImuSource,
    ImuSourceLost,
    imu_source_config_from,
    imu_timing_approval,
    load_imu_source_config,
)

MS = 1_000_000
G = (0.0, 0.0, 9.81)
PROFILE = "ab" * 32


def raw_imu(**timing):
    raw = yaml.safe_load(Path(IMU_YAML).read_text())
    raw["timing"].update({"delay_bound_s": None, "measured": False, "basis": None, "decision_id": None, "basis_doc": None,
                          "applies_to": {"profile_sha256": None}, **timing})  # before any stand, whatever is shipped
    return raw


ENGINEERING = {"delay_bound_s": 0.03, "basis": "engineering", "decision_id": "imu-delay-engineering-x",
               "basis_doc": "docs/decisions/imu-delay.md", "applies_to": {"profile_sha256": PROFILE}}


# --- the approval loader ---------------------------------------------------------------------------------------------
def test_the_shipped_imu_yaml_carries_the_trucks_own_stand_and_the_watch_names_the_same_one():
    raw = yaml.safe_load(Path(IMU_YAML).read_text())
    assert {"basis", "decision_id", "basis_doc", "applies_to"} <= set(raw["timing"])
    watch = yaml.safe_load(Path(IMU_YAML).with_name("safety_watch.yaml").read_text())["imu"]
    got = imu_timing_approval(raw)  # real_calibrate.py imu-stand on the truck, 2026-12-28
    assert (got.basis, got.decision_id) == ("stand", watch["provenance"]["source"]) and watch["provenance"]["measured"]
    assert watch["level_ref_for"]["serial"] and watch["level_ref_for"]["mount_record"] == "unmeasured"
    assert imu_timing_approval(raw_imu()) is None


def test_an_older_imu_yaml_without_the_keys_has_no_approval_and_still_loads():
    raw = yaml.safe_load(Path(IMU_YAML).read_text())
    for k in ("basis", "decision_id", "basis_doc", "applies_to"):
        raw["timing"].pop(k, None)
    assert imu_timing_approval(raw) is None
    assert imu_source_config_from(raw) == load_imu_source_config()


def test_an_engineering_approval_names_its_decision_document_and_profile():
    a = imu_timing_approval(raw_imu(**ENGINEERING))
    assert (a.basis, a.decision_id, a.basis_doc, a.profile_sha256, a.delay_bound_s) == (
        "engineering", "imu-delay-engineering-x", "docs/decisions/imu-delay.md", PROFILE, 0.03)


@pytest.mark.parametrize("change, match", [
    ({"decision_id": ""}, "decision_id"),
    ({"basis_doc": None}, "basis_doc"),
    ({"applies_to": None}, "applies_to"),
    ({"applies_to": {"profile_sha256": "xyz"}}, "applies_to"),
    ({"applies_to": {"profile_sha256": PROFILE, "serial": "1"}}, "applies_to"),
    ({"delay_bound_s": None}, "delay_bound_s"),
    ({"measured": True}, "measured"),
    ({"basis": "measured"}, "basis"),
    ({"basis": "guess"}, "basis"),
])
def test_an_incomplete_or_mixed_engineering_approval_is_refused(change, match):
    with pytest.raises(ValueError, match=match):
        imu_timing_approval(raw_imu(**{**ENGINEERING, **change}))


def test_a_null_basis_with_approval_fields_left_set_is_refused():
    with pytest.raises(ValueError, match="basis"):
        imu_timing_approval(raw_imu(basis=None, decision_id="d", basis_doc=None, applies_to=None))


STAND = {**ENGINEERING, "basis": "stand", "decision_id": "real_calibrate:imu-stand:0123456789ab"}


def test_a_stand_basis_names_its_record_and_builds_an_operating_source():
    raw = raw_imu(**STAND)
    a = imu_timing_approval(raw)
    assert a.basis == "stand" and a.decision_id.endswith("0123456789ab") and a.profile_sha256 == PROFILE
    assert ImuSource(imu_source_config_from(raw), operating=True, approval=a).operating
    for change, match in (({"decision_id": "lead-2026-12-22"}, "record"), ({"measured": True}, "a stand basis"),
                          ({"applies_to": {"profile_sha256": None}}, "applies_to")):
        with pytest.raises(ValueError, match=match):
            imu_timing_approval(raw_imu(**{**STAND, **change}))


@pytest.mark.parametrize("basis, exceeded", [(ENGINEERING, True), (STAND, False)])
def test_half_the_bound_withdraws_an_engineering_basis_only(basis, exceeded):
    """A stand's bound was chosen with the delays' spread known: 20 ms of a 30 ms bound is within it."""
    raw = raw_imu(**basis)
    s = ImuSource(imu_source_config_from(raw), operating=True, approval=imu_timing_approval(raw), now_ns=Clock())
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(125 * MS, "a", 5_000, "hardware_clock", G)
    s.samples(200 * MS, 64)
    d = s.delay_diag()
    assert d["max_ns"] > 19 * MS and d["exceeded"] is exceeded and s.stopped is None


@pytest.mark.parametrize("receipt_us, broken", [(35_500, False), (36_600, True)])
def test_a_stand_basis_drops_a_late_sample_and_stays(receipt_us, broken):
    """30 ms bound: a sample past 31 ms of spread (the source's own slack) is dropped; alone it neither withdraws the approval
    nor stops the source (2026-12-28)."""
    raw = raw_imu(**STAND)
    s = ImuSource(imu_source_config_from(raw), operating=True, approval=imu_timing_approval(raw), now_ns=Clock())
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(100 * MS + receipt_us * 1000, "a", 5_000, "hardware_clock", G)
    s.samples(200 * MS, 64)
    d = s.delay_diag()
    assert not d["exceeded"] and d["late_n"] == int(broken) and s.stopped is None


def test_an_operating_source_stands_on_a_verified_engineering_approval():
    raw = raw_imu(**ENGINEERING)
    cfg, a = imu_source_config_from(raw), imu_timing_approval(raw)
    assert not cfg.measured
    s = ImuSource(cfg, operating=True, approval=a)
    assert s.operating and s.bound_ns == 30 * MS
    with pytest.raises(ValueError, match="delay_unmeasured"):
        ImuSource(cfg, operating=True)  # the same bound without the approval: diagnostic only


def test_an_approval_for_another_bound_is_refused():
    raw = raw_imu(**ENGINEERING)
    cfg, a = imu_source_config_from(raw), imu_timing_approval(raw)
    with pytest.raises(ValueError, match="approval"):
        ImuSource(replace(cfg, delay_bound_s=0.02), operating=True, approval=a)


# --- the loss probe --------------------------------------------------------------------------------------------------
class Probe:
    """Unset until its ``set_at``-th read after ``arm``; from then on the loss's reason."""

    def __init__(self):
        self.reason, self.reads, self.set_at = None, 0, None

    def arm(self, k):
        self.reads, self.set_at = 0, k

    def __call__(self):
        self.reads += 1
        if self.set_at is not None and self.reads >= self.set_at:
            self.reason = "device_removed"
        return self.reason


class Clock:
    def __init__(self, ns=0):
        self.ns = ns

    def __call__(self):
        return self.ns


def operating(**kw):
    raw = raw_imu(**ENGINEERING)
    clock, probe = Clock(), Probe()
    s = ImuSource(imu_source_config_from(raw), operating=True, approval=imu_timing_approval(raw), now_ns=clock,
                  loss_probe=probe, **kw)
    return s, clock, probe


def feed(s, host0_ms, dev0_us, n, *, step_ms=5, dev_step_us=5000):
    for k in range(n):
        s.push((host0_ms + k * step_ms) * MS, "a", (dev0_us + k * dev_step_us) % WRAP_US, "hardware_clock", G)


def test_an_unset_probe_changes_nothing():
    s, clock, probe = operating()
    feed(s, 100, 0, 3)
    clock.ns = 120 * MS
    assert len(s.samples(clock.ns, 64)) == 3 and s.generation() == 1


@pytest.mark.parametrize("k", [1, 2])
def test_a_probe_set_before_or_during_a_generation_read_answers_the_final_generation(k):
    s, clock, probe = operating()
    feed(s, 100, 0, 3)
    clock.ns = 120 * MS
    s.samples(clock.ns, 64)
    probe.arm(k)
    assert s.generation() == 2  # the final generation at once (a loss seen at the second read is still queued)
    assert s.generation() == 2 and s.counts["lost"] == 1  # read again: the same loss, applied once
    assert s.generation_why == "lost:device_removed" and s.stopped == "lost:device_removed"


def test_a_loss_behind_waiting_samples_counts_at_once():
    s, clock, probe = operating()
    feed(s, 100, 0, 3)
    probe.reason = "device_removed"
    assert s.generation() == 2  # the samples still wait; the loss is counted ahead of them


@pytest.mark.parametrize("k", [1, 2])
def test_a_probe_set_before_or_during_a_sample_read_raises_and_drops_the_batch(k):
    s, clock, probe = operating()
    feed(s, 100, 0, 3)
    clock.ns = 120 * MS
    probe.arm(k)
    with pytest.raises(ImuSourceLost, match="device_removed"):
        s.samples(clock.ns, 64)
    assert s.generation() == 2  # the loss queued behind the dropped batch's samples counts at once
    with pytest.raises(ImuSourceLost):
        s.samples(clock.ns, 64)  # every later read too: the source is final


def test_a_loss_right_after_a_capped_read_still_reaches_the_generation():
    s, clock, probe = operating()
    feed(s, 100, 0, 10)
    clock.ns = 160 * MS
    assert len(s.samples(clock.ns, 4)) == 4 and s.last_read_capped
    probe.reason = "device_removed"
    with pytest.raises(ImuSourceLost):
        s.samples(clock.ns, 4)
    assert s.generation() == 2


def test_the_consumer_notice_after_the_probe_is_the_same_loss():
    s, clock, probe = operating()
    feed(s, 100, 0, 2)
    probe.reason = "device_removed"
    assert s.generation() == 2
    s.lost("device_removed")
    assert s.generation() == 2 and s.counts["lost"] == 2  # counted, no second generation


def test_a_loss_raised_while_the_generation_read_waits_for_the_queue_lock_is_seen():
    s, clock, probe = operating()
    feed(s, 100, 0, 2)
    out = {}
    with s._lock:  # noqa: SLF001 -- the callback holding the queue lock while the loop reads
        t = threading.Thread(target=lambda: out.setdefault("gen", s.generation()))
        t.start()
        t.join(0.1)
        probe.reason = "device_removed"
    t.join(5)
    assert out["gen"] == 2


def test_an_observation_source_records_through_the_loss_without_raising():
    raw = yaml.safe_load(Path(IMU_YAML).read_text())
    clock, probe = Clock(), Probe()
    s = ImuSource(imu_source_config_from(raw), operating=False, record=True, now_ns=clock, loss_probe=probe)
    feed(s, 100, 0, 3)
    clock.ns = 120 * MS
    probe.reason = "device_removed"
    assert len(s.samples(clock.ns, 64)) == 3  # the samples before the loss are still recorded
    assert s.generation() == 2


# --- the withdrawal input: imu_delay_diag (5b-2 plan step 6) ---------------------------------------------------------
def _jittered(s, jitter_ms):
    for k, j in enumerate(jitter_ms):
        s.push(int((100 + 5 * k + j) * MS), "a", k * 5000, "hardware_clock", G)


def test_the_delay_spread_is_kept_against_half_the_bound():
    s, clock, _ = operating()
    _jittered(s, [0, 2, 4, 1, 3, 0])
    clock.ns = 200 * MS
    s.samples(clock.ns, 64)
    d = s.delay_diag()
    assert d["n"] == 5 and d["bound_ns"] == 30 * MS  # the first sample of the clock has none before it and d["half_bound_ns"] == 15 * MS
    assert d["max_ns"] == pytest.approx(4 * MS, abs=0.01 * MS) and d["p99_ns"] <= 4.1 * MS
    assert d["exceeded"] is False and d["mismatch_ns"] is None


def test_a_spread_over_half_the_bound_is_exceeded_while_the_source_still_stands():
    s, clock, _ = operating()
    _jittered(s, [0, 20, 20])
    clock.ns = 200 * MS
    assert len(s.samples(clock.ns, 64)) == 3 and s.stopped is None
    assert s.delay_diag()["exceeded"] is True


def test_a_clock_mismatch_is_itself_withdrawal_evidence_with_its_spread():
    s, clock, _ = operating()
    _jittered(s, [0] + [35] * 110)  # late for longer than half a second: the clocks are apart
    clock.ns = 800 * MS
    while s.samples(clock.ns, 64):
        pass
    d = s.delay_diag()
    assert s.generation_why == "clock_mismatch" and d["apart"] is True and d["exceeded"] is True
    assert d["mismatch_ns"] == pytest.approx(35 * MS, abs=0.06 * MS) and d["stopped"] is None  # less the drift allowed


def test_no_judged_sample_leaves_the_spread_unknown():
    s, _, _ = operating()
    d = s.delay_diag()
    assert d["n"] == 0 and d["max_ns"] is None and d["p99_ns"] is None and d["exceeded"] is None


# --- Codex 5b-2b review round 1 P2-1: a set probe is answered without waiting for the queue lock ---------------------
def test_a_set_probe_is_answered_while_the_callback_holds_the_queue_lock():
    s, clock, probe = operating()
    feed(s, 100, 0, 3)
    clock.ns = 120 * MS
    assert len(s.samples(clock.ns, 64)) == 3 and s.generation() == 1
    out = {}
    with s._lock:  # noqa: SLF001 -- a callback holding the queue lock; the probe already set
        probe.reason = "device_removed"

        def read():
            try:
                s.samples(clock.ns, 64)
            except ImuSourceLost as err:
                out["lost"] = err.reason
            out["gen"] = s.generation()

        t = threading.Thread(target=read)
        t.start()
        t.join(2)
        assert out == {"lost": "device_removed", "gen": 2}  # answered before the lock is released
    assert s.generation() == 2 and s.stopped == "lost:device_removed"  # the same final generation once it is free


def test_a_mismatch_just_over_the_tolerance_keeps_its_spread():
    """Codex 5b-2b round 1 P3: compared in the judgement's own units, so a late sample always names its spread."""
    s, clock, _ = operating()
    # the second sample 5003 us of device time later and its receipt the bound + 1 ms + 501 ns later than that: its
    # spread is the tolerance + 0.7 ns in the judgement's 10 x ns units (5003 of them the 100 ppm drift allowance)
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(100 * MS + 5_003_000 + 31_000_501, "a", 5003, "hardware_clock", G)
    clock.ns = 300 * MS
    s.samples(clock.ns, 64)
    d = s.delay_diag()
    assert d["late_n"] == 1 and d["late_max_ns"] is not None and d["exceeded"] is True


# --- Codex 5b-2b review round 2 --------------------------------------------------------------------------------------
def test_a_loss_caught_between_its_flag_and_its_boundary_still_changes_the_generation():
    """P1: ``lost()`` sets its flag before it queues the boundary; a read in between (the queue lock held by
    ``lost()``) must not answer the old generation -- the tick would keep the watch's baseline and drive on."""
    s, clock, probe = operating()
    feed(s, 100, 0, 3)
    clock.ns = 120 * MS
    s.samples(clock.ns, 64)
    before = s.generation()
    inside, go = threading.Event(), threading.Event()
    add = s._add_mark  # noqa: SLF001

    def paused(mark, *, at_head):
        if str(mark[2]).startswith("lost:"):
            inside.set()
            go.wait(2)
        add(mark, at_head=at_head)

    s._add_mark = paused  # noqa: SLF001
    probe.reason = "device_removed"
    t = threading.Thread(target=s.lost, args=("device_removed",))
    t.start()
    assert inside.wait(2)
    out = {}
    with pytest.raises(ImuSourceLost):
        s.samples(clock.ns, 64)
    out["gen"] = s.generation()  # lost() still holds the lock between its flag and its boundary
    go.set()
    t.join(2)
    assert out["gen"] > before
    assert s.generation() >= out["gen"]  # never back again once the boundary is queued


@pytest.mark.parametrize("read", ["generation", "samples"])
def test_a_reader_already_waiting_for_the_lock_answers_a_loss_raised_while_it_waits(read):
    """P2 (round 1 P2-1 left open): the probe clear when the read starts, set while it waits on the queue lock."""
    s, clock, probe = operating()
    feed(s, 100, 0, 3)
    clock.ns = 120 * MS
    s.samples(clock.ns, 64)
    before = s.generation()
    out = {}

    def run():
        try:
            out["gen"] = s.generation() if read == "generation" else (s.samples(clock.ns, 64), s.generation())[1]
        except ImuSourceLost as err:
            out["lost"] = err.reason
            out["gen"] = s.generation()

    with s._lock:  # noqa: SLF001 -- held across the whole read: only the probe can end the wait
        t = threading.Thread(target=run)
        t.start()
        t.join(0.1)
        assert t.is_alive()  # waiting on the lock, the probe still clear
        probe.reason = "device_removed"
        t.join(2)
        assert not t.is_alive() and out["gen"] > before, out
        if read == "samples":
            assert out["lost"] == "device_removed"


def test_the_raw_gyro_is_kept_only_while_asked_and_judged_by_nothing():
    src = ImuSource(load_imu_source_config(), operating=False, now_ns=lambda: 7 * MS)
    src.push(1 * MS, "g", 10, "hardware_clock", (0.1, 0.2, 0.3))
    assert src.drain_gyro() == []
    src.keep_gyro(True)
    src.push(2 * MS, "g", 20, "hardware_clock", (0.1, 0.2, 0.3))
    src.push(None, "g", None, "hardware_clock", (0.0, 0.0, 0.4))
    assert src.drain_gyro() == [(2 * MS, 20, 0.1, 0.2, 0.3), (7 * MS, None, 0.0, 0.0, 0.4)] and src.drain_gyro() == []
    src.keep_gyro(True)  # asked again: nothing lost
    for k in range(src.GYRO_KEPT + 5):
        src.push(k, "g", k, "hardware_clock", (0.0, 0.0, 0.0))
    got = src.drain_gyro()
    assert len(got) == src.GYRO_KEPT and got[0][0] == 5
    src.keep_gyro(False)
    src.push(3 * MS, "g", 30, "hardware_clock", (0.1, 0.2, 0.3))
    assert src.drain_gyro() == [] and src.counts["gyro"] == 1 + 2 + src.GYRO_KEPT + 5 + 1


def test_the_raw_gyro_is_read_without_waiting_for_the_queues_lock():
    """Each tick of the drive reads it, for the record: with the receiving thread held up inside the lock, the loop stood with it for as long
    (HIL 2027-01-02: 0.6 s, a late tick in place of the stop for a lost camera). What came is there at the next read."""
    src, got = ImuSource(load_imu_source_config(), operating=False, now_ns=lambda: 7 * MS), []
    src.keep_gyro(True)
    src.push(2 * MS, "g", 20, "hardware_clock", (0.1, 0.2, 0.3))
    t = threading.Thread(target=lambda: got.append((src.keep_gyro(True), src.drain_gyro())), daemon=True)
    with src._lock:  # noqa: SLF001
        t.start()
        t.join(1.0)
        assert got == [(None, [])]
    assert src.drain_gyro() == [(2 * MS, 20, 0.1, 0.2, 0.3)]
