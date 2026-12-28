"""PR 7 design 5 (7b): the real D435i accelerometer source -- the callback only queues, the loop reads
``(gen, lo, hi, accel)`` with ``[receipt - bound, receipt]`` intervals, generations on restart / clock mismatch /
receive gap / overflow / loss, a wrap is a forward step, diagnostic until the delay bound is measured, and a record's
raw fields replay to the same rows."""

import json
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from forklift_core.live.real_run import IMU_APPROVAL_GAP_BUDGET_S
from forklift_core.safety.real_watch import ImuWatch, load_imu_config
from forklift_core.sensors.imu_source import (
    IMU_YAML,
    WRAP_US,
    ImuSource,
    fits_watch,
    load_imu_source_config,
    replay,
)

MS = 1_000_000
G = (0.0, 0.0, 9.81)
CFG = replace(load_imu_source_config(), delay_bound_s=None, measured=False)  # as before any stand
MEASURED = replace(CFG, delay_bound_s=0.02, measured=True)
SAFETY = Path(IMU_YAML).with_name("safety_watch.yaml")


class Clock:
    def __init__(self, ns=0):
        self.ns = ns

    def __call__(self):
        return self.ns


def src(cfg=MEASURED, **kw):
    clock = Clock()
    return ImuSource(cfg, operating=cfg.measured, now_ns=clock, **kw), clock


def feed(s, host0_ms, dev0_us, n, *, step_ms=5, dev_step_us=5000):
    for k in range(n):
        s.push((host0_ms + k * step_ms) * MS, "a", (dev0_us + k * dev_step_us) % WRAP_US, "hardware_clock", G)


# --- the shipped config --------------------------------------------------------------------------------------------
def test_an_unmeasured_config_is_diagnostic_and_no_operating_source_can_be_built():
    assert CFG.delay_bound_s is None and not CFG.measured
    with pytest.raises(ValueError, match="delay_unmeasured"):
        ImuSource(CFG, operating=True)
    s = ImuSource(CFG, operating=False)
    assert s.bound_ns == int(CFG.provisional_delay_bound_s * 1e9)


def test_a_measured_flag_without_a_bound_is_refused(tmp_path):
    raw = yaml.safe_load(Path(IMU_YAML).read_text())
    raw["timing"].update(delay_bound_s=None, measured=True, basis=None, decision_id=None, basis_doc=None,
                         applies_to={"profile_sha256": None})
    p = tmp_path / "imu.yaml"
    p.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match="measured without"):
        load_imu_source_config(p)


def test_the_bound_must_leave_the_watch_its_gap():
    """delay + one 200 Hz period within an approval's 50 ms budget (inside the watch's own 100 ms since 2026-12-22):
    45 ms fits, 46 ms does not."""
    gap = IMU_APPROVAL_GAP_BUDGET_S
    assert gap == 0.05 and load_imu_config(SAFETY).gap_max_s == 0.1
    assert fits_watch(CFG, gap, bound_s=0.045) and not fits_watch(CFG, gap, bound_s=0.046)
    assert fits_watch(CFG, gap, bound_s=CFG.provisional_delay_bound_s)
    assert not fits_watch(CFG, gap)  # unmeasured: nothing fits


# --- intervals and order -------------------------------------------------------------------------------------------
def test_intervals_are_receipt_minus_the_bound_to_receipt():
    s, _ = src()
    feed(s, 100, 0, 3)
    out = s.samples(200 * MS, 64)
    assert [(g, lo, hi) for g, lo, hi, _ in out] == [(1, (t - 20) * MS, t * MS) for t in (100, 105, 110)]
    assert out[0][3] == G


def test_only_samples_received_up_to_the_read_and_at_most_limit():
    s, _ = src()
    feed(s, 100, 0, 5)
    assert [hi for _, _, hi, _ in s.samples(110 * MS, 64)] == [100 * MS, 105 * MS, 110 * MS]
    feed(s, 125, 25_000, 5)
    assert len(s.samples(10_000 * MS, 2)) == 2 and len(s.samples(10_000 * MS, 64)) == 5


def test_gyro_and_missing_device_times_are_dropped_and_counted():
    s, _ = src()
    s.push(100 * MS, "g", 0, "hardware_clock", (0.1, 0.0, 0.0))
    s.push(101 * MS, "a", None, "hardware_clock", G)
    s.push(102 * MS, "a", WRAP_US, "hardware_clock", G)
    s.push(103 * MS, "a", 5, "hardware_clock", G)
    assert len(s.samples(200 * MS, 64)) == 1
    assert s.counts["gyro"] == 1 and s.counts["missing_dev"] == 2


def test_a_repeated_device_time_and_a_small_step_back_are_dropped():
    s, _ = src()
    s.push(100 * MS, "a", 50_000, "hardware_clock", G)
    s.push(105 * MS, "a", 50_000, "hardware_clock", G)  # the same sample again
    s.push(106 * MS, "a", 45_000, "hardware_clock", G)  # 5 ms back: late, not a restart
    s.push(110 * MS, "a", 60_000, "hardware_clock", G)
    out = s.samples(200 * MS, 64)
    assert [hi for _, _, hi, _ in out] == [100 * MS, 110 * MS]
    assert s.counts["dup"] == 1 and s.counts["late"] == 1 and s.generation() == 1


def test_a_wrap_is_a_forward_step_in_the_same_generation():
    s, _ = src()
    feed(s, 100, WRAP_US - 7_500, 4)  # ..., 2**32 - 2500, 2500, 7500
    out = s.samples(200 * MS, 64)
    assert len(out) == 4 and {g for g, *_ in out} == {1} and s.counts["generations"] == 0


# --- generations ---------------------------------------------------------------------------------------------------
def test_a_device_restart_stops_the_source():
    """Codex 7b round 4 P1-1: a new device clock -- whatever comes after is of unknown provenance, and 7b never
    reopens the device: a new generation and nothing more."""
    s, _ = src()
    feed(s, 100, 5_000_000, 3)
    feed(s, 115, 0, 6)  # the device time back 5 s: a restart
    out = s.samples(200 * MS, 64)
    assert [g for g, *_ in out] == [1, 1, 1] and s.stopped == "device_restart" and s.generation() == 2
    assert s.counts["stopped"] == 6


def held(s, host0_ms, dev0_us, hold_ms, *, then=40):
    """This program held up for ``hold_ms``: what was taken meanwhile is all received at its end, then in time again."""
    n = hold_ms // 5
    for k in range(n):
        s.push((host0_ms + hold_ms) * MS + k * 10_000, "a", dev0_us + 5_000 * k, "hardware_clock", G)
    feed(s, host0_ms + hold_ms + 5, dev0_us + 5_000 * (n + 1), then)
    return n


def test_one_late_sample_is_dropped_alone_and_the_reading_goes_on():
    """The truck, 2026-12-28 20:47, 20:50 and 20:51: 116, 115 and 124 ms once, as a mission starts, and no baseline came
    until the program was started again."""
    s, _ = src()
    feed(s, 100, 0, 5)
    s.push((120 + 5 + 80) * MS, "a", 25_000, "hardware_clock", G)
    feed(s, 210, 110_000, 40)
    out = s.samples(5000 * MS, 1000)
    assert len(out) == 45 and {g for g, *_ in out} == {1}
    assert s.counts["bound_broken"] == 1 and not s.bound_broken and s.stopped is None
    d = s.delay_diag()
    assert (d["late_n"], d["apart"], d["mismatch_ns"]) == (1, False, None) and 79 * MS < d["late_max_ns"] <= 80 * MS


@pytest.mark.parametrize("hold_ms", [30, 90, 120, 300, 490, 1500])
def test_a_program_held_up_drops_its_late_samples_and_goes_on(hold_ms):
    s, _ = src()
    feed(s, 100, 0, 20)
    n = held(s, 200, 100_000, hold_ms)
    out = s.samples(5000 * MS, 1000)
    late = s.counts["bound_broken"]
    assert len(out) >= 20 + 40 - 4 and 0 < late < n and not s.bound_broken and s.stopped is None
    assert out[-1][2] == (200 + hold_ms + 5 * 40) * MS and s.delay_diag()["exceeded"] is not None


@pytest.mark.parametrize("late_ms, apart", [(300, False), (495, False), (505, True), (3000, True)])
def test_only_lateness_that_lasts_is_the_clocks_apart_and_it_ends_by_itself(late_ms, apart):
    """Each sample 60 ms late, for ``late_ms``: longer than ``LATE_LASTS_S`` the clocks are apart. Nothing late is given; the
    first sample in time again is, joined to nothing before it once the clocks were apart."""
    s, _ = src()
    feed(s, 100, 0, 20)
    n, before = late_ms // 5 + 1, s.samples(200 * MS, 64)
    for k in range(n):
        feed(s, 260 + 5 * k, 100_000 + 5_000 * k, 1)
        before += s.samples((260 + 5 * k) * MS, 64)
    assert len(before) == 20 and s.counts["bound_broken"] == n and s.bound_broken is apart and s.stopped is None
    assert s.delay_diag()["exceeded"] is (True if apart else s.delay_diag()["exceeded"]) and s.generation() == 1 + apart
    feed(s, 270 + late_ms, 100_000 + 5_000 * (n + 13), 20)
    out = s.samples(9000 * MS, 1000)
    assert len(out) == 20 and {g for g, *_ in out} == {1 + apart} and not s.bound_broken


def test_a_first_sample_received_late_is_left_behind_by_the_next_in_time():
    s, _ = src()
    s.push(200 * MS, "a", 0, "hardware_clock", G)  # taken at 100
    feed(s, 205, 105_000, 20)
    out = s.samples(500 * MS, 64)
    assert [g for g, *_ in out] == [1] + [2] * 20 and s.generation_why == "late_before" and s.stopped is None


def test_the_mismatch_threshold_is_the_bound_plus_1_ms_plus_100_ppm():
    """5 ms of device time apart: 20 + 1 ms + 0.5 µs of drift allowed."""
    for extra_ns, broken in ((0, False), (400, False), (1_000, True)):
        s, _ = src()
        s.push(100 * MS, "a", 0, "hardware_clock", G)
        s.push(105 * MS + 21 * MS + extra_ns, "a", 5_000, "hardware_clock", G)
        s.samples(500 * MS, 64)
        assert s.counts["bound_broken"] == broken, extra_ns


def test_jitter_within_the_bound_is_no_generation():
    s, _ = src()
    feed(s, 100, 0, 2)
    s.push((105 + 5 + 19) * MS, "a", 10_000, "hardware_clock", G)  # late by 19 ms, within 20
    s.push((105 + 5 + 19 + 1) * MS, "a", 15_000, "hardware_clock", G)  # a burst: 1 ms after it
    assert {g for g, *_ in s.samples(500 * MS, 64)} == {1}


def test_a_receive_gap_seen_with_no_sample_opens_a_generation_once():
    """design 5: the restart reaches the loop with no new sample; the sample that ends the gap opens none again."""
    s, clock = src()
    feed(s, 100, 0, 3)
    s.samples(110 * MS, 64)
    clock.ns = 110 * MS + 100 * MS
    assert s.generation() == 1  # 100 ms: not over the limit
    clock.ns += 1
    assert s.generation() == 2 and s.generation_why == "receive_gap"
    clock.ns += 50 * MS
    assert s.generation() == 2
    feed(s, 300, 200_000, 2)
    assert [g for g, *_ in s.samples(400 * MS, 64)] == [2, 2] and s.generation() == 2


def test_a_receive_gap_seen_only_when_the_next_sample_is_read_opens_a_generation():
    s, _ = src()
    feed(s, 100, 0, 2)
    feed(s, 300, 200_000, 2)
    assert [g for g, *_ in s.samples(400 * MS, 64)] == [1, 1, 2, 2]


def test_a_queue_overflow_is_a_new_generation_and_the_reading_goes_on():
    """A loop that stood for as long as the queue holds (2 s): the oldest are dropped, what is left is of a new generation, and
    a frame sent twice around the hole is still seen by the clock's own last time."""
    s, _ = src(replace(MEASURED, queue_max=4))
    feed(s, 100, 0, 3)
    assert len(s.samples(110 * MS, 64)) == 3
    feed(s, 115, 15_000, 8)
    out = s.samples(400 * MS, 64)
    assert s.counts["overflow"] == 4 and s.stopped is None and s.generation_why == "overflow"
    assert [(g, hi) for g, _, hi, _ in out] == [(s.gen, 150 * MS)]  # the ones that may be of before the hole left out
    s.push(151 * MS, "a", 50_000, "hardware_clock", G)
    assert s.samples(200 * MS, 64) == [] and s.counts["dup"] == 1


def test_a_merged_boundary_records_the_loss_at_its_own_time():
    """Round 5 P3: the 100 ms sample pushed out, then lost at 107 ms -- one boundary, recorded at 107 ms."""
    s, clock = src(replace(MEASURED, queue_max=1), record=True)
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(105 * MS, "a", 5_000, "hardware_clock", G)
    clock.ns = 107 * MS
    s.lost("unplug")
    s.samples(200 * MS, 64)
    s.generation()
    gens = [(r["why"], r["host_ns"]) for r in s.drain_rows() if r["t"] == "imu_gen"]
    assert gens[0] in (("overflow", 100 * MS),) and ("lost:unplug", 107 * MS) in gens


def test_a_gap_after_the_last_sample_replays_from_the_last_generation_call():
    """Round 5 P2: last receipt 100 ms, a generation() call at 201 ms, no sample after: the record's gap replays."""
    s, clock = src(record=True)
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.samples(100 * MS, 64)
    clock.ns = 201 * MS
    assert s.generation() == 2
    rows = s.drain_rows() + [{"t": "end", "imu": {"last_generation_ns": s.last_generation_ns}}]
    again = replay(MEASURED, rows)
    assert again.gen == 2 and [r for r in again.drain_rows()] == rows[:-1]


def test_a_reported_loss_opens_a_generation_on_the_next_read():
    s, _ = src()
    feed(s, 100, 0, 2)
    s.samples(200 * MS, 64)
    s.lost("device_removed")
    assert s.generation() == 2 and s.generation_why == "lost:device_removed"


# --- with the watch ------------------------------------------------------------------------------------------------
def _watch_on(bound_s, gap_max_s=0.05):
    s, clock = src(replace(MEASURED, delay_bound_s=bound_s))
    w = ImuWatch(replace(load_imu_config(SAFETY), gap_max_s=gap_max_s, level_ref=(0.0, 0.0, 1.0)))
    feed(s, 1000, 0, 20)
    clock.ns = 1095 * MS
    for item in s.samples(clock.ns, 64):
        w.add_interval(*item, clock.ns)
    w.note_generation(s.generation())
    base, why = w.baseline(900 * MS)
    if why is not None:
        return why
    w.arm(base)
    w.settled(1095 * MS)
    feed(s, 1100, 100_000, 20)
    trips = []
    for k in range(20):
        clock.ns = (1100 + 5 * k) * MS
        for item in s.samples(clock.ns, 64):
            w.add_interval(*item, clock.ns)
        w.note_generation(s.generation())
        trips.append(w.judge(clock.ns))
    return trips


def test_an_armed_watch_holds_on_a_source_whose_bound_fits():
    assert set(_watch_on(0.045)) == {None}


def test_a_bound_that_does_not_fit_leaves_no_baseline_to_arm_on():
    assert _watch_on(0.046) == "imu_no_baseline"


# --- records -------------------------------------------------------------------------------------------------------
def _stream():
    s, _ = src(record=True)
    feed(s, 100, WRAP_US - 10_000, 4)  # across a wrap
    s.push(121 * MS, "a", 5_000, "hardware_clock", G)  # dup of the last
    s.push(122 * MS, "a", 1_000, "hardware_clock", G)  # 4 ms back: late
    s.push(123 * MS, "a", None, "hardware_clock", G)
    feed(s, 142, 10_000, 2)  # device 5 ms on, host 27 ms: received late
    feed(s, 150, WRAP_US - 100_000, 2)  # then a restart: given nothing either
    s.samples(1_000 * MS, 64)
    return s.drain_rows()


def test_every_accel_sample_is_a_row_with_its_verdict_and_interval():
    rows = _stream()
    imu = [r for r in rows if r["t"] == "imu"]
    assert [r["verdict"] for r in imu] == ["ok"] * 4 + ["dup", "late", "missing_dev"] + ["bound_broken"] * 2 + ["stopped"] * 2
    assert [r["why"] for r in rows if r["t"] == "imu_gen"] == ["device_restart"]
    assert all((r["lo"], r["hi"]) == (r["host_ns"] - 20 * MS, r["host_ns"]) for r in imu if r["verdict"] == "ok")


def test_a_records_raw_fields_replay_to_the_same_rows(tmp_path):
    rows = _stream()
    path = tmp_path / "observe.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    back = [json.loads(line) for line in path.read_text().splitlines()]
    again = replay(MEASURED, back).drain_rows()
    assert [r for r in again if r["t"] == "imu"] == [r for r in rows if r["t"] == "imu"]
    assert [r["why"] for r in again if r["t"] == "imu_gen"] == ["device_restart"]


def test_an_imu_record_file_replays_its_accel_rows():
    """``tools/imu_record.py`` rows (``s`` names the stream, gyro interleaved)."""
    rows = [{"t": "header", "schema": "imu_record/1"}]
    for k in range(6):
        rows.append({"t": "imu", "s": "g", "dev_us": 2500 * k, "ts_ms": 0.0, "dom": "hardware_clock",
                     "host_ns": (100 + 2.5 * k) * MS, "x": 0.0, "y": 0.0, "z": 0.0})
        if k % 2 == 0:
            rows.append({"t": "imu", "s": "a", "dev_us": 2500 * k, "ts_ms": 0.0, "dom": "hardware_clock",
                         "host_ns": int((100 + 2.5 * k) * MS) + 1, "x": 0.0, "y": -9.81, "z": 0.0})
    s = replay(MEASURED, rows)
    out = [r for r in s.drain_rows() if r["t"] == "imu"]
    assert len(out) == 3 and all(r["verdict"] == "ok" for r in out) and s.counts["gyro"] == 6


# --- Codex 7b round 1 ------------------------------------------------------------------------------------------------
def test_a_loss_is_a_boundary_after_the_samples_already_received():
    """P1-2: ten samples queued, then the device lost: they keep generation 1; the loss opens 2 with its time."""
    s, clock = src(record=True)
    feed(s, 100, 0, 10)
    clock.ns = 160 * MS
    s.lost("unplug")
    out = s.samples(200 * MS, 64)
    assert [g for g, *_ in out] == [1] * 10 and s.generation() == 2
    gens = [r for r in s.drain_rows() if r["t"] == "imu_gen"]
    assert [(r["why"], r["host_ns"]) for r in gens] == [("lost:unplug", 160 * MS)]


def test_a_loss_with_no_sample_waiting_reaches_generation_at_once():
    s, clock = src()
    feed(s, 100, 0, 2)
    s.samples(200 * MS, 64)
    clock.ns = 110 * MS
    s.lost("unplug")
    assert s.generation() == 2


def test_an_overflow_hole_is_seen_even_when_no_sample_after_it_is_due_yet():
    """P1-2: queue_max 1 -- the 104 ms sample pushed out by the 106 ms one; a read up to 105 ms sees the hole."""
    s, clock = src(replace(MEASURED, queue_max=1))
    s.push(104 * MS, "a", 0, "hardware_clock", G)
    s.push(106 * MS, "a", 2_000, "hardware_clock", G)
    assert s.samples(105 * MS, 64) == [] and s.generation_why == "overflow"
    clock.ns = 105 * MS
    assert s.generation() == 2


def test_a_receive_gap_already_in_the_receipts_is_one_boundary():
    """The gap from 100 to 300 ms is known when the 300 ms sample is received: a quiet tick at 250 ms already counts
    it, and the read and later ticks open no other."""
    s, clock = src()
    feed(s, 100, 0, 1)
    s.samples(100 * MS, 64)
    s.push(300 * MS, "a", 200_000, "hardware_clock", G)
    clock.ns = 250 * MS
    assert s.generation() == 2
    assert [g for g, *_ in s.samples(400 * MS, 64)] == [2]
    clock.ns = 320 * MS
    assert s.generation() == 2 and s.counts["generations"] == 1


def test_a_read_takes_at_most_limit_raw_samples_whatever_their_verdict():
    """P2: 400 samples without a device time ahead of a good one: each read takes `limit` and says it was capped."""
    s, _ = src()
    for k in range(399):  # under queue_max: no overflow boundary
        s.push((100 + k) * MS // 10, "a", None, "hardware_clock", G)
    s.push(200 * MS, "a", 5_000, "hardware_clock", G)
    assert s.samples(300 * MS, 1) == [] and s.last_read_capped
    assert s.counts["missing_dev"] == 1
    assert len(s.samples(300 * MS, 1000)) == 1 and not s.last_read_capped


def test_a_receipt_going_back_is_never_given():
    """P2: (100 ms, dev 0) then (99 ms, dev 30 ms) -- the second is not newer, whatever the device time."""
    s, _ = src()
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(99 * MS, "a", 30_000, "hardware_clock", G)
    assert [hi for _, _, hi, _ in s.samples(200 * MS, 64)] == [100 * MS] and s.counts["not_newer"] == 1


def test_without_metadata_the_device_clock_timestamp_is_the_device_time():
    """The Jetson's RSUSB build gave no frame metadata: get_timestamp() in the device clock domain stands in."""
    s, _ = src()
    for k in range(3):
        s.push((100 + 5 * k) * MS, "a", None, "hardware_clock", G, ts_ms=401491.329 + 5 * k)
    s.push(116 * MS, "a", None, "system_time", G, ts_ms=1.0)  # not the device clock: no device time
    assert len(s.samples(200 * MS, 64)) == 3
    assert s.counts["dev_from_ts"] == 3 and s.counts["missing_dev"] == 1


JETSON = Path(__file__).resolve().parents[3] / "docs/validation/assets/hw-day-2026-11-17/jetson" \
    / "imu_2026-11-17_jetson.jsonl.xz"


def test_the_jetson_record_of_2026_11_17_replays():
    """The real imu_record/1 file (120 s, every dev_us null): every accel sample is taken on its device-clock
    timestamp under the provisional 30 ms bound, one generation; under 10 ms some come late."""
    import lzma

    with lzma.open(JETSON, "rt") as f:
        rows = [json.loads(line) for line in f]
    s = replay(CFG, rows)
    assert s.counts["accepted"] == s.counts["dev_from_ts"] == 24060 and s.gen == 1
    assert s.counts["gyro"] == 48071
    s10 = replay(replace(CFG, provisional_delay_bound_s=0.01), rows)
    assert s10.delay_diag()["late_n"] > 0 and s10.stopped is None


def _ok_gaps(rows, limit_ns=50 * MS):
    ok = [r for r in rows if r["t"] == "imu" and r["verdict"] == "ok"]
    return sum(1 for x, y in zip(ok, ok[1:], strict=False) if y["hi"] - x["lo"] > limit_ns)


def test_the_jetson_record_counts_its_watch_gaps_per_bound():
    """Codex 7b round 2 P2: next hi - previous lo over 50 ms -- 7 times under 30 ms, none under 20 ms."""
    import lzma

    with lzma.open(JETSON, "rt") as f:
        rows = [json.loads(line) for line in f]
    assert _ok_gaps(replay(CFG, rows).drain_rows()) == 7
    s20 = replay(replace(CFG, provisional_delay_bound_s=0.02), rows)
    assert s20.counts["accepted"] == 24060 and _ok_gaps(s20.drain_rows()) == 0


# --- Codex 7b round 2 ------------------------------------------------------------------------------------------------
def test_a_loss_behind_a_waiting_sample_is_in_the_generation_at_once():
    """P1-1: after a read, one old sample is received and then the device is lost: generation() says 2 now (the
    send gate holds), and the old sample still comes as generation 1."""
    s, clock = src()
    feed(s, 100, 0, 2)
    s.samples(105 * MS, 64)
    s.push(105 * MS + 1, "a", 5_001, "hardware_clock", G)
    clock.ns = 105 * MS + 2
    s.lost("unplug")
    assert s.generation() == 2
    assert [g for g, *_ in s.samples(200 * MS, 64)] == [1] and s.gen == 2


def test_a_loss_stops_the_source_after_the_samples_before_it():
    """P1-2, round 4 P1-1: lost at 101 ms -- the samples received after it are not given, old device or new."""
    s, clock = src()
    feed(s, 80, 0, 5)
    s.samples(100 * MS, 64)
    clock.ns = 101 * MS
    s.lost("unplug")
    s.push(105 * MS, "a", 32_000, "hardware_clock", G)  # the old device's frame
    s.push(125 * MS, "a", 32_000, "hardware_clock", G)  # the same frame again
    feed(s, 145, 40_000, 4)  # a restarted device
    assert s.samples(300 * MS, 64) == [] and s.stopped == "lost:unplug" and s.counts["stopped"] == 6


def test_the_callback_reads_its_time_under_the_queue_lock():
    """P1-2: the receipt time is taken where the sample is queued -- a time read before a boundary is never placed
    after it."""
    s, clock = src()
    seen = []

    def now():
        seen.append(s._lock.locked())  # noqa: SLF001
        return 50 * MS

    s._now = now  # noqa: SLF001
    s.on_sample("a", 0, 0.0, "hardware_clock", G)
    assert seen == [True]


def test_a_delay_building_up_over_several_samples_breaks_the_bound():
    """P1-3: each step 5 ms on the device, 15 ms on the host -- no neighbouring pair is over 21 ms, but the third
    sample is 30 ms later than the first allows."""
    s, _ = src()
    for k in range(5):
        s.push((1000 + 15 * k) * MS, "a", 5_000 * k, "hardware_clock", G)
    out = s.samples(2000 * MS, 64)
    assert len(out) == 3 and s.counts["bound_broken"] == 2  # 0, 10, 20 ms behind: from the 30 ms one on they are late


def test_a_delay_behind_a_receive_gap_is_still_caught():
    """P1-3: the first sample after a 125 ms receipt gap is 5 ms on in device time: 120 ms of delay."""
    s, _ = src()
    s.push(1000 * MS, "a", 0, "hardware_clock", G)
    s.push(1125 * MS, "a", 5_000, "hardware_clock", G)
    s.samples(2000 * MS, 64)
    assert s.counts["bound_broken"] == 1 and s.counts["accepted"] == 1


def test_a_device_clock_timestamp_jumping_a_whole_turn_is_no_step():
    """P1-4: get_timestamp() 1000 ms -> 4295972.296 ms (a 32-bit turn on) in 5 ms of host time is joined to
    nothing before it; a turn back is a restart; a counter folded at 32 bits steps across."""
    s, _ = src()
    s.push(100 * MS, "a", None, "hardware_clock", G, ts_ms=1000.0)
    s.push(105 * MS, "a", None, "hardware_clock", G, ts_ms=1000.0 + 4294967.296)
    assert [g for g, *_ in s.samples(200 * MS, 64)] == [1, 2] and s.generation_why == "late_before"
    s, _ = src()
    s.push(100 * MS, "a", None, "hardware_clock", G, ts_ms=4294967.296 + 1000.0)
    s.push(105 * MS, "a", None, "hardware_clock", G, ts_ms=1005.0)
    s.samples(200 * MS, 64)
    assert s.generation_why == "device_restart" and not s.bound_broken
    s, _ = src()
    s.push(100 * MS, "a", None, "hardware_clock", G, ts_ms=4294964.796)
    s.push(105 * MS, "a", None, "hardware_clock", G, ts_ms=2.5)
    assert len(s.samples(200 * MS, 64)) == 2 and s.gen == 1


def test_a_loss_reported_many_times_is_one_boundary_and_a_read_takes_at_most_limit_items():
    s, clock = src()
    for _ in range(2048):
        s.lost("unplug")
    assert s.counts["lost"] == 2048 and s.generation() == 2
    s, clock = src()
    feed(s, 100, 0, 3)
    clock.ns = 116 * MS
    s.lost("unplug")
    feed(s, 140, 500_000, 3)
    s.samples(200 * MS, 2)
    assert s.last_read_capped and s.gen == 1


# --- Codex 7b round 3 ------------------------------------------------------------------------------------------------
def _gap_stream(s, clock, *, ask_midway):
    feed(s, 100, 0, 1)
    s.samples(100 * MS, 64)
    if ask_midway:
        clock.ns = 201 * MS
        s.generation()
    feed(s, 205, 105_000, 10)
    return [hi // MS for _, _, hi, _ in s.samples(400 * MS, 64)]


def test_a_receive_gap_has_the_same_boundary_whoever_sees_it():
    """P1-1: last receipt 100 ms, the gap is one at 200 ms -- asked on a quiet tick at 201 ms or seen by the next
    sample at 205 ms, the new generation counts from lo >= 200 ms."""
    a = _gap_stream(*src(), ask_midway=True)
    b = _gap_stream(*src(), ask_midway=False)
    assert a == b == [220, 225, 230, 235, 240, 245, 250]


def test_a_frame_dropped_at_a_boundary_and_sent_again_is_a_duplicate():
    """Round 4 P1-1 on a continuing clock: the frame after a receive gap may predate it; its second copy is the same
    frame, not a new sample."""
    s, _ = src()
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(205 * MS, "a", 105_000, "hardware_clock", G)
    s.push(225 * MS, "a", 105_000, "hardware_clock", G)
    s.samples(300 * MS, 64)
    assert s.counts["before_boundary"] == 1 and s.counts["dup"] == 1 and s.counts["accepted"] == 1


def test_a_late_sample_after_a_fold_is_a_small_step_back():
    """P2: folded ts_ms 4294964.796 -> 2.5 -> 4294964.796 (5 ms late) -> 7.5."""
    s, _ = src()
    for k, ts in enumerate((4294964.796, 2.5, 4294964.796, 7.5)):
        s.push((100 + 5 * k) * MS, "a", None, "hardware_clock", G, ts_ms=ts)
    out = s.samples(200 * MS, 64)
    assert len(out) == 3 and s.counts["late"] == 1 and not s.bound_broken


def test_the_bound_verdict_does_not_depend_on_the_hosts_uptime():
    """P2: 5 ms of device time apart, 21 ms + 500 ns allowed -- 500 ns more is fine, 501 ns breaks, from 0 or 2**53."""
    for base in (0, 1 << 53):
        for extra, broken in ((21_000_500, False), (21_000_501, True)):
            s, _ = src()
            s.push(base + 100 * MS, "a", 0, "hardware_clock", G)
            s.push(base + 105 * MS + extra, "a", 5_000, "hardware_clock", G)
            s.samples(base + 500 * MS, 64)
            assert s.counts["bound_broken"] == broken, (base, extra)


def test_boundaries_next_to_each_other_are_one_so_the_callback_work_stays_bounded():
    """P2: queue_max 1, push and lost alternating -- at most one boundary next to the one sample, one short reason
    (round 4 P2: the reason does not grow either)."""
    s, clock = src(replace(MEASURED, queue_max=1))
    for k in range(4096):
        clock.ns = (100 + k) * MS
        s.push((100 + k) * MS, "a", 1000 * k, "hardware_clock", G)
        s.lost("unplug")
    marks = [e for e in s._queue if e[0] == "m"]  # noqa: SLF001
    assert len(marks) <= 2 and s._nq == 1 and all(len(e[2]) < 32 for e in marks)  # noqa: SLF001


def test_a_loss_reported_again_before_any_sample_is_the_same_loss():
    """P3: lost(); generation() three times with no sample in between -- one new generation."""
    s, _ = src()
    for _ in range(3):
        s.lost("unplug")
        s.generation()
    assert s.gen == 2 and s.counts["lost"] == 3


# --- Codex 7b round 4 ------------------------------------------------------------------------------------------------
def test_a_sample_not_counted_after_a_boundary_still_counts_for_the_bound():
    """P1-2: (100, 0) -> (205, 85) -> (225, 140) ms receipt/device: the last two differ by 35 ms of delay -- seen
    even though the 205 ms one is not counted after the receive gap: the last is joined to nothing before it."""
    s, _ = src()
    for host, dev in ((100, 0), (205, 85), (225, 140)):
        s.push(host * MS, "a", dev * 1000, "hardware_clock", G)
    out = s.samples(300 * MS, 64)
    assert len(out) == 2 and s.generation_why == "late_before" and out[1][0] == s.gen == 3


def test_a_time_source_switching_stops_the_source_at_the_first_switch():
    """P1-1: metadata and ts_ms alternating every 5 ms."""
    s, _ = src()
    for k in range(6):
        if k % 2 == 0:
            s.push((100 + 5 * k) * MS, "a", 5_000 * k, "hardware_clock", G)
        else:
            s.push((100 + 5 * k) * MS, "a", None, "hardware_clock", G, ts_ms=5.0 * k)
    out = s.samples(300 * MS, 64)
    assert len(out) == 1 and s.stopped == "device_time_source"


def test_a_whole_turn_jump_after_a_fold_is_still_caught():
    """P1-3: 4294964.796 -> 2.5 -> 4294974.796 (outside 32 bits: a turn + 5 ms on) -> 12.5 ms."""
    s, _ = src()
    for k, ts in enumerate((4294964.796, 2.5, 4294974.796, 12.5)):
        s.push((100 + 5 * k) * MS, "a", None, "hardware_clock", G, ts_ms=ts)
    out = s.samples(200 * MS, 64)
    assert [g for g, *_ in out] == [1, 1, 2] and s.stopped == "device_restart"


def test_a_receive_gap_is_decided_from_one_receipt_history():
    """P2: a receipt going back (95 after 100 ms) leaves the history at 100: 350 ms later the gap is seen. A run of
    receipts every 5 ms that overflows a one-sample queue is holes, not a receive gap."""
    s, clock = src()
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(95 * MS, "a", 30_000, "hardware_clock", G)
    s.samples(100 * MS, 64)
    clock.ns = 350 * MS
    assert s.generation() == 2 and s.generation_why == "receive_gap"
    s, clock = src(replace(MEASURED, queue_max=1), record=True)
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.samples(100 * MS, 64)
    for k in range(1, 22):
        s.push((100 + 5 * k) * MS, "a", 5_000 * k, "hardware_clock", G)
    s.samples(300 * MS, 64)
    assert "receive_gap" not in [r["why"] for r in s.drain_rows() if r["t"] == "imu_gen"]


def test_generation_numbers_never_go_back_when_boundaries_merge():
    """P3: three boundaries waiting between samples, then an overflow merges them: the number stays."""
    s, clock = src(replace(MEASURED, queue_max=3))
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.push(300 * MS, "a", 200_000, "hardware_clock", G)  # a receive gap before it
    s.push(500 * MS, "a", 400_000, "hardware_clock", G)  # and another
    clock.ns = 500 * MS
    first = s.generation()
    s.push(505 * MS, "a", 405_000, "hardware_clock", G)  # overflows: the head merges
    s.push(510 * MS, "a", 410_000, "hardware_clock", G)
    assert s.generation() >= first


# --- Codex 7b round 6 ------------------------------------------------------------------------------------------------
def test_a_loss_merged_into_a_later_overflow_keeps_its_reason():
    """P2: queue_max 1 -- lost at 107 ms, then 120 and 135 ms push the queue over: the loss came first."""
    s, clock = src(replace(MEASURED, queue_max=1), record=True)
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.samples(100 * MS, 64)
    clock.ns = 107 * MS
    s.lost("unplug")
    s.push(120 * MS, "a", 20_000, "hardware_clock", G)
    s.push(135 * MS, "a", 35_000, "hardware_clock", G)  # pushes 120 out: the hole merges with the loss
    s.samples(200 * MS, 64)
    assert s.stopped == "lost:unplug"
    assert ("lost:unplug", 107 * MS) in [(r["why"], r["host_ns"]) for r in s.drain_rows() if r["t"] == "imu_gen"]


def test_a_quiet_tick_gap_replays_in_its_place_before_a_later_row():
    """P2: received at 100 ms, a generation() at 201 ms, then a receipt going back (95 ms): the gap row comes
    first, in the record and in its replay."""
    s, clock = src(record=True)
    s.push(100 * MS, "a", 0, "hardware_clock", G)
    s.samples(100 * MS, 64)
    clock.ns = 201 * MS
    s.generation()
    s.push(95 * MS, "a", 5_000, "hardware_clock", G)
    s.samples(300 * MS, 64)
    rows = s.drain_rows() + [{"t": "end", "imu": {"last_generation_ns": s.last_generation_ns}}]
    assert replay(MEASURED, rows).drain_rows() == rows[:-1]
