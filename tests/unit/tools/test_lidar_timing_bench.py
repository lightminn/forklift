"""7a-3 hardware day (docs/plans/2026-12-07-7a3-bench-day.md): tools/lidar_timing_bench.py on synthetic captures --
a receive record with a known jitter, a wall seen by a truck turned by hand with a known stamp delay, and the write
into a copy of lidar.yaml. No real A2M12 record exists yet; the frames are made by the adapter's own frame maker."""

from __future__ import annotations

import base64
import json
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "sensors"))

import lidar_timing_bench as tb  # noqa: E402
from test_scan_feed import OFF  # noqa: E402
from test_sdk_first_sample import LAUNCH, RUN, _adapter, info, v2_id  # noqa: E402

from forklift_core.sensors import lidar_cfg as lc  # noqa: E402

STANDARD = {"ans_type": 0x81, "sample_period_us": 252.0, "baudrate": 256000}  # lidar.yaml scan_modes.Standard
DOC = "docs/plans/2026-12-07-7a3-bench-day.md"


# ------------------------------------------------------------------------------------------------- receive record
def rx_log(path, *, n=6000, period_us=252, read_us=4000, jitter_us=300, end=True, overflow=0, seed=1):
    """Units every ``period_us``, read in chunks every ``read_us`` with a random extra delay up to ``jitter_us``."""
    rng = np.random.default_rng(seed)
    t0 = 1_000_000
    done = t0 + np.arange(n) * period_us
    reads = (np.floor(done / read_us) + 1) * read_us
    lines, rx_of = [], {}
    for k, r in enumerate(np.unique(reads)):
        rx_of[int(r)] = k
        lines.append(f"R {k} {int(r + rng.uniform(0, jitter_us))} 512 {int(r) + 50}")
    for seq in range(n):
        lines.append(f"C {rx_of[int(reads[seq])]} {seq} 129 1")
    if overflow:
        lines.append(f"D {overflow}")
    if end:
        lines.append("E 0 0")
    path.write_text("\n".join(lines) + "\n")
    return path


def test_rx_finds_the_unit_period_and_the_jitter(tmp_path):
    out = tb.rx_summary(rx_log(tmp_path / f"sdk_rx_{RUN}.log"))
    assert out["verdict"] == "ok", out["why"]
    assert out["run"] == RUN
    assert out["unit_period_ms"] == pytest.approx(0.252, abs=1e-3)
    # read every 4 ms plus up to 0.3 ms: about +-2.15 ms around the line
    assert 1.8 < out["jitter_ms"] < 2.6
    assert out["queue_full_lines"] == 0 and out["inexact_units"] == 0


@pytest.mark.parametrize("kw, why", [({"overflow": 3}, "queue_full_lines:3"), ({"end": False}, "no_end_line"),
                                     ({"n": 400}, "too_few_units:400")])
def test_rx_refuses_an_incomplete_record(tmp_path, kw, why):
    out = tb.rx_summary(rx_log(tmp_path / "sdk_rx_x.log", **kw))
    assert out["verdict"] == "refused" and why in out["why"]


def test_rx_splits_runs_at_a_lost_unit_and_a_pause(tmp_path):
    p = rx_log(tmp_path / "sdk_rx_x.log", n=3000)
    lines = p.read_text().splitlines()
    # a unit lost to its checksum (seq 1000 missing): two runs, each fitted alone
    lines = [ln for ln in lines if not (ln.startswith("C ") and ln.split()[2] == "1000")]
    p.write_text("\n".join(lines) + "\n")
    out = tb.rx_summary(p)
    assert out["runs"] == 2 and out["verdict"] == "ok"
    assert out["jitter_ms"] < 2.6


# ---------------------------------------------------------------------------------------------- wall and gyro
def yaw_profile(t):
    """Still 12 s, then three times: left 30 deg in 3 s, hold 4 s, back in 3 s, hold 4 s; then still."""
    t = np.asarray(t, dtype=float)
    y = np.zeros_like(t)
    amp = math.radians(30.0)
    for c in range(3):
        s = 12.0 + 14.0 * c
        up = (t >= s) & (t < s + 3)
        y[up] = amp * 0.5 * (1 - np.cos(np.pi * (t[up] - s) / 3))
        hold = (t >= s + 3) & (t < s + 7)
        y[hold] = amp
        down = (t >= s + 7) & (t < s + 10)
        y[down] = amp * 0.5 * (1 + np.cos(np.pi * (t[down] - s - 7) / 3))
    return y


DURATION_S = 66.0
T0_NS = 50_000_000_000


WALL_DIR = math.radians(60.0)  # the wall's normal, left of ahead: a third of a turn from the scan's middle


def wall_ranges(angles, yaw):
    """A wall 2 m away along ``WALL_DIR`` (world), 3 m to either side; the sensor at the origin turned by ``yaw``."""
    a = angles + yaw - WALL_DIR
    with np.errstate(divide="ignore", invalid="ignore"):
        r = 2.0 / np.cos(a)
        y = r * np.sin(a)
    ok = (np.cos(a) > 0.2) & (np.abs(y) <= 3.0) & (r < 8.0)
    return np.where(ok, r, np.inf)


def scan_record(path, *, delay_ms, n=180, period_s=0.1, span_s=0.1 - 252e-6, end_ms=None, facts=None, noise=0.005,
                seed=2, drift_ms=0.0):
    """``scans.scan.jsonl`` as scan_check --record writes it: v2 frames whose first stamp is ``delay_ms`` late and whose
    last stamp is ``end_ms`` late (default the same). The SDK buffers tile the rotation (span = period - one sample).
    Beam j's true time follows the node's reverse order (the last beam is the first sample). ``drift_ms``: both stamps
    grow later by this much over the capture."""
    end_ms = delay_ms if end_ms is None else end_ms
    ra = _adapter()
    rng = np.random.default_rng(seed)
    st = ra.SdkStream(RUN, facts or LAUNCH)
    assert st.on_info(info(**STANDARD)) is None
    angles = -math.pi + 2 * math.pi / n * np.arange(n)
    rows = []
    k = 0
    t = 0.5
    while t + span_s < DURATION_S - 0.5:
        frac = (np.arange(n) / (n - 1))[::-1]
        bt = t + span_s * frac  # true times
        r = wall_ranges(angles, yaw_profile(bt)) + rng.normal(0, noise, n)
        first = T0_NS + int(round((t + (delay_ms + drift_ms * t / DURATION_S) / 1000) * 1e9))
        stamped = span_s + (end_ms - delay_ms) / 1000
        span32 = float(np.float32(stamped))
        recv = first + int(stamped * 1e9) + 15_000_000
        msg = SimpleNamespace(ranges=list(np.float32(r)), intensities=[], angle_min=-math.pi,
                              angle_increment=2 * math.pi / n, time_increment=float(np.float32(stamped / (n - 1))),
                              scan_time=span32, range_min=0.05, range_max=12.0,
                              header=SimpleNamespace(stamp=SimpleNamespace(sec=first // 10**9, nanosec=first % 10**9),
                                                     frame_id=v2_id()))
        out, why = st.on_scan(first, span32, recv, OFF, frame_id=msg.header.frame_id)
        assert why is None
        data = ra.make_frame(msg, scan_id=k, recv_mono_ns=recv, sys_minus_mono_ns=OFF, gen=out["gen"],
                             stamp_kind=out["stamp_kind"], sdk=out["sdk"])
        rows.append(json.dumps({"host_recv_ns": recv, "frame": base64.b64encode(data).decode(), "verdict": None}))
        k += 1
        t += period_s
    path.write_text("\n".join(rows) + "\n")
    return path


def imu_record(path, *, fixed_ms=1.0, jitter_ms=0.5, hz=200, bias=0.003, noise=0.002, seed=3):
    """``imu_record/1`` gyro rows: device time = true time + an offset, host time = true time + ``fixed_ms`` + a random
    callback delay. Turning left (positive yaw) is negative about the D435i's y axis (down)."""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, DURATION_S, 1.0 / hz)
    dt = 1e-4
    rate = (yaw_profile(t + dt) - yaw_profile(t - dt)) / (2 * dt)
    rows = [json.dumps({"t": "header", "schema": "imu_record/1", "host_clock": "monotonic"})]
    for ti, w in zip(t, rate, strict=True):
        host = T0_NS + int(round((ti + fixed_ms / 1000 + rng.exponential(jitter_ms / 1000)) * 1e9))
        dev = (int(round(ti * 1e6)) + 4_250_000_000) % (1 << 32)  # wraps once inside the record
        rows.append(json.dumps({"t": "imu", "s": "g", "dev_us": dev, "ts_ms": dev / 1000.0, "dom": "hardware_clock",
                                "host_ns": host, "x": float(rng.normal(0, noise)),
                                "y": float(-w + bias + rng.normal(0, noise)), "z": float(rng.normal(0, noise))}))
    path.write_text("\n".join(rows) + "\n")
    return path


@pytest.fixture(scope="module")
def capture(tmp_path_factory):
    d = tmp_path_factory.mktemp("cap")
    return {"scans": scan_record(d / "scans.scan.jsonl", delay_ms=6.0), "imu": imu_record(d / "imu.jsonl"),
            "rx": rx_log(d / f"sdk_rx_{RUN}.log"), "dir": d}


def test_shift_finds_the_stamp_delay_against_the_gyro(capture):
    out = tb.shift_summary(capture["scans"], capture["imu"])
    assert out["verdict"] == "ok", out["why"]
    # stamps 6 ms late, the gyro mapped through its fastest delivery (1 ms fixed delay): tau = 6 - 1 = 5 ms
    assert out["tau_ms"] == pytest.approx(5.0, abs=1.0)
    assert out["tau_3sigma_ms"] < 3.0
    assert out["wall_share"] > 0.95 and abs(out["gain"]) == pytest.approx(1.0, abs=0.05)
    assert out["still_s"] >= 10 and out["turn_pos_s"] >= 5 and out["turn_neg_s"] >= 5
    assert out["runs"] == [RUN] and out["imu_time_source"] == "dev_us"
    assert 0.3 < out["imu_host_lag_p99_5_ms"] < 4.0


def test_shift_with_the_wrong_beam_order_is_off_by_the_wall_phase(capture):
    """The wall sits a third of the span from the middle: the other beam order moves tau by about 33 ms."""
    out = tb.shift_summary(capture["scans"], capture["imu"], order="forward")
    assert abs(out["tau_ms"] - 5.0) > 10.0


def test_shift_refuses_a_capture_without_turns(tmp_path, monkeypatch):
    monkeypatch.setattr(tb, "MIN_TURN_S", 1000.0)
    scans = scan_record(tmp_path / "s.scan.jsonl", delay_ms=0.0)
    out = tb.shift_summary(scans, imu_record(tmp_path / "i.jsonl"))
    assert out["verdict"] == "refused" and any(w.startswith("turn_pos_s") for w in out["why"])


def test_propose_adds_the_terms_and_refuses_over_the_budget(capture, tmp_path):
    rx = tb.rx_summary(capture["rx"])
    sh = tb.shift_summary(capture["scans"], capture["imu"])
    p = tb.propose(rx, sh, latency_timer_ms=None, imu_fixed_ms=1.0)
    t = p["terms"]
    assert t["end_gap_ms"] < 0.1 and t["sdk_model_ms"] == pytest.approx(1.5 * 0.252 + 50 / 256, abs=1e-6)
    assert t["rx_jitter_ms"] == rx["resid_max_abs_ms"]
    assert p["bound_ms"] == pytest.approx(sum(t.values()), abs=0.01)
    assert p["verdict"] == "ok", p["why"]
    assert p["bound_ms"] < tb.BUDGET_MS
    doc = tb.basis_doc(p)
    assert "engineering estimate" in doc and "proposed bound" in doc
    over = tb.propose(rx, sh, latency_timer_ms=16.0, imu_fixed_ms=1.0)
    assert over["verdict"] == "refused" and over["why"][0].startswith("over_budget")
    other = tb.propose(dict(rx, run="ffffffffffffffff"), sh, latency_timer_ms=None, imu_fixed_ms=1.0)
    assert other["verdict"] == "refused" and other["why"][0].startswith("other_capture")
    unset = tb.propose(rx, sh, latency_timer_ms=None, imu_fixed_ms=None)
    assert unset["verdict"] == "refused" and unset["why"][0].startswith("imu_fixed_ms:not_given")
    ultra = tb.propose(rx, dict(sh, sdk_info={"ans_type": 0x84, "sample_period_us": 63.0, "baudrate": 256000}),
                       latency_timer_ms=None, imu_fixed_ms=1.0)
    assert ultra["verdict"] == "refused" and ultra["why"][0].startswith("sdk_model_unknown")


def test_the_ends_of_a_scan_are_carried_when_they_disagree(tmp_path, capture):
    """Codex r1 P1-2: first beam 14 ms late, last 2 ms early -- the wall's time sees only part of it; the end gap
    (first(k+1) - last(k)) shows the 16 ms and the bound carries it."""
    scans = scan_record(tmp_path / "e.scan.jsonl", delay_ms=14.0, end_ms=-2.0)
    sh = tb.shift_summary(scans, capture["imu"])
    assert sh["end_gap_max_abs_ms"] == pytest.approx(16.0, abs=0.5)
    p = tb.propose(tb.rx_summary(capture["rx"]), sh, latency_timer_ms=None, imu_fixed_ms=1.0)
    assert p["bound_ms"] > 14.0 and p["verdict"] == "refused"


def test_rx_takes_the_largest_residual_for_the_bound(tmp_path):
    """Codex r1 P1-3: one read 14 ms late among 60 000 units hides below p99.5 but not below the largest residual."""
    p = rx_log(tmp_path / "sdk_rx_x.log", n=60_000, jitter_us=0)
    lines = p.read_text().splitlines()
    k = next(i for i, ln in enumerate(lines) if ln.startswith("R 1000 "))
    f = lines[k].split()
    lines[k] = f"R 1000 {int(f[2]) + 14_000} {f[3]} {f[4]}"
    p.write_text("\n".join(lines) + "\n")
    out = tb.rx_summary(p)
    assert out["resid_p99_5_ms"] < 3.0 and out["jitter_ms"] == out["resid_max_abs_ms"] > 12.0


# ---------------------------------------------------------------------------------------------------------- write
@pytest.fixture
def lidar_copy(tmp_path):
    p = tmp_path / "lidar.yaml"
    text = (REPO / "config" / "real" / "lidar.yaml").read_text(encoding="utf-8")
    p.write_text(re.sub(r"(?m)^(  (?:first_beam_err_s|basis|decision_id|basis_doc|applies_to): ).*$", r"\\1null", text), encoding="utf-8")
    return p  # with no bound written yet


def test_write_puts_the_bound_into_the_timing_block_and_nothing_else(capture, lidar_copy):
    import scan_image

    before = lidar_copy.read_text().splitlines()
    out = tb.write_bound(bound_ms=8.5, decision_id="lead-2026-12-xx-7a3", doc=DOC, scans_path=capture["scans"],
                         lidar=lidar_copy, replace=False)
    assert out["verdict"] == "ok"
    after = lidar_copy.read_text().splitlines()
    changed = [(a, b) for a, b in zip(before, after, strict=True) if a != b]
    assert len(before) == len(after) and len(changed) == 5
    cfg = lc.load_lidar_config(lidar_copy)
    assert cfg.bound_usable and cfg.first_beam_err_s == 0.0085 and cfg.timing_basis == "engineering"
    assert dict(cfg.applies_to) == {**LAUNCH, **STANDARD}
    assert scan_image.timing_bound_written(lidar_copy) and scan_image.scan_mode(lidar_copy) == "Standard"
    raw = yaml.safe_load(lidar_copy.read_text())["timing"]
    assert raw["basis_doc"] == DOC and raw["decision_id"] == "lead-2026-12-xx-7a3"
    frames, _ = tb.accepted_frames(capture["scans"])
    assert all(lc.frame_bound(s, cfg) == (0.0085, None) for s in frames)
    with pytest.raises(tb.Refused, match="already"):
        tb.write_bound(bound_ms=9.0, decision_id="x", doc=DOC, scans_path=capture["scans"], lidar=lidar_copy,
                       replace=False)
    tb.write_bound(bound_ms=9.0, decision_id="x", doc=DOC, scans_path=capture["scans"], lidar=lidar_copy,
                   replace=True)
    assert lc.load_lidar_config(lidar_copy).first_beam_err_s == 0.009


@pytest.mark.parametrize("kw, match", [({"bound_ms": 11.5}, "not in"), ({"doc": "no/such/file.md"}, "basis doc"),
                                       ({"doc": "/etc/hostname"}, "basis doc"), ({"decision_id": " "}, "decision")])
def test_write_refuses_and_leaves_the_file(capture, lidar_copy, kw, match):
    data = lidar_copy.read_bytes()
    args = {"bound_ms": 8.0, "decision_id": "d", "doc": DOC, "scans_path": capture["scans"], "lidar": lidar_copy,
            "replace": False, **kw}
    with pytest.raises(tb.Refused, match=match):
        tb.write_bound(**args)
    assert lidar_copy.read_bytes() == data


def test_write_refuses_frames_of_two_sources(tmp_path, lidar_copy):
    a = scan_record(tmp_path / "a.scan.jsonl", delay_ms=0.0)
    b = scan_record(tmp_path / "b.scan.jsonl", delay_ms=0.0, facts=dict(LAUNCH, usb="10c4:ea60:0002"))
    both = tmp_path / "ab.scan.jsonl"
    both.write_text(a.read_text() + b.read_text())
    data = lidar_copy.read_bytes()
    with pytest.raises(tb.Refused, match="sources"):
        tb.write_bound(bound_ms=8.0, decision_id="d", doc=DOC, scans_path=both, lidar=lidar_copy, replace=False)
    assert lidar_copy.read_bytes() == data


def test_write_refuses_another_scan_mode(tmp_path, lidar_copy, monkeypatch):
    """Frames taken in the Ultra answer type are not Standard's: the loader refuses the bound, nothing is written."""
    monkeypatch.setitem(STANDARD, "ans_type", 0x84)
    scans = scan_record(tmp_path / "u.scan.jsonl", delay_ms=0.0)
    data = lidar_copy.read_bytes()
    with pytest.raises(tb.Refused, match="loader"):
        tb.write_bound(bound_ms=8.0, decision_id="d", doc=DOC, scans_path=scans, lidar=lidar_copy, replace=False)
    assert lidar_copy.read_bytes() == data


def test_cli_runs_the_day_end_to_end(capture, lidar_copy, capsys):
    d = capture["dir"]
    assert tb.main(["rx", str(capture["rx"]), "--out", str(d / "rx.json")]) == 0
    assert tb.main(["shift", "--scans", str(capture["scans"]), "--imu", str(capture["imu"]),
                    "--out", str(d / "shift.json")]) == 0
    assert tb.main(["propose", "--rx", str(d / "rx.json"), "--shift", str(d / "shift.json"), "--imu-fixed-ms", "1",
                    "--doc-out", str(d / "basis.md"), "--out", str(d / "propose.json")]) == 0
    # the value is the lead's; this synthetic rotation is 100 ms, so it is capped where its scans still fit the layer
    bound = min(json.loads((d / "propose.json").read_text())["bound_ms"], 9.0)
    assert (d / "basis.md").read_text().startswith("# 7a-3")
    capsys.readouterr()
    assert tb.main(["write", "--bound-ms", str(bound), "--decision-id", "d1", "--basis-doc", DOC, "--scans",
                    str(capture["scans"]), "--lidar", str(lidar_copy)]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["verdict"] == "ok" and out["sha256_before"] != out["sha256_after"]
    assert tb.main(["rx", str(d / "missing.log")]) == 2


def test_shift_drops_a_wall_behind_the_sensor(tmp_path, monkeypatch):
    """The scan starts and ends behind the sensor: a wall there is split between the two ends and never used."""
    monkeypatch.setattr(sys.modules[__name__], "WALL_DIR", math.pi)
    scans = scan_record(tmp_path / "b.scan.jsonl", delay_ms=0.0)
    with pytest.raises(tb.Refused, match="wall directions"):
        tb.shift_summary(scans, imu_record(tmp_path / "i.jsonl"))


def test_rx_refuses_a_delivery_pause_between_consecutive_units(tmp_path):
    """Codex r2 P1: a 55 ms stall with no unit lost is not a new run -- it is unexplained delay, and no bound is taken."""
    p = rx_log(tmp_path / "sdk_rx_x.log", n=6000)
    lines = []
    for ln in p.read_text().splitlines():
        f = ln.split()
        if f[0] == "R" and int(f[1]) >= 200:
            ln = f"R {f[1]} {int(f[2]) + 55_000} {f[3]} {f[4]}"
        lines.append(ln)
    p.write_text("\n".join(lines) + "\n")
    out = tb.rx_summary(p)
    assert out["verdict"] == "refused" and "delivery_pauses:1" in out["why"]


def test_a_small_drift_is_carried_by_the_worst_window_and_the_spread(tmp_path, capture):
    """Codex r2 P1: stamps 1 ms late at the start and 3 ms late at the end -- the windows agree within 2 ms, and the
    bound carries the worst window plus the spread."""
    scans = scan_record(tmp_path / "d.scan.jsonl", delay_ms=1.0, drift_ms=2.0)
    sh = tb.shift_summary(scans, capture["imu"])
    assert sh["verdict"] == "ok", sh["why"]
    assert len(sh["tau_windows"]) >= 2 and sh["tau_window_worst_ms"] >= abs(sh["tau_ms"])
    p = tb.propose(tb.rx_summary(capture["rx"]), sh, latency_timer_ms=None, imu_fixed_ms=1.0)
    assert p["terms"]["tau_ms"] == pytest.approx(sh["tau_window_worst_ms"] + sh["tau_window_spread_ms"])
    assert p["terms"]["tau_ms"] >= 3.0 - 1.0 - 0.6  # the end's 3 ms against the gyro's 1 ms, within the grid


@pytest.mark.parametrize("kw", [{"imu_fixed_ms": -3.0}, {"imu_fixed_ms": float("nan")}, {"latency_timer_ms": -1.0}])
def test_propose_refuses_a_negative_or_unknown_delay(capture, kw):
    rx = tb.rx_summary(capture["rx"])
    sh = tb.shift_summary(capture["scans"], capture["imu"])
    p = tb.propose(rx, sh, **{"latency_timer_ms": None, "imu_fixed_ms": 1.0, **kw})
    assert p["verdict"] == "refused" and any("out_of_range" in w for w in p["why"])


def test_write_takes_the_layers_own_span_test(capture, lidar_copy):
    """Codex r2 P2-2: a bound that just fits the longest captured scan into scan_period_s is accepted, as the layer
    (integer ns) accepts it; one 0.1 ms more is refused."""
    frames, _ = tb.accepted_frames(capture["scans"])
    longest = max(s.meta["last_beam_mono_ns"] - s.meta["first_beam_mono_ns"] for s in frames)
    fit_us = (120_000_000 - longest) // 2 // 1000  # whole microseconds, as write rounds the bound
    tb.write_bound(bound_ms=fit_us / 1000, decision_id="d", doc=DOC, scans_path=capture["scans"], lidar=lidar_copy,
                   replace=False)
    cfg = lc.load_lidar_config(lidar_copy)
    err = int(round(cfg.first_beam_err_s * 1e9))
    assert all((s.meta["last_beam_mono_ns"] + err) - (s.meta["first_beam_mono_ns"] - err) <= 120_000_000
               for s in frames)


def test_a_delay_that_moves_through_the_capture_gives_no_bound(tmp_path, capture):
    """Codex r3 P1: a delay that grows steadily keeps growing through the still stretches no window sees -- the
    windows disagree, and the capture is refused rather than bounded."""
    scans = scan_record(tmp_path / "d.scan.jsonl", delay_ms=0.0, drift_ms=14.0)
    sh = tb.shift_summary(scans, capture["imu"])
    assert sh["verdict"] == "refused" and any(w.startswith("tau_not_stationary") for w in sh["why"])
    clean = tb.shift_summary(capture["scans"], capture["imu"])
    assert clean["tau_window_spread_ms"] <= 1.0


def test_the_budget_is_an_argument_the_lead_sets(tmp_path, lidar_copy):
    """Codex r3 P2: the lead may set the budget again from the measured span (Standard: 83 ms at 12 Hz)."""
    scans = scan_record(tmp_path / "s.scan.jsonl", delay_ms=0.0, period_s=0.083, span_s=0.083 - 252e-6)
    with pytest.raises(tb.Refused, match="not in"):
        tb.write_bound(bound_ms=11.5, decision_id="d", doc=DOC, scans_path=scans, lidar=lidar_copy, replace=False)
    out = tb.write_bound(bound_ms=11.5, decision_id="d", doc=DOC, scans_path=scans, lidar=lidar_copy,
                         replace=False, budget_ms=18.0)
    assert out["verdict"] == "ok" and lc.load_lidar_config(lidar_copy).first_beam_err_s == 0.0115
