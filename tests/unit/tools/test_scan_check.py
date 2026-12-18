"""tools/scan_check.py (real-scan design 1.4): the laptop A2M12 check -- scan-only statistics, the angle convention
probe, the stamp-to-receipt distribution named as such, adapter drops from scan_id gaps, and the raw record."""

import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import scan_check as sc  # noqa: E402

from forklift_core.sensors import scan_feed as sf  # noqa: E402

MS = 1_000_000
OFF = 1_700_000_000_000 * MS


def frame(k, *, n=360, latency_ms=20, period_ms=100, ranges=None):
    recv = 10_000 * MS + k * period_ms * MS
    r = np.full(n, 3.0, dtype=np.float32) if ranges is None else np.asarray(ranges, dtype=np.float32)
    h = {"scan_id": k, "ros_stamp_ns": recv - latency_ms * MS + OFF, "recv_mono_ns": recv, "sys_minus_mono_ns": OFF,
         "angle_min": -math.pi, "angle_increment": 2 * math.pi / n, "time_increment": 0.1 / n, "scan_time": 0.1,
         "range_min": 0.05, "range_max": 12.0, "frame_id": "laser", "n": n}
    return sf.encode_frame(h, r, None)


def accepted(frames):
    feed = sf.ScanFeed()
    scans = [s for s in (feed.judge(f, 0)[0] for f in frames) if s is not None]
    return feed, scans


def with_box(n, angle_rad, dist=0.3, width_rad=0.15):
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    r = np.full(n, 3.0)
    d = np.abs((a - angle_rad + math.pi) % (2 * math.pi) - math.pi)
    r[d < width_rad] = dist
    return r


def test_the_summary_counts_rate_beams_unknown_and_stamp_to_receipt():
    ranges = np.full(360, 3.0)
    ranges[:36] = np.inf  # 10 % no return
    feed, scans = accepted([frame(k, ranges=ranges) for k in range(40)])
    s = sc.summarize(scans, feed)
    assert s["scans"] == 40 - (sf.ESTABLISH_COUNT - 1)
    assert s["beams"] == {"min": 360, "max": 360} and s["unknown_fraction"] == pytest.approx(0.1)
    assert s["period_s"]["p50"] == pytest.approx(0.1) and s["angle_increment_rad"] == pytest.approx(2 * math.pi / 360)
    assert s["stamp_to_receipt_ms"]["p50"] == pytest.approx(20.0) and s["stamp_to_receipt_ms"]["max"] == pytest.approx(20.0)
    assert "not the acquisition age" in s["stamp_to_receipt_ms"]["note"]
    assert s["adapter_dropped"] == 0 and s["refused"] == {"establishing": sf.ESTABLISH_COUNT - 1}


def test_scan_id_gaps_are_the_adapters_drops():
    _feed, scans = accepted([frame(k) for k in range(30) if k not in (20, 21, 25)])
    assert sc.summarize(scans, _feed)["adapter_dropped"] == 3


def test_a_receipt_gap_after_a_stall_shows_in_the_receipt_intervals():
    frames = [frame(k) for k in range(30)]
    late = [sf.encode_frame({**sf.decode_frame(f)[0], "recv_mono_ns": sf.decode_frame(f)[0]["recv_mono_ns"]
                             + 500 * MS, "ros_stamp_ns": sf.decode_frame(f)[0]["ros_stamp_ns"] + 500 * MS},
                            sf.decode_frame(f)[1], None) for f in [frame(k) for k in range(30, 33)]]
    feed, scans = accepted(frames + late)
    s = sc.summarize(scans, feed)
    assert s["receipt_gap_max_s"] == pytest.approx(0.6)


@pytest.mark.parametrize("side, angle, ok", [
    ("right", -math.pi / 2, True), ("left", math.pi / 2, True), ("front", 0.0, True), ("back", math.pi, True),
    ("right", math.pi / 2, False),  # a box on the left read as the right: the convention is mirrored
])
def test_the_probe_judges_the_angle_convention(side, angle, ok):
    feed, scans = accepted([frame(k, ranges=with_box(360, angle)) for k in range(15)])
    p = sc.probe(scans, side)
    assert p["ok"] is ok and p["nearest_m"] == pytest.approx(0.3)
    assert abs(((p["nearest_angle_rad"] - angle) + math.pi) % (2 * math.pi) - math.pi) < 0.2


def test_the_probe_wants_something_close():
    feed, scans = accepted([frame(k) for k in range(15)])
    p = sc.probe(scans, "right")
    assert p["ok"] is False and "no return" in p["why"]


def test_main_binds_reads_and_records(tmp_path):
    sock = tmp_path / "scan.sock"
    rec = tmp_path / "out.scan.jsonl"
    out = tmp_path / "out.json"

    def send():
        import importlib.util

        spec = importlib.util.spec_from_file_location(
            "adapter", REPO / "ros2/src/forklift_ros/forklift_ros/real_scan_adapter.py")
        ad = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ad)
        for _ in range(100):
            if sock.exists():
                break
            time.sleep(0.01)
        sender = ad.DatagramSender(str(sock))
        for k in range(15):
            sender.send(frame(k))
        sender.close()

    t = threading.Thread(target=send)
    t.start()
    rc = sc.main(["--socket", str(sock), "--seconds", "0.5", "--record", str(rec), "--out", str(out)])
    t.join()
    assert rc == 0
    s = json.loads(out.read_text())
    assert s["scans"] == 15 - (sf.ESTABLISH_COUNT - 1)
    replay = sf.replay(rec)
    assert replay["verdicts"] == replay["recorded"] and len(replay["recorded"]) == 15


def test_the_probe_needs_most_scans_on_the_side_not_a_mean_between_two():
    """Codex 7a P2-4: nearest returns alternating +60 and -60 degrees average to ahead; that is not 'front'."""
    frames = [frame(k, ranges=with_box(360, math.radians(60 if k % 2 else -60))) for k in range(30)]
    _feed, scans = accepted(frames)
    p = sc.probe(scans, "front")
    assert p["ok"] is False and p["support"] < 0.8


def test_adapter_drops_come_from_received_ids():
    frames = [frame(k) for k in range(30) if k not in (20, 21)]
    feed, scans = accepted(frames)
    assert sc.summarize(scans, feed)["adapter_dropped"] == 2


def test_synthetic_frames_are_counted_and_recorded():
    """Arrival-day rehearsal D6: a rehearsal sender's synthetic head reaches the feed's count and its record."""
    import io

    def syn(k):
        data = frame(k)
        h, r, _ = sf.decode_frame(data)
        return sf.encode_frame({**h, "synthetic": True}, r, None)

    buf = io.StringIO()
    feed = sf.ScanFeed(record=buf)
    for k in range(5):
        feed.judge(syn(k), 0)
    assert feed.synthetic_frames == 5
    rows = [json.loads(x) for x in buf.getvalue().splitlines()]
    assert rows and all(r.get("synthetic") is True for r in rows)
    plain = sf.ScanFeed(record=io.StringIO())
    plain.judge(frame(0), 0)
    assert plain.synthetic_frames == 0
    # a mixed stream (real -> synthetic -> real): each record row follows its own frame's head (Codex P3)
    buf = io.StringIO()
    mixed = sf.ScanFeed(record=buf)
    for k, f in enumerate((frame(0), syn(1), frame(2))):
        mixed.judge(f, 0)
    flags = [json.loads(x).get("synthetic", False) for x in buf.getvalue().splitlines()]
    assert flags == [False, True, False] and mixed.synthetic_frames == 1



def test_a_record_that_cannot_be_opened_gives_the_socket_back(tmp_path):
    """④a Task 1: an early failure after the bind closes the receiver, so the same process can bind again."""
    sock = tmp_path / "scan.sock"
    with pytest.raises(OSError):
        sc.main(["--socket", str(sock), "--seconds", "0.01", "--record", str(tmp_path / "no" / "such" / "rec")])
    again = sf.bind_socket(sock)
    again.close()


def test_the_end_never_removes_a_newer_receivers_name(tmp_path, monkeypatch):
    from forklift_core.sensors import scan_receiver as sr

    sock = tmp_path / "scan.sock"
    newer = []
    orig = sr.HeldSocket.close

    def close(self):
        mine = self._receiver is not None and not newer
        orig(self)
        if mine:
            newer.append(sr.claim(sock))  # a newer receiver right after this one's close

    monkeypatch.setattr(sr.HeldSocket, "close", close)
    assert sc.main(["--socket", str(sock), "--seconds", "0.01", "--out", str(tmp_path / "o.json")]) == 0
    try:
        assert newer and sock.exists()
    finally:
        for r in newer:
            r.close()


# --- plan 2026-12-07 D2b: the capture's valid-share distribution ------------------------------------------------------
def test_the_valid_share_distribution_and_the_longest_stretch_below_the_minimum():
    dense, sparse = np.full(360, 3.0), np.full(360, np.inf)
    sparse[:120] = 3.0  # 1/3 finite
    rows = [dense] * 20 + [sparse] * 6 + [dense] * 10 + [sparse] * 2 + [dense] * 10
    feed, scans = accepted([frame(k, ranges=r) for k, r in enumerate(rows)])
    v = sc.valid_share(scans)
    assert v["population"] == "feed_accepted_finite_slots" and v["scans"] == len(scans)
    assert v["fraction"]["min"] == pytest.approx(1 / 3) and v["fraction"]["p50"] == pytest.approx(1.0)
    assert v["below_min_share"] == pytest.approx(8 / len(scans)) and v["valid_fraction_min"] == 0.5
    assert v["longest_below_s"] == pytest.approx(0.5) and v["longest_below_scans"] == 6


def test_a_receipt_gap_ends_a_stretch_below_the_minimum():
    sparse = np.full(360, np.inf)
    sparse[:100] = 3.0
    frames = [frame(k, ranges=sparse) for k in range(16)] + [frame(k, ranges=sparse) for k in range(19, 23)]
    _feed, scans = accepted(frames)
    v = sc.valid_share(scans)
    assert v["longest_below_scans"] == 16 - (sf.ESTABLISH_COUNT - 1)


def test_the_adjacent_equal_rate_counts_duplicated_slots():
    r = np.repeat(np.linspace(1.0, 3.0, 180), 2)  # every value in two slots, as the driver's multiple 2
    _feed, scans = accepted([frame(k, ranges=r) for k in range(15)])
    assert sc.valid_share(scans)["adjacent_equal_rate"] == pytest.approx(180 / 359, abs=1e-3)


def test_the_format_names_the_requested_mode_and_an_unconfirmed_raw_capture(tmp_path):
    rec = tmp_path / "_scan_launch.json"
    rec.write_text(json.dumps({"run_id": "r1", "scan_mode": "Standard", "lidar_sha256": "0" * 64}))
    _feed, scans = accepted([frame(k) for k in range(15)])
    assert sc.capture_format(scans, rec) == {"requested_mode": "Standard", "source": "raw",
                                             "ranges": "unconfirmed", "launch_run_id": "r1"}
    assert sc.capture_format(scans, tmp_path / "missing.json")["requested_mode"] is None


def _fake(ranges, stamp_ns, recv_ns, meta=None):
    from types import SimpleNamespace

    return SimpleNamespace(ranges=np.asarray(ranges, float), stamp_mono_ns=stamp_ns, recv_mono_ns=recv_ns,
                           meta=meta or {})


def test_a_receipt_stall_ends_a_capture_stretch_even_with_even_stamps():
    """Codex impl r1 P2-1 / P3: the receipt gap in integer ns; exactly two periods does not end it."""
    sparse = np.full(360, np.nan)
    sparse[:100] = 3.0
    P = 120 * MS
    scans = [_fake(sparse, k * P, k * P + 90 * MS) for k in range(3)]
    scans += [_fake(sparse, (3 + k) * P, 2 * P + 90 * MS + 255 * MS + k * MS) for k in range(2)]
    assert sc.valid_share(scans)["longest_below_scans"] == 3
    even = [_fake(sparse, 0, 0), _fake(sparse, P, P), _fake(sparse, 3 * P, 3 * P)]  # receipts 1 and 2 periods apart
    assert sc.valid_share(even)["longest_below_scans"] == 3


def test_the_capture_source_reads_the_stamp_kind_and_the_launch_run_and_mixed_formats(tmp_path):
    rec = tmp_path / "_scan_launch.json"
    rec.write_text(json.dumps({"run_id": "r1", "scan_mode": "Standard"}))
    v1 = [_fake([3.0], 0, 0, {"stamp_kind": "sdk_first_sample"})]  # SDK v1: no source facts
    assert sc.capture_format(v1, rec)["source"] == "sdk"
    other = [_fake([3.0], 0, 0, {"stamp_kind": "sdk_first_sample_rx", "source": {"run": "r0", "start": "s"}})]
    got = sc.capture_format(other, rec)
    assert got["requested_mode"] is None and got["launch_run_mismatch"] == ["r0"]
    mixed = [_fake([3.0], 0, 0, {"stamp_kind": "sdk_first_sample_rx",
                                 "source": {"run": "r1", "start": "s", "sdk_info": {"ranges": r}}}) for r in ("nr1", "nan0")]
    got = sc.capture_format(mixed, rec)
    assert got["ranges"] == "mixed:nan0,nr1" and got["requested_mode"] == "Standard"
    # Codex impl r2 P2-2: after a conflict the adapter drops the start's format -- the later frames are not nr1
    src = {"run": "r1", "start": "s"}
    lost = [_fake([3.0], 0, 0, {"stamp_kind": "sdk_first_sample_rx", "source": {**src, "sdk_info": {"ranges": "nr1"}}}),
            _fake([3.0], 0, 0, {"stamp_kind": "sdk_first_sample_rx", "source": dict(src)})]
    got = sc.capture_format(lost, rec)
    assert got["ranges"] == "nr1+lost" and got["ranges_lost_frames"] == 1
    # impl r3 P3: a second start that never said its format is not taken as nr1
    silent = [lost[0], _fake([3.0], 0, 0, {"stamp_kind": "sdk_first_sample_rx", "source": {"run": "r1", "start": "s2"}})]
    got = sc.capture_format(silent, rec)
    assert got["ranges"] == "nr1+unconfirmed" and got["starts_without_format"] == 1


def test_exactly_two_periods_with_a_half_ns_median_stays_in_the_stretch():
    sparse = np.full(360, np.nan)
    sparse[:100] = 3.0
    # stamp steps 100000000 and 100000001 ns: median 100000000.5; the last receipt exactly two of those after the one before
    scans = [_fake(sparse, 0, 0), _fake(sparse, 100_000_000, 0), _fake(sparse, 200_000_001, 200_000_001)]
    assert sc.valid_share(scans)["longest_below_scans"] == 3


def test_the_judge_prints_the_valid_share_as_info_without_changing_the_verdict(tmp_path, capsys):
    # loaded from its path under its own name: tests/integration/mock_day/judge.py is also ``judge``, and whichever a
    # worker imported first would otherwise stay in sys.modules
    import importlib.util

    spec = importlib.util.spec_from_file_location("hwday_judge", REPO / "tools" / "hwday" / "judge.py")
    judge = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(judge)

    feed, scans = accepted([frame(k) for k in range(40)])
    s = sc.summarize(scans, feed)
    path = tmp_path / "s.json"
    path.write_text(json.dumps(s))
    before = judge.a2m12(path, 0.05)
    out_before = capsys.readouterr().out
    s["valid_share"] = sc.valid_share(scans)
    s["capture_format"] = {"requested_mode": "Standard", "source": "raw", "ranges": "unconfirmed",
                           "launch_run_id": "r1"}
    path.write_text(json.dumps(s))
    assert judge.a2m12(path, 0.05) == before
    out = capsys.readouterr().out
    assert out.startswith(out_before.rsplit("info", 1)[0]) and "info  valid share" in out
    assert "requested Standard" in out and "unconfirmed" in out


def test_near_returns_are_the_degree_intervals_most_scans_see_within_a_metre():
    """The self mask's evidence (lead 2026-12-07): a body behind (across +-180) and a mast post on the right come back
    in every scan and give self_mask_deg-form intervals; a box seen in a third of the scans is only weak bins."""
    frames = []
    for k in range(30):
        r = with_box(360, math.pi, dist=0.35, width_rad=math.radians(10.5))  # behind: beams 170..-170 across 180
        post = with_box(360, -math.pi / 2, dist=0.6, width_rad=math.radians(2.5))  # right: beams -92..-88
        r = np.minimum(r, post)
        if k % 3 == 0:
            r = np.minimum(r, with_box(360, math.radians(40), dist=0.8, width_rad=math.radians(3)))
        frames.append(frame(k, ranges=r))
    _feed, scans = accepted(frames)
    n = sc.near_returns(scans)
    assert n["scans"] == len(scans) and n["max_m"] == 1.0 and n["min_share"] == 0.5
    assert n["self_mask_deg_form"] == [[-180, -169], [-92, -87], [170, 180]]
    assert all(-180 <= a <= b <= 180 for a, b in n["self_mask_deg_form"])
    back = n["intervals"][0]
    assert back["share_min"] == back["share_max"] == 1.0 and back["range_m_p50"] == pytest.approx(0.35)
    assert n["intervals"][1]["range_m_p50"] == pytest.approx(0.6)
    assert n["weak_bins"] >= 5  # the box at 40 deg, a third of the scans
    line = sc.near_line(n)
    assert "[-180, -169]" in line and "[-92, -87]" in line and "by hand" in line


def test_near_returns_far_and_unknown_beams_give_no_interval():
    r = np.full(360, 3.0)
    r[:20] = np.nan
    r[20:40] = 1.2  # beyond a metre
    _feed, scans = accepted([frame(k, ranges=r) for k in range(15)])
    n = sc.near_returns(scans)
    assert n["intervals"] == [] and n["self_mask_deg_form"] == [] and n["weak_bins"] == 0
    assert "none" in sc.near_line(n)
    assert sc.near_returns([])["intervals"] == []


def test_main_prints_the_near_returns_line_and_keeps_them_in_the_summary(tmp_path, capsys):
    sock = tmp_path / "scan.sock"
    out = tmp_path / "out.json"

    def send():
        import importlib.util

        spec = importlib.util.spec_from_file_location(
            "adapter", REPO / "ros2/src/forklift_ros/forklift_ros/real_scan_adapter.py")
        ad = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ad)
        for _ in range(100):
            if sock.exists():
                break
            time.sleep(0.01)
        sender = ad.DatagramSender(str(sock))
        for k in range(15):
            sender.send(frame(k, ranges=with_box(360, math.pi, dist=0.4, width_rad=math.radians(5.5))))
        sender.close()

    t = threading.Thread(target=send)
    t.start()
    rc = sc.main(["--socket", str(sock), "--seconds", "0.5", "--out", str(out)])
    t.join()
    assert rc == 0
    s = json.loads(out.read_text())
    assert s["near_returns"]["self_mask_deg_form"] == [[-180, -174], [175, 180]]
    assert "near returns within 1 m" in capsys.readouterr().err


def test_a_return_at_exactly_plus_180_is_in_an_interval_the_self_mask_covers():
    """Codex r1 P3: +180 itself goes in [179, 180], which self_hit_mask reads as covering it; -180 stays in [-180, -179]."""
    from types import SimpleNamespace

    from forklift_core.sensors.lidar_cfg import self_hit_mask

    for angle, want in ((math.pi, [[179, 180]]), (-math.pi, [[-180, -179]])):
        scans = [SimpleNamespace(ranges=np.array([0.5, 3.0]), angles=np.array([angle, 0.0])) for _ in range(4)]
        n = sc.near_returns(scans)
        assert n["self_mask_deg_form"] == want
        mask = [tuple(math.radians(v) for v in iv) for iv in want]
        assert self_hit_mask(np.array([angle]), mask).all()
