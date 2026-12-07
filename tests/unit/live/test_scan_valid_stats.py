"""The field distribution of the scans' valid share (docs/plans/2026-12-07-scan-valid-summary.md D2a): gathered at the
layer's acceptance, computed once after the run's closing."""
from __future__ import annotations

import numpy as np
import pytest

from forklift_core.live.scan_valid_stats import ScanValidStats

P = 0.0834  # one Standard rotation


def feed(st, fracs, t0=0.0, sensor="lidar", period=P, count=None, recv0=None):
    for i, f in enumerate(fracs):
        t = t0 + i * period
        st.accepted(sensor, t, t + 0.09 if recv0 is None else recv0 + i * 0.001, f,
                    int(round(720 * f)) if count is None else count, f < 0.5)
    return t0 + len(fracs) * period


def test_a_receipt_stall_ends_a_stretch_even_with_even_first_beams():
    """Codex impl r1 P2-1: scans bunched after a stall keep even first-beam times; the receipt gap ends the stretch."""
    st = ScanValidStats(scan_period_s=0.12, valid_fraction_min=0.5)
    feed(st, [0.4] * 3, period=0.12)  # received at 0.09, 0.21, 0.33
    feed(st, [0.4] * 2, t0=0.36, period=0.12, recv0=0.33 + 0.255)  # nothing for 255 ms, then two at once
    lon = st.summary()["lidar"]["longest_sparse"]
    assert lon["scans"] == 3, lon


def test_exactly_two_periods_does_not_end_a_stretch():
    st = ScanValidStats(scan_period_s=0.12, valid_fraction_min=0.5)
    st.accepted("lidar", 10.00, 10.00, 0.4, 100, True)
    st.accepted("lidar", 10.24, 10.24, 0.4, 100, True)  # 0.2400000000000002 in floats
    assert st.summary()["lidar"]["longest_sparse"]["scans"] == 2


def test_population_quantiles_and_share_below():
    st = ScanValidStats(scan_period_s=P, valid_fraction_min=0.5)
    feed(st, [0.6] * 90 + [0.4] * 10)
    st.refused("lidar", "empty_scan")
    st.refused("lidar", "intake")
    s = st.summary()["lidar"]
    assert s["population"] == "layer_accepted" and s["accepted"] == 100 and s["sparse"] == 10
    assert s["refused"] == {"empty_scan": 1, "intake": 1}
    assert s["below_min_share"] == pytest.approx(0.10) and s["valid_fraction_min"] == 0.5
    assert s["fraction"]["min"] == pytest.approx(0.4) and s["fraction"]["p50"] == pytest.approx(0.6)
    assert s["finite_count"]["min"] == 288 and s["finite_count"]["p50"] == 432
    assert set(s["fraction"]) == {"min", "p1", "p5", "p50"}


def test_longest_sparse_stretch_from_first_to_last_sparse_scan():
    st = ScanValidStats(scan_period_s=P, valid_fraction_min=0.5)
    t = feed(st, [0.6, 0.4, 0.4, 0.6])
    feed(st, [0.4] * 5 + [0.6], t0=t)
    lon = st.summary()["lidar"]["longest_sparse"]
    assert lon["scans"] == 5 and lon["duration_s"] == pytest.approx(4 * P)
    assert lon["from_s"] == pytest.approx(t) and lon["to_s"] == pytest.approx(t + 4 * P)


@pytest.mark.parametrize("cut", ["empty_scan", "intake", "boundary", "gap", "disconnect"])
def test_a_stretch_is_cut_by_an_empty_or_refused_scan_a_boundary_a_receipt_gap_or_a_disconnection(cut):
    st = ScanValidStats(scan_period_s=P, valid_fraction_min=0.5)
    t = feed(st, [0.4] * 3)
    if cut in ("empty_scan", "intake"):
        st.refused("lidar", cut)
    elif cut == "boundary":
        st.boundary()
    elif cut == "disconnect":
        st.boundary("lidar")
    else:
        t += 2.5 * P  # more than two periods without an accepted scan
    feed(st, [0.4] * 3, t0=t)
    lon = st.summary()["lidar"]["longest_sparse"]
    assert lon["scans"] == 3 and lon["duration_s"] == pytest.approx(2 * P)


def test_a_stretch_open_at_the_end_runs_to_its_last_sparse_scan_not_the_runs_end():
    st = ScanValidStats(scan_period_s=P, valid_fraction_min=0.5)
    feed(st, [0.6, 0.4, 0.4, 0.4])
    lon = st.summary()["lidar"]["longest_sparse"]
    assert lon["scans"] == 3 and lon["duration_s"] == pytest.approx(2 * P) and lon["to_s"] == pytest.approx(3 * P)


def test_nothing_accepted_and_no_sparse():
    st = ScanValidStats(scan_period_s=P, valid_fraction_min=0.5)
    assert st.summary() == {}
    st.refused("lidar", "empty_scan")
    s = st.summary()["lidar"]
    assert s["accepted"] == 0 and s["fraction"] is None and s["longest_sparse"] is None
    feed(st, [0.6] * 4)
    assert st.summary()["lidar"]["longest_sparse"] is None


def test_the_layer_ends_a_stretch_on_the_frames_receipt_not_the_ticks():
    """Codex impl r2 P2-1: add_scan's time is the 20 ms loop tick (240 ms apart here) while the adapter received the
    frames 255 ms apart -- the frame's own receipt ends the stretch."""
    from test_real_layer import ANGLES, PERIOD, layer, wall  # noqa: PLC0415 -- the layer test's rig
    from dataclasses import replace

    lay = layer()
    lay.valid_stats.scan_period_s = 0.12  # two periods: 0.24 s -- the tick gap stays inside, the receipt gap not
    sparse = np.zeros(len(ANGLES), bool)
    sparse[:10] = True
    a = replace(wall(1.0, valid=sparse), recv_s=1.10)
    b = replace(wall(1.0 + PERIOD, valid=sparse), recv_s=1.10 + 0.255)
    assert lay.add_scan(a, 1.10) is None and lay.add_scan(b, 1.10 + 0.24) is None
    assert lay.valid_summary()["lidar"]["longest_sparse"]["scans"] == 1
    lay = layer()
    lay.valid_stats.scan_period_s = 0.12
    assert lay.add_scan(replace(a, recv_s=None), 1.10) is None  # no receipt known: the add_scan time
    assert lay.add_scan(replace(b, recv_s=None), 1.10 + 0.24) is None
    assert lay.valid_summary()["lidar"]["longest_sparse"]["scans"] == 2


def test_the_conversion_carries_the_frames_receipt():
    import inspect

    from forklift_core.sensors import lidar_cfg

    assert "recv_s=(int(scan.recv_mono_ns) - start_ns) / 1e9" in inspect.getsource(lidar_cfg.to_layer_scan)


def test_the_tool_summarises_only_after_the_runs_closing():
    """Codex plan r3 P2 / impl r1 P3: the quantiles never run before the first DISARM -- the call sits after
    ``run.close()`` in the tool's end path."""
    from pathlib import Path

    src = (Path(__file__).resolve().parents[3] / "tools" / "real_autonomy.py").read_text()
    close, summ = src.index("closing = run.close(record=record)"), src.index("layer.valid_summary()")
    assert close < summ and src.count("valid_summary(") == 1


def test_the_layer_gathers_at_acceptance_and_summarises_on_request():
    from forklift_core.live import real_layer as rl
    from forklift_core.live.real_layer import RealScan

    n = 720
    ranges = np.full(n, np.inf)
    ranges[:300] = 2.0  # 300 finite of 720 -> 0.417: sparse
    self_hit = np.zeros(n, bool)
    self_hit[:20] = True  # the truck's own returns: valid for the share, out of the finite count
    scan = RealScan(sensor="lidar", first_s=1.0, last_s=1.08, angles_rad=np.linspace(-np.pi, np.pi, n),
                    ranges_m=ranges, valid=np.isfinite(ranges), self_hit=self_hit)
    assert rl.slam_fraction(scan) == pytest.approx(300 / 720)
    assert rl.finite_count(scan) == 280
