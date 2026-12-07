"""The field distribution of the scans' valid share (docs/plans/2026-12-07-scan-valid-summary.md D2a): gathered at the
layer's acceptance, computed once after the run's closing."""
from __future__ import annotations

import numpy as np
import pytest

from forklift_core.live.scan_valid_stats import ScanValidStats

P = 0.0834  # one Standard rotation


def feed(st, fracs, t0=0.0, sensor="lidar", period=P, count=None):
    for i, f in enumerate(fracs):
        st.accepted(sensor, t0 + i * period, f, int(round(720 * f)) if count is None else count, f < 0.5)
    return t0 + len(fracs) * period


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
