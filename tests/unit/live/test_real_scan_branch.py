"""The operating REAL run's scan branch (docs/plans/2026-12-03-real-survey-map.md 2.4, PR-A): one recorded adapter stream
(a synthetic record's v2 frames, TEST ONLY, on a fake clock) through ``RealScanSource`` and the run's own delivery
(``real_run.deliver_scans``) into a real ``RealLayer`` and a recording SLAM -- the scan the layer takes is the scan SLAM
takes (PR 7 design 6.1, 1), compared key by key ``(feed_gen, producer_gen, scan_id)``:

- every scan the layer accepted at intake is offered to SLAM, once, in the same order; nothing else is;
- a scan the layer refused at intake never reaches SLAM;
- a scan the layer accepted and later dropped unplaced (``place_wait_s``) was already offered: a one-sided drop,
  counted by the layer, not a failure (design 6.1: count what one side dropped)."""

from __future__ import annotations

import base64
import json
import socket
import sys
from pathlib import Path

import pytest

from forklift_core.live import real_run as rr
from forklift_core.live import real_sources as rs

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "replay"))
import make_record as mr  # noqa: E402
from test_real_layer import layer as make_layer  # noqa: E402


@pytest.fixture(scope="module")
def frames(tmp_path_factory):
    path = tmp_path_factory.mktemp("rec") / "obs.jsonl"
    mr.write_record(path, seconds=6.0, imu=False)
    out = [(int(r["host_recv_ns"]), base64.b64decode(r["frame"]))
           for r in map(json.loads, path.read_text().splitlines()) if r.get("t") == "scan"]
    assert len(out) > 40
    return out


class Clock:
    def __init__(self):
        self.ns = 0

    def __call__(self):
        return self.ns


class Slam:
    """The SLAM source's two calls the scan source makes: the generation, then each offered scan."""

    def __init__(self):
        self.offers: list = []

    def generation(self, gen):
        pass

    def offer(self, s):
        self.offers.append(s.key)


class Audit:
    """The layer as the run sees it (``add_scan``), keyed by the feed scan the source holds for that layer scan:
    an intake refusal every ``refuse_every``-th scan (a real refusal reason is the layer's own; this one is the test's)
    and everything else into the real layer."""

    def __init__(self, src, real, refuse_every):
        self.src, self.real, self.refuse_every = src, real, refuse_every
        self.accepted: list = []
        self.refused: list = []
        self.n = 0

    def key_of(self, layer_scan):
        f = self.src._pending[id(layer_scan)]  # noqa: SLF001 -- the test's view of the source's own pairing
        return (int(f.feed_gen), f.producer_gen, int(f.scan_id))

    def add_scan(self, scan, now_s, **kw):
        key = self.key_of(scan)
        self.n += 1
        if self.n % self.refuse_every == 0:
            self.refused.append(key)
            return "test_refused"
        why = self.real.add_scan(scan, now_s, **kw)
        (self.refused if why is not None else self.accepted).append(key)
        return why


def _run(frames, *, placer, refuse_every=5):
    tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    rx.setblocking(False)
    try:
        clock, slam = Clock(), Slam()
        src = rs.RealScanSource(rx, mr.lidar_config(), 0, slam=slam, clock=clock)
        real = make_layer(placer=placer)
        audit = Audit(src, real, refuse_every)
        counts, marks = {"scans_dropped": 0, "slam_dropped": 0}, []  # RunSources.counts' seed
        for recv, data in frames:
            tx.send(data)
            clock.ns = recv
            assert src.scan_source_events(clock.ns) == []
            rr.deliver_scans(src.scans(clock.ns), audit, now_s=lambda n=clock.ns: n / 1e9,
                             initial=lambda: ((0.0, 0.0, 0.0), 0), slam_feed=src.offer_for, counts=counts,
                             mark=marks.append)
            real.place_pending(clock.ns / 1e9)
        assert src.fatal is None and marks == []
        return audit, slam, real, counts
    finally:
        tx.close()
        rx.close()


def test_the_scans_the_layer_accepted_are_the_scans_slam_was_offered(frames):
    audit, slam, _real, counts = _run(frames, placer=lambda a, b: (0.0, 0.0, 0.0))
    assert len(audit.accepted) > 20 and audit.refused
    assert slam.offers == audit.accepted  # the same keys, the same order, each once
    assert not set(audit.refused) & set(slam.offers)
    assert counts.get("layer_refused_test_refused") == len(audit.refused)


def test_a_scan_the_layer_drops_unplaced_was_offered_and_is_counted_by_the_layer(frames):
    """The placer never reaches past the odd scans' last beam: the layer keeps them waiting, then drops them
    (``place_wait_s``) -- after SLAM was offered them at intake. A one-sided drop the layer counts."""
    n = {"k": 0}
    seen: dict = {}

    def placer(first_s, last_s):
        key = round(first_s, 6)
        if key not in seen:
            n["k"] += 1
            seen[key] = n["k"] % 2 == 0
        return (0.0, 0.0, 0.0) if seen[key] else None

    audit, slam, real, _counts = _run(frames, placer=placer, refuse_every=10**9)
    assert slam.offers == audit.accepted and len(audit.accepted) > 20
    unplaced = sum(1 for v in seen.values() if not v)
    assert unplaced >= len(audit.accepted) // 2 - 1
    # about half never placed (each dropped after place_wait_s; the last may still wait), yet each was offered
    assert unplaced - 1 <= real.counts["scans_dropped"] <= unplaced


def test_a_call_with_more_scans_than_one_tick_takes_keeps_the_newest(frames):
    """Codex code review P3: when the receiver falls behind, one call gets more than ``SCANS_PER_CALL`` scans -- the
    newest go to the layer (and those it takes to SLAM), the older ones to neither, counted as ``scans_dropped``."""
    extra = 3
    got = [f"scan{i}" for i in range(rr.SCANS_PER_CALL + extra)]
    seen, offered = [], []

    class Layer:
        def add_scan(self, scan, now_s, **kw):
            seen.append(scan)
            return "test_refused" if scan == got[-1] else None

    counts = {"scans_dropped": 0}
    rr.deliver_scans(got, Layer(), now_s=lambda: 1.0, initial=lambda: ((0.0, 0.0, 0.0), 0), slam_feed=offered.append,
                     counts=counts, mark=lambda m: None)
    assert seen == got[extra:] and offered == got[extra:-1]
    assert counts["scans_dropped"] == extra and counts["layer_refused_test_refused"] == 1


def test_a_sparse_scan_goes_to_the_layer_only_and_an_empty_one_to_neither():
    """Bundle 5a (Codex plan r2-r3): the layer takes a sparse scan as obstacle evidence, SLAM keeps its input as
    before (no sparse scan offered); an empty scan (no evidence) is the layer's refusal and goes to neither."""
    import numpy as np

    from test_real_layer import _sparse, layer, wall

    lay = layer()
    empty = wall(1.2)
    empty.ranges_m = np.full(len(empty.ranges_m), np.nan)
    got = [wall(1.0), _sparse(1.1), empty]
    offered, counts = [], {"scans_dropped": 0}
    rr.deliver_scans(got, lay, now_s=lambda: 1.3, initial=lambda: ((0.0, 0.0, 0.0), 0), slam_feed=offered.append,
                     counts=counts, mark=lambda m: None)
    assert offered == [got[0]]
    assert counts["slam_skipped_sparse"] == 1 and counts["layer_refused_empty_scan"] == 1
    assert lay.counts["scans_sparse"] == 1 and lay.counts["scans_empty"] == 1

