"""Bundle 5a (user 2026-12-06: a sparse scan is warned and recorded, not dropped; Codex plan r1-r7) on the fake truck
with a real RealLayer: a sparse episode is one warning at its start and one at its end, keyed per episode; the
console's status carries the open episode; an empty scan is never the drive evidence; the run's end closes an open
episode on every way out."""

import dataclasses
from types import SimpleNamespace

import numpy as np

from forklift_core.live import real_run as rr

from real_loop_rig import Rig


def rig():
    r = Rig(frames=True, operator=[(1, "confirm")], real_layer=True)
    r.start()
    r.tick(40)
    return r


def sparse(scan):
    valid = np.zeros(len(scan.valid), bool)
    valid[: len(valid) // 5] = True  # a fifth of the beams valid
    return dataclasses.replace(scan, valid=valid)


def empty(scan):
    return dataclasses.replace(scan, valid=np.zeros(len(scan.valid), bool))


def kinds(r):
    return [(w["kind"], w["episode"]) for w in r.loop.warnings if w["kind"].startswith("scan_sparse")]


def test_a_sparse_episode_warns_once_at_each_end_and_the_status_shows_it():
    r = rig()
    taken = r.layer.counts["scans"] - r.layer.counts["scans_dropped"]
    r.scan_edit = sparse
    r.tick(20)  # two revolutions
    assert kinds(r) == [("scan_sparse", 1)]
    shown = r.loop.real_status(r.now)["scan"]["sparse"]
    assert set(shown) == {"lidar"} and shown["lidar"]["reason"] == "sparse"
    assert 0.0 < shown["lidar"]["fraction"] < 0.5
    assert r.layer.counts["scans"] - r.layer.counts["scans_dropped"] > taken  # taken, not dropped
    r.scan_edit = None
    r.tick(10)
    assert kinds(r) == [("scan_sparse", 1), ("scan_sparse_end", 1)]
    assert r.loop.real_status(r.now)["scan"]["sparse"] == {}
    r.scan_edit = sparse  # a second episode of the same mission is its own row
    r.tick(10)
    assert kinds(r)[-1] == ("scan_sparse", 2)


def test_empty_scans_warn_and_never_refresh_the_drive_evidence():
    r = rig()
    r.tick(10)
    before = dict(r.layer.last_scan_s)
    r.scan_edit = empty
    r.tick(20)
    assert r.layer.counts["scans_empty"] >= 2
    assert r.layer.last_scan_s == before  # never placed
    w = [x for x in r.loop.warnings if x["kind"] == "scan_sparse"]
    assert w and w[0]["reason"] == "empty_scan"
    assert r.layer.watchdog(r.loop._t(r.now)) in ("layer_overdue", "layer_latency_exceeded")  # noqa: SLF001


def test_empty_scans_while_driving_hold_the_truck_on_the_layers_deadline_and_the_hold_says_so():
    """Codex impl r3 P2: driving, then empty revolutions -- the first hold after them names the layer's deadline
    (its frame_queued row's ``why``) and no moving DRIVE is booked after it."""
    from forklift_core.live import real_autonomy as ra

    r = Rig(frames=True, real_layer=True)
    r.start()
    r.submit()
    seen = []
    r.loop.events = seen.append  # the record's rows (the loop's own _emit)
    for _ in range(6000):
        r.tick()
        if r.permit.state == ra.DRIVING and any(e.get("t") == "frame_queued" and e.get("purpose") == "drive"
                                                and e["speed_mps"] > 0.0 for e in seen):
            break
    else:
        raise AssertionError(f"not driving: {r.permit.state}")
    r.scan_edit = empty
    mark = len(seen)
    r.tick(40)
    after = [e for e in seen[mark:] if e.get("t") == "frame_queued"]
    holds = [i for i, e in enumerate(after) if e["purpose"] == "hold"]
    assert holds and str(after[holds[0]].get("why")).endswith("layer_overdue"), [e.get("why") for e in after][:12]
    assert not [e for e in after[holds[0]:] if e["purpose"] == "drive" and e["speed_mps"] != 0.0]


def test_the_runs_end_closes_an_open_episode_even_when_the_device_is_gone():
    r = rig()
    r.scan_edit = sparse
    r.tick(20)
    assert kinds(r) == [("scan_sparse", 1)]
    run = SimpleNamespace(loop=r.loop, sources=SimpleNamespace(transport=SimpleNamespace(lost="gone")),
                          clock=lambda: r.now)
    assert rr.RealRun._close(run, record=None, sleep=None, confirm_s=0.1) == "link_lost"
    assert kinds(r) == [("scan_sparse", 1), ("scan_sparse_end", 1)]
    assert r.loop.real_status(r.now)["scan"]["sparse"] == {}
