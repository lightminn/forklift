"""Teleop console (a): the scan points and the local grid on the console (plan 2026-12-07-teleop-console-scan-grid).

The publisher runs off the control thread: the cycle only replaces one slot; a worker packs and puts. A failed display
turns off that display (the grid withdrawn, the scan dropped, one event), never the drive."""

from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_media as tm  # noqa: E402
from console.live.server import MediaStore, media_head  # noqa: E402

MOUNT = (0.40, 0.05, 0.30, math.radians(90.0))  # x, y, z, yaw in the rear-axle frame
S = 1_000_000_000


def _scan(t_s, pose=(1.0, 2.0, 0.0), n=8, gen=1, uniform=True):
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    if not uniform:
        angles = angles.copy()
        angles[3] += 0.01
    return (t_s, pose, angles, np.full(n, 2.0), gen)


def _snap(nx=3, ny=2):
    state = np.zeros((nx, ny), dtype=np.uint8)  # x by y, as the layer keeps it
    state[2, 1] = 2
    state[0, 0] = 1
    return SimpleNamespace(state=state, resolution_m=0.1, origin_x_m=-1.0, origin_y_m=-0.5)


def _media(store=None):
    return tm.ConsoleMedia(store or MediaStore(), epoch=7, mount=MOUNT, range_max_m=12.0)


def test_a_placed_scan_is_put_with_the_laser_pose_and_its_stamp():
    store = MediaStore()
    m = _media(store)
    m.offer(tm.Offer(scan=_scan(10.0), snapshot=None, generation=1, now_ns=10 * S + 50_000_000))
    m.step(10 * S + 60_000_000)
    seq, item = store.get("scan")
    head = item["head"]
    assert head["t"] == "scan" and head["frame"] == "odom" and head["session_epoch"] == 7 and head["count"] == 8
    # rear (1, 2, 0) + mount (0.40, 0.05, 90 deg)
    assert math.isclose(head["pose"]["x_m"], 1.40) and math.isclose(head["pose"]["y_m"], 2.05)
    assert math.isclose(head["pose"]["yaw_rad"], math.radians(90.0))
    assert math.isclose(head["angle_min_rad"], -math.pi) and math.isclose(head["angle_increment_rad"], math.pi / 4)
    assert item["stamp_ns"] == 10 * S
    # the age goes out as of the send, not the packing
    assert math.isclose(media_head(item, 12 * S)["age_s"], 2.0)


def test_non_uniform_angles_put_no_scan_and_are_counted():
    store = MediaStore()
    m = _media(store)
    m.offer(tm.Offer(scan=_scan(10.0, uniform=False), snapshot=None, generation=1, now_ns=10 * S))
    m.step(10 * S)
    assert store.get("scan") is None and m.counts["scan_nonuniform"] == 1 and m.off is None


def test_the_grid_goes_out_at_most_once_a_second_transposed_with_its_generation():
    store = MediaStore()
    m = _media(store)
    snap = _snap()
    m.offer(tm.Offer(scan=_scan(10.0, gen=3), snapshot=snap, generation=3, now_ns=10 * S))
    m.step(10 * S)
    seq1, g = store.get("grid")
    h = g["head"]
    assert (h["width"], h["height"], h["frame"], h["correction_version"]) == (3, 2, "odom", 3)
    assert h["origin_m"] == [-1.0, -0.5] and h["resolution_m"] == 0.1
    rows = np.frombuffer(g["body"], dtype=np.uint8).reshape(2, 3)  # rows of y
    assert rows[1, 2] == 2 and rows[0, 0] == 1
    m.offer(tm.Offer(scan=_scan(10.1, gen=3), snapshot=_snap(), generation=3, now_ns=10 * S + 500_000_000))
    m.step(10 * S + 500_000_000)
    assert store.get("grid")[0] == seq1  # not yet a second
    m.offer(tm.Offer(scan=_scan(11.0, gen=3), snapshot=_snap(), generation=3, now_ns=11 * S + 1))
    m.step(11 * S + 1)
    assert store.get("grid")[0] != seq1


def test_a_new_layer_withdraws_the_grid_and_drops_the_scan():
    store = MediaStore()
    m = _media(store)
    m.offer(tm.Offer(scan=_scan(10.0, gen=1), snapshot=_snap(), generation=1, now_ns=10 * S))
    m.step(10 * S)
    m.offer(tm.Offer(scan=None, snapshot=None, generation=2, now_ns=10 * S + 100_000_000))  # break: no scan yet
    m.step(10 * S + 100_000_000)
    assert store.get("scan") is None
    _, g = store.get("grid")
    assert g["head"].get("withdrawn") is True


def test_a_silent_lidar_drops_the_scan_after_a_second_and_withdraws_the_grid_after_three():
    store = MediaStore()
    m = _media(store)
    m.offer(tm.Offer(scan=_scan(10.0), snapshot=_snap(), generation=1, now_ns=10 * S))
    m.step(10 * S)
    m.offer(tm.Offer(scan=_scan(10.0), snapshot=_snap(), generation=1, now_ns=11 * S + 1))
    m.step(11 * S + 1)
    assert store.get("scan") is None and store.get("grid")[1]["head"].get("withdrawn") is not True
    m.offer(tm.Offer(scan=_scan(10.0), snapshot=_snap(), generation=1, now_ns=13 * S + 1))
    m.step(13 * S + 1)
    assert store.get("grid")[1]["head"].get("withdrawn") is True


def test_an_exception_turns_the_display_off_once_and_later_offers_do_nothing():
    store = MediaStore()
    m = _media(store)
    m.offer(tm.Offer(scan=_scan(10.0), snapshot=_snap(), generation=1, now_ns=10 * S))
    m.step(10 * S)
    bad = SimpleNamespace(state=None, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0)  # .T on None raises
    m.offer(tm.Offer(scan=_scan(11.5), snapshot=bad, generation=1, now_ns=11 * S + 500_000_000))
    m.step(11 * S + 500_000_000)
    assert m.off and store.get("scan") is None and store.get("grid")[1]["head"].get("withdrawn") is True
    ev = m.take_events()
    assert len(ev) == 1 and ev[0]["t"] == "display_off" and ev[0]["what"] == "scan_grid" and ev[0]["why"]
    m.offer(tm.Offer(scan=_scan(12.0), snapshot=_snap(), generation=1, now_ns=12 * S))
    m.step(12 * S)
    assert store.get("scan") is None and m.take_events() == []


def test_offer_never_waits_on_the_store_or_the_worker():
    store = MediaStore()
    m = _media(store)
    offers = [tm.Offer(scan=_scan(10.0 + k), snapshot=None, generation=1, now_ns=10 * S + k) for k in range(1000)]
    held, release = threading.Event(), threading.Event()

    def worker_holding_the_store():  # a worker stuck inside a put
        with store._lock:
            held.set()
            release.wait(5.0)

    def cycle():
        for o in offers:
            m.offer(o)

    w = threading.Thread(target=worker_holding_the_store, daemon=True)
    w.start()
    assert held.wait(1.0)
    try:
        c = threading.Thread(target=cycle, daemon=True)
        t0 = time.perf_counter()
        c.start()
        c.join(1.0)
        assert not c.is_alive(), "offer waited on the store's lock"
        assert time.perf_counter() - t0 < 0.05
    finally:
        release.set()
        w.join(1.0)
    assert m._slot.now_ns == 10 * S + 999  # the latest replaced the others


def test_the_worker_thread_packs_on_its_own_period_and_stops():
    store = MediaStore()
    m = _media(store)
    m.start(period_s=0.01)
    try:
        m.offer(tm.Offer(scan=_scan(time.monotonic()), snapshot=_snap(), generation=1, now_ns=time.monotonic_ns()))
        end = time.monotonic() + 2.0
        while store.get("scan") is None and time.monotonic() < end:
            time.sleep(0.01)
        assert store.get("scan") is not None
    finally:
        m.stop()
    assert not any(t.name == "teleop-console-media" and t.is_alive() for t in threading.enumerate())


def test_media_head_without_a_stamp_is_the_item_head():
    item = {"head": {"t": "grid", "x": 1}, "body": b""}
    assert media_head(item, 5) is item["head"]


def test_store_drop_removes_the_kind():
    store = MediaStore()
    store.put("scan", 1, {"head": {}, "body": b""})
    store.drop("scan")
    store.drop("scan")
    assert store.get("scan") is None


def test_the_welcome_offers_the_scan_and_the_grid_only_with_a_scan_permit():
    import teleop_bridge as tb

    plain, scan = tb.welcome(3)["capabilities"], tb.welcome(3, scan=True)["capabilities"]
    assert plain["media"] == {} and "chassis" not in plain
    assert scan["media"] == {"scan": {"max_hz": 10}, "grid": {"max_hz": 1}}
    assert scan["chassis"]["half_width_m"] > 0 and scan["teleop_video"] is False and scan["lift"] is False
