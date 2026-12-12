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


def test_the_welcome_declares_the_camera_only_when_it_opened_and_its_model_only_when_known():
    """Teleop console (b): camera_rgb is declared only for a camera that opened; camera_model (display only) only when
    the mount was read."""
    import teleop_bridge as tb

    model = {"width": 640, "height": 480, "fx": 600.0}
    none = tb.welcome(3, scan=True)["capabilities"]
    pic = tb.welcome(3, scan=True, camera={"width": 640, "model": None})["capabilities"]
    full = tb.welcome(3, camera={"width": 640, "model": model})["capabilities"]
    assert "camera_rgb" not in none["media"] and "camera_model" not in none
    assert pic["media"]["camera_rgb"] == {"max_hz": 10, "max_width": 640} and "camera_model" not in pic
    assert pic["media"]["scan"] == {"max_hz": 10}
    assert full["media"] == {"camera_rgb": {"max_hz": 10, "max_width": 640}} and full["camera_model"] == model


class _Rows:
    def __init__(self):
        self.rows = []

    def put_row(self, row):
        self.rows.append(row)


def _cam_bridge():
    shown = []
    return SimpleNamespace(epoch=1, start_notes=[], displays=shown, attach_display=shown.append), shown


def test_a_camera_that_does_not_open_starts_the_console_without_it_with_a_note_and_a_row():
    import teleop_bridge as tb
    import teleop_camera as tc

    def opener():
        raise tc.CameraUnavailable("open_timeout: 8 s")

    b, shown = _cam_bridge()
    rec = _Rows()
    assert tb.start_camera(b, MediaStore(), rec, opener=opener) == (None, None)
    assert shown == [] and b.start_notes == ["카메라 없음(open_timeout: 8 s) — 조종은 그대로"]
    assert [(r["t"], r["on"], r["why"]) for r in rec.rows] == [("camera", False, "open_timeout: 8 s")]


def test_an_opened_camera_is_attached_and_started_and_a_missing_model_is_a_note():
    import teleop_bridge as tb
    import teleop_camera as tc

    import teleop_depth as td

    store = MediaStore()
    display = tc.CameraDisplay(store, epoch=1)
    depth = td.DepthDisplay(store, epoch=1)
    opened = tc.OpenedCamera(display, hold=SimpleNamespace(close=lambda: None), width=640, model=None,
                             model_why="FeedRefused: mount_unmeasured", depth=depth)
    b, shown = _cam_bridge()
    rec = _Rows()
    try:
        got, close = tb.start_camera(b, store, rec, opener=lambda: opened)
        assert got is opened and close is not None
        assert shown == [display, depth] and display._thread.is_alive() and depth._thread.is_alive()  # noqa: SLF001
    finally:
        display.stop()
        depth.stop()
    assert b.start_notes == ["카메라 위치를 읽지 못해 화면 위 겹쳐 그리기 없음(FeedRefused: mount_unmeasured)"]
    assert rec.rows[0]["on"] is True and rec.rows[0]["width"] == 640 and rec.rows[0]["model"] is None
    assert rec.rows[0]["depth"] is True


def test_a_depth_picture_that_cannot_start_leaves_the_colour_picture_and_the_camera_on():
    """Codex plan review P2 (teleop console (d)): the depth display's own failure never closes the shared camera."""
    import teleop_bridge as tb
    import teleop_camera as tc
    import teleop_depth as td

    store = MediaStore()
    display = tc.CameraDisplay(store, epoch=1)
    depth = td.DepthDisplay(store, epoch=1)

    def no_thread(period_s=0.2):
        raise RuntimeError("can't start new thread")

    depth.start = no_thread
    closed = []
    owner = SimpleNamespace(depth_tap=depth.tap)
    hold = SimpleNamespace(close=lambda: closed.append(1), owner=owner)
    opened = tc.OpenedCamera(display, hold=hold, width=640, model={"m": 1}, model_why=None, depth=depth)
    b, shown = _cam_bridge()
    rec = _Rows()
    try:
        got, close = tb.start_camera(b, store, rec, opener=lambda: opened)
        assert got is opened and got.depth is None and shown == [display] and display._thread.is_alive()  # noqa: SLF001
    finally:
        display.stop()
    assert closed == [] and owner.depth_tap is None
    assert b.start_notes == ["깊이 화면 없음(RuntimeError: can't start new thread) — 조종은 그대로"]
    assert rec.rows[0]["on"] is True and rec.rows[0]["depth"] is False


def test_the_welcome_declares_the_depth_only_when_its_display_started():
    import teleop_bridge as tb
    import teleop_depth as td

    without = tb.welcome(3, camera={"width": 640, "model": None, "depth": False})["capabilities"]["media"]
    with_ = tb.welcome(3, camera={"width": 640, "model": None, "depth": True})["capabilities"]["media"]
    assert "camera_depth" not in without
    assert with_["camera_depth"] == {"max_hz": 5, "range_m": [0.2, 4.0], "colours": [list(c) for c in td.STOPS]}


def test_a_worker_that_cannot_start_closes_the_camera_and_starts_the_console_without_it():
    """Codex camera b r1 P2: an opened camera whose worker thread fails to start is closed here (its lock let go),
    never left for a shutdown step that would not know it."""
    import teleop_bridge as tb
    import teleop_camera as tc

    class Hold:
        closed = False

        def close(self):
            Hold.closed = True

    display = tc.CameraDisplay(MediaStore(), epoch=1)

    def no_thread(period_s=0.1):
        raise RuntimeError("can't start new thread")

    display.start = no_thread
    opened = tc.OpenedCamera(display, hold=Hold(), width=640, model=None, model_why=None)
    b, shown = _cam_bridge()
    rec = _Rows()
    assert tb.start_camera(b, MediaStore(), rec, opener=lambda: opened) == (None, None)
    assert Hold.closed and shown == [] and b.start_notes == ["카메라 없음(RuntimeError: can't start new thread) — 조종은 그대로"]
    assert rec.rows[0]["on"] is False



def test_a_camera_past_its_deadline_is_closed_by_the_session_cleanup():
    import teleop_bridge as tb
    import teleop_camera as tc

    late = tc.LateOpen()
    closed = []
    late.keep(SimpleNamespace(close=lambda: closed.append(1)))

    def opener():
        raise tc.CameraUnavailable("open_timeout: 8 s", late=late)

    b, _shown = _cam_bridge()
    got, close = tb.start_camera(b, MediaStore(), _Rows(), opener=opener)
    assert got is None and closed == []
    close()
    assert closed == [1]


def test_the_welcome_opens_the_lift_only_for_a_degrade_session():
    # hardware-day review item 6: the real truck's R1/L1 lift, DEGRADE sessions only (the bridge passes its degrade)
    import teleop_bridge as tb

    assert tb.welcome(1)["capabilities"]["lift"] is False
    assert tb.welcome(1, lift=True)["capabilities"]["lift"] is True


def test_colour_silent_after_a_reset_declares_no_colour_picture_but_keeps_the_depth():
    """#27 (Codex r2 P2-6): the colour stayed silent after the open's reset -- no camera_rgb, the depth picture stays."""
    import teleop_bridge as tb

    caps = tb.welcome(3, camera={"width": 640, "model": None, "depth": True, "rgb": False})["capabilities"]
    assert "camera_rgb" not in caps["media"] and "camera_depth" in caps["media"]
    assert tb.video_switch(False, None, None, 1.0)[0] is None  # no colour: no video teleop


def test_colour_silent_after_the_reset_starts_only_the_depth_picture_and_says_so():
    """#27 (Codex r3 P2-3): the colour display is neither started nor attached and its tap removed -- a late colour
    frame is never published; the depth picture and the note go on."""
    import teleop_bridge as tb
    import teleop_camera as tc
    import teleop_depth as td

    store = MediaStore()
    display = tc.CameraDisplay(store, epoch=1)
    depth = td.DepthDisplay(store, epoch=1)
    owner = SimpleNamespace(color_tap=display.tap, depth_tap=depth.tap)
    opened = tc.OpenedCamera(display, hold=SimpleNamespace(close=lambda: None, owner=owner), width=640,
                             model={"m": 1}, model_why=None, depth=depth,
                             reset={"missing": ["color"], "still_missing": ["color"], "gone_s": 0.5, "back_s": 3})
    b, shown = _cam_bridge()
    rec = _Rows()
    try:
        got, close = tb.start_camera(b, store, rec, opener=lambda: opened)
        assert got is opened and shown == [depth] and display._thread is None and owner.color_tap is None  # noqa: SLF001
    finally:
        depth.stop()
    assert b.start_notes == ["카메라 재설정 1회(첫 표본 없음: color) — 아직 없음: color"]
    assert rec.rows[0]["reset"]["still_missing"] == ["color"]


def test_a_scan_carries_its_number_stamp_and_odometry_origin_and_a_repost_keeps_its_number():
    """Autonomous survey v6 PR-4a: the head's ``scan_id`` (one per scan, kept when the same scan is placed again under
    a new view -- Codex PR-4a r1 P3), ``stamp_s`` (the acquisition time) and ``odom_pose`` (the laser origin in
    odometry whatever the view)."""
    store = MediaStore()
    m = _media(store)
    m._put_scan(_scan(100.0), 100_100_000_000)
    _, a = store.get("scan")
    m.view = ("map", "slam", 3, (5.0, 0.0, math.pi / 2), 0)
    m._put_scan(_scan(100.0), 100_200_000_000)  # the same scan under a map placement
    _, b = store.get("scan")
    m._put_scan(_scan(100.1), 100_300_000_000)
    _, c = store.get("scan")
    ha, hb, hc = a["head"], b["head"], c["head"]
    assert (ha["scan_id"], hb["scan_id"], hc["scan_id"]) == (1, 1, 2)
    assert ha["stamp_s"] == hb["stamp_s"] == 100.0 and hc["stamp_s"] == 100.1
    # x 1.0 + 0.40, y 2.0 + 0.05, yaw 0 + 90 deg: the odometry origin, the same under the map view
    assert ha["odom_pose"] == hb["odom_pose"] == ha["pose"]
    assert ha["odom_pose"]["x_m"] == 1.4 and ha["odom_pose"]["y_m"] == 2.05
    assert hb["frame"] == "map" and hb["pose"] != hb["odom_pose"]
