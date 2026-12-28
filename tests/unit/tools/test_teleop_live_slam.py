"""Teleop console f-2: the live SLAM path (tools/teleop_slam.LiveSlam) on the integration ``FakeBridge`` over a real
Unix socket, a stand-in child launcher, a stand-in SDK feed and a stand-in odometry (plan
2026-12-07-teleop-console-site-map, f-2). Not slam_toolbox: the fake answers every scan with the correction its hello
pose implies."""

from __future__ import annotations

import socket
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))

import teleop_slam as ts  # noqa: E402
from fake_slam_bridge import FakeBridge  # noqa: E402

from forklift_core.localization.slam_pose import compose  # noqa: E402
from forklift_core.localization.slam_real_scan import SlamScanIn  # noqa: E402

OFFSET = 0.3
PLACE = (2.0, 1.0, 0.5)  # (c)'s start placement: map <- permit odometry
SITE = SimpleNamespace(map_id="m" * 16, registration_id="r" * 32, start_pose=(0.0, 0.0, 0.0))


class Steps:
    """Stand-in for survey_build.OdomSteps: the STATE carries its rear pose and continuity."""

    def advance(self, sample, conn):
        st = sample.state
        return SimpleNamespace(pose=st.pose), st.cont, None

    def entry(self, state, step, hi_s, delay_b, continuous):
        return (hi_s - 0.005, hi_s, tuple(step.pose), bool(continuous), True, True, True)


class Child:
    def __init__(self, ready, after=0):
        self.ready, self.after, self.polls, self.closed = ready, after, 0, None

    def poll_ready(self):
        self.polls += 1
        return self.ready if self.polls > self.after else None

    def close(self, wait_s=None):
        self.closed = {"rc": 0, "close": {"ok": True, "container_left": False}, "timeout": False}
        return self.closed


class Feed:
    def __init__(self):
        self.waiting, self.closed = [], False

    def poll(self):
        out, self.waiting = self.waiting, []
        return out

    def close(self):
        self.closed = True


def _scan(i, stamp_ns):
    a = np.linspace(-1.0, 1.0, 9)
    return SlamScanIn(key=(1, 1, i), gen=(1, 1), stamp_ns=stamp_ns, flo_ns=stamp_ns - 1_000_000,
                      fhi_ns=stamp_ns + 1_000_000, measured=True, angles=a, ranges=np.full(9, 2.0),
                      self_hit=np.zeros(9, bool), range_min=0.1, range_max=10.0)


class Rig:
    def __init__(self, tmp_path, *, child=None, bridge_kw=None, view=None, slam_kw=None):
        self.path = str(tmp_path / "slam.sock")
        self.bridge = FakeBridge(self.path, **(bridge_kw or {}))
        self.bridge.start()
        self.child = child or Child({"ok": True, "socket": self.path, "map_id": SITE.map_id})
        self.feed = Feed()
        self.media = SimpleNamespace(site=SITE, view=view or ("map", "start_odometry", 1, PLACE, 0),
                                     rear_offset_m=OFFSET)
        self.inputs = ts.SlamInputs()
        self.rows = []
        self.t0 = time.monotonic_ns()
        kw = {"rear_offset_m": OFFSET, **(slam_kw or {})}
        self.slam = ts.LiveSlam(inputs=self.inputs, media=self.media, steps=Steps(), start_ns=self.t0,
                                launch=lambda site: self.child, connect=self._connect, feed_open=lambda: self.feed,
                                record=self.rows.append, **kw)
        self.pose = (0.4, -0.2, 0.1)
        self.cont = True
        self.n = 0

    def _connect(self, path):
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.connect(path)
        return s

    def tick(self, scan=True, restarts=0, state=True):
        now = time.monotonic_ns()
        if state:
            st = SimpleNamespace(pose=self.pose, cont=self.cont, boot_id=1)
            self.inputs.put_state(SimpleNamespace(host_ns=now, state=st), delay_b=0.005, conn=1,
                                  permit_rear=self.pose, restarts=restarts)
        if scan and self.n % 3 == 0:
            self.feed.waiting.append(_scan(self.n, now - 25_000_000))
        self.n += 1
        self.slam.step(time.monotonic_ns())
        time.sleep(0.01)

    def until(self, cond, s=10.0, **kw):
        end = time.monotonic() + s
        while time.monotonic() < end and not cond():
            self.tick(**kw)
        return cond()

    def close(self):
        self.bridge.closing()
        self.slam.stop()
        self.bridge.stop()


@pytest.fixture
def rig(tmp_path):
    made = []

    def make(**kw):
        r = Rig(tmp_path, **kw)
        made.append(r)
        return r

    yield make
    for r in made:
        r.close()


def test_the_truck_standing_at_cs_placement_localizes_and_the_view_carries_slams_map_pose(rig):
    r = rig()
    assert r.until(lambda: r.slam.status["state"] == "localized"), r.slam.status
    place, received_ns, restarts = r.slam.published
    # the fake's correction puts base_link at the hello pose: (c)'s placement of the standing truck
    assert np.allclose(compose(place, r.pose), compose(PLACE, r.pose), atol=1e-9) and restarts == 0
    assert r.bridge.error is None
    kinds = [row["t"] for row in r.rows]
    assert kinds.index("slam_bridge_ready") < kinds.index("slam_hello")


def test_the_rear_offset_and_the_laser_come_from_the_loaded_site_at_the_launch(rig):
    """The console's start path never reads the chassis (Codex (c) impl r1 P2-1): the loader child's rear offset."""
    from forklift_core.localization.slam_real_scan import base_from_laser

    mount = (0.12, -0.01, 0.25, 0.05)
    r = rig(slam_kw={"rear_offset_m": None, "lidar_mount": mount},
            bridge_kw={"map_id": SITE.map_id, "laser": base_from_laser(mount, OFFSET)})  # the bridge compares it
    r.media.rear_offset_m = None
    r.media.site = None
    r.tick()
    assert r.slam.rear_offset_m is None
    r.media.rear_offset_m, r.media.site = OFFSET, SITE  # the loader attaches the offset, then the map
    assert r.until(lambda: r.slam.status["state"] == "localized"), r.slam.status
    assert r.slam.rear_offset_m == OFFSET
    assert r.slam.base_from_laser == pytest.approx(base_from_laser(mount, OFFSET))


def test_a_map_made_with_the_laser_turned_otherwise_goes_on_being_localized_on(rig, tmp_path):
    """The mount corrected after the map was made: the bridge runs on the map's own (Codex 2026-12-29)."""
    import json

    from forklift_core.localization.slam_real_scan import base_from_laser

    was, now = (0.12, -0.01, 0.25, 3.14159), (0.12, -0.01, 0.25, 3.12065)
    then = base_from_laser(was, OFFSET)
    (tmp_path / "bundle").mkdir()
    (tmp_path / "bundle" / "manifest.json").write_text(json.dumps({"settings": {"laser_xyz_yaw": list(then)}}))
    path = str(tmp_path / "slam.sock")
    r = rig(slam_kw={"lidar_mount": now}, bridge_kw={"map_id": SITE.map_id, "laser": then},
            child=Child({"ok": True, "socket": path, "map_id": SITE.map_id, "bundle": str(tmp_path / "bundle")}))
    assert r.until(lambda: r.slam.status["state"] == "localized"), r.slam.status
    assert np.allclose(compose(r.slam.published[0], r.pose), compose(PLACE, r.pose), atol=1e-6)


def test_a_break_before_the_start_is_judged_does_not_keep_the_live_view_broken(rig):
    r = rig()
    r.inputs.put_break("hold")  # before the start: the stillness starts again, the flag is cleared once judged
    assert r.inputs.broken
    assert r.until(lambda: r.slam.status["state"] == "localized"), r.slam.status
    assert r.inputs.broken is False


def test_more_than_the_queue_holds_before_the_child_is_ready_is_no_break(rig):
    """The thread drains the queue while the child starts (plan review r1 P2-1)."""
    r = rig(child=None)
    r.child.after = 700  # 700 passes with STATEs before the ready line: past the 512-item queue
    for _ in range(700):
        st = SimpleNamespace(pose=r.pose, cont=True, boot_id=1)
        r.inputs.put_state(SimpleNamespace(host_ns=time.monotonic_ns(), state=st), delay_b=0.005, conn=1,
                           permit_rear=r.pose, restarts=0)
        r.slam.step(time.monotonic_ns())
    assert r.slam.status["state"] == "starting"
    assert r.until(lambda: r.slam.status["state"] == "localized"), r.slam.status


def test_no_hello_until_the_truck_has_stood_still(rig):
    r = rig()
    r.until(lambda: r.slam.status.get("why") == "hold_still", s=2.0)
    for i in range(30):  # creeping: never still for a second
        r.pose = (0.4 + 0.02 * i, -0.2, 0.1)
        r.tick(scan=False)
    assert r.slam.source is None and r.slam.status == {"state": "starting", "why": "hold_still"}
    assert r.until(lambda: r.slam.status["state"] == "localized")


def test_a_move_during_the_start_check_that_comes_back_still_ends_it(rig):
    r = rig(bridge_kw={"reply_delay_s": 0.05})
    assert r.until(lambda: r.slam.source is not None)
    home = r.pose
    r.pose = (home[0] + 0.05, home[1], home[2])
    r.tick(scan=False)
    r.pose = home
    assert r.until(lambda: r.slam.status["state"] == "off")
    assert r.slam.status == {"state": "off", "why": "moved_during_start"} and r.slam.published is None


def test_a_start_the_bridge_does_not_localize_is_off(rig):
    r = rig(bridge_kw={"start_end": "not_localized"})
    assert r.until(lambda: r.slam.status["state"] == "off")
    assert r.slam.status["why"] == "start_not_localized"


def test_a_ready_after_the_states_stopped_is_not_adopted(rig):
    """plan review r2 P2-1: STATEs that stop arriving latch nothing."""
    r = rig()
    assert r.until(lambda: r.slam.source is not None and r.slam.source.target["start_scans"] >= 6)
    r.bridge.hold_replies()
    for _ in range(3):
        r.tick(scan=True)
    time.sleep(0.4)  # no STATE for longer than 0.2 s
    r.bridge.release_replies()
    assert r.until(lambda: r.slam.status["state"] == "off", state=False)
    assert r.slam.status["why"] == "no_state_at_ready"


@pytest.mark.parametrize("how", ["marker", "gap", "restart", "not_continuous"])
def test_any_break_after_the_start_ends_slam_for_the_session(rig, how):
    r = rig()
    assert r.until(lambda: r.slam.status["state"] == "localized")
    if how == "marker":
        r.inputs.put_break("hold")
        r.tick()
    elif how == "gap":
        r.inputs._seq += 1  # an item the full queue dropped
        r.tick()
    elif how == "restart":
        r.tick(restarts=1)
    else:
        r.cont = False
        r.tick()
    assert r.slam.status == {"state": "off", "why": "input_break"} and r.slam.published is None


def test_a_break_while_the_replies_are_read_publishes_no_place(rig):
    """f-2 impl review r2 P2-1: a disconnect between the queue's drain and the replies: no new place goes out."""
    r = rig()
    assert r.until(lambda: r.slam.status["state"] == "localized"), r.slam.status
    src = r.slam.source
    real = src.replies
    hit = []

    def replies(now):
        got = real(now)
        if any(it[0].status == "processed" for it in got) and not hit:
            hit.append(r.slam.published)
            r.inputs.put_break("disconnect")  # the cycle thread, while this pass reads the replies
        return got

    src.replies = replies
    assert r.until(lambda: hit, s=5)
    assert r.slam.status == {"state": "off", "why": "input_break"} and r.slam.published is None


def test_scans_that_stop_coming_turn_the_view_lost_and_a_fresh_reply_brings_it_back(rig):
    """No scan, no reply: stale after 1 s (a reply held past 1 s is the source's own fatal, REPLY_WAIT_S)."""
    r = rig()
    assert r.until(lambda: r.slam.status["state"] == "localized")
    assert r.until(lambda: r.slam.status["state"] == "lost", s=3.0, scan=False)
    assert r.slam.status["why"] == "stale"
    assert r.until(lambda: r.slam.status["state"] == "localized", s=3.0)


def test_a_reply_held_past_its_deadline_ends_slam_not_teleop(rig):
    r = rig()
    assert r.until(lambda: r.slam.status["state"] == "localized")
    r.bridge.hold_replies()
    assert r.until(lambda: r.slam.status["state"] == "off", s=4.0)
    assert r.slam.status["why"] == "source_fatal" and r.slam.published is None
    assert any(row["t"] == "slam_error" for row in r.rows)


@pytest.mark.parametrize("ready, why", [
    ({"ok": False, "reason": "slam_launch:site_changed"}, "site_changed"),
    ({"ok": False, "reason": "slam_launch:busy:1 x"}, "launch:slam_launch:busy:1 x"),
])
def test_a_child_that_refuses_turns_only_slam_off(rig, ready, why):
    r = rig(child=Child(ready))
    assert r.until(lambda: r.slam.status["state"] == "off", s=2.0)
    assert r.slam.status["why"] == why and r.slam.source is None


def test_the_close_shuts_the_sockets_then_the_child_and_writes_one_row(rig):
    r = rig()
    assert r.until(lambda: r.slam.status["state"] == "localized")
    r.bridge.closing()
    res = r.slam.stop()
    assert r.feed.closed and r.child.closed is not None
    assert res["child"]["close"]["container_left"] is False and res["replies"] > 0
    assert r.rows[-1]["t"] == "slam_close"


@pytest.mark.parametrize("which, why", [("connect", "bridge_connect"), ("feed", "no_sdk_socket")])
def test_a_socket_that_cannot_be_reached_or_bound_turns_only_slam_off(rig, which, why):
    r = rig()

    def refuse(*_):
        raise OSError("address in use")

    if which == "connect":
        r.slam._connect = refuse
    else:
        r.slam._feed_open = refuse
    assert r.until(lambda: r.slam.status["state"] == "off", s=3)
    assert r.slam.status == {"state": "off", "why": why}
    assert any(row["t"] == "slam_error" for row in r.rows)


def test_a_session_whose_map_never_loads_never_launches(rig):
    r = rig()
    r.media.site = None
    for _ in range(20):
        r.tick()
    assert r.child.polls == 0 and r.slam.status == {"state": "starting", "why": None}


def test_an_exception_inside_turns_slam_off_never_raises(rig):
    r = rig()
    r.slam.steps = None  # anything raising in the pass
    r.tick()
    assert r.slam.status == {"state": "off", "why": "internal"}
    assert r.rows[-1]["t"] == "slam_pose"


# --- ChildBridge: the real child process, a stand-in script ---------------------------------------------------------
CHILD = """
import json, signal, sys, time
mode = sys.argv[1]
def term(*_):
    time.sleep(float(sys.argv[2]) if len(sys.argv) > 2 else 0)
    print(json.dumps({"close": {"ok": True, "container_left": False}}), flush=True)
    sys.exit(0)
signal.signal(signal.SIGTERM, term)
print("up", file=sys.stderr, flush=True)
if mode == "refuse":
    print(json.dumps({"ok": False, "reason": "slam_launch:site_changed"}), flush=True)
    sys.exit(2)
if mode == "silent_exit":
    sys.exit(4)
time.sleep(0.3)
if mode == "ready":
    print(json.dumps({"ok": True, "socket": "/x/slam.sock"}), flush=True)
while True:
    time.sleep(0.05)
"""


def _child(tmp_path, *args):
    script = tmp_path / "child.py"
    script.write_text(CHILD)
    return ts.ChildBridge([sys.executable, str(script), *args], stderr_path=tmp_path / "err")


def test_the_child_s_ready_line_is_read_without_blocking_then_its_close_line(tmp_path):
    c = _child(tmp_path, "ready")
    t0 = time.monotonic()
    assert c.poll_ready() is None and time.monotonic() - t0 < 0.1  # still starting: no wait
    end = time.monotonic() + 5
    ready = None
    while ready is None and time.monotonic() < end:
        ready = c.poll_ready()
        time.sleep(0.02)
    assert ready == {"ok": True, "socket": "/x/slam.sock"}
    res = c.close()
    assert res == {"rc": 0, "close": {"ok": True, "container_left": False}, "timeout": False}


@pytest.mark.parametrize("mode, reason", [("refuse", "slam_launch:site_changed"),
                                          ("silent_exit", "slam_launch:child_exited:4")])
def test_a_child_that_exits_gives_its_refusal_or_ours(tmp_path, mode, reason):
    c = _child(tmp_path, mode)
    end = time.monotonic() + 5
    ready = None
    while ready is None and time.monotonic() < end:
        ready = c.poll_ready()
        time.sleep(0.02)
    assert ready["ok"] is False and ready["reason"] == reason
    c.close()


@pytest.mark.parametrize("mode, expect_s", [("starting", "start"), ("ready", "up")])
def test_the_close_wait_is_the_start_s_while_starting_and_the_up_s_once_ready(tmp_path, monkeypatch, mode, expect_s):
    """plan review r2 P2-3: a docker call in progress and the failed start's cleanup take longer than a close."""
    monkeypatch.setattr(ts, "CHILD_START_CLOSE_S", 0.4 if expect_s == "start" else 20.0)
    monkeypatch.setattr(ts, "CHILD_CLOSE_S", 0.4 if expect_s == "up" else 20.0)
    c = _child(tmp_path, mode, "30")  # never closes within the test: the wait chosen is what times out
    end = time.monotonic() + 5
    while b"up" not in (tmp_path / "err").read_bytes() and time.monotonic() < end:  # its SIGTERM handler is set
        time.sleep(0.02)
    if mode == "ready":
        while c.poll_ready() is None and time.monotonic() < end:
            time.sleep(0.02)
    t0 = time.monotonic()
    res = c.close()
    assert res["timeout"] is True and time.monotonic() - t0 < 5


def test_a_child_that_outlives_its_close_wait_is_killed_and_says_so(tmp_path):
    c = _child(tmp_path, "ready", "30")
    end = time.monotonic() + 5
    while c.poll_ready() is None and time.monotonic() < end:
        time.sleep(0.02)
    res = c.close(wait_s=0.5)
    assert res["timeout"] is True and res["close"] is None
