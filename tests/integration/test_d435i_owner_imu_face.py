"""tools/d435i_owner.py 5b-2a (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1, 2.3): the owner's IMU face --
a consumer attached to an owner its holder started and closes -- the lock-free loss probe both judges read, the
per-stream receipt counters and the facts the fingerprint was computed from."""

from __future__ import annotations

import sys
import threading
from pathlib import Path

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
import d435i_owner as own  # noqa: E402
from test_d435i_owner import MotionFrame  # noqa: E402
from test_d435i_owner_ring import (REPO as _R, Clock, depth_cfg_bound, make_owner, owner_cfg, rig,  # noqa: E402
                                   stream)
from test_depth_device import Frame, Profile  # noqa: E402

from forklift_core.sensors import camera_owner_cfg as co  # noqa: E402
from forklift_core.sensors.depth_cfg import load_depth_config  # noqa: E402

REMOVED = type("info", (), {"was_removed": lambda self, d: True})()


class GyroFrame(MotionFrame):
    def get_profile(self):
        return Profile("stream.gyro", "format.motion_xyz32f", fps=200)


def approved(tmp_path):
    """An owner on a capture camera_owner.yaml approves (depth and colour bounds set): its windows carry tokens."""
    rs, stereo, motion, rgb = rig()
    probe = make_owner(rs, Clock())
    probe.start()
    profile, capture = probe.profile_sha256, probe.depth_capture()
    probe.close()
    dcfg = depth_cfg_bound(tmp_path, capture)
    raw = yaml.safe_load((REPO / "config/real/camera_owner.yaml").read_text())
    raw["concurrent_applies_to"] = {"profile_sha256": profile, "depth_timing_sha256": co.depth_timing_sha256(dcfg)}
    raw["color"]["timing"].update({"delay_bound_s": 0.03, "basis": "engineering", "decision_id": "c",
                                   "basis_doc": "c.md", "applies_to": {"profile_sha256": profile}})
    clock = Clock()
    o = make_owner(rs, clock, depth_cfg=dcfg, cam=co.camera_owner_from(raw))
    o.start()
    stream(stereo, rgb, clock)
    w = o.ring.window(0, clock.t, 1, clock.t)
    assert w is not None
    return o, stereo, motion, rgb, clock, w.token


# --- the face attaches; the holder starts and closes ----------------------------------------------------------------


def test_the_face_hands_accel_and_gyro_to_the_attached_consumer_only_while_attached():
    rs, stereo, motion, rgb = rig()
    o = make_owner(rs, Clock())
    o.start()
    got = []
    face = o.imu_face()
    face.start(lambda *a: got.append(a))
    motion.cb(MotionFrame(0))
    motion.cb(GyroFrame(1))
    assert [g[0] for g in got] == ["a", "g"] and got[0][4] == pytest.approx((0.0, -9.2, -3.4))
    face.stop()
    motion.cb(MotionFrame(2))
    assert len(got) == 2
    o.close()


def test_the_face_needs_a_started_owner_and_takes_one_consumer():
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    with pytest.raises(RuntimeError, match="not started"):
        o.imu_face().start(lambda *a: None)
    o.start()
    o.imu_face().start(lambda *a: None)
    with pytest.raises(RuntimeError, match="attached"):
        o.imu_face().start(lambda *a: None)
    o.close()


def test_detaching_never_closes_the_owner_or_its_ring():
    """C7 refusing the IMU stops the face; the ring stays for its other consumer (Codex plan round 1 P2-4)."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    face = o.imu_face()
    face.start(lambda *a: None)
    face.stop()
    stream(stereo, rgb, clock, frames=2)
    assert o.ring.final is None and o.ring.counts["frames"] == 4
    assert ("stop",) not in motion.events
    o.close()


def test_the_face_profile_names_the_owner_capture():
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    o.start()
    info = o.imu_face().profile_info()
    assert info["actual"]["accel_hz"] == 200
    assert info["owner"] == {"serial": "SN1", "profile_sha256": o.profile_sha256, "approvable": o.approvable}
    o.close()


# --- loss: the probe first, then every party ------------------------------------------------------------------------


def test_the_face_reads_the_owners_loss_probe():
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    o.start()
    face = o.imu_face()
    assert face.loss_probe() is None
    rs.context.cb(REMOVED)
    assert face.loss_probe() == "device_removed"
    o.close()


def test_a_face_attached_to_a_lost_owner_is_told_at_once():
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    o.start()
    rs.context.cb(REMOVED)
    lost = []
    o.imu_face().start(lambda *a: None, on_lost=lost.append)
    assert lost == ["device_removed"] and o.loss_probe() == "device_removed"


def test_a_raising_loss_consumer_still_ends_the_ring():
    rs, stereo, motion, rgb = rig()
    o = make_owner(rs, Clock())
    o.start()

    def bad(why):
        raise ValueError("consumer")

    o.imu_face().start(lambda *a: None, on_lost=bad)
    rs.context.cb(REMOVED)
    assert o.ring.final == "lost:device_removed"
    o.close()


def test_a_consumer_detached_between_the_probe_and_the_notice_is_still_told(monkeypatch):
    """Codex 5b-2a round 2 P2: the face stopped after the probe was set but before the loss read the consumer -- the
    detach itself tells the consumer it removes, so a reported loss never ends a record without its lost row."""
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    o.start()
    lost = []
    face = o.imu_face()
    face.start(lambda *a: None, on_lost=lost.append)
    real = o._loss_time
    monkeypatch.setattr(o, "_loss_time", lambda: (face.stop(), real())[1])
    rs.context.cb(REMOVED)
    assert lost == ["device_removed"]
    o.close()


def test_a_detach_without_a_loss_tells_nothing():
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    o.start()
    lost = []
    face = o.imu_face()
    face.start(lambda *a: None, on_lost=lost.append)
    face.stop()
    rs.context.cb(REMOVED)
    assert lost == []
    o.close()


def test_no_sample_is_handed_over_once_the_probe_is_set():
    rs, stereo, motion, rgb = rig()
    o = make_owner(rs, Clock())
    o.start()
    got = []
    o.imu_face().start(lambda *a: got.append(a))
    o._lost_flag = "device_removed"  # the probe set, the rest of the loss path not yet run
    motion.cb(MotionFrame(0))
    assert got == []


def test_a_commit_is_refused_while_the_imu_loss_notice_is_still_blocked(tmp_path):
    o, stereo, motion, rgb, clock, token = approved(tmp_path)
    entered, release = threading.Event(), threading.Event()

    def slow_lost(why):
        entered.set()
        release.wait(5)

    o.imu_face().start(lambda *a: None, on_lost=slow_lost)
    loss = threading.Thread(target=rs_removed, args=(o,))
    loss.start()
    assert entered.wait(5)
    committed = []
    assert o.ring.commit_if_valid(token, clock.t, lambda: committed.append(1)) is False and committed == []
    release.set()
    loss.join(5)
    o.close()


def test_a_commit_is_refused_while_a_sample_holds_the_owner_guard(tmp_path):
    o, stereo, motion, rgb, clock, token = approved(tmp_path)
    inside, release = threading.Event(), threading.Event()
    told = []

    def slow_sample(*a):
        inside.set()
        release.wait(5)

    o.imu_face().start(slow_sample, on_lost=told.append)
    sampler = threading.Thread(target=motion.cb, args=(MotionFrame(0),))
    sampler.start()
    assert inside.wait(5)
    loss = threading.Thread(target=rs_removed, args=(o,))
    loss.start()
    loss.join(0.5)
    committed = []
    assert o.ring.commit_if_valid(token, clock.t, lambda: committed.append(1)) is False and committed == []
    assert told == ["device_removed"]  # told before the owner guard is free
    release.set()
    sampler.join(5)
    loss.join(5)
    o.close()


def test_a_commit_is_refused_while_the_ring_queue_lock_is_held(tmp_path):
    o, stereo, motion, rgb, clock, token = approved(tmp_path)
    told = []
    o.imu_face().start(lambda *a: None, on_lost=told.append)
    with o.ring._queue_lock:
        loss = threading.Thread(target=rs_removed, args=(o,))
        loss.start()
        loss.join(0.5)
        assert told == ["device_removed"]  # the IMU notice waits on no ring lock
        committed = []  # asked while the queue lock is still held: answered from the probe, without waiting
        assert o.ring.commit_if_valid(token, clock.t, lambda: committed.append(1)) is False and committed == []
        assert o.ring.still_valid(token, clock.t) is False
    loss.join(5)
    o.close()


def test_a_loss_while_the_ring_is_being_published_is_not_missed(monkeypatch):
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    real_ring = own.FrameRing

    def ring_then_loss(*a, **kw):
        ring = real_ring(*a, **kw)
        # the loss thread set the flag and was preempted before anything else: only the flag carries it
        o._lost_flag = "device_removed"
        return ring

    monkeypatch.setattr(own, "FrameRing", ring_then_loss)
    o.start()
    assert o._lost is None and o.ring.final == "lost:device_removed"  # the build read the flag after publishing
    o.close()


def test_the_holder_owns_the_device_it_locked_even_if_the_list_changes():
    """Codex 5b-2a review round 1 P2: the device object locked is the one opened -- no second enumeration."""
    rs, stereo, motion, rgb = rig()
    other = type("Dev", (), {"get_info": lambda self, k: "SN2" if k == "camera_info.serial_number" else "x",
                             "query_sensors": lambda self: []})()
    calls = []

    class Ctx(rs.context):
        def query_devices(self):
            calls.append(1)
            return [rs.dev, other] if len(calls) == 1 else [other, rs.dev]

    rs.context = Ctx
    hold = own.hold_d435i(load_depth_config(), owner_cfg(), rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                          now_ns=Clock(), host_id="m" * 32, image_id="img")
    assert hold.owner.serial == "SN1" and hold.owner.src.dev is rs.dev
    hold.close()


def test_without_camera_owner_yaml_depth_receipts_are_still_counted():
    rs, stereo, motion, rgb = rig()
    hold = own.hold_d435i(load_depth_config(), None, rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                          now_ns=Clock())
    hold.start()
    stereo.cb(Frame(0, np.zeros((4, 4), np.uint16)))
    stereo.cb(Frame(1, np.zeros((4, 4), np.uint16)))
    assert hold.owner.stream_counts()["depth"]["frames"] == 2
    hold.close()


def rs_removed(o):
    o.src.rs.context.cb(REMOVED)


# --- what an approval needs to see ----------------------------------------------------------------------------------


@pytest.mark.parametrize("field", ["serial", "firmware", "usb", "backend"])
def test_a_capture_with_an_unknown_device_fact_cannot_be_approved(monkeypatch, field):
    """Codex plan round 2 P1: a fingerprint over an unknown USB or backend matches whatever was plugged in."""
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    real = o.src.depth_profile_info

    def info():
        out = real()
        out["capture"] = dict(out["capture"], **{field: None})
        return out

    monkeypatch.setattr(o.src, "depth_profile_info", info)
    o.start()
    assert o.approvable is False and o.ring._streams["depth"].bound_ns is None
    o.close()


def test_the_facts_kept_are_the_ones_fingerprinted():
    rs, *_ = rig()
    o = make_owner(rs, Clock())
    o.start()
    assert co.profile_sha256(o.facts) == o.profile_sha256 and o.facts["device"]["serial"] == "SN1"
    o.close()


def test_each_ring_stream_counts_its_own_receipts():
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    stream(stereo, rgb, clock, frames=3)
    stereo.cb(Frame(9, np.zeros((4, 4), np.uint16)))
    s = o.stream_counts()
    assert s["depth"]["frames"] == 4 and s["color"]["frames"] == 3
    assert s["depth"]["last_t1_ns"] == clock.t and s["color"]["last_t1_ns"] < clock.t
    o.close()


# --- camera_owner.yaml color.enabled --------------------------------------------------------------------------------


def _raw():
    return yaml.safe_load((_R / "config/real/camera_owner.yaml").read_text())


def test_colour_enabled_is_read_and_absent_means_off():
    raw = _raw()
    assert co.camera_owner_from(raw).color_enabled is False  # the shipped file
    raw["color"]["enabled"] = True
    assert co.camera_owner_from(raw).color_enabled is True
    raw["color"].pop("enabled")
    assert co.camera_owner_from(raw).color_enabled is False  # a 5b-1 file still loads


def test_colour_enabled_must_be_a_bool():
    raw = _raw()
    raw["color"]["enabled"] = "yes"
    with pytest.raises(ValueError, match="color.enabled"):
        co.camera_owner_from(raw)
    raw["color"]["enabled"] = 1
    with pytest.raises(ValueError, match="color.enabled"):
        co.camera_owner_from(raw)


# --- the holder: lock by serial, construct, start, close-then-release -----------------------------------------------


def test_the_holder_locks_the_serial_before_the_owner_writes_and_releases_after_close():
    from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

    rs, stereo, motion, rgb = rig()
    hold = own.hold_d435i(load_depth_config(), owner_cfg(), rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                          now_ns=Clock(), host_id="m" * 32, image_id="img")
    with pytest.raises(CameraBusy):
        DeviceLock("SN1").acquire()
    assert stereo.opts == {} and motion.opts == {}  # nothing written before the start
    hold.start()
    assert hold.owner.ring is not None
    hold.close()
    DeviceLock("SN1").acquire().release()  # free again


def test_the_holder_keeps_the_lock_when_the_close_fails(monkeypatch):
    from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

    rs, *_ = rig()
    hold = own.hold_d435i(load_depth_config(), owner_cfg(), rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                          now_ns=Clock(), host_id="m" * 32, image_id="img")
    hold.start()
    monkeypatch.setattr(hold.owner, "close", lambda: (_ for _ in ()).throw(RuntimeError("stop timed out")))
    with pytest.raises(RuntimeError, match="stop timed out"):
        hold.close()
    with pytest.raises(CameraBusy):
        DeviceLock("SN1").acquire()
    hold.lock.release()


def test_the_holder_releases_when_nothing_was_started():
    from forklift_core.sensors.device_lock import DeviceLock

    rs, *_ = rig()
    hold = own.hold_d435i(load_depth_config(), owner_cfg(), rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                          now_ns=Clock(), host_id="m" * 32, image_id="img")
    hold.close()
    DeviceLock("SN1").acquire().release()


def test_the_holder_releases_when_the_owner_cannot_be_built():
    from forklift_core.sensors.device_lock import DeviceLock

    rs, *_ = rig(rgb_profiles=[])
    rs.dev.query_sensors = lambda: []  # no stereo module: the owner refuses to build
    with pytest.raises(RuntimeError):
        own.hold_d435i(load_depth_config(), owner_cfg(), rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                       now_ns=Clock())
    DeviceLock("SN1").acquire().release()


def test_the_holder_opens_colour_only_when_the_config_enables_it():
    rs, stereo, motion, rgb = rig()
    hold = own.hold_d435i(load_depth_config(), owner_cfg(), rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                          now_ns=Clock(), host_id="m" * 32, image_id="img")
    hold.start()
    assert rgb.events == [] and "color" not in hold.owner.facts["streams"]
    hold.close()
    raw = _raw()
    raw["color"]["enabled"] = True
    hold = own.hold_d435i(load_depth_config(), co.camera_owner_from(raw), rs=rs, accel_hz=200, gyro_hz=200,
                          accel_gap_s=0.05, now_ns=Clock(), host_id="m" * 32, image_id="img")
    hold.start()
    assert "color" in hold.owner.facts["streams"]
    hold.close()


def test_without_camera_owner_yaml_the_holder_has_no_ring_and_the_face_still_works():
    rs, stereo, motion, rgb = rig()
    hold = own.hold_d435i(load_depth_config(), None, rs=rs, accel_hz=200, gyro_hz=200, accel_gap_s=0.05,
                          now_ns=Clock())
    hold.start()
    got = []
    hold.owner.imu_face().start(lambda *a: got.append(a))
    motion.cb(MotionFrame(0))
    assert hold.owner.ring is None and len(got) == 1 and hold.owner.approvable is False
    hold.close()
