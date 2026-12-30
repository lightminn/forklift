"""The recognition feed on the real run (docs/plans/2026-12-05-recognition-feed.md): the D435i owner's frame ring
adapted to the 10b-1 ring protocol, ring frames read as perception scenes through the measured mount, the placement
range and the setup. The real ``FrameRing`` is used throughout (only the owner is faked)."""

from __future__ import annotations

import math
import sys
import threading
from pathlib import Path

import numpy as np
import pytest
import yaml

from forklift_core.live import real_recognition_feed as feed
from forklift_core.perception import bundled_decision as bd
from forklift_core.sensors.frame_ring import FrameRing

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "unit" / "perception"))

MS = 1_000_000
HW = "hardware_clock"
MOUNT = "0123456789ab"
BASE_Z = 0.05  # base_link above the floor (the URDF's)


def _ring(*, depth_bound_ns=40 * MS, provisional_bound_ns=None, capacity=16, clock=None):
    return FrameRing(depth_bound_ns=depth_bound_ns, color_bound_ns=None, receive_gap_ns=300 * MS, capacity=capacity,
                     queue_max=32, color_pair_max_ns=67 * MS, camera_generation=1, profile_sha256="p" * 64,
                     mount_record=MOUNT, clock=clock, provisional_depth_bound_ns=provisional_bound_ns)


def _payload(z16, intr):
    return {"z16": z16, "depth_scale": 0.001, "intrinsics": intr, "meta": {"frame_emitter_mode": 1}}


INTR = {"width": 8, "height": 6, "fx": 10.0, "fy": 10.0, "ppx": 3.5, "ppy": 2.5, "model": "brown_conrady",
        "coeffs": [0.0] * 5}


def _feed(r, count, *, z16=None, start=0, period_ms=67):
    z = np.full((6, 8), 1000, np.uint16) if z16 is None else z16
    for i in range(start, start + count):
        r.push("depth", (1000 + i * period_ms) * MS, 100 + i, 1000.0 + i * period_ms, HW, _payload(z, INTR))


def _now(i, period_ms=67):
    return (1000 + i * period_ms + 5) * MS


# --- RingAdapter (Codex feed round 1 P1-1, P1-3) --------------------------------------------------------------------
def test_the_adapter_gives_the_window_its_times_token_and_mount():
    r = _ring()
    _feed(r, 5)
    t = {"now": _now(4)}
    a = feed.RingAdapter(r, clock=lambda: t["now"])
    w = a.window(0, t["now"], 3)
    assert [f["frame_number"] for f in w.frames] == [102, 103, 104]
    assert w.t_first_ns == w.frames[0]["t0_ns"] and w.t_last_ns == w.frames[-1]["t1_ns"]
    assert w.token == r.token and w.mount_record == MOUNT
    assert a.token_valid(w.token, t["now"]) and not a.token_valid((9, 9), t["now"])
    assert a.window(0, t["now"], 9) is None  # fewer than asked: nothing


def test_token_valid_inside_the_commit_does_not_take_the_ring_lock_again():
    r = _ring()
    _feed(r, 3)
    now = _now(2)
    a = feed.RingAdapter(r, clock=lambda: now)
    w = a.window(0, now, 3)
    seen = {}

    def commit():
        seen["inside"] = a.token_valid(w.token, now)

    done = threading.Event()

    def run():
        seen["ok"] = a.commit_if_valid(w.token, now, commit)
        done.set()

    threading.Thread(target=run, daemon=True).start()
    assert done.wait(5.0), "deadlock: token_valid re-entered the ring lock inside commit_if_valid"
    assert seen == {"inside": True, "ok": True}
    assert a.token_valid(w.token, now)  # outside a commit the ring is asked again


def test_an_unapproved_bound_keeps_provisional_frames_for_the_adapter_only():
    r = _ring(depth_bound_ns=None, provisional_bound_ns=50 * MS)
    _feed(r, 4)
    now = _now(3)
    assert r.window(0, now, 3, now) is None  # every other caller: as before (diagnostic)
    a = feed.RingAdapter(r, clock=lambda: now)
    w = a.window(0, now, 3)
    assert w is not None and len(w.frames) == 3
    assert all(f["provisional"] for f in w.frames)
    assert w.frames[-1]["t1_ns"] - w.frames[-1]["t0_ns"] == 50 * MS
    assert a.warnings() == {"ring_bound_provisional": {"depth_bound_s": 0.05}}


def test_an_approved_bound_gives_no_warning():
    r = _ring()
    _feed(r, 3)
    now = _now(2)
    a = feed.RingAdapter(r, clock=lambda: now)
    w = a.window(0, now, 3)
    assert not any(f["provisional"] for f in w.frames) and a.warnings() == {}


def test_a_riding_camera_stamps_the_lift_of_the_tick_and_without_one_gives_nothing():
    r = _ring()
    _feed(r, 3)
    now = _now(2)
    lift = {"m": 0.12}
    a = feed.RingAdapter(r, clock=lambda: now, rides_lift=True, lift_now=lambda: lift["m"])
    assert [f["lift_m"] for f in a.window(0, now, 3).frames] == [0.12] * 3
    assert [f["lift_homed"] for f in a.window(0, now, 3).frames] == [None] * 3
    h = feed.RingAdapter(r, clock=lambda: now, rides_lift=True, lift_now=lambda: 0.12, lift_homed_now=lambda: True)
    assert [f["lift_homed"] for f in h.window(0, now, 3).frames] == [True] * 3
    lift["m"] = None
    assert a.window(0, now, 3) is None and "lift_unknown" in a.warnings()
    fixed = feed.RingAdapter(r, clock=lambda: now)
    assert [f["lift_m"] for f in fixed.window(0, now, 3).frames] == [0.0] * 3


# --- scene_from_frame (round 1 P2-1, P2-5) ---------------------------------------------------------------------------
def _level_mount(height_above_base):
    """base_link <- optical for a level camera looking along +x at ``height_above_base`` over base_link."""
    rot = np.array(((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)))  # optical x right, y down, z fwd
    m = np.eye(4)
    m[:3, :3] = rot
    m[2, 3] = height_above_base
    return m


def test_a_frame_is_read_through_the_mount_as_it_is_with_the_floor_at_zero():
    z = np.full((6, 8), 2000, np.uint16)
    z[0, 0] = 0
    frame = {"z16": z, "depth_scale": 0.001, "intrinsics": INTR, "lift_m": 0.0}
    mount = feed.Mount(transform=_level_mount(0.25), record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    scene, warn = feed.scene_from_frame(frame, mount)
    assert np.isnan(scene.depth_m[0, 0]) and scene.depth_m[1, 1] == pytest.approx(2.0)
    t = scene.base_from_optical
    assert np.asarray(t.translation_m)[2] == pytest.approx(0.25 + BASE_Z)  # z from the floor
    # the centre ray points along +x (no second optical rotation)
    from forklift_core.perception.instance_fit import pixel_rays

    ray = pixel_rays(scene)[2, 3]  # near the principal point (3.5, 2.5)
    assert ray[0] == pytest.approx(1.0) and abs(ray[1]) < 0.06 and abs(ray[2]) < 0.06
    assert warn == {}


def test_a_riding_camera_adds_the_frames_lift():
    z = np.full((6, 8), 1500, np.uint16)
    mount = feed.Mount(transform=_level_mount(0.25), record=MOUNT, rides_lift=True, base_z_m=BASE_Z)
    scene, _ = feed.scene_from_frame({"z16": z, "depth_scale": 0.001, "intrinsics": INTR, "lift_m": 0.10}, mount)
    assert np.asarray(scene.base_from_optical.translation_m)[2] == pytest.approx(0.25 + BASE_Z + 0.10)


def _measured_riding(**mount_kw):
    return {"mount": {"base_from_optical": _level_mount(0.25).ravel().tolist(), "rides_lift": True, "measured": True,
                      "record": {"serial": "123", "sha12": MOUNT}, **mount_kw}}


def test_a_mount_taken_at_the_lower_stop_reads_the_lift_from_there():
    """camera-mount measures a riding camera at the lift's lower stop, which sits the homing backoff below the
    origin: the lift reading there is negative, and the frame's camera height is lift - that reading."""
    m = feed.mount_from_depth(_measured_riding(lift_at_measure="lower_stop"), base_z_m=BASE_Z, lower_stop_m=-0.004)
    assert m.lift_ref_m == pytest.approx(-0.004) and m.lift_ref == "lower_stop"
    z = np.full((6, 8), 1500, np.uint16)
    homed = {"z16": z, "depth_scale": 0.001, "intrinsics": INTR, "lift_m": 0.10, "lift_homed": True}
    scene, warn = feed.scene_from_frame(homed, m)
    assert np.asarray(scene.base_from_optical.translation_m)[2] == pytest.approx(0.25 + BASE_Z + 0.104)
    assert "lift_reference" not in warn
    # a STATE not in the homed coordinates (v4 abs_axis, before L2's homing): used as it is, warned
    scene, warn = feed.scene_from_frame(dict(homed, lift_homed=False), m)
    assert np.asarray(scene.base_from_optical.translation_m)[2] == pytest.approx(0.25 + BASE_Z + 0.10)
    assert warn["lift_reference"] == "not_homed"
    assert feed.scene_from_frame(dict(homed, lift_homed=None), m)[1]["lift_reference"] == "not_homed"


def test_a_lower_stop_mount_without_a_measured_lift_scale_warns_and_reads_as_zero():
    m = feed.mount_from_depth(_measured_riding(lift_at_measure="lower_stop"), base_z_m=BASE_Z, lower_stop_m=None)
    assert m.lift_ref_m is None and m.lift_ref == "lower_stop"
    z = np.full((6, 8), 1500, np.uint16)
    scene, warn = feed.scene_from_frame({"z16": z, "depth_scale": 0.001, "intrinsics": INTR, "lift_m": 0.10,
                                         "lift_homed": True}, m)
    assert np.asarray(scene.base_from_optical.translation_m)[2] == pytest.approx(0.25 + BASE_Z + 0.10)
    assert warn["lift_reference"] == "lower_stop_unscaled"
    old = feed.mount_from_depth(_measured_riding(), base_z_m=BASE_Z, lower_stop_m=-0.004)  # recorded before this
    assert old.lift_ref_m is None and old.lift_ref is None
    assert feed.scene_from_frame({"z16": z, "depth_scale": 0.001, "intrinsics": INTR, "lift_m": 0.1}, old)[1][
        "lift_reference"] == "unrecorded"


def test_an_unknown_lift_reference_is_refused():
    with pytest.raises(feed.FeedRefused, match="lift_reference_unknown"):
        feed.mount_from_depth(_measured_riding(lift_at_measure="top"), base_z_m=BASE_Z)


def test_the_lower_stop_reading_is_the_homing_backoff_below_the_origin_once_the_scale_is_measured():
    from forklift_core.plant.bench_home import HomeSettings
    from forklift_core.plant.real_lift import KTH_COUNTS

    class Lift:
        def __init__(self, measured):
            self._m = measured

        def value(self, name):
            assert name == "turns_per_m"
            return 250.0

        def measured(self, name):
            return self._m

        @property
        def counts_per_m(self):
            return KTH_COUNTS * 250.0

    want = -HomeSettings().backoff_counts / (KTH_COUNTS * 250.0)
    assert feed.lower_stop_reading_m(Lift(True)) == pytest.approx(want) and want < 0
    assert feed.lower_stop_reading_m(Lift(False)) is None  # the provisional scale would put it decimetres off
    assert feed.lower_stop_reading_m(None) is None


def test_distortion_is_read_as_a_pinhole_with_its_shift_recorded():
    intr = dict(INTR, coeffs=[0.05, 0.0, 0.0, 0.0, 0.0])
    z = np.full((6, 8), 1500, np.uint16)
    mount = feed.Mount(transform=_level_mount(0.25), record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    scene, warn = feed.scene_from_frame({"z16": z, "depth_scale": 0.001, "intrinsics": intr, "lift_m": 0.0}, mount)
    assert scene is not None and warn["distortion_px"] > 0


# --- PlacementRanges (round 1 P2-2, P2-3) -----------------------------------------------------------------------------
def _ranges(**kw):
    args = dict(pallet_id="P-S10", centre=(3.0, 1.0, math.radians(30.0)), half_m=0.15, half_deg=15.0,
                deck_depth_m=0.30, b_observe_distance_m=1.75, camera_xy=(0.40, 0.02), rear_offset_m=0.10,
                map_id="map-a")
    args.update(kw)
    return feed.PlacementRanges(**args)


def test_the_range_is_the_placement_and_the_observe_pose_stands_the_lens_at_the_b_distance():
    rng, rev, rear = _ranges().recognition_range("P-S10")
    assert rng == bd.Range(3.0, 1.0, math.radians(30.0), 0.15, 15.0)
    assert isinstance(rev, int)
    c, s = math.cos(math.radians(30.0)), math.sin(math.radians(30.0))
    back = 0.15 + 1.75 + 0.40 + 0.10  # half deck + lens->face + base_link->lens + rear->base_link, along the yaw
    lateral = 0.02  # the lens is 2 cm left of base_link: the rear axle 2 cm right of the face's line
    assert rear[0] == pytest.approx(3.0 - back * c + lateral * s)
    assert rear[1] == pytest.approx(1.0 - back * s - lateral * c)
    assert rear[2] == pytest.approx(math.radians(30.0))
    assert _ranges().recognition_range("P-OTHER") is None


@pytest.mark.parametrize("change", [dict(camera_xy=(0.41, 0.02)), dict(deck_depth_m=0.31),
                                    dict(centre=(3.01, 1.0, math.radians(30.0))), dict(map_id="map-b"),
                                    dict(rear_offset_m=0.11)])
def test_the_revision_follows_every_input_of_the_range_and_the_observe_pose(change):
    assert _ranges().recognition_range("P-S10")[1] != _ranges(**change).recognition_range("P-S10")[1]
    assert _ranges().recognition_range("P-S10")[1] == _ranges().recognition_range("P-S10")[1]


# --- make_setup (round 1 P2-4, P2-5) --------------------------------------------------------------------------------
def test_frame_counts_come_from_the_decision_and_must_fit_the_ring():
    with pytest.raises(feed.FeedRefused, match="ring_capacity"):
        feed.check_counts({"n_b_frames": 10, "n_c_frames": 15}, capacity=12)
    assert feed.check_counts({"n_b_frames": 10, "n_c_frames": 15}, capacity=16) == (10, 15)


def test_an_unmeasured_mount_with_the_nominal_one_recognises_through_it():
    """10b-2 / plan 7a (lead 2026-12-06): the file's nominal mount stands in, marked nominal; a measured one wins."""
    nom = {"xyz_m": [0.619, 0.0, 0.27], "tilt_down_rad": 0.10, "rides_lift": True, "source": "carriage_low_measured"}
    m = feed.mount_from_depth({"mount": {"base_from_optical": None, "measured": False, "nominal": nom,
                                         "record": {"serial": None, "sha12": None}}}, base_z_m=BASE_Z,
                              opened_serial="any")
    assert m.nominal and m.record == "nominal:carriage_low_measured" and m.rides_lift
    assert np.allclose(m.transform[:3, 3], [0.619, 0.0, 0.27])
    assert np.allclose(m.transform[:3, 2], [math.cos(0.10), 0.0, -math.sin(0.10)])  # looking forward, pitched down
    r = m.transform[:3, :3]
    assert np.allclose(r @ r.T, np.eye(3)) and np.linalg.det(r) > 0
    real = yaml.safe_load(Path(__file__).resolve().parents[3].joinpath("config/real/depth.yaml").read_text())
    assert feed.mount_from_depth(real, base_z_m=BASE_Z).nominal  # the repository's file: unmeasured, nominal
    measured = feed.mount_from_depth({"mount": {"base_from_optical": _level_mount(0.25).ravel().tolist(),
                                                "rides_lift": False, "measured": True, "nominal": nom,
                                                "record": {"serial": "123", "sha12": MOUNT}}}, base_z_m=BASE_Z)
    assert not measured.nominal and measured.record == MOUNT


def test_the_operating_reader_puts_the_nominal_mount_onto_the_tape():
    """docs/validation/2026-12-25-operating-near-read.md: a point read through the nominal mount, turned and then moved in
    base_link, as pallet_look does with its own teach.json -- which asks for the mount without it."""
    real = yaml.safe_load(Path(__file__).resolve().parents[3].joinpath("config/real/depth.yaml").read_text())
    x, y, yaw = real["mount"]["taped"]["move"]
    plain, taped = (feed.mount_from_depth(real, base_z_m=BASE_Z, **kw) for kw in ({}, {"taped": True}))
    assert taped.nominal and taped.record != plain.record and "taped" not in plain.record
    at = np.array([0.1, 0.05, 0.9, 1.0])  # in front of the camera
    p, q = plain.transform @ at, taped.transform @ at
    assert np.allclose(q[:3], [math.cos(yaw) * p[0] - math.sin(yaw) * p[1] + x,
                               math.sin(yaw) * p[0] + math.cos(yaw) * p[1] + y, p[2]])
    del real["mount"]["taped"]
    assert np.allclose(feed.mount_from_depth(real, base_z_m=BASE_Z, taped=True).transform, plain.transform)


def test_an_unmeasured_mount_turns_recognition_off():
    with pytest.raises(feed.FeedRefused, match="mount_unmeasured"):
        feed.mount_from_depth({"mount": {"base_from_optical": None, "measured": False,
                                         "record": {"serial": None, "sha12": None}}}, base_z_m=BASE_Z)
    m = feed.mount_from_depth({"mount": {"base_from_optical": _level_mount(0.25).ravel().tolist(), "rides_lift": False,
                                         "measured": True, "record": {"serial": "123", "sha12": MOUNT}}},
                              base_z_m=BASE_Z)
    assert m.record == MOUNT and not m.rides_lift and m.transform.shape == (4, 4)


# --- end to end on rendered frames (round 1 P3: a measured test spec) ------------------------------------------------
def _z16_frames(spec, count, *, face_x=1.75, y=0.0, yaw_deg=0.0):
    from test_bundled_layered_front import _scene

    out = []
    for s in range(count):
        sc = _scene(spec, face_x=face_x, y=y, yaw_deg=yaw_deg, seed=s)
        z = np.where(np.isfinite(sc.depth_m), np.round(sc.depth_m * 1000.0), 0).astype(np.uint16)
        k = sc.intrinsics
        intr = {"width": k.width, "height": k.height, "fx": k.fx, "fy": k.fy, "ppx": k.cx, "ppy": k.cy,
                "model": "brown_conrady", "coeffs": [0.0] * 5}
        m = np.eye(4)
        m[:3, :3] = np.asarray(sc.base_from_optical.rotation, float)
        m[:3, 3] = np.asarray(sc.base_from_optical.translation_m, float)
        m[2, 3] -= BASE_Z  # depth.yaml keeps it above base_link
        out.append((z, intr, m))
    return out


def test_ring_frames_read_through_the_feed_give_the_pallet_where_it_was_rendered():
    from test_bundled_layered_front import _spec

    spec = _spec()
    frames = _z16_frames(spec, 3, face_x=1.75, y=0.03, yaw_deg=4.0)
    mount = feed.Mount(transform=frames[0][2], record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    r = _ring()
    for i, (z, intr, _m) in enumerate(frames):
        r.push("depth", (1000 + i * 67) * MS, 100 + i, 1000.0 + i * 67, HW, _payload(z, intr))
    now = _now(2)
    w = feed.RingAdapter(r, clock=lambda: now).window(0, now, 3)
    read = feed.make_read(mount)
    reads = read(w.frames, spec, "B", None, None)
    rng = bd.Range(1.90, 0.03, math.radians(4.0), 0.15, 15.0)
    dec = {"n_b_frames": 3, "b_cluster_m": 0.05, "b_cluster_deg": 5.0, "b_vote_share": 0.5,
           "b_distance_min_m": 1.5, "b_distance_max_m": 2.0}
    got = bd.range_stage(reads, rng, dec, deck_depth_m=spec.deck_depth_m)
    assert got.status == "candidate", got
    c = got.clusters[0]
    assert abs(c.x - 1.75) < 0.02 and abs(c.y - 0.03) < 0.02 and abs(math.degrees(c.yaw) - 4.0) < 2.0


def test_a_spread_past_the_provisional_bound_cuts_the_generation_and_is_recorded_not_final():
    # Codex feed round 2 P2-3: the device time steady, the host receipt delay jumps 70 ms past a 50 ms guess
    r = _ring(depth_bound_ns=None, provisional_bound_ns=50 * MS)
    z = np.full((6, 8), 1000, np.uint16)
    for i in range(3):
        r.push("depth", (1000 + i * 67) * MS, 100 + i, 1000.0 + i * 67, HW, _payload(z, INTR))
    for i in range(3, 8):
        r.push("depth", (1000 + i * 67 + 70) * MS, 100 + i, 1000.0 + i * 67, HW, _payload(z, INTR))
    now = (1000 + 7 * 67 + 75) * MS
    a = feed.RingAdapter(r, clock=lambda: now)
    w = a.window(0, now, 3)
    assert r.final is None and w is not None and [f["frame_number"] for f in w.frames] == [105, 106, 107]
    assert a.warnings()["ring_bound_provisional"]["excess_s"] == pytest.approx(0.02, abs=1e-3)


# --- the loop on the real ring (Codex feed round 1 P1-1: the real FrameRing from recognize to the status) ------------
@pytest.mark.parametrize("operating", [False, True])
def test_the_loop_observes_a_candidate_from_the_real_ring_through_the_feed(operating):
    from test_bundled_layered_front import _spec
    from test_real_loop_recognition import DEC, PID, REAR, ask

    from forklift_core.live import real_recognition as rec
    from forklift_core.live import recognition_worker as rw
    from real_loop_rig import Rig

    spec = _spec()
    frames = _z16_frames(spec, 3, face_x=1.75)
    frames = [(z, dict(intr, coeffs=[0.01, 0.0, 0.0, 0.0, 0.0]), m) for z, intr, m in frames]  # a distortion warning
    mount = feed.Mount(transform=frames[0][2], record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    box = {}
    ring = _ring(clock=lambda: box["r"].now)
    recognition = {"decision": dict(DEC), "params": None, "b_observe_distance_m": 1.75, "c_stop_distance_m": 0.8}
    made = feed.build_setup(ring=ring, mount=mount, spec=spec, spec_hash="sh", recognition=recognition,
                            config_hash="ch", pallet_id=PID, check_pallet_pose=(0.0, 0.0, 0.0), map_id="m",
                            rear_offset_m=REAR, clock=lambda: box["r"].now,
                            worker=rec.SyncWorker(read=feed.make_read(mount)))
    # 10b-3a-ii (Codex impl round 1 P3): the setup the feed builds carries the nominal fit it computes
    want_fit, want_blades = feed.nominal_fork_fit(spec)
    assert made.setup.fork_fit == want_fit and made.setup.fork_blades == want_blades and want_fit is not None
    r = Rig(real_requests=True, recognition=made.setup, operating=operating, **({"no_depth": True} if operating else {}))
    box["r"] = r
    r.start()
    if operating:
        r.loop.run_deadline_ns = r.now + int(1000 * 1e9)
    r.tick(30)  # stands
    base = rw.base_pose(r.loop.odom_pose, REAR)
    # the placement where the rendered pallet stands (rendered in base_link: face 1.75 m ahead)
    made.setup.ranges.__init__(pallet_id=PID, centre=(base[0] + 1.75 + spec.deck_depth_m / 2, base[1], base[2]),
                               half_m=0.15, half_deg=15.0, deck_depth_m=spec.deck_depth_m, b_observe_distance_m=1.75,
                               camera_xy=feed.camera_xy(mount), rear_offset_m=REAR, map_id="m")
    reply, _ = ask(r, "recognize", stage="B", pallet_id=PID)
    assert reply["t"] == "ack", reply
    for i, (z, intr, _m) in enumerate(frames):  # the camera's frames after the request, inside the still window
        r.tick(3)  # the frame's interval [t1 - 40 ms, t1] starts after the request
        ring.push("depth", r.now - 5 * MS, 100 + i, 1000.0 + i * 60, HW, _payload(z, intr))
    r.tick(6)
    st = r.loop.real_status(r.now)["recognition"]
    assert st["observe"]["status"] == "candidate", st
    (c,) = st["candidates"]
    assert abs(c["face_map"][0] - (base[0] + 1.75)) < 0.03 and abs(c["face_map"][1] - base[1]) < 0.03
    # bundle 3 (plan 2026-12-05 1): a run with the feed registers B; an operating one warns evidence_pending
    assert st["observe_only"] is False and st["approved"] is True and st["evidence_pending"] is operating
    assert st["observe"]["warnings"]["distortion_px"] > 0
    assert c["registrable"] and ("evidence_pending" in c["warnings"]) is operating
    reg, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reg["t"] == "ack" and ("evidence_pending" in reg["warnings"]) is operating, reg
    # Codex feed round 4 P2-1: a second observation that gets no frame carries none of the first one's frame warnings
    reply, _ = ask(r, "recognize", stage="B", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(400)  # past the observation's deadline, no frame pushed
    st = r.loop.real_status(r.now)["recognition"]
    assert st["observe"]["status"] == "frames_short" and "distortion_px" not in st["observe"]["warnings"], st


# --- the real assembly's part (make_real_sources -> _real_recognition) ----------------------------------------------
def _assembly_prep(mount_measured=True, serial="123", base_z=BASE_Z, nominal=True):
    from types import SimpleNamespace

    import yaml

    repo = Path(__file__).resolve().parents[3]
    depth = yaml.safe_load((repo / "config/real/depth.yaml").read_text())
    if mount_measured:
        depth["mount"].update(base_from_optical=_level_mount(0.25).ravel().tolist(), rides_lift=False, measured=True,
                              record={"serial": serial, "sha12": MOUNT})
    if not nominal:
        depth["mount"].pop("nominal", None)
    return SimpleNamespace(owner_files={"depth": yaml.safe_dump(depth).encode()}, base_z_m=base_z,
                           cfg=SimpleNamespace(pallet_id="P-S10", check_pallet_pose=(3.0, 0.0, 0.0)), map_id="m",
                           rear_offset_m=0.2)


def _spec_pair():
    from test_bundled_layered_front import _spec

    return _spec(), "sh"


def test_an_unmeasured_mount_builds_the_feed_on_the_nominal_one_with_its_warning():
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr

    closers = []
    owner = SimpleNamespace(ring=_ring(), serial="123")
    made, why = rr._real_recognition(_assembly_prep(mount_measured=False), owner, _spec_pair(), closers,  # noqa: SLF001
                                     lambda: 0, {})
    assert why is None and made.setup.mount_now() == "nominal:carriage_low_measured+taped:2026-12-21"
    assert made.warnings().get("mount_unmeasured") is True
    assert made.setup.camera_xy == pytest.approx((0.619 - 0.0432, 0.0117), abs=0.001)  # by the gaps taped
    closers[0]()


@pytest.mark.parametrize("measured, stamped", [(False, "nominal:carriage_low_measured+taped:2026-12-21"),
                                                (True, None)])
def test_the_owners_missing_mount_record_is_no_change_of_the_nominal_mount(measured, stamped):
    """The shipped depth.yaml has no mount record: the owner stamps None, and every result ended ``mount_changed``
    (plan 2026-12-21 stage 2). A measured mount still has to be the one the camera's owner read."""
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr

    ring, closers = _ring(), []
    ring.mount_record = None
    _feed(ring, 5)
    made, why = rr._real_recognition(_assembly_prep(mount_measured=measured), SimpleNamespace(ring=ring, serial="123"),  # noqa: SLF001
                                     _spec_pair(), closers, lambda: _now(4), {})
    assert why is None
    made.setup.ring.rides_lift = False
    w = made.setup.ring.window(0, _now(4), 3)
    assert w.mount_record == stamped and (w.mount_record == made.setup.mount_now()) is (not measured)
    closers[0]()


def test_a_floor_off_the_mounts_is_told_with_its_size():
    from forklift_core.perception.floor_refit import FloorRefit

    def reads(*floors):
        return [bd.FrameRead((), floor=f) for f in floors]

    assert feed.floor_warnings(reads(None, FloorRefit(True, 0.004, 0.5))) == {}
    assert feed.floor_warnings(reads(FloorRefit(True, -0.021, 0.5), FloorRefit(True, 0.012, 1.8), FloorRefit(False))) == {
        "floor_refitted": {"height_cm": -2.1, "tilt_deg": 1.8, "frames": 2}, "floor_not_found": 1}


def test_the_assembly_builds_the_feed_on_the_owners_ring_and_closes_its_worker():
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr

    closers, box = [], {}
    owner = SimpleNamespace(ring=_ring(), serial="123")
    made, why = rr._real_recognition(_assembly_prep(), owner, _spec_pair(), closers, lambda: 0, box)  # noqa: SLF001
    assert why is None and made is not None
    setup = made.setup
    assert setup.n_b == 10 and setup.mount_now() == MOUNT  # the shipped decision's counts
    assert setup.ranges.recognition_range("P-S10")[0].x == 3.0
    assert len(closers) == 1
    pool = made.read_pool
    assert pool is not None and pool.workers == 3
    import time

    end = time.monotonic() + 60
    while pool.state == "starting" and time.monotonic() < end:
        time.sleep(0.05)
    assert pool.state == "ready", pool.reason
    procs = list(pool._procs)  # noqa: SLF001
    closers[0]()  # the worker thread ends, and the read pool's children are reaped before it
    assert pool.state == "closed" and len(procs) == 3 and all(p.returncode is not None for p in procs)


@pytest.mark.parametrize("owner, spec, prep, why", [
    (None, True, {}, "no_ring"),
    ("ring", True, {"base_z": None}, "no_base_z"),
    ("ring", False, {}, "no_spec"),
    ("ring", True, {"mount_measured": False, "nominal": False}, "mount_unmeasured"),
    ("ring", True, {"serial": "999"}, "mount_other_device"),
])
def test_recognition_off_says_why_and_starts_nothing(owner, spec, prep, why):
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr

    closers = []
    o = None if owner is None else SimpleNamespace(ring=_ring(), serial="123")
    got = rr._real_recognition(_assembly_prep(**prep), o, _spec_pair() if spec else None, closers,  # noqa: SLF001
                               lambda: 0, {})
    assert got == (None, why) and closers == []


# --- Codex feed round 3 --------------------------------------------------------------------------------------------
def test_another_token_inside_a_commit_is_not_current_and_does_not_wait():
    r = _ring()
    _feed(r, 3)
    now = _now(2)
    a = feed.RingAdapter(r, clock=lambda: now)
    w = a.window(0, now, 3)
    seen, done = {}, threading.Event()

    def run():
        a.commit_if_valid(w.token, now, lambda: seen.__setitem__("other", a.token_valid((99, 99), now)))
        done.set()

    threading.Thread(target=run, daemon=True).start()
    assert done.wait(5.0) and seen == {"other": False}


@pytest.mark.parametrize("matrix", [np.zeros((4, 4)), np.diag([1.0, 1.0, -1.0, 1.0]),
                                    np.vstack([np.eye(4)[:3], [[0.0, 0.0, 0.1, 1.0]]])])
def test_a_mount_that_is_not_a_rigid_transform_is_refused_not_projected(matrix):
    with pytest.raises(feed.FeedRefused, match="mount_not_rigid"):
        feed.mount_from_depth({"mount": {"base_from_optical": matrix.ravel().tolist(), "measured": True,
                                         "record": {"serial": "1", "sha12": MOUNT}}}, base_z_m=BASE_Z)


def test_six_decimal_rounding_of_a_rotation_still_reads():
    m = _level_mount(0.25)
    c, s_ = math.cos(0.1234567), math.sin(0.1234567)
    m[:3, :3] = m[:3, :3] @ np.array(((1.0, 0.0, 0.0), (0.0, c, -s_), (0.0, s_, c)))
    got = feed.mount_from_depth({"mount": {"base_from_optical": np.round(m, 6).ravel().tolist(), "measured": True,
                                           "record": {"serial": "1", "sha12": MOUNT}}}, base_z_m=BASE_Z)
    assert got.record == MOUNT


def test_the_warnings_go_to_the_run_log_when_they_change():
    r = _ring(depth_bound_ns=None, provisional_bound_ns=50 * MS)
    _feed(r, 3)
    now = _now(2)
    rows = []
    a = feed.RingAdapter(r, clock=lambda: now)
    f = feed.Feed(None, a)
    f.events = rows.append
    f.warnings()
    f.warnings()
    assert rows == [{"t": "recognition_warnings", "warnings": {"ring_bound_provisional": {"depth_bound_s": 0.05}}}]
    f.warnings({"distortion_px": 0.7})
    assert len(rows) == 2 and rows[-1]["warnings"]["distortion_px"] == 0.7


def test_the_base_height_is_read_from_the_bytes_prep_judged():
    from forklift_core.live import real_run as rr

    urdf = Path(__file__).resolve().parents[3] / "sim/models/dls08_measured/forklift.urdf"
    assert rr._base_z_or_none(urdf.read_bytes()) == pytest.approx(rr._base_z_or_none(urdf))  # noqa: SLF001
    assert rr._base_z_or_none(b"not xml") is None  # noqa: SLF001


def test_an_unreadable_measurement_file_turns_recognition_off_not_the_run(monkeypatch, tmp_path):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import real_autonomy as ra
    from tools import bundled_spec

    bad = tmp_path / "m.yaml"
    bad.write_text("")
    monkeypatch.setattr(bundled_spec, "DEFAULT_MEASUREMENTS", bad)
    assert ra._bundled_spec() is None  # noqa: SLF001


# --- 10b-3a-ii: the C insertion's nominal fork fit -------------------------------------------------------------------
def test_the_setup_carries_the_nominal_fork_fit_on_the_estimated_walls():
    """Plan 7a (lead 2026-12-06): NOMINAL_REAL_FORK against the walls estimated from the spec's legs (centres apart by
    the column spacing, the widest leg width, centred on the deck), provenance estimate; the walls are the model
    tool's own computation."""
    from test_bundled_layered_front import _spec

    from forklift_core.live import fork_trial as ft

    spec = _spec()
    fit, blades = feed.nominal_fork_fit(spec)
    leg = max(spec.column_width_top_m, spec.column_width_bottom_m)
    walls = ft.estimated_walls_m(spec.deck_width_m, spec.column_spacing_m, leg)
    want = ft.nominal_result(walls, deck_width_m=spec.deck_width_m, blades=blades, reach_m=spec.deck_depth_m,
                             walls_provenance="estimate", fork_provenance="nominal",
                             row_grid=(spec.column_spacing_m, leg))
    assert blades == tuple(tuple(b) for b in ft.NOMINAL_REAL_FORK["blades"])
    assert fit == want and fit.basis == "nominal" and fit.walls_provenance == "estimate"
    assert ft.fit_warnings(fit) == ["fork_trial_nominal", "fork_fit_estimated", "fork_config_unmeasured"]


def test_a_spec_without_legs_gives_no_fit():
    from types import SimpleNamespace

    assert feed.nominal_fork_fit(SimpleNamespace(deck_depth_m=0.3)) == (None, None)


# --- the read pool (read-speed plan 2026-12-07 3) ---------------------------------------------------------------------
def _pool_window(count=4):
    from test_bundled_layered_front import _spec

    spec = _spec()
    frames = _z16_frames(spec, count, face_x=1.75, y=0.03, yaw_deg=4.0)
    mount = feed.Mount(transform=frames[0][2], record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    r = _ring()
    for i, (z, intr, _m) in enumerate(frames):
        r.push("depth", (1000 + i * 67) * MS, 100 + i, 1000.0 + i * 67, HW, _payload(z, intr))
    now = _now(count - 1)
    return spec, mount, feed.RingAdapter(r, clock=lambda: now).window(0, now, count)


def test_the_read_pools_children_read_the_window_to_the_byte_as_the_worker_thread_does():
    import pickle
    import time

    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window()
    pool = rp.ReadPool().start()
    try:
        end = time.monotonic() + 60
        while pool.state == "starting" and time.monotonic() < end:
            time.sleep(0.05)
        assert pool.state == "ready", pool.reason
        for stage, through in (("B", None), ("C", True)):
            alone = feed.make_read(mount)(w.frames, spec, stage, None, through)
            pooled = feed.make_read(mount, pool)(w.frames, spec, stage, None, through)
            # frame by frame: the pipe drops object sharing between frames, which the list's pickle would show
            assert [pickle.dumps(r) for r in pooled] == [pickle.dumps(r) for r in alone]
            assert pooled.warnings == alone.warnings and "read_pool" not in pooled.warnings
            assert len({r["pid"] for r in pool.reports}) == 3
    finally:
        pool.close()


class _FakePool:
    def __init__(self, exc, state="ready", reason=None):
        self.exc, self.state, self.reason = exc, state, reason

    def read(self, *a):
        raise self.exc


@pytest.mark.parametrize("pool, warning", [
    (_FakePool(None, state="starting"), "not_ready"),
    (_FakePool(None, state="broken", reason="stalled"), "broken:stalled"),
    (_FakePool(None, state="ready"), "child_failed:ValueError"),
])
def test_a_pool_that_cannot_read_the_window_leaves_it_to_the_worker_thread_with_a_warning(pool, warning):
    import pickle

    from forklift_core.live import read_pool as rp

    pool.exc = (rp.ChildFailed("ValueError") if warning.startswith("child_failed")
                else rp.PoolUnavailable(pool.reason or pool.state))
    spec, mount, w = _pool_window(2)
    alone = feed.make_read(mount)(w.frames, spec, "B", None, None)
    got = feed.make_read(mount, pool)(w.frames, spec, "B", None, None)
    assert [pickle.dumps(r) for r in got] == [pickle.dumps(r) for r in alone]
    assert got.warnings == dict(alone.warnings, read_pool=warning)


def test_a_closing_pool_ends_the_read_instead_of_reading_in_the_thread():
    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window(2)
    with pytest.raises(rp.ReadPoolClosed):
        feed.make_read(mount, _FakePool(rp.ReadPoolClosed()))(w.frames, spec, "B", None, None)


def test_without_a_pool_or_with_one_the_first_exception_is_the_one_frame_by_frame_gave(monkeypatch):
    """Codex impl round 1 P2-1: frame 0's read raises before frame 1's scene could fail."""
    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window(2)
    broken = list(w.frames)
    broken[1] = None  # scene_from_frame cannot read it

    def bad(*a, **kw):
        raise ValueError("read failed")

    monkeypatch.setattr(feed.bd, "read_frame", bad)
    for pool in (None, _FakePool(rp.PoolUnavailable("starting"), state="starting"),
                 _FakePool(rp.ChildFailed("ValueError"), state="ready")):  # ready: the scene fails before the pool
        with pytest.raises(ValueError, match="read failed"):
            feed.make_read(mount, pool)(broken, spec, "B", None, None)


def test_a_worker_closed_directly_closes_its_pool_too():
    """Codex impl round 1 P2-6: assembled without closers, ``worker.close()`` still reaps the children."""
    import time

    from test_real_loop_recognition import DEC, PID, REAR

    spec, mount, _w = _pool_window(1)
    recognition = {"decision": dict(DEC), "params": None, "b_observe_distance_m": 1.75, "c_stop_distance_m": 0.8}
    made = feed.build_setup(ring=_ring(), mount=mount, spec=spec, spec_hash="sh", recognition=recognition,
                            config_hash="ch", pallet_id=PID, check_pallet_pose=(0.0, 0.0, 0.0), map_id="m",
                            rear_offset_m=REAR, clock=lambda: 0)
    pool = made.read_pool
    end = time.monotonic() + 60
    while pool.state == "starting" and time.monotonic() < end:
        time.sleep(0.05)
    procs = list(pool._procs)  # noqa: SLF001
    made.setup.worker.close()
    assert pool.state == "closed" and procs and all(p.returncode is not None for p in procs)


def test_frames_given_once_are_read_on_the_fallback_too():
    """Codex impl round 2 P2-3: an iterator of frames survives the pool's refusal."""
    import pickle

    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window(2)
    alone = feed.make_read(mount)(w.frames, spec, "B", None, None)
    pool = _FakePool(rp.ChildFailed("ValueError"), state="ready")
    got = feed.make_read(mount, pool)(iter(w.frames), spec, "B", None, None)
    assert [pickle.dumps(r) for r in got] == [pickle.dumps(r) for r in alone]


def test_an_assembly_that_fails_after_the_pool_started_leaves_no_children():
    """Codex impl round 2 P2-4: without closers nobody else could close them."""
    import time

    from forklift_core.live import read_pool as rp
    from test_real_loop_recognition import DEC, PID, REAR

    spec, mount, _w = _pool_window(1)
    made = []
    real = rp.ReadPool.start

    def keep(self):
        made.append(self)
        return real(self)

    recognition = {"decision": dict(DEC, range_half_deg="invalid"), "params": None, "b_observe_distance_m": 1.75,
                   "c_stop_distance_m": 0.8}
    import pytest as _pt

    mp = _pt.MonkeyPatch()
    mp.setattr(rp.ReadPool, "start", keep)
    try:
        with _pt.raises(Exception):
            feed.build_setup(ring=_ring(), mount=mount, spec=spec, spec_hash="sh", recognition=recognition,
                             config_hash="ch", pallet_id=PID, check_pallet_pose=(0.0, 0.0, 0.0), map_id="m",
                             rear_offset_m=REAR, clock=lambda: 0)
    finally:
        mp.undo()
    assert len(made) == 2  # the looks' and the way in's
    for pool in made:
        assert pool.state == "closed"
        pool._starter.join(10)  # noqa: SLF001
        for proc in pool._procs:  # noqa: SLF001
            proc.wait(timeout=10)
    _ = time


def test_a_pool_closing_during_the_fallback_reads_no_further_frame(monkeypatch):
    """Codex impl round 3 P2-1."""
    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window(3)
    pool = _FakePool(rp.ChildFailed("ValueError"), state="ready")
    real = feed.bd.read_frame
    calls = []

    def read_then_close(*a, **kw):
        calls.append(1)
        pool.state = "closed"  # close arrives while the first fallback frame is read
        return real(*a, **kw)

    monkeypatch.setattr(feed.bd, "read_frame", read_then_close)
    with pytest.raises(rp.ReadPoolClosed):
        feed.make_read(mount, pool)(w.frames, spec, "B", None, None)
    assert len(calls) == 1


# --- the parent's fallback read behind the loop's gate (2026-12-07 Jetson, Codex GIL rounds 1-2 P2) ---------------
def _shut_gate():
    g = feed.ParentReadGate()
    g.publish(False)
    return g


def test_a_fallback_read_is_refused_while_the_gate_is_shut(monkeypatch):
    """A window accepted disarmed, the pool lost later while a mission armed: the control loop's process does not
    read it (its reads stalled the loop's thread)."""
    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window(2)
    calls = []
    real = feed.bd.read_frame
    monkeypatch.setattr(feed.bd, "read_frame", lambda *a, **kw: calls.append(1) or real(*a, **kw))
    for pool in (_FakePool(rp.PoolUnavailable("starting"), state="starting"),
                 _FakePool(rp.PoolUnavailable("stalled"), state="broken", reason="stalled"),
                 _FakePool(rp.ChildFailed("ValueError"), state="ready")):
        gate = _shut_gate()
        with pytest.raises(feed.ParentReadRefused, match="outputs_open"):
            feed.make_read(mount, pool, gate)(w.frames, spec, "B", None, None)
        assert gate.reading == 0
    assert calls == []


def test_an_arm_while_a_fallback_frame_is_read_waits_and_the_next_frame_is_refused(monkeypatch):
    """Codex GIL round 2 P2-1: the ARM asked during a frame read here is held; once that frame ends the ARM's check
    shuts the gate in the same step and the next frame is not read."""
    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window(3)
    pool = _FakePool(rp.ChildFailed("ValueError"), state="ready")
    gate = feed.ParentReadGate()
    real = feed.bd.read_frame
    held = []

    def read_with_an_arm_asked(*a, **kw):
        held.append(gate.hold_arm())  # the loop's ARM check while this frame is read
        return real(*a, **kw)

    monkeypatch.setattr(feed.bd, "read_frame", read_with_an_arm_asked)
    real_leave = gate.leave

    def leave_then_arm():
        real_leave()
        held.append(gate.hold_arm())  # the next tick's check, between frames: no frame read -> the gate shuts

    gate.leave = leave_then_arm
    with pytest.raises(feed.ParentReadRefused):
        feed.make_read(mount, pool, gate)(w.frames, spec, "B", None, None)
    assert held == [True, False] and gate.reading == 0 and not gate.allowed


def test_a_failing_fallback_frame_still_leaves_the_gate(monkeypatch):
    from forklift_core.live import read_pool as rp

    spec, mount, w = _pool_window(2)
    gate = feed.ParentReadGate()

    def bad(*a, **kw):
        raise ValueError("read failed")

    monkeypatch.setattr(feed.bd, "read_frame", bad)
    with pytest.raises(ValueError):
        feed.make_read(mount, _FakePool(rp.ChildFailed("ValueError"), state="ready"), gate)(
            w.frames, spec, "B", None, None)
    assert gate.reading == 0 and gate.allowed


def test_the_pools_children_still_read_while_the_gate_is_shut():
    import pickle

    spec, mount, w = _pool_window(2)
    alone = feed.make_read(mount)(w.frames, spec, "B", None, None)

    class _Ready:
        state, reason = "ready", None

        def read(self, scenes, spec_, stage, params, through):
            return [feed.bd.read_frame(s, spec_, stage=stage, b_openings_through=through) for s in scenes]

    got = feed.make_read(mount, _Ready(), _shut_gate())(w.frames, spec, "B", None, None)
    assert [pickle.dumps(r) for r in got] == [pickle.dumps(r) for r in alone]


def test_without_a_pool_the_thread_reads_as_before_whatever_the_gate():
    """read_workers=0 is the explicit old path: unchanged."""
    import pickle

    spec, mount, w = _pool_window(2)
    alone = feed.make_read(mount)(w.frames, spec, "B", None, None)
    got = feed.make_read(mount, None, _shut_gate())(w.frames, spec, "B", None, None)
    assert [pickle.dumps(r) for r in got] == [pickle.dumps(r) for r in alone]


def test_a_feed_with_a_pool_carries_its_gate():
    import time

    from test_real_loop_recognition import DEC, PID, REAR

    spec, mount, _w = _pool_window(1)
    recognition = {"decision": dict(DEC), "params": None, "b_observe_distance_m": 1.75, "c_stop_distance_m": 0.8}
    made = feed.build_setup(ring=_ring(), mount=mount, spec=spec, spec_hash="sh", recognition=recognition,
                            config_hash="ch", pallet_id=PID, check_pallet_pose=(0.0, 0.0, 0.0), map_id="m",
                            rear_offset_m=REAR, clock=lambda: 0)
    try:
        assert isinstance(made.parent_gate, feed.ParentReadGate)
    finally:
        made.setup.worker.close()
    off = feed.build_setup(ring=_ring(), mount=mount, spec=spec, spec_hash="sh", recognition=recognition,
                           config_hash="ch", pallet_id=PID, check_pallet_pose=(0.0, 0.0, 0.0), map_id="m",
                           rear_offset_m=REAR, clock=lambda: 0, read_workers=0)
    try:
        assert off.parent_gate is None
    finally:
        off.setup.worker.close()
    _ = time


class _RecordingPool:
    state, reason = "ready", None

    def __init__(self):
        self.params = []

    def read(self, scenes, spec, stage, params, through):
        self.params.append(params)
        return [bd_read(s, spec, stage=stage, b_openings_through=through, params=params) for s in scenes]


def bd_read(*a, **k):
    return feed.bd.read_frame(*a, **k)


@pytest.mark.parametrize("pool", [None, "starting", "ready"])
def test_with_the_gpu_count_on_the_parent_reads_on_the_cpu_and_the_children_get_it_on(monkeypatch, pool):
    """Plan docs/plans/2026-12-09-gpu-ransac-count.md 3 (Codex plan round 1 P2-2): no CUDA context in the loop's
    process; the pool's children are handed the site's params as they are."""
    import dataclasses

    from forklift_core.perception import bundled_recognition as br

    on = dataclasses.replace(br.BundledParams(), ransac_count_gpu=True)
    seen = []
    real = feed.bd.read_frame

    def spy(*a, **k):
        seen.append(k.get("params"))
        return real(*a, **k)

    monkeypatch.setattr(feed.bd, "read_frame", spy)
    spec, mount, w = _pool_window(2)
    if pool == "ready":
        p = _RecordingPool()
        feed.make_read(mount, p)(w.frames, spec, "B", on, None)
        assert p.params == [on] and all(x is on for x in seen)  # the children's reads (in this fake, here)
    else:
        p = None if pool is None else _FakePool(None, state="starting")
        feed.make_read(mount, p)(w.frames, spec, "B", on, None)
        assert len(seen) == 2 and all(x == dataclasses.replace(on, ransac_count_gpu=False) for x in seen)


# --- the deck while the forks go in ---------------------------------------------------------------------------------
class _DeckPool:
    """The read pool's children, in this process: what each read was asked with."""

    def __init__(self, answers):
        self.state, self.answers, self.asked = "ready", list(answers), []

    def read(self, scenes, deck, stage, params, through):
        assert stage == "deck" and len(scenes) == 1
        self.asked.append((scenes[0], *through))
        got = self.answers.pop(0)
        if isinstance(got, Exception):
            raise got
        return [(got, "the floor's pose")]


def _step(look, now, face, odom=(0.0, 0.0, 0.0)):
    row = look.step(now, face, 0.95, odom, -0.34)
    for t in threading.enumerate():
        if t.name == "deck-look":
            t.join(10)
    return row


def test_the_deck_is_read_beside_the_insert_and_its_frames_are_kept(tmp_path):
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.deck_tracking import DeckRead

    r, t = _ring(), {"now": _now(0)}
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=0.0)
    read = DeckRead((0.90, 0.004, 0.0), "", ("left", "right"), 4000, 0.001, 0.455)
    pose = RigidTransform("camera_optical_frame", "base_link", np.eye(3), np.zeros(3))
    pool = _DeckPool([DeckRead(None, "no_plane"), read, read, RuntimeError("x")])
    pool.read_, pool.read = pool.read, lambda *a: [(g, pose) for g, _ in pool.read_(*a)]
    (tmp_path / "on").write_text("")
    look = feed.DeckLook(feed.RingAdapter(r, clock=lambda: t["now"]), mount, pool, _spec_pair()[0], record_dir=tmp_path / "d",
                         steer_file=tmp_path / "on")
    assert look.end() is None  # nothing was going on
    rows = []
    for i in range(4, 29, 5):
        _feed(r, 5, start=i - 4)
        t["now"] = _now(i)
        rows.append(_step(look, _now(i), (0.97, 0.0, 0.0)))
        rows.append(_step(look, _now(i) + 1, (0.97, 0.0, 0.0)))  # too soon for another
    rows = [x for x in rows if x]
    assert [x.get("why") for x in rows] == ["no_plane", None, None, "failed:RuntimeError", "failed:IndexError"]
    assert rows[1]["tip_m"] == pytest.approx(-0.05) and rows[1]["side_m"] == pytest.approx(0.004)
    assert [a[2] for a in pool.asked[:4]] == [True, True, False, False]  # the floor is looked for until a frame read
    assert pool.asked[0][1] == (0.97, 0.0, 0.0) and pool.asked[2][1][0] == pytest.approx(0.90)
    end = look.end()
    assert end["reads"] == 2 and end["missed"] == 1 and look.end() is None
    kept = sorted((tmp_path / "d").iterdir())
    assert len(kept) == 5  # every frame looked at, also those whose read raised
    with np.load(kept[0]) as z:
        assert z["z16"].shape == (6, 8) and float(z["scale"]) == 0.001 and len(z["k"]) == 4


@pytest.mark.parametrize("on, reads", [(True, 10), (False, 2)])
def test_a_deck_looked_at_for_the_record_alone_is_read_once_a_second(tmp_path, on, reads):
    """The truck, 2026-12-28: a read each 200 ms had half its cycles over 20 ms."""
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.deck_tracking import DeckRead

    r, t, switch = _ring(), {"now": _now(0)}, tmp_path / "insert_steer"
    if on:
        switch.write_text("")
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=0.0)
    pose = RigidTransform("camera_optical_frame", "base_link", np.eye(3), np.zeros(3))
    pool = _DeckPool([DeckRead((0.90, 0.0, 0.0), "", ("left", "right"), 4000, 0.001, 0.455)] * 20)
    pool.read_, pool.read = pool.read, lambda *a: [(g, pose) for g, _ in pool.read_(*a)]
    look = feed.DeckLook(feed.RingAdapter(r, clock=lambda: t["now"]), mount, pool, _spec_pair()[0], steer_file=switch)
    began = _now(4)
    _feed(r, 5, start=0)
    t["now"] = began
    for k in range(10):  # 0 to 1.8 s, each 200 ms
        _step(look, began + k * 200 * 10**6, (0.97, 0.0, 0.0))
    assert len(pool.asked) <= reads and (look._begun - began) == (1800 if on else 1000) * 10**6  # noqa: SLF001


@pytest.mark.parametrize("on", [True, False])
def test_the_insert_is_told_where_the_truck_is_from_the_third_read_only_with_the_switch(tmp_path, on):
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.deck_tracking import DeckRead

    r, t, switch = _ring(), {"now": _now(0)}, tmp_path / "insert_steer"
    if on:
        switch.write_text("")
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=0.0)
    pose = RigidTransform("camera_optical_frame", "base_link", np.eye(3), np.zeros(3))
    pool = _DeckPool([DeckRead((0.90, y, 0.03), "", ("left", "right"), 4000, 0.001, 0.455) for y in (0.010, 0.150, 0.012)])
    pool.read_, pool.read = pool.read, lambda *a: [(g, pose) for g, _ in pool.read_(*a)]
    look = feed.DeckLook(feed.RingAdapter(r, clock=lambda: t["now"]), mount, pool, _spec_pair()[0], steer_file=switch)
    look.RECORD_NS = look.EVERY_NS
    seen = []
    for i in range(4, 19, 5):
        _feed(r, 5, start=i - 4)
        t["now"] = _now(i)
        for late in (0, 1):
            _step(look, _now(i) + late, (0.97, 0.0, 0.0))
            seen.append(look.seen)
    assert seen[:-1] == [None] * 5
    # the pallet to the left, the truck to its right by where the deck's middle is; the heading the map's, not the camera's 0.03 rad
    aside = -(0.012 + 0.1475 * 0.03)
    assert seen[-1] == (pytest.approx((aside, 0.0), abs=1e-4) if on else None)
    if on:  # and on by the wheels: 10 cm and 0.02 rad
        _step(look, _now(14) + 2, (0.87, 0.0, -0.02), odom=(0.10, 0.0, 0.02))
        assert look.seen == pytest.approx((aside, 0.02), abs=1e-4)
    # the last three, steered by or not, and when the newest was taken (docs/plans/2026-12-29-lines-up-again.md)
    # the axle 1.24 m before the face and turned 0.03 rad to its right by the camera; and 10 cm on that way
    beside = -0.012 + 1.24 * 0.03 - (0.10 * 0.03 if on else 0.0)
    assert look.newest[:2] == pytest.approx((beside, -0.03 + (0.02 if on else 0.0)), abs=1e-4) and look.newest[2] <= _now(14)
    # the face read 0.90 m before base_link, the axle 0.34 m behind that, 10 cm rolled on since
    assert look.newest[3] == pytest.approx(0.90 + 0.34 - (0.10 if on else 0.0), abs=0.003)
    took = look.newest[2]
    pool.read_ = lambda *a: [(DeckRead(None, "few_points", (), 0, None, None), None)]
    _feed(r, 5, start=15)
    for late in (0, 1):  # a frame without the deck in it says nothing new
        _step(look, _now(19) + late, (0.87, 0.0, 0.0), **({"odom": (0.10, 0.0, 0.02)} if on else {}))
    assert look.newest[2] == took
    assert look.end()["steered"] is on and look.seen is None


def test_a_slow_read_of_the_deck_is_waited_for_and_no_other_is_begun():
    pool, go = _DeckPool([]), threading.Event()
    pool.read = lambda *a: (pool.asked.append(a), go.wait(10), [])[2]
    r = _ring()
    _feed(r, 5, start=0)
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=0.0)
    look = feed.DeckLook(feed.RingAdapter(r, clock=lambda: _now(4)), mount, pool, _spec_pair()[0])
    for i in range(20):  # 4 s of ticks, a read due each 0.2 s
        look.step(_now(4) + i * 200_000_000, (0.97, 0.0, 0.0), 0.95, (0.0, 0.0, 0.0), -0.34)
    slow = [t for t in threading.enumerate() if t.name == "deck-look"]
    assert len(slow) == 1
    go.set()
    slow[0].join(10)
    assert len(pool.asked) == 1
    for i in (20, 21):  # what came is taken, and the next begun
        look.step(_now(4) + i * 200_000_000, (0.97, 0.0, 0.0), 0.95, (0.0, 0.0, 0.0), -0.34)
    for t in threading.enumerate():
        if t.name == "deck-look":
            t.join(10)
    assert look._begun > _now(4)  # noqa: SLF001


def test_a_whole_shape_read_two_seconds_late_is_of_its_own_frame_and_holds_no_tick(tmp_path):
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.deck_tracking import DeckRead

    r, t, go, asked = _ring(), {"now": _now(4)}, threading.Event(), threading.Event()
    _feed(r, 5, start=0)
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=0.0)
    pose = RigidTransform("camera_optical_frame", "base_link", np.eye(3), np.zeros(3))
    pool = _DeckPool([])
    read = DeckRead((0.85, 0.0, 0.0), "", ("left", "right"), 4000, 0.001, 0.455, whole=(0.87, 0.0, 0.0))
    pool.read = lambda *a: (pool.asked.append(a[-1]), asked.set(), go.wait(10), [(read, pose)])[3]
    spec = _spec_pair()[0]
    look = feed.DeckLook(feed.RingAdapter(r, clock=lambda: t["now"]), mount, pool, spec)
    try:
        for i in range(100):  # 2 s of ticks, the truck going 10 cm further in; none waits for the read, which is not let go yet
            assert look.step(_now(4) + i * 20_000_000, (0.87 - 0.001 * i, 0.0, 0.0), 0.95, (0.001 * i, 0.0, 0.0), -0.34) is None
            assert i or asked.wait(10)
        assert len(pool.asked) == 1 and pool.asked[0][2] is spec
    finally:
        reading = [x for x in threading.enumerate() if x.name == "deck-look"]
        go.set()
        for x in reading:
            x.join(10)
    row = look.step(_now(4) + 2_000_000_000, (0.77, 0.0, 0.0), 0.95, (0.10, 0.0, 0.0), -0.34)
    assert row["tip_m"] == pytest.approx(-0.08) and row["took_ms"] >= 1990 and row["t1_ns"] <= _now(4)  # as deep as it was then


@pytest.mark.parametrize("on", [True, False])
def test_the_insert_steered_by_the_deck_never_waits_for_the_whole_shape(tmp_path, on):
    """Codex 2026-12-29: 0.48 s more before the deck's good read, and the side's 1 s of silence had ended the insert."""
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.deck_tracking import DeckRead

    r, t, switch = _ring(), {"now": _now(4)}, tmp_path / "insert_steer"
    if on:
        switch.write_text("")
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=0.0)
    pose = RigidTransform("camera_optical_frame", "base_link", np.eye(3), np.zeros(3))
    pool, spec = _DeckPool([]), _spec_pair()[0]
    pool.read = lambda *a: (pool.asked.append(a[-1]), [(DeckRead((0.90, 0.0, 0.0), "", ("left", "right"), 4000, 0.001, 0.455), pose)])[1]
    look = feed.DeckLook(feed.RingAdapter(r, clock=lambda: t["now"]), mount, pool, spec, steer_file=switch)
    for i in range(4, 44):  # each frame a new one
        _feed(r, 1, start=i)
        t["now"] = _now(i)
        _step(look, _now(i), (0.97, 0.0, 0.0))
    assert len(pool.asked) >= 2 and all(a[2] is (None if on else spec) for a in pool.asked)


def test_no_deck_is_read_while_the_pool_is_not_ready():
    pool = _DeckPool([])
    pool.state = "broken"
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=0.0)
    look = feed.DeckLook(feed.RingAdapter(_ring(), clock=lambda: _now(0)), mount, pool, _spec_pair()[0])
    assert _step(look, _now(0), (0.97, 0.0, 0.0)) is None and _step(look, _now(9), (0.97, 0.0, 0.0)) is None


@pytest.mark.parametrize("pool", ["none", "ready", "broken"])
def test_cs_frames_are_read_three_together_by_the_pallets_whole_shape(pool):
    """7 frames go as 3 and 4, put together where the read runs (the pool's child too), and come back as 7 reads."""
    import dataclasses

    from forklift_core.live import read_pool as rp
    from forklift_core.perception.bundled_recognition import BundledParams
    from test_bundled_layered_front import _spec

    spec, sent = _spec(), []
    frames = _z16_frames(spec, 7, face_x=0.75, y=0.03, yaw_deg=4.0)
    mount = feed.Mount(transform=frames[0][2], record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    given = [{"z16": z, "depth_scale": 0.001, "intrinsics": i, "lift_m": 0.0} for z, i, _ in frames]
    params = dataclasses.replace(BundledParams(whole_frames=3), look_at=(0.80, 0.0, 0.0, 0.30, 20.0))

    class Pool:
        state, reason = pool, "died"

        def read(self, scenes, spec, stage, params, through):
            sent.extend(scenes)
            return [bd.read_frame(s, spec, stage=stage, params=params, b_openings_through=through) for s in scenes]

    reads = feed.make_read(mount, None if pool == "none" else Pool())(given, spec, "C", params, True)
    assert [len(s) for s in sent] == ([3, 4] if pool == "ready" else [])
    assert len(reads) == 7 and (reads.warnings.get("read_pool") is not None) == (pool == "broken")
    for r in reads:
        (e,) = r.entries
        assert e.identity == "confirmed_shape"
        assert abs(e.x - 0.75) < 0.006 and abs(e.y - 0.03) < 0.004 and abs(math.degrees(e.yaw) - 4.0) < 0.8
    assert rp.DEFAULT_READ.endswith(":read_frame")
    # B, or a C without a place told, reads frame by frame
    assert len(feed.make_read(mount)(given[:2], spec, "C", BundledParams(whole_frames=3), True)) == 2


# --- the look read while it is taken (docs/plans/2026-12-30-pallet-read-time.md) --------------------------------------
class _Coming:
    """An adapter whose frames come as ``more`` says."""

    def __init__(self, frames):
        self.frames, self.n = frames, 0

    def now_ns(self):
        return 0

    def more(self, n):
        self.n += n

    def window(self, _from, _to, n, min_n=None):
        from types import SimpleNamespace

        got = self.frames[:self.n][-n:]
        return SimpleNamespace(frames=tuple(got)) if len(got) >= (min_n or n) else None


class _TellsPool:
    """Reads nothing: says which frames it was given, and when."""

    def __init__(self):
        self.state, self.reason, self.given, self.calls = "ready", None, [], 0

    def read(self, scenes, spec, stage, params, through, dropped=None):
        self.calls += 1
        out = []
        for s in scenes:
            self.given.append(tuple(x.captured_at_ns if hasattr(x, "captured_at_ns") else x for x in s))
            out.append(tuple(bd.FrameRead((), counts={"whole:nothing_measured": 1}) for _ in s))
        return out


def _ahead(n=15):
    import dataclasses

    from forklift_core.perception.bundled_recognition import BundledParams

    z = np.full((6, 8), 1000, np.uint16)
    frames = [{"frame_number": 100 + i, "t0_ns": 1 + i, "t1_ns": 2 + i, "z16": z, "depth_scale": 0.001, "intrinsics": INTR, "lift_m": 0.0} for i in range(n + 3)]
    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    coming, pool, spec = _Coming(frames), _TellsPool(), object()
    params = dataclasses.replace(BundledParams(whole_frames=3), look_at=(0.8, 0.0, 0.0, 0.3, 20.0))
    ahead = feed.ReadAhead(coming, mount, pool, spec)
    return frames, coming, pool, spec, params, ahead, feed.make_read(mount, pool, None, ahead)


def _until(what):
    import time

    end = time.monotonic() + 5.0
    while not what():
        assert time.monotonic() < end
        time.sleep(0.005)


def test_a_looks_first_frames_are_read_while_the_later_ones_come():
    frames, coming, pool, spec, params, ahead, read = _ahead()
    ahead.begin(0, 15, params, True)
    coming.more(3)
    _until(lambda: len(pool.given) == 1)
    coming.more(5)
    _until(lambda: len(pool.given) == 2)  # eight have come: two threes
    coming.more(7)
    got = read(frames[:15], spec, "C", params, True)
    assert len(got) == 15 and pool.calls == 1 and [len(g) for g in pool.given] == [3] * 5
    ahead.drop()


def test_a_look_that_came_to_be_of_other_frames_is_read_from_its_own():
    frames, coming, pool, spec, params, ahead, read = _ahead()
    ahead.begin(0, 15, params, True)
    coming.more(6)
    _until(lambda: len(pool.given) == 2)
    got = read(frames[1:16], spec, "C", params, True)  # the first was not among them after all
    assert len(got) == 15 and pool.calls == 2 and [len(g) for g in pool.given[-5:]] == [3] * 5


@pytest.mark.parametrize("other", ["place", "openings", "spec"])
def test_what_was_read_about_another_place_is_not_used(other):
    import dataclasses

    frames, coming, pool, spec, params, ahead, read = _ahead()
    ahead.begin(0, 15, params, True)
    coming.more(15)
    _until(lambda: len(pool.given) == 4)
    if other == "place":
        params = dataclasses.replace(params, look_at=(0.9, 0.0, 0.0, 0.3, 20.0))
    read(frames[:15], object() if other == "spec" else spec, "C", params, other != "openings")
    assert pool.calls == 2 and len(pool.given) == 4 + 5


def test_a_look_cut_short_is_read_whole_with_what_came():
    frames, coming, pool, spec, params, ahead, read = _ahead()
    ahead.begin(0, 15, params, True)
    coming.more(8)
    _until(lambda: len(pool.given) == 2)
    assert len(read(frames[:8], spec, "C", params, True)) == 8  # threes of eight are 3 and 5: the second is read again
    assert [len(g) for g in pool.given] == [3, 3, 3, 5]


def test_a_look_given_up_leaves_the_readers_to_the_next():
    frames, coming, pool, spec, params, ahead, read = _ahead()
    ahead.begin(0, 15, params, True)
    coming.more(3)
    _until(lambda: len(pool.given) == 1)
    thread = ahead._job["thread"]  # noqa: SLF001
    ahead.drop()
    thread.join(2.0)
    assert not thread.is_alive()
    ahead.begin(0, 15, params, True)
    coming.more(12)
    assert len(read(frames[:15], spec, "C", params, True)) == 15 and pool.calls == 2


def test_a_reader_that_dies_meanwhile_leaves_the_look_to_the_way_before():
    from forklift_core.live import read_pool as rp

    frames, coming, pool, spec, params, ahead, read = _ahead()
    was, pool.read = pool.read, lambda scenes, *a, **kw: (list(scenes), (_ for _ in ()).throw(rp.ChildFailed("ValueError")))
    ahead.begin(0, 15, params, True)
    coming.more(15)
    begun = ahead._job["thread"]  # noqa: SLF001
    ahead._job["turn"].wait(0.1)  # noqa: SLF001
    pool.read = was
    assert len(read(frames[:15], spec, "C", params, True)) == 15
    begun.join(2.0)
    assert not begun.is_alive() and pool.calls == 1


def test_nothing_is_begun_where_the_readers_are_not_there():
    frames, coming, pool, spec, params, ahead, read = _ahead()
    pool.state = "broken"
    ahead.begin(0, 15, params, True)
    assert ahead._job is None  # noqa: SLF001


def _number(pool):
    """The pool's reads carry their frame's own depth."""
    def read(scenes, spec, stage, params, through, dropped=None):
        out = [tuple(bd.FrameRead((), counts={"at": float(x.depth_m[0, 0])}) for x in s) for s in scenes]
        return out
    pool.read = read


def test_a_given_up_looks_late_read_neither_takes_the_nexts_reads_nor_leaves_it_its_own():
    """Codex: A waits at the worker, is given up; B begins at the same place; A's read comes first, then B's."""
    frames, coming, pool, spec, params, ahead, read = _ahead(33)
    _number(pool)
    for i, f in enumerate(frames):
        f["z16"] = np.full((6, 8), 1000 + i, np.uint16)
    ahead.begin(0, 15, params, True)
    a = [r.counts["at"] for r in read(frames[:15], spec, "C", params, True)]
    b = [r.counts["at"] for r in read(frames[18:33], spec, "C", params, True)]
    alone = feed.make_read(ahead._mount, pool)  # noqa: SLF001
    assert a == [r.counts["at"] for r in alone(frames[:15], spec, "C", params, True)]
    assert b == [r.counts["at"] for r in alone(frames[18:33], spec, "C", params, True)] and not set(a) & set(b)


@pytest.mark.parametrize("stage", ["B", "C"])
def test_another_looks_read_does_not_wait_for_the_one_begun(stage):
    """The begun one holds the readers until its frames are given, which come behind this read at the one worker."""
    import dataclasses
    import time

    frames, coming, pool, spec, params, ahead, read = _ahead()
    lock, real = threading.Lock(), pool.read

    def one_at_a_time(*a, **kw):
        with lock:
            return real(*a, **kw)

    pool.read = one_at_a_time
    ahead.begin(0, 15, params, True)
    coming.more(3)
    _until(lambda: len(pool.given) == 1)
    if stage == "B":
        real_b = pool.read
        pool.read = lambda scenes, *a, **kw: real_b([(s,) for s in scenes], *a, **kw) if not kw else real_b(scenes, *a, **kw)
    t = time.monotonic()
    read(frames[:3], spec, stage, dataclasses.replace(params, look_at=(1.4, 0.0, 0.0, 0.3, 20.0)), True)
    assert time.monotonic() - t < 2.0


def test_nothing_is_begun_while_the_worker_reads_another_look():
    frames, coming, pool, spec, params, ahead, read = _ahead()
    with ahead.reading(None, spec, params, True) as early:
        ahead.begin(0, 15, params, True)
        assert early is None and ahead._job is None  # noqa: SLF001
    ahead.begin(0, 15, params, True)
    assert ahead._job is not None  # noqa: SLF001
    ahead.drop()


def test_a_look_through_the_ring_and_the_reading_processes_is_the_same_begun_early_or_not():
    import dataclasses
    import pickle

    from forklift_core.live import read_pool as rp
    from forklift_core.perception.bundled_recognition import BundledParams
    from test_bundled_layered_front import _spec

    spec = _spec()
    frames = _z16_frames(spec, 6, face_x=0.75, y=0.03, yaw_deg=4.0)
    mount = feed.Mount(transform=frames[0][2], record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    r, at = _ring(), {"now": 900 * MS}
    adapter = feed.RingAdapter(r, clock=lambda: at["now"])

    def come(i):
        r.push("depth", (1000 + i * 67) * MS, 100 + i, 1000.0 + i * 67, HW, _payload(*frames[i][:2]))
        at["now"] = _now(i)

    params = dataclasses.replace(BundledParams(whole_frames=3, floor_refit=True, blade_way=True), look_at=(0.80, 0.0, 0.0, 0.30, 20.0))
    pool = rp.ReadPool(workers=2).start()
    try:
        _until(lambda: pool.state != "starting") if pool.state != "starting" else pool._starter.join(60.0)  # noqa: SLF001
        assert pool.state == "ready", pool.reason
        ahead = feed.ReadAhead(adapter, mount, pool, spec)
        ahead.begin(950 * MS, 6, params, True)
        begun = ahead._job  # noqa: SLF001
        for i in range(4):
            come(i)
        _until(lambda: len(begun["given"]) == 1)
        for i in (4, 5):
            come(i)
        w = adapter.window(950 * MS, at["now"], 6)
        early = feed.make_read(mount, pool, None, ahead)(w.frames, spec, "C", params, True)
        assert begun["out"] is not None and len(begun["given"]) == 1
        late = feed.make_read(mount, pool)(w.frames, spec, "C", params, True)
        alone = feed.make_read(mount)(w.frames, spec, "C", params, True)  # this process reads by numpy
        told = [[(repr((q.entries, q.floor, q.counts)), pickle.dumps(q.low), pickle.dumps(q.ahead)) for q in reads] for reads in (early, late, alone)]
        assert told[0] == told[1] == told[2] and "confirmed_shape" in told[0][0][0]
        assert early.warnings == late.warnings
    finally:
        pool.close()
