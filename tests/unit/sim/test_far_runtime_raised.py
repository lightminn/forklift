"""The far runtime's raised-job diagnostics: the 6-DOF truth face (A2b plan 2.3, test 5)."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from tools import instance_rig
from tools import recognition_scenes as rs
from tools import recognition_truth as rt

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location("far_recognition_runtime_raised",
                                              ROOT / "sim/isaac/far_recognition_runtime.py")
R = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(R)
EPAL = rs.known_spec("epal6")
CAMERA = np.array(instance_rig.PERCEPTION_CAMERA.xyz_m, float)


def _runtime(shape="epal6", spacing=0.3725):
    spec = rs.known_spec(shape)
    return R.FarRuntime(fork_spacing=spacing, pallet_depth_m=spec.overall_depth_m, pallet_shape=shape,
                        zone_centre_xy=(2.5, 0.0), zone_radius_m=0.6, camera_x_m=float(CAMERA[0]), dt=1 / 120)


def _q(roll=0.0, pitch=0.0, yaw=0.0):
    """wxyz of R_z(yaw) R_y(pitch) R_x(roll)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def _mat(roll=0.0, pitch=0.0, yaw=0.0):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw),
                              math.sin(yaw))
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def test_a_level_capture_matches_the_planar_truth_face_at_the_pallets_height():
    run = _runtime()
    pallet = ((2.5, 0.1, 0.13), _q(yaw=0.05))
    got = run.raised_truth_face(((0.0, 0.0, 0.0), _q()), pallet, 0.05, CAMERA)
    want = run.truth_face((0.0, 0.0, 0.0), (2.5, 0.1, 0.05), 0.05, support_z_m=0.13)
    for k in ("left_m", "right_m"):
        assert got[k] == pytest.approx(want[k], abs=1e-9)
    assert got["insertion_yaw_rad"] == pytest.approx(want["insertion_yaw_rad"], abs=1e-12)
    assert (got["axis"], got["sign"]) == (want["axis"], want["sign"])


def test_a_floor_pick_seen_pitched_gives_negative_pocket_heights_without_an_error():
    """Codex r5 P1: aisle_rack_level picks from the floor; pitched -0.5 deg the floor 2.5 m ahead is about -21.8 mm in
    base_link, which fork_fit refuses as a support height. The 6-DOF transform keeps it."""
    run = _runtime()
    pitch = math.radians(-0.5)
    got = run.raised_truth_face(((0.0, 0.0, 0.0), _q(pitch=pitch)), ((2.5, 0.0, 0.0), _q()), 0.0, CAMERA)
    local = [f for f in rt.face_poses(EPAL, rt.Placement(0.0, 0.0, 0.0, 0.0), run.setup, run.site.get("epal6"))
             if f[2] == pytest.approx(0.0) or abs(R._wrap(f[2])) < 1e-9][0]
    for key, p in (("left_m", local[3]), ("right_m", local[4])):
        want = _mat(pitch=pitch).T @ (np.asarray(p) + np.array((2.5, 0.0, 0.0)))
        assert got[key] == pytest.approx(tuple(want), abs=1e-12)
    floor_ahead = _mat(pitch=pitch).T @ np.array((2.5, 0.0, 0.0))
    assert floor_ahead[2] == pytest.approx(-0.0218, abs=5e-4)


def test_roll_and_an_oblique_entry_give_each_pocket_its_own_height():
    run = _runtime()
    roll, yaw_p = math.radians(0.5), 0.4
    base = ((0.2, -0.1, 0.0), _q(roll=roll, yaw=0.1))
    pallet = ((2.6, 0.5, 0.13), _q(yaw=yaw_p))
    got = run.raised_truth_face(base, pallet, yaw_p - 0.1, CAMERA)
    assert abs(got["left_m"][2] - got["right_m"][2]) > 1e-3
    rb, rp = _mat(roll=roll, yaw=0.1), _mat(yaw=yaw_p)
    faces = rt.face_poses(EPAL, rt.Placement(0.0, 0.0, 0.0, 0.0), run.setup, run.site.get("epal6"))
    f = [f for f in faces if (f[0], f[1]) == (got["axis"], got["sign"])][0]
    for key, p in (("left_m", f[3]), ("right_m", f[4])):
        want = rb.T @ (rp @ np.asarray(p) + np.array(pallet[0]) - np.array(base[0]))
        assert got[key] == pytest.approx(tuple(want), abs=1e-12)
    a3 = rb.T @ rp @ np.array((math.cos(f[2]), math.sin(f[2]), 0.0))
    assert got["insertion_yaw_rad"] == pytest.approx(math.atan2(a3[1], a3[0]), abs=1e-12)


def test_the_facing_test_is_three_dimensional():
    """Codex r7 P2: under roll the xy projection drops the height term; here it says facing, the 3D test does not."""
    r = math.radians(0.5)
    a3 = np.array((0.0, math.cos(r), math.sin(r)))
    centre = np.array((2.0, 0.00087, 0.10))
    camera = np.array((0.75, 0.0, 0.27))
    xy = float(-a3[:2] @ (camera[:2] - centre[:2])) > 0
    assert xy is True and R.facing_3d(a3, centre, camera) is False


def test_the_raised_face_reports_a_ten_millimetre_high_pallet_as_ten_millimetres():
    """Plan 2.3: passing the nominal surface (0.13) would hide a pallet sitting 10 mm high; the truth pose does not."""
    run = _runtime()
    nominal = run.raised_truth_face(((0.0, 0.0, 0.0), _q()), ((2.5, 0.0, 0.13), _q()), 0.0, CAMERA)
    high = run.raised_truth_face(((0.0, 0.0, 0.0), _q()), ((2.5, 0.0, 0.14), _q()), 0.0, CAMERA)
    assert high["left_m"][2] - nominal["left_m"][2] == pytest.approx(0.010, abs=1e-12)


def test_a_floor_stop_keeps_its_job_keys():
    run = _runtime()
    from forklift_core.perception.scene_dataset import SceneInput  # noqa: F401
    job_keys = {"kind", "leg", "scene", "ids", "scene_input", "rel_ns", "control_base", "odom_base", "truth_base",
                "truth_pallet", "detector_observation", "instruction"}
    scene = instance_rig.render_instances([rt.placed_boxes(rt.instance_boxes(EPAL, ()),
                                                           rt.Placement(2.5, 0.0, 0.0, 0.0))]).scene
    job = run.stop_submit(scene, None, initial_time_s=0.0, control_base=(0.0, 0.0, 0.0), odom_base=(0.0, 0.0, 0.0),
                          truth_base=(0.0, 0.0, 0.0), truth_pallet=(2.5, 0.0, 0.0))
    assert set(job) == job_keys
    raised = run.stop_submit(scene, None, initial_time_s=0.0, control_base=(0.0, 0.0, 0.0),
                             odom_base=(0.0, 0.0, 0.0), truth_base=(0.0, 0.0, 0.0), truth_pallet=(2.5, 0.0, 0.0),
                             raised_capture={"x": 1}, raised_truth={"y": 2})
    assert set(raised) == job_keys | {"raised_capture", "raised_truth"}


def test_a_drive_frame_over_the_tilt_limit_is_skipped_before_the_fit():
    """A2b plan 2.3 (a): a raised job hands the frame its tilt window; over the limit the frame is recorded as skipped
    ("tilt") and no scene is built. Without the argument (a floor job) the record has no tilt key."""
    run = _runtime()
    depth = np.full((4, 4), 2.0)
    ids = np.zeros((4, 4), np.int16)
    job = run.drive_submit(3, 0.5, np.zeros((4, 4, 3), np.uint8), depth, ids, None, None,
                           tilt={"max_tilt_rad": 0.002, "exceeded": True})
    assert job["scene"] is None and job["record"]["skipped"] == "tilt"
    assert job["record"]["tilt_max_rad"] == pytest.approx(0.002)
    record = run.drive_apply(job, None)
    assert record["skipped"] == "tilt" and run.frame_records[-1] is record
    floor = run.drive_submit(4, 0.5, None, None, None, None, None)
    assert "tilt_max_rad" not in floor["record"] and floor["record"]["skipped"] != "tilt"
    under = run.drive_submit(5, 0.5, None, None, None, None, None, tilt={"max_tilt_rad": 0.0001, "exceeded": False})
    assert under["record"]["tilt_max_rad"] == pytest.approx(0.0001) and under["record"]["skipped"] != "tilt"
