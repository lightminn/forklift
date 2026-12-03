"""The calibration arithmetic behind tools/real_calibrate.py (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4),
on synthetic input with known answers."""

import math

import numpy as np
import pytest

from forklift_core.station import calibration as cal
from forklift_core.station.calibration import CalibrationRefused

G = 9.81


# --- imu-level ------------------------------------------------------------------------------------------------------------
def _accel(direction, n=1000, noise=0.01, norm=G, seed=0):
    rng = np.random.default_rng(seed)
    d = np.asarray(direction, float) / np.linalg.norm(direction)
    return [tuple(norm * d + rng.normal(0, noise, 3)) for _ in range(n)]


def test_level_reference_is_the_mean_direction():
    want = np.array([0.0, -0.5, 0.866])
    res = cal.level_reference(_accel(want), deck_level_deg=0.2, level_tol_deg=5.0)
    assert np.allclose(res.ref, want / np.linalg.norm(want), atol=1e-3)
    assert abs(res.norm_mean - G) < 0.01 and res.n == 1000


def test_level_reference_refusals():
    with pytest.raises(CalibrationRefused) as e:
        cal.level_reference(_accel([0, 0, 1]), deck_level_deg=0.8, level_tol_deg=5.0)
    assert e.value.code == "deck_not_level"
    with pytest.raises(CalibrationRefused) as e:
        cal.level_reference(_accel([0, 0, 1], norm=9.3), deck_level_deg=0.1, level_tol_deg=5.0)
    assert e.value.code == "accel_norm"
    with pytest.raises(CalibrationRefused) as e:  # shaken: directions spread more than tol / 5
        cal.level_reference(_accel([0, 0, 1], noise=0.5), deck_level_deg=0.1, level_tol_deg=5.0)
    assert e.value.code == "accel_spread"


# --- lidar-mount ----------------------------------------------------------------------------------------------------------
def _wall_scan(theta_s_deg, dist, *, half_len=1.0, noise=0.0, seed=0):
    """A straight wall whose wall-facing normal is at theta_s in the sensor frame, ``dist`` from the sensor:
    (angle_rad, range_m) pairs."""
    rng = np.random.default_rng(seed)
    t = math.radians(theta_s_deg)
    n, u = np.array([math.cos(t), math.sin(t)]), np.array([-math.sin(t), math.cos(t)])
    pts = [dist * n + s * u + noise * rng.normal() * n for s in np.linspace(-half_len, half_len, 200)]
    return [(math.atan2(p[1], p[0]), float(np.hypot(*p))) for p in pts]


@pytest.mark.parametrize("side,base_normal,s", [("front", 0.0, -1), ("left", 90.0, +1),
                                                ("rear", 180.0, +1), ("right", -90.0, -1)])
@pytest.mark.parametrize("psi_deg", [-20.0, 0.0, 20.0])
@pytest.mark.parametrize("mount_yaw_deg", [-7.0, 0.0, 12.0])
def test_lidar_yaw_sign_table(side, base_normal, s, psi_deg, mount_yaw_deg):
    """The truck turned by psi from square to the wall; the tape distances along the side's outward normal give
    D1 - D2 = -s L tan(psi); the sensor sees the wall normal at (base normal - psi) - mount yaw."""
    span = 0.4
    d2 = 1.0
    d1 = d2 - s * span * math.tan(math.radians(psi_deg))
    theta_b = base_normal - psi_deg
    theta_s = theta_b - mount_yaw_deg
    scans = [_wall_scan(theta_s, 1.5, seed=i) for i in range(3)]
    res = cal.lidar_mount_yaw(scans, wall_side=side, wall_dist_m=(d1, d2), corner_span_m=span,
                              wall_sector_deg=(theta_s - 30.0, theta_s + 30.0), tape_yaw_deg=mount_yaw_deg + 1.0)
    assert res.yaw_deg == pytest.approx(mount_yaw_deg, abs=1e-6)


def test_lidar_refusals():
    good = [_wall_scan(0.0, 1.5, seed=i) for i in range(3)]
    kw = {"wall_side": "front", "wall_dist_m": (1.0, 1.0), "corner_span_m": 0.4, "wall_sector_deg": (-30.0, 30.0)}
    with pytest.raises(CalibrationRefused) as e:
        cal.lidar_mount_yaw(good, tape_yaw_deg=3.0, **kw)
    assert e.value.code == "yaw_disagrees_with_tape"
    with pytest.raises(CalibrationRefused) as e:
        cal.lidar_mount_yaw([_wall_scan(0.0, 1.5, half_len=0.3)] * 3, tape_yaw_deg=0.0, **kw)
    assert e.value.code == "wall_too_short"
    with pytest.raises(CalibrationRefused) as e:
        cal.lidar_mount_yaw([_wall_scan(0.0, 1.5, noise=0.05, seed=i) for i in range(3)], tape_yaw_deg=0.0, **kw)
    assert e.value.code == "wall_not_straight"
    with pytest.raises(CalibrationRefused) as e:
        cal.lidar_mount_yaw([_wall_scan(a, 1.5) for a in (0.0, 0.5, 1.0)], tape_yaw_deg=0.0, **kw)
    assert e.value.code == "scans_disagree"
    with pytest.raises(CalibrationRefused) as e:
        cal.lidar_mount_yaw(good[:2], tape_yaw_deg=0.0, **kw)
    assert e.value.code == "need_three_scans"


# --- camera-mount ---------------------------------------------------------------------------------------------------------
INTR = {"width": 64, "height": 48, "fx": 50.0, "fy": 50.0, "ppx": 32.0, "ppy": 24.0, "model": "brown_conrady",
        "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0]}


def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _floor_depth(height, pitch_deg, *, noise=0.0, seed=0, scale=0.001):
    """Z16 counts of a level floor seen by a camera ``height`` above it, pitched down by ``pitch_deg``."""
    rng = np.random.default_rng(seed)
    r = _rot_x(math.radians(pitch_deg))  # optical <- level camera (x right, y down, z forward), pitched down
    up_level = np.array([0.0, -1.0, 0.0])
    n = r @ up_level  # the floor's up normal in optical coordinates
    out = np.zeros((INTR["height"], INTR["width"]), np.uint16)
    for v in range(INTR["height"]):
        for u in range(INTR["width"]):
            ray = np.array([(u - INTR["ppx"]) / INTR["fx"], (v - INTR["ppy"]) / INTR["fy"], 1.0])
            denom = -ray @ n
            if denom <= 1e-6:
                continue
            z = height / denom  # ray * z lies on the plane n . p = -height
            z += noise * rng.normal()
            out[v, u] = min(65535, int(round(z / scale)))
    return out


FRAME = {"rear_axle_offset_m": 0.34, "base_z_m": 0.06}  # base_link: 0.34 m ahead of the rear axle, 0.06 m up


def test_camera_mount_from_a_floor():
    frames = [_floor_depth(0.30, 20.0, seed=i) for i in range(15)]
    res = cal.camera_mount(frames, INTR, depth_scale=0.001, xy=(0.10, 0.0), yaw_deg=0.0, nominal_pitch_deg=15.0,
                           **FRAME)
    m = np.array(res.base_from_optical).reshape(4, 4)
    assert res.height_m == pytest.approx(0.30, abs=0.003)  # above the floor
    # base_link <- optical: the taped rear-axle x moved to base_link, the floor height less base_link's own
    assert m[2, 3] == pytest.approx(0.30 - 0.06, abs=0.003)
    assert (m[0, 3], m[1, 3]) == pytest.approx((0.10 - 0.34, 0.0))
    # the optical axis points forward and 20 deg down in the base frame
    z_opt_in_base = m[:3, :3] @ np.array([0.0, 0.0, 1.0])
    assert z_opt_in_base[2] == pytest.approx(-math.sin(math.radians(20.0)), abs=0.005)
    assert z_opt_in_base[0] > 0.9
    r, t = cal.to_rotation_translation(res.base_from_optical)
    assert np.allclose(np.asarray(r), m[:3, :3]) and np.allclose(t, m[:3, 3])
    assert np.allclose(m[:3, :3] @ m[:3, :3].T, np.eye(3), atol=1e-9)


def test_camera_mount_refusals():
    kw = {"depth_scale": 0.001, "xy": (0.1, 0.0), "yaw_deg": 0.0, "nominal_pitch_deg": 20.0, **FRAME}
    with pytest.raises(CalibrationRefused) as e:
        cal.camera_mount([_floor_depth(0.30, 20.0, noise=0.03, seed=i) for i in range(15)], INTR, **kw)
    assert e.value.code == "floor_not_flat"
    empty = np.zeros((48, 64), np.uint16)
    with pytest.raises(CalibrationRefused) as e:
        cal.camera_mount([empty] * 15, INTR, **kw)
    assert e.value.code == "floor_too_few_pixels"
    with pytest.raises(CalibrationRefused) as e:
        cal.camera_mount([_floor_depth(0.30, 20.0)] * 7 + [_floor_depth(0.32, 20.0)] * 8, INTR, **kw)
    assert e.value.code == "frames_disagree"
    with pytest.raises(CalibrationRefused) as e:  # looking at a wall, not a floor: normal far from up
        cal.camera_mount([_floor_depth(0.30, 80.0)] * 15, INTR, **kw)
    assert e.value.code in ("floor_normal_off", "floor_too_few_pixels")


def test_camera_mount_at_the_shipped_resolution_fits_in_little_memory():
    """640 x 480 Z16 (config/real/depth.yaml): the plane fit must not build an N x N matrix (78 GiB at this size)."""
    import tracemalloc

    h, w = 480, 640
    intr = {"width": w, "height": h, "fx": 380.0, "fy": 380.0, "ppx": 320.0, "ppy": 240.0, "coeffs": [0.0] * 5}
    n = _rot_x(math.radians(20.0)) @ np.array([0.0, -1.0, 0.0])
    vv, uu = np.mgrid[0:h, 0:w]
    rays = np.stack([(uu - 320.0) / 380.0, (vv - 240.0) / 380.0, np.ones((h, w))], axis=-1)
    denom = -(rays @ n)
    z = np.where(denom > 1e-6, 0.30 / np.maximum(denom, 1e-6), 0.0)
    depth = np.clip(np.round(z / 0.001), 0, 65535).astype(np.uint16)
    tracemalloc.start()
    res = cal.camera_mount([depth] * 2, intr, depth_scale=0.001, xy=(0.0, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                           **FRAME)
    peak = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    assert res.height_m == pytest.approx(0.30, abs=0.002)
    assert peak < 200 * 2**20
