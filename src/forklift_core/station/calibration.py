"""The arithmetic behind ``tools/real_calibrate.py`` (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4): pure
functions over samples a tool has already taken, each refusing (``CalibrationRefused``) when its input cannot carry
a measurement. Units: m, rad internally; degrees only at the arguments named ``*_deg``.

- ``level_reference``: the IMU's gravity direction on a level deck (``safety_watch.yaml imu.level_ref``).
- ``lidar_mount_yaw``: the LiDAR's yaw from a straight wall seen in three scans and the truck's angle to that wall
  measured with a tape (``lidar.yaml mount.yaw_deg``); the tape yaw is the cross-check.
- ``camera_mount``: ``base_link <- optical`` from the floor plane seen in depth frames, the camera's taped x, y and
  yaw (``depth.yaml mount.base_from_optical``, 4 x 4 row-major), and ``to_rotation_translation`` for its consumer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

G = 9.81
LEVEL_NORM_TOL = 0.3          # m/s^2 around G
DECK_LEVEL_MAX_DEG = 0.5
WALL_MIN_LEN_M = 1.0
WALL_RMS_MAX_M = 0.01
WALL_SPREAD_MAX_DEG = 0.3
TAPE_YAW_MAX_DEG = 2.0
FLOOR_NORMAL_MAX_DEG = 15.0
FLOOR_RMS_MAX_M = 0.01
FLOOR_HEIGHT_SPREAD_M = 0.005
FLOOR_ANGLE_SPREAD_DEG = 0.3
FLOOR_VALID_MIN = 0.5

# the wall side's base normal (deg) and the sign of the tape correction (design 2.4, Codex round 4 derivation)
WALL_SIDES = {"front": (0.0, -1), "left": (90.0, +1), "rear": (180.0, +1), "right": (-90.0, -1)}


class CalibrationRefused(ValueError):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# --- imu-level ------------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class LevelResult:
    ref: tuple[float, float, float]
    norm_mean: float
    spread_deg: float  # the 99th percentile of the samples' angles from the mean direction
    n: int


def level_reference(samples, *, deck_level_deg: float, level_tol_deg: float) -> LevelResult:
    if not abs(deck_level_deg) <= DECK_LEVEL_MAX_DEG:
        raise CalibrationRefused("deck_not_level", f"{deck_level_deg} deg > {DECK_LEVEL_MAX_DEG}")
    a = np.asarray(samples, float)
    if a.ndim != 2 or a.shape[1] != 3 or len(a) == 0 or not np.all(np.isfinite(a)):
        raise CalibrationRefused("accel_samples", f"shape {a.shape}")
    norms = np.linalg.norm(a, axis=1)
    norm_mean = float(norms.mean())
    if abs(norm_mean - G) > LEVEL_NORM_TOL:
        raise CalibrationRefused("accel_norm", f"{norm_mean:.3f} m/s^2")
    unit = a / norms[:, None]
    mean = unit.mean(axis=0)
    mean /= np.linalg.norm(mean)
    ang = np.degrees(np.arccos(np.clip(unit @ mean, -1.0, 1.0)))
    spread = float(np.percentile(ang, 99))
    if spread > level_tol_deg / 5.0:
        raise CalibrationRefused("accel_spread", f"{spread:.3f} deg > {level_tol_deg / 5.0}")
    return LevelResult(tuple(float(x) for x in mean), norm_mean, spread, len(a))


# --- lidar-mount ----------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class LidarYawResult:
    yaw_deg: float
    theta_b_deg: float
    theta_s_deg: tuple[float, ...]
    wall_len_m: tuple[float, ...]
    wall_rms_m: tuple[float, ...]


def _wall_normal(scan, sector_deg):
    lo, hi = (math.radians(x) for x in sector_deg)
    pts = []
    for ang, rng in scan:
        if not (math.isfinite(ang) and math.isfinite(rng)) or rng <= 0:
            continue
        if _wrap(ang - lo) >= 0 and _wrap(hi - ang) >= 0:
            pts.append((rng * math.cos(ang), rng * math.sin(ang)))
    if len(pts) < 10:
        raise CalibrationRefused("wall_too_short", f"{len(pts)} points in the sector")
    p = np.asarray(pts)
    c = p.mean(axis=0)
    _u, _s, vt = np.linalg.svd(p - c)
    direction, normal = vt[0], vt[1]
    if normal @ c < 0:
        normal = -normal  # the normal from the sensor towards the wall (no 90 deg ambiguity of a line direction)
    along = (p - c) @ direction
    length = float(along.max() - along.min())
    rms = float(np.sqrt(np.mean(((p - c) @ normal) ** 2)))
    return math.atan2(normal[1], normal[0]), length, rms


def lidar_mount_yaw(scans, *, wall_side: str, wall_dist_m, corner_span_m: float, wall_sector_deg,
                    tape_yaw_deg: float) -> LidarYawResult:
    if wall_side not in WALL_SIDES:
        raise CalibrationRefused("wall_side", repr(wall_side))
    if len(scans) != 3:
        raise CalibrationRefused("need_three_scans", f"{len(scans)}")
    if not corner_span_m > 0:
        raise CalibrationRefused("corner_span", repr(corner_span_m))
    fits = [_wall_normal(s, wall_sector_deg) for s in scans]
    for _t, length, rms in fits:
        if length < WALL_MIN_LEN_M:
            raise CalibrationRefused("wall_too_short", f"{length:.2f} m")
        if rms > WALL_RMS_MAX_M:
            raise CalibrationRefused("wall_not_straight", f"rms {rms:.4f} m")
    thetas = [f[0] for f in fits]
    spread = max(abs(_wrap(a - b)) for a in thetas for b in thetas)
    if math.degrees(spread) > WALL_SPREAD_MAX_DEG:
        raise CalibrationRefused("scans_disagree", f"{math.degrees(spread):.3f} deg")
    theta_s = math.atan2(sum(math.sin(t) for t in thetas), sum(math.cos(t) for t in thetas))
    base, sign = WALL_SIDES[wall_side]
    d1, d2 = wall_dist_m
    theta_b = math.radians(base) + sign * math.atan2(d1 - d2, corner_span_m)
    yaw = _wrap(theta_b - theta_s)
    if abs(math.degrees(_wrap(yaw - math.radians(tape_yaw_deg)))) > TAPE_YAW_MAX_DEG:
        raise CalibrationRefused("yaw_disagrees_with_tape",
                                 f"scan {math.degrees(yaw):.2f} deg, tape {tape_yaw_deg:.2f} deg")
    return LidarYawResult(math.degrees(yaw), math.degrees(theta_b), tuple(math.degrees(t) for t in thetas),
                          tuple(f[1] for f in fits), tuple(f[2] for f in fits))


# --- camera-mount ---------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class CameraMountResult:
    base_from_optical: tuple[float, ...]  # 4 x 4 row-major
    height_m: float
    pitch_deg: float
    roll_deg: float
    rms_m: float
    valid_fraction: float


def _undistort(x, y, coeffs, iters=8):
    k1, k2, p1, p2, k3 = (list(coeffs) + [0.0] * 5)[:5]
    if not any(coeffs):
        return x, y
    xu, yu = x.copy(), y.copy()
    for _ in range(iters):
        r2 = xu * xu + yu * yu
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
        dx = 2 * p1 * xu * yu + p2 * (r2 + 2 * xu * xu)
        dy = p1 * (r2 + 2 * yu * yu) + 2 * p2 * xu * yu
        xu, yu = (x - dx) / radial, (y - dy) / radial
    return xu, yu


def _floor_plane(depth, intr, depth_scale):
    h, w = depth.shape
    v0 = (2 * h) // 3  # the bottom third of the image: the floor in front of the truck
    roi = depth[v0:, :].astype(float)
    valid = roi > 0
    frac = float(valid.mean())
    if frac < FLOOR_VALID_MIN:
        raise CalibrationRefused("floor_too_few_pixels", f"{frac:.2f} of the ROI")
    vv, uu = np.nonzero(valid)
    z = roi[vv, uu] * depth_scale
    x = (uu - intr["ppx"]) / intr["fx"]
    y = (vv + v0 - intr["ppy"]) / intr["fy"]
    x, y = _undistort(x, y, intr.get("coeffs") or [])
    p = np.stack([x * z, y * z, z], axis=1)
    c = p.mean(axis=0)
    _u, _s, vt = np.linalg.svd(p - c)
    n = vt[2]
    if n @ c > 0:
        n = -n  # the floor's up normal points back towards the camera
    rms = float(np.sqrt(np.mean(((p - c) @ n) ** 2)))
    return n, float(-(n @ c)), rms, frac


def camera_mount(frames, intr, *, depth_scale: float, xy, yaw_deg: float,
                 nominal_pitch_deg: float = 0.0) -> CameraMountResult:
    """``frames``: Z16 arrays of the empty floor in front of the truck; ``nominal_pitch_deg``: the mount's expected
    downward pitch (the floor normal must lie within 15 deg of the up direction it implies)."""
    if len(frames) == 0:
        raise CalibrationRefused("no_frames")
    p0 = math.radians(nominal_pitch_deg)
    expected_up = np.array([0.0, -math.cos(p0), -math.sin(p0)])
    normals, heights, rmss, fracs = [], [], [], []
    for d in frames:
        n, height, rms, frac = _floor_plane(np.asarray(d), intr, depth_scale)
        if rms > FLOOR_RMS_MAX_M:
            raise CalibrationRefused("floor_not_flat", f"rms {rms:.4f} m")
        off = math.degrees(math.acos(max(-1.0, min(1.0, float(n @ expected_up)))))
        if off > FLOOR_NORMAL_MAX_DEG:
            raise CalibrationRefused("floor_normal_off", f"{off:.1f} deg from the expected up")
        normals.append(n)
        heights.append(height)
        rmss.append(rms)
        fracs.append(frac)
    pitches = [math.degrees(math.atan2(-n[2], -n[1])) for n in normals]
    rolls = [math.degrees(math.atan2(n[0], -n[1])) for n in normals]
    if (max(heights) - min(heights) > FLOOR_HEIGHT_SPREAD_M or max(pitches) - min(pitches) > FLOOR_ANGLE_SPREAD_DEG
            or max(rolls) - min(rolls) > FLOOR_ANGLE_SPREAD_DEG):
        raise CalibrationRefused("frames_disagree", f"height {min(heights):.4f}-{max(heights):.4f} m, pitch "
                                 f"{min(pitches):.2f}-{max(pitches):.2f}, roll {min(rolls):.2f}-{max(rolls):.2f} deg")
    n = np.mean(normals, axis=0)
    n /= np.linalg.norm(n)
    height = float(np.mean(heights))
    ez = np.array([0.0, 0.0, 1.0])
    f = ez - (ez @ n) * n
    u = f / np.linalg.norm(f)  # the camera's forward direction along the floor
    v = np.cross(n, u)
    psi = math.radians(yaw_deg)
    xb = math.cos(psi) * u - math.sin(psi) * v
    yb = math.sin(psi) * u + math.cos(psi) * v
    rot = np.stack([xb, yb, n])  # base <- optical: rows are the base axes in optical coordinates
    m = np.eye(4)
    m[:3, :3] = rot
    m[:3, 3] = (float(xy[0]), float(xy[1]), height)
    return CameraMountResult(tuple(float(x) for x in m.reshape(-1)), height, float(np.mean(pitches)),
                             float(np.mean(rolls)), float(max(rmss)), float(min(fracs)))


def to_rotation_translation(base_from_optical):
    """The 4 x 4 row-major transform as the ``(R, t)`` pair ``live/real_depth.py`` takes."""
    m = np.asarray(base_from_optical, float).reshape(4, 4)
    if not np.allclose(m[3], [0, 0, 0, 1]):
        raise CalibrationRefused("not_rigid", "last row")
    r = m[:3, :3]
    if not np.allclose(r @ r.T, np.eye(3), atol=1e-6) or np.linalg.det(r) < 0:
        raise CalibrationRefused("not_rigid", "rotation")
    return r.tolist(), m[:3, 3].tolist()


__all__ = ["CalibrationRefused", "camera_mount", "level_reference", "lidar_mount_yaw", "to_rotation_translation"]
