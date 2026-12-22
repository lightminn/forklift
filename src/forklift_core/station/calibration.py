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
    return stand_level(samples, level_tol_deg=level_tol_deg)


def stand_level(samples, *, level_tol_deg: float) -> LevelResult:
    """The mean gravity direction of a stand's accelerometer samples (``imu-level`` after its deck check, and
    ``imu-stand``): refused when the magnitude is not gravity's or the directions spread."""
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
    base_from_optical: tuple[float, ...]  # 4 x 4 row-major, base_link <- optical
    height_m: float                       # the optical centre above the floor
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
    q = p - c
    _w, vecs = np.linalg.eigh(q.T @ q)  # 3 x 3 scatter: the smallest eigenvector is the normal (no N x N matrix)
    n = vecs[:, 0]
    if n @ c > 0:
        n = -n  # the floor's up normal points back towards the camera
    rms = float(np.sqrt(np.mean(((p - c) @ n) ** 2)))
    return n, float(-(n @ c)), rms, frac


def camera_mount(frames, intr, *, depth_scale: float, xy, yaw_deg: float, rear_axle_offset_m: float, base_z_m: float,
                 nominal_pitch_deg: float = 0.0) -> CameraMountResult:
    """``frames``: Z16 arrays of the empty floor in front of the truck; ``nominal_pitch_deg``: the mount's expected
    downward pitch (the floor normal must lie within 15 deg of the up direction it implies). ``xy`` is taped in the
    rear-axle frame; the stored transform is base_link <- optical, so x moves by ``rear_axle_offset_m`` (base_link
    that far ahead of the rear axle) and z is the floor height less ``base_z_m`` (floor to base_link's origin)."""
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
    m[:3, 3] = (float(xy[0]) - abs(float(rear_axle_offset_m)), float(xy[1]), height - float(base_z_m))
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


# --- wheel-radius ---------------------------------------------------------------------------------------------------------
WHEEL_MIN_DISTANCE_M = 2.0
WHEEL_STILL_S = 0.5           # both wheels unchanged this long either side of a marker
WHEEL_STEER_MAX_DEG = 1.0
WHEEL_SLIP_MAX = 0.01         # a run's left/right revolution ratio against the runs' median
WHEEL_LR_MAX = 0.03           # |left - right| / their mean: an engineering bound, no catalogue tolerance for this
                              # tyre -- the same tyre on both sides; more is one-sided slip repeated in every run (the
                              # median comparison cannot see it) or mismatched tyres. A warning, written anyway (lead
                              # 2026-12-08: a real tyre difference would never pass by driving again)
WHEEL_NOMINAL_MAX = 0.10      # each radius against the chassis model's measured one: both sides off together beyond
                              # this is a wrong taped distance or counts-per-rev, not a tyre (engineering bound). A
                              # warning, written anyway (lead 2026-12-08)
# The fault bits that make a run's counts or its drive untrustworthy (lead 2026-12-08): the rear wheels' encoders and
# their drivers. Any other bit (a KTH, the lift, a range, the command timeout ...) is recorded, not refused.
WHEEL_FAULTS = frozenset({"ENCODER_GAP", "ENCODER_STUCK_L", "ENCODER_STUCK_R", "ENCODER_POLARITY_L",
                          "ENCODER_POLARITY_R", "ENCODER_JUMP_L", "ENCODER_JUMP_R", "DRIVER_FAULT_L", "DRIVER_FAULT_R",
                          "OVERCURRENT_L", "OVERCURRENT_R"})
WHEEL_MCU_GAP_MAX_S = 0.25    # consecutive STATE rows further apart in MCU time: the run is not continuous
WHEEL_STILL_ROWS = 3          # STATE rows needed on each side of a marker inside WHEEL_STILL_S
WHEEL_SPREAD_MAX = 0.01
WHEEL_TRIALS = 3


@dataclass(frozen=True)
class WheelTrial:
    record: str               # the record it came from (its path or hash): one segment of one record is used once
    states: list              # STATE rows (record_rows.state_row): host_ns, mcu_time_us, boot_id, wheel counts, ...
    start_ns: int             # the start and end markers' host times (Enter after stopping on the tape marks)
    end_ns: int
    distance_m: float         # the taped distance between the two marks


@dataclass(frozen=True)
class WheelRadiusResult:
    left: float
    right: float
    spread: tuple[float, float]
    used: int
    excluded: tuple[tuple[str, str], ...]   # (record, reason) of runs left out before the spread
    warnings: tuple[tuple[str, str], ...] = ()  # (code, detail): written anyway (left/right, nominal, steering unchecked)
    faults_seen: tuple[str, ...] = ()       # fault bits other than WHEEL_FAULTS seen in any run (recorded)


def _count_delta(newer: int, older: int) -> int:
    return (newer - older + 2**31) % 2**32 - 2**31  # as mcu_link.messages.wheel_count_delta


def _stopped_counts(states, t_ns):
    """Both wheels' counts at a marker taken at a stop: every STATE within WHEEL_STILL_S of it unchanged, with at
    least WHEEL_STILL_ROWS rows on each side of it."""
    near = [s for s in states if abs(s["host_ns"] - t_ns) <= WHEEL_STILL_S * 1e9]
    before = sum(1 for s in near if s["host_ns"] <= t_ns)
    if min(before, len(near) - before) < WHEEL_STILL_ROWS or any((s["wheel_count_left"], s["wheel_count_right"])
                            != (near[0]["wheel_count_left"], near[0]["wheel_count_right"]) for s in near):
        raise CalibrationRefused("marker_not_stopped", f"t {t_ns}")
    return near[0]["wheel_count_left"], near[0]["wheel_count_right"]


def _run(trial: WheelTrial, cpr, jump_counts_per_s):
    """(left revolutions, right revolutions, None or exclusion reason, other fault bits seen, steering checked)."""
    if not trial.distance_m >= WHEEL_MIN_DISTANCE_M:
        raise CalibrationRefused("too_short", f"{trial.distance_m} m")
    if not trial.end_ns > trial.start_ns:
        raise CalibrationRefused("markers_out_of_order", trial.record)
    lo, hi = trial.start_ns - WHEEL_STILL_S * 1e9, trial.end_ns + WHEEL_STILL_S * 1e9
    seg = sorted((s for s in trial.states if lo <= s["host_ns"] <= hi), key=lambda s: s["host_ns"])
    if len(seg) < 4:
        raise CalibrationRefused("record_incomplete", trial.record)
    if len({s["boot_id"] for s in seg}) != 1:
        raise CalibrationRefused("boot_changed", trial.record)
    seen = {f for s in seg for f in (s.get("fault_flags") or [])}
    if seen & WHEEL_FAULTS:
        raise CalibrationRefused("wheel_fault", f"{trial.record}: {sorted(seen & WHEEL_FAULTS)}")
    inside = [s for s in seg if trial.start_ns <= s["host_ns"] <= trial.end_ns]
    # a row whose steering sensor is invalid says nothing about the wheels being straight: that row is skipped and the
    # run said so; every valid row is still held to the bound (Codex S8 round 1 P2: one invalid row must not wave the
    # valid ones through; the runs' 1 % spread and the slip check still stand)
    valid = [s for s in inside if "STEER_SENSOR_INVALID" not in (s.get("fault_flags") or [])]
    steering_checked = len(valid) == len(inside)
    if any(abs(math.degrees(float(s["steering_rad"]))) > WHEEL_STEER_MAX_DEG for s in valid):
        raise CalibrationRefused("steering", trial.record)
    l0, r0 = _stopped_counts(seg, trial.start_ns)
    l1, r1 = _stopped_counts(seg, trial.end_ns)
    total = (_count_delta(l1, l0), _count_delta(r1, r0))
    if 0 in total or (total[0] > 0) != (total[1] > 0):
        raise CalibrationRefused("not_straight_travel", trial.record)
    for a, b in zip(seg, seg[1:], strict=False):
        dt = (b["mcu_time_us"] - a["mcu_time_us"]) / 1e6
        if not 0 < dt <= WHEEL_MCU_GAP_MAX_S:
            raise CalibrationRefused("mcu_gap", f"{trial.record}: {dt:.3f} s between STATE rows")
    reason = None
    for a, b in zip(seg, seg[1:], strict=False):
        dt = (b["mcu_time_us"] - a["mcu_time_us"]) / 1e6
        for w, key in enumerate(("wheel_count_left", "wheel_count_right")):
            step = _count_delta(b[key], a[key])
            if step * total[w] < 0:
                reason = reason or "reverse"
            elif dt > 0 and abs(step) > jump_counts_per_s[w] * dt:
                reason = reason or "count_jump"
    return abs(total[0]) / cpr[0], abs(total[1]) / cpr[1], reason, seen - WHEEL_FAULTS, steering_checked


def wheel_radius(trials, *, counts_per_rev, speed_max_mps: float, nominal_radius_m: float,
                 model_radius_m: float) -> WheelRadiusResult:
    """Each side's rolling radius from straight runs between tape marks: radius = distance / (2 pi revolutions).
    Runs with a reverse count step, a count jump (a step more than twice the most the top speed could turn in that
    MCU interval) or slip (left/right revolution ratio more than 1 % from the runs' median) are left out before the
    spread; then exactly the needed three must remain and agree within 1 % per side. Warned and kept (lead
    2026-12-08): the two sides' radii more than 3 % from their mean (``|l - r| / ((l + r) / 2)``, the same whichever
    side is larger; a slip repeated on one side in every run moves the median with it), a radius more than 10 % from
    ``model_radius_m`` -- the chassis model's measured radius, never a previous calibration, so repeated calibrations
    cannot walk the band (both sides off together: a wrong distance or counts-per-rev) -- and a run whose steering
    sensor was invalid (its straightness unchecked). A wheel fault bit refuses the run; other fault bits are recorded.
    ``nominal_radius_m`` (the radius in use) sets the jump limit: the larger radius gives the tighter limit, and the
    factor 2 still covers a radius down to half of it."""
    keys = {}
    for t in trials:
        for (rec, a, b) in keys:
            if rec == t.record and t.start_ns <= b and a <= t.end_ns:
                raise CalibrationRefused("duplicate_segment", t.record)
        keys[(t.record, t.start_ns, t.end_ns)] = True
    jump = [2.0 * speed_max_mps / (2 * math.pi * nominal_radius_m) * c for c in counts_per_rev]
    runs = [(t, *_run(t, counts_per_rev, jump)) for t in trials]
    ratios = sorted(rl / rr for _t, rl, rr, _why, _seen, _steer in runs)
    median = ratios[len(ratios) // 2] if len(ratios) % 2 else 0.5 * (ratios[len(ratios) // 2 - 1]
                                                                     + ratios[len(ratios) // 2])
    used, excluded, warnings, faults = [], [], [], set()
    for t, rl, rr, why, seen, steer in runs:
        if why is None and abs((rl / rr) / median - 1.0) > WHEEL_SLIP_MAX:
            why = "slip"
        faults |= seen  # an excluded run's bits too (Codex S8 round 1 P3)
        if why is None:
            used.append((t, rl, rr))
            if not steer:
                warnings.append(("steering_unchecked", f"{t.record}: rows with STEER_SENSOR_INVALID between the "
                                                       "marks were not checked"))
        else:
            excluded.append((t.record, why))
    if len(used) < WHEEL_TRIALS:
        raise CalibrationRefused("too_few_trials", f"{len(used)} valid of {len(trials)}")
    left = [t.distance_m / (2 * math.pi * rl) for t, rl, _rr in used]
    right = [t.distance_m / (2 * math.pi * rr) for t, _rl, rr in used]
    spread = tuple((max(v) - min(v)) / (sum(v) / len(v)) for v in (left, right))
    if max(spread) > WHEEL_SPREAD_MAX:
        raise CalibrationRefused("spread", f"left {spread[0]:.4f}, right {spread[1]:.4f}")
    rl_, rr_ = sum(left) / len(left), sum(right) / len(right)
    if abs(rl_ - rr_) / ((rl_ + rr_) / 2) > WHEEL_LR_MAX:
        warnings.append(("left_right_ratio", f"left {rl_:.5f} m, right {rr_:.5f} m: more than "
                                             f"{WHEEL_LR_MAX:.0%} apart"))
    if any(abs(r / model_radius_m - 1.0) > WHEEL_NOMINAL_MAX for r in (rl_, rr_)):
        warnings.append(("nominal_mismatch", f"left {rl_:.5f} m, right {rr_:.5f} m against the chassis model's "
                                             f"{model_radius_m:.5f} m: more than {WHEEL_NOMINAL_MAX:.0%} off"))
    return WheelRadiusResult(rl_, rr_, spread, len(used), tuple(excluded), tuple(warnings), tuple(sorted(faults)))


__all__ = ["WHEEL_FAULTS", "CalibrationRefused", "WheelRadiusResult", "WheelTrial", "camera_mount", "level_reference",
           "lidar_mount_yaw", "to_rotation_translation", "wheel_radius"]
