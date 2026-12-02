"""Fit a ``gyro_model/1`` from a static D435i IMU record (T2's C1 arm, docs/plans/2026-10-27-insertion-lateral-drift.md;
gyro plan v5's G4, docs/plans/2026-10-21-gyro-heading-odometry.md 9).

Two record forms:
- the 2026-10-23 desk run directory (``record_imu.py``: gyro 400 Hz raw, motion correction off, one npz per minute,
  columns host ms, device frame_timestamp us, unix s, x, y, z rad/s; no temperature, no accelerometer);
- a ``tools/imu_record.py`` file (``imu_record/1`` JSON lines: gyro and accelerometer, temperature rows when the device
  gives them; device time from ``dev_us`` or, on the Jetson's librealsense without frame metadata, ``ts_ms`` in the
  hardware clock domain -- ``forklift_core.sensors.imu_record.load_imu_arrays``).

Following the desk review (docs/design/2026-10-22-d435i-imu-desk-review.md 5.2): the cold warm-up gives the temperature
response, the settled part gives the Allan deviation (angle random walk -> noise density, bias instability, an upper
bound on the bias walk). A record too short to have a settled part (G4's 30 minutes) takes ``--detrend-warmup``: the
fitted warm-up b(t) = settled + A exp(-t/tau) is removed and the Allan deviation is read on the rest, the settled bias
being the fit's asymptote. With an accelerometer the static record also gives the up axis (gravity), the axis the
vehicle yaw is read on -- its Allan figures are reported as axis ``up`` beside x, y, z -- and, recorded on the truck,
the mount's angle to the nominal one. ``--turns`` takes ``tools/fit_gyro_turns.py``'s result for the scale.

What ``gyro_model/1`` can hold (src/forklift_core/localization/gyro.py): a uniform initial bias, a linear temperature
ramp (unbounded), a bias random walk, white noise, an LSB, a range, a scale error, a mount error and the standstill-
update settings. A flicker (bias instability) term has no field: the walk's upper bound stands in for it at long tau.
Bias against temperature (deg/s/K) has no field either: it is reported, the time ramp stays the model's term.

    python -m tools.fit_gyro_static <run dir | record.jsonl> --out-json fit.json --out-model config/gyro_model_x.yaml
        [--settled-from-s 1800] [--detrend-warmup] [--turns turns.json] [--mount-from-record] [--nominal-pitch-rad 0.10]
"""

from __future__ import annotations

import argparse
import datetime as dt
import glob
import json
import math
import sys
from pathlib import Path

import numpy as np

R2D = 180.0 / math.pi
AXES = ("x", "y", "z")
SETTLED_FROM_S = 1800.0  # the desk review's "first 30 minutes": warm-up before, Allan after
BI_FACTOR = 0.664  # flicker floor of the Allan deviation = 0.664 x bias instability (IEEE 952)
NOMINAL_PITCH_RAD = 0.10  # carriage_low_measured: the camera pitched 0.10 rad down (sim/isaac/perception_adapter.py)
DETREND_REFERENCE_S = 300.0  # a detrended record's warm-up table is read against its last 5 minutes


def allan_deviation(rate: np.ndarray, fs: float, points: int = 60) -> tuple[np.ndarray, np.ndarray]:
    """Overlapping Allan deviation of a rate (any unit) sampled at ``fs`` Hz, on log-spaced cluster sizes."""
    rate = np.asarray(rate, float)
    n = len(rate)
    theta = np.concatenate(([0.0], np.cumsum(rate))) / fs  # integrated angle
    ms = np.unique(np.logspace(0, math.log10(max(n // 9, 2)), points).astype(int))
    taus, adev = [], []
    for m in ms:
        tau = m / fs
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        if len(d) < 2:
            continue
        taus.append(tau)
        adev.append(math.sqrt(np.mean(d * d) / (2 * tau * tau)))
    return np.asarray(taus), np.asarray(adev)


def noise_density(taus: np.ndarray, adev: np.ndarray, band=(0.5, 5.0)) -> float:
    """The white-noise density (unit/sqrt(Hz)): sigma(tau) sqrt(tau) on the slope -1/2 band, its median."""
    sel = (taus >= band[0]) & (taus <= band[1])
    if not sel.any():
        raise ValueError("no tau inside the white-noise band")
    return float(np.median(adev[sel] * np.sqrt(taus[sel])))


def bias_instability(taus: np.ndarray, adev: np.ndarray) -> tuple[float, float]:
    """(bias instability, tau at the Allan minimum)."""
    i = int(np.argmin(adev))
    return float(adev[i] / BI_FACTOR), float(taus[i])


def random_walk_bound(taus: np.ndarray, adev: np.ndarray) -> float:
    """A conservative rate random walk K (unit/sqrt(s)): a walk alone gives sigma = K sqrt(tau / 3), so at every tau
    the walk's share is at most sigma(tau) sqrt(3 / tau); the largest of these over tau >= the Allan minimum is taken.
    It overstates K where white noise or bias instability still contribute (by about sqrt(2) where they cross) --
    the minimum would be tighter but the long-tau estimates scatter low, so it can fall under the true K."""
    i = int(np.argmin(adev))
    t, a = taus[i:], adev[i:]
    return float(np.max(a * np.sqrt(3.0 / t)))


def segment_bias(rate: np.ndarray) -> float:
    return float(np.mean(rate))


def lsb(rate: np.ndarray) -> float:
    """The smallest step between distinct sample values."""
    v = np.unique(np.round(np.asarray(rate, float), 9))
    steps = np.diff(v)
    steps = steps[steps > 1e-9]
    return float(np.min(steps)) if len(steps) else 0.0


def warm_up(t: np.ndarray, rate: np.ndarray, *, settled_from_s: float = SETTLED_FROM_S, minute_s: float = 60.0,
            tolerance_dps: float = 0.002) -> dict:
    """The warm-up against the settled mean: per-minute means; ``change_dps`` the largest |minute mean - settled
    mean| before ``settled_from_s``, ``settle_s`` the first minute end after which every minute stays within
    ``tolerance_dps`` of the settled mean."""
    t = np.asarray(t, float) - float(t[0])
    rate = np.asarray(rate, float)
    settled = float(np.mean(rate[t >= settled_from_s]))
    edges = np.arange(0.0, t[-1] + minute_s, minute_s)
    means = []
    for a, b in zip(edges[:-1], edges[1:], strict=False):
        sel = (t >= a) & (t < b)
        if sel.any():
            means.append((b, float(np.mean(rate[sel]))))
    dev = [(end, abs(m - settled)) for end, m in means]
    change = max((d for end, d in dev if end <= settled_from_s), default=0.0)
    # The first minute from which every later minute stays within the tolerance; a bias still outside it at the end
    # never settled (settle_s = the record's end, settled False).
    settle, settled_flag = float(dev[-1][0]), False
    for k in range(len(dev)):
        if all(dd <= tolerance_dps for _, dd in dev[k:]):
            settle, settled_flag = (dev[k - 1][0] if k > 0 else 0.0), True
            break
    return {"settled_mean_dps": settled, "change_dps": float(change), "settle_s": float(settle),
            "settled": settled_flag, "tolerance_dps": tolerance_dps,
            "minute_means_dps": [[e, m] for e, m in means]}


def _bin_means(t: np.ndarray, rate: np.ndarray, bin_s: float) -> tuple[np.ndarray, np.ndarray]:
    edges = np.arange(0.0, t[-1] + bin_s, bin_s)
    mids, means = [], []
    for a, b in zip(edges[:-1], edges[1:], strict=False):
        sel = (t >= a) & (t < b)
        if sel.any():
            mids.append(float(np.mean(t[sel])))
            means.append(float(np.mean(rate[sel])))
    return np.asarray(mids), np.asarray(means)


def _exp_grid(mids: np.ndarray, means: np.ndarray, tau_lo: float, tau_hi: float) -> tuple[float, float, float, float]:
    best = None
    for tau in np.geomspace(tau_lo, tau_hi, 400):
        design = np.column_stack((np.ones_like(mids), np.exp(-mids / tau)))
        coef, *_ = np.linalg.lstsq(design, means, rcond=None)
        sse = float(np.sum((design @ coef - means) ** 2))
        if best is None or sse < best[0]:
            best = (sse, float(tau), float(coef[0]), float(coef[1]))
    return best


FALLBACK_WARM_UP = {"amplitude_dps": 0.0318, "tau_s": 451.4}  # config/gyro_model_d435i_static_20261023.yaml
FINE_BIN_S = 5.0  # a warm-up faster than the minute means is fitted again on 5-s means, tau from 5 s
FAST_SKIP_S = 60.0  # a warm-up on the 5-s refit's lower edge (tau <= 5.15 s) is gone after this: e^-11


def warm_up_exponential(t: np.ndarray, rate: np.ndarray, *, minute_s: float = 60.0) -> dict:
    """The warm-up as b(t) = settled + A exp(-t / tau), least squares on the minute means: a grid over tau (30 s to
    the record length), the linear pair (settled, A) solved at each tau. The steepest change of the bias is at the
    cold start, |A| / tau deg/s per s.

    The two ends of the grid are no fitted time constant and are handled apart (``kind``): tau on the lower end (a
    transient faster than the minute means) is fitted again on ``FINE_BIN_S`` means from 5 s (``exponential_fine``;
    still on its lower end, ``tau_at_edge``); tau on the upper end (a drift straight through the record) gives
    ``linear``: the minute means' straight line, its slope and intercept, the trend the residual and the model use."""
    t = np.asarray(t, float) - float(t[0])
    rate = np.asarray(rate, float)
    mids, means = _bin_means(t, rate, minute_s)
    grid_max = max(float(t[-1]), 60.0)
    sse, tau, settled, amplitude = _exp_grid(mids, means, 30.0, grid_max)
    kind, bins, edge = "exponential", minute_s, False
    slope, intercept = (np.polyfit(mids, means, 1) if len(mids) >= 2 else (0.0, float(np.mean(means))))
    if tau <= 31.0:
        fm, fv = _bin_means(t, rate, FINE_BIN_S)
        sse, tau, settled, amplitude = _exp_grid(fm, fv, FINE_BIN_S, grid_max)
        kind, bins, edge, means = "exponential_fine", FINE_BIN_S, tau <= 1.03 * FINE_BIN_S, fv
    elif tau >= 0.97 * grid_max:
        kind, edge = "linear", True
        sse = float(np.sum((means - (slope * mids + intercept)) ** 2))
    return {"settled_dps": settled, "amplitude_dps": amplitude, "tau_s": tau,
            "initial_slope_dps_per_s": abs(amplitude) / tau, "rms_residual_dps": math.sqrt(sse / len(means)),
            "kind": kind, "bin_s": bins, "tau_at_edge": bool(edge), "linear_slope_dps_per_s": float(slope),
            "linear_intercept_dps": float(intercept), "minutes": int(len(mids))}


def warm_up_trend(exp: dict, tt: np.ndarray) -> tuple[np.ndarray, float]:
    """(the adopted warm-up's trend to take out of the rate, the settled bias) -- the same assumption the model uses:
    the exponential's A exp(-t/tau) and its asymptote, or the straight line and its value at the record's end."""
    if exp.get("kind") == "linear":
        line = exp["linear_slope_dps_per_s"] * tt
        return line, exp["linear_intercept_dps"] + exp["linear_slope_dps_per_s"] * float(tt[-1])
    return exp["amplitude_dps"] * np.exp(-tt / exp["tau_s"]), exp["settled_dps"]


def temperature_fit(t: np.ndarray, rate: np.ndarray, temp_t: np.ndarray, temp: np.ndarray, *,
                    minute_s: float = 60.0) -> dict | None:
    """The bias against temperature: the minute means of the rate against the temperature at the minute's middle
    (interpolated between the temperature rows, never extrapolated), least squares. None without three rows."""
    t = np.asarray(t, float)
    ok = np.isfinite(temp)
    temp_t, temp = np.asarray(temp_t, float)[ok], np.asarray(temp, float)[ok]
    if len(temp) < 3:
        return None
    edges = np.arange(float(t[0]), float(t[-1]) + minute_s, minute_s)
    x, y = [], []
    for a, b in zip(edges[:-1], edges[1:], strict=False):
        sel = (t >= a) & (t < b)
        mid = float(np.mean(t[sel])) if sel.any() else None
        if mid is None or mid < temp_t[0] or mid > temp_t[-1]:
            continue
        x.append(float(np.interp(mid, temp_t, temp)))
        y.append(float(np.mean(np.asarray(rate)[sel])))
    if len(x) < 3 or np.ptp(x) == 0.0:
        return {"slope_dps_per_k": None, "minutes": len(x), "span_k": float(np.ptp(temp))}
    x, y = np.asarray(x), np.asarray(y)
    slope, intercept = np.polyfit(x, y, 1)
    resid = y - (slope * x + intercept)
    r2 = 1.0 - float(np.sum(resid ** 2)) / max(float(np.sum((y - y.mean()) ** 2)), 1e-300)
    return {"slope_dps_per_k": float(slope), "intercept_dps": float(intercept), "r2": r2, "minutes": len(x),
            "span_k": float(np.ptp(temp)), "range_k": [float(temp.min()), float(temp.max())]}


def nominal_up(pitch_rad: float = NOMINAL_PITCH_RAD) -> np.ndarray:
    """The body-up axis in the IMU (= optical: x right, y down, z forward) frame of a camera looking ahead and pitched
    ``pitch_rad`` down -- the axis the runner's ``gyro.vertical_rate`` reads through the camera mount."""
    return np.array([0.0, -math.cos(pitch_rad), -math.sin(pitch_rad)])


def up_axis(accel_t: np.ndarray, accel: np.ndarray, *, nominal_pitch_rad: float = NOMINAL_PITCH_RAD,
            bin_s: float = 1.0) -> dict:
    """The up axis from a static record's accelerometer (``imu_mount.up_from_gravity`` on 1-s means, so a bump or a
    long record does not refuse it by its sample spread) and its angle to the nominal mount's up."""
    from forklift_core.sensors.imu_mount import up_from_gravity

    accel_t, accel = np.asarray(accel_t, float), np.asarray(accel, float)
    idx = np.floor((accel_t - accel_t[0]) / bin_s).astype(int)
    means = np.array([accel[idx == k].mean(axis=0) for k in np.unique(idx)])
    up = up_from_gravity(means)
    return {**_up_angles(up, nominal_pitch_rad), "bins": int(len(means))}


def _up_angles(up: np.ndarray, nominal_pitch_rad: float) -> dict:
    nom = nominal_up(nominal_pitch_rad)
    angle = math.degrees(math.acos(float(np.clip(up @ nom, -1.0, 1.0))))
    return {"up": up.tolist(), "pitch_down_deg": math.degrees(math.atan2(-up[2], -up[1])),
            "roll_deg": math.degrees(math.asin(float(np.clip(up[0], -1.0, 1.0)))),
            "nominal_pitch_rad": nominal_pitch_rad, "angle_to_nominal_deg": angle}


MOUNT_MAX_DEG = 20.0  # a measured mount further from the nominal than this is a mistake, not a mount error


def resolve_mount(up: dict, turns: dict | None, *, max_deg: float = MOUNT_MAX_DEG) -> dict:
    """The on-truck mount measurement for the model, with the accelerometer's sign settled. ``up_axis`` takes the mean
    reading as up (specific force); a device reporting the gravity vector reads the opposite way -- the 2026-10-23 desk
    record (camera orientation not written down) is 177 deg from the nominal. Only the table turns
    (``fit_gyro_turns.py``'s ``accel_reversed``, camera upright on a level table) settle it: without them the mount is
    refused, whatever its angle (an up near the nominal could be a gravity-vector device mounted upside down). A
    settled up more than ``max_deg`` from the nominal is refused too. A refusal is the mount's alone: ``main`` then
    keeps the typical model's mount error and says why."""
    reversed_ = None if turns is None else turns.get("accel_reversed")
    if reversed_ is None:
        raise ValueError(f"the record's gravity up is {up['angle_to_nominal_deg']:.1f} deg from the nominal mount, but "
                         "the accelerometer's sign is not settled -- give the table turns (--turns) to settle it")
    out = {**up, **_up_angles(-np.asarray(up["up"]), up["nominal_pitch_rad"])} if reversed_ else dict(up)
    out["accel_reversed"] = bool(reversed_)
    out["sign_from"] = "the table turns"
    if out["angle_to_nominal_deg"] > max_deg:
        raise ValueError(f"the mount is {out['angle_to_nominal_deg']:.1f} deg from the nominal (pitch down "
                         f"{out['pitch_down_deg']:.1f} deg, roll {out['roll_deg']:.1f} deg): more than {max_deg} deg "
                         f"-- check the camera and --nominal-pitch-rad")
    return out


REMOUNT_MAX_DEG = 1.0  # the camera back on its marks reads the same gravity within this, or the mount is refused


def check_remount(up: dict, remount_path: Path, mount: dict, *, serial: str | None = None,
                  max_deg: float = REMOUNT_MAX_DEG) -> dict:
    """The mount still holds after the camera came off for the table turns and went back: the remount record (closed,
    the same camera) and its gravity up (same accelerometer, same sign convention) against the static record's. More
    than ``max_deg`` apart refuses."""
    from forklift_core.sensors.imu_record import load_imu_arrays

    a = load_imu_arrays(remount_path)
    closure = closure_problems(a.footer, a.rows_after_footer)
    if closure:
        raise ValueError(f"{remount_path}: the remount record did not close cleanly: " + "; ".join(closure))
    if serial and a.header.get("serial") != serial:
        raise ValueError(f"{remount_path}: camera {a.header.get('serial')}, the static record's {serial}")
    if not len(a.accel):
        raise ValueError(f"{remount_path}: no accelerometer samples to compare the remount with")
    again = up_axis(a.accel_t_s, a.accel, nominal_pitch_rad=up["nominal_pitch_rad"])
    angle = math.degrees(math.acos(float(np.clip(np.asarray(up["up"]) @ np.asarray(again["up"]), -1.0, 1.0))))
    if angle > max_deg:
        raise ValueError(f"the remounted camera's gravity is {angle:.2f} deg from the static record's (over {max_deg}): "
                         "the mount measured is not the camera's mount now")
    return {**mount, "remount_angle_deg": angle, "remount_record": str(remount_path)}


G4_MIN_SECONDS = 1800.0  # the procedure's minimum static record (docs/plans/2026-12-02-gyro-g4-measurement.md)
MIN_KEPT = 0.98  # the share of the gyro's samples a G4 record keeps (median-spacing rate x length)
MAX_GAP_S = 0.1  # a longer hole in the gyro's device time breaks the Allan deviation's even spacing
TURNS_MAX_SCALE = 0.05  # the plan's acceptance band (gyro plan 9.2): a scale error past it is a miscount, not a gyro


def closure_problems(footer: dict | None, rows_after_footer: int = 0) -> list[str]:
    """What keeps a recorder file from having closed cleanly: no footer, a stop other than by time or Ctrl-C,
    anything dropped, unwritten or failed to write, an error, rows after the footer. The static, turns and remount
    records all pass this."""
    if footer is None:
        return ["no footer: the record did not close (copied while recording, or the recorder died)"]
    bad = []
    if footer.get("stop") not in ("seconds", "interrupt"):
        bad.append(f"stopped by {footer.get('stop')!r}")
    for key in ("dropped", "write_errors", "unwritten"):
        if footer.get(key):
            bad.append(f"{key} {footer[key]}")
    if footer.get("error"):
        bad.append(f"error: {footer['error']}")
    if rows_after_footer:
        bad.append(f"{rows_after_footer} rows after the footer (two records in one file?)")
    return bad


def check_record(meta: dict, extras, *, min_seconds: float = G4_MIN_SECONDS, need_depth: bool = True) -> list[str]:
    """What keeps a recorder file from being a G4 static record (gyro plan 9.2), as a list of reasons (empty: it is
    one): a closed record (footer, stop by time or Ctrl-C, nothing dropped or unwritten, no error), its length, depth
    streamed beside it, one continuous clock per stream and no hole over ``MAX_GAP_S``."""
    footer = meta.get("footer")
    bad = closure_problems(footer, getattr(extras, "rows_after_footer", 0))
    if footer is not None:
        if need_depth and not footer.get("depth_frames"):
            bad.append(f"depth frames {footer.get('depth_frames')}: the depth stream did not run beside the IMU")
    duration = float(extras.gyro_t_s[-1] - extras.gyro_t_s[0]) if len(extras.gyro_t_s) else 0.0
    if duration < min_seconds:
        bad.append(f"{duration:.1f} s of gyro, under {min_seconds:.0f} s")
    for stream, n in (extras.segments or {}).items():
        if n and n != 1:
            bad.append(f"stream {stream!r}: {n} clock segments (a device restart or a host delay jump)")
    if len(extras.gyro_t_s) > 1 and duration > 0:
        # the rate the device was asked and started at (the profile row), else the median spacing's -- a stream that
        # kept every second sample has a median spacing of twice the period and would pass against itself
        started = ((meta.get("profile") or {}).get("actual") or {}).get("gyro_hz")
        fs = float(started) if started else 1.0 / float(np.median(np.diff(extras.gyro_t_s)))
        kept = len(extras.gyro_t_s) / (duration * fs + 1.0)
        if kept < MIN_KEPT:  # the Allan deviation takes the median spacing: lost samples squeeze the time axis
            bad.append(f"{kept:.1%} of the gyro samples at {fs:.0f} Hz (under {MIN_KEPT:.0%})")
    gap = (extras.max_gap_s or {}).get("g")
    if gap is not None and gap > MAX_GAP_S:
        bad.append(f"a {gap:.3f} s hole in the gyro's device time (over {MAX_GAP_S} s)")
    if not (meta.get("header") or {}).get("serial"):
        bad.append("no camera serial in the header")
    return bad


def check_turns(turns: dict, static_serial: str | None, *, max_scale: float = TURNS_MAX_SCALE) -> list[str]:
    """What keeps a ``fit_gyro_turns.py`` result from setting the model's scale and the accelerometer's sign: the two
    directions disagree, a turn's sign against gravity is not the operator's, a turn's scale is past ``max_scale`` (a
    miscounted lap reads 1/N off), or it is another camera than the static record's."""
    bad = []
    if not turns.get("per_turn"):
        bad.append("no turns")
    if turns.get("accel_reversed") is None:
        bad.append("no accelerometer: the sign is not settled")
    if not (turns.get("header") or {}).get("serial"):
        bad.append("no camera serial in the turns record")
    if turns.get("closed") is not True:
        bad.append("the turns record did not close cleanly: " + "; ".join(turns.get("closure_problems") or ["unknown"]))
    if not turns.get("consistent", True):
        bad.append("the two directions' scales disagree (consistent false)")
    for i, p in enumerate(turns.get("per_turn", []), 1):
        if p.get("sign_matches_operator") is not True:
            bad.append(f"turn {i}: its sign against gravity is not the operator's (or not checked)")
        if abs(p.get("scale", 0.0)) > max_scale:
            bad.append(f"turn {i}: scale {p['scale']:+.4f} past {max_scale} (a lap miscounted?)")
    if abs(turns.get("scale", 0.0)) > max_scale:
        bad.append(f"scale {turns['scale']:+.4f} past {max_scale}")
    serial = (turns.get("header") or {}).get("serial")
    if static_serial and serial and serial != static_serial:
        bad.append(f"camera {serial}, the static record's {static_serial}")
    return bad


def model_text(values: dict, provenance: dict, *, header: str) -> str:
    """A gyro_model/1 file with a provenance comment above every value."""
    lines = [f"# {line}" if line else "#" for line in header.splitlines()]
    lines.append("format: gyro_model/1")
    for key, value in values.items():
        lines.append(f"# {key}: {provenance[key]}")
        lines.append(f"{key}: {value!r}")
    return "\n".join(lines) + "\n"


def device_seconds(frame_timestamp_us: np.ndarray) -> np.ndarray:
    """Seconds from the first sample on the device's frame_timestamp, a 32-bit microsecond counter that wraps every
    2^32 us (4294.97 s): every backward jump of more than half the range adds one wrap."""
    us = np.asarray(frame_timestamp_us, float)
    wraps = np.concatenate(([0.0], np.cumsum(np.diff(us) < -(2.0**31)))) * 2.0**32
    return (us + wraps - us[0]) * 1e-6


def load_run(run_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """(time s from the device frame timestamps, unwrapped; rates deg/s [n, 3]) over every chunk in order."""
    rows = [np.load(f)["gyro"] for f in sorted(glob.glob(str(Path(run_dir) / "chunk_*.npz")))]
    g = np.concatenate([r for r in rows if len(r)])
    return device_seconds(g[:, 1]), g[:, 3:6] * R2D


def load_record(path: Path):
    """``(t s, rates deg/s [n, 3], meta, extras)`` for either record form; ``extras`` is None for the desk run, else
    the recorder file's ``ImuArrays``."""
    path = Path(path)
    if path.is_dir():
        t, rates = load_run(path)
        meta = json.loads((path / "meta.json").read_text())
        return t, rates, {k: v for k, v in meta.items() if not k.startswith("intrinsics")}, None
    from forklift_core.sensors.imu_record import load_imu_arrays

    a = load_imu_arrays(path)
    meta = {"header": a.header, "profile": a.profile, "footer": a.footer, "time_source": a.time_source,
            "repeats": a.repeats}
    return a.gyro_t_s, a.gyro * R2D, meta, a


def _axis(t: np.ndarray, r: np.ndarray, fs: float, *, settled_from_s: float, detrend: bool) -> dict:
    exp = warm_up_exponential(t, r)
    tt = t - float(t[0])
    if detrend and exp.get("kind") == "exponential_fine" and exp.get("tau_at_edge"):
        # faster than the record resolves: no fitted trend is taken out (the model's ramp is the desk model's, for the
        # sim only); the noise, walk and bias come from the record after the transient, FAST_SKIP_S on
        start = max(settled_from_s, FAST_SKIP_S)
        allan_in = r[tt >= start]
        settled_bias, reference = segment_bias(allan_in), max(float(tt[-1]) - DETREND_REFERENCE_S, 0.0)
        exp = {**exp, "residual_from_s": start}
    elif detrend:
        trend, settled_bias = warm_up_trend(exp, tt)
        allan_in = (r - trend)[tt >= settled_from_s]
        reference = max(float(tt[-1]) - DETREND_REFERENCE_S, 0.0)
    else:
        allan_in = r[tt >= settled_from_s]
        settled_bias, reference = segment_bias(allan_in), settled_from_s
    if len(allan_in) < 60 * fs:
        raise ValueError(f"{len(allan_in) / fs:.0f} s of record from {settled_from_s} s on: too short for the Allan "
                         "deviation (a short record takes --detrend-warmup --settled-from-s 0)")
    taus, adev = allan_deviation(allan_in, fs)
    bi, tau_min = bias_instability(taus, adev)
    density = noise_density(taus, adev)
    # A settled minute mean still scatters by the white noise over 60 s and the flicker floor: 3 x their sum
    # in quadrature is the warm-up's "settled" tolerance (at least 0.002 deg/s).
    tolerance = max(0.002, 3.0 * math.hypot(density / math.sqrt(60.0), BI_FACTOR * bi))
    return {
        "allan_on": "detrended" if detrend else "settled",
        "settled_bias_dps": settled_bias,
        "noise_density_dps_rthz": density,
        "bias_instability_dps": bi, "bias_instability_dph": bi * 3600.0, "allan_min_tau_s": tau_min,
        "random_walk_bound_dps_rts": random_walk_bound(taus, adev),
        "lsb_dps": lsb(r),
        "warm_up": warm_up(t, r, settled_from_s=reference, tolerance_dps=tolerance),
        "warm_up_exponential": exp,
        "allan": [[float(a), float(b)] for a, b in zip(taus, adev, strict=True)],
    }


def analyse(t: np.ndarray, rates: np.ndarray, *, settled_from_s: float = SETTLED_FROM_S, detrend: bool = False,
            names=AXES) -> dict:
    """Per column of ``rates`` (deg/s; ``names`` its axes): bias, Allan figures and warm-up. ``detrend``: the Allan
    deviation of the rate less its fitted warm-up from ``settled_from_s`` on, the settled bias the fit's asymptote."""
    dt_ = np.diff(t)
    fs = 1.0 / float(np.median(dt_))
    out = {"samples": int(len(t)), "duration_s": float(t[-1] - t[0]), "fs_hz": fs,
           "gaps_over_10ms": int(np.sum(dt_ > 0.01)), "settled_from_s": settled_from_s, "detrend_warmup": detrend,
           "axes": {}}
    for k, axis in enumerate(names):
        out["axes"][axis] = _axis(t, rates[:, k], fs, settled_from_s=settled_from_s, detrend=detrend)
    return out


def model_from(analysis: dict, record: str, *, turns: dict | None = None, mount: dict | None = None,
               bias_estimator: str = "E0") -> tuple[dict, dict]:
    axes = analysis["axes"]
    worst = lambda key: max(axes[a][key] for a in AXES)  # noqa: E731 -- the model is one value for all axes
    worst_axis = lambda key: max(AXES, key=lambda a: axes[a][key])  # noqa: E731
    warm = {a: axes[a]["warm_up_exponential"] for a in axes}
    # with an accelerometer the vehicle-yaw axis ("up") sets the ramp: the steepest of x, y, z picked a 3-minute z
    # transient (tau 38 s, 4x the slope) in the 10-23 run's first 30 minutes (G4 rehearsal); without one, as on 10-27
    warm_axis = "up" if "up" in axes else max(AXES, key=lambda a: warm[a]["initial_slope_dps_per_s"])
    detr = bool(analysis.get("detrend_warmup"))
    part = "the whole record less its fitted warm-up" if detr else "settled part"
    settled = "the fitted warm-up's asymptote" if detr else "settled mean"
    # with an accelerometer the noise, walk and bias are the vehicle-yaw axis' too: the sim gives every axis the same
    # value and the algorithm reads their projection on the vertical, so the worst of x, y, z would put another axis'
    # noise into the yaw (the Jetson 2026-11-22 check: x 0.0163, vertical 0.0085 deg/s/rtHz); the worst stays in the
    # provenance. Without one (the 10-23 desk run), the worst axis as on 10-27.
    yaw = "up" in axes
    pick = (lambda key: axes["up"][key]) if yaw else worst  # noqa: E731
    pick_axis = (lambda key: "up") if yaw else worst_axis  # noqa: E731
    ramp = warm[warm_axis]
    if ramp.get("kind") == "exponential_fine" and ramp.get("tau_at_edge"):  # faster than the record resolves
        ramp = {**FALLBACK_WARM_UP, "fallback": ramp["tau_s"]}
    elif ramp.get("kind") == "linear":  # the record's straight slope as the ramp, over the record's length
        ramp_s = float(analysis["duration_s"])
        ramp = {"amplitude_dps": ramp["linear_slope_dps_per_s"] * ramp_s, "tau_s": ramp_s, "edge": ramp["tau_s"]}
    values = {
        "scale": 0.01 if turns is None else round(float(turns["scale"]), 5),
        "initial_bias_dps": round(abs(axes["up"]["settled_bias_dps"]) if yaw
                                  else max(abs(axes[a]["settled_bias_dps"]) for a in AXES), 4),
        "temperature_dps": round(abs(ramp["amplitude_dps"]), 4),
        "temperature_s": round(ramp["tau_s"], 1),
        "random_walk_dps_rts": float(f"{pick('random_walk_bound_dps_rts'):.3g}"),
        "noise_dps_rthz": round(pick("noise_density_dps_rthz"), 5),
        "lsb_dps": float(f"{min(axes[a]['lsb_dps'] for a in AXES):.4g}"),
        "range_dps": 1000.0,
        "mount_error_deg": 1.0 if mount is None else round(float(mount["angle_to_nominal_deg"]), 2),
        "zupt_s": 0.5,
        "zupt_k": 4.0,
        "gap_s": 0.05,
        # gyro plan v5 9.3 A1-A3: the sim reads these (a file without them is the old model)
        "rate_source": "pose_delta",
        "warm_up": "linear" if ramp.get("edge") is not None else "exponential",
        "warm_up_powered_s": 0.0,
        "bias_estimator": bias_estimator,
    }
    provenance = {
        "scale": (("not measured (a static record has no rotation)" if not analysis.get("turns_check")
                   else "turns refused (" + "; ".join(analysis["turns_check"]) + ")")
                  + "; kept from gyro_model_spec_typical" if turns is None
                  else f"measured: tools/fit_gyro_turns.py on {turns.get('record')} ({turns.get('turns')} turns, "
                       f"1 sigma {turns.get('scale_sigma')}); the yaw-relevant axis' scale, signed (measured - 1)"),
        "initial_bias_dps": (f"measured: |{settled}| of the vehicle-yaw axis ({record}; the largest over x, y, z "
                             f"{max(abs(axes[a]['settled_bias_dps']) for a in AXES):.4f}); each run draws U(-x, x)"
                             if yaw else
                             f"measured: the largest |{settled}| over the axes ({record}); each run draws U(-x, x)"),
        "temperature_dps": (f"measured: |A| of the warm-up fit b(t) = settled + A exp(-t/tau) on the minute means, "
                            + ("the vehicle-yaw axis (rates projected on the record's gravity up)" if warm_axis == "up"
                               else f"the axis with the steepest cold-start slope |A|/tau ({warm_axis})")
                            + (f"; tau {ramp['fallback']:.1f} s sat on the 5-s refit's lower edge (a warm-up faster "
                               "than the record resolves), so the 2026-10-27 desk model's A and tau stand in for the "
                               f"sim's warm-up; the noise, walk and bias are the record's from {FAST_SKIP_S:.0f} s on, "
                               "nothing taken out"
                               if "fallback" in ramp else "")
                            + (f"; tau {ramp['edge']:.0f} s sat on the fit grid's edge, so the minute means' "
                               "straight-line slope over the record stands in (A = slope x record length, tau = the "
                               "record length)" if "edge" in ramp else "")
                            + "; the time ramp stands "
                            "in for temperature (a bias-per-kelvin slope, when the record has temperatures, is in the "
                            "fit's json, not in the model)"),
        "temperature_s": (f"measured: tau of that fit (axis {warm_axis}, warm-up kind {warm[warm_axis].get('kind')}: "
                          "the simulated warm-up takes this shape -- exponential and exponential_fine saturate, linear "
                          "is the straight ramp the fit took out, gyro plan 9.3 A2). The model's ramp temperature_dps x t / "
                          "temperature_s starts at 0 and grows without bound at |A|/tau, the measured cold start's "
                          "steepest slope: over a mission of minutes it bounds the measured change, past tau it "
                          "overstates it; the shape (a ramp, not a settling step) is the model's, not the record's"),
        "random_walk_dps_rts": (f"measured conservative bound: max over tau >= the Allan minimum of sigma sqrt(3/tau), the "
                                f"{'axis' if yaw else 'worst axis'} ({pick_axis('random_walk_bound_dps_rts')}), {part}"
                                + (f" (worst of x, y, z {worst('random_walk_bound_dps_rts'):.3g})" if yaw else "")
                                + "; it also stands in for the bias instability (no flicker field)"),
        "noise_dps_rthz": (f"measured: sigma(tau) sqrt(tau) on tau 0.5-5 s, the {'axis' if yaw else 'worst axis'} "
                           f"({pick_axis('noise_density_dps_rthz')}), {part}"
                           + (f" (worst of x, y, z {worst('noise_density_dps_rthz'):.5f})" if yaw else "")),
        "lsb_dps": "measured: the smallest step between sample values (motion_xyz32f output)",
        "range_dps": "datasheet (D400 series 337029-017 4.11), not measured",
        "mount_error_deg": ("assumption kept from gyro_model_spec_typical ("
                            + (f"mount refused: {analysis['mount_refused']}" if analysis.get("mount_refused")
                               else "no mount measurement") + ")" if mount is None
                            else f"measured: the angle between the record's gravity up {mount['up']} and the nominal "
                                 f"mount's (camera pitched {mount['nominal_pitch_rad']} rad down), recorded on the "
                                 f"truck (accelerometer sign: {mount.get('sign_from', 'not settled')}, reversed "
                                 f"{mount.get('accel_reversed')}); the sim injects it about the vehicle's y axis "
                                 "whatever its true direction"),
        "zupt_s": "algorithm setting kept from gyro_model_spec_typical",
        "zupt_k": "algorithm setting kept from gyro_model_spec_typical",
        "gap_s": "algorithm setting kept from gyro_model_spec_typical",
        "rate_source": "sim setting (gyro plan v5 A1): the body rate from the attitude steps, as the age table tool reads it",
        "warm_up": ("the fitted warm-up's shape (gyro plan v5 A2): linear when tau sat on the record length's edge (the "
                    "straight line the fit took out), else the saturating exponential (the 2026-10-27 desk model's A "
                    "and tau, when they stand in, are an exponential's)"),
        "warm_up_powered_s": "the cold start, gyro plan v5 9.3 A2 (C's main condition: the camera powered at the run's start)",
        "bias_estimator": ("the standstill-bias estimator (gyro plan v5 A3); E0 until A4's screen picks one "
                           "(--bias-estimator)"),
    }
    return values, provenance


HEADER = """The D435i gyro fitted to the team unit's static desk record (2026-10-23, serial {serial}, firmware {firmware},
2.2 h, gyro 400 Hz, motion correction off, no factory IMU calibration; ws1 {path}) by tools/fit_gyro_static.py.
A static desk measurement: no driving vibration, mast lift or temperature reading, so it does not complete the gyro
plan's G4 list (docs/design/2026-10-22-d435i-imu-desk-review.md 5). For T2's exploratory C1 comparison only
(docs/plans/2026-10-27-insertion-lateral-drift.md) -- not an adoption of gyro heading."""

RECORD_HEADER = """The D435i gyro fitted by tools/fit_gyro_static.py to the imu_record/1 file {path}
({device}, serial {serial}, firmware {firmware}, SDK {sdk}; started {start} UTC, {duration:.0f} s, gyro {fs:.0f} Hz,
device time {time_source}{temps}). {where}
Gyro plan v5 (docs/plans/2026-10-21-gyro-heading-odometry.md 9) -- a measured model for the simulated comparison, not an
adoption of gyro heading (the user's decision)."""


def record_header(meta: dict, analysis: dict, path: Path, *, on_truck: bool) -> str:
    h = meta.get("header") or {}
    start = h.get("start_wall")
    temps = ", temperatures recorded" if analysis.get("temperature") else ", no temperature rows"
    where = ("Recorded on the truck (mount measured from gravity)." if on_truck else
             "Not recorded on the truck: no mount measurement.")
    return RECORD_HEADER.format(
        path=path, device=h.get("device"), serial=h.get("serial"), firmware=h.get("firmware"), sdk=h.get("sdk"),
        start=dt.datetime.fromtimestamp(start, dt.timezone.utc).strftime("%Y-%m-%d %H:%M") if start else "?",
        duration=analysis["duration_s"], fs=analysis["fs_hz"], time_source=(meta.get("time_source") or {}).get("g"),
        temps=temps, where=where)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", type=Path, help="the 2026-10-23 run directory or an imu_record/1 file")
    ap.add_argument("--out-json", type=Path, required=True)
    ap.add_argument("--out-model", type=Path, required=True)
    ap.add_argument("--settled-from-s", type=float, default=SETTLED_FROM_S,
                    help="the Allan deviation from this second on (default 1800; 0 with --detrend-warmup)")
    ap.add_argument("--detrend-warmup", action="store_true",
                    help="a short record: remove the fitted warm-up before the Allan deviation")
    ap.add_argument("--turns", type=Path, help="tools/fit_gyro_turns.py's result: the model's scale")
    ap.add_argument("--mount-from-record", action="store_true",
                    help="the record was taken on the truck on a level floor: the model's mount error is measured")
    ap.add_argument("--nominal-pitch-rad", type=float, default=NOMINAL_PITCH_RAD)
    ap.add_argument("--remount", type=Path, help="a still record after the camera went back on the truck: its gravity "
                                                 "must agree with the static record's within 1 deg for the mount to count")
    ap.add_argument("--bias-estimator", choices=("E0", "E1", "E2", "E3"), default="E0",
                    help="the standstill-bias estimator the model names (gyro plan v5 A3; A4's screen picks it)")
    ap.add_argument("--min-seconds", type=float, default=G4_MIN_SECONDS,
                    help="a recorder file shorter than this is not a G4 record (default 1800)")
    ap.add_argument("--no-depth", action="store_true", help="the record was taken without --depth (not a G4 record)")
    ap.add_argument("--waive", action="store_true",
                    help="fit despite the record check's failures (each written into the model's header)")
    args = ap.parse_args(argv)
    t, rates, meta, extras = load_record(args.run)
    waived: list[str] = []
    if extras is not None:
        bad = check_record(meta, extras, min_seconds=args.min_seconds, need_depth=not args.no_depth)
        meta["record_check"] = bad
        if bad and not args.waive:
            ap.error("not a G4 record: " + "; ".join(bad) + " (--waive fits it anyway, written into the model)")
        waived = bad
    names, cols, up = AXES, rates, None
    if extras is not None and len(extras.accel):
        up = up_axis(extras.accel_t_s, extras.accel, nominal_pitch_rad=args.nominal_pitch_rad)
        names, cols = (*AXES, "up"), np.column_stack((rates, rates @ np.asarray(up["up"])))
    elif args.mount_from_record:
        ap.error("--mount-from-record needs an accelerometer (an imu_record/1 file)")
    analysis = analyse(t, cols, settled_from_s=args.settled_from_s, detrend=args.detrend_warmup, names=names)
    analysis["meta"] = meta
    analysis["up_axis"] = up
    if extras is not None:
        analysis["temperature"] = {
            name: {axis: temperature_fit(t, cols[:, k], extras.temp_t_s, v) for k, axis in enumerate(names)}
            for name, v in extras.temps.items() if np.isfinite(v).sum() >= 3}
    turns = None
    if args.turns is not None:
        turns = json.loads(args.turns.read_text()) if args.turns.exists() else {"missing": str(args.turns)}
    if turns is not None:
        analysis["turns"] = turns
        bad = (["no turns result (" + turns["missing"] + ")"] if "missing" in turns
               else check_turns(turns, (meta.get("header") or {}).get("serial")))
        analysis["turns_check"] = bad
        if bad:  # the scale and the sign fall back alone; the static fit stands
            print("turns refused, the scale stays the typical model's: " + "; ".join(bad), file=sys.stderr)
            turns = None
    mount = None
    if args.mount_from_record:
        try:
            mount = resolve_mount(up, turns)
            if args.remount is None:
                raise ValueError("no remount record (--remount): the mount after the table turns is not checked")
            mount = check_remount(up, args.remount, mount, serial=(meta.get("header") or {}).get("serial"))
        except (ValueError, OSError) as e:  # the mount alone falls back, whatever was settled before the refusal
            mount = None
            analysis["mount_refused"] = str(e)
            print(f"mount refused, the mount error stays the typical model's: {e}", file=sys.stderr)
        analysis["mount"] = mount
    values, provenance = model_from(analysis, str(args.run), turns=turns, mount=mount,
                                    bias_estimator=args.bias_estimator)
    if extras is None:
        header = HEADER.format(serial=meta.get("serial_number"), firmware=meta.get("firmware_version"), path=args.run)
    else:
        header = record_header(meta, analysis, args.run, on_truck=args.mount_from_record)
        if waived:
            header += "\nRECORD CHECK WAIVED (not a G4 record): " + "; ".join(waived)
    args.out_model.write_text(model_text(values, provenance, header=header))
    analysis["model"] = values
    args.out_json.write_text(json.dumps(analysis, indent=1, allow_nan=False, default=_jsonable))
    for axis in names:
        a = analysis["axes"][axis]
        print(axis, {k: a[k] for k in a if k not in ("allan", "warm_up")},
              {k: a["warm_up"][k] for k in ("change_dps", "settle_s", "settled_mean_dps")})
    if up is not None:
        print("up", up)
    print("model", values)
    return 0


def _jsonable(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, np.generic):
        return o.item()
    raise TypeError(f"not JSON serialisable: {type(o)}")


if __name__ == "__main__":
    sys.exit(main())
