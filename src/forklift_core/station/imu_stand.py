"""What the IMU tilt watch needs from a short stand on the level floor (``tools/real_calibrate.py imu-stand``;
docs/validation/2026-12-22-imu-standing-tilt.md).

About ``SPAN_S`` of accelerometer samples with the truck standing give

- the gravity reference (``safety_watch.yaml imu.level_ref``), its direction in the truck frame and its noise;
- the delay bound the tilt watch runs with. ``DELAY_BOUND_S`` is chosen, not measured: a stand cannot see a constant
  delay. What the stand checks is that this receipt path fits it -- the delays' spread stays inside the bound, the
  receipt gaps leave the watch its gap limit -- and how large the whole delay can be at most (``upper_s``: a fresh
  sample cannot have been taken before the motion module was opened). ``harmless_delay_s`` is what a tilt watch
  tolerates: a delay only makes the tilt trip later, and the later trip lets the body lean further by the climb of
  one wheel in that time.

Rows are ``(host_ns, dev_us, ts_ms, domain, (x, y, z))`` as the owner's callback hands them, in receipt order.
Nothing here refuses for accuracy: a stand that is not a stand raises ``CalibrationRefused``; everything else is a
warning the result carries.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from forklift_core.safety.real_watch import ImuWatch
from forklift_core.sensors.imu_source import ImuSource
from forklift_core.station.calibration import (
    CalibrationRefused,
    LevelResult,
    stand_level,
)

SPAN_S = 10.0             # one unbroken stand this long in device time ...
MIN_SHARE = 0.9           # ... with at least this share of what the opened accel rate gives in it
# the bound the tilt watch runs with: over the largest delay spread of the 2026-12-22 records (24 ms in 21 min of
# driving), and with 100 ms allowed between samples it leaves 60 ms for an uneven receipt (27 ms seen)
DELAY_BOUND_S = 0.040
BLOCK_S = 1.0             # the stand's one-second means: their spread says whether it stood
TURN_MAX_RAD_S = 0.02     # a one-second mean rate this far from the stand's own mean: the truck was turning
FRESH_STEP_S = 0.0125     # a device-time step over 2.5 accel periods among the first samples: the ones before it may be old
# how fast a wheel rises while it climbs an edge, over the truck's speed, from the moment the lean passes the watch's
# 8 deg on. The axle climbs steepest at the first contact and ever slower after it: 8 deg over the 0.53 m track is a
# rise of 74 mm, and there the slope is at most 1.40 even for an edge as high as the wheel's radius (0.127 m), which
# no wheel climbs. sqrt(3) is over that (tests/unit/station/test_imu_stand.py walks every such edge)
CLIMB_SLOPE = math.sqrt(3.0)
CLOCK_DRIFT = 1e-4        # device clock against the host's (imu_source's 100 ppm; -85 to -99 ppm measured)
LEAN_EXTRA_DEG = 2.0      # what the later trip may cost: the harmless delay is this much further lean (assumed)
BASIS_DOC = "docs/validation/2026-12-22-imu-standing-tilt.md"


@dataclass(frozen=True)
class StandResult:
    level: LevelResult                    # the reference (IMU frame), |a|, the p99 angle about it, the sample count
    span_s: float
    noise_mps2: tuple[float, float, float]  # one sample's standard deviation per axis
    drift_deg: float                      # the largest angle of a one-second mean from the reference
    pitch_down_deg: float                 # the camera's optical axis under the horizontal (level floor)
    roll_deg: float                       # its right side up
    gravity_truck: tuple[float, float, float]  # the unit gravity direction in base_link, by the mount below
    off_vertical_deg: float               # that direction from straight down: floor slope + mount error together
    mount: str                            # "measured" | "nominal": which camera mount turned it into base_link
    delay_bound_s: float
    delay_spread_s: float                 # the delays' spread over the stand (what the bound must hold)
    receipt_gap_s: float                  # the longest time between two receipts
    delay_upper_s: float | None           # no sample of the stand was older than this at its receipt (None: unknown)
    delay_harmless_s: float               # what the watch tolerates at ``speed_mps``
    speed_mps: float
    watch: str | None                     # the watch itself run over the stand: None, or why it stopped
    warnings: tuple[tuple[str, str], ...] = ()


def harmless_delay_s(speed_mps: float, *, base_m: float, extra_deg: float) -> float:
    """The delay in which a truck at ``speed_mps``, past the watch's limit, leans at most ``extra_deg`` further: one
    wheel climbing an edge rises ``CLIMB_SLOPE`` x speed, over the shorter of the track and the wheelbase (``base_m``).
    A wheel dropping off an edge is not what this bounds: its lean is over before the watch's hold is."""
    if not speed_mps > 0 or not base_m > 0 or not extra_deg > 0:
        raise ValueError("speed_mps, base_m and extra_deg must be > 0")
    return math.radians(extra_deg) * base_m / (CLIMB_SLOPE * speed_mps)


def device_s(row) -> float | None:
    """The row's device time in seconds (the full device clock, else the 32-bit frame counter), None without one."""
    _host, dev_us, ts_ms, dom, _v = row
    if str(dom).rsplit(".", 1)[-1] == "hardware_clock" and isinstance(ts_ms, (int, float)) and math.isfinite(ts_ms):
        return float(ts_ms) / 1e3
    return None if dev_us is None else float(dev_us) / 1e6


def window(rows, span_s: float = SPAN_S) -> list:
    """The newest rows spanning ``span_s`` of device time ([]: not that much yet, or no device time)."""
    if not rows or device_s(rows[-1]) is None:
        return []
    end = last = device_s(rows[-1])
    for k in range(len(rows) - 1, -1, -1):
        t = device_s(rows[k])
        if t is None or t > last:
            return []  # a missing or stepped-back device time ends the stand there
        last = t
        if end - t >= span_s:
            return list(rows[k:])  # a jump in the device time leaves too few rows (``still_level``)
    return []


def delay_upper_s(rows, head, open_ns) -> float | None:
    """The largest possible delay in ``rows``: the first fresh sample of ``head`` (the first accel rows after the
    open) was taken after ``open_ns``, so a sample ``t`` later on the device clock was taken after ``open_ns + t``.
    Samples before the last jump in ``head`` may be left over from the stream before (they carry device times
    seconds older) and are not used."""
    times = [device_s(r) for r in head]
    if open_ns is None or not times or any(t is None for t in times):
        return None
    steps = [k for k in range(1, len(times)) if times[k] - times[k - 1] > FRESH_STEP_S]
    first = times[steps[-1] if steps else 0]
    worst = None
    for r in rows:
        t = device_s(r)
        if t is None or t < first:
            return None  # another clock, or rows from before the fresh sample
        d = (r[0] - open_ns) / 1e9 - (t - first) * (1.0 - CLOCK_DRIFT)
        worst = d if worst is None else max(worst, d)
    return worst


def _blocks(rows, hz: float) -> np.ndarray:
    v = np.asarray([r[4] for r in rows], float)
    n = max(1, int(round(hz * BLOCK_S)))
    return np.asarray([v[k:k + n].mean(axis=0) for k in range(0, len(v) - n + 1, n)])


def still_level(accel, gyro, *, accel_hz: float, level_tol_deg: float, span_s: float = SPAN_S) -> tuple:
    """``(LevelResult, drift_deg)`` of one stand, or ``CalibrationRefused`` when it is none: too few samples, an
    acceleration that is not gravity or spreads (``stand_level``), or the gyro's one-second means apart."""
    need = math.ceil(MIN_SHARE * span_s * accel_hz)
    if len(accel) < need:
        raise CalibrationRefused("too_few_samples", f"{len(accel)} of {need}")
    level = stand_level([r[4] for r in accel], level_tol_deg=level_tol_deg)
    if len(gyro) >= 2:
        span = (gyro[-1][0] - gyro[0][0]) / 1e9
        means = _blocks(gyro, len(gyro) / span if span > 0 else len(gyro))
        turn = float(np.linalg.norm(means - means.mean(axis=0), axis=1).max()) if len(means) else 0.0
        if turn > TURN_MAX_RAD_S:
            raise CalibrationRefused("turning", f"{turn:.3f} rad/s")
    means = _blocks(accel, accel_hz)
    means = means / np.linalg.norm(means, axis=1)[:, None]
    drift = float(np.degrees(np.arccos(np.clip(means @ np.asarray(level.ref), -1.0, 1.0))).max())
    return level, drift


def _run_source(rows, source_cfg, bound_s: float, watch_cfg) -> tuple:
    """The stand read as the operating run reads it -- the source's intervals into the watch every 20 ms, armed after
    the first second -- : ``(delay spread s, why the watch or the source stopped or None)``."""
    clock = {"ns": int(rows[0][0])}
    src = ImuSource(replace(source_cfg, delay_bound_s=bound_s), operating=False, now_ns=lambda: clock["ns"])
    watch = ImuWatch(watch_cfg)
    begin, end = int(rows[0][0]), int(rows[-1][0])
    now, k, why, unarmed = begin, 0, None, "imu_no_baseline"
    while now < end:
        now = min(now + 20_000_000, end)
        while k < len(rows) and rows[k][0] <= now:
            host, dev_us, ts_ms, dom, v = rows[k]
            clock["ns"] = int(host)
            src.push(int(host), "a", dev_us, dom, v, ts_ms=ts_ms)
            k += 1
        clock["ns"] = now
        watch.note_generation(src.generation())
        for gen, lo, hi, v in src.samples(now, 1 << 20):
            watch.add_interval(gen, lo, hi, v, now)
        if why is not None:
            continue  # stopped: the source is read on for the whole stand's spread
        if watch.armed:
            why = watch.judge(now)
        elif now - begin >= 1_000_000_000:
            baseline, unarmed = watch.baseline(begin)  # none yet: the ARM waits, as the run's does
            if baseline is not None:
                watch.arm(baseline)
                watch.settled(now)
    diag = src.delay_diag()
    # the run drops a late sample and goes on; a stand that measures the bound has none (``late_n``)
    late = "clock_mismatch" if diag["late_n"] else None
    return (diag["max_ns"] or 0) / 1e9, src.stopped or late or why or unarmed


def why_stopped(accel, level: LevelResult, *, source_cfg, watch_cfg, bound_s: float = DELAY_BOUND_S) -> str | None:
    """Why the watch, or the source under it, would have stopped over this stand; None: it held."""
    return _run_source(accel, source_cfg, bound_s, replace(watch_cfg, level_ref=level.ref))[1]


def stand(accel, gyro, *, head, open_ns, accel_hz: float, source_cfg, watch_cfg, base_from_optical, mount: str,
          speed_mps: float, base_m: float, bound_s: float = DELAY_BOUND_S, span_s: float = SPAN_S) -> StandResult:
    """One stand's result. ``base_from_optical``: the 3 x 3 rotation of the camera mount named by ``mount``;
    ``watch_cfg``: the stored ``ImuConfig`` (its level reference is replaced by the stand's for the check)."""
    level, drift = still_level(accel, gyro, accel_hz=accel_hz, level_tol_deg=watch_cfg.level_tol_deg, span_s=span_s)
    up = np.asarray(level.ref)
    gravity = -(np.asarray(base_from_optical, float).reshape(3, 3) @ up)
    off = math.degrees(math.acos(max(-1.0, min(1.0, float(-gravity[2])))))
    spread, why = _run_source(accel, source_cfg, bound_s, replace(watch_cfg, level_ref=level.ref))
    gap = max((b[0] - a[0]) / 1e9 for a, b in zip(accel, accel[1:], strict=False))
    upper = delay_upper_s(accel, head, open_ns)
    harmless = harmless_delay_s(speed_mps, base_m=base_m, extra_deg=LEAN_EXTRA_DEG)
    warnings = []
    if upper is None:
        warnings.append(("delay_upper_unknown", "no first sample to count the delay from"))
    elif upper > harmless:
        warnings.append(("delay_upper_over_harmless", f"{upper * 1e3:.0f} ms possible, {harmless * 1e3:.0f} ms "
                                                      f"harmless at {speed_mps} m/s"))
    if bound_s > harmless:
        warnings.append(("bound_over_harmless", f"{bound_s * 1e3:.0f} ms, {harmless * 1e3:.0f} ms harmless at "
                                                f"{speed_mps} m/s"))
    if why is not None:
        warnings.append(("watch_stopped", why))
    if off > watch_cfg.level_tol_deg:
        warnings.append(("off_vertical", f"{off:.1f} deg by the {mount} mount: sloping floor or another mount"))
    return StandResult(
        level=level, span_s=device_s(accel[-1]) - device_s(accel[0]),
        noise_mps2=tuple(float(x) for x in np.asarray([r[4] for r in accel], float).std(axis=0)), drift_deg=drift,
        pitch_down_deg=math.degrees(math.asin(max(-1.0, min(1.0, float(-up[2]))))),
        roll_deg=math.degrees(math.asin(max(-1.0, min(1.0, float(up[0]))))),
        gravity_truck=tuple(float(x) for x in gravity), off_vertical_deg=off, mount=mount, delay_bound_s=bound_s,
        delay_spread_s=spread, receipt_gap_s=gap, delay_upper_s=upper, delay_harmless_s=harmless,
        speed_mps=float(speed_mps), watch=why, warnings=tuple(warnings))


def nominal_rotation(tilt_down_rad: float) -> np.ndarray:
    """base_link <- optical (x right, y down, z forward) for a camera looking forward, tilted down."""
    c, s = math.cos(tilt_down_rad), math.sin(tilt_down_rad)
    return np.array([[0.0, -s, c], [-1.0, 0.0, 0.0], [0.0, -c, -s]])


__all__ = ["BASIS_DOC", "DELAY_BOUND_S", "SPAN_S", "StandResult", "delay_upper_s", "device_s", "harmless_delay_s",
           "nominal_rotation", "stand", "still_level", "why_stopped", "window"]
