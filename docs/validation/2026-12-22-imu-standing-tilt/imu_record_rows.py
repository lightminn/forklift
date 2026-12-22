#!/usr/bin/env python3
"""An ``imu_record/1`` file as station/imu_stand rows, and the two studies of 2026-12-22-imu-standing-tilt.md.

    imu_record_rows.py stand <imu.jsonl>            every 10 s stand of the record through imu_stand.stand
    imu_record_rows.py watch <imu.jsonl> [B_ms ...] the watch over the whole record at each bound, gap limit 50 / 100 ms
    imu_record_rows.py cut <imu.jsonl> <out.npz>    the first 12 s, as tests/fixtures/imu_stand holds them
"""

from __future__ import annotations

import collections
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

from forklift_core.safety.real_watch import ImuWatch, load_imu_config
from forklift_core.sensors.imu_source import ImuSource, load_imu_source_config
from forklift_core.station import imu_stand
from forklift_core.station.calibration import CalibrationRefused

REPO = Path(__file__).resolve().parents[3]
WATCH = REPO / "config/real/safety_watch.yaml"
SKIP = 200  # accel rows after the start-up jump: the operating run's face attaches after the first samples


def read(path) -> tuple[list, list, int]:
    rows, start = {"a": [], "g": []}, None
    with open(path, encoding="utf-8") as f:
        for line in f:
            r = json.loads(line)
            if r["t"] == "header":
                start = int(r["start_host_ns"])
            elif r["t"] == "imu":
                rows[r["s"]].append((r["host_ns"], r["dev_us"], r["ts_ms"], r["dom"], (r["x"], r["y"], r["z"])))
    return rows["a"], rows["g"], start


def stands(path) -> None:
    accel, gyro, start = read(path)
    watch, source = load_imu_config(WATCH), load_imu_source_config()
    out, t, moving = [], imu_stand.device_s(accel[SKIP]), 0
    times = np.array([imu_stand.device_s(r) for r in accel])
    while t + 10.05 < times[-1]:
        part = accel[int(np.searchsorted(times[SKIP:], t)) + SKIP:int(np.searchsorted(times[SKIP:], t + 10.01)) + SKIP]
        g = [r for r in gyro if part[0][0] <= r[0] <= part[-1][0]]
        try:
            out.append(imu_stand.stand(part, g, head=accel[:64], open_ns=start, accel_hz=200.0, source_cfg=source,
                                       watch_cfg=watch, base_from_optical=imu_stand.nominal_rotation(0.10),
                                       mount="nominal", speed_mps=0.15, base_m=0.53))
        except CalibrationRefused:
            moving += 1
        t += 10.0
    print(f"{path}: {len(out)} stands, {moving} not a stand")
    for name, f in (("pitch down deg", lambda r: r.pitch_down_deg), ("roll deg", lambda r: r.roll_deg),
                    ("p99 sample angle deg", lambda r: r.level.spread_deg), ("1 s mean drift deg", lambda r: r.drift_deg),
                    ("|a| m/s2", lambda r: r.level.norm_mean), ("sd max axis m/s2", lambda r: max(r.noise_mps2)),
                    ("delay spread ms", lambda r: r.delay_spread_s * 1e3), ("receipt gap ms", lambda r: r.receipt_gap_s * 1e3),
                    ("delay upper ms", lambda r: r.delay_upper_s * 1e3)):
        v = np.array([f(r) for r in out])
        print(f"  {name:22s} min {v.min():8.3f}  median {np.median(v):8.3f}  max {v.max():8.3f}")
    print("  warnings", dict(collections.Counter(code for r in out for code, _ in r.warnings)))


def watch_over(path, bounds_ms) -> None:
    accel, _gyro, _start = read(path)
    accel = accel[SKIP:]
    base = load_imu_config(WATCH)
    ref = tuple(np.mean([r[4] for r in accel[:600]], axis=0))
    print(f"{path}: {(accel[-1][0] - accel[0][0]) / 1e9:.0f} s; armed again 1 s after every stop")
    for b in bounds_ms:
        for gap in (0.05, 0.1):
            clock = {"ns": 0}
            src = ImuSource(replace(load_imu_source_config(), delay_bound_s=b / 1e3), operating=False,
                            now_ns=lambda c=clock: c["ns"])
            w = ImuWatch(replace(base, gap_max_s=gap, level_ref=ref))
            stops, now, k, again, armed = collections.Counter(), int(accel[0][0]), 0, 0, 0
            while k < len(accel):
                now += 20_000_000
                while k < len(accel) and accel[k][0] <= now:
                    clock["ns"] = accel[k][0]
                    src.push(accel[k][0], "a", accel[k][1], accel[k][3], accel[k][4], ts_ms=accel[k][2])
                    k += 1
                clock["ns"] = now
                w.note_generation(src.generation())
                for g, lo, hi, v in src.samples(now, 1 << 20):
                    w.add_interval(g, lo, hi, v, now)
                if w.armed:
                    armed += 1
                    why = w.judge(now)
                    if why:
                        stops[why] += 1
                        w.disarm()
                        again = now + 1_000_000_000
                elif now > again:
                    got, _why = w.baseline(int(accel[0][0]))
                    if got is not None:
                        w.arm(got)
                        w.settled(now)
            d = src.delay_diag()
            print(f"  bound {b:4.0f} ms, gap limit {gap * 1e3:3.0f} ms: armed {armed * 0.02:6.0f} s, stops {dict(stops)}, "
                  f"source {src.stopped or 'ran'}, largest spread {d['max_ns'] / 1e6:.1f} ms", flush=True)


def cut(path, out) -> None:
    accel, gyro, start = read(path)
    end = start + 13_000_000_000
    data = {"start_host_ns": np.int64(start)}
    for name, rows in (("accel", accel), ("gyro", gyro)):
        rows = [r for r in rows if r[0] <= end]
        data[f"{name}_host_us"] = np.array([(r[0] - start) // 1000 for r in rows], np.int32)
        data[f"{name}_ts_ms"] = np.array([r[2] for r in rows], np.float64)
        data[f"{name}_xyz"] = np.array([r[4] for r in rows], np.float32)
    np.savez_compressed(out, **data)


if __name__ == "__main__":
    what, path, *rest = sys.argv[1:]
    if what == "stand":
        stands(path)
    elif what == "watch":
        watch_over(path, [float(b) for b in rest] or [20, 25, 30, 35, 40, 45])
    else:
        cut(path, rest[0])
