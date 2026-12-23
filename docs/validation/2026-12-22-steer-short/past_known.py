"""How far the motor goes outside the angles a stopping bound knows, over the way that bound covers, from the bridge's
records (every MCU STATE, 100 Hz), a disarm's coasting included. For the allowance the bounds add for the axis
(``STEER_RESPONSE_NOMINAL_RAD``).

From each STATE rolling over 0.02 m/s: known are the angle read and the commands applied from then on while armed. The way:
0.52 v + v^2 (0.52 s and 0.5 m/s^2, the operating permit's stop). What a bound needs is the turn at the stop, so the angle
outside is weighed by the way driven under it: ``sum(outside ds) / way``.

"any side": outside the known angles. "outward": outside them and the middle (0 deg), which is where an axis let go returns to.

    python docs/validation/2026-12-22-steer-short/past_known.py data/jetson_check/2026-12-22"""

import glob
import json
import math
import sys

RADIUS_M = 0.127
LONGEST_S = 1.5


def states(path):
    """(time, boot, angle, applied angle or None, speed, armed) of each STATE row."""
    out, applied = [], None
    for line in open(path, errors="ignore"):
        state = '"mcu_time_us"' in line[:60]
        if not state and '"applied"' not in line:
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if not state:
            a = r.get("applied")
            c = a.get("steering_rad") if isinstance(a, dict) else None
            applied = float(sum(c) / len(c)) if c else None
        elif all(k in r for k in ("steering_rad", "mode", "wheel_rate_left_rad_s", "wheel_rate_right_rad_s")):
            armed, q = r["mode"] == "ARMED", r["steering_rad"]
            v = (r["wheel_rate_left_rad_s"] + r["wheel_rate_right_rad_s"]) / 2.0 * RADIUS_M
            known = q is not None and math.isfinite(q) and "STEER_SENSOR_INVALID" not in r["fault_flags"]
            out.append((r["mcu_time_us"] / 1e6, r["boot_id"], q if known else math.nan, applied if armed else None, v, armed))
    return out


def outside(rows):
    """(any side, outward, a disarm in the way) in degrees, from each rolling STATE."""
    for i, (t0, boot, q0, c0, v0, armed) in enumerate(rows):
        if not armed or not abs(v0) >= 0.02 or not math.isfinite(q0):
            continue
        way = 0.52 * abs(v0) + v0 * v0
        lo, hi = min(q0, q0 if c0 is None else c0), max(q0, q0 if c0 is None else c0)
        ds, sums, off, t = 0.0, [0.0, 0.0], False, t0
        for u in rows[i + 1:]:
            dt = u[0] - t
            if u[1] != boot or not 0.0 < dt <= 0.05 or u[0] - t0 > LONGEST_S or not math.isfinite(u[2]):
                break
            t, off = u[0], off or not u[5]
            if u[3] is not None:
                lo, hi = min(lo, u[3]), max(hi, u[3])
            step = min(abs(u[4]) * dt, way - ds)
            ds += step
            for n, (a, b) in enumerate(((lo, hi), (min(lo, 0.0), max(hi, 0.0)))):
                sums[n] += max(0.0, a - u[2], u[2] - b) * step
            if ds >= way:
                break
        yield (boot, t0), tuple(math.degrees(s / way) for s in sums) + (off,)


def main(root):
    seen, got = set(), {False: [], True: []}
    for path in sorted(glob.glob(root + "/**/teleop.jsonl", recursive=True)):
        rows = states(path)
        if "mock_day" not in path:  # no simulated truck
            for key, (a, b, off) in outside(rows):
                if key not in seen:  # a record's copies once
                    seen.add(key)
                    got[off].append((a, b))
    for off, x in got.items():
        for n, name in enumerate(("any side", "outward")):
            v = sorted(r[n] for r in x)
            if v:
                at = [v[min(len(v) - 1, int(f * len(v)))] for f in (0.5, 0.99, 0.999, 1.0)]
                print(f"{'a disarm in the way' if off else 'armed all the way  '} {name:8s} {len(v):7d}",
                      "p50 {:.2f} p99 {:.2f} p99.9 {:.2f} max {:.2f} deg".format(*at))


if __name__ == "__main__":
    main(sys.argv[1])
