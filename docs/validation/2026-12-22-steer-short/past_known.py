"""How far the motor goes, within W seconds, outside the angles known when a stop is asked: the angle read and every
command applied from then on. For the allowance the stopping bounds add for the axis (``STEER_RESPONSE_NOMINAL_RAD``).

    python docs/validation/2026-12-22-steer-short/past_known.py data/jetson_check/2026-12-21 0.6"""

import glob
import json
import math
import sys


def states(path):
    """(time, applied, read, speed) of each armed STATE row; None where the truck was not armed."""
    out, speed, at = [], 0.0, -9.0
    for line in open(path, errors="ignore"):
        tick = '"e": "tick"' in line
        if not tick and '"e": "state"' not in line:
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        t = r["mono_ns"] / 1e9
        if tick:
            if "speed" in r:
                speed, at = r["speed"] or 0.0, t
            continue
        a, q = r.get("applied") or {}, r.get("steering_rad")
        if not (r.get("armed") and q and a.get("steering_rad")):
            out.append(None)
            continue
        v = max(abs(speed) if t - at < 0.3 else 0.0, abs(r.get("rear_axle_speed_mps") or 0.0))
        out.append((t, math.degrees(sum(a["steering_rad"]) / len(a["steering_rad"])), math.degrees(sum(q) / len(q)), v))
    return out


def past(rows, window_s):
    """(degrees outside, rolling) from each row on."""
    for i, s in enumerate(rows):
        if s is None:
            continue
        lo = hi = s[2]
        out = 0.0
        for u in rows[i:]:
            if u is None or u[0] - s[0] > window_s:
                break
            lo, hi = min(lo, u[1]), max(hi, u[1])
            out = max(out, lo - u[2], u[2] - hi)
        yield out, s[3] > 0.03


def main(root, window_s):
    seen, got = set(), {False: [], True: []}
    for path in sorted(glob.glob(root + "/**/logs/*.jsonl", recursive=True)):
        name = path.rsplit("/", 1)[-1]
        if name not in seen:
            seen.add(name)
            for out, rolling in past(states(path), window_s):
                got[rolling].append(out)
    for rolling, x in got.items():
        x.sort()
        if x:
            at = [x[min(len(x) - 1, int(f * len(x)))] for f in (0.5, 0.99, 0.999, 1.0)]
            print("rolling " if rolling else "standing", len(x), "p50 {:.2f} p99 {:.2f} p99.9 {:.2f} max {:.2f} deg".format(*at))


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]))
