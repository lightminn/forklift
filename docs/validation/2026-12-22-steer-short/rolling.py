"""The same logs with the wheels rolling (over 0.03 m/s): the steering against a command that stayed the same for 0.8 s and more.

python docs/validation/2026-12-22-steer-short/rolling.py data/jetson_check/2026-12-21"""

import glob
import json
import math
import sys

root = sys.argv[1]
seen = set()
for p in sorted(glob.glob(root + "/**/logs/*.jsonl", recursive=True)):
    name = p.rsplit("/", 1)[-1]
    if name in seen:
        continue
    seen.add(name)
    speed = 0.0
    at = -9
    run = []
    prev = None

    def out(run):
        global prev
        if len(run) >= 8 and run[-1][0] - run[0][0] > 0.8:
            c = run[0][1]
            q = [r[2] for r in run]
            e = sum(q[-4:]) / 4
            print(
                f"{name[9:-6]:28s} cmd {c:+7.2f} end {e:+7.2f} short {c-e:+6.2f} at_start {c-q[0]:+6.2f} v {sum(r[3] for r in run)/len(run):+.3f} t {run[-1][0]-run[0][0]:4.1f}"
            )

    for line in open(p, errors="ignore"):
        if '"e": "tick"' in line:
            r = json.loads(line)
            speed = r["speed"]
            at = r["mono_ns"] / 1e9
            continue
        if '"e": "state"' not in line:
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        t = r["mono_ns"] / 1e9
        a, q = r.get("applied") or {}, r.get("steering_rad")
        v = speed if t - at < 0.3 else 0
        ok = r.get("armed") and q and a.get("steering_rad") and abs(v) > 0.03
        c = math.degrees(sum(a["steering_rad"]) / len(a["steering_rad"])) if ok else None
        if run and (c is None or abs(c - run[0][1]) > 0.15):
            out(run)
            run = []
        if ok:
            run.append((t, c, math.degrees(sum(q) / len(q)), v))
    out(run)
