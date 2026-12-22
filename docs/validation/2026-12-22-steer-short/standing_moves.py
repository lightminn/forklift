"""The truck's standing steering moves of 2026-12-21: the motor-side angle the steering stood at against the angle it
was sent, from the hardware-day clients' logs (their ``state`` rows, about 10 a second).

A move: the applied angle constant for 1.5 s and more while armed with no speed asked and none measured, at an angle a
program asks (0, +-9, +-14, +-15, +-23 deg; what an arming latches is the measured angle itself and is left out), 2 deg
and more from where the hold before it ended. Copies of one log in several folders count once.

    python docs/validation/2026-12-22-steer-short/standing_moves.py data/jetson_check/2026-12-21 > standing_moves.csv"""
import glob
import json
import math
import sys

ASKED = (0.0, 9.0, -9.0, 14.0, -14.0, 15.0, -15.0, 23.0, -23.0)


def holds(path):
    run = []
    for line in open(path, errors="ignore"):
        if '"e": "state"' not in line:
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        a, q = r.get("applied") or {}, r.get("steering_rad")
        still = (r.get("armed") and q and a.get("steering_rad") and abs(a.get("speed_mps") or 0) <= 1e-3
                 and abs(r.get("rear_axle_speed_mps") or 0) <= 0.01)
        cmd = math.degrees(sum(a["steering_rad"]) / len(a["steering_rad"])) if still else None
        if run and (cmd is None or abs(run[-1][1] - cmd) > 0.05):
            if run[-1][0] - run[0][0] > 1.5:
                yield run
            run = []
        if still:
            run.append((r["mono_ns"] / 1e9, cmd, math.degrees(sum(q) / len(q))))
    if run and run[-1][0] - run[0][0] > 1.5:
        yield run


def main(root):
    print("log,from_deg,sent_deg,stood_deg,short_deg,held_s,last_second_moved_deg")
    seen = set()
    for path in sorted(glob.glob(root + "/**/logs/*.jsonl", recursive=True)):
        name, before = path.rsplit("/", 1)[-1], None
        if name in seen:
            continue
        seen.add(name)
        for run in holds(path):
            cmd, end = run[0][1], sorted(v[2] for v in run[-4:])[len(run[-4:]) // 2]
            last = [v[2] for v in run if v[0] >= run[-1][0] - 1.0]
            asked = min(ASKED, key=lambda v: abs(v - cmd))
            if before is not None and abs(cmd - before) >= 2.0 and abs(asked - cmd) < 0.06:
                short = (cmd - end) * (1 if cmd > before else -1)  # + short of it, - past it
                print(f"{name[:-6]},{before:.2f},{asked:.0f},{end:.2f},{short:.2f},{run[-1][0] - run[0][0]:.1f},"
                      f"{max(last) - min(last):.2f}")
            before = end


if __name__ == "__main__":
    main(sys.argv[1])
