"""At which motor angle did the truck roll straight? From the rear wheels' counts and the motor-side steering angle in a
truck record, two readings of the 2026-12-21 truck (docs/plans/2026-12-22-pallet-align-insert.md 1.2) and of any
drive after it:

    straight_angle.py teleop.jsonl ...              every roll of 0.15 m and more with the motor still (+-0.5 deg)
                                                    within 6 deg of 0
    straight_angle.py --insert insert_*.jsonl ...   insert_run.py's own logs: one leg each, and how far sideways the
                                                    fork tips went over the legs given, in their order

``wheel`` is the turn of the rear axle by the counts as a centre-wheel angle (they read a turn 0-25 % too large, the
12-21 rolls against the gyro); ``straight`` the motor angle that would have rolled straight on the play table's own
branch slope there; ``from`` the side the motor last came from by 1 deg and more (right: it turned up, toward left).
An insertion's log starts with the motor already there: its side is taken as right, whose branch its curve fits."""
import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src"))
from forklift_core.plant import steer_link as sl  # noqa: E402

M_PER_COUNT = 2 * math.pi * 0.127 / (4096 * 100.0)  # config/real/vehicle.yaml of 2026-12-21
TRACK, BASE, TIP = 0.53, 0.66, 1.29
STILL, SIDE, LEAST, NEAR = math.radians(0.5), math.radians(1.0), 0.15, math.radians(6.0)
LINK = sl.load(use="loose")


def judged(q, ds, turn, side):
    k = turn / ds
    wheel = math.atan(k * BASE)
    b = 0 if side == "right" else 1
    slope = (LINK.branch(b, q + 0.02) - LINK.branch(b, q - 0.02)) / 0.04
    zero = min((abs(LINK.branch(b, math.radians(d / 100))), d / 100) for d in range(-800, 801))[1]
    return {"ds_m": round(ds, 3), "motor_deg": round(math.degrees(q), 2), "from": side, "turn_deg": round(math.degrees(turn), 2),
            "kappa": round(k, 4), "wheel_deg": round(math.degrees(wheel), 2),
            "table_wheel_deg": round(math.degrees(LINK.branch(b, q)), 2),
            "straight_deg": round(math.degrees(q - wheel / slope), 2), "table_straight_deg": zero}


def rolls(path):
    """(q, ds, turn, side) of every stretch the motor kept still over."""
    begin, side, turned, last, out = None, None, None, None, []

    def close(end):
        if begin is not None and end is not None:
            dl, dr = (end[1] - begin[1]) * M_PER_COUNT, (end[2] - begin[2]) * M_PER_COUNT
            ds = 0.5 * (dl + dr)
            if abs(ds) >= LEAST and abs(begin[3]) <= NEAR:
                out.append((begin[0], end[0], 0.5 * (begin[3] + end[3]), ds, (dr - dl) / TRACK, side))

    for line in open(path, errors="ignore"):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if r.get("t") != "state" or not math.isfinite(r.get("steering_rad", math.nan)):
            continue
        now = (r["mcu_time_us"] * 1e-6, r["wheel_count_left"], r["wheel_count_right"], r["steering_rad"])
        if last is not None and now[0] < last[0]:
            begin, turned = None, None
        turned = now[3] if turned is None else turned
        if begin is None or abs(now[3] - begin[3]) > STILL:
            close(last)
            begin = now
        if abs(now[3] - turned) >= SIDE:
            side, turned = "right" if now[3] > turned else "left", now[3]
        elif (side == "right" and now[3] > turned) or (side == "left" and now[3] < turned):
            turned = now[3]
        last = now
    close(last)
    return out


def leg(path):
    """insert_run.py's log: the leg's travel by its own counts [m left, right] and the motor angle at its end."""
    a = b = None
    for line in open(path, errors="ignore"):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        a, b = (r, b) if r.get("e") == "roll_begin" else (a, r) if r.get("e") == "roll_end" else (a, b)
    left, right = b["left_m"] - a["travel"][0], b["right_m"] - a["travel"][1]
    return b["q_rad"], 0.5 * (left + right), (right - left) / TRACK


def main(argv):
    if argv[0] == "--insert":
        for gain in (1.0, 1.15, 1.25):
            x = y = w = 0.0
            for p in argv[1:]:
                q, ds, turn = leg(p)
                if gain == 1.0:
                    print(Path(p).name, json.dumps(judged(q, ds, turn, "right")))
                turn /= gain
                x, y, w = x + ds * math.cos(w + turn / 2), y + ds * math.sin(w + turn / 2), w + turn
            print(f"counts read a turn {gain:.2f} x: {x:.2f} m on, {math.degrees(w):+.2f} deg, tips sideways "
                  f"{1e3 * (y + TIP * math.sin(w)):+.1f} mm (+ left)")
        return 0
    for p in argv:
        print(p)
        for t0, t1, q, ds, turn, side in rolls(p):
            print(f"  {t0:9.1f}-{t1:.1f} s", json.dumps(judged(q, ds, turn, side or "right") | ({} if side else {"from": None})))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
