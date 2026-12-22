"""How far beside its line the truck ends a straight 1 m or 2 m it started with the steering short of its angle (a leg
driven as it stands, steer_push.py): the goto client's tracker, link table and push on ``tools/goto_link_sim.Truck``.

The motor stands ``short`` deg off the straight's motor angle at the start. On rolling wheels it either moves no more at
all (``stuck``), or stands short of its command by 1.4 deg (a quarter of the truck day's worst 5.4) or by all 5.4. The
truth's link is the table, or it 15 % and 1 deg off either way; the encoders' curvature bias is +-0.028 1/m.

    PYTHONPATH=src:. python docs/validation/2026-12-22-steer-short/as_is_straight.py"""
import itertools
import math

import numpy as np

from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
from forklift_core.plant import steer_link as sl
from forklift_core.plant.steer_push import SteerPush
from tools import goto_link_sim as gl

LINK = sl.load()


def drive(length, short_deg, side, stick_deg, truth, v):
    gain, offset, enc = truth
    case = gl.Case("as_is", q_max_deg=30.0, link_gain_err=gain, link_offset_deg=offset, enc_bias=enc)
    t = gl.Truck(LINK, case, 0.0, 0.0, 0.0)
    # the motor angle straight on needs from this side, and the motor standing short of it on that side
    branch = LINK.up if side < 0 else LINK.down
    want = sl.inverse(branch, 0.0)
    t.q = want + side * math.radians(short_deg)
    t.wheel = t.truth_link.branch(0 if side < 0 else 1, t.q)
    t.wheel_est = LINK.branch(0 if side < 0 else 1, t.q)
    n = int(round((length + 0.02) / 0.05)) + 1
    xs = np.linspace(0.0, length, n)
    tracker = RearAxlePathTracker(np.column_stack((xs, np.zeros((n, 2)))), np.ones(n, int), np.zeros(n), TrackerConfig(
        cruise_speed_mps=v, max_curvature_inv_m=t.achievable_k(), max_acceleration_mps2=gl.ACCEL, lookahead_m=0.28,
        position_tolerance_m=0.10, yaw_tolerance_rad=0.15, cusp_position_tolerance_m=0.10, cusp_yaw_tolerance_rad=0.10,
        cusp_brake_window_m=0.008, cusp_heading_pending_rad=0.20, overshoot_tolerance_m=0.05, stop_speed_mps=0.012,
        max_cross_track_error_m=0.5, max_reverse_speed_mps=0.1))
    push, clock, worst = SteerPush(), 0.0, 0.0
    while clock < 60.0:
        cmd = tracker.update(np.array(t.believed), t.v, gl.DT)
        if cmd.status in ("arrived", "failed") or t.x >= length:
            break
        q_want = t.motor_for(cmd.curvature_inv_m)
        e = push.step(clock, q_want, t.q, True) - t.q
        free = 0.0 if stick_deg is None else max(0.0, abs(e) - math.radians(stick_deg))
        t.step(cmd.speed_mps, t.q + math.copysign(free, e))
        clock += gl.DT
        worst = max(worst, abs(t.y))
    return t.y, math.degrees(t.yaw), worst


if __name__ == "__main__":
    truths = [(0.0, 0.0, 0.0), (0.15, 1.0, 0.028), (-0.15, -1.0, -0.028), (0.15, 1.0, -0.028), (-0.15, -1.0, 0.028)]
    print("wheelbase", gl.WHEELBASE_M)
    print("| length m | short deg | motor while rolling | beside, table right cm | beside, worst cm | heading, worst deg |")
    print("|---|---|---|---|---|---|")
    for length, short, (name, stick) in itertools.product(
            (1.0, 2.0), (0.0, 2.0, 4.0, 6.0), (("stuck", None), ("5.4 short", 5.4), ("1.4 short", 1.4))):
        rows = [[drive(length, short, side, stick, tr, 0.20) for side in (-1, 1)] for tr in truths]
        flat = [r for pair in rows for r in pair]
        print(f"| {length:.0f} | {short:.0f} | {name} | {max(abs(r[0]) for r in rows[0]) * 100:.1f} | "
              f"{max(abs(r[0]) for r in flat) * 100:.1f} | {max(abs(r[1]) for r in flat):.1f} |")
