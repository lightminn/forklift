"""The odometry history entries the real loop builds from its STATEs (real safety wiring design 5a, 1.1) -- one copy,
shared by the loop and the observe run's SLAM path (PR 7 design 6.1, 8: "the loop's own function, never a copy").

- ``odometry_step(odometry, state)``: the raw odometry advanced by one STATE, the encoder fault bits as its cut.
- ``odom_entry(...)``: the STATE's measurement interval ``[receipt - delay bound, receipt]`` (core seconds) with its raw
  odometry pose, ``included`` only with a bound within ``state_delay_s``, and the motion bounds a scan placement checks
  against ``v_scan``: each wheel's speed over the interval from the previous STATE (MCU time) plus its error width
  (the acceleration over half the interval and a count at each end -- ``EncoderSpeedParams.error``), so the largest
  speed inside the interval, not its mean (Codex 5a impl P1-4); the yaw rate from the wheel difference with both
  widths. An entry is ``(lo_s, hi_s, pose, continuous, included, speed_ok, yaw_ok, speed_mps, yaw_rate)``: the last two
  are those bounds themselves (the turn at least the steering's), None without an interval to read them from.
"""

from __future__ import annotations

import math

from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.plant.real_vehicle import wheel_count_delta

# contract 3.3; plan 2026-12-11-fw-minimal-stops 2: a wheel judged stuck or wrong-way drives open loop on a newer image
# instead of a FAULT, and its count is not trusted for the arming either
ENCODER_CUT = (FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_JUMP_R | FaultFlag.ENCODER_STUCK_L
               | FaultFlag.ENCODER_STUCK_R | FaultFlag.ENCODER_POLARITY_L | FaultFlag.ENCODER_POLARITY_R)


def odometry_step(odometry, state, play=None, **timing):
    """A steering cut for its arming may report a finite angle again while its bit is still set: no steering then, as
    for the firmware's NaN (plan 2026-12-11-fw-minimal-stops 2; gate_replay reads the bit the same way).

    ``play`` (the real truck's ``RealPlayModel``, plan 2026-12-12-real-play-compensation section 6): every STATE feeds
    it (a missing steering or a broken step makes its contact side unknown), and while it is on with the contact side
    known the odometry turns with the wheel-side estimate -- one pose for every reader, so no comparison mixes a
    motor-side and a wheel-side frame. Otherwise the motor q, as without it.

    ``timing``: ``RealOdometry.update``'s ``rx_ns``, ``drive_zero`` and ``lift_moving``, for an odometry with a corrected
    turn (``held_heading``)."""
    flags = int(state.fault_flags)
    q = math.nan if flags & int(FaultFlag.STEER_SENSOR_INVALID) else float(state.steering_rad)
    angle = q
    if play is not None:
        if play.valid(q):
            play.measured(q)
        else:
            play.lost()
        angle = play.odometry_angle(q)
    step = odometry.update(int(state.mcu_time_us), int(state.boot_id), int(state.wheel_count_left),
                           int(state.wheel_count_right), angle, encoder_cut=bool(flags & int(ENCODER_CUT)), **timing)
    if hasattr(play, "undo") and step.reason == "time_not_increasing":
        play.undo()  # an old STATE (a reconnect's) moves the link's wheel no more than the bridge's permit's
    if play is not None and (step.continuity_broken or step.reason == "carried"):
        play.lost()  # a gap, a new boot, an encoder cut: what the wheel did meanwhile is not known
    return step


def odom_entry(state, step, *, hi_s: float, delay_b, state_delay_s: float, prev, has_history: bool, params,
               v_scan_mps: float, kappa_max: float, steering_rad: float | None = None):
    """``(entry, prev)``: this STATE's entry and the reference the next one compares with (``prev`` is the previous
    STATE's ``(boot, MCU s, counts)``; ``has_history``: an entry exists before this one). ``steering_rad``: the angle
    the turn bound widens instead of the STATE's (the play compensation's wheel estimate, plan
    2026-12-12-real-play-compensation section 6; the bound still widens it by the whole backlash)."""
    included = delay_b is not None and delay_b <= state_delay_s
    lo = hi_s - (state_delay_s if delay_b is None else delay_b)
    pose = tuple(float(v) for v in step.pose)
    speed_ok = yaw_ok = True
    speed = turn = None
    mcu_s = int(state.mcu_time_us) / 1e6
    counts = (int(state.wheel_count_left), int(state.wheel_count_right))
    nxt = (int(state.boot_id), mcu_s, counts)
    if has_history and prev is not None and prev[0] == int(state.boot_id):
        dt = mcu_s - prev[1]  # the MCU's own interval between the two measurements
        if dt <= 0.0:
            speed_ok = yaw_ok = False
        else:
            p = params
            v = []
            for w in (0, 1):
                dc = wheel_count_delta(counts[w], prev[2][w])
                v.append(2.0 * math.pi * p.radius_m[w] * dc / (p.counts_per_rev[w] * dt))
            # the interval's own curvatures (the STATE's steering, the backlash and the rate over it; none readable:
            # the whole map) and their change at this interval's axle speed (2026-12-09, Codex #869 r4 P1-2)
            q = getattr(state, "steering_rad", None) if steering_rad is None else steering_rad
            kappa, dkappa = p.turn_bound(None if q is None else (float(q),), dt)
            v_axle = (abs(v[0]) + abs(v[1])) / 2.0 + p.axle_accel_mps2 * dt / 2.0
            e = [p.error(w, dt, 0.0, kappa, dkappa, v_axle) for w in (0, 1)]
            speed, turn = abs((v[0] + v[1]) / 2.0) + max(e), (abs(v[1] - v[0]) + e[0] + e[1]) / p.track_m
            if speed > v_scan_mps + 1e-9:
                speed_ok = False
            if turn > v_scan_mps * max(kappa_max, 1e-9) + 1e-9:
                yaw_ok = False
            turn = max(turn, speed * kappa)  # the steered one: a slipping wheel can read as the other
    # a silence carried over by the counts: the pose goes on, no scan is placed inside it
    return (lo, hi_s, pose, not step.continuity_broken and step.reason != "carried", included, speed_ok, yaw_ok,
            speed, turn), nxt


__all__ = ["ENCODER_CUT", "odom_entry", "odometry_step"]
