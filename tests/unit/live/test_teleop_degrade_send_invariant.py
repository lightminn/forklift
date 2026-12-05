"""The DEGRADE session's last check before the board (lead 2026-12-05, after Codex impl review rounds 27-30): whatever
order the permit, the cap, the latch, STOP and the operator's input change in, a DRIVE handed to the adapter -- or
finished by it after a cycle in between -- never asks more than the permit and the cap in force at that moment.

A randomized walk over the rig of test_teleop_bridge_degrade (seeds fixed, so a failure reproduces): before each 20 ms
cycle the floor permit per direction, the operator's input, the duty cap and a STOP change at random; after it the
adapter takes 0-3 frames, and may leave the last one half written across the next cycle. The oracle is the test's own
floor and cap, not the core's view; with both MTs frozen (odd seeds) also the board's own reversal wait: a DRIVE the
other way only after the board has reported no duty for REVERSE_HOLD_S (Codex impl review round 31 P1-1)."""

from __future__ import annotations

import random

import pytest

from forklift_core.live import real_teleop as rt
from forklift_core.mcu_link.messages import Drive
from forklift_core.safety.teleop_drive import REVERSE_HOLD_S

from test_teleop_bridge_degrade import KFF, DegradeMcu, armed, drig, tokened

FLOORS = [("ok", 1.0), ("ok", 1.0), ("ok", 0.08), ("ok", 0.03), ("blocked", 0.0), ("no_scan", 0.0),
          ("scan_stale", 0.0), ("state_delay_over_budget", 0.0), ("synthetic_scan", 0.0)]
INPUTS = [(1.0, 0.0), (1.0, 0.0), (1.0, 1.0), (1.0, -1.0), (1.0, 0.5), (-1.0, 0.0), (-1.0, 1.0), (0.4, 0.0),
          (0.0, 0.0)]
KMAX = [float("inf"), float("inf"), 0.05, 0.15, 0.3]
EPS = 1e-6


class DirFloor:
    """The floor permit per direction, and an obstacle on any arc tighter than ``kmax`` (Codex impl review round 33
    P1-1: a frame made at another curvature than the permit judged); the oracle reads the same values."""

    def __init__(self):
        self.by_dir = {1: ("ok", 1.0), -1: ("ok", 1.0)}
        self.kmax = float("inf")

    def __call__(self, curvatures, direction, check):
        if max(abs(float(k)) for k in curvatures) > self.kmax:
            return 0.0, "blocked"
        why, lim = self.by_dir[1 if direction > 0 else -1]
        return lim, why


def axle_speed(r, m):
    """The DRIVE's axle speed (m/s): the wheels' mean surface speed, signed by the wheels' direction."""
    rl, rr = r.bridge.params.radius_m
    return (m.left_wheel_rad_s * rl + m.right_wheel_rad_s * rr) / 2.0


def violation(r, floor, m, cap):
    """Why this DRIVE must not reach the board now (None: it may)."""
    if m.left_wheel_rad_s == 0.0 and m.right_wheel_rad_s == 0.0:
        return None
    a = r.arbiter
    if a.mode == "STOPPED" or not a.armed:
        return f"nonzero while {a.mode} armed={a.armed}"
    v = axle_speed(r, m)
    d = 1 if v > 0 else -1
    # the arcs a DRIVE's own permit covers: its curvature grown by the teleop margin, as the bridge bundles them
    kappa = r.bridge.kin.held_curvature((m.steering_rad,)) or 0.0
    if abs(kappa) + r.arbiter.config.teleop_limits.curvature_margin_inv_m > floor.kmax + EPS:
        return f"curvature {kappa:.4f} with its margin beyond the arcs allowed ({floor.kmax})"
    why, lim = floor.by_dir[d]
    if why in rt.STOPS_ABOVE_CAP:
        return f"nonzero under {why}"
    if not rt.unjudgeable(why) and abs(v) > lim + EPS:
        return f"axle {abs(v):.4f} over the permit {lim} ({why})"
    top = max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) * KFF
    bound = cap * (rt.LATCH_CAP_FACTOR if r.bridge._latch else 1.0)  # noqa: SLF001
    if top > bound + EPS:
        return f"duty {top:.4f} over the cap {bound:.4f}"
    return None


def decode(r, f):
    return [x.message for x in r.dec.feed(f.data, r.now)]


@pytest.mark.parametrize("seed", [*range(12), 76])  # 76: an old turning frame past a moved arc bundle (round 33)
def test_a_drive_reaching_the_board_is_within_the_permit_and_cap_of_that_moment(seed):
    rnd = random.Random(seed)
    floor = DirFloor()
    cap = 0.30
    frozen = seed % 2 == 1
    mcu = DegradeMcu()
    if frozen:
        mcu.frozen = {0, 1}  # no measured speed: the open loop's reversal waits
    r = drig(floor=floor, duty_cap=cap, mcu=mcu, arbiter_kw_extra={"parts_requests": True})
    tok = tokened(r)
    armed(r)
    board = {"dir": 0, "zero_ns": None}  # the board's applied direction and since when it applies none

    def deliver(m, seq, i, how):
        if isinstance(m, Drive):
            bad = violation(r, floor, m, cap)
            assert bad is None, (seed, i, how, bad)
            v = axle_speed(r, m)
            if frozen and v != 0.0 and board["dir"] and (1 if v > 0 else -1) != board["dir"]:
                z = board["zero_ns"]
                # the STATEs come every 10 ms: the board's first zero may be up to one STATE before the one seen
                assert z is not None and r.now - z >= (REVERSE_HOLD_S - 0.010) * 1e9, \
                    (seed, i, how, "reversed early", None if z is None else (r.now - z) / 1e9)
        r.sent.append((r.now, m))
        r.mcu.receive(m, seq)
    req_seq = 0
    half = None  # the frame left half written across a cycle
    stop_at = rnd.randrange(150, 260)
    handed = 0
    for i in range(260):
        if rnd.random() < 0.2:
            floor.by_dir[rnd.choice((1, -1))] = rnd.choice(FLOORS)
        if rnd.random() < 0.1:
            floor.kmax = rnd.choice(KMAX)
        sp, cu = rnd.choice(INPUTS)
        teleop = {"speed_ratio": sp, "curvature_ratio": cu,
                  "extra": {"drive_input_released": sp == 0.0 or rnd.random() < 0.1}}
        before = None
        if rnd.random() < 0.03:
            req_seq += 1
            new = round(rnd.uniform(0.04, 0.30), 3)

            def before(rr, new=new, seq=req_seq):
                rr.say("duty_cap_set", value=new, request_token=tok, request_seq=seq)
        if i == stop_at:
            def before(rr):
                rr.say("stop")
        elif i < stop_at and not r.arbiter.armed and i % 10 == 0:
            def before(rr):  # the link lost its DRIVEs long enough to disarm (or the MCU stopped): arm again
                if rr.arbiter.mode == "STOPPED":
                    rr.say("rearm")
                else:
                    rr.say("mode_request", to="TELEOP")
                    rr.say("arm")
        r.cycle(teleop=teleop, before=before, transmit=False)
        cap = r.bridge.duty_cap
        st = r.host.state
        signed = [d for d in st.duty_e4 if d]
        if signed:
            board["dir"], board["zero_ns"] = (1 if signed[0] > 0 else -1), None
        elif board["zero_ns"] is None:
            board["zero_ns"] = r.now
        if half is not None:
            # the adapter finishes the frame it had started, unless the host voided it meanwhile
            if r.host.voided(half):
                r.host.frame_abandoned(half, 1, r.now)
            else:
                for m in decode(r, half):
                    deliver(m, half.seq, i, "finished")
                r.host.frame_written(half, r.now)
            half = None
        for k in range(0 if rnd.random() < 0.1 else rnd.randrange(1, 4)):
            f = r.host.next_frame(r.now)
            if f is None:
                break
            msgs = decode(r, f)
            for m in msgs:
                if isinstance(m, Drive):
                    handed += m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0
                    assert violation(r, floor, m, cap) is None, (seed, i, "handed", violation(r, floor, m, cap))
            if k == 2 or rnd.random() < 0.1:
                half = f  # left half written across the next cycle
                break
            for m in msgs:
                deliver(m, f.seq, i, "handed")
            r.host.frame_written(f, r.now)
    assert handed > 15, handed  # the walk did drive
    assert r.nonzero_sent(), "nothing nonzero ever reached the board"
