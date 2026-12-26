"""Drive-to-spot PR-A (docs/plans/2026-12-22-drive-to-spot.md 3, 4): can the empty truck drive to a clicked spot with
the 2026-12-21 loose steering link, and how far off does it arrive -- a CPU kinematic measurement before any of the
goto code exists.

The truth: a rear-axle bicycle whose wheel angle follows the motor through ``config/real/steer_link.yaml``'s play
operator (curvature tan(wheel) / 0.66, the steering map's), the motor slewing at ``--q-rate`` toward its command. The
robot: the existing planner (``plan_hybrid_astar``, Reeds-Shepp goal connection, the explorer's settings) and the
runner's ``RearAxlePathTracker`` (the tour driver's settings) on a believed pose that integrates

- ``sensor``: the motor-side KTH angle through the rigid steering map (today's ``pose.odom``), or
- ``wheel``: the rear encoders' difference, the true curvature plus an encoder curvature bias (``--enc-bias``; the
  rolls' encoder - gyro residual reached 0.028 1/m),

with the distance exact, and a standing scan match every ``--look-m`` driven or ``--look-deg`` believed turn: accepted
(believed := truth + N(0, 3 cm / 0.5 deg)) when the believed pose is within the matcher's bound of the truth
(``StandingMatchConfig``: 0.15 m + 0.10 m/m, 2 deg + 2 deg/m, capped 0.6 m / 10 deg), else rejected; three rejections
in a row end the run (``lost``); the matcher's answer is the truth plus that noise, and the bound is checked on it.
The client's steering knows only its table and its own play-operator estimate of the wheel (``--link+`` / ``-`` cases
give the truth a different link: wheel angles x 1.15 / 0.85, +-1 deg). The steering command is the tracker's curvature taken to a wheel angle and, with
``--inverse``, through the link's inverse (the branch the wheel must be pushed along); without it the motor is sent the
wheel angle as if the link were rigid. A run ends ``arrived`` when a final accepted look puts the believed pose within
0.15 m (and 8 deg when the goal has a heading) -- the client's verdict; ``success`` is the truth's own, within 0.15 m / 8 deg. Nothing here is a robot
result: no scans are cast, the match is a bound and a noise, the planner sees exact walls.

    python tools/goto_link_sim.py --out OUT.jsonl [--seeds 3] [--case NAME ...]

``--follow`` instead drives fixed paths with the client's own chain: the
tour driver, ``survey.link_drive`` and the bridge's slews, a steering motor as sticky and slow as the truck's of
2026-12-22 (goto_2355: it breaks away 1.5-4.5 deg off, turns 14 deg/s and stops short), jumping 3 deg by itself now and
then, encoders that miss a turn of ``BEND_INV_M`` (0.55-0.65 m and 9.3 deg over 8 m) and a place corrected about once a
second, 1-3 cm off, half of it taken (``survey.live_fix``). No permit but its speed cap, no scans, no plan after the first.

    python tools/goto_link_sim.py --follow --out OUT.jsonl [--seeds 12] [--route NAME ...] [--lookahead 0.28 0.6 ...]
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
import time
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))

from forklift_core.control.path_tracking import (  # noqa: E402
    RearAxlePathTracker,
    TrackerConfig,
)
from forklift_core.planning.geometry import (  # noqa: E402
    Bounds,
    Footprint,
    Pose2D,
    Rectangle,
)
from forklift_core.planning.grid_collision import make_checker  # noqa: E402
from forklift_core.planning.hybrid_astar import (  # noqa: E402
    PlannerConfig,
    plan_hybrid_astar,
)
from forklift_core.plant import steer_link as sl  # noqa: E402

WHEELBASE_M = 0.66  # config/real/vehicle.yaml steering_map: tan(q) / 0.66
FOOTPRINT = Footprint(1.29, 0.17, 0.36)  # the explorer's unloaded outline (forks included), tests/unit/survey/room_sim
DT = 0.02
ACCEL = 0.30
LOST_M = 3.0  # plan D1: no accepted look over this much path ends the drive (Codex A r2 P2)
LOOK_S = 1.5  # a standing look: three scans at 10 Hz, the match and the settle before them


@dataclass(frozen=True)
class Case:
    name: str
    odom: str = "wheel"  # sensor | wheel
    inverse: bool = True
    enc_bias: float = 0.0  # 1/m, the encoders' curvature bias
    enc_gain: float = 0.0  # and in proportion to the curvature (12-21 rolls: nothing near straight, +5..25 % turning)
    q_max_deg: float = 15.0  # the largest motor command
    room: tuple = (-1.5, 7.5, -3.0, 3.0)  # walls x0, x1, y0, y1 (inside)
    boxes: tuple = ()
    start: tuple = (0.0, -1.5, 0.0)
    goals: tuple = ((5.5, 1.5, 0.0), (1.0, 0.0, math.pi))
    look_m: float = 1.0
    look_deg: float = 15.0
    v_fwd: float = 0.2
    v_rev: float = 0.15
    q_rate: float = 0.3  # rad/s motor slew (the teleop curvature slew 0.5 1/m/s is about 0.33 rad/s of q near 0)
    noise_m: float = 0.03
    noise_deg: float = 0.5
    yaw_res_deg: float = 10.0  # the planner's heading bins (its default pi / 18)
    link_gain_err: float = 0.0  # the truth link's wheel angles x (1 + this) against the client's table (Codex A P1-3)
    link_offset_deg: float = 0.0  # and shifted by this


WIDE = (-1.5, 7.5, -3.0, 3.0)
NARROW = (-1.0, 5.0, -1.75, 1.75)
_N = dict(room=NARROW, start=(0.0, -0.6, 0.0), goals=((3.6, 0.6, 0.0), (0.5, 0.0, math.pi)))
CASES = {c.name: c for c in [
    Case("sensor_rigid", odom="sensor", inverse=False),
    Case("wheel_rigid", odom="wheel", inverse=False),
    Case("sensor_inverse", odom="sensor", inverse=True),
    Case("wheel_inverse", odom="wheel", inverse=True),
    Case("wheel_inverse_bias+", enc_bias=0.028),
    Case("wheel_inverse_bias-", enc_bias=-0.028),
    Case("wheel_inverse_link+", link_gain_err=0.15, link_offset_deg=1.0),
    Case("wheel_inverse_link-", link_gain_err=-0.15, link_offset_deg=-1.0),
    Case("wheel_inverse_q30", q_max_deg=30.0),
    Case("wheel_inverse_narrow", **_N),
    Case("wheel_inverse_narrow_yaw5", yaw_res_deg=5.0, **_N),
    Case("wheel_inverse_narrow_q30", q_max_deg=30.0, **_N),
    Case("wheel_inverse_narrow_q30_yaw5", q_max_deg=30.0, yaw_res_deg=5.0, **_N),
    Case("wheel_inverse_q30_yaw5_link+", q_max_deg=30.0, yaw_res_deg=5.0, link_gain_err=0.15, link_offset_deg=1.0),
    Case("wheel_inverse_q30_yaw5_link-", q_max_deg=30.0, yaw_res_deg=5.0, link_gain_err=-0.15, link_offset_deg=-1.0),
    Case("wheel_inverse_narrow_q30_yaw5_link+", q_max_deg=30.0, yaw_res_deg=5.0, link_gain_err=0.15,
         link_offset_deg=1.0, **_N),
    Case("wheel_inverse_narrow_q30_yaw5_link-", q_max_deg=30.0, yaw_res_deg=5.0, link_gain_err=-0.15,
         link_offset_deg=-1.0, **_N),
]}


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def perturbed(link: sl.SteerLink, gain_err: float, offset_deg: float) -> sl.SteerLink:
    """The truth's link: the client's table with its wheel angles scaled and shifted (an uncertainty the client does
    not know about)."""
    if not gain_err and not offset_deg:
        return link
    f = lambda b: np.column_stack((b[:, 0], b[:, 1] * (1 + gain_err) + math.radians(offset_deg)))  # noqa: E731
    return sl.SteerLink(f(link.up), f(link.down), link.measured_q)


@dataclass
class Truck:
    link: sl.SteerLink  # the client's table
    case: Case
    x: float
    y: float
    yaw: float
    q: float = 0.0
    wheel: float = 0.0  # the truth's wheel angle
    wheel_est: float = 0.0  # the client's: its table's play operator run on the measured motor angle
    v: float = 0.0
    believed: list = field(default_factory=list)
    truth_link: sl.SteerLink | None = None

    def __post_init__(self):
        if self.truth_link is None:
            self.truth_link = perturbed(self.link, self.case.link_gain_err, self.case.link_offset_deg)
        self.wheel = self.truth_link.branch(1, self.q)
        self.wheel_est = self.link.branch(1, self.q)
        self.believed = [self.x, self.y, self.yaw]

    def motor_for(self, k: float) -> float:
        """The motor command for a wanted curvature, from what the client knows (its table and its own wheel
        estimate, never the truth's wheel)."""
        w = math.atan(k * WHEELBASE_M)
        q_max = math.radians(self.case.q_max_deg)
        if not self.case.inverse:
            return max(-q_max, min(q_max, w))
        if (self.link.branch(0, self.q) <= w <= self.link.branch(1, self.q)
                and abs(w - self.wheel_est) < math.radians(0.3)):
            return self.q  # already there: hold the motor (inside the band the wheel does not move)
        q = sl.inverse(self.link.up, w) if w > self.wheel_est else sl.inverse(self.link.down, w)
        return max(-q_max, min(q_max, q))

    def step(self, v_cmd: float, q_cmd: float) -> float:
        """One tick; returns the distance rolled."""
        dq = max(-self.case.q_rate * DT, min(self.case.q_rate * DT, q_cmd - self.q))
        self.q += dq
        self.wheel = self.truth_link.step(self.wheel, self.q)
        self.wheel_est = self.link.step(self.wheel_est, self.q)
        dv = max(-ACCEL * DT, min(ACCEL * DT, v_cmd - self.v))
        self.v += dv
        ds = self.v * DT
        k_true = math.tan(self.wheel) / WHEELBASE_M
        self.x += ds * math.cos(self.yaw + k_true * ds / 2)
        self.y += ds * math.sin(self.yaw + k_true * ds / 2)
        self.yaw = wrap(self.yaw + k_true * ds)
        k_odom = math.tan(self.q) / WHEELBASE_M if self.case.odom == "sensor" else k_true * (1.0 + self.case.enc_gain) + self.case.enc_bias
        b = self.believed
        b[0] += ds * math.cos(b[2] + k_odom * ds / 2)
        b[1] += ds * math.sin(b[2] + k_odom * ds / 2)
        b[2] = wrap(b[2] + k_odom * ds)
        return abs(ds)

    def achievable_k(self) -> float:
        """What the client plans and tracks with: the curvature its table surely reaches at the command limit, the
        weaker side shrunk by the table's uncertainty (steer_link.reach_curvature); with no inverse, what the rigid
        assumption believes."""
        q = math.radians(self.case.q_max_deg)
        if not self.case.inverse:
            return math.tan(q) / WHEELBASE_M
        return sl.reach_curvature(self.link, q, WHEELBASE_M)


def walls(room: tuple, boxes: tuple) -> list:
    x0, x1, y0, y1 = room
    t = 0.2
    out = [Rectangle((x0 + x1) / 2, y0 - t / 2, x1 - x0 + 2 * t, t, 0.0),
           Rectangle((x0 + x1) / 2, y1 + t / 2, x1 - x0 + 2 * t, t, 0.0),
           Rectangle(x0 - t / 2, (y0 + y1) / 2, t, y1 - y0 + 2 * t, 0.0),
           Rectangle(x1 + t / 2, (y0 + y1) / 2, t, y1 - y0 + 2 * t, 0.0)]
    return out + [Rectangle(*b) for b in boxes]


def match_bound(d: float) -> tuple[float, float]:
    """The standing matcher's acceptance bound after ``d`` metres since the last accepted look."""
    return min(0.15 + 0.10 * d, 0.6), math.radians(min(2.0 + 2.0 * d, 10.0))


def run_goal(truck: Truck, goal: tuple, obstacles: list, bounds: Bounds, rng, budget_s: float = 400.0) -> dict:
    """One goal. ``end`` is the client's own verdict (``arrived`` on its belief after an accepted look); ``success`` is
    the truth's: within plan D4's 0.15 m / 8 deg of the goal (Codex A P1-1: a belief inside and the truth outside is
    not a success)."""
    c = truck.case
    kappa = truck.achievable_k()
    planner = PlannerConfig(curvature_limit_inv_m=0.84 * kappa, clearance_m=0.10, max_expansions=20000,
                            primitive_length_m=0.5, obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp",
                            yaw_resolution_rad=math.radians(c.yaw_res_deg))
    checker = make_checker(obstacles, FOOTPRINT, bounds, None)
    rec = {"goal": list(goal), "planner_k": planner.curvature_limit_inv_m, "looks": 0, "rejects": 0, "plans": 0,
           "plan_fail": 0, "legs": 0, "collision": False, "max_off_m": 0.0, "max_heading_err_deg": 0.0,
           "driven_m": 0.0}
    state = {"t": 0.0, "since_look": 0.0, "since_accept": 0.0, "turned": 0.0}
    end = None

    def tick(v_cmd, q_cmd):
        nonlocal end
        ds = truck.step(v_cmd, q_cmd)
        state["t"] += DT
        state["since_look"] += ds
        state["since_accept"] += ds
        rec["driven_m"] += ds
        if ds and not checker.free((truck.x, truck.y, truck.yaw), 0.0):  # braking counts too (Codex A P2-1)
            rec["collision"] = True
            end = "collision"
        rec["max_off_m"] = max(rec["max_off_m"], math.hypot(truck.x - truck.believed[0], truck.y - truck.believed[1]))
        rec["max_heading_err_deg"] = max(rec["max_heading_err_deg"],
                                         abs(math.degrees(wrap(truck.yaw - truck.believed[2]))))

    rejects_row = 0
    while end is None and state["t"] < budget_s:
        rec["plans"] += 1
        t0 = time.monotonic()
        plan = plan_hybrid_astar(Pose2D(*truck.believed), Pose2D(*goal), obstacles, FOOTPRINT, bounds, planner,
                                 deadline=t0 + 8.0)
        if not plan.success:
            rec["plan_fail"] += 1
            end = f"no_path:{plan.status}"
            break
        tracker = RearAxlePathTracker(plan.poses, plan.directions, plan.curvatures_inv_m, TrackerConfig(
            cruise_speed_mps=c.v_fwd, max_curvature_inv_m=kappa, max_acceleration_mps2=ACCEL, lookahead_m=0.28,
            position_tolerance_m=0.10, yaw_tolerance_rad=0.15, cusp_position_tolerance_m=0.10,
            cusp_yaw_tolerance_rad=0.10, cusp_brake_window_m=0.008, cusp_heading_pending_rad=0.20,
            overshoot_tolerance_m=0.05, stop_speed_mps=0.012, max_cross_track_error_m=0.5,
            max_reverse_speed_mps=c.v_rev))
        rec["legs"] += 1
        # steer standing to the leg's first curvature (the tour driver's departure)
        q0 = truck.motor_for(float(plan.curvatures_inv_m[1] if len(plan.curvatures_inv_m) > 1 else 0.0))
        for _ in range(int(3.0 / DT)):
            tick(0.0, q0)
            if abs(truck.q - q0) < 1e-3:
                break
        leg_end, last_yaw = None, truck.believed[2]
        while leg_end is None and end is None and state["t"] < budget_s:
            cmd = tracker.update(np.array(truck.believed), truck.v, DT)
            if cmd.status in ("arrived", "failed") or (cmd.cusp_pending and abs(truck.v) < 0.012):
                leg_end = cmd.status if not cmd.cusp_pending else "cusp"
                break
            tick(cmd.speed_mps, truck.motor_for(cmd.curvature_inv_m))
            state["turned"] += abs(wrap(truck.believed[2] - last_yaw))
            last_yaw = truck.believed[2]
            if state["since_look"] >= c.look_m or state["turned"] >= math.radians(c.look_deg):
                leg_end = "look"
            elif state["since_accept"] + truck.v ** 2 / (2 * ACCEL) + 0.02 >= LOST_M:
                leg_end = "look"  # D1's loss budget: stand and look before the braking would pass it (Codex A r3 P2)
        while end is None and abs(truck.v) > 1e-3:  # stop, then look
            tick(0.0, truck.q)
        if end is not None:
            break
        rec["looks"] += 1
        state["t"] += LOOK_S
        state["since_look"], state["turned"] = 0.0, 0.0
        # the match's answer is the truth plus its noise, accepted only within the bound of the path since the last
        # accepted look (standing_match.py: the bound is checked on the candidate, Codex A P1-2)
        cand = (truck.x + rng.normal(0, c.noise_m), truck.y + rng.normal(0, c.noise_m),
                wrap(truck.yaw + math.radians(rng.normal(0, c.noise_deg))))
        bm, br = match_bound(state["since_accept"])
        dpos = math.hypot(cand[0] - truck.believed[0], cand[1] - truck.believed[1])
        dyaw = abs(wrap(cand[2] - truck.believed[2]))
        if dpos <= bm and dyaw <= br:
            truck.believed = list(cand)
            rejects_row, state["since_accept"] = 0, 0.0
            if arrived_belief(truck.believed, goal):
                end = "arrived"
        else:
            rec["rejects"] += 1
            rejects_row += 1
            # plan D1: a refused look lets the truck go on on its belief to the next look (a metre on, a new place:
            # the bound grows with the path since the last accepted one); three refused in a row end it, and so does a
            # refusal with too little of the LOST_M budget left to drive on (the leg stands before the budget runs out)
            if rejects_row >= 3 or state["since_accept"] + min(c.look_m, 0.5) > LOST_M:
                end = "lost"
    rec["end"] = end or "time"
    rec["sim_s"] = round(state["t"], 1)
    pos_err = math.hypot(truck.x - goal[0], truck.y - goal[1])
    yaw_err = abs(math.degrees(wrap(truck.yaw - goal[2])))
    rec["success"] = bool(rec["end"] == "arrived" and pos_err <= 0.15 and yaw_err <= 8.0)  # raw, before rounding
    rec["pos_err_m"] = round(pos_err, 3)
    rec["yaw_err_deg"] = round(yaw_err, 2)
    for k in ("max_off_m", "max_heading_err_deg", "planner_k", "driven_m"):
        rec[k] = round(rec[k], 3)
    return rec


ARRIVE_BELIEF_M, ARRIVE_BELIEF_DEG = 0.10, 6.0  # the client stops inside these on its belief, leaving the match's
# own error room inside plan D4's 0.15 m / 8 deg promise (the first run stopped at 0.15 m on belief: 3 truths at
# 0.151-0.160 m, Codex A P1-1)


def arrived_belief(pose, goal) -> bool:
    return (math.hypot(pose[0] - goal[0], pose[1] - goal[1]) <= ARRIVE_BELIEF_M
            and abs(wrap(pose[2] - goal[2])) <= math.radians(ARRIVE_BELIEF_DEG))


def run_case(case: Case, seed: int, link: sl.SteerLink) -> list:
    rng = np.random.default_rng(seed)
    x0, x1, y0, y1 = case.room
    bounds = Bounds(x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5)
    obstacles = walls(case.room, case.boxes)
    sx, sy, syaw = case.start
    jitter = rng.normal(0, 0.05, 2)
    truck = Truck(link, case, sx + jitter[0], sy + jitter[1], syaw + math.radians(rng.normal(0, 2.0)))
    truck.believed = [truck.x + rng.normal(0, case.noise_m), truck.y + rng.normal(0, case.noise_m), truck.yaw]
    out = []
    for g in case.goals:
        r = run_goal(truck, g, obstacles, bounds, rng)
        r.update(case=case.name, seed=seed)
        out.append(r)
        if not r["success"]:  # a goal the truth missed ends the seed (the record's rule)
            break
    return out


# ---------------------------------------------------------------------------------------------- --follow
BEND_INV_M = 0.0203  # what the encoders do not tell: 9.3 deg over 8 m (goto_2355)
MOTOR_RAD_S = math.radians(14.0)  # goto_2355, steering_rad against the applied angle: median 13, p75 18
BREAKAWAY_DEG, STOPS_ROLLING_DEG, STOPS_STANDING_DEG = (1.5, 4.5), 0.7, (1.0, 3.0)  # the same record's errors at rest
JUMP_RAD, JUMP_EVERY_S = math.radians(3.0), 20.0  # -15.9 -> -19.2 deg by itself, the duty unchanged (MCU 6843.05 s)
FIX_EVERY_S, FIX_LATE_S, FIX_GAIN = 1.085, 0.15, 0.5  # the record's period; live_fix.GAIN
FIX_OFF_M, FIX_OFF_DEG = (0.01, 0.03), 0.25
# (gain, deg) of the truth's link against the client's table: none; weaker to the left, as goto_2355 was (its forward arc
# at 0.252 1/m ran 0.40 m wide with the steering at its most); stronger
LINK_ERRORS = ((0.0, 0.0), (-0.10, -0.7), (0.10, 0.7))
STATE_LATE_S, CLIENT_S = 0.04, 0.05
BRIDGE_CAP_MPS = 0.268  # the permit's whole way of goto_2355
CURVATURE_SLEW, ACCEL_MPS2, DECEL_MPS2 = 0.5, 0.8, 1.5  # teleop_drive / teleop_bridge.yaml / obstacle_layer.yaml
MAP_CURVATURE = 1.5152  # the steering map's largest: the teleop curvature ratio's 1
TURN_VIEW = {"yaw_rate_max_rad_s": 0.10848, "lag_mps": 0.064, "kappa_map_inv_m": MAP_CURVATURE}  # goto_2355's
TURNS = {"none": None,  # a goto: its scans are placed at any turn
         "backlash": {**TURN_VIEW, "margin_rad": 0.117 + 0.05},  # goto_2355: the play once more on top of the table
         "table": {**TURN_VIEW, "margin_rad": sl.OFFSET_UNCERTAINTY_RAD + 0.05, "gain": sl.GAIN_UNCERTAINTY}}  # the survey


@dataclass(frozen=True)
class Route:
    """A path to follow: ``segs`` (gear, curvature, metres) from the origin, or ``around`` (goal, boxes): planned by the
    goto's planner between them, the nearest wall measured. ``cells``: (n, 2) wall cells of 5 cm (a real map's)."""

    name: str
    segs: tuple = ()
    around: tuple = ()
    cells: object = None
    start: tuple = (0.0, 0.0, 0.0)
    spot_clear_m: float = 0.0  # planned by turning on the spot (planning/spot_turn.py), this far off the walls


K = 0.252  # the plan's curvature limit on the truck's table
ROUTES = {r.name: r for r in [
    Route("straight_6m", ((1, 0.0, 6.0),)),
    Route("straight_6m_reverse", ((-1, 0.0, 6.0),)),
    Route("arc_left_5m", ((1, K, 5.0),)),
    Route("arc_right_5m", ((1, -K, 5.0),)),
    Route("s_6m", ((1, K, 2.0), (1, -K, 2.0), (1, 0.0, 2.0))),
    Route("corner_wall", around=((4.7, 5.6, math.pi / 2), ((-2.0, 3.05, 1.6, 7.0), (5.6, 6.0, -2.0, 7.0)))),
    Route("corner_tight", around=((3.0, 3.2, math.pi / 2), ((-2.0, 1.95, 0.85, 3.6), (3.65, 4.2, -2.0, 6.0)))),  # gear changes
    Route("gear_change", ((1, K, 2.5), (-1, -K, 2.5))),
    Route("turn_45", around=((2.532, 1.032, 0.787), ())),  # the loaded way of 2026-12-23 19:20
    # the company's aisle at the truck's scale (docs/plans/2026-12-27-scaled-aisle-trailer.md): from along it to before a
    # bay, and from the bay to along it
    *(Route(f"aisle_{w:.2f}_{name}", around=(goal, ((-3.0, 4.0, -w / 2 - 0.3, -w / 2), (-3.0, 4.0, w / 2, w / 2 + 0.3))), start=start, spot_clear_m=0.06)
      for w in (1.98, 2.12, 3.5) for name, start, goal in (("in", (0.0, 0.0, 0.0), (0.4, 0.24 - w / 2, math.pi / 2)),
                                                           ("out", (0.4, 0.24 - w / 2, math.pi / 2), (0.0, 0.0, 0.0)))),
    Route("record_18m", ((-1, K, 3.59), (-1, -K, 5.68), (1, K, 8.81))),  # goto_2355's plan, replanned on its map
]}


def route_path(route: Route, link: sl.SteerLink, ds: float = 0.06) -> tuple:
    """(poses, directions, curvatures) of a route."""
    if route.around:
        from forklift_core.survey.goto import goto_planner

        goal, boxes = route.around
        cfg, _ = goto_planner(link, math.radians(30.0), wheelbase_m=WHEELBASE_M)
        rects = [Rectangle((a + b) / 2, (c + d) / 2, b - a, d - c, 0.0) for a, b, c, d in boxes]
        if route.spot_clear_m:
            from forklift_core.planning import spot_turn

            plan = spot_turn.search(Pose2D(*route.start), Pose2D(*goal), rects, FOOTPRINT, Bounds(-3.0, 9.0, -3.0, 9.0),
                                    replace(cfg, clearance_m=route.spot_clear_m))
        else:
            plan = plan_hybrid_astar(Pose2D(*route.start), Pose2D(*goal), rects, FOOTPRINT, Bounds(-3.0, 9.0, -3.0, 9.0), cfg)
        if not plan.success:
            raise ValueError(f"{route.name}: {plan.status}")
        return np.asarray(plan.poses), np.asarray(plan.directions), np.asarray(plan.curvatures_inv_m)
    poses, ks, dirs = [route.start], [], []
    for gear, k, length in route.segs:
        n = int(round(length / ds))
        for _ in range(n):
            x, y, yaw = poses[-1]
            step = gear * length / n
            poses.append((x + step * math.cos(yaw + step * k / 2), y + step * math.sin(yaw + step * k / 2), yaw + step * k))
            ks.append(k)
            dirs.append(gear)
    return np.array(poses), np.array([dirs[0], *dirs]), np.array([ks[0], *ks])


def wall_gap_m(pose, boxes=(), cells=None) -> float:
    """The nearest wall to the body (negative: touched): axis-aligned ``boxes`` (x0, x1, y0, y1), 5 cm ``cells``."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    f, r, h = FOOTPRINT.front_m, FOOTPRINT.rear_m, FOOTPRINT.half_width_m

    def from_body(px, py):
        lon, lat = (px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c
        dx, dy = np.maximum(lon - f, -r - lon), np.abs(lat) - h
        return np.where((dx < 0) & (dy < 0), np.maximum(dx, dy), np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)))

    out = math.inf
    if cells is not None and len(cells):
        out = float(from_body(cells[:, 0], cells[:, 1]).min()) - 0.025
    lon, lat = np.array([f, f, -r, -r]), np.array([h, -h, -h, h])
    cx, cy = x + lon * c - lat * s, y + lon * s + lat * c
    for x0, x1, y0, y1 in boxes:
        dx, dy = np.maximum(x0 - cx, cx - x1), np.maximum(y0 - cy, cy - y1)
        inside = (dx < 0) & (dy < 0)
        far = np.where(inside, np.maximum(dx, dy), np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)))
        out = min(out, float(far.min()), float(from_body(np.array([x0, x0, x1, x1]), np.array([y0, y1, y0, y1])).min()))
        # crossed without a corner of either inside the other: no axis parts them
        bx, by = np.array([x0, x0, x1, x1]) - x, np.array([y0, y1, y0, y1]) - y
        lon_b, lat_b = bx * c + by * s, -bx * s + by * c
        if cx.min() < x1 and cx.max() > x0 and cy.min() < y1 and cy.max() > y0 and lon_b.min() < f and lon_b.max() > -r \
                and lat_b.min() < h and lat_b.max() > -h:
            out = min(out, -1e-3)
    return out


class StickyMotor:
    """The steering motor: it breaks away ``BREAKAWAY_DEG`` off its command, turns at ``MOTOR_RAD_S`` and stops short."""

    def __init__(self, rng, q: float = 0.0) -> None:
        self.rng, self.q, self.turning = rng, q, False
        self._draw()

    def _draw(self) -> None:
        self.start = math.radians(self.rng.uniform(*BREAKAWAY_DEG))
        self.stop = math.radians(self.rng.uniform(*STOPS_STANDING_DEG))

    def step(self, command: float, rolling: bool, dt: float) -> float:
        off = command - self.q
        if not self.turning and abs(off) > self.start:
            self.turning = True
        if self.turning:
            self.q += math.copysign(min(MOTOR_RAD_S * dt, abs(off)), off)
            if abs(command - self.q) <= (math.radians(STOPS_ROLLING_DEG) if rolling else self.stop):
                self.turning = False
                self._draw()
        return self.q


def follow(route: Route, seed: int, link: sl.SteerLink, *, driver_args: dict, turn: dict | None, cruise_mps: float = 0.2,
           limit_s: float = 600.0) -> dict:
    """One drive along ``route``; ``driver_args``: the tour driver's, ``turn``: the bridge's ``scan_turn`` (None: no cap).
    The truth's link by the seed: LINK_ERRORS."""
    sys.path.insert(0, str(REPO / "tools"))
    from goto_drive import GOAL_TOLERANCE_M, GOTO_CURVATURE_OFF_INV_M, arrival, compose, invert
    from survey_tour import TourDriver

    from forklift_core.plant.real_vehicle import load_real_vehicle
    from forklift_core.survey.goto import GoalPass
    from forklift_core.plant.steer_link import full_curvature
    from forklift_core.survey.link_drive import GOTO_SETTLE_RAD, LinkDrive

    rng = np.random.default_rng(1000 + seed)
    truth_link = perturbed(link, *LINK_ERRORS[seed % 3])
    bend = BEND_INV_M * (1 if seed % 2 else -1)
    poses, dirs, ks = route_path(route, link)
    steering = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml").steering
    drive = LinkDrive(link, steering, settle=GOTO_SETTLE_RAD)
    drive.track_k = full_curvature(link, drive.steer.q_max, drive.steering.wheelbase_m)  # the goto's (goto_planner)
    driver = TourDriver(poses, dirs, ks, forward_mps=0.5, reverse_mps=0.25, kappa=drive.track_k, cruise_mps=cruise_mps,
                        stall_s=30.0, waypoints=None, **{"goal_tolerance_m": GOAL_TOLERANCE_M,
                                                         "steer_tolerance": GOTO_CURVATURE_OFF_INV_M,
                                                         "steer_settle_rad": math.inf, **driver_args})
    driver.start(0.0)
    target = tuple(float(v) for v in poses[-1])
    passing = GoalPass(target, True)
    waits = driver.steer_tolerance, driver.steer_settle_rad
    x = tuple(float(v) for v in poses[0])
    motor = StickyMotor(rng)
    wheel, v, wheels, dt = sl.middle(truth_link, 0.0), 0.0, x, 0.01
    corr = compose(compose(x, (rng.normal(0, 0.01), rng.normal(0, 0.01), math.radians(rng.normal(0, 0.25)))), invert(wheels))
    late, fixes, told = [], [], (0.0, 0.0)  # states and place answers on their way; the last command
    kappa = applied = 0.0
    command = (0.0, 0.0)
    next_fix, next_client, next_jump = FIX_EVERY_S, 0.0, rng.uniform(5.0, JUMP_EVERY_S)
    rec = {"route": route.name, "seed": seed, "waits": 0, "stand_s": 0.0, "slow_s": 0.0, "driven_m": 0.0, "end": None, "flips": 0}
    offs, gap, stood, side, n = [], math.inf, 0.0, 0, 0
    boxes = route.around[1] if route.around else ()
    shifts = []
    while n * dt < limit_s if rec["end"] is None else abs(v) > 0.002:  # judged where it stands, braked
        t = n * dt
        if rec["end"] is not None:
            command = (0.0, command[1])
        elif t >= next_client:
            next_client += CLIENT_S
            while len(late) > 1 and late[1][0] <= t - STATE_LATE_S:
                late.pop(0)
            q, v_seen, w_seen = late[0][1:] if late else (motor.q, v, wheels)
            before = compose(corr, w_seen)
            if fixes and fixes[0][0] <= t:
                corr = fixes.pop(0)[1](corr)
            pose = compose(corr, w_seen)
            if math.isfinite(passing.best_m):  # the correction is no way driven past the goal (goto_drive.drive)
                passing.best_m += math.dist(pose[:2], target[:2]) - math.dist(before[:2], target[:2])
            state = {"state_seq": n, "mode": "TELEOP", "armed": True, "rear_axle_speed_mps": v_seen, "steering_rad": [q, q],
                     "applied": {"speed_mps": applied, "curvature_inv_m": kappa}, "scan_turn": turn,
                     "limits": {"forward_mps": 0.5, "reverse_mps": 0.25, "curvature_inv_m": MAP_CURVATURE},
                     "pose": {"x_m": pose[0], "y_m": pose[1], "yaw_rad": pose[2]}}
            driver.steer_tolerance, driver.steer_settle_rad = (math.inf,) * 2 if drive.as_is else waits
            new, done = driver.step(t, drive.seen(state))
            if done is not None:
                rec["end"] = done
            elif passing.step(pose):
                rec["end"] = "at_goal"
            told = new if new is not None else told
            command = drive.command(state, *(told if rec["end"] is None else (0.0, told[1])), t)
        kappa += max(-CURVATURE_SLEW * dt, min(CURVATURE_SLEW * dt, command[1] * MAP_CURVATURE - kappa))
        want = command[0] * (0.5 if command[0] >= 0 else 0.25)
        want = max(-BRIDGE_CAP_MPS, min(BRIDGE_CAP_MPS, want))
        rate = (DECEL_MPS2 if abs(want) < abs(applied) else ACCEL_MPS2) * dt
        applied += max(-rate, min(rate, want - applied))
        v += max(-0.6 * dt, min(0.6 * dt, applied - v))
        if t >= next_jump and abs(v) > 0.05:
            motor.q += JUMP_RAD * rng.choice((-1.0, 1.0))
            next_jump = t + rng.uniform(0.5, 1.5) * JUMP_EVERY_S
        wheel = truth_link.step(wheel, motor.step(steering.angle(kappa), abs(v) > 0.02, dt))
        k = math.tan(wheel) / WHEELBASE_M
        ds = v * dt
        x = compose(x, (ds, 0.5 * k * ds * ds, k * ds))
        wheels = compose(wheels, (ds, 0.5 * (k + bend) * ds * ds, (k + bend) * ds))
        rec["driven_m"] += abs(ds)
        n += 1
        if n % 2 == 0:
            late.append((n * dt, motor.q, v, wheels))
        if n * dt >= next_fix:
            next_fix += FIX_EVERY_S
            off, way = rng.uniform(*FIX_OFF_M), rng.uniform(-math.pi, math.pi)
            seen = (x[0] + off * math.cos(way), x[1] + off * math.sin(way), x[2] + math.radians(rng.normal(0, FIX_OFF_DEG)))

            def taken(old, seen=seen, at=wheels):
                now = compose(old, at)
                shifts.append(math.hypot(seen[0] - now[0], seen[1] - now[1]))
                half = (now[0] + FIX_GAIN * (seen[0] - now[0]), now[1] + FIX_GAIN * (seen[1] - now[1]),
                        now[2] + FIX_GAIN * wrap(seen[2] - now[2]))
                return compose(half, invert(at))

            fixes.append((n * dt + FIX_LATE_S, taken))
        if abs(v) < 0.02:
            rec["stand_s"] += dt
            stood += dt
        else:
            rec["waits"] += stood >= 0.3
            stood = 0.0
            rec["slow_s"] += dt * (abs(v) < 0.12)
        s = 1 if kappa > 0.1 else -1 if kappa < -0.1 else side
        rec["flips"] += bool(side) and s != side
        side = s
        if n % 5 == 0:
            offs.append(_aside(poses, x))
            if boxes or route.cells is not None:
                gap = min(gap, wall_gap_m(x, boxes, route.cells))
    off, dyaw = math.hypot(x[0] - target[0], x[1] - target[1]), abs(math.degrees(wrap(x[2] - target[2])))
    look = (x[0] + rng.normal(0, 0.01), x[1] + rng.normal(0, 0.01), x[2] + math.radians(rng.normal(0, 0.25)))
    rec.update(end=rec["end"] or "time", total_s=round(n * dt, 1), stand_s=round(rec["stand_s"], 1), slow_s=round(rec["slow_s"], 1),
               aside_p95_m=round(float(np.percentile(offs, 95)), 4), aside_max_m=round(max(offs), 4),
               wall_m=None if math.isinf(gap) else round(gap, 4), end_off_m=round(off, 3), end_off_deg=round(dyaw, 1),
               arrived=rec["end"] is not None and arrival(look, target, True, rec["end"]) is not None,
               shift_p50_m=round(float(np.median(shifts or [0.0])), 4),
               released=sum(e["event"] == "cusp_released" for e in driver.events), driven_m=round(rec["driven_m"], 2))
    return rec


def _aside(poses, x) -> float:
    """The distance to the path's nearest segment."""
    a, d = poses[:-1, :2], np.diff(poses[:, :2], axis=0)
    p = np.asarray(x[:2]) - a
    f = np.clip((p * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
    return float(np.hypot(*(p - f[:, None] * d).T).min())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--case", action="append", choices=sorted(CASES))
    ap.add_argument("--link", type=Path, default=sl.DEFAULT_PATH)
    ap.add_argument("--follow", action="store_true", help="fixed paths with the client's own chain (see above)")
    ap.add_argument("--route", action="append", choices=sorted(ROUTES))
    ap.add_argument("--lookahead", type=float, nargs="+", default=[0.28])
    ap.add_argument("--turn-cap", nargs="+", choices=sorted(TURNS), default=["backlash"])
    ap.add_argument("--cusp-release-s", type=float, nargs="+", default=[3.0])
    ap.add_argument("--cruise-mps", type=float, default=0.2)
    ap.add_argument("--first-seed", type=int, default=0)
    a = ap.parse_args(argv)
    link = sl.load(a.link)
    if a.follow:
        with a.out.open("w") as f:
            for name, ahead, cap, wait, seed in itertools.product(
                    a.route or list(ROUTES), a.lookahead, a.turn_cap, a.cusp_release_s,
                    range(a.first_seed, a.first_seed + a.seeds)):
                r = follow(ROUTES[name], seed, link, turn=TURNS[cap], cruise_mps=a.cruise_mps,
                           driver_args={"lookahead_m": ahead, **({} if wait == 3.0 else {"cusp_release_s": wait})})
                f.write(json.dumps({**r, "lookahead_m": ahead, "turn_cap": cap, "cusp_release_s": wait}) + "\n")
                f.flush()
        return 0
    names = a.case or list(CASES)
    with a.out.open("w") as f:
        for name in names:
            for seed in range(a.seeds):
                for r in run_case(CASES[name], seed, link):
                    f.write(json.dumps(r) + "\n")
                    f.flush()
                    print(f"{name:30s} s{seed} goal{r['goal'][:2]} {r['end']:18s} ok={int(r['success'])} pos {r['pos_err_m']:.3f} m "
                          f"yaw {r['yaw_err_deg']:.1f} deg looks {r['looks']} rej {r['rejects']} plans {r['plans']} "
                          f"off {r['max_off_m']:.2f} m {r['sim_s']} s", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
