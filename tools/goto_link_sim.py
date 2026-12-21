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
in a row end the run (``lost``). The steering command is the tracker's curvature taken to a wheel angle and, with
``--inverse``, through the link's inverse (the branch the wheel must be pushed along); without it the motor is sent the
wheel angle as if the link were rigid. A run ends ``arrived`` when a final accepted look puts the believed pose within
0.15 m (and 8 deg when the goal has a heading); the truth's own error is what is reported. Nothing here is a robot
result: no scans are cast, the match is a bound and a noise, the planner sees exact walls.

    python tools/goto_link_sim.py --out OUT.jsonl [--seeds 3] [--case NAME ...]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field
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
LOOK_S = 1.5  # a standing look: three scans at 10 Hz, the match and the settle before them


@dataclass(frozen=True)
class Case:
    name: str
    odom: str = "wheel"  # sensor | wheel
    inverse: bool = True
    enc_bias: float = 0.0  # 1/m, the encoders' curvature bias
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


WIDE = (-1.5, 7.5, -3.0, 3.0)
NARROW = (-1.0, 5.0, -1.75, 1.75)
CASES = {c.name: c for c in [
    Case("sensor_rigid", odom="sensor", inverse=False),
    Case("wheel_rigid", odom="wheel", inverse=False),
    Case("sensor_inverse", odom="sensor", inverse=True),
    Case("wheel_inverse", odom="wheel", inverse=True),
    Case("wheel_inverse_bias+", enc_bias=0.028),
    Case("wheel_inverse_bias-", enc_bias=-0.028),
    Case("wheel_inverse_q30", q_max_deg=30.0),
    Case("wheel_inverse_narrow", room=NARROW, start=(0.0, -0.6, 0.0), goals=((3.6, 0.6, 0.0), (0.5, 0.0, math.pi))),
    Case("wheel_inverse_narrow_q30", room=NARROW, start=(0.0, -0.6, 0.0), q_max_deg=30.0,
         goals=((3.6, 0.6, 0.0), (0.5, 0.0, math.pi))),
]}


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _inverse(pts: np.ndarray, w: float) -> float:
    """q on a branch (monotone increasing in w) giving wheel w; the end segments' slope beyond."""
    order = pts[:, 1]
    k = int(np.clip(np.searchsorted(order, w) - 1, 0, len(pts) - 2))
    (q0, w0), (q1, w1) = pts[k], pts[k + 1]
    return float(q0 + (q1 - q0) * (w - w0) / (w1 - w0))


@dataclass
class Truck:
    link: sl.SteerLink
    case: Case
    x: float
    y: float
    yaw: float
    q: float = 0.0
    wheel: float = 0.0
    v: float = 0.0
    believed: list = field(default_factory=list)

    def __post_init__(self):
        self.wheel = self.link.branch(1, self.q)
        self.believed = [self.x, self.y, self.yaw]

    def motor_for(self, k: float) -> float:
        """The motor command for a wanted true curvature."""
        w = math.atan(k * WHEELBASE_M)
        q_max = math.radians(self.case.q_max_deg)
        if not self.case.inverse:
            return max(-q_max, min(q_max, w))
        if self.link.branch(0, self.q) <= w <= self.link.branch(1, self.q) and abs(w - self.wheel) < math.radians(0.3):
            return self.q  # already there: hold the motor (inside the band the wheel does not move)
        q = _inverse(self.link.up, w) if w > self.wheel else _inverse(self.link.down, w)
        return max(-q_max, min(q_max, q))

    def step(self, v_cmd: float, q_cmd: float) -> None:
        dq = max(-self.case.q_rate * DT, min(self.case.q_rate * DT, q_cmd - self.q))
        self.q += dq
        self.wheel = self.link.step(self.wheel, self.q)
        dv = max(-ACCEL * DT, min(ACCEL * DT, v_cmd - self.v))
        self.v += dv
        ds = self.v * DT
        k_true = math.tan(self.wheel) / WHEELBASE_M
        self.x += ds * math.cos(self.yaw + k_true * ds / 2)
        self.y += ds * math.sin(self.yaw + k_true * ds / 2)
        self.yaw = wrap(self.yaw + k_true * ds)
        k_odom = math.tan(self.q) / WHEELBASE_M if self.case.odom == "sensor" else k_true + self.case.enc_bias
        b = self.believed
        b[0] += ds * math.cos(b[2] + k_odom * ds / 2)
        b[1] += ds * math.sin(b[2] + k_odom * ds / 2)
        b[2] = wrap(b[2] + k_odom * ds)

    def achievable_k(self) -> float:
        """The smaller of the two sides' true curvature at the command limit (the wheel's worse branch there)."""
        q = math.radians(self.case.q_max_deg)
        if not self.case.inverse:
            return math.tan(q) / WHEELBASE_M  # what the rigid assumption believes
        left = self.link.branch(0, q)
        right = -self.link.branch(1, -q)
        return math.tan(min(left, right)) / WHEELBASE_M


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
    c = truck.case
    kappa = truck.achievable_k()
    planner = PlannerConfig(curvature_limit_inv_m=0.84 * kappa, clearance_m=0.10, max_expansions=20000,
                            primitive_length_m=0.5, obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp")
    checker = make_checker(obstacles, FOOTPRINT, bounds, None)
    rec = {"goal": list(goal), "planner_k": planner.curvature_limit_inv_m, "looks": 0, "rejects": 0, "plans": 0,
           "plan_fail": 0, "legs": 0, "collision": False, "max_off_m": 0.0, "max_heading_err_deg": 0.0}
    t_sim, since_look, rejects_row, turned = 0.0, 0.0, 0, 0.0
    end = None
    while end is None and t_sim < budget_s:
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
            truck.step(0.0, q0)
            t_sim += DT
            if abs(truck.q - q0) < 1e-3:
                break
        leg_end, last_yaw = None, truck.believed[2]
        while leg_end is None and t_sim < budget_s:
            cmd = tracker.update(np.array(truck.believed), truck.v, DT)
            if cmd.status in ("arrived", "failed") or (cmd.cusp_pending and abs(truck.v) < 0.012):
                leg_end = cmd.status if not cmd.cusp_pending else "cusp"
                break
            truck.step(cmd.speed_mps, truck.motor_for(cmd.curvature_inv_m))
            t_sim += DT
            since_look += abs(truck.v) * DT
            turned += abs(wrap(truck.believed[2] - last_yaw))
            last_yaw = truck.believed[2]
            if not checker.free((truck.x, truck.y, truck.yaw), 0.0):
                rec["collision"] = True
                end = "collision"
                break
            err = math.hypot(truck.x - truck.believed[0], truck.y - truck.believed[1])
            rec["max_off_m"] = max(rec["max_off_m"], err)
            rec["max_heading_err_deg"] = max(rec["max_heading_err_deg"],
                                             abs(math.degrees(wrap(truck.yaw - truck.believed[2]))))
            if since_look >= c.look_m or turned >= math.radians(c.look_deg):
                leg_end = "look"
        if end is not None:
            break
        # stop, then look
        while abs(truck.v) > 1e-3:
            truck.step(0.0, truck.q)
            t_sim += DT
        rec["looks"] += 1
        t_sim += LOOK_S
        bm, br = match_bound(since_look)
        dpos = math.hypot(truck.x - truck.believed[0], truck.y - truck.believed[1])
        dyaw = abs(wrap(truck.yaw - truck.believed[2]))
        if dpos <= bm and dyaw <= br:
            truck.believed = [truck.x + rng.normal(0, c.noise_m), truck.y + rng.normal(0, c.noise_m),
                              wrap(truck.yaw + math.radians(rng.normal(0, c.noise_deg)))]
            rejects_row, since_look, turned = 0, 0.0, 0.0
            accepted = True
        else:
            rec["rejects"] += 1
            rejects_row += 1
            accepted = False
            if rejects_row >= 3:
                end = "lost"
                break
        if accepted:
            d = math.hypot(truck.believed[0] - goal[0], truck.believed[1] - goal[1])
            dh = abs(wrap(truck.believed[2] - goal[2]))
            if d <= 0.15 and dh <= math.radians(8.0):
                end = "arrived"
            elif leg_end == "arrived":
                end = None  # arrived on the old belief but not on the new one: plan again from the look
    rec["end"] = end or "time"
    rec["sim_s"] = round(t_sim, 1)
    rec["pos_err_m"] = round(math.hypot(truck.x - goal[0], truck.y - goal[1]), 3)
    rec["yaw_err_deg"] = round(abs(math.degrees(wrap(truck.yaw - goal[2]))), 2)
    for k in ("max_off_m", "max_heading_err_deg", "planner_k"):
        rec[k] = round(rec[k], 3)
    return rec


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
        if r["end"] != "arrived":
            break
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--case", action="append", choices=sorted(CASES))
    ap.add_argument("--link", type=Path, default=sl.DEFAULT_PATH)
    a = ap.parse_args(argv)
    link = sl.load(a.link)
    names = a.case or list(CASES)
    with a.out.open("w") as f:
        for name in names:
            for seed in range(a.seeds):
                for r in run_case(CASES[name], seed, link):
                    f.write(json.dumps(r) + "\n")
                    f.flush()
                    print(f"{name:28s} s{seed} goal{r['goal'][:2]} {r['end']:20s} pos {r['pos_err_m']:.3f} m "
                          f"yaw {r['yaw_err_deg']:.1f} deg looks {r['looks']} rej {r['rejects']} plans {r['plans']} "
                          f"off {r['max_off_m']:.2f} m {r['sim_s']} s", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
