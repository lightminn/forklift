"""The mock truck asked to carry a pallet it is already standing in front of (teleop'd there): its approach to the
pallet's pre pose -- behind it or too close -- starts with a straight reverse leg, never with a forward Hermite that
loops and turns the truck about on the spot; no leg of a mission flips the truck's yaw by more than 90 degrees, and no
tick turns it by much (display mock only; lead 2026-12-12)."""

import itertools
import math

import pytest

from console.mock_vehicle import paths
from console.mock_vehicle.core import MockVehicle
from console.mock_vehicle.world import Pose


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def leg_flips(leg) -> bool:
    return any(abs(wrap(b[2] - a[2])) > math.pi / 2 for a, b in zip(leg.points, leg.points[1:], strict=False))


def submit_and_run(v, clock, pallet_id="P-01", dest="D-A", ticks=120 * 300):
    w = v.connect("a")
    e = w["session_epoch"]
    lid = v.handle("a", {"t": "lease_request", "request_id": "l", "session_epoch": e})["lease_id"]
    r = v.handle("a", {"t": "mission_submit", "request_id": "m", "session_epoch": e, "lease_id": lid,
                       "control_gen": v.control_gen, "pallet_id": pallet_id, "destination_id": dest,
                       "targets_revision": v.targets_revision})
    assert r["t"] == "ack", r
    approach_legs, worst_tick, legs_seen = None, 0.0, []
    prev = v.pose.yaw_rad
    for _ in range(ticks):
        tick = v.make_tick()
        v.handle("a", {"t": "echo", "session_epoch": e, "lease_id": lid,
                       "echo": {"state_seq": tick["state_seq"], "token": tick["token"]}})
        clock.t += 1 / 120
        v.step(1 / 120)
        legs = v.mission.get("legs") or []
        if v.mission.get("phase") == "approach" and approach_legs is None and legs:
            approach_legs = list(legs)
        for leg in legs:
            if all(leg is not s for s in legs_seen):
                legs_seen.append(leg)
        worst_tick = max(worst_tick, abs(wrap(v.pose.yaw_rad - prev)))
        prev = v.pose.yaw_rad
        if v.mission["status"] == "done":
            break
    return approach_legs, worst_tick, legs_seen


@pytest.mark.parametrize("ahead_m", [0.0, 0.3, 0.6])  # past the pre pose, up to the pallet's face
def test_carry_from_in_front_of_the_pallet_backs_off_first_and_never_spins(ahead_m):
    clock = Clock()
    tokens = (f"k{i}" for i in itertools.count())
    v = MockVehicle(clock, lambda: next(tokens))
    p = next(p for p in v.world.pallets if p.pallet_id == "P-01")
    pre = v._pre_pose(p)  # noqa: SLF001
    h = p.pose.yaw_rad
    v.pose = Pose(pre.x_m + ahead_m * math.cos(h), pre.y_m + ahead_m * math.sin(h), h)
    approach, worst_tick, legs = submit_and_run(v, clock)
    assert v.mission["status"] == "done", (v.mission["phase"], v.permit)
    assert approach and approach[0].direction == -1, [leg.direction for leg in approach or []]
    assert not any(leg_flips(leg) for leg in legs)
    assert worst_tick < 0.05, worst_tick  # rad in one 1/120 s tick


def test_a_forward_hermite_to_a_pose_behind_flips_and_the_reach_does_not():
    here, goal = Pose(10.0, 5.2, 0.0), Pose(9.5, 5.2, 0.0)
    assert leg_flips(paths.hermite_leg(here, goal, 1, 0.3))
    legs = paths.reach(here, goal, 1, 0.3)
    assert legs[0].direction == -1 and legs[-1].direction == 1
    assert not any(leg_flips(leg) for leg in legs)
    end = legs[-1].points[-1]
    assert math.hypot(end[0] - goal.x_m, end[1] - goal.y_m) < 1e-9 and end[2] == goal.yaw_rad


def test_the_reach_is_one_plain_leg_when_the_goal_is_well_ahead():
    here, goal = Pose(4.0, 6.0, 0.0), Pose(7.0, 5.5, 0.0)
    legs = paths.reach(here, goal, 1, 0.3)
    assert len(legs) == 1 and legs[0].direction == 1 and not leg_flips(legs[0])


def test_a_reverse_reach_to_a_pose_in_front_goes_forward_first():
    here, goal = Pose(10.0, 5.2, 0.0), Pose(10.4, 5.2, 0.0)  # the reverse goal is ahead
    legs = paths.reach(here, goal, -1, 0.2)
    assert legs[0].direction == 1 and legs[-1].direction == -1
    assert not any(leg_flips(leg) for leg in legs)


def run_from(pallet_id, dest, pose, ticks=120 * 300):
    clock = Clock()
    tokens = (f"k{i}" for i in itertools.count())
    v = MockVehicle(clock, lambda: next(tokens))
    v.pose = pose
    w = v.connect("a")
    e = w["session_epoch"]
    lid = v.handle("a", {"t": "lease_request", "request_id": "l", "session_epoch": e})["lease_id"]
    r = v.handle("a", {"t": "mission_submit", "request_id": "m", "session_epoch": e, "lease_id": lid,
                       "control_gen": v.control_gen, "pallet_id": pallet_id, "destination_id": dest,
                       "targets_revision": v.targets_revision})
    assert r["t"] == "ack", r
    p = next(p for p in v.world.pallets if p.pallet_id == pallet_id)
    lift_yaw_err, prev_p = None, (p.pose.x_m, p.pose.y_m)
    worst_jump = 0.0
    for _ in range(ticks):
        tick = v.make_tick()
        v.handle("a", {"t": "echo", "session_epoch": e, "lease_id": lid,
                       "echo": {"state_seq": tick["state_seq"], "token": tick["token"]}})
        clock.t += 1 / 120
        v.step(1 / 120)
        if v.mission.get("phase") == "lift" and lift_yaw_err is None:
            lift_yaw_err = abs(wrap(v.pose.yaw_rad - p.pose.yaw_rad))
        worst_jump = max(worst_jump, math.hypot(p.pose.x_m - prev_p[0], p.pose.y_m - prev_p[1]))
        prev_p = (p.pose.x_m, p.pose.y_m)
        if v.mission["status"] in ("done", "failed"):
            break
    return v, lift_yaw_err, worst_jump


@pytest.mark.parametrize("pallet_id,dest,pose", [
    ("P-01", "D-A", Pose(10.5, 3.0, math.pi)),  # near P-01's pre pose but facing away: the via route (Codex r1 P2)
    ("P-02", "D-A", Pose(9.0, 1.5, -math.pi / 2)),  # a back-off the box would stop: not taken (Codex r1 P2)
])
def test_starts_codex_found_still_complete(pallet_id, dest, pose):
    v, err, jump = run_from(pallet_id, dest, pose)
    assert v.mission["status"] == "done", (v.mission["phase"], v.mission.get("reason"), v.permit)
    assert err is not None and err < 0.2 and jump < 0.1, (err, jump)


def test_at_the_pre_pose_facing_away_the_truck_never_lifts_crooked_or_moves_the_pallet_through_itself():
    """Codex r1 P2: a fallback that cannot turn the truck must not end the approach facing away -- the mission reaches
    the pallet square, waits on a blocked leg (as any blocked leg of the mock) or fails as no_path; the truck never
    lifts crooked and the pallet never jumps."""
    clock_v = MockVehicle(Clock(), lambda: "t")
    p = next(p for p in clock_v.world.pallets if p.pallet_id == "P-01")
    pre = clock_v._pre_pose(p)  # noqa: SLF001
    v, err, jump = run_from("P-01", "D-A", Pose(pre.x_m, pre.y_m, wrap(p.pose.yaw_rad + math.pi)))
    assert jump < 0.1, jump
    assert err is None or err < 0.2, err
    if v.mission["status"] == "failed":
        assert v.mission["reason"] == "no_path", v.mission
    else:
        assert v.mission["status"] in ("done", "running"), v.mission
