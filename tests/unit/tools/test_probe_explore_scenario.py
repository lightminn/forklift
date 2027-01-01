"""The probe's explore scenario (plan 2026-10-27 A-v6 6.2, PR-2a) against a fake vehicle in a CPU room: the truck
drives the probe's teleop commands as an ideal rear-axle bicycle, standing scans of the room come as scan media with
their own ids and odometry origin, the state carries the odometry rear axle beside a map pose that is far off (the
explorer must read odometry, moved into the site frame by the start's standing pose). The probe explores the room,
returns to the start and ends the session; the truth path never touches a wall."""

import asyncio
import concurrent.futures
import json
import math
import os
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tests" / "unit" / "survey"))

import explore_scenes  # noqa: E402
import live_console_probe as lcp  # noqa: E402
from room_sim import MOUNT, Room, laser_pose  # noqa: E402

from forklift_core.plant import steer_link  # noqa: E402
from forklift_core.plant.real_vehicle import load_real_vehicle  # noqa: E402
from forklift_core.survey import decide_apart  # noqa: E402

ODOM_AT_START = (5.0, -2.0, 0.7)  # the start's odometry pose: the odometry frame is not the site frame
STEERING = load_real_vehicle(ROOT / "config" / "real" / "vehicle.yaml").steering
LOOSE_K = max(abs(k) for k in STEERING.curvatures_inv_m)  # the teleop's limit: the whole steering map
# the bridge's scan_turn on the real configuration (bridge_scan.turn_view)
TURN = {"yaw_rate_max_rad_s": 0.1085, "lag_mps": 0.067, "margin_rad": 0.167, "kappa_map_inv_m": 1.5151}
MAP_OFFSET = (100.0, 100.0)  # the map pose the state carries (truth here, offset): the explorer's by default


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class InlineExecutor(concurrent.futures.ThreadPoolExecutor):
    """Planning runs at once on the caller's thread: the virtual clock does not move with the CPU's speed, so a run is
    the same every time."""

    def submit(self, fn, /, *args, **kwargs):
        f = concurrent.futures.Future()
        f.set_result(fn(*args, **kwargs))
        return f


class Clock:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t


class FakeVehicle:
    mount = (0.22, 0.0, 0.0)  # the Isaac runner's LiDAR, which its state does not say (the probe's own default)

    def __init__(self, room, clock, scan_moving=False, scan_delay_s=0.0, scans_stop_on_move=False,
                 blank_on_move=False, valid_every=1, stamps=True, odom_yaw_bias_per_m=0.0,
                 map_jumps=(), scan_id_mod=None):
        """``scan_moving``: scans while driving too (each placed at its acquisition pose); ``scan_delay_s``: each scan
        arrives this long after it was taken; ``scans_stop_on_move``: no scan once the truck has moved;
        ``blank_on_move``: scans keep coming once it has moved, every beam NaN; ``valid_every``: only every n-th scan
        has beams (the rest NaN); ``stamps``: False sends neither the state's nor the scans' sim stamps."""
        self.valid_every, self.stamps = valid_every, stamps
        self.scan_id_mod = scan_id_mod  # the scans' numbers come back every this many (the Isaac runner's, PR-4c)
        # the odometry integrates its own heading, biased per metre driven (it drifts away from the truth)
        self.odom_bias, self.odom_rel = odom_yaw_bias_per_m, (0.0, 0.0, 0.0)
        # SLAM corrections: (when, dx, dy) steps of the map pose -- ("moving", n, dx, dy): at the n-th time the truck is
        # moving, ("time", t, dx, dy): at sim time t
        self.map_jumps, self.map_shift, self._moving_ticks = list(map_jumps), (0.0, 0.0), 0
        self.room, self.clock, self.blank_on_move = room, clock, blank_on_move
        self.scan_moving, self.scan_delay_s, self.scans_stop_on_move = scan_moving, scan_delay_s, scans_stop_on_move
        self.in_flight, self.commands, self.moving_ids = [], [], set()
        self.true = (0.0, 0.0, 0.0)  # the site frame is the world frame here (the start at its origin)
        self.v = self.k = 0.0
        self.k_odom = 0.0  # what the odometry turns on (a loose truck's is not the wheels')
        self.mode, self.armed, self.arm_gen = "PAUSED", False, 0
        self.command = (0.0, 0.0)
        self.report, self.closed_code, self.lease_id, self.epoch = {}, None, None, 1
        self.state, self.seq, self.scan_id, self.scans = None, 0, 0, None
        self.next_state = self.next_scan = 0.0
        self.path, self._cache = [self.true], {}
        self._publish()

    def _odom(self, pose):
        # the odometry's error now (odometry pose relative to the truth) applied to ``pose``
        err = compose(self.odom_rel, inverse(self.true))
        return compose(ODOM_AT_START, compose(err, pose))

    def _publish(self):
        self.seq += 1
        x, y, yaw = self.true
        x, y = x + self.map_shift[0], y + self.map_shift[1]
        o = self._odom(self.true)
        self.state = {"state_seq": self.seq, "mode": self.mode, "armed": self.armed, "arm_gen": self.arm_gen,
                      "rear_axle_speed_mps": self.v, "applied": {"speed_mps": self.v, "curvature_inv_m": self.k},
                      "steering_rad": [math.atan(self.k * 0.66)] * 2, "stopped_confirmed": abs(self.v) < 0.01,
                      "feedback_ok": True, "stop_latch": None, "pacing": {"target_factor": 1.0, "ok": True},
                      "limits": {"forward_mps": 0.5, "reverse_mps": 0.25, "curvature_inv_m": 0.36,
                                 "planner_curvature_inv_m": 0.29},
                      "pose": {"frame": "map", "x_m": x + MAP_OFFSET[0], "y_m": y + MAP_OFFSET[1], "yaw_rad": yaw,
                               "odom": {"x_m": o[0], "y_m": o[1], "yaw_rad": o[2],
                                        **({"stamp_s": self.clock.t} if self.stamps else {})}}}

    def _scan(self):
        self.scan_id += 1
        if abs(self.v) >= 0.01:
            # taken while moving: a phantom ring 0.5 m round the LiDAR (cheap, and walls in the map if it were used)
            r, a0, da = np.full(400, 0.5), -math.pi, 2 * math.pi / 400
            self.moving_ids.add(self.scan_id)
        elif (self.blank_on_move and len(self.path) > 1) or self.scan_id % self.valid_every:
            r, a0, da = np.full(400, np.nan), -math.pi, 2 * math.pi / 400
        else:
            key = tuple(round(v, 6) for v in self.true)
            if key not in self._cache:
                self._cache = {key: self.room.scan(self.true, mount=self.mount)}
            _, r, a0, da = self._cache[key]
        lidar = self._odom(laser_pose(self.true, self.mount))
        sid = self.scan_id if self.scan_id_mod is None else self.scan_id % self.scan_id_mod
        head = {"t": "scan", "scan_id": sid, "angle_min_rad": a0, "angle_increment_rad": da,
                "stamp_s": self.clock.t, "odom_pose": {"x_m": lidar[0], "y_m": lidar[1], "yaw_rad": lidar[2]}}
        if not self.stamps:
            del head["stamp_s"]
        body = struct.pack(f"<{r.size}f", *[float(v) for v in r])
        self.in_flight.append((self.clock.t + self.scan_delay_s, head, body))

    def _steer(self, h, tk):
        self.k += max(-0.5 * h, min(0.5 * h, tk - self.k))
        self.k_odom = self.k

    def advance(self, dt):
        n = max(1, int(round(dt * 60)))
        h = dt / n
        for _ in range(n):
            cap = 0.5 if self.command[0] >= 0 else 0.25
            tv, tk = self.command[0] * cap, self.command[1] * 0.36
            if not (self.armed and self.mode == "TELEOP"):
                tv, tk = 0.0, self.k
            self._steer(h, tk)
            self.v += max(-0.8 * h, min(0.8 * h, tv - self.v))
            x, y, yaw = self.true
            self.true = (x + self.v * math.cos(yaw) * h, y + self.v * math.sin(yaw) * h, yaw + self.v * self.k * h)
            ox, oy, oyaw = self.odom_rel
            self.odom_rel = (ox + self.v * math.cos(oyaw) * h, oy + self.v * math.sin(oyaw) * h,
                             oyaw + (self.v * self.k_odom + self.odom_bias * abs(self.v)) * h)
            if abs(self.v) > 1e-6:
                self.path.append(self.true)
            self.clock.t += h
            if self.clock.t >= self.next_state:
                moving = abs(self.v) >= 0.05
                self._moving_ticks += moving
                for jump in list(self.map_jumps):
                    kind, n, dx, dy = jump
                    if (kind == "moving" and self._moving_ticks == n) or (kind == "time" and self.clock.t >= n):
                        self.map_shift = (self.map_shift[0] + dx, self.map_shift[1] + dy)
                        self.map_jumps.remove(jump)
                self._publish()
                self.next_state += 0.1
            if (self.scans is not None and (self.scan_moving or abs(self.v) < 0.01) and self.clock.t >= self.next_scan
                    and not (self.scans_stop_on_move and len(self.path) > 1)):
                self._scan()
                self.next_scan = self.clock.t + 0.25  # the Isaac scan period at factor 0.4 (12 steps)
            while self.in_flight and self.in_flight[0][0] <= self.clock.t:
                self.scans.append(self.in_flight.pop(0))

    # --- the probe's interface ---
    async def open(self):
        pass

    async def open_media(self):
        pass

    async def until(self, pred, timeout, hz=20, label=""):
        for _ in range(int(timeout * 20)):
            if pred(self.state):
                return True
            self.advance(0.05)
            await asyncio.sleep(0)
        return False

    async def request(self, kind, timeout=5.0, **fields):
        if kind == "lease_request":
            self.lease_id = "L"
            return {"t": "ack", "lease_id": "L"}
        if kind == "mode_request":
            self.mode = fields["to"]
            self.armed = False
            return {"t": "ack"}
        if kind == "arm":
            self.armed, self.arm_gen = True, self.arm_gen + 1
            return {"t": "ack", "arm_gen": self.arm_gen}
        return {"t": "ack"}

    async def request_until_standing(self, kind, tries=20, **fields):
        self.closed_code = 1000
        return {"t": "ack"}

    async def teleop(self, speed, curvature, deadman=True, mode="direct", lift_dir=0):
        self.command = (float(speed), float(curvature)) if deadman else (0.0, 0.0)
        self.commands.append((len(self.path), self.command))

    def event(self, kind, **fields):
        self.report.setdefault("events", []).append({"event": kind, **fields})

    def standing(self, s):
        return abs(s.get("rear_axle_speed_mps") or 0.0) < 0.01


class InlineApart:
    """The decision at once in this process (the clock here is a synthetic one); ``lost``: its process has died."""
    process = SimpleNamespace(is_alive=lambda: True)
    lost = False

    def decide(self, ex, *args):
        if self.lost:
            raise decide_apart.Lost("the deciding process ended")
        return ex.decide(*args)

    def close(self):
        pass


@pytest.fixture(autouse=True)
def _decide_here(monkeypatch):
    monkeypatch.setattr(decide_apart, "DecideApart", InlineApart)


def _explore(monkeypatch, scene, explore_pose="map", curvature=None, look_every_m=1.0, **fake):
    room = Room(*explore_scenes.ROOM_SITE, boxes=explore_scenes.BLOCKS_SITE[scene])
    clock = Clock()
    v = FakeVehicle(room, clock, **fake)
    monkeypatch.setattr(lcp, "time", SimpleNamespace(monotonic=clock.monotonic))
    orig = asyncio.sleep

    async def sleep(s):
        v.advance(s)
        await orig(0)

    async def run():
        asyncio.get_running_loop().set_default_executor(InlineExecutor())
        await lcp.explore_scenario(v, args)

    monkeypatch.setattr(lcp.asyncio, "sleep", sleep)
    args = SimpleNamespace(explore_zone=explore_scenes.ZONE_SITE, explore_footprint=(1.29, 0.17, 0.36),
                           explore_clearance_m=0.10, explore_time_s=1e6, explore_path_m=150.0, tour_cruise_mps=0.30,
                           tour_stall_s=60.0, tour_pacing_wait_s=900.0, end_session=True, explore_pose=explore_pose,
                           explore_curvature_inv_m=curvature, explore_plan_deadline_s=5.0, explore_worth=0.0,
                           explore_look_every_m=look_every_m,
                           explore_return_look_every_m=3.0)
    try:
        asyncio.run(run())
    finally:
        monkeypatch.setattr(lcp.asyncio, "sleep", orig)
    return room, v


@pytest.mark.parametrize("scene", sorted(explore_scenes.BLOCKS_SITE))
def test_explore_scenario_maps_the_room_and_returns(monkeypatch, scene):
    room, v = _explore(monkeypatch, scene)
    rep = v.report["explore"]
    assert rep["end"] == "complete", (rep["end"], rep.get("events", [])[-4:])
    assert rep["start_t"]["frame"] == "map" and np.allclose(rep["start_t"]["pose"], (*MAP_OFFSET, 0.0), atol=1e-6)
    assert rep["planner_curvature_inv_m"] == 0.29  # the runner's, from the state's limits (the tracker keeps 0.36)
    explored = [leg for leg in rep["legs"] if leg["kind"] == "goto" and leg["outcome"] == "arrived"]
    assert len(explored) >= 1 and rep["legs"][-1] == {**rep["legs"][-1], "kind": "return", "end": "arrived"}
    assert all(len(look["scans"]) == 3 for look in rep["looks"])  # three distinct standing scans per stop
    assert not room.overlaps(v.path)
    zx0, zx1, zy0, zy1 = explore_scenes.ZONE_SITE  # the truth footprint stays in the zone (walls are 0.5 m beyond)
    for x, y, yaw in v.path[::5] + [v.path[-1]]:
        c, s_ = math.cos(yaw), math.sin(yaw)
        for lx, ly in ((1.29, 0.36), (1.29, -0.36), (-0.17, 0.36), (-0.17, -0.36)):
            px, py = x + c * lx - s_ * ly, y + s_ * lx + c * ly
            assert zx0 - 0.02 <= px <= zx1 + 0.02 and zy0 - 0.02 <= py <= zy1 + 0.02, (px, py)
    x, y, yaw = v.true
    assert math.hypot(x, y) <= 0.4 and abs(math.remainder(yaw, 2 * math.pi)) <= 0.25
    assert v.report["session_end"]["t"] == "ack" and v.closed_code == 1000


def test_a_lost_deciding_process_is_warned_about_and_the_survey_goes_on(monkeypatch, capsys):
    monkeypatch.setattr(InlineApart, "lost", True)
    _room, v = _explore(monkeypatch, "explore_wall")
    rep = v.report["explore"]
    assert rep["end"] == "complete" and "decide_process_lost" in {w["warning"] for w in rep["warnings"]}
    assert "may lose the lease" in capsys.readouterr().err


def test_scans_taken_moving_or_arriving_late_are_not_mapped(monkeypatch):
    # every scan, moving ones too, arrives 0.6 s late: only those taken at the standing pose feed the map, once each
    room, v = _explore(monkeypatch, "explore_wall", scan_moving=True, scan_delay_s=0.6)
    rep = v.report["explore"]
    assert rep["end"] == "complete", (rep["end"], rep.get("events", [])[-4:])
    ids = [s["scan_id"] for look in rep["looks"] for s in look["scans"]]
    assert len(ids) == len(set(ids)) and v.moving_ids and not v.moving_ids & set(ids)
    assert not room.overlaps(v.path)


def test_no_new_scans_no_drive(monkeypatch):
    # the scans stop once the truck has moved: one leg on the first look's map, then no new leg -- zero until the
    # probe ends the survey no_scans
    room, v = _explore(monkeypatch, "explore_wall", scans_stop_on_move=True)
    rep = v.report["explore"]
    assert rep["end"] == "no_scans" and len(rep["legs"]) == 1
    moved_until = len(v.path)
    last_moving = max(i for i, (n, cmd) in enumerate(v.commands) if cmd != (0.0, 0.0))
    assert all(cmd == (0.0, 0.0) for _, cmd in v.commands[last_moving + 1:])
    assert all(n <= moved_until for n, _ in v.commands)


def test_frames_without_usable_beams_do_not_drive(monkeypatch):
    # once the truck has moved, every scan's beams are NaN: no usable scan, no second leg -- zero until no_scans
    room, v = _explore(monkeypatch, "explore_wall", blank_on_move=True)
    rep = v.report["explore"]
    assert rep["end"] == "no_scans" and len(rep["legs"]) == 1
    last_moving = max(i for i, (n, cmd) in enumerate(v.commands) if cmd != (0.0, 0.0))
    assert all(cmd == (0.0, 0.0) for _, cmd in v.commands[last_moving + 1:])


def test_sparse_usable_scans_still_count(monkeypatch):
    # one scan in five has beams: the look skips the empty ones and still takes the usable ones (it is not ended by
    # three frames that could not count)
    room, v = _explore(monkeypatch, "explore_wall", valid_every=5)
    rep = v.report["explore"]
    assert rep["end"] == "complete", (rep["end"], rep.get("events", [])[-4:])
    assert not room.overlaps(v.path)


def test_no_sim_stamps_no_map_no_drive(monkeypatch):
    # without the sim stamps no scan can be placed after the stand began: nothing is mapped, nothing moves
    room, v = _explore(monkeypatch, "explore_wall", stamps=False)
    assert v.report["explore"]["end"] == "no_scans"
    assert all(cmd == (0.0, 0.0) for _, cmd in v.commands) and v.path == [(0.0, 0.0, 0.0)]


def _footprint_out_m(path):
    zx0, zx1, zy0, zy1 = explore_scenes.ZONE_SITE
    worst = 0.0
    for x, y, yaw in path:
        c, s_ = math.cos(yaw), math.sin(yaw)
        for lx, ly in ((1.29, 0.36), (1.29, -0.36), (-0.17, 0.36), (-0.17, -0.36)):
            px, py = x + c * lx - s_ * ly, y + s_ * lx + c * ly
            worst = max(worst, zx0 - px, px - zx1, zy0 - py, py - zy1)
    return worst


def test_the_map_pose_keeps_the_truck_in_the_zone_when_the_odometry_drifts(monkeypatch):
    # PR-2b Isaac verdict (explore_crate): the odometry 0.6 m off after 23 m, the truth footprint 0.25 m past the zone.
    # The explorer works in the map pose: with the odometry's heading drifting 2 degrees a metre it still stays in the
    # zone and gets home
    room, v = _explore(monkeypatch, "explore_crate", odom_yaw_bias_per_m=math.radians(2.0))
    rep = v.report["explore"]
    assert rep["end"] == "complete", (rep["end"], rep.get("events", [])[-4:])
    assert _footprint_out_m(v.path) <= 0.02 and not room.overlaps(v.path)
    x, y, _ = v.true
    assert math.hypot(x, y) <= 0.4


def test_the_odometry_pose_remains_selectable(monkeypatch):
    room, v = _explore(monkeypatch, "explore_wall", explore_pose="odom")
    rep = v.report["explore"]
    assert rep["start_t"]["frame"] == "odom" and np.allclose(rep["start_t"]["pose"], ODOM_AT_START, atol=1e-6)
    assert rep["end"] == "complete"


def test_a_correction_mid_leg_ends_the_leg_and_the_truck_looks_again(monkeypatch):
    # Codex PR-2b round 3 P2-1: the leg drives on the odometry under the correction it took; a 0.2 m SLAM jump
    # mid-leg ends it (interrupted, no cluster failure) before the tracker sees it. (The map then holds the earlier
    # scans 0.2 m off -- a jump that size is a loop closure; getting home after it is not this test's question.)
    room, v = _explore(monkeypatch, "explore_crate", map_jumps=[("moving", 30, 0.0, 0.2)])
    rep = v.report["explore"]
    assert any(leg["end"] == "correction" and leg["outcome"] == "interrupted" for leg in rep["legs"]), rep["legs"]
    assert not room.overlaps(v.path)


def test_a_small_correction_mid_leg_is_taken(monkeypatch):
    # a 0.05 m step (the drift corrections' size in Isaac, under the leg's 0.15 m): the leg takes it and goes on
    room, v = _explore(monkeypatch, "explore_crate", map_jumps=[("moving", 30, 0.0, 0.05)])
    rep = v.report["explore"]
    # (a step sends the run down another path; complete or partial, it gets home)
    assert not any(leg["end"] == "correction" for leg in rep["legs"]) and rep["end"] in ("complete", "partial")
    assert rep["legs"][-1]["kind"] == "return" and rep["legs"][-1]["end"] == "arrived" and not room.overlaps(v.path)


def test_a_correction_during_a_look_retakes_it(monkeypatch):
    # Codex PR-2b round 3 P2-2: the pose moved 3 cm while the truck stood -- those scans are not mapped, the look is
    # taken again under the new correction
    # the run is deterministic: a first run without the correction gives when the arrival's look ends, the second
    # run moves the map pose 0.3 s before that (after the look has confirmed the stand, before it maps its scans)
    _, plain = _explore(monkeypatch, "explore_wall")
    look_end = plain.report["explore"]["looks"][1]["wall"]
    room, v = _explore(monkeypatch, "explore_wall", map_jumps=[("time", look_end - 0.3, 0.03, 0.0)])
    rep = v.report["explore"]
    assert rep.get("look_corrections", 0) >= 1 and rep["end"] == "complete"


def test_the_operator_may_set_the_planning_curvature(monkeypatch):
    room, v = _explore(monkeypatch, "explore_wall", curvature=0.36)
    assert v.report["explore"]["planner_curvature_inv_m"] == 0.36 and v.report["explore"]["end"] == "complete"


class HandoffVehicle(FakeVehicle):
    """The real truck's survey (PR-4b): a console with a survey card and a lease. The page holds the lease until the
    operator's [자동 탐사]; ``script`` steps the survey by sim time -- (t, "start") the operator's [조사 시작],
    (t, "m3", x, y, yaw) the operator's drive to M3 (the truck put there, odometry following the truth), (t, "marks")
    every mark in, (t, "release") the page gives up the lease with [자동 탐사] (the arbiter's handoff "explore"),
    (t, "drop") the lease freed otherwise (a plain release, a dropped page), (t, "restart") the odometry's history
    begins again, (t, "lose", s) no odometry pose for s seconds (the bridge's history cleared), (t, "stop") the STOP
    (the mode locked, the explorer's lease or its handover gone; "moving" after it: once the truck drives), (t, "rearm")
    the operator's after one, the truck his again, (t, "expire") the explorer's lease run out, (t, "taken") the page's since, (t, "close") the connection gone.
    The state's pose is
    the odometry's (no map pose in a real survey) with its restart count and the path it drove; the survey gives the
    site record's zone; the LiDAR mount comes from the bridge."""

    mount = MOUNT  # the real truck's, said in the state

    def __init__(self, room, clock, script, survey_state="ready", zone=explore_scenes.ZONE_SITE, driven_scale=1.0,
                 self_mask=None, **kw):
        self.self_mask = self_mask  # ``self_mask``: [(lo, hi)] rad the bridge reports, and a phantom return in them
        self.survey = {"state": survey_state, "explore": True, "mark_ids": ["M1", "M2", "M3"], "marked": []}
        if zone is not None:
            self.survey["zone"] = [float(v) for v in zone]
        self.holder, self.handoff, self.restarts, self.script, self.released = "page", None, 0, list(script), []
        self.client_id = "explorer"
        self.asked = []  # what each lease request carried
        self.said = []  # what each lease release said of the position
        self.lease_requests, self.timed, self.lost_until = [], [], -1.0
        self.driven, self._last_odom, self.driven_scale = 0.0, None, float(driven_scale)
        super().__init__(room, clock, **kw)

    def _publish(self):
        super()._publish()
        o = self.state["pose"]["odom"]
        if self._last_odom is not None:
            # ``driven_scale``: the odometry's own path counting more than the plan (wheel slip, a weaving track)
            self.driven += self.driven_scale * math.hypot(o["x_m"] - self._last_odom[0], o["y_m"] - self._last_odom[1])
        self._last_odom = (o["x_m"], o["y_m"])
        self.state["pose"] = None if self.clock.t < self.lost_until else {
            "frame": "odom", "x_m": o["x_m"], "y_m": o["y_m"], "yaw_rad": o["yaw_rad"],
            "odom": {**o, "restarts": self.restarts, "driven_m": self.driven}}
        self.state["survey"] = dict(self.survey, marked=list(self.survey["marked"]))
        self.state["lease"] = {"holder": self.holder, "handoff": self.handoff}
        self.state["lidar_mount"] = {"x_m": self.mount[0], "y_m": self.mount[1], "yaw_rad": self.mount[2]}
        if self.self_mask is not None:
            self.state["lidar_mount"]["self_mask_rad"] = [list(m) for m in self.self_mask]

    def _scan(self):
        super()._scan()
        if self.self_mask is not None and self.in_flight:
            # the truck's own part seen 1.2 m out in the masked sector (outside the footprint's box), fixed in the scan
            t_, head, body = self.in_flight[-1]
            r = np.frombuffer(body, dtype="<f4").astype(float)
            a = head["angle_min_rad"] + head["angle_increment_rad"] * np.arange(r.size)
            for lo, hi in self.self_mask:
                r[(a >= lo) & (a <= hi)] = 1.2
            self.in_flight[-1] = (t_, head, struct.pack(f"<{r.size}f", *[float(v) for v in r]))

    def advance(self, dt):
        for step in list(self.script):
            if self.clock.t >= step[0] and (step[-1] != "moving" or abs(self.v) > 0.1):
                self.script.remove(step)
                kind = step[1]
                if kind == "start":
                    self.survey["state"] = "started"
                elif kind == "m3":
                    # the operator's drive to M3; an odometry that came there wrong when the step says so (x, y, yaw)
                    self.true = tuple(step[2:5])
                    self.odom_rel = tuple(step[5:8]) if len(step) > 5 else self.true
                    self.path.append(self.true)
                elif kind == "marks":
                    self.survey["marked"] = list(self.survey["mark_ids"])
                elif kind == "release":
                    self.holder, self.handoff = None, "explore"
                elif kind == "drop":
                    self.holder, self.handoff = None, None
                elif kind == "restart":
                    self.restarts += 1
                elif kind == "lose":
                    self.lost_until = self.clock.t + step[2]
                    self.restarts += 1  # as the bridge: every break of its history counts (bridge_scan.py)
                elif kind == "stop":
                    self.stop()
                elif kind == "rearm":
                    self.holder, self.mode = "page", "PAUSED"
                elif kind == "expire":  # the bridge offers it to the explorer again (_explore_step)
                    self.holder, self.handoff, self.mode, self.armed = None, "explore", "PAUSED", False
                elif kind == "taken":  # run out, and the page took the truck
                    self.holder, self.handoff, self.mode, self.armed = "page", None, "PAUSED", False
                elif kind == "moved":  # driven by hand where the page has it: (x, y, yaw), the odometry with it
                    self.driven += math.dist(self.true[:2], step[2:4])
                    self.true = self.odom_rel = tuple(step[2:5])
                    self.path.append(self.true)
                elif kind == "end":
                    self.survey["state"] = "ended"
                elif kind == "close":
                    self.closed_code = 1006
        super().advance(dt)

    def stop(self):
        self.mode, self.armed, self.stopped_at = "STOPPED", False, self.clock.t
        self.holder, self.handoff = None if self.holder == "explorer" else self.holder, None  # the arbiter's (stop)

    async def teleop(self, speed, curvature, deadman=True, mode="direct", lift_dir=0):
        self.timed.append((self.clock.t, float(speed), float(curvature)))
        await super().teleop(speed, curvature, deadman, mode, lift_dir)

    async def request(self, kind, timeout=5.0, **fields):
        if kind == "lease_request":
            self.lease_requests.append(self.clock.t)
            self.asked.append(fields)
            if self.holder is not None:
                return {"t": "reject", "reason": "lease_held"}
            if fields.get("handoff") == "explore" and self.handoff != "explore":
                return {"t": "reject", "reason": "no_handoff"}  # the arbiter's check at the grant
            self.holder, self.handoff, self.lease_id = "explorer", None, "L"
            return {"t": "ack", "lease_id": "L"}
        if kind == "lease_release":
            self.released.append(self.clock.t)  # its end: its own lease, or one a STOP or the clock already took
        if self.holder != "explorer":
            return {"t": "reject", "reason": "no_lease"}  # the arbiter's first question to every leased request
        if kind == "lease_release":
            self.said.append(fields.get("explore_end"))
            self.holder = None
            return {"t": "ack"}
        return await super().request(kind, timeout, **fields)


HANDOFF_ROOM = ((5.6, 6.0, 1.0, 3.0), (1.5, 2.5, -3.0, -1.9))


class LooseVehicle(HandoffVehicle):
    """The truck of 2026-12-22 (plan 2026-12-22-explore-steer-link): the wheels follow the motor through the steering
    table's play, each branch off by ``err_deg`` (up, down: what a repeat scatters); the motor stops ``short_deg`` (left,
    right) before its command standing, a third of it rolling; the state says the motor's angle. ``table``: the bridge reads
    the table -- its odometry turns on the table's wheel and the state names it -- else on the motor's angle."""

    RATE, END, ROLL = 0.5, math.radians(30.3), 1.0 / 3.0

    def __init__(self, *a, table=True, err_deg=(0.0, 0.0), short_deg=(3.0, 3.0), **kw):
        link = steer_link.load(use="loose")
        self.link, self.table, self.short = link, table, tuple(math.radians(s) for s in short_deg)
        self.err, self.q = tuple(math.radians(e) for e in err_deg), 0.0
        self.q_cmd = self.kappa = self.drift = 0.0
        self.wheel = steer_link.middle(link, 0.0)
        self.seen = steer_link.ClientSteer(link, wheelbase_m=STEERING.wheelbase_m, q_max_rad=self.END)
        super().__init__(*a, **kw)
        self.survey.update({"steer_table": link.label} if table else {})

    def _steer(self, h, tk):
        want = self.q_cmd
        if self.armed and self.mode == "TELEOP":  # the core's 0.5 1/m a second, then the bridge's 1 rad/s
            k = max(-LOOSE_K, min(LOOSE_K, self.command[1] * LOOSE_K))
            self.kappa += max(-0.5 * h, min(0.5 * h, k - self.kappa))
            want = max(-self.END, min(self.END, STEERING.angle(self.kappa)))
        self.q_cmd += max(-1.0 * h, min(1.0 * h, want - self.q_cmd))  # the bridge's slew
        off = self.q_cmd - self.q
        hold = self.short[0 if off > 0 else 1] * (self.ROLL if abs(self.v) > 0.02 else 1.0)
        if abs(off) > hold:
            self.q += math.copysign(min(self.RATE * h, abs(off) - hold), off)
        lo, hi = (self.link.branch(b, self.q) + self.err[b] for b in (0, 1))
        self.wheel = min(max(self.wheel, min(lo, hi)), max(lo, hi))
        self.k = math.tan(self.wheel) / STEERING.wheelbase_m
        self.seen.observe(self.q)
        self.k_odom = self.seen.curvature() if self.table else STEERING.curvature(self.q)
        self.drift += abs(self.v * (self.k_odom - self.k)) * h  # rad the odometry turned beside the truck, summed

    def _publish(self):
        super()._publish()
        self.state["steering_rad"] = [self.q] * 2
        self.state["applied"]["curvature_inv_m"] = STEERING.curvature(self.q_cmd)  # what it commands, not the motor
        self.state["limits"].update(curvature_inv_m=LOOSE_K, planner_curvature_inv_m=0.3616)
        if self.table:
            self.state["scan_turn"] = dict(TURN)


def _handoff(monkeypatch, script, survey_state="ready", zone=explore_scenes.ZONE_SITE, path_m=30.0, driven_scale=1.0,
             time_s=1e6, explore_pose=None, handoff=True, boxes=HANDOFF_ROOM, vehicle=HandoffVehicle,
             status_fd=None, reach_m=None, worth=0.0, **kw):
    room = Room(*explore_scenes.ROOM_SITE, boxes=boxes)
    clock = Clock()
    v = vehicle(room, clock, script, survey_state=survey_state, zone=zone, driven_scale=driven_scale, **kw)
    monkeypatch.setattr(lcp, "time", SimpleNamespace(monotonic=clock.monotonic))
    orig = asyncio.sleep

    async def sleep(s):
        v.advance(s)
        await orig(0)

    async def run():
        asyncio.get_running_loop().set_default_executor(InlineExecutor())
        await lcp.explore_scenario(v, args)

    monkeypatch.setattr(lcp.asyncio, "sleep", sleep)
    args = SimpleNamespace(explore_zone=explore_scenes.ZONE_SITE, explore_footprint=(1.29, 0.17, 0.36),
                           explore_clearance_m=0.10, explore_time_s=time_s, explore_path_m=path_m, tour_cruise_mps=0.30,
                           tour_stall_s=60.0, tour_pacing_wait_s=900.0, end_session=False, explore_pose=explore_pose,
                           explore_curvature_inv_m=None, explore_plan_deadline_s=5.0, explore_handoff=handoff,
                           explore_handoff_wait_s=600.0, explore_inset_per_m=0.05, explore_inset_max_m=0.6,
                           explore_look_every_m=1.0,
                           explore_return_look_every_m=3.0, status_fd=status_fd, explore_reach_m=reach_m, explore_worth=worth)
    try:
        asyncio.run(run())
    finally:
        monkeypatch.setattr(lcp.asyncio, "sleep", orig)
    return room, v


def test_the_real_handover_starts_at_m3_after_the_page_gives_up_the_lease_and_returns_to_the_start_t(monkeypatch):
    """Plan 6.3 on the real truck (PR-4b): attached before [조사 시작], the start T fixed from the odometry after it, no
    lease asked before every mark is in and the page gave the lease up; then from M3 it explores, comes back to the
    start T and gives the lease back."""
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    room, v = _handoff(monkeypatch, script, explore_pose="odom")
    rep = v.report["explore"]
    assert rep["handoff"] and rep["pose_frame"] == "odom"
    assert rep["start_t"]["frame"] == "odom" and np.allclose(rep["start_t"]["pose"], ODOM_AT_START, atol=1e-6)
    assert rep["start_t"]["restarts"] == 0
    assert np.allclose(rep["handover_site"], (4.0, 0.0, 0.0), atol=1e-6)
    assert rep["lidar_mount"] == list(MOUNT)
    assert v.lease_requests and min(v.lease_requests) >= 10.0  # nothing asked while the page held it
    assert not [c for c in v.timed if c[0] < min(v.lease_requests)]  # no command at all while the page held it
    assert rep["end"] in ("complete", "partial"), (rep["end"], rep.get("events", [])[-4:])
    assert rep["legs"][-1]["kind"] == "return" and rep["legs"][-1]["end"] == "arrived"
    x, y, _ = v.true
    assert math.hypot(x, y) <= 0.3 and not room.overlaps(v.path)
    assert len(v.released) == 1 and v.holder is None  # handed back to the operator


def test_the_survey_starts_at_the_t_without_a_mark(monkeypatch):
    # the truck, 2026-12-22 auto1: the marks only measure the map against the tape
    room, v = _handoff(monkeypatch, [(1.0, "start"), (5.0, "release")])
    rep = v.report["explore"]
    assert rep["end"] in ("complete", "partial") and rep["legs"] and len(v.lease_requests) == 1, rep["end"]
    assert len(rep["t_reference"]["scans"]) > 3  # a denser start than one look's three
    assert not [w for w in rep["warnings"] if w["warning"] == "t_reference_unmatched"]


@pytest.mark.parametrize("script, state, why", [
    ([], "started", "survey_started_before_explorer"),
    ([(1.0, "start"), (3.0, "m3", 4.0, 0.0, 0.0)], "ready", "handoff_timeout"),
    # the lease freed with every mark in, but not by [자동 탐사] -- a plain release, a dropped page's reserve run out
    # (Codex PR-4b r1 P1-1): no handover
    ([(1.0, "start"), (3.0, "m3", 4.0, 0.0, 0.0), (5.0, "marks"), (7.0, "drop")], "ready", "handoff_timeout"),
])
def test_no_handover_no_lease(monkeypatch, script, state, why):
    # attached after the start (no start T it saw), or the page never gave the lease up: the explorer never asks
    # for the lease and leaves the truck alone
    room, v = _handoff(monkeypatch, script, survey_state=state)
    rep = v.report["explore"]
    assert rep["end"] == why and v.lease_requests == [] and v.released == []
    assert v.holder == ("page" if not any(s[1] == "drop" for s in script) else None)


@pytest.mark.parametrize("script, state, steps", [
    ([(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release"), (30.0, "stop", "moving")], "ready",
     ["attached", "waiting", "driving", "driving", ("ended", "left_teleop", True)]),  # the second: it waits for a person
    ([(1.0, "start"), (3.0, "m3", 4.0, 0.0, 0.0)], "ready",
     ["attached", "waiting", ("ended", "handoff_timeout", None)]),  # it never had the truck: nothing to hand back
    ([], "started", [("ended", "survey_started_before_explorer", None)]),
])
def test_the_bridge_that_started_the_explorer_hears_how_far_it_is(monkeypatch, script, state, steps):
    """``--status-fd`` (tools/explorer_child.py): one line a step, the last with why it ended and whether the truck
    was handed back."""
    r, w = os.pipe()
    try:
        room, v = _handoff(monkeypatch, script, survey_state=state, status_fd=w)
    finally:
        os.close(w)
        with os.fdopen(r) as f:
            said = [json.loads(x) for x in f]
    assert [(m["explorer"], m["end"], m.get("handed_back")) if m["explorer"] == "ended" else m["explorer"]
            for m in said] == steps
    assert said[-1]["end"] == v.report["explore"]["end"]


TO_M3 = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]


def _told(monkeypatch, script, **kw):
    """The handover run and what its explorer said last."""
    r, w = os.pipe()
    try:
        _room, v = _handoff(monkeypatch, script, status_fd=w, **kw)
    finally:
        os.close(w)
        with os.fdopen(r) as f:
            said = [json.loads(x) for x in f]
    return v, said[-1]


@pytest.mark.parametrize("vehicle", [HandoffVehicle, LooseVehicle])
def test_a_stop_during_a_leg_stops_it_and_without_a_person_it_waits_until_the_survey_ends(monkeypatch, vehicle):
    # a STOP takes the lease with it: the explorer's PAUSED and release are refused, and that is the truck given back
    v, last = _told(monkeypatch, [*TO_M3, (18.0, "stop", "moving"), (60.0, "end")], vehicle=vehicle)
    rep = v.report["explore"]
    assert rep["hand_looks"][0]["status"] == "accepted" and ("steer_table" in rep) == (vehicle is LooseVehicle)
    assert rep["legs"][-1]["end"] == "left_teleop" and rep["paused"]["reason"] == "no_lease"
    assert last.pop("left") == rep["left"]
    assert math.dist(last.pop("at"), v.true[:2]) < 0.3  # where it stands, away from home
    assert last == {"explorer": "ended", "end": "left_teleop", "ended_by": None, "handed_back": True}
    assert v.released and v.released[-1] >= 60.0 and _left_alone(v)


def _left_alone(v):
    """Nothing asked for and nothing driven since the STOP."""
    return max(v.lease_requests) < v.stopped_at and not [c for c in v.timed if c[0] > v.stopped_at + 1.0 and any(c[1:])]


@pytest.mark.parametrize("between", [[], [(25.0, "moved", 3.0, 0.0, 0.0)]])
def test_after_a_stop_the_survey_goes_on_once_it_is_handed_over_again(monkeypatch, between):
    """STOP on a leg, the operator frees it (and drives it a metre), [자동 탐사] again: the same survey goes to its end."""
    r, w = os.pipe()
    try:
        _room, v = _handoff(monkeypatch, [*TO_M3, (18.0, "stop", "moving"), (24.0, "rearm"), *between, (300.0, "release")],
                            status_fd=w)
    finally:
        os.close(w)
        with os.fdopen(r) as f:
            said = [json.loads(x) for x in f]
    rep = v.report["explore"]
    assert rep["end"] in ("complete", "partial") and said[-1]["handed_back"] is True and rep["leases"] == 2
    assert {"explorer": "driving", "waits": "person"} in said
    assert said[said.index({"explorer": "driving", "waits": "person"}) + 1] == {"explorer": "driving", "waits": None}
    assert len(v.lease_requests) == 2 and v.lease_requests[1] >= 300.0
    assert not [c for c in v.timed if v.stopped_at + 1.0 < c[0] < 300.0]  # the truck is theirs meanwhile
    assert [leg["end"] for leg in rep["legs"]].count("left_teleop") == 1 and rep["legs"][-1]["end"] != "left_teleop"
    assert math.dist(v.true[:2], (0.0, 0.0)) < 0.5  # home, by the truth


def test_the_time_a_stop_took_is_not_the_surveys(monkeypatch):
    v, last = _told(monkeypatch, [*TO_M3, (18.0, "stop", "moving"), (24.0, "rearm"), (520.0, "release")], time_s=200.0)
    legs = v.report["explore"]["legs"]
    assert last["end"] in ("complete", "partial") and "goto" in [leg["kind"] for leg in legs[1:]], legs


def test_a_stop_before_the_explorer_took_the_truck_ends_the_handover_and_a_second_press_starts_it(monkeypatch):
    # [자동 탐사], and a STOP before the explorer asked (a look of the operator's drive still matching): it stays an
    # observer; rearmed and pressed again, it takes the truck
    script = [*TO_M3, (10.0, "stop"), (14.0, "rearm"), (16.0, "release")]
    v, last = _told(monkeypatch, script)
    assert len(v.lease_requests) == 1 and v.lease_requests[0] >= 16.0
    assert last["end"] in ("complete", "partial") and v.report["explore"]["legs"] and last["handed_back"] is True


def test_a_lease_the_page_took_is_not_the_explorers_to_give_back(monkeypatch):
    v, last = _told(monkeypatch, [*TO_M3, (18.0, "taken")])
    assert last["end"] == "left_teleop" and len(v.lease_requests) == 1 and v.holder == "page"  # the wait's own end
    assert v.report["explore"]["lease_release"]["reason"] == "no_lease" and last["handed_back"] is True


HOME = ("complete", "partial")


def _home(v, end=HOME):
    rep = v.report["explore"]
    assert rep["end"] in end and rep["legs"][-1]["kind"] == "return" and rep["legs"][-1]["end"] == "arrived", rep["end"]
    assert math.hypot(*v.true[:2]) <= 0.3 and not v.room.overlaps(v.path)
    return rep


@pytest.mark.parametrize("times", [(18.0,), (12.0, 18.0, 40.0, 60.0)])
def test_a_lease_that_ran_out_is_asked_for_again_and_the_survey_goes_on(monkeypatch, times):
    """The explorer silent for a second (a loaded Jetson, 2026-12-23) ended the whole survey, though nobody had stopped
    it: the bridge offers the lease to it again."""
    v, last = _told(monkeypatch, [*TO_M3, *((t, "expire") for t in times)])
    rep = _home(v)
    assert len(v.lease_requests) == 1 + len(times) == rep["leases"] and last["handed_back"] is True
    assert not [e for e in rep["events"] if e.get("event") == "failed"]


class DrivenByHand(HandoffVehicle):
    """The operator's drive to M3 with its speed told, as the bridge tells it."""

    def _publish(self):
        super()._publish()
        if 3.5 <= self.clock.t < 7.0:
            self.state["rear_axle_speed_mps"] = 0.2


@pytest.mark.parametrize("gone_s", [0.0, 0.6, 3.0])
def test_the_start_is_where_the_truck_stood_at_the_button_not_the_next_stand(monkeypatch, gone_s):
    """Codex explore-goes-on P1: the pose gone at [조사 시작], the operator drives on, and the first two seconds it stood
    again (at M3) were taken for the start T -- the zone and the way home 4 m off. And P2: a drive by hand was counted
    as a break of the odometry at every look for a stand."""
    script = [(1.0, "start"), *([(1.3, "lose", gone_s)] if gone_s else []), *TO_M3[1:]]
    v, last = _told(monkeypatch, script, vehicle=DrivenByHand)
    rep = _home(v)
    assert math.dist(rep["handover_site"][:2], (4.0, 0.0)) < 0.05
    names = [w["warning"] for w in rep["warnings"]]
    told = [names.count(w) for w in ("start_window_short", "odometry_restart")]
    assert max(told) == (1 if gone_s else 0), names  # what cut the window is told once, whole windows nothing


def test_a_start_never_placed_before_the_truck_drove_on_is_no_start(monkeypatch):
    class V(DrivenByHand):
        def _publish(self):
            super()._publish()
            if self.clock.t < 6.0:
                self.state["pose"] = None

    v, last = _told(monkeypatch, TO_M3, vehicle=V)
    assert last["end"] == "no_start_pose" and v.lease_requests == []


def test_breaks_with_no_look_accepted_between_are_no_path_driven_without_one(monkeypatch):
    """Codex explore-goes-on P2: each break counted as 2 m driven without a match, so five of them standing sent the
    explorer home, or ended it on the way home (``match_lost`` at 10 m)."""
    from forklift_core.survey import standing_match

    real, made = standing_match.StandingMatcher.look, []

    class V(HandoffVehicle):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            made.append(self)

    def look(self, believed, scans, driven_m, commit=True, **kw):
        res = real(self, believed, scans, driven_m, commit=commit, **kw)
        if 30.0 <= made[0].clock.t < 60.0:
            return standing_match.LookMatch("refused", "not_converged", tuple(believed), (0.0, 0.0, 0.0), {},
                                            res.points, res.along, float(driven_m))
        return res

    monkeypatch.setattr(standing_match.StandingMatcher, "look", look)
    v, last = _told(monkeypatch, [*TO_M3, *((30.0 + 2.0 * k, "restart") for k in range(8))], vehicle=V, explore_pose="match")
    rep = _home(v)
    assert len([w for w in rep["warnings"] if w["warning"] == "odometry_restart"]) >= 6
    assert not [e for e in rep["events"] if "match_lost" in json.dumps(e)]


@pytest.mark.parametrize("refused", ["not_stopped", "speed_invalid", "whatever"])
def test_teleop_refused_for_a_while_is_asked_for_again(monkeypatch, refused):
    class V(HandoffVehicle):
        async def request(self, kind, timeout=5.0, **fields):
            if kind == "mode_request" and fields.get("to") == "TELEOP" and self.clock.t < 45.0 and self.holder == "explorer":
                return {"t": "reject", "reason": refused}
            return await super().request(kind, timeout, **fields)

    v, last = _told(monkeypatch, TO_M3, vehicle=V)
    _home(v)


@pytest.mark.parametrize("still", [5.0, 60.0])
def test_no_scan_for_a_while_is_waited_for_standing(monkeypatch, still):
    class V(HandoffVehicle):
        def _scan(self):
            n = len(self.in_flight)
            super()._scan()
            if 14.0 <= self.clock.t < 14.0 + still:
                del self.in_flight[n:]

    r, w = os.pipe()
    try:
        _room, v = _handoff(monkeypatch, TO_M3, vehicle=V, status_fd=w)
    finally:
        os.close(w)
        with os.fdopen(r) as f:
            said = [json.loads(x) for x in f]
    _home(v)
    waited = [m.get("waits") for m in said if m["explorer"] == "driving"]
    assert waited == ([None] if still < 10.0 else [None, "scans", None])


@pytest.mark.parametrize("vehicle_type", [HandoffVehicle, LooseVehicle])
@pytest.mark.parametrize("nth", [1, 3])
def test_a_stop_while_it_decides_gives_the_truck_back_at_once(monkeypatch, nth, vehicle_type):
    """The truck stands and the explorer plans: a STOP then ended only 20 s after the plan came back, as a TELEOP not
    entered, the lease kept all that time."""
    seen = []

    class Stops(InlineApart):
        def decide(self, ex, *args):
            answer = super().decide(ex, *args)
            seen.append(answer.kind)
            if len(seen) == nth:
                vehicle[0].stop()
                vehicle[0]._publish()  # noqa: SLF001
            return answer

    vehicle = []

    class Kept(vehicle_type):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            vehicle.append(self)

    monkeypatch.setattr(decide_apart, "DecideApart", Stops)
    v, last = _told(monkeypatch, TO_M3, vehicle=Kept)
    assert len(seen) == nth and last["end"] == "left_teleop" and last["handed_back"] is True and _left_alone(v)


class ThreadedExecutor(InlineExecutor):
    """Real threads once the explorer has the truck; the looks of the operator's drive before it at once (the virtual
    clock runs past the whole handover while a thread matches)."""

    def __init__(self, vehicle):
        super().__init__()
        self.vehicle = vehicle

    def submit(self, fn, /, *args, **kwargs):
        if self.vehicle.holder != "explorer":
            return super().submit(fn, *args, **kwargs)
        return concurrent.futures.ThreadPoolExecutor.submit(self, fn, *args, **kwargs)


def test_a_stop_holds_a_survey_whose_planning_process_died(monkeypatch):
    """The planning process gone, the decision runs in this process's thread, which nothing can end: a STOP then does
    not wait for it, and one pressed as the process died starts no second plan."""
    import threading

    planned, release, vehicle = [], threading.Event(), []

    class Dead(InlineApart):
        process = SimpleNamespace(is_alive=lambda: False)

    def slow(self, *a):
        planned.append(a)
        vehicle[0].stop()
        release.wait(30.0)  # past the STOP: the scenario ends first, or this test fails on its times
        return SimpleNamespace(kind="wait")

    class Kept(HandoffVehicle):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            vehicle.append(self)

        async def request(self, kind, *a, **k):
            if kind == "lease_release":
                release.set()
            return await super().request(kind, *a, **k)

    from forklift_core.survey import explore

    monkeypatch.setattr(explore.Explorer, "decide", slow)
    monkeypatch.setattr(decide_apart, "DecideApart", Dead)
    monkeypatch.setattr(sys.modules[__name__], "InlineExecutor", lambda: ThreadedExecutor(vehicle[-1]))
    v, last = _told(monkeypatch, TO_M3, vehicle=Kept)
    assert len(planned) == 1 and last["end"] == "left_teleop" and last["handed_back"] is True
    assert _left_alone(v)

    class Dies(InlineApart):
        def decide(self, *a):
            vehicle[-1].stop()
            vehicle[-1]._publish()  # noqa: SLF001
            raise decide_apart.Lost("the deciding process ended")

    planned.clear()
    monkeypatch.setattr(decide_apart, "DecideApart", Dies)
    v, last = _told(monkeypatch, TO_M3, vehicle=Kept)
    assert not planned and last["end"] == "left_teleop"


@pytest.mark.parametrize("pose", ["match", "odom"])
def test_a_stop_while_it_looks_gives_the_truck_back(monkeypatch, pose):
    v, last = _told(monkeypatch, [*TO_M3, (10.6, "stop")], explore_pose=pose)
    assert not v.report["explore"]["legs"] and last["end"] == "left_teleop" and last["handed_back"] is True
    assert _left_alone(v)


@pytest.mark.parametrize("at", [10.6, 18.0])
def test_a_connection_gone_is_said_as_one(monkeypatch, at):
    v, last = _told(monkeypatch, [*TO_M3, (at, "close")])
    assert last["end"].removeprefix("drive:") == "closed" and last["handed_back"] is False
    assert v.report["explore"]["end"] == last["end"]


def test_the_real_survey_is_never_explored_without_the_handover(monkeypatch):
    # a survey driven by hand only shows the obstacles: an explorer that asks for the lease itself leaves it alone
    room, v = _handoff(monkeypatch, [(1.0, "drop")], handoff=False)
    assert v.report["explore"]["end"] == "survey_without_handoff" and v.lease_requests == [] and not v.timed


def test_no_first_state_no_lease(monkeypatch):
    # the first state never came: the session may be a survey driven by hand (Codex survey-advisory r2 P1)
    async def never(self, *_a, **_k):
        self.state = None
        return False

    monkeypatch.setattr(HandoffVehicle, "until", never)
    room, v = _handoff(monkeypatch, [(1.0, "drop")], handoff=False)
    assert v.report["explore"]["end"] == "no_state" and v.lease_requests == [] and not v.timed


def test_a_survey_without_its_zone_is_no_handover(monkeypatch):
    # an older bridge (no zone in the survey): the probe's default zone is not the site record's -- nothing is done
    room, v = _handoff(monkeypatch, [(1.0, "start")], zone=None)
    rep = v.report["explore"]
    assert rep["end"] == "survey_without_zone" and v.lease_requests == [] and v.holder == "page"


@pytest.mark.parametrize("worth", [None, 0.0])
def test_with_a_reach_there_is_no_zone_the_walls_bound_it_and_what_is_left_is_told(monkeypatch, worth):
    """As the console starts it (explorer_child.explorer_argv): the zone of the record, a small one here, does not stop it.
    What stays unseen from the handover is behind a crate and not worth its way; with every corner looked into it goes there."""
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    said = []
    monkeypatch.setattr(lcp, "explorer_status", lambda args, state, **f: said.append((state, f)))
    room, v = _handoff(monkeypatch, script, zone=(-1.0, 4.5, -1.0, 1.0), path_m=1000.0, reach_m=18.0, worth=worth)
    rep = v.report["explore"]
    assert rep["zone_site"] == [-18.0, 18.0, -18.0, 18.0] and rep["end"] in ("complete", "partial"), rep["end"]
    assert not room.overlaps(v.path)
    assert worth is None or max(p[1] for p in v.path) - min(p[1] for p in v.path) > 0.5
    state, f = said[-1]
    assert state == "ended" and f["left"] == rep["left"][:lcp.LEFT_TOLD]
    assert all(set(u) == {"at", "size_m", "why"} and u["why"] in ("no_way", "slow", "looked", "far", "time") for u in rep["left"])
    assert sum(u["size_m"] for u in rep["left"]) < 3.0, rep["left"]


def test_the_site_records_zone_is_the_explorers(monkeypatch):
    # the operator shrank the zone for the room (field sheet 4b): the explorer plans in it, not in the default
    # (Codex PR-4b r1 P1-2) -- every pose of the truck's outline stays inside it
    zone = (-1.0, 6.0, -2.5, 2.5)
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    room, v = _handoff(monkeypatch, script, zone=zone)
    rep = v.report["explore"]
    assert rep["zone_site"] == list(zone) and rep["end"] in ("complete", "partial"), rep["end"]
    # the outline's four corners (front 1.29, rear 0.17, half width 0.36), not only the forks' centre (r2 P2-6)
    corners = [(x + math.cos(yaw) * a - math.sin(yaw) * b, y + math.sin(yaw) * a + math.cos(yaw) * b)
               for x, y, yaw in v.path for a in (1.29, -0.17) for b in (0.36, -0.36)]
    xs, ys = [c[0] for c in corners], [c[1] for c in corners]
    assert zone[0] - 1e-6 <= min(xs) and max(xs) <= zone[1] + 1e-6, (min(xs), max(xs))
    assert zone[2] - 1e-6 <= min(ys) and max(ys) <= zone[3] + 1e-6, (min(ys), max(ys))


@pytest.mark.parametrize("gone_s", [0.1, 1.0, 5.0, 60.0])
def test_an_odometry_pose_gone_mid_leg_stands_the_truck_until_it_is_back(monkeypatch, gone_s):
    # the bridge's history cleared (no pose, no restart count for a while): the same break as a restart -- the
    # explorer does not drive on through it on its last command (Codex PR-4b r1 P2-5), and goes on once it is back
    script = [*TO_M3, (30.0, "lose", gone_s)]
    room, v = _handoff(monkeypatch, script)
    lost = v.lost_until - gone_s
    assert any(u for t, u, _ in v.timed if lost - 0.3 <= t < lost), "not driving when the pose went"
    assert not [(t, u) for t, u, _ in v.timed if lost + 0.3 < t < v.lost_until and u]
    rep = _home(v)
    assert [x["outcome"] for x in rep["legs"] if x["end"] == "odometry_restart"] == ["paused"]
    assert len([w for w in rep["warnings"] if w["warning"] == "odometry_restart"]) == 1
    assert len(v.released) == 1 and not rep["position"]["uncertain"]  # a look matched since


def test_odometry_breaks_all_along_do_not_end_the_survey(monkeypatch):
    # what each break lost of the motion (0.1 m here) is found by the looks
    class V(HandoffVehicle):
        def advance(self, dt):
            n = self.restarts
            super().advance(dt)
            if self.restarts != n:
                x, y, yaw = self.odom_rel
                self.odom_rel = (x - 0.1 * math.cos(yaw), y - 0.1 * math.sin(yaw), yaw)

    room, v = _handoff(monkeypatch, [*TO_M3, *((20.0 + 15.0 * k, "restart") for k in range(8))], vehicle=V)
    rep = _home(v)
    assert len([w for w in rep["warnings"] if w["warning"] == "odometry_restart"]) >= 5


@pytest.mark.parametrize("pose, warned", [("odom", True), ("match", False), (None, False)])
def test_a_survey_that_does_not_match_its_looks_says_so_from_its_start(monkeypatch, capsys, pose, warned):
    # None: the option left out, the real survey's own default
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release"), (30.0, "restart")]
    room, v = _handoff(monkeypatch, script, explore_pose=pose)
    assert v.asked[-1] == {"handoff": "explore", "explore_pose": pose or "match"}
    assert any(w["warning"] == "no_matching" for w in v.report["explore"]["warnings"]) == warned
    assert ("does not match its looks" in capsys.readouterr().err) == warned
    # the looks' search is named where they match (2026-12-22: half a minute a look, and no report said why)
    assert v.report["explore"].get("match_search") in ((None,) if warned else ("numba", "tree"))


def test_a_survey_whose_looks_search_plainly_says_so_and_goes_on(monkeypatch, capsys):
    from forklift_core.survey import standing_match

    monkeypatch.setattr(standing_match, "prepare", lambda: "brute")
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release"), (30.0, "restart")]
    room, v = _handoff(monkeypatch, script)
    rep = v.report["explore"]
    assert rep["match_search"] == "brute" and {"warning": "slow_search"} in rep["warnings"]
    assert "numba" in capsys.readouterr().err and rep["looks"]


def test_the_explorer_is_told_the_sector_its_own_body_hides_in_the_trucks_frame(monkeypatch):
    import forklift_core.survey.explore as xp

    made = []
    real = xp.Explorer.__init__
    monkeypatch.setattr(xp.Explorer, "__init__", lambda self, *a, **k: real(self, *a, **k) or made.append(self))
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release"), (30.0, "restart")]
    room, v = _handoff(monkeypatch, script, self_mask=[(3.0, 3.2)])
    lo, hi = made[0].cfg.blind_rad[0]
    assert (lo, hi) == pytest.approx((3.0 + MOUNT[2], 3.2 + MOUNT[2]))


def test_a_survey_with_no_scan_at_all_ends_unsure_of_its_position(monkeypatch):
    # nothing ever looked at: no matcher was made, and the note still goes out with the lease
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    room, v = _handoff(monkeypatch, script, stamps=False, time_s=100.0)
    rep = v.report["explore"]
    assert rep["end"] == "no_scans" and v.said == [rep["position"]] and rep["position"]["uncertain"]
    assert {"never_matched", "no_start_reference"} <= set(rep["position"]["why"])


def test_the_path_cap_stops_a_goto_while_it_drives_and_the_truck_still_comes_home(monkeypatch):
    # Codex PR-4b r2 P2-3: the cap is read from the odometry's own path while a goto drives, not only at its end --
    # the goto stops there and the explorer's next decision is the way home (a return is never cut). The explorer
    # budgets each goto by its plan, so the cap is crossed mid-leg only when the odometry counts more than the plan:
    # here twice (from the truck's own LiDAR place the first goto is 4.8 m planned: 9.6 m counted, past the 8 m)
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    # (the odometry pose: with the match, a look stop cuts each leg every 3 m before the cap is crossed mid-leg)
    room, v = _handoff(monkeypatch, script, path_m=8.0, driven_scale=2.0, explore_pose="odom")
    rep = v.report["explore"]
    cut = [leg for leg in rep["legs"] if leg["end"] == "path_budget"]
    assert cut and all(leg["kind"] == "goto" for leg in cut), [(x["kind"], x["end"]) for x in rep["legs"]]
    assert rep["legs"][-1]["kind"] == "return" and rep["legs"][-1]["end"] == "arrived"
    assert rep["end"] == "partial" and not room.overlaps(v.path)


# the heading drift of the match run: 1.5 degrees a metre, about 1.7 times Isaac's (0.83-0.9). At 2 degrees a metre
# (CPU, 2026-12-13) the 3 m before a look stop on the way home turned the truth 6 degrees and the truck stopped
# within the clearance of the crate where the odometry had it 0.16 m clear: the match put it right, and no plan
# could start from there (half the clearance neither) -- the spacing of the look stops sets that limit
DRIFT = 1.5


def test_the_match_pose_takes_a_drifting_odometry_home_in_truth(monkeypatch):
    """PR-4c (sim mode, no map pose used): the odometry's heading drifting DRIFT degrees a metre; the explorer on the
    odometry corrected by its standing looks' matches stops every 3 m to look, stays in the zone and comes home in
    truth."""
    room, v = _explore(monkeypatch, "explore_crate", explore_pose="match", odom_yaw_bias_per_m=math.radians(DRIFT))
    rep = v.report["explore"]
    assert rep["end"] == "complete", (rep["end"], rep.get("events", [])[-4:], rep["warnings"][-3:])
    matched = [look["match"] for look in rep["looks"] if look.get("match")]
    assert matched[0]["status"] == "first" and sum(m["status"] == "accepted" for m in matched) >= 3
    assert any(leg["end"] == "look_stop" and leg["outcome"] == "look" for leg in rep["legs"])
    assert _footprint_out_m(v.path) <= 0.05 and not room.overlaps(v.path)
    x, y, _ = v.true
    assert math.hypot(x, y) <= 0.3


def test_the_t_reference_takes_the_operators_odometry_error_to_m3_out(monkeypatch):
    """Codex PR-4c plan r1 P2-5: the operator's drive to M3 left the odometry 0.25 m and 3 degrees off; the scans the
    observer took at the start T are the first reference, so the first look at M3 is matched against them and the
    truck comes home to the T in truth (on the raw odometry it would come home 0.25 m off)."""
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0, 4.0, 0.25, math.radians(3.0)), (8.0, "marks"),
              (10.0, "release")]
    room, v = _handoff(monkeypatch, script)  # the real truck's default (lead decision 2026-12-13): the match
    rep = v.report["explore"]
    assert rep["pose_frame"] == "match" and rep["t_reference"]["status"] == "first"
    hand, = rep["hand_looks"]  # M3, while the operator still held the truck: the error is out before the handover
    assert hand["status"] == "accepted" and hand["shift_m"] == pytest.approx(0.25, abs=0.03)
    assert math.dist(rep["handover_site"][:2], (4.0, 0.0)) < 0.03
    first = next(look["match"] for look in rep["looks"] if look.get("match"))
    assert first["status"] == "accepted" and math.hypot(*first["correction"][:2]) < 0.03
    assert rep["position"]["uncertain"] is False and v.said[-1] == rep["position"]
    assert rep["end"] in ("complete", "partial"), (rep["end"], rep.get("events", [])[-4:])
    x, y, _ = v.true
    assert math.hypot(x, y) <= 0.15 and not room.overlaps(v.path)


def test_the_bridges_self_mask_keeps_the_trucks_own_returns_out(monkeypatch):
    # Codex PR-4c plan r1 P2-4: the truck's own part 1.2 m out in a measured masked sector (outside the footprint's
    # box): its beams are neither matched nor marked
    mask = [(-0.1, 0.1)]
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    room, v = _handoff(monkeypatch, script, explore_pose="match", self_mask=mask)
    rep = v.report["explore"]
    assert rep["end"] in ("complete", "partial"), (rep["end"], rep.get("events", [])[-4:])
    a = -math.pi + 2 * math.pi * np.arange(400) / 400
    n_mask = int(((a >= -0.1) & (a <= 0.1)).sum())
    used = [sc for look in rep["looks"] for sc in look["scans"]]
    assert used and all(sc["used"] <= sc["beams"] - n_mask for sc in used)
    x, y, _ = v.true
    assert math.hypot(x, y) <= 0.3 and not room.overlaps(v.path)


def test_a_match_computed_while_the_odometry_restarted_is_dropped(monkeypatch):
    # Codex PR-4c plan r1 P2-6: the answer is for the stand it was computed at -- the odometry restarted meanwhile,
    # so it is not taken and the truck looks again
    from forklift_core.survey import standing_match as sm
    look_ = sm.StandingMatcher.look
    calls, refs = [], []

    def look(self, believed, scans, driven, **kw):
        before = len(self.reference), self.driven_at_accept
        out = look_(self, believed, scans, driven, **kw)
        calls.append(out.status)
        if vehicle[0].holder == "explorer":  # the looks under the explorer's lease: the second is the one spoiled
            refs.append(before)
            if len(refs) == 2:
                vehicle[0].restarts += 1
                vehicle[0]._publish()
        return out

    vehicle = []
    orig_init = HandoffVehicle.__init__

    def init(self, *a, **k):
        orig_init(self, *a, **k)
        vehicle.append(self)

    monkeypatch.setattr(HandoffVehicle, "__init__", init)
    monkeypatch.setattr(sm.StandingMatcher, "look", look)
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    room, v = _handoff(monkeypatch, script, explore_pose="match")
    rep = v.report["explore"]
    assert rep["match_discarded"] == 1 and rep["end"] in ("complete", "partial"), rep["end"]
    matched = [bool(look["match"]) for look in rep["looks"]]
    k = matched.index(False)
    assert matched.count(False) == 1 and rep["looks"][k + 1]["match"]["status"] == "accepted"  # it looked again
    # the dropped answer left the matcher as it was (Codex PR-4c r2 P2-1): its points are not in the reference
    assert refs[1] == refs[2]


def test_a_start_t_reference_m3_never_meets_gives_the_truck_back_at_m3(monkeypatch):
    """Codex PR-4c r2 P2-5, r3 P2-1: the operator's drive left the odometry 0.9 m off (past the bound): the looks at
    M3 are refused against the T's reference; after the third the explorer gives the truck back where it stands
    (warned) -- neither holding the lease with no evidence until the time budget nor surveying on the 0.9 m."""
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0, 4.9, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    room, v = _handoff(monkeypatch, script, explore_pose="match")
    rep = v.report["explore"]
    assert rep["t_reference"]["status"] == "first"
    matched = [look["match"] for look in rep["looks"] if look.get("match")]
    assert [m["status"] for m in matched] == ["refused"] * lcp.T_REFERENCE_TRIES, matched
    assert [w["warning"] for w in rep["warnings"]].count("t_reference_unmatched") == 1
    assert rep["end"] == "t_reference_unmatched" and not rep["legs"]
    assert rep["position"]["uncertain"] and rep["position"]["last_look"] == "refused"
    assert [w["warning"] for w in rep["warnings"]][-1] == "position_uncertain"
    assert v.said[-1] == rep["position"]  # and the lease release carries it to the page
    assert (rep.get("lease_release") or {}).get("t") == "ack"
    x, y, _ = v.true
    assert math.hypot(x - 4.0, y) <= 0.05  # where the operator left it

@pytest.mark.parametrize("by", ["page", "itself"])
def test_a_match_finished_after_the_lease_was_lost_is_not_taken(monkeypatch, by):
    # Codex PR-4c r3 P2-3: the page took the truck back (PAUSED) while the first M3 look matched -- the answer is not
    # taken and the survey ends there, not at the next leg's teleop_not_entered
    from forklift_core.survey import standing_match as sm
    look_, calls, vehicle = sm.StandingMatcher.look, [], []

    def look(self, believed, scans, driven, **kw):
        out = look_(self, believed, scans, driven, **kw)
        calls.append(out.status)
        if vehicle[0].holder == "explorer" and vehicle[0].mode == "TELEOP":  # the handover's own look, not the drive's
            vehicle[0].mode = "PAUSED"
            if by == "page":
                vehicle[0].holder = "page"
            elif len(calls) > 3:
                vehicle[0].mode = "TELEOP"
            vehicle[0]._publish()
        return out

    orig_init = HandoffVehicle.__init__

    def init(self, *a, **k):
        orig_init(self, *a, **k)
        vehicle.append(self)

    monkeypatch.setattr(HandoffVehicle, "__init__", init)
    monkeypatch.setattr(sm.StandingMatcher, "look", look)
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    room, v = _handoff(monkeypatch, script, explore_pose="match")
    rep = v.report["explore"]
    if by == "page":
        assert rep["match_discarded"] == 1 and rep["end"] == "left_teleop" and not rep["legs"], rep["end"]
        assert not any(look_["match"] for look_ in rep["looks"])
    else:  # PAUSED with nobody else there: each such answer is dropped, then the survey goes on home
        assert rep["match_discarded"] >= 1 and rep["end"] in ("complete", "partial") and rep["legs"], rep["end"]


def test_scan_numbers_that_come_back_are_told_apart_by_their_stamps(monkeypatch):
    # PR-4c Isaac crate match runs: the runner's media scan numbers repeat (the length of a log the live spool drains
    # every 10 s); by the number alone, late in the survey every scan at a stand was "used before" and it ended
    # no_scans. Known by number and stamp, the survey goes on and no scan feeds the map twice
    # (looks every 3 m: at 1 m no cluster left has a plan from the stand by the crate, and the survey ends partial)
    room, v = _explore(monkeypatch, "explore_crate", explore_pose="match", scan_id_mod=12, look_every_m=3.0)
    rep = v.report["explore"]
    assert rep["end"] == "complete", (rep["end"], rep.get("events", [])[-4:])
    keys = [(sc["scan_id"], look["stamp_s"]) for look in rep["looks"] for sc in look["scans"]]
    assert len({sc["scan_id"] for look in rep["looks"] for sc in look["scans"]}) <= 12 < len(keys)
    assert not any((look.get("skipped") or {}).get("used_before") for look in rep["looks"][-3:])


@pytest.mark.parametrize("found", [True, False])
def test_the_crate_room_comes_home_at_the_default_look_spacing(monkeypatch, found):
    if not found:  # where it stands at the end no plan leads home
        from forklift_core.planning.hybrid_astar import PlanResult
        from forklift_core.survey.explore import Explorer

        plan, asked = Explorer._plan, []

        def no_way_once(self, rear, goal, grid, deadline_s):
            if self.mode == "return" and not asked:
                asked.append(rear)
                return PlanResult(False, "no_path", np.zeros((0, 3)), np.zeros(0, np.int8), np.zeros(0), 0.0, 1)
            return plan(self, rear, goal, grid, deadline_s)

        monkeypatch.setattr(Explorer, "_plan", no_way_once)
    room, v = _explore(monkeypatch, "explore_crate", explore_pose="match")
    rep = v.report["explore"]
    names = [e["event"] for e in rep["events"]]
    assert rep["end"] == "complete" and names[-1] == "home", (rep["end"], names[-6:])
    assert found or "return_retreat" in names, names  # it backs along the way it came and goes home from there


def test_the_permit_region_is_kept_relative_to_the_truck_and_placed_at_the_pose_believed_later():
    # PR-4d: the permit keeps its own frame (here 2 m and 90 degrees off the site's); a region 1 m ahead and 0.4 m to
    # the right of the permit's rear axle in the state the leg stopped on lands 1 m ahead and 0.4 m to the right of
    # whatever pose the explorer believes after the stand's look (Codex PR-4d r1 P2-3)
    q = (-2.0, 5.0, math.radians(40))
    c, s = math.cos(q[2]), math.sin(q[2])
    cell = (q[0] + 1.0 * c + 0.4 * s, q[1] + 1.0 * s - 0.4 * c)
    state = {"permit": {"limit_mps": 0.0, "blocked": "occupied", "pose": list(q), "region_xy_m": [[*cell, 0.3, 0.1]]}}
    rel = lcp.permit_region_rel(state, (3.0, 1.0, 0.0))
    later = (3.1, 0.9, math.radians(-50))  # the look moved the believed pose
    (x, y, length, width, yaw), = lcp.place_rel(rel, later)
    cs, ss = math.cos(later[2]), math.sin(later[2])
    assert (x, y) == pytest.approx((later[0] + 1.0 * cs + 0.4 * ss, later[1] + 1.0 * ss - 0.4 * cs))
    assert (length, width) == (0.3, 0.1) and yaw == pytest.approx(later[2] - q[2])
    # only a state the permit holds on occupied cells with a region (r1 P2-2: never an older block's)
    for pm in ({"limit_mps": 0.1}, {"blocked": "unknown", "limit_mps": 0.0}, {"region_xy_m": []}):
        assert lcp.permit_region_rel({"permit": {**state["permit"], **pm}}, (0, 0, 0)) == []
    assert lcp.permit_region_rel(state, None) == [] and lcp.permit_region_rel(None, (0, 0, 0)) == []


@pytest.mark.parametrize("sign", [-1, 1])
def test_a_backoffs_end_is_judged_where_the_truck_stands(sign):
    """2026-12-17 (Codex): a 1.23 m escape driven 1.24 m is an arrival though the stall watch read 1.20; one a
    correction put back to 1.18 m is not, though 1.22 m was read on the way."""
    yaw = 0.3
    along = lambda d: (4.0 + sign * d * math.cos(yaw), 1.0 + sign * d * math.sin(yaw), yaw)  # noqa: E731
    poses = np.array([along(d) for d in np.linspace(0.0, 1.35, 35)])
    at = lambda d: {"pose": dict(zip(("x_m", "y_m", "yaw_rad"), along(d)))}  # noqa: E731
    assert lcp.prefix_driven_m(poses, at(1.24), 1.20) == pytest.approx(1.24)
    assert lcp.prefix_driven_m(poses, at(1.18), 1.22) == pytest.approx(1.18)
    assert lcp.prefix_driven_m(poses, None, 1.20) == 1.20 and lcp.prefix_driven_m(poses, {"pose": {}}, 1.20) == 1.20


M3_LEFT = [(1.0, "start"), (5.0, "m3", 3.7, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]


def test_a_loose_steering_link_is_driven_through_where_the_bridge_reads_the_table(monkeypatch):
    """Plan 2026-12-22-explore-steer-link: play, a motor that stops 5 deg short standing and a table half a degree off --
    the survey explores and comes home, its odometry turning as the wheels do; without the table (the drive as it was)
    the odometry turns away from the truck."""
    loose = dict(vehicle=LooseVehicle, err_deg=(0.4, -0.4), short_deg=(5.0, 3.0))
    room, v = _handoff(monkeypatch, M3_LEFT, **loose)
    rep = v.report["explore"]
    assert rep["end"] in ("complete", "partial"), (rep["end"], rep["events"][-4:])
    assert rep["steer_table"]["label"] == v.link.label and rep["planner_curvature_inv_m"] < 0.3
    assert any(leg["kind"] == "goto" and leg["end"] in ("arrived", "look_stop") for leg in rep["legs"])
    assert max(leg["steer_push_top_deg"] for leg in rep["legs"]) > 2.0
    x, y, _ = v.true
    assert math.hypot(x, y) <= 0.4 and not room.overlaps(v.path)
    _, old = _handoff(monkeypatch, M3_LEFT, table=False, **loose)
    assert "steer_table" not in old.report["explore"]
    assert v.drift < 0.5 * old.drift


def test_a_table_of_another_name_is_warned_about(monkeypatch):
    class Renamed(LooseVehicle):
        def _publish(self):
            super()._publish()
            self.state["survey"]["steer_table"] = "another"

    _, v = _handoff(monkeypatch, M3_LEFT, vehicle=Renamed)
    warned = [w for w in v.report["explore"]["warnings"] if w["warning"] == "steer_table_differs"]
    assert warned == [{"warning": "steer_table_differs", "bridge": "another", "own": v.link.label}]


HAND_ZONE = (-1.5, 13.0, -6.0, 6.0)
HAND_BOXES = [(3.0, 3.8, -4.0, -3.2), (4.2, 5.0, 3.0, 3.8), (8.5, 9.2, -2.4, -1.6), (2.0, 2.6, 1.6, 2.6)]
HAND_STANDS = [(2.0, 0.0, 0.0, 2.04, 0.05, 0.01), (4.2, 0.1, 0.1, 4.28, 0.2, 0.13), (6.1, 0.0, 0.0, 6.2, 0.22, 0.04)]


def _hand_drive(monkeypatch, stands, stay_s=4.0, **kw):
    """T, the operator's stands (truth, then what the odometry says), the marks and [자동 탐사] at the last one."""
    monkeypatch.setattr(explore_scenes, "ROOM_SITE", HAND_ZONE)
    monkeypatch.setattr(explore_scenes, "ZONE_SITE", HAND_ZONE)
    monkeypatch.setattr(decide_apart, "DecideApart", InlineApart)
    kw.setdefault("time_s", 1.0)  # the handover is what is looked at: no exploring, home at once
    last = 5.0 + stay_s * len(stands)
    script = [(1.0, "start")] + [(5.0 + stay_s * i, "m3", *s) for i, s in enumerate(stands)]
    return _handoff(monkeypatch, script + [(last, "marks"), (last + 1.0, "release")], boxes=HAND_BOXES,
                    explore_pose="match", zone=HAND_ZONE, **kw)[1].report["explore"]


def test_the_stands_of_the_operators_drive_carry_the_reference_to_m3(monkeypatch):
    """lab1, 2026-12-22: M3 stood 6 m from T, most of what it saw was new, and the handover was refused. The stands on
    the way (the marks are pressed standing) are matched too: 0.24 m of odometry error is gone at the handover."""
    rep = _hand_drive(monkeypatch, HAND_STANDS)
    assert [h["status"] for h in rep["hand_looks"]] == ["accepted"] * 3
    assert math.dist(rep["handover_site"][:2], (6.1, 0.0)) < 0.03
    assert rep["looks"][0]["match"]["status"] == "accepted" and not [
        w for w in rep["warnings"] if w["warning"] in ("match_refused", "t_reference_unmatched")]


def test_refused_stands_of_the_operators_drive_cost_the_handover_nothing(monkeypatch):
    rep = _hand_drive(monkeypatch, HAND_STANDS[2:], stay_s=6.0, time_s=1e6)
    hand = [h["status"] for h in rep["hand_looks"]]
    assert hand == ["refused"] * lcp.HAND_LOOK_TRIES  # tried again standing, then left
    # the handover still takes its own tries before it gives the truck back
    assert rep["end"] == "t_reference_unmatched"
    assert sum(w["warning"] == "match_refused" for w in rep["warnings"]) >= lcp.T_REFERENCE_TRIES - 1


def test_a_truck_already_matched_at_m3_explores_although_the_handovers_own_looks_fail(monkeypatch):
    """The start T's reference was met at this very stand a moment before: refused looks here are warned, and their
    scans are the map's first (they are placed by the look taken here). Refused for good, the survey stood at M3 for
    its whole time budget with an empty map (Codex r2 P2)."""
    from forklift_core.survey import standing_match

    real, seen, made = standing_match.StandingMatcher.look, [], []

    class V(HandoffVehicle):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            made.append(self)

        async def teleop(self, speed, curvature, deadman=True, mode="direct", lift_dir=0):
            if speed:
                self.holder, self.mode = "page", "PAUSED"  # its first leg is all that is looked at
            await super().teleop(speed, curvature, deadman, mode, lift_dir)

    def look(self, believed, scans, driven_m, commit=True):
        res = real(self, believed, scans, driven_m, commit=commit)
        seen.append(res.status)
        if made[0].holder == "explorer":
            return standing_match.LookMatch("refused", "not_converged", tuple(believed), (0.0, 0.0, 0.0), {},
                                            res.points, res.along, float(driven_m))
        return res

    monkeypatch.setattr(standing_match.StandingMatcher, "look", look)
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0, 4.0, 0.25, math.radians(3.0)), (8.0, "marks"), (10.0, "release")]
    rep = _handoff(monkeypatch, script, explore_pose="match", vehicle=V, time_s=60.0)[1].report["explore"]
    assert [h["status"] for h in rep["hand_looks"]] == ["accepted"]
    assert rep["looks"][0]["match"]["status"] == "refused" and rep["looks"][0]["counted"] > 0
    assert rep["legs"] and rep["end"] == "left_teleop", rep["end"]
    assert any(w["warning"] == "match_refused" for w in rep["warnings"])


@pytest.mark.parametrize("back, when", [(False, 11.0), (True, 11.0), (True, 10.3)])
def test_a_truck_that_crept_after_its_match_gives_up_after_the_handovers_own_tries(monkeypatch, back, when):
    """Codex r3 P2: 3 cm on from the stand the drive's look placed, nothing places what is seen here; refused looks took
    no scan and were no refusal of the start T's reference either, so the truck stood there for the whole budget.
    ``back`` (r4, r5 P2): 3 cm on and back while the first look gathers its scans, or before TELEOP is entered, is not
    that stand either."""
    from forklift_core.survey import standing_match

    real, made = standing_match.StandingMatcher.look, []

    class V(HandoffVehicle):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            made.append(self)

        crept = False

        def step(self, m):
            self.true, self.odom_rel = compose(self.true, (m, 0.0, 0.0)), compose(self.odom_rel, (m, 0.0, 0.0))
            self.driven += abs(m)

        def advance(self, dt):
            super().advance(dt)
            if self.holder == "explorer" and self.clock.t > when and not self.crept:
                self.crept = True
                self.step(0.03)
                if back:
                    self.step(-0.03)
                self._publish()

    def look(self, believed, scans, driven_m, commit=True):
        res = real(self, believed, scans, driven_m, commit=commit)
        if made[0].holder == "explorer":
            return standing_match.LookMatch("refused", "not_converged", tuple(believed), (0.0, 0.0, 0.0), {},
                                            res.points, res.along, float(driven_m))
        return res

    monkeypatch.setattr(standing_match.StandingMatcher, "look", look)
    script = [(1.0, "start"), (5.0, "m3", 4.0, 0.0, 0.0, 4.0, 0.0, 0.0), (8.0, "marks"), (10.0, "release")]
    v = _handoff(monkeypatch, script, explore_pose="match", vehicle=V, time_s=120.0)[1]
    rep = v.report["explore"]
    assert v.crept and [h["status"] for h in rep["hand_looks"]] == ["accepted"]
    assert rep["end"] == "t_reference_unmatched" and not rep["legs"], rep["end"]
    assert len([x for x in rep["looks"] if x["match"]]) == lcp.T_REFERENCE_TRIES


def test_a_truck_that_left_the_matched_stand_and_came_back_beside_it_must_be_matched_again(monkeypatch):
    # Codex r2 P2: back at the same odometry the last accepted stand was taken for this one, 0.12 m off in truth
    stands = [(2.01, 0.0, 0.0, 2.05, 0.05, 0.01), (2.41, 0.0, 0.0, 2.45, 0.05, 0.01),
              (2.13, 0.0, 0.0, 2.05, 0.05, 0.01)]
    moved = []
    from forklift_core.survey import explore

    real = explore.Explorer.move_start
    monkeypatch.setattr(explore.Explorer, "move_start", lambda self, rear: (moved.append(rear), real(self, rear))[1])
    rep = _hand_drive(monkeypatch, stands)
    assert [h["status"] for h in rep["hand_looks"]] == ["accepted"]
    assert rep["looks"][0]["match"]["status"] == "accepted"
    assert len(moved) == 1 and math.dist(moved[0][:2], (2.13, 0.0)) < 0.03


class SlowExecutor(InlineExecutor):
    """The matcher answers ``took_s`` of the bench's time after it was asked, the loop running on meanwhile."""

    def __init__(self, vehicle, took_s):
        super().__init__()
        self.vehicle, self.took_s = vehicle, took_s

    def submit(self, fn, /, *args, **kwargs):
        f, out, v = concurrent.futures.Future(), None, self.vehicle
        try:
            out = fn(*args, **kwargs)
        except RuntimeError as e:
            out = e
        if v.holder == "explorer":  # the handover itself as before
            f.set_result(out)
        else:
            v.due.append((v.clock.t + self.took_s, f, out))
        return f


class SlowlyMatched(HandoffVehicle):
    def __init__(self, *a, **k):
        self.due = []
        super().__init__(*a, **k)

    def advance(self, dt):
        super().advance(dt)
        for d in [d for d in self.due if d[0] <= self.clock.t]:
            self.due.remove(d)
            if isinstance(d[2], Exception):
                d[1].set_exception(d[2])
            else:
                d[1].set_result(d[2])


def test_a_match_slower_than_the_stand_still_counts(monkeypatch):
    """Codex explore-handover-match r1 P2: at 4.2 s a match the truck had driven on, every answer was dropped and M3
    was matched against T alone again. A look belongs to the odometry it was taken at."""
    made = []

    class V(SlowlyMatched):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            made.append(self)

    monkeypatch.setattr(sys.modules[__name__], "InlineExecutor", lambda: SlowExecutor(made[0], 4.2))
    rep = _hand_drive(monkeypatch, HAND_STANDS, vehicle=V)
    assert [h["status"] for h in rep["hand_looks"]] == ["accepted"] * 3 and all(h["taken"] for h in rep["hand_looks"])
    assert math.dist(rep["handover_site"][:2], (6.1, 0.0)) < 0.03


def test_a_drives_look_finished_after_the_odometry_began_again_is_not_taken(monkeypatch):
    from forklift_core.survey import standing_match

    real, seen, made = standing_match.StandingMatcher.look, [], []

    class V(HandoffVehicle):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            made.append(self)

    def look(self, believed, scans, driven_m, commit=True):
        res = real(self, believed, scans, driven_m, commit=commit)
        seen.append((res.status, len(self.reference)))
        if len(seen) == 2:  # M1
            made[0].restarts += 1
            made[0]._publish()
        return res

    monkeypatch.setattr(standing_match.StandingMatcher, "look", look)
    rep = _hand_drive(monkeypatch, HAND_STANDS, vehicle=V)
    assert seen[1][0] == "accepted" and rep["hand_looks"][0]["taken"] is False
    assert any(h["taken"] for h in rep["hand_looks"][1:]) and rep["end"] in ("complete", "partial"), rep["end"]


@pytest.mark.parametrize("stands, accepted", [
    ([HAND_STANDS[0], (2.25, 0.0, 0.0, 2.29, 0.05, 0.01)], 1),  # 0.25 m on: nothing new to see
    ([HAND_STANDS[0], (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)], 2),  # back at T, far from the last one matched
])
@pytest.mark.parametrize("took_s", [0.0, 9.0])
def test_which_stands_are_matched_does_not_depend_on_how_long_a_match_takes(monkeypatch, stands, accepted, took_s):
    made = []

    class V(SlowlyMatched):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            made.append(self)

    monkeypatch.setattr(sys.modules[__name__], "InlineExecutor", lambda: SlowExecutor(made[0], took_s))
    rep = _hand_drive(monkeypatch, stands, vehicle=V)
    assert [h["status"] for h in rep["hand_looks"]] == ["accepted"] * accepted


def test_a_look_of_the_drive_that_breaks_leaves_the_next_ones_and_is_told(monkeypatch):
    from forklift_core.survey import standing_match

    real, seen, made = standing_match.StandingMatcher.look, [], []

    class V(SlowlyMatched):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            made.append(self)

    def look(self, *a, **k):
        seen.append(1)
        if len(seen) == 3:  # M2
            raise RuntimeError("broken")
        return real(self, *a, **k)

    monkeypatch.setattr(standing_match.StandingMatcher, "look", look)
    monkeypatch.setattr(sys.modules[__name__], "InlineExecutor", lambda: SlowExecutor(made[0], 13.0))
    rep = _hand_drive(monkeypatch, HAND_STANDS, vehicle=V)
    assert [h["status"] for h in rep["hand_looks"]] == ["accepted", "failed", "accepted"]
    assert "broken" in rep["hand_looks"][1]["reason"] and rep["looks"][0]["match"]["status"] == "accepted"


def test_a_stand_tried_again_brings_scans_not_used_before(monkeypatch):
    rep = _hand_drive(monkeypatch, HAND_STANDS[2:], stay_s=6.0, time_s=1e6)
    ids = [i for h in rep["hand_looks"] for i in h["scan_ids"]]
    assert len(rep["hand_looks"]) == lcp.HAND_LOOK_TRIES and len(ids) == len(set(ids))
