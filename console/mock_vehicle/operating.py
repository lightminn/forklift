"""The fake vehicle in the operating run's shape (docs/plans/2026-12-17-map-placement.md 5, PR-1): it sends
``real_status`` and no ``state``, shows a survey map, takes ``place`` and drives the mission the real planner gives.

    python -m console.mock_vehicle --operating

``--no-camera``: a run without the depth camera, whose start needs the pocket bypass on first. For the page only. The judgement and the path come from ``forklift_core.planning.placement_check`` (the real planner on
the mock hall); the driving, the camera's candidates and the confirmations are a fake and prove nothing about the truck.
"""

from __future__ import annotations

import math
from concurrent.futures import Future
from dataclasses import asdict

from console.mock_vehicle.core import MockVehicle
from console.mock_vehicle.world import CHASSIS, Pose, World
from forklift_core.live.real_placement import FORK_SPACING_M, GAP_NEAR_M, gap_pose, stands_on, support_pose
from forklift_core.live.real_recognition import truck_parts
from forklift_core.planning import placement_check as pc
from forklift_core.planning.b_approach import b_geometry, plan_approach
from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle
from forklift_core.planning.grid_collision import OccupancyGrid, rasterize
from forklift_core.planning.pallet_mission import PalletSite, SyntheticMissionGeometry, TransportScenario, site_poses

REQUESTS = frozenset({"place", "pallet_register", "recognize", "operator_start", "operator_answer", "check_bypass",
                      "recovery"})
HALL = (8.0, 6.0)
ZONE = Bounds(0.15, HALL[0] - 0.15, 0.15, HALL[1] - 0.15)
MAP_ID = "mock-hall-1"
MAP_RES_M, MAP_MARGIN_M = 0.05, 0.4
SPEED_MPS, SLOW_MPS = 0.30, 0.12
OBSERVE_S, ANSWER_LIFT_M = 2.0, 0.08
OPERATOR_WAIT_S, RESUME_S = 10.0, 1.0  # the arbiter's grace_s; from the standstill and [이어가기] to a new pose and map
LENS = {"c_stop_distance_m": 0.70, "lens_to_fork_tip_m": 0.30}  # where a B mission stops: the lens off the entry face
STAND_OFF_M = 1.75  # the camera stand: this far from the pallet's centre to the rear axle
KINDS = {"bundled": ("기본 제공 팔레트", 0.40, 0.30, "floor"), "epal6": ("유로 팔레트 EPAL 6", 0.60, 0.80, "floor"),
         "t11_06": ("T11 0.6배", 0.66, 0.66, "floor")}
MAX_PICK_M = 0.162  # the bundled pallet on the measured chassis (real_lift_plan.LiftInputs.max_pick_m, max_drop_m)
SUPPORTS = {"floor": ("바닥", 0.0), "stand": ("받침대 13 cm", 0.13)}
PHASES = (("approach", "approach"), ("insert", "insert"), ("lift", None), ("extract", "extract"),
          ("transport", "transport"), ("lower", None), ("withdraw", "withdraw"), ("return_home", "return_home"))
FORKS_FREE = (None, "approach", "return_home")  # a mission stopped here leaves nothing to look at
ASKS = {"lift": "lifted", "lower": "settled", "withdraw": "withdrawn"}


def hall() -> World:
    return World(size_m=HALL, circles=[(3.1, 4.9, 0.2)], boxes=[(5.2, 5.2, 1.2, 0.6), (6.9, 1.0, 0.7, 0.8)], pallets=[],
                 destinations={}, home=Pose(1.3, 3.0, 0.0))


def geometry_of(kind: str) -> SyntheticMissionGeometry:
    _, depth, width, _ = KINDS[kind]
    tip = CHASSIS.nose_from_rear_m
    return SyntheticMissionGeometry(unloaded_footprint=Footprint(tip, 0.17, 0.36), pallet_depth_m=depth,
                                    pallet_width_m=width, axle_to_fork_tip_m=tip)


def occupancy_of(world: World) -> OccupancyGrid:
    w, h = world.size_m
    walls = [Rectangle(w / 2, 0.0, w, 0.1, 0.0), Rectangle(w / 2, h, w, 0.1, 0.0),
             Rectangle(0.0, h / 2, 0.1, h, 0.0), Rectangle(w, h / 2, 0.1, h, 0.0)]
    things = [Rectangle(x, y, bw, bh, 0.0) for x, y, bw, bh in world.boxes]
    things += [Rectangle(x, y, 2 * r, 2 * r, 0.0) for x, y, r in world.circles]
    return rasterize(walls + things, Bounds(-MAP_MARGIN_M, w + MAP_MARGIN_M, -MAP_MARGIN_M, h + MAP_MARGIN_M), MAP_RES_M)


def judge(args: dict) -> tuple:
    """One worker job: the whole route (the spots themselves are judged at once, in the tick)."""
    return pc.check_route(**args)


def judge_approach(args: dict) -> tuple:
    """The B mission's own plan: up to the pallet's front, whatever the drop and the way home are like."""
    start, pickup = Pose2D(*args["truck"]), PalletSite(*args["pallet"])
    scenario = TransportScenario(0, start, pickup, pickup, (), args["bounds"])
    plan = plan_approach(scenario, geometry=args["geometry"], target_pickup=pickup, start_rear=start,
                         occupancy=args["occupancy"], **LENS).plan
    return {"status": plan.status}, plan


class InlineExecutor:
    """Runs a job where it is submitted (the unit tests); the server gives a process instead."""

    def submit(self, fn, *args) -> Future:
        f: Future = Future()
        f.set_result(fn(*args))
        return f


class OperatingVehicle(MockVehicle):
    def __init__(self, clock, token, config=None, world=None, session_epoch=None, executor=None, camera=True, first_start=False):
        super().__init__(clock, token, config, world or hall(), session_epoch)
        self.executor = executor or InlineExecutor()
        self.occupancy = occupancy_of(self.world)
        self.camera, self.bypassed = camera, set()
        self.placed: dict = {"pallet": None, "drop": None}
        self.placement_rev = 0
        self.put_down: list = []  # what earlier missions put down, there still (plan D8)
        self._puts = 0
        self.recoveries = 1
        self.field_recovery = 1 if first_start else None  # a truck with no recovery record of its own yet
        self.wait = None  # the lost operator waited for (docs/plans/2026-12-17-operator-loss-pause.md)
        self._latch = None  # (how the last mission ended, its control_gen): the truck stays locked until a rearm
        self.chosen_m = 0.0  # the height the next pallet stands at (plan D9)
        self.drop_m = 0.0  # the one it is put on, the supports' sizes as typed and those left there (raised drop 2, 3)
        self.sizes, self.stands, self._stand_n = {}, [], 0
        self.last_kind = "bundled"  # offered for the next pallet; also the drop's size while none is placed
        self.check = None
        self._job: Future | None = None  # the route search; replaced on every new placement, so an old answer is dropped
        self.register_serial = 0
        self.still_serial = 1
        self._was_still = False
        self.start_bound = None
        self.candidates: list = []
        self.registration = None
        self.handoff = None  # the B mission's end in front of the pallet: the next observation is C
        self.observe = None
        self.ask = None  # {"kind", "serial"}
        self.ask_serial = 0
        self.legs: list = []
        self.end_reason = None
        self._plan_job: Future | None = None

    # ---------------------------------------------------------------------------------------------------- messages
    def connect(self, client_id, conn_id=None) -> dict:
        welcome = super().connect(client_id, conn_id)
        caps = welcome["capabilities"]
        caps.update(teleop_direct=False, teleop_video=False, lift=False, sim_reset=False, next_pick=False, relocalize=False)
        caps["media"] = {}  # the operating run sends none
        caps["chassis"] = {**caps["chassis"], "rear_overhang_m": 0.17, "half_width_m": 0.36}
        return welcome

    def _handle(self, client_id, msg, conn_id):
        t = msg.get("t") if isinstance(msg, dict) else None
        if t not in REQUESTS:
            return super()._handle(client_id, msg, conn_id)
        if not isinstance(msg.get("request_id"), str) or not self._request_ok(msg):
            return self._reply(msg, reason="invalid")
        return self._handle_ledger(client_id, msg, conn_id)

    @staticmethod
    def _request_ok(msg) -> bool:
        t, pose = msg["t"], msg.get("pose")
        good = isinstance(pose, list) and len(pose) == 3 and all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pose)
        if t == "place" and "forks" in msg:
            depth = msg["forks"].get("depth_m") if isinstance(msg["forks"], dict) else None
            return (msg.get("item") == "pallet" and "pose" not in msg and isinstance(msg.get("id"), str)
                    and isinstance(depth, (int, float)) and not isinstance(depth, bool) and 0 < depth <= 1)
        if t == "place" and "gaps" in msg:
            g = msg["gaps"]
            return (msg.get("item") == "pallet" and "pose" not in msg and isinstance(msg.get("id"), str)
                    and isinstance(g, dict) and set(g) in ({"left_m", "right_m"},
                                                           {"left_m", "right_m", "face_left_m", "face_right_m"})
                    and all(isinstance(v, (int, float)) and not isinstance(v, bool) and abs(v) <= 1 for v in g.values()))
        if t == "place":
            if msg.get("item") == "support":
                return isinstance(msg.get("id"), str) and "pose" in msg and pose is None
            size = msg.get("support_m", [1.0, 1.0])
            return (msg.get("item") in pc.ITEMS and isinstance(msg.get("id"), str) and (pose is None or good)
                    and isinstance(size, list) and len(size) == 2
                    and all(type(v) in (int, float) and 0.1 <= v <= 3.0 for v in size)
                    and (type(msg.get("surface_m", 0.0)) in (int, float) and 0.0 <= msg.get("surface_m", 0.0) < 100.0)
                    and msg.get("kind", "bundled") in KINDS and msg.get("support", "floor") in SUPPORTS)
        if t == "pallet_register":
            return isinstance(msg.get("candidate_id"), str) or good
        return True

    def _reliable(self, client_id, msg, conn_id):
        if msg["t"] == "place" and self._active():
            return self._reply(msg, reason="mission_active")
        if msg["t"] in REQUESTS and self.mode == "STOPPED":
            self.mode = "PAUSED"  # the truck takes these locked too: only the mission waits for the rearm
            try:
                return super()._reliable(client_id, msg, conn_id)
            finally:
                self.mode = "STOPPED"
        return super()._reliable(client_id, msg, conn_id)

    def _active(self) -> bool:
        return self.mission is not None and self.mission["status"] in self.ACTIVE

    def make_targets(self) -> dict:
        pal, drop = self.placed["pallet"], self.placed["drop"]
        pose = self.registration["pose"] if self.registration else pal and pal["pose"]
        out = {"t": "targets", "targets_revision": self.targets_revision, "map_frame": "map", "correction_version": 1,
               "pallets": [{"pallet_id": "P1", "kind": "bundled", "pose": None, "state": "available"}], "destinations": []}
        if pal:
            _, depth, width, _ = KINDS[pal["kind"]]
            out["pallets"][0].update(kind=pal["kind"], depth_m=depth, width_m=width, pose=asdict(Pose(*pose)))
        if drop:
            out["destinations"] = [{"destination_id": drop["id"], "pose": asdict(Pose(*drop["pose"]))}]
        return out

    def site_map(self) -> dict:
        nx, ny = self.occupancy.occupied.shape
        return {"map_id": MAP_ID, "url": f"/media/static/{MAP_ID}.png", "frame": "map",
                "origin_m": [self.occupancy.origin_x_m, self.occupancy.origin_y_m], "resolution_m": MAP_RES_M,
                "width": nx, "height": ny, "label": "가짜 작업장"}

    def site_map_png(self) -> bytes:
        import numpy as np

        from tools.teleop_site_map import encode_png

        grid = np.where(self.occupancy.occupied, 100, 0).astype(np.int8).T  # rows = y
        pad = round(MAP_MARGIN_M / MAP_RES_M) - 1
        free = np.zeros_like(grid, bool)
        free[pad:-pad, pad:-pad] = True
        return encode_png(np.where(free | (grid > 0), grid, -1).astype(np.int8))

    def stand(self) -> list | None:
        """Where the rear axle stands to see the placed pallet: on its axis, STAND_OFF_M short of its centre."""
        pal = self.placed["pallet"]
        if pal is None:
            return None
        x, y, yaw = pal["pose"]
        return [round(x - STAND_OFF_M * math.cos(yaw), 3), round(y - STAND_OFF_M * math.sin(yaw), 3), yaw]

    def guide(self) -> dict | None:
        to = self.stand()
        if to is None:
            return None
        p = self.pose
        dx, dy = to[0] - p.x_m, to[1] - p.y_m
        ahead, left = (dx * math.cos(p.yaw_rad) + dy * math.sin(p.yaw_rad), -dx * math.sin(p.yaw_rad) + dy * math.cos(p.yaw_rad))
        turn = math.degrees(math.atan2(math.sin(to[2] - p.yaw_rad), math.cos(to[2] - p.yaw_rad)))
        x, y, yaw = self.placed["pallet"]["pose"]
        away = (x - p.x_m) * math.cos(yaw) + (y - p.y_m) * math.sin(yaw)
        state = ("oblique" if abs(turn) > 25 else "out_of_view" if abs(left) > 0.5 else
                 "too_far" if away > STAND_OFF_M + 0.35 else "too_near" if away < STAND_OFF_M - 0.35 else "ok")
        return {"state": state, "lens_face_m": round(away - 0.9, 2), "stand": to,
                "move": {"forward_m": round(ahead, 2), "left_m": round(left, 2), "turn_deg": round(turn)}}

    def real_status(self) -> dict:
        m, pal, drop = self.mission, self.placed["pallet"], self.placed["drop"]
        now = self._now()
        reg = self.registration
        pose = reg["pose"] if reg else pal and pal["pose"]
        still = self.still_serial if self.stopped_confirmed else None
        region = None
        if pal:
            _, depth, width, _ = KINDS[pal["kind"]]
            region = {"pallet_id": "P1", "targets_revision": self.targets_revision, "register_serial": self.register_serial,
                      "region": [pose[0], pose[1], depth + 0.2, width + 0.2, pose[2]], "kind": None}
        return {
            "t": "real_status", "session_epoch": self.session_epoch, "control_gen": self.control_gen,
            "lease": {"holder": self.lease["client_id"] if self.lease else None},
            "permit": {"state": "ARMED" if self._active() else "LATCHED" if self._latch else "OFF",
                       "reason": self._latch and self._latch[0],
                       "start_rearms": self._latch is not None and self._latch[1:] == ("done", self.control_gen)},
            "mission": {"status": m["status"] if m else "idle", "mission_id": m["mission_id"] if m else None,
                        "phase": m["phase"] if m else None, "end_reason": self.end_reason},
            "operator_wait": self.wait and {"left_s": max(0.0, self.wait["until"] - now), "phase": m["phase"],
                                            **{k: self.wait[k] for k in ("id", "reason", "losses", "resume")},
                                            "loaded": m["phase"] in ("lift", "extract", "transport", "lower")},
            "operator_request": dict(self.ask) if self.ask else None, "field_recovery": self.field_recovery,
            "operator_start": {"shown": True} if self.start_bound else None,
            "operator_start_binding": self.start_bound, "register_serial": self.register_serial, "still_serial": still,
            "register_region": region, "relocalize_generation": None, "relocalize": {"state": "idle"},
            "recognition": None if not self.camera else {
                "approved": True, "observe_only": False, "observe": self.observe and {k: v for k, v in self.observe.items() if k != "until"},
                "candidates": [{**c, "expires_in_s": max(0.0, c["until"] - now), "registrable": not self._active()} for c in self.candidates],
                "registration": reg and {k: v for k, v in reg.items() if k != "pose"}, "guide": self.guide()},
            "recognition_handoff": self.handoff and dict(self.handoff), "b_confirm": self._b_confirm(region), "b_preview": None,
            "targets_revision": self.targets_revision, "bypassed": sorted(self.bypassed), "mode": self.mode,
            "standing": self.stopped_confirmed, "operating": True, "preconditions": None, "transport_mode": "full", "warnings": [],
            "map": {"pose": asdict(self.pose), "site_map": self.site_map()},
            "placement": {
                "rev": self.placement_rev, "pallet_id": "P1", "drop_id": "D1", "default_kind": self.last_kind, "fork_spacing_m": FORK_SPACING_M,
                "kinds": [{"id": k, "label": v[0], "depth_m": v[1], "width_m": v[2], "support": v[3]} for k, v in KINDS.items()],
                "supports": [{"id": k, "label": v[0], "surface_m": v[1]} for k, v in SUPPORTS.items()],
                "pallet": pal and {**pal, "register_serial": self.register_serial}, "drop": drop and dict(drop),
                "put_down": [{**q, "under": self._under(q)} for q in self.put_down],
                "pick_height": {"chosen_m": self.chosen_m, "now_m": self._pick_m(), "max_m": MAX_PICK_M, "off": None},
                "drop_height": {"chosen_m": self.drop_m, "max_m": MAX_PICK_M, "off": None},
                "support_size": {k: self._size(k) for k in pc.ITEMS}, "stands": [dict(q) for q in self.stands],
                "start_bypass": [] if (self.camera and not self._pick_m()) or self.bypassed else ["d5_pocket"], "check": self.check},
        }

    # ---------------------------------------------------------------------------------------------------- requests
    def _req_place(self, msg) -> dict:
        item, pose = msg["item"], msg.get("pose")
        if item == "support":
            if all(q["id"] != msg["id"] for q in self.stands):
                return self._reply(msg, reason="unknown_support")
            was, gone = self._pick_m(), next(q for q in self.stands if q["id"] == msg["id"])
            self.stands = [q for q in self.stands if q is not gone]
            for q in self.put_down:
                if stands_on(gone, q["pose"], KINDS[self.last_kind][1:3]):  # still on the map without it: on the floor there
                    q["surface_m"] = next((p["surface_m"] for p in self.stands if stands_on(p, q["pose"], KINDS[self.last_kind][1:3])), 0.0)
            self.placement_rev += 1
            if self._pick_m() != was:  # at another height now, placed and confirmed again
                return self._req_place({**msg, "item": "pallet", "id": "P1", "pose": self.placed["pallet"]["pose"]})
            return self._reply(msg, placement_rev=self.placement_rev, targets_revision=self.targets_revision)
        if item == "pallet" and pose is None and any(q["id"] == msg["id"] for q in self.put_down):
            if "surface_m" in msg:
                return self._reply(msg, reason="unsupported")
            was = self._pick_m()
            self.put_down = [q for q in self.put_down if q["id"] != msg["id"]]
            self.placement_rev += 1
            if self._pick_m() != was:  # the placed one was that one: at another height now, placed and confirmed again
                return self._req_place({**msg, "id": "P1", "pose": self.placed["pallet"]["pose"]})
            return self._reply(msg, placement_rev=self.placement_rev, targets_revision=self.targets_revision)
        if item == "pallet" and msg["id"] != "P1":
            return self._reply(msg, reason="unknown_pallet")
        if msg.get("surface_m", 0.0) > MAX_PICK_M:
            return self._reply(msg, reason="lift_plan:surface_too_high")
        if item == "pallet":
            self.chosen_m = float(msg.get("surface_m", self.chosen_m))
        else:
            self.drop_m = float(msg.get("surface_m", self.drop_m))
        if "support_m" in msg:
            self.sizes[item] = [float(v) for v in msg["support_m"]]
        forks = msg.get("forks")
        if forks is not None:  # on the forks of the standing truck (plan 2026-12-17-register-on-forks)
            if not self.stopped_confirmed:
                return self._reply(msg, reason="not_still")
            depth = KINDS[self.last_kind][1]
            ahead = geometry_of(self.last_kind).axle_to_fork_tip_m - forks["depth_m"] + depth / 2
            pose = [self.pose.x_m + ahead * math.cos(self.pose.yaw_rad), self.pose.y_m + ahead * math.sin(self.pose.yaw_rad),
                    self.pose.yaw_rad]
        gaps = msg.get("gaps")
        if gaps is not None:  # taped before its pockets (plan 2026-12-17-gap-correction)
            if self.placed["pallet"] is None:
                return self._reply(msg, reason="pallet_not_registered")
            if not self.stopped_confirmed:
                return self._reply(msg, reason="not_still")
            def put(g):
                return gap_pose((self.pose.x_m, self.pose.y_m, self.pose.yaw_rad), self.placed["pallet"]["pose"], g,
                                tip_m=geometry_of(self.last_kind).axle_to_fork_tip_m, depth_m=KINDS[self.last_kind][1],
                                spacing_m=FORK_SPACING_M)

            if put({k: gaps[k] for k in ("left_m", "right_m")})[1]["tip_to_face_m"] > GAP_NEAR_M:
                return self._reply(msg, reason="gaps_not_here")
            pose, got = put(gaps)
            gaps = {**gaps, **got}
        if pose is None:
            self.placed[item] = None
        else:
            kind = msg.get("kind", self.last_kind)
            if item == "pallet":
                self.last_kind = kind
            self.placed[item] = {"id": msg["id"], "support": msg.get("support", "floor"),
                                 "pose": [round(float(v), 4) for v in pose], **({"kind": kind} if item == "pallet" else {}),
                                 **({"forks": dict(forks)} if forks else {}), **({"gaps": gaps} if gaps else {})}
        self.placement_rev += 1
        self.targets_revision += 1
        self.start_bound = None
        if item == "pallet":
            self._drop_recognition()
            self.handoff = None
            self.register_serial += 1
        elif self.registration:  # the camera's pallet stays; only the list moved on
            self.registration["targets_revision"] = self.targets_revision
        self._start_check(item)
        out = {"placement_rev": self.placement_rev, "targets_revision": self.targets_revision}
        if forks or gaps:  # measured by the truck: where, as the truck answers
            out["pose"] = list(self.placed[item]["pose"])
        return self._reply(msg, **out, **({"register_serial": self.register_serial} if item == "pallet" else {}))

    def _pick_m(self) -> float:
        """This pick's height: where it was put for one put down earlier."""
        return next((q.get("surface_m", 0.0) for q in self.put_down if self._under(q) == "pallet"), self.chosen_m)

    def _size(self, item: str) -> list:
        _, depth, width, _ = KINDS[self.last_kind]
        return list(self.sizes.get(item, (depth, width)))

    def _keep_stands(self) -> None:
        """What the pallet stood on and what it stands on now stay there (real_placement.MapPlacement._keep_stands)."""
        for item, height in (("pallet", self._pick_m()), ("drop", self.drop_m)):
            pose = self.placed[item]["pose"]
            here = [q for q in self.stands if stands_on(q, pose, KINDS[self.last_kind][1:3])]
            if item == "pallet" and any(q["surface_m"] == height for q in here):
                continue
            self.stands = [q for q in self.stands if q not in here]
            if height > 0.0:
                depth, width = self._size(item)
                self._stand_n += 1
                self.stands.append({"id": f"support-{self._stand_n}", "surface_m": height, "depth_m": depth, "width_m": width,
                                    "pose": support_pose(pose, KINDS[self.last_kind][1], depth)})

    def _under(self, put: dict) -> str | None:
        """The placed item over it: the pallet (it is that one), or the drop (somebody took it away)."""
        for item, near in (("pallet", 0.15), ("drop", 0.35)):
            at = self.placed["pallet"] and self.placed[item]  # with none placed it lies where it was put
            if at and math.dist(at["pose"][:2], put["pose"][:2]) < near:
                return item
        return None

    def _req_rearm(self, msg) -> dict:
        out = super()._req_rearm(msg)
        if out["t"] == "ack":
            self._latch = None
            out["control_gen"] = self.control_gen
        return out

    def _drop_candidates(self) -> None:
        self.candidates, self.observe = [], None

    def _drop_recognition(self) -> None:
        self._drop_candidates()
        self.registration = None

    def _b_confirm(self, region) -> dict | None:
        """What a B confirmation binds, as the vehicle names it: the drawn area and stand, by key."""
        reg = self.registration
        if reg is None or reg["stage"] != "B" or self.handoff is not None:
            return None
        x, y, yaw = reg["pose"]
        geo = geometry_of(self.placed["pallet"]["kind"])
        at = site_poses(PalletSite(x, y, yaw), b_geometry(geo, straight_m=geo.alignment_straight_m, **LENS))["approach"]
        stand = [at.x_m, at.y_m, at.yaw_rad]
        return {"pallet_id": "P1", "register_serial": self.register_serial, "key": f"b-{self.register_serial}",
                "hull": region["region"], "area": region["region"], "stand": stand}

    def _req_recognize(self, msg) -> dict:
        if not self.camera:
            return self._reply(msg, reason="recognition_off")
        if self.placed["pallet"] is None:
            return self._reply(msg, reason="no_recognition_range")
        if (msg.get("stage") == "C") != (self.handoff is not None):
            return self._reply(msg, reason="no_handoff" if msg.get("stage") == "C" else "invalid")
        self._drop_recognition()
        self.observe = {"observe_id": self.ask_serial + self.placement_rev, "pallet_id": "P1", "status": "observing",
                        "have": 0, "n": 10, "reason": None, "until": self._now() + OBSERVE_S}
        return self._reply(msg)

    def _finish_observe(self) -> None:
        x, y, yaw = self.placed["pallet"]["pose"]
        stage, depth = "B" if self.handoff is None else "C", KINDS[self.placed["pallet"]["kind"]][1]

        def at(ahead, left, turn, votes, confidence, first):
            """A pallet centred (ahead, left) off the placed one; told by its entry face, as the vehicle does."""
            pose = [x + ahead * math.cos(yaw) - left * math.sin(yaw), y + ahead * math.sin(yaw) + left * math.cos(yaw), yaw + turn]
            return {"candidate_id": f"{stage.lower()}{self.placement_rev}-{self.register_serial}-{'1' if first else '2'}", "pallet_id": "P1", "stage": stage,
                    "pose": [round(v, 4) for v in pose], "votes": votes,
                    "face_map": [round(pose[0] - depth / 2 * math.cos(pose[2]), 4), round(pose[1] - depth / 2 * math.sin(pose[2]), 4),
                                 round(pose[2], 4)],
                    "confidence": confidence, "suggested": first, "rank": 0 if first else 1, "warnings": [], "why": None,
                    "placed_off_m": round(math.hypot(ahead, left), 2), "until": self._now() + 120.0}

        self.candidates = [at(0.04, -0.03, 0.03, 10, "high", True)]
        if stage == "B":
            self.candidates.append(at(0.10, 0.55, -0.2, 4, "low", False))
            for c in self.candidates:  # two in view: the vehicle suggests none of them
                c["suggested"] = False
        self.observe.update(status="done", have=10)

    def _req_pallet_register(self, msg) -> dict:
        if self._active():
            return self._reply(msg, reason="mission_active")
        if "candidate_id" not in msg:
            for q in self.put_down:
                if q["id"] == msg.get("pallet_id"):  # where that one stands now: the next pick there
                    q["pose"] = [float(v) for v in msg["pose"]]
                    q["surface_m"] = next((p["surface_m"] for p in self.stands if stands_on(p, q["pose"], KINDS[self.last_kind][1:3])), 0.0)
                    msg = {**msg, "pallet_id": "P1"}
            return self._req_place({k: msg[k] for k in ("t", "request_id", "pose") if k in msg}
                                   | {"item": "pallet", "id": msg.get("pallet_id")})
        cand = next((c for c in self.candidates if c["candidate_id"] == msg["candidate_id"]), None)
        if cand is None:
            return self._reply(msg, reason="candidate_unknown")
        self.targets_revision += 1
        self.register_serial += 1
        self.start_bound = None
        self.registration = {"pallet_id": "P1", "candidate_id": cand["candidate_id"], "stage": cand["stage"], "valid": True,
                             "targets_revision": self.targets_revision, "register_serial": self.register_serial,
                             "pose": cand["pose"]}
        self._start_check("pallet")
        return self._reply(msg, targets_revision=self.targets_revision, register_serial=self.register_serial, stage=cand["stage"],
                           scope="approach" if cand["stage"] == "B" else "insert", candidate_id=cand["candidate_id"], warnings=[])

    def _req_check_bypass(self, msg) -> dict:
        if (self.camera and not self._pick_m() and msg.get("on")) or msg.get("check") != "d5_pocket":
            return self._reply(msg, reason="unknown_check")
        (self.bypassed.add if msg.get("on") else self.bypassed.discard)("d5_pocket")
        return self._reply(msg, applies="next_tick")

    def _req_operator_start(self, msg) -> dict:
        now = {"pallet_id": "P1", "targets_revision": self.targets_revision, "register_serial": self.register_serial,
               "still_serial": self.still_serial if self.stopped_confirmed else None}
        if self.placed["pallet"] is None or any(msg.get(k) != v for k, v in now.items()):
            return self._reply(msg, reason="start_binding_changed")
        if self.handoff is not None and self.registration and self.registration["stage"] == "B":
            return self._reply(msg, reason="b_inputs_unknown")  # that registration has ended in its handoff: C comes next
        b = self.real_status()["b_confirm"]
        if b is not None and msg.get("b_key") != b["key"]:
            return self._reply(msg, reason="b_geometry_changed")
        self.start_bound = {**now, "region": self.real_status()["register_region"]["region"]}
        return self._reply(msg)

    def _req_recovery(self, msg) -> dict:
        if self.field_recovery is None or msg.get("recovery_id") != self.field_recovery:
            return self._reply(msg, reason="no_open_recovery" if self.field_recovery is None else "stale_recovery")
        self.field_recovery = None
        return self._reply(msg)

    def _req_mission_submit(self, msg) -> dict:
        if self._active():
            return self._reply(msg, reason="busy")
        if self.field_recovery is not None:
            return self._reply(msg, reason="recovery_required")
        if msg.get("targets_revision") != self.targets_revision:
            return self._reply(msg, reason="stale_targets")
        pal, drop = self.placed["pallet"], self.placed["drop"]
        if pal is None or drop is None or msg.get("destination_id") != drop["id"]:
            return self._reply(msg, reason="invalid")
        if self.registration and msg.get("register_serial") != self.register_serial:
            return self._reply(msg, reason="registration_changed")
        if self._pick_m() and self.registration:
            return self._reply(msg, reason="surface_unsupported:real_recognised")
        if (self._pick_m() or not self.camera) and not self.bypassed:
            return self._reply(msg, reason="d5_pocket:raised_floor_based" if self._pick_m() else "d5_pocket:no_depth_source")
        if self.start_bound is None:
            return self._reply(msg, reason="operator_start")
        only = self.registration is not None and self.registration["stage"] == "B"
        self.missions_created += 1
        self.mission = {"mission_id": f"M-{self.missions_created:04d}", "pallet_id": "P1", "destination_id": drop["id"],
                        "status": "running", "reason": None, "phase": "planning", "phase_t": 0.0, "approach_only": only}
        self.handoff = None
        self.end_reason = None
        self._plan_job = self.executor.submit(judge_approach if only else judge, self._route_args())
        self._set_mode("AUTO")
        return self._reply(msg, mission_id=self.mission["mission_id"])

    def _req_operator_answer(self, msg) -> dict:
        if self.ask is None or msg.get("serial") != self.ask["serial"] or msg.get("kind") != self.ask["kind"]:
            return self._reply(msg, reason="stale")
        self.ask = None
        if msg.get("verdict") == "confirm":
            if msg["kind"] == "settled":
                self._clear_delivered()
            if msg["kind"] == "withdrawn":
                self.lift_m = 0.0  # off a support the forks go down once they are out
            self._next_phase()
        else:
            self._end("failed", "operator_rejected")
        return self._reply(msg)

    # --------------------------------------------------------------------------------------------------- judgement
    def _pose_of(self, item):
        if item == "pallet" and self.registration:
            return self.registration["pose"]
        return self.placed[item] and self.placed[item]["pose"]

    def _scene(self) -> dict:
        pal = self.placed["pallet"]
        return {"geometry": geometry_of(pal["kind"] if pal else "bundled"), "bounds": ZONE, "occupancy": self.occupancy}

    def _truck(self) -> tuple:
        return (self.pose.x_m, self.pose.y_m, self.pose.yaw_rad)

    def _route_args(self) -> dict:
        home, scene = self.world.home, self._scene()
        others = pc.others_of([(q["id"], q["pose"]) for q in self.put_down if self._under(q) is None], scene["geometry"],
                              truck_parts(scene["geometry"]))
        return {**scene, "others": others, "pallet": tuple(self._pose_of("pallet")), "drop": tuple(self._pose_of("drop")),
                "truck": self._truck(), "home": (home.x_m, home.y_m, home.yaw_rad)}

    def _start_check(self, item: str) -> None:
        """The spots first (at once), then the route when both are placed and fine."""
        spots = {k: self._pose_of(k) and tuple(self._pose_of(k)) for k in pc.ITEMS}
        if self._job is not None:
            self._job.cancel()  # a route not begun yet; one running is dropped when it ends
        self.check, self._job = None, None
        if not any(spots.values()):
            return
        got = pc.check_spots(**self._scene(), spots=spots, first=item, truck=self._truck())
        self.check = {"path": [], **got, "rev": self.placement_rev}
        if got["state"] == "ok" and all(spots.values()):
            self.check.update(item=None, state="checking")
            self._job, self._job_at = self.executor.submit(judge, self._route_args()), self._now()

    def _poll_check(self) -> None:
        if self._job is None:
            return
        if not self._job.done():
            self.check["for_s"] = int(self._now() - self._job_at)
            return
        job, self._job = self._job, None
        self.check = {"path": [], **job.result()[0], "rev": self.placement_rev}

    # ----------------------------------------------------------------------------------------------------- mission
    def step(self, dt_s: float) -> None:
        super().step(dt_s)
        self._poll_check()
        if self.observe and self.observe["status"] == "observing":
            left = self.observe["until"] - self._now()
            self.observe["have"] = min(9, int(10 * (1 - max(0.0, left) / OBSERVE_S)))
            if left <= 0:
                self._finish_observe()
        if self.stopped_confirmed and not self._was_still:
            self.still_serial += 1
        self._was_still = self.stopped_confirmed

    def _release_lease(self, reserve: bool) -> None:
        super()._release_lease(reserve)
        if not reserve and self.wait:
            return self._end("failed", "real:lease_released")
        if not reserve or not self._active():
            return
        if self.ask is not None:  # a stop being confirmed is not waited for: as before, the mission ends
            return self._end("failed", "real:disconnected")
        w = self.wait or {"id": round(self._now() * 1e9), "until": self._now() + OPERATOR_WAIT_S, "losses": 0}  # the first loss sets the time
        self.wait = {**w, "reason": "disconnected", "losses": w["losses"] + 1, "resume": False, "since": None}
        self.reserved["until"] = self.wait["until"]  # nobody else gets the control meanwhile

    def _stop(self, source: str) -> None:
        """As the truck (``RealLoop._end_now``): the mission ends, to be recovered once the forks went in."""
        phase = self.mission["phase"] if self._active() else None
        super()._stop(source)
        if phase is not None:
            free = phase in FORKS_FREE
            self._end("cancelled" if free else "recovery_required", "real:stop")
            if not free:
                self.recoveries += 1
                self.field_recovery = self.recoveries

    def _req_disarm(self, msg) -> dict:
        if self.wait:
            self._end("failed", "real:disarm")
        return super()._req_disarm(msg)

    def _req_mission_resume(self, msg) -> dict:
        if self.wait is None:
            return super()._req_mission_resume(msg)
        if not self._mission_matches(msg):
            return self._reply(msg, reason="invalid")
        self.wait["resume"] = True
        return self._reply(msg)

    def _waiting(self) -> bool:
        """The wheels stand while the operator is waited for; on once asked to, standing, and the map is new."""
        w, now = self.wait, self._now()
        if w is None:
            return False
        if now >= w["until"]:
            phase = self.mission["phase"]
            self._end("failed", "real:operator_lost")
            self.mission["phase"], self._latch = phase, ("operator_lost", "failed", self.control_gen)
            return True
        if not (w["resume"] and self.lease and self.stopped_confirmed):
            w["since"] = None
            return True
        if w["since"] is None:
            w["since"] = now
        if now - w["since"] >= RESUME_S:
            self.wait = None
        return self.wait is not None

    def _end(self, status: str, reason: str | None) -> None:
        self.wait = None
        self.mission.update(status=status, reason=reason, phase=None)
        self.end_reason, self.legs, self.ask = reason, [], None
        self.applied_speed_mps = 0.0
        self.start_bound = None
        self._set_mode("STOPPED")  # as the truck: each mission's end locks it
        self._latch = (f"mission_end:{reason}", status, self.control_gen)

    def _clear_delivered(self) -> None:
        """It lies in the drop now, however the mission ends: the next one is placed anew (plan D2). The mission goes on
        with the plan it has."""
        self._keep_stands()
        self.put_down = [q for q in self.put_down if self._under(q) is None]  # (the placed pallet is still set here)
        self._puts += 1
        self.put_down.append({"id": f"P1-{self._puts + 1}", "pose": list(self.placed["drop"]["pose"]),
                              **({"surface_m": self.drop_m} if self.drop_m else {})})
        self.placed["pallet"] = None
        self._drop_recognition()
        self.placement_rev += 1
        self.targets_revision += 1
        self.check, self._job = None, None

    def _req_mission_cancel(self, msg) -> dict:
        out = super()._req_mission_cancel(msg)
        if out["t"] == "ack":
            self.legs, self.ask, self.start_bound, self._plan_job, self.wait = [], None, None, None, None
        return out

    def _next_phase(self) -> None:
        names = [n for n, _ in PHASES]
        i = names.index(self.mission["phase"]) + 1 if self.mission["phase"] in names else 0
        if i and self.mission["approach_only"]:
            self.handoff = {"pallet_id": "P1", "register_serial": self.register_serial}
            self._drop_candidates()
            return self._end("done", "approach_only_done")
        if i >= len(PHASES):
            return self._end("done", "complete")
        self.mission.update(phase=names[i], phase_t=0.0)
        leg = PHASES[i][1]
        self.legs = [] if leg is None else self._points(getattr(self.planned, leg))

    @staticmethod
    def _points(result) -> list:
        return [(float(p[0]), float(p[1]), float(p[2]), int(d)) for p, d in zip(result.poses, result.directions, strict=True)]

    def _step_mission(self, dt_s: float) -> None:
        m = self.mission
        self.applied_speed_mps = 0.0
        if m is None or m["status"] != "running":
            return
        if self._waiting():
            return
        m["phase_t"] += dt_s
        if self._plan_job is not None:
            if not self._plan_job.done():
                return
            answer, self.planned = self._plan_job.result()
            self._plan_job = None
            if not self.planned.success:
                return self._end("failed", f"plan:{answer['status']}")
            if not m["approach_only"]:
                self.check = {**answer, "rev": self.placement_rev}
            return self._next_phase()
        if self.ask is not None:
            return
        phase = m["phase"]
        if phase in ("lift", "lower"):
            goal = ANSWER_LIFT_M if phase == "lift" else self.drop_m  # raised drop 4: down to the support
            self.lift_m += max(-0.03 * dt_s, min(0.03 * dt_s, goal - self.lift_m))
            if abs(self.lift_m - goal) > 1e-6:
                return
        elif self.legs:
            return self._drive(dt_s, SLOW_MPS if phase in ("insert", "extract", "withdraw") else SPEED_MPS)
        if phase in ASKS:
            self.ask_serial += 1
            self.ask = {"kind": ASKS[phase], "serial": self.ask_serial,
                        **({"pick_surface_m": self._pick_m()} if phase == "lift" and self._pick_m() else {}),
                        **({"drop_surface_m": self.drop_m} if phase != "lift" and self.drop_m else {})}
            return
        self._next_phase()

    def _drive(self, dt_s: float, speed: float) -> None:
        left = speed * dt_s
        while self.legs and left > 0:
            x, y, yaw, d = self.legs[0]
            gap = math.hypot(x - self.pose.x_m, y - self.pose.y_m)
            if gap <= left:
                self.pose, left = Pose(x, y, yaw), left - gap
                self.legs.pop(0)
            else:
                f = left / gap
                turn = math.atan2(math.sin(yaw - self.pose.yaw_rad), math.cos(yaw - self.pose.yaw_rad))
                self.pose = Pose(self.pose.x_m + f * (x - self.pose.x_m), self.pose.y_m + f * (y - self.pose.y_m),
                                 self.pose.yaw_rad + f * turn)
                left = 0
            self.applied_speed_mps = speed * d

    def inject(self, kind: str) -> None:
        if kind == "truck_to_stand":  # the page's camera step: the truck put on the marked spot
            to = self.stand()
            if to is None or self._active():
                raise ValueError("truck_to_stand: place a pallet first")
            self.pose, self.handoff = Pose(*to), None
            return self._start_check("pallet")
        if kind == "lose_operator":  # the page's connection breaks without its socket closing
            return self._release_lease(reserve=True) if self.lease else None
        super().inject(kind)
