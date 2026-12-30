"""The operator's placement on a real run (docs/plans/2026-12-17-map-placement.md D1-D3, D6): where the pallet stands
and where it goes, put on the survey map while the run goes on.

S10-A is not touched: its bytes stay bound to the registration. A placed pallet is a registration like any other (the
targets book, a new serial, the recognition range placed again), a placed drop moves the planning destination. Every
call runs in the loop's own tick; only the file is written elsewhere (``site_placements.PlacementWriter``).
"""

from __future__ import annotations

import itertools
import math
import statistics
import time
from collections import deque
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from forklift_core.live import real_lift_plan as rlp
from forklift_core.live import site_placements as sp
from forklift_core.live import site_platforms
from forklift_core.live.fork_trial import NOMINAL_REAL_FORK
from forklift_core.mission.targets import Pose
from forklift_core.planning.other_pallets import Support, SupportsOnRoute
from forklift_core.safety.pallet_permit import obb_overlap
from forklift_core.survey.platform_scan import kept_off

ITEMS = ("pallet", "drop")
# the phases of a mission whose pallet stands at the drop (``MissionCore.refresh_targets``)
PUT_DOWN = ("withdraw", "settle", "return_home", "home_settle", "complete")
KIND_TEXT = {"bundled": "기본 제공 팔레트", "epal6": "유로 팔레트 EPAL 6", "t11_06": "T11 0.6배"}


def surface_label(surface_m: float) -> str:
    return "바닥" if surface_m == 0.0 else f"받침 {surface_m * 100:.0f} cm"


def support_pose(pallet_pose, pallet_depth_m: float, depth_m: float) -> list:
    """The middle of a support ``depth_m`` deep whose front edge is in line with the face the forks go in by
    (docs/plans/2026-12-17-raised-drop.md 2: the truck's body comes to a few centimetres of that face)."""
    x, y, yaw = (float(v) for v in pallet_pose)
    back = (depth_m - pallet_depth_m) / 2
    return [x + back * math.cos(yaw), y + back * math.sin(yaw), yaw]


def _over(xy, pose, depth_m: float, width_m: float) -> bool:
    x, y, yaw = pose
    dx, dy = float(xy[0]) - x, float(xy[1]) - y
    return (abs(math.cos(yaw) * dx + math.sin(yaw) * dy) <= depth_m / 2
            and abs(-math.sin(yaw) * dx + math.cos(yaw) * dy) <= width_m / 2)


def stands_on(support: dict, pose, size) -> bool:
    """Whether a pallet of ``size`` (along, across its entry) there stands on that support: the middle of one is over the
    other -- one shorter than half the pallet, in line with its entry face, is not under the pallet's middle."""
    return (_over(pose, support["pose"], support["depth_m"], support["width_m"])
            or _over(support["pose"], pose, *size))


SIDE_OF_TURN = ("front", "right", "back", "left")  # the side of a platform a pallet turned 0, 90, 180, 270 deg on it is come to from


def may_go_on(platform: dict, pallet=None) -> tuple | None:
    """The platform with what may go on past the sides nobody saw, as a map drive keeps off it (goto_drive.map_for), or None: all seen,
    or its size holds that already. The side the job's own ``pallet`` on it is come to from stays as measured: the truck goes in there.
    The truck's place is not asked: the search leaves out what it stands beside, and the screen's check of the way begins anew with
    every other support."""
    unseen = () if platform.get("kept_off") else platform.get("unseen", ())
    x, y, yaw = (float(v) for v in platform["pose"])
    if pallet is not None:
        came = SIDE_OF_TURN[round((float(pallet[2]) - yaw) / (math.pi / 2)) % 4]
        unseen = [k for k in unseen if k != came]
    if not unseen:
        return None
    part = SimpleNamespace(x=x, y=y, yaw=yaw, depth=float(platform["depth_m"]), width=float(platform["width_m"]), unseen=tuple(unseen))
    return kept_off([part], (1e6, 1e6, 0.0), (1.0, 1.0, 1.0))[0]


ENTRY_CUT_M = 0.05  # a pallet let down this much further in than its support's front edge is gone for all the same


TOUCH_M = 0.02  # two pallets stood against each other and read this far off, either side, are two still
FORKS_STAND_S = 3.0   # the truck stands this long before the pallet on its forks is registered ...
FORKS_WINDOW_S = 5.0  # ... at the median of its map poses over the newest of it (the SLAM answers every scan, standing too)


# between the blades' middles, when vehicle.yaml does not say (fork_spacing)
FORK_SPACING_M = NOMINAL_REAL_FORK["blades"][0][0] - NOMINAL_REAL_FORK["blades"][1][0]
GAP_WARN_M = 0.03  # a correction by the taped gaps further than this is taken and said
GAP_NEAR_M = 0.6  # the tips this far from the registered face or further: not where the gaps were taped (15-30 cm)


def gap_pose(truck, old, gaps: dict, *, tip_m: float, depth_m: float, spacing_m: float) -> tuple:
    """(the pallet's map pose, what was measured) from the side gaps of a truck standing before its pockets (plan
    2026-12-17-gap-correction). ``left_m``: the left pocket's outer wall to the left fork's outer side, ``right_m`` the
    right's, the forks' sides carried on to the face with a straightedge: the pallet is half their difference to the
    left of the truck's line. That line is the truck's own map pose, not the line it was sent along -- how far it was
    off that one is known and is not the registration's error. The distances of the two tips to the face, when given,
    ``spacing_m`` apart, turn it and set it along its way too; without them only its side changes."""
    x, y, yaw = (float(v) for v in truck)
    side = (gaps["left_m"] - gaps["right_m"]) / 2
    ox, oy, oyaw = (float(v) for v in old)
    if "face_left_m" in gaps:
        turned = -math.atan2(gaps["face_left_m"] - gaps["face_right_m"], spacing_m)
        ahead = tip_m + (gaps["face_left_m"] + gaps["face_right_m"]) / 2 - side * math.tan(turned)  # at the face's middle
        oyaw = yaw + turned
    else:  # to the old face, along the truck's line
        fx, fy = ox - depth_m / 2 * math.cos(oyaw), oy - depth_m / 2 * math.sin(oyaw)
        c = math.cos(yaw - oyaw)
        ahead = ((fx - x) * math.cos(oyaw) + (fy - y) * math.sin(oyaw) + side * math.sin(yaw - oyaw)) / max(c, 0.5)
    px = x + ahead * math.cos(yaw) - side * math.sin(yaw)  # the face's middle
    py = y + ahead * math.sin(yaw) + side * math.cos(yaw)
    pose = [px + depth_m / 2 * math.cos(oyaw), py + depth_m / 2 * math.sin(oyaw), math.remainder(oyaw, math.tau)]
    moved = math.hypot(pose[0] - ox, pose[1] - oy), math.remainder(pose[2] - float(old[2]), math.tau)
    return pose, {"side_m": round(side, 4), "moved_m": round(moved[0], 4), "moved_rad": round(moved[1], 5),
                  "tip_to_face_m": round(ahead - tip_m, 4)}


def median_pose(poses) -> tuple:
    """The median of map poses (x, y, yaw), the yaw about the newest one, and how far they spread (m, rad)."""
    ref = float(poses[-1][2])
    col = [[float(p[0]) for p in poses], [float(p[1]) for p in poses],
           [math.remainder(float(p[2]) - ref, math.tau) for p in poses]]
    x, y, dyaw = (statistics.median(c) for c in col)
    spread = math.hypot(max(col[0]) - min(col[0]), max(col[1]) - min(col[1])), max(col[2]) - min(col[2])
    return (x, y, math.remainder(ref + dyaw, math.tau)), spread


class DrawnPlatforms:
    """The platforms a person drew on this map (``site_platforms``), as the file is now: looked at once a second, read
    when it changed. One that cannot be read leaves what was read before, and is tried again."""
    EVERY_S = 1.0

    def __init__(self, root, map_id: str, clock=time.monotonic) -> None:
        self._root, self._map, self._clock = root, map_id, clock
        self._was, self._due, self._got = (), -math.inf, ([], None)

    def __call__(self) -> tuple[list, str | None]:
        if self._clock() < self._due:
            return self._got
        self._due = self._clock() + self.EVERY_S
        try:
            st = site_platforms.platforms_path(self._root, self._map).stat()
            now = (st.st_mtime_ns, st.st_ino, st.st_size)
        except OSError:
            now = None
        if now != self._was or self._got[1] is not None:
            got, why = site_platforms.read_platforms(self._root, self._map)
            self._was, self._got = now, (got if why is None else self._got[0], why)
        return self._got


class MapPlacement:
    """What is placed now, the ``place`` request and what ``real_status`` says of it. ``kind`` / ``size`` / the two
    pallet are the run's own. The heights are chosen here (plan D9; docs/plans/2026-12-17-raised-drop.md 3): ``chosen`` and
    ``drop_m`` are the operator's, and what the next job goes by is ``_pair`` -- a pallet an earlier mission put down is
    picked from where that one left it."""

    def __init__(self, *, pallet_id: str, drop_id: str, kind: str, size: tuple, pick_surface_m: float,
                 drop_surface_m: float, drop_pose, site_pose=None, writer=None, saved=None, warning: str | None = None,
                 judge=None, fork_spacing_m: float | None = None, lift_inputs=None, lift_off: str | None = None,
                 on_site: int | None = None):
        self.fork_spacing_m = FORK_SPACING_M if fork_spacing_m is None else float(fork_spacing_m)
        self.pallet_id, self.drop_id, self.kind = str(pallet_id), str(drop_id), str(kind)
        self.size = (float(size[0]), float(size[1]))
        self.on_site = on_site  # how many pallets there are at all (pallet_kinds.yaml); None: not said
        self.supports = [{"id": f"{item}_support", "item": item, "label": surface_label(float(h)), "surface_m": float(h)}
                         for item, h in (("pallet", pick_surface_m), ("drop", drop_surface_m))]
        self.rev = 0
        self.pallet: dict | None = None
        self.drop: dict | None = None if drop_pose is None else self._item("drop", drop_pose)
        self.site_map: dict | None = None  # the picture's declaration, set by the CLI once the server has it
        self._site_pose, self._saved, self._writer = site_pose, dict(saved or {}), writer
        self._kept = dict(saved or {})  # what the file says: only what was placed or taken off on this map
        # D8: the pallets earlier missions put down, still there as far as anybody said: obstacles in the list, each
        # under a name of its own (the run's own pallet name is the next pick's)
        self.put: list = [dict(p) for p in self._kept.get(sp.PUT, [])]
        self.under: dict = {}
        self._told_gone, self._tell_gone = set(), []  # told once each, by the next tick
        self._synced = None  # (rev, the list's revision) it was last brought in line with
        self._listed: set = set()  # their names the list has had (never used for another)
        self._putting: str | None = None  # the one of ``put`` the running mission put down, until the list has it
        self._seen: list | None = None  # where the camera's registration has the placed pallet, else None
        self._read: list | None = None  # the same, of a reading alone: a tap registers as one too
        self._warn_due, self._warned = warning, None
        self.chosen, self._lift_in, self._lift_off = float(pick_surface_m), lift_inputs, lift_off
        self._max_pick = 0.0 if lift_inputs is None else lift_inputs.max_pick_m()
        self._max_drop = 0.0 if lift_inputs is None else lift_inputs.max_drop_m()
        self.drop_m = float(drop_surface_m)
        self._pair = (self.chosen, self.drop_m)  # the next job's (pick, drop), whose plan the loop has: the run's own first
        self._lifts: dict = {}  # (pick, drop) -> its RealLift
        self._told = self._pair  # the pair the record, the warnings and the registration were last made for
        self.support_size = {item: list(self._kept.get(sp.SIZES, {}).get(item, self.size)) for item in ITEMS}
        self.stands: list = [dict(p) for p in self._kept.get(sp.STANDS, [])]  # what earlier jobs' pallets stood on
        self.platforms = lambda: ([], None)  # the ones drawn on the map (``DrawnPlatforms``), gone round as the stands are
        self._lift_told: list | None = None  # a newly chosen plan's warnings, for the next tick
        self._stood, self._stood_of = deque(), None  # (time, map pose) of the stand going on (``_stand``)
        self._asked_map: float | None = None  # when the way to the camera was last asked for (``_from_map_again``)
        self.judge, self._first = judge, "pallet"  # PlacementJudge on an operating run; the item placed last

    # --- the items ---------------------------------------------------------------------------------------------
    def _support(self, item: str) -> str:
        return f"{item}_support"

    def _item(self, item: str, pose) -> dict:
        pose = [float(v) for v in pose]
        pose[2] = math.remainder(pose[2], math.tau)
        out = {"id": self.pallet_id if item == "pallet" else self.drop_id, "support": self._support(item), "pose": pose}
        return {**out, "kind": self.kind} if item == "pallet" else out

    def _save(self, item: str | None) -> None:
        """``item`` as it is now; the other one stays as the file has it (S10-A's own pose is never written there)."""
        if item is not None:
            it = self.pallet if item == "pallet" else self.drop
            self._kept[item] = None if it is None else {k: it[k] for k in ("id", "kind", "support", "pose") if k in it}
            if it is not None and ("forks" in it or "gaps" in it):
                self._kept[item]["by"] = "forks"  # the camera's search width comes back with it
            if it is not None and it.get("no_camera"):
                self._kept[item]["no_camera"] = True
        self._kept[sp.PUT] = [dict(p) for p in self.put]
        self._kept[sp.STANDS] = [dict(p) for p in self.stands]
        if self._writer is not None:
            self._writer.put(self._kept)

    def names(self, pallet_id: str) -> bool:
        """The next pick's name, or one of a pallet put down earlier."""
        return pallet_id == self.pallet_id or any(p["id"] == pallet_id for p in self.put)

    # --- the heights it is picked from and put on (D9, raised drop 3) ---------------------------------------------
    def _lift_at(self, pick_m: float, drop_m: float):
        """That job's plan. ``RealLiftRefused`` when the lift cannot do it."""
        pair = (float(pick_m), float(drop_m))
        if pair not in self._lifts:
            if pair == (0.0, 0.0):
                self._lifts[pair] = rlp.RealLift()
            elif self._lift_in is None:
                raise rlp.RealLiftRefused(["lift_height_off"], {})
            else:
                self._lifts[pair] = self._lift_in.lift_for(*pair)
        return self._lifts[pair]

    def _height_why(self, *pairs) -> str | None:
        """Why one of those jobs cannot be done, or None. The pair in force is the run's own, judged already."""
        for pair in pairs:
            try:
                if pair != self._pair:
                    self._lift_at(*pair)
            except rlp.RealLiftRefused as err:
                return err.reasons[0]
        return None

    def _pick_at(self, pose, chosen: float) -> float:
        """The height a pallet placed there is picked from: where the one put down there was put, else the chosen."""
        near = None if pose is None else min(self.put, key=lambda p: math.dist(p["pose"][:2], pose[:2]), default=None)
        if near is None or math.dist(near["pose"][:2], pose[:2]) >= min(self.size) / 2:
            return chosen
        return float(near.get("surface_m", 0.0))

    def _set_heights(self, chosen: float, drop_m: float) -> None:
        """What the operator chose; the next ``_sync_put`` gives the loop the plan."""
        self.chosen, self.drop_m = float(chosen), float(drop_m)
        for support, height in zip(self.supports, (self.chosen, self.drop_m), strict=True):
            support.update(label=surface_label(height), surface_m=height)

    def _lift_plan(self, loop) -> bool:
        """Between missions: the loop has the plan of the job placed now, decided where the operator placed it -- the
        camera, which reads pallets on the floor, does not change it (Codex PR-7 round 2 P2-4). True when the pick's
        height is another than it was."""
        pair = (self._pick_at(self.pallet and self.pallet["pose"], self.chosen), self.drop_m)
        loop.core.lift_plan_spent = None  # the last mission's: the pallet it put down is told apart by its own height
        if pair == self._pair:
            return False
        if loop.raised_lift is not None:
            self._lifts.setdefault(self._pair, loop.raised_lift)  # the run's own, made at the start
        loop.set_pick_lift(self._lift_at(*pair))
        moved, self._pair = pair[0] != self._pair[0], pair
        return moved

    def _tell_height(self, loop, revision: int) -> None:
        """The next job's heights are others than the last placing's: their record row and warnings, and a new revision
        of the list though the spot is the same (Codex PR-7 round 2 P2-3: a HIL start names only that)."""
        if self._pair == self._told:
            return
        self._told = self._pair
        self._lift_told = list(loop.raised_lift.warnings) if any(self._pair) and loop.raised_lift is not None else []
        loop.record_pick_lift()
        if int(loop.core.targets.revision) == revision:
            loop.core.targets.picked_anew()

    def _keep_stands(self, put_down: bool) -> None:
        """The job's pallet left its spot, for the drop or by hand: what it stood on and, put down, what it stands on now
        stay on the site where the operator placed them (raised drop 2), until the operator takes one off the map. One
        recorded where either went says nothing any more."""
        if not rlp.RAISED_DROP:
            return
        for item, it, height in (("pallet", self.pallet, self._pair[0]), ("drop", self.drop, self.drop_m)):
            if it is None or (item == "drop" and not put_down):
                continue
            here = [p for p in self.stands if stands_on(p, it["pose"], self.size)]
            if item == "pallet" and any(p["surface_m"] == height for p in here):
                continue  # the very one an earlier job put it on
            self.stands = [p for p in self.stands if p not in here]
            if height > 0.0:
                depth, width = self.support_size[item]
                used = {p["id"] for p in self.stands}
                self.stands = self.stands + [{
                    "id": next(n for n in (f"support-{k}" for k in itertools.count(1)) if n not in used),
                    "pose": support_pose(it["pose"], self.size[0], depth), "surface_m": height,
                    "depth_m": depth, "width_m": width}]

    def _ahead_m(self, stand: dict, pallet) -> float:
        """How much of a recorded support's front sticks out before the face of the pallet on it, ``ENTRY_CUT_M`` at most."""
        x, y, yaw = (float(v) for v in stand["pose"])
        face = [float(pallet[k]) - self.size[0] / 2 * f(float(pallet[2])) for k, f in ((0, math.cos), (1, math.sin))]
        out = (face[0] - x) * math.cos(yaw) + (face[1] - y) * math.sin(yaw) + stand["depth_m"] / 2
        return min(max(out, 0.0), ENTRY_CUT_M, stand["depth_m"] / 2)

    def route_supports(self, loop):
        """The supports for the plans of the job placed now (raised drop 5): the two it uses and what earlier jobs left,
        one standing where the job's own is being that one, and the platforms drawn on the map. A pallet put up there
        earlier is picked off the very one it was put on, and one on a drawn platform stands on that as it was drawn.
        None: none."""
        own, out, drawn = [], [], self.platforms()[0]
        for item, it, height in (("pallet", self.pallet, self._pair[0]), ("drop", self.drop, self.drop_m)):
            if it is None or not height > 0.0:
                continue
            role = "pick" if item == "pallet" else "drop"
            shared = [k for k, s in enumerate(out) if s.height_m == height and stands_on(
                {"pose": (s.x_m, s.y_m, s.yaw_rad), "depth_m": s.depth_m, "width_m": s.width_m}, it["pose"], self.size)]
            own.append(it["pose"])
            if shared:  # put down on the very one it is picked off
                for k in shared:
                    out[k] = replace(out[k], role="pick+drop")
                continue
            under = [p for p in drawn if stands_on(p, it["pose"], self.size)]
            if item == "pallet" and not under:
                under = [p for p in self.stands if p["surface_m"] == height and stands_on(p, it["pose"], self.size)][:1]
            if not under:
                depth, width = self.support_size[item]
                under = [{"pose": support_pose(it["pose"], self.size[0], depth), "depth_m": depth, "width_m": width}]
            for k, p in enumerate(under):
                out.append(Support(f"{item}_support" if k == 0 else p["id"], *(float(v) for v in p["pose"]),
                                   float(p["depth_m"]), float(p["width_m"]), height, role,
                                   self._ahead_m(p, it["pose"]) if item == "pallet" else 0.0, may_go_on(p, it["pose"])))
        out += [Support(p["id"], *(float(v) for v in p["pose"]), float(p["depth_m"]), float(p["width_m"]),
                        float(p["surface_m"]), past=may_go_on(p)) for p in (*self.stands, *drawn)
                if not any(stands_on(p, at, self.size) for at in own)]
        if not out:
            return None
        plan = None if loop.raised_lift is None else loop.raised_lift.plan
        if self._lift_in is not None:
            rides = self._lift_in.rides_m(plan)
        else:
            rides = 0.0 if plan is None else float(plan.carry_command_m - plan.sag_loaded_m - plan.contact_offset_m)
        return SupportsOnRoute(tuple(out), rides, self.drop_m)

    def drop_overhang_m(self, pose) -> float | None:
        """How far the pallet put down at ``pose`` sticks out over the edge of the drop's support; None without one."""
        if self.drop is None or not self.drop_m > 0.0:
            return None
        depth, width = self.support_size["drop"]
        sx, sy, syaw = support_pose(self.drop["pose"], self.size[0], depth)
        x, y, yaw = (float(v) for v in pose)
        out = []
        for a in (-self.size[0] / 2, self.size[0] / 2):
            for b in (-self.size[1] / 2, self.size[1] / 2):
                dx, dy = x + a * math.cos(yaw) - b * math.sin(yaw) - sx, y + a * math.sin(yaw) + b * math.cos(yaw) - sy
                out += [abs(math.cos(syaw) * dx + math.sin(syaw) * dy) - depth / 2,
                        abs(-math.sin(syaw) * dx + math.cos(syaw) * dy) - width / 2]
        return max(0.0, *out)

    def _stand_height(self, put: dict) -> None:
        """One put down earlier stands on the support that is there, else on the floor (Codex #1004 P1)."""
        put.pop("surface_m", None)
        for p in self.stands:
            if stands_on(p, put["pose"], self.size):
                put["surface_m"] = p["surface_m"]

    def _told_anew(self, loop, moved: bool) -> None:
        """Without a new placing this pick's height became another (the placed pallet was the one put down earlier, and
        that one or its support is gone): as placed again where it is, a camera's registration dropped."""
        if moved and self.pallet is not None:
            self.place_pallet(loop, self.pallet["pose"])

    # --- the requests ------------------------------------------------------------------------------------------
    def request(self, loop, msg: dict) -> tuple:
        """``place``, after the loop's lease check: (refusal reason or None, the answer's fields)."""
        if loop.core.commands.status in loop.MISSION_ACTIVE:
            return self._drop_with_load(loop, msg)
        item, pose, how, found = msg["item"], msg.get("pose"), None, {}
        if not rlp.RAISED_DROP and (item == "support" or "support_m" in msg or (item == "drop" and msg.get("surface_m"))):
            return "unsupported", {}
        if item == "support":
            if all(p["id"] != msg["id"] for p in self.stands):
                return "unknown_support", {}
            was = self.stands, [dict(p) for p in self.put]
            gone = next(p for p in self.stands if p["id"] == msg["id"])
            self.stands = [p for p in self.stands if p is not gone]  # the operator took it away
            for p in self.put:
                if stands_on(gone, p["pose"], self.size):  # still on the map without it: on the floor there
                    self._stand_height(p)
            no_height = self._height_why((self._pick_at(self.pallet and self.pallet["pose"], self.chosen), self.drop_m))
            if no_height is not None:
                self.stands, self.put = was
                return no_height, {}
            self.rev += 1
            self._told_anew(loop, self._sync_put(loop))
            self._save(None)
            return None, {"placement_rev": self.rev, "targets_revision": int(loop.core.targets.revision)}
        if item == "pallet" and "pose" in msg and pose is None and any(p["id"] == msg["id"] for p in self.put):
            if "surface_m" in msg:
                return "unsupported", {}  # the height is the next pick's, not this one's
            self.put = [p for p in self.put if p["id"] != msg["id"]]  # the operator took it away
            self.rev += 1
            self._told_anew(loop, self._sync_put(loop))
            self._save(None)
            return None, {"placement_rev": self.rev, "targets_revision": int(loop.core.targets.revision)}
        if msg["id"] != (self.pallet_id if item == "pallet" else self.drop_id):
            return "unknown_pallet" if item == "pallet" else "unknown_destination", {}
        if msg.get("support", self._support(item)) != self._support(item) or msg.get("kind", self.kind) != self.kind:
            return "unsupported", {}  # another kind needs its own recognition and pocket height (D9)
        if "forks" in msg or "gaps" in msg:
            how = "forks" if "forks" in msg else "gaps"
            refused, found = self._measured(loop, msg)
            if refused is not None:
                return refused, {}
            pose = found["pose"]
        fields, height = {}, msg.get("surface_m")
        chosen, drop_m = self.chosen, self.drop_m
        if height is not None:
            chosen, drop_m = (float(height), drop_m) if item == "pallet" else (chosen, float(height))
            if loop.core.targets.pallets[self.pallet_id].state == "carried" and (item == "pallet" or drop_m != self.drop_m):
                return "pallet_not_registered", {}  # on the forks: the field recovery first
        at = pose if item == "pallet" else self.pallet and self.pallet["pose"]
        no_height = self._height_why((chosen, drop_m), (self._pick_at(at, chosen), drop_m))
        if no_height is not None:
            return no_height, {}
        self._set_heights(chosen, drop_m)  # before the placing: that one decides the next job's heights by them
        if height is not None:
            self._kept[sp.PICK_M if item == "pallet" else sp.DROP_M] = chosen if item == "pallet" else drop_m
        if "support_m" in msg:
            self.support_size[item] = [float(v) for v in msg["support_m"]]
            self._kept[sp.SIZES] = {**self._kept.get(sp.SIZES, {}), item: list(self.support_size[item])}
        self._first = item
        if item == "drop":
            self.place_drop(loop, pose)
        else:
            # on the forks the pose is the truck's own, nearer than a pick by hand: the taped search width
            why, fields = self.place_pallet(loop, pose, source="map" if how is None else "site",
                                            camera=msg.get("camera") is not False and how is None)
            if why is not None:
                return why, {}
            if how is not None:
                self.pallet[how] = found[how]
                fields = {**fields, "pose": list(self.pallet["pose"]), how: dict(found[how])}
        self._save(item)
        return None, {"placement_rev": self.rev, "targets_revision": int(loop.core.targets.revision), **fields}

    def _drop_with_load(self, loop, msg: dict) -> tuple:
        """In a mission only one placing goes: another drop on the floor for the pallet already on the forks, while the
        truck stands without a way to the one placed (docs/plans/2026-12-29-drop-place-moves.md)."""
        pose = msg.get("pose")
        if (msg["item"] != "drop" or msg["id"] != self.drop_id or pose is None or self._pair[1] > 0.0
                or {"surface_m", "support_m"} & set(msg) or not loop.core.move_drop(loop._t(int(loop.clock())), pose)):
            return "mission_active", {}
        self.drop = self._item("drop", pose)
        self.rev += 1
        self._set_drop(loop)
        self._save("drop")
        return None, {"placement_rev": self.rev, "targets_revision": int(loop.core.targets.revision)}

    def drop_offer(self, loop) -> dict | None:
        """The place shown for the drop that does not work: ``move`` / ``pose`` (None: none near by) and how near the map's
        nearest wall is to the pallet put where it was placed."""
        offer = loop.core.drop_offer_now()
        if offer is None or self.drop is None or self._pair[1] > 0.0:
            return None
        return {"move": offer["move"], "pose": offer["pose"], "wall_m": self._wall_m(self.drop["pose"])}

    def _wall_m(self, pose) -> float | None:
        grid = None if self.judge is None else self.judge.scene.get("occupancy")
        if grid is None:
            return None
        i, j = np.nonzero(grid.occupied)
        if not i.size:
            return None
        r, (x, y, yaw) = grid.resolution_m, pose
        dx, dy = grid.origin_x_m + (i + 0.5) * r - x, grid.origin_y_m + (j + 0.5) * r - y
        along = np.abs(dx * math.cos(yaw) + dy * math.sin(yaw)) - self.size[0] / 2
        aside = np.abs(-dx * math.sin(yaw) + dy * math.cos(yaw)) - self.size[1] / 2
        gap = np.hypot(np.maximum(along, 0.0), np.maximum(aside, 0.0)).min() - r / 2
        return round(max(float(gap), 0.0), 3)

    def register(self, loop, pallet_id: str, pose) -> tuple:
        """The numbers' own way (``pallet_register``): a placing too. Of one put down earlier they say where that one
        stands now, and it is the next pick there, off the floor (Codex PR-7 round 2 P1-2)."""
        put = next((p for p in self.put if p["id"] == pallet_id), None)
        if put is not None and loop.core.commands.status not in loop.MISSION_ACTIVE \
                and loop.core.targets.pallets[self.pallet_id].state != "carried":
            was, put["pose"] = dict(put), self._item("pallet", pose)["pose"]
            self._stand_height(put)  # moved by hand
            why, fields = self.request(loop, {"item": "pallet", "id": self.pallet_id, "pose": pose})
            if why is not None:
                put.clear()
                put.update(was)
            return why, fields
        return self.request(loop, {"item": "pallet", "id": self.pallet_id, "pose": pose})

    def _measured(self, loop, msg: dict) -> tuple:
        """The pallet's pose as the standing truck measures it: on its forks, or by the gaps before its pockets."""
        if "forks" in msg:
            return self._on_forks(loop, float(msg["forks"]["depth_m"]))
        return self._by_gaps(loop, {k: float(v) for k, v in msg["gaps"].items()})

    def _truck_stood(self, loop) -> tuple:
        """(refusal or None, the standing truck's map pose over the last seconds, what it came from)."""
        if loop.rear_in_map() is None:
            return "relocalize_required", {}
        if loop.still_since_ns is None:
            return ("slam_stale" if loop.stand_since_ns is not None else "not_still"), {}
        if not self._stood or self._stood[-1][0] - self._stood[0][0] < FORKS_STAND_S - 1e-6:
            return "stand_short", {}
        poses = [p for _, p in self._stood]
        (x, y, yaw), (spread_m, spread_rad) = median_pose(poses)
        last = poses[-1]  # the correction the truck takes as it starts to move: how far the place was still moving
        ahead = float(loop.core.geometry.axle_to_fork_tip_m)
        return None, {"truck": (x, y, yaw), "of": {
            "stood_s": round(self._stood[-1][0] - self._stood[0][0], 2),
            "spread_m": round(spread_m, 4), "spread_rad": round(spread_rad, 5),
            "moving_m": round(math.hypot(last[0] - x, last[1] - y)
                              + ahead * abs(math.remainder(last[2] - yaw, math.tau)), 4)}}

    def _on_forks(self, loop, depth_m: float) -> tuple:
        """The pallet a person set squarely on the standing truck's forks, ``depth_m`` in (plan 2026-12-17-register-on-
        forks): (refusal or None, its centre's map pose and what it came from). The truck is the ruler: a SLAM error that
        is the same here when the forks come back cancels."""
        refused, at = self._truck_stood(loop)
        if refused is not None:
            return refused, {}
        x, y, yaw = at["truck"]
        ahead = float(loop.core.geometry.axle_to_fork_tip_m) - depth_m + self.size[0] / 2
        return None, {"pose": [x + ahead * math.cos(yaw), y + ahead * math.sin(yaw), yaw],
                      "forks": {"depth_m": depth_m, **at["of"]}}

    def _by_gaps(self, loop, gaps: dict) -> tuple:
        """The placed pallet put where the gaps taped before its pockets say it stands (``gap_pose``)."""
        if self.pallet is None:
            return "pallet_not_registered", {}
        refused, at = self._truck_stood(loop)
        if refused is not None:
            return refused, {}
        tip = float(loop.core.geometry.axle_to_fork_tip_m)
        sides = {k: gaps[k] for k in ("left_m", "right_m")}
        of = {"depth_m": self.size[0], "tip_m": tip, "spacing_m": self.fork_spacing_m}
        if gap_pose(at["truck"], self.pallet["pose"], sides, **of)[1]["tip_to_face_m"] > GAP_NEAR_M:
            return "gaps_not_here", {}  # taped before the pockets, sent after the truck was pushed back
        pose, got = gap_pose(at["truck"], self.pallet["pose"], gaps, **of)
        if got["moved_m"] > GAP_WARN_M:
            loop.warn(self._stood[-1][0], "gap_correction_far", {**got, "of_m": GAP_WARN_M}, key=("gaps", self.rev))
        return None, {"pose": pose, "gaps": {**gaps, **got, **at["of"]}}

    def _stand(self, loop, t: float) -> None:
        """The map poses of the stand going on, the newest ``FORKS_WINDOW_S``, on the newest correction (what the
        tracker keeps back at a stand is taken once the truck moves)."""
        rear = loop.rear_received()
        if rear is None or loop.still_since_ns is None or loop.still_since_ns != self._stood_of:
            self._stood.clear()
        self._stood_of = loop.still_since_ns
        if rear is not None and loop.still_since_ns is not None:
            self._stood.append((float(t), tuple(float(v) for v in rear)))
            while self._stood[-1][0] - self._stood[0][0] > FORKS_WINDOW_S:
                self._stood.popleft()

    def place_pallet(self, loop, pose, *, source: str = "map", camera: bool = True) -> tuple:
        """The pallet put at ``pose`` (None: taken off the map) and registered there: the range, what was seen under
        the old one, the B way round and the start confirmation go in the same tick (plan 4). ``camera`` False: the job
        goes by the place on the map alone (the operator's choice, or measured on the forks and at the pockets)."""
        from forklift_core.live.real_assembly import register_pallet

        core, pid, rec = loop.core, self.pallet_id, loop.recognition
        if core.targets.pallets[pid].state == "carried":
            return "pallet_not_registered", {}  # on the forks: the field recovery first
        ranges, revision = None if rec is None else rec.s.ranges, int(core.targets.revision)
        if pose is None:
            core.targets.take_off(pid)
            self.pallet = None
            if ranges is not None:
                ranges.clear(pid)
        else:
            self.pallet = self._item("pallet", pose)
            if not camera:
                self.pallet["no_camera"] = True
            core.targets.place_again(pid)
            register_pallet(core, pid, self.pallet["pose"])
            if ranges is not None:
                ranges.place(pid, self.pallet["pose"], source=source)
        self._putting = None
        self.rev += 1
        self._sync_put(loop)
        self._tell_height(loop, revision)
        loop.check_pallet_pose = None if self.pallet is None else tuple(self.pallet["pose"])  # D6: the reference now
        self._reckon(loop)
        if rec is not None:
            rec.placement_changed(pid)
        core.b_preview = None
        if loop.operator_start is not None:
            loop.operator_start.void("placed")
        if self.pallet is None:
            loop.drop_registration(pid)
            return None, {}
        return None, {**self._register(loop)}

    # --- what was put down before (D8) --------------------------------------------------------------------------
    def _is_pick(self, put: dict) -> bool:
        """The placed pallet is this very one: the nearest to where the camera registered it, else to where it was
        placed. One at most -- the one beside it stays an obstacle (Codex PR-6 round 2 P1-1)."""
        if self.pallet is None:
            return False
        at = (self._seen or self.pallet["pose"])[:2]
        near = min(self.put, key=lambda p: math.dist(p["pose"][:2], at), default=None)
        return near is put and math.dist(put["pose"][:2], at) < min(self.size) / 2

    def _camera_pose(self, loop) -> list | None:
        seen = loop.core.targets.pallets[self.pallet_id].pose
        if self.pallet is None or seen is None or loop.registration_stage(self.pallet_id) not in ("B", "C"):
            return None
        return [seen.x_m, seen.y_m, seen.yaw_rad]

    def _over(self, put: dict, pose, less_m: float = 0.0) -> bool:
        half = (self.size[0] / 2 - less_m - 1e-6, self.size[1] / 2 - less_m - 1e-6)  # (side by side, touching: apart)
        return bool(obb_overlap([put["pose"][:2]], half, [put["pose"][2]], pose[:2], half, pose[2])[0])

    def _in_drop(self, put: dict) -> bool:
        """The drop lies over it. With the next pallet placed that says it is not there any more (the page says so)."""
        return self.drop is not None and not self._is_pick(put) and self._over(put, self.drop["pose"])

    def _gone(self, put: dict) -> str | None:
        """Why one remembered cannot stand there still (docs/plans/2026-12-29-old-put-down.md): the camera reads the placed
        pallet where the two would overlap (a tap is 10-20 cm off: it says nothing of that); or the site has no more than the
        placed one and those put down after it. Kept in ``put`` until the pick is carried off: a tap may be taken back."""
        if self.pallet is None or self._is_pick(put):
            return None
        there = lambda p: self._read is not None and self._over(p, self._read, TOUCH_M)  # noqa: E731
        if there(put):
            return "another_there"
        if self.on_site is not None:  # one read over the pick is the pick, moved: not one more of the site's
            after = [p for p in self.put[self.put.index(put) + 1:] if not self._is_pick(p) and not there(p)]
            if len(after) >= self.on_site - 1:
                return "no_more_on_site"
        return None

    def _sync_put(self, loop) -> bool:
        """The list's entries of the pallets put down: one that is the pick itself, or lies where the next goes, has no
        place there. The placed pallet's registration goes on over the list's new revision. True when this pick's height
        is another than it was (D9)."""
        tb, was = loop.core.targets, int(loop.core.targets.revision)
        if self._synced == (self.rev, was, loop.register_serial):
            return False  # each tick between missions: nothing moved
        self._seen = self._camera_pose(loop)
        tapped = loop.recognition is not None and loop.recognition.from_map(self.pallet_id)
        self._read = None if tapped else self._seen
        moved = self._lift_plan(loop)
        own = tb.pallets[self.pallet_id]
        gone = {p["id"]: why for p in self.put if (why := self._gone(p)) is not None}
        self.under = {p["id"]: "pallet" if self._is_pick(p) else "gone" if p["id"] in gone
                      else "drop" if self.pallet is not None and self._in_drop(p) else None for p in self.put}
        self._tell_gone += [{"id": k, "why": why} for k, why in gone.items() if k not in self._told_gone]
        self._told_gone |= set(gone)
        want = {}
        for p in self.put:
            here = (own.state == "delivered" and own.pose is not None
                    and math.dist((own.pose.x_m, own.pose.y_m), p["pose"][:2]) < min(self.size) / 2)
            if not here and self.under[p["id"]] is None:  # ``here``: the run's own name says it until the next pick
                want[p["id"]] = Pose(*p["pose"])
        for name in [k for k in tb.pallets if k in self._listed and k not in want]:
            tb.take_off(name)
        for name, pose in want.items():
            if name not in tb.pallets:
                tb.add_pallet(name, own.kind, pose, depth_m=self.size[0], width_m=self.size[1])
                self._listed.add(name)
            if tb.pallets[name].pose != pose or tb.pallets[name].state != "delivered":
                tb.put_down(name, pose, uncertainty_m=0.0)  # only a real overlap keeps the next drop off it
        if int(tb.revision) != was:
            loop.carry_registration(self.pallet_id, was)
        self._synced = (self.rev, int(tb.revision), loop.register_serial)
        return moved

    def _reckon(self, loop) -> None:
        """The submit's run-time margin for what is placed now (D7)."""
        if loop.mission_budget_of is not None and self.pallet is not None and self.drop is not None:
            loop.mission_time_budget_s = float(loop.mission_budget_of(self.pallet["pose"], self.drop["pose"]))

    def _register(self, loop) -> dict:
        """The placed pallet's own registration on the targets' revision of now: the way to where the camera reads it
        (docs/plans/2026-12-25-one-press-camera.md), or A, the whole job from the map alone, while that cannot be."""
        core, pid = loop.core, self.pallet_id
        self._asked_map = None
        fields = self._register_from_map(loop)
        if fields is not None:
            return fields
        fields = loop._issue_registration(pid, int(core.targets.revision), tuple(self.pallet["pose"]))  # noqa: SLF001
        self.pallet["register_serial"] = fields["register_serial"]
        if loop.recognition is not None:
            loop.recognition.note_origin(pid, "A", fields["register_serial"], fields["targets_revision"])
        return fields

    def _register_from_map(self, loop, pose=None, *, again: bool = False, near=None) -> dict | None:
        """None: not now (the truck moves, no camera yet) or not this pallet (without the camera, above the floor)."""
        if self.pallet.get("no_camera") or not loop.goes_on_open() or loop._raised_pick():  # noqa: SLF001
            return None
        why, fields = loop.register_from_map(self.pallet_id, tuple(pose or self.pallet["pose"]), again=again,
                                             **({} if near is None else {"near": near}))
        if why is not None:
            return None
        self.pallet["register_serial"] = fields["register_serial"]
        return fields

    ASK_MAP_S = 0.5  # the camera is asked for again this often while the placed pallet has no way to it

    def _from_map_again(self, loop, t: float) -> None:
        """Between missions: a pallet still registered as placed, or whose way to the camera started from where the truck
        no longer stands, is registered from where it stands now. Not while a stand in front of the pallet is kept."""
        if (self.pallet is None or loop.core.targets.pallets[self.pallet_id].state != "available"
                or not loop.map_registration_due(self.pallet_id)
                or (self._asked_map is not None and t - self._asked_map < self.ASK_MAP_S)):
            return
        self._asked_map = float(t)
        self.register_from_here(loop)

    def register_from_here(self, loop, pose=None, near=None) -> dict | None:
        """At ``pose``, else where the camera last had it, if it did. ``near``: its outline as read from near."""
        return self._register_from_map(loop, pose or self._camera_pose(loop), again=True, near=near)

    def place_drop(self, loop, pose) -> None:
        """The drop put at ``pose`` (None: taken off). The pallet's registration, B / C included, stays: it carries the
        list's new revision, and the start is confirmed again (plan D3)."""
        revision = int(loop.core.targets.revision)
        self.drop = None if pose is None else self._item("drop", pose)
        self.rev += 1
        self._set_drop(loop)
        self._sync_put(loop)
        was = int(loop.core.targets.revision)
        self._tell_height(loop, revision)
        if int(loop.core.targets.revision) != was:
            loop.carry_registration(self.pallet_id, was)
        self._reckon(loop)
        if loop.operator_start is not None:
            loop.operator_start.void("placed")
        loop.go_ends("drop_changed")

    def _set_drop(self, loop) -> None:
        tb, was = loop.core.targets, int(loop.core.targets.revision)
        if tb.set_destination(self.drop_id, None if self.drop is None else Pose(*self.drop["pose"])):
            loop.carry_registration(self.pallet_id, was)

    # --- the run ----------------------------------------------------------------------------------------------
    def restore(self, loop) -> None:
        """Before the first tick: the placement the last run on this map left, else S10-A's own (a ``null`` in the file
        is a spot taken off, not one never placed)."""
        saved = self._saved
        chosen, drop_m, bad = saved.get(sp.PICK_M, self.chosen), saved.get(sp.DROP_M, self.drop_m), {}
        for item, key in (("pallet", sp.PICK_M), ("drop", sp.DROP_M)):
            why = self._height_why((chosen, 0.0) if item == "pallet" else (0.0, drop_m)) if key in saved else None
            if why is not None:
                # what stands there is at a height this run's lift does not do: its spot is not used from another one
                bad[item] = (saved[key], why)
                chosen, drop_m = (self.chosen, drop_m) if item == "pallet" else (chosen, self.drop_m)
                self._kept.pop(key)
        if (why := self._height_why((chosen, drop_m))) is not None:  # each alone, not the two together
            bad = {"pallet": (chosen, why), "drop": (drop_m, why)}
            chosen, drop_m = self.chosen, self.drop_m
        on_put = self._pick_at(saved.get("pallet") and saved["pallet"]["pose"], chosen)
        if "pallet" not in bad and (why := self._height_why((on_put, drop_m))) is not None:
            bad["pallet"] = (on_put, why)
        self._set_heights(chosen, drop_m)
        for item in bad:
            saved[item] = self._kept[item] = None
        if bad:
            self._warn_due = "placements_height_unusable:" + ", ".join(f"{h:.3f} m: {why}" for h, why in bad.values())
        pallet = saved["pallet"] and saved["pallet"]["pose"] if "pallet" in saved else self._site_pose
        if "drop" in saved:
            self.place_drop(loop, saved["drop"] and saved["drop"]["pose"])
        if pallet is None:
            self.place_pallet(loop, None)
        else:
            kept = saved.get("pallet") or {}
            by_hand = "pallet" in saved and kept.get("by") != "forks"
            self.place_pallet(loop, pallet, source="map" if by_hand else "site",
                              camera=not (kept.get("no_camera") or kept.get("by") == "forks"))
        self._lift_told = None  # the session's start tells it
        for item, it in (("pallet", self.pallet), ("drop", self.drop)):
            if it is not None and item in saved:
                it["restored"] = True  # put there in an earlier run: the page says so until it is placed again

    def note(self, loop) -> None:
        """Each tick before the ended mission is collected (the collection resets the mission's own facts, and an end on
        the answering tick would lose them): the pallet the mission put down leaves its spot, its place kept."""
        core = loop.core
        if core.mission_kind == "B" or not self._is_put_down(core):
            return
        at = core.placed_pose_now()
        if at is not None:
            pose = [float(v) for v in at]
        else:
            pose = None if self.drop is None else list(self.drop["pose"])
        if self.pallet is not None:
            self._leave(pose)
        elif self._putting is not None and pose is not None:
            for p in self.put:
                if p["id"] == self._putting:
                    p["pose"] = pose

    def _leave(self, pose=None) -> None:
        """Where the pallet stood is empty now, whatever the mission's end; ``pose``: where it stands since. Both go into
        the file at once (a signal on the way home ends the run without another tick, Codex PR-6 round 1 P2-6)."""
        self._keep_stands(put_down=pose is not None)
        # carried off from where it had been put; one that cannot have been there goes with it
        self.put = [p for p in self.put if not self._is_pick(p) and self._gone(p) is None]
        if pose is not None:
            used = {p["id"] for p in self.put} | self._listed
            self._putting = next(n for n in (f"{self.pallet_id}-{k}" for k in itertools.count(2)) if n not in used)
            self.put = [p for p in self.put if not self._in_drop(p)][-(sp.PUT_MAX - 1):] \
                + [{"id": self._putting, "pose": list(pose), **({"surface_m": self.drop_m} if self.drop_m > 0.0 else {})}]
        self.pallet = None
        self.rev += 1
        self._save("pallet")

    def tick(self, loop, t: float) -> None:
        """Once a tick, before ``real_status``: a pallet taken off the forks by hand leaves the map, and after a mission
        the placed spots are what the list says again."""
        self._stand(loop, t)
        if self.pallet is not None and loop.core.targets.pallets[self.pallet_id].state in ("delivered", "unlocated"):
            self._leave()
        if loop.core.commands.status not in loop.MISSION_ACTIVE:
            if self._putting is not None:
                self._deliver(loop)
            self._follow(loop)
            self._from_map_again(loop, t)
        warning = self._warn_due or (None if self._writer is None else self._writer.warning)
        self._warn_due = None
        if warning is not None and warning != self._warned:
            self._warned = warning
            loop.warn(t, warning.split(":", 1)[0], {"detail": warning}, key="placements")
        drawn = self.platforms()[1]
        if drawn is not None:  # driven without them, and told
            loop.warn(t, "platforms_unreadable", {"detail": drawn}, key="platforms")
        gone, self._tell_gone = self._tell_gone, []
        for w in gone:
            loop.warn(t, "put_down_gone", w, key=w["id"])
        told, self._lift_told = self._lift_told, None
        for w in told or ():
            loop.warn(t, w["kind"], {k: v for k, v in w.items() if k != "kind"}, key=("lift", self.rev))
        if self.judge is not None:
            self._judge(loop, t)

    def _judge(self, loop, t: float) -> None:
        pallet = self.pallet and self.pallet["pose"]
        pallet = self._camera_pose(loop) or pallet
        self.judge.tick(rev=self.rev, first=self._first, truck=loop.rear_in_map(),
                        spots={"pallet": pallet, "drop": self.drop and self.drop["pose"]},
                        idle=loop.core.commands.status not in loop.MISSION_ACTIVE,
                        standing=loop.stand_since_ns is not None,
                        put=[(p["id"], p["pose"]) for p in self.put if self.under.get(p["id"]) is None],
                        supports=self.route_supports(loop))
        why, self.judge.failure = self.judge.failure, None
        if why is not None:
            loop.warn(t, "placement_check_failed", {"detail": why[1], "rev": why[0]}, key=("placement_check", why[0]))

    @staticmethod
    def _is_put_down(core) -> bool:
        """Whether the adopted mission's pallet stands at the drop: the operator's ``settled``, or a phase past it."""
        ms, settled, cmds = core.ms, getattr(core, "settled_at", None), core.commands
        if cmds.adopted_id is None or cmds.adopted_id != cmds.mission_id:
            return False  # before the adoption, or after the collection, the phase is the last mission's
        return ms.phase in PUT_DOWN or (ms.phase == "lower" and settled is not None
                                        and float(settled) >= float(ms.phase_started))

    def _deliver(self, loop) -> None:
        """The ended mission's pallet where it was put down. The list follows the lift only at a mission's end here, so
        it has the pallet at its old spot still, or on the forks (an end while the withdraw is being planned)."""
        tb, pid = loop.core.targets, self.pallet_id
        pose = next(p["pose"] for p in self.put if p["id"] == self._putting)
        self._putting = None
        if tb.pallets[pid].state in ("available", "carried"):
            tb.carried(pid)
            tb.put_down(pid, Pose(*pose))
        self.rev += 1
        self._sync_put(loop)
        self._save(None)
        loop.drop_registration(pid)

    def _follow(self, loop) -> None:
        """A mission's end (a release, a docked destination) moved the list on: the operator's spots are the map's, so
        they are written back, and the placed pallet is registered again on the revision of now."""
        tb = loop.core.targets
        self._set_drop(loop)
        self._told_anew(loop, self._sync_put(loop))
        if (self.pallet is None or tb.pallets[self.pallet_id].state != "available"
                or loop.registration_stage(self.pallet_id) != "A"):
            return  # on the forks it has no spot; the camera's registration is judged by its own rules
        at, want = tb.pallets[self.pallet_id].pose, Pose(*self.pallet["pose"])
        if at != want or loop.registration_revision() != int(tb.revision):
            from forklift_core.live.real_assembly import register_pallet

            register_pallet(loop.core, self.pallet_id, self.pallet["pose"])
            self._register(loop)

    def close(self) -> bool:
        """Whether the file's writer ended, the last state written."""
        if self.put != self._kept.get(sp.PUT, []):
            self._save(None)  # moved by a correction since its settled answer (Codex PR-6 round 2 P1-2)
        if self.judge is not None:
            self.judge.close()
        return self._writer is None or self._writer.close()

    # --- real_status -------------------------------------------------------------------------------------------
    def view(self, *, start_bypass=(), camera_missing: bool = False) -> dict:
        depth, width = self.size
        return {"rev": self.rev, "pallet_id": self.pallet_id, "drop_id": self.drop_id, "default_kind": self.kind,
                "fork_spacing_m": self.fork_spacing_m,
                "kinds": [{"id": self.kind, "label": KIND_TEXT.get(self.kind, self.kind), "depth_m": depth,
                           "width_m": width, "support": self._support("pallet")}],
                "supports": [dict(s) for s in self.supports],
                # D9: the height chosen, this pick's own (the floor for one put down earlier), the highest there is
                "pick_height": {"chosen_m": self.chosen, "now_m": self._pair[0], "max_m": self._max_pick,
                                "off": self._lift_off},
                # raised drop 3: the same of the drop (0 the highest: the floor only), the supports' sizes, what stands there
                "drop_height": {"chosen_m": self.drop_m, "max_m": self._max_drop, "off": self._lift_off},
                "support_size": {k: list(v) for k, v in self.support_size.items()},
                "stands": [dict(p) for p in self.stands] if rlp.RAISED_DROP else [],
                "pallet": None if self.pallet is None else dict(self.pallet),
                "drop": None if self.drop is None else dict(self.drop),
                # D8: what was put down before; ``under``: the placed item that lies over it, or ``gone`` (``_gone``)
                "put_down": [{**p, "under": self.under.get(p["id"])} for p in self.put],
                # what a start without the camera needs on first (plan D5): the page turns it on, then confirms
                "start_bypass": list(start_bypass),
                # a run that goes in by the camera has none: the pallet's spot alone only when the person says so
                "camera_missing": bool(camera_missing and self.pallet is not None and not self.pallet.get("no_camera")),
                "check": None if self.judge is None else self.judge.check}

    def map_view(self, rear) -> dict:
        """``rear``: the rear-axle pose in the map, or None while the truck's place is not known."""
        return {"pose": None if rear is None else dict(zip(("x_m", "y_m", "yaw_rad"), (float(v) for v in rear), strict=True)),
                "site_map": None if self.site_map is None else dict(self.site_map)}


def make_placement(cfg, *, bundle_root=None, map_id: str | None = None, judge=None, fork_spacing_m=None,
                   lift_inputs=None, lift_off=None, on_site=None) -> MapPlacement:
    """The run's placement from its S10-A settings and, with a bundle root, the file the last run on this map left."""
    from forklift_core.live import real_autonomy as ra

    saved, warning, writer = {}, None, None
    if bundle_root is not None and map_id:
        saved, warning = sp.read_placements(bundle_root, map_id)
        writer = sp.PlacementWriter(bundle_root, map_id)
    placement = MapPlacement(pallet_id=cfg.pallet_id, drop_id=cfg.destination_id, kind=cfg.pallet_kind,
                             size=(cfg.pallet_depth_m, cfg.pallet_width_m),
                             pick_surface_m=ra.surface_value(cfg.pallet_surface_m) or 0.0,
                             drop_surface_m=ra.surface_value(cfg.destination_surface_m) or 0.0,
                             drop_pose=cfg.destination, site_pose=cfg.check_pallet_pose, writer=writer, saved=saved,
                             warning=warning, judge=judge, fork_spacing_m=fork_spacing_m, lift_inputs=lift_inputs,
                             lift_off=lift_off, on_site=on_site)
    if bundle_root is not None and map_id:
        placement.platforms = DrawnPlatforms(bundle_root, map_id)
    return placement
