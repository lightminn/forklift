"""The operator's placement on a real run (docs/plans/2026-12-17-map-placement.md D1-D3, D6): where the pallet stands
and where it goes, put on the survey map while the run goes on.

S10-A is not touched: its bytes stay bound to the registration. A placed pallet is a registration like any other (the
targets book, a new serial, the recognition range placed again), a placed drop moves the planning destination. Every
call runs in the loop's own tick; only the file is written elsewhere (``site_placements.PlacementWriter``).
"""

from __future__ import annotations

import itertools
import math

from forklift_core.live import site_placements as sp
from forklift_core.localization.slam_pose import compose
from forklift_core.mission.targets import Pose
from forklift_core.safety.pallet_permit import obb_overlap

ITEMS = ("pallet", "drop")
# the phases of a mission whose pallet stands at the drop (``MissionCore.refresh_targets``)
PUT_DOWN = ("withdraw", "settle", "return_home", "home_settle", "complete")
KIND_TEXT = {"bundled": "기본 제공 팔레트", "epal6": "유로 팔레트 EPAL 6", "t11_06": "T11 0.6배"}


def surface_label(surface_m: float) -> str:
    return "바닥" if surface_m == 0.0 else f"받침 {surface_m * 100:.0f} cm"


class MapPlacement:
    """What is placed now, the ``place`` request and what ``real_status`` says of it. ``kind`` / ``size`` / the two
    drop's height are the run's own. The pick's height is chosen here (plan D9): ``chosen`` is the operator's, and what
    this pick uses is the core's ``_raised_plan`` -- the floor for a pallet an earlier mission put down."""

    def __init__(self, *, pallet_id: str, drop_id: str, kind: str, size: tuple, pick_surface_m: float,
                 drop_surface_m: float, drop_pose, site_pose=None, writer=None, saved=None, warning: str | None = None,
                 judge=None, lift_inputs=None, lift_off: str | None = None):
        self.pallet_id, self.drop_id, self.kind = str(pallet_id), str(drop_id), str(kind)
        self.size = (float(size[0]), float(size[1]))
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
        self._synced = None  # (rev, the list's revision) it was last brought in line with
        self._listed: set = set()  # their names the list has had (never used for another)
        self._spent = None  # the raised lift plan's use, while another pallet than the one put down is the pick
        self._putting: str | None = None  # the one of ``put`` the running mission put down, until the list has it
        self._seen: list | None = None  # where the camera's registration has the placed pallet, else None
        self._warn_due, self._warned = warning, None
        self.chosen, self._lift_in, self._lift_off = float(pick_surface_m), lift_inputs, lift_off
        self._max_pick = 0.0 if lift_inputs is None else lift_inputs.max_pick_m()
        self._raised_now = 0.0  # this pick's height
        self._told_m = float(pick_surface_m)  # the one the record, the warnings and the registration were last made for
        self._lift_told: list | None = None  # a newly chosen plan's warnings, for the next tick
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
        self._kept[sp.PUT] = [dict(p) for p in self.put]
        if self._writer is not None:
            self._writer.put(self._kept)

    def names(self, pallet_id: str) -> bool:
        """The next pick's name, or one of a pallet put down earlier."""
        return pallet_id == self.pallet_id or any(p["id"] == pallet_id for p in self.put)

    # --- the height it is picked from (D9) -----------------------------------------------------------------------
    def _height_why(self, surface_m: float) -> str | None:
        """Why the next pallet cannot be picked from that height, or None."""
        return "lift_height_off" if self._lift_in is None else self._lift_in.refusal(surface_m)

    def _choose(self, loop, surface_m: float) -> None:
        lift = self._lift_in.lift_for(surface_m)
        self.chosen = float(surface_m)
        self.supports[0].update(label=surface_label(self.chosen), surface_m=self.chosen)
        loop.set_pick_lift(lift)

    def _tell_height(self, loop, revision: int) -> None:
        """This pick's height is another than the last placing's: its record row and warnings, and a new revision of
        the list though the spot is the same (Codex PR-7 round 2 P2-3: a HIL start names only that)."""
        if self._raised_now == self._told_m:
            return
        self._told_m = self._raised_now
        self._lift_told = list(loop.raised_lift.warnings) if self._raised_now and loop.raised_lift is not None else []
        loop.record_pick_lift()
        if int(loop.core.targets.revision) == revision:
            loop.core.targets.picked_anew()

    def _told_anew(self, loop, moved: bool) -> None:
        """Without a new placing this pick's height became another (the placed pallet was the one put down earlier, on
        the floor, and that one is gone): as placed again where it is, a camera's registration dropped."""
        if moved and self.pallet is not None:
            self.place_pallet(loop, self.pallet["pose"])

    # --- the requests ------------------------------------------------------------------------------------------
    def request(self, loop, msg: dict) -> tuple:
        """``place``, after the loop's lease check: (refusal reason or None, the answer's fields)."""
        if loop.core.commands.status in loop.MISSION_ACTIVE:
            return "mission_active", {}
        item, pose = msg["item"], msg["pose"]
        if item == "pallet" and pose is None and any(p["id"] == msg["id"] for p in self.put):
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
        fields, height = {}, msg.get("surface_m")
        if item == "drop" and height is not None and float(height) != 0.0:
            return "unsupported", {}  # 17-a2
        if item == "pallet":
            if height is not None and loop.core.targets.pallets[self.pallet_id].state == "carried":
                return "pallet_not_registered", {}  # on the forks: the field recovery first
            if height is not None and float(height) != self.chosen:
                no_height = self._height_why(float(height))
                if no_height is not None:
                    return no_height, {}
                self._choose(loop, float(height))  # before the placing: that one decides this pick's height by it
            if height is not None:
                self._kept[sp.PICK_M] = self.chosen
        self._first = item
        if item == "drop":
            self.place_drop(loop, pose)
        else:
            why, fields = self.place_pallet(loop, pose)
            if why is not None:
                return why, {}
        self._save(item)
        return None, {"placement_rev": self.rev, "targets_revision": int(loop.core.targets.revision), **fields}

    def register(self, loop, pallet_id: str, pose) -> tuple:
        """The numbers' own way (``pallet_register``): a placing too. Of one put down earlier they say where that one
        stands now, and it is the next pick there, off the floor (Codex PR-7 round 2 P1-2)."""
        put = next((p for p in self.put if p["id"] == pallet_id), None)
        if put is not None and loop.core.commands.status not in loop.MISSION_ACTIVE \
                and loop.core.targets.pallets[self.pallet_id].state != "carried":
            put["pose"] = self._item("pallet", pose)["pose"]
        return self.request(loop, {"item": "pallet", "id": self.pallet_id, "pose": pose})

    def place_pallet(self, loop, pose, *, source: str = "map") -> tuple:
        """The pallet put at ``pose`` (None: taken off the map) and registered there: the range, what was seen under
        the old one, the B way round and the start confirmation go in the same tick (plan 4)."""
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

    def _in_drop(self, put: dict) -> bool:
        """The drop lies over it. With the next pallet placed that says it is not there any more (the page says so)."""
        half = (self.size[0] / 2, self.size[1] / 2)
        return self.drop is not None and not self._is_pick(put) and bool(obb_overlap(
            [put["pose"][:2]], half, [put["pose"][2]], self.drop["pose"][:2], half, self.drop["pose"][2])[0])

    def _sync_put(self, loop) -> bool:
        """The list's entries of the pallets put down: one that is the pick itself, or lies where the next goes, has no
        place there. The placed pallet's registration goes on over the list's new revision. True when this pick's height
        is another than it was (D9)."""
        tb, was = loop.core.targets, int(loop.core.targets.revision)
        if self._synced == (self.rev, was):
            return False  # each tick between missions: nothing moved
        self._seen = self._camera_pose(loop)
        self._lift_plan(loop.core)
        plan = loop.core._raised_plan()  # noqa: SLF001
        height = 0.0 if plan is None else float(getattr(plan, "pick_m", 0.0))
        moved, self._raised_now = height != self._raised_now, height
        own = tb.pallets[self.pallet_id]
        self.under = {p["id"]: "pallet" if self._is_pick(p) else "drop" if self.pallet is not None and self._in_drop(p)
                      else None for p in self.put}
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
        self._synced = (self.rev, int(tb.revision))
        return moved

    def _lift_plan(self, core) -> None:
        """A raised pick's plan is used once, for the pallet now on the floor: another pallet stands on the support
        again; that one placed again does not."""
        self._spent = getattr(core, "lift_plan_spent", None) or self._spent
        plan = getattr(core.options, "lift_plan", None)
        if self._spent is None and (plan is None or plan.floor):
            return
        # decided where the operator placed it: the camera, which reads pallets on the floor, does not make it a raised
        # one afterwards (Codex PR-7 round 2 P2-4)
        again = self.pallet is not None and any(
            math.dist(p["pose"][:2], self.pallet["pose"][:2]) < min(self.size) / 2 for p in self.put)
        # one an earlier run put down too (Codex PR-6 round 1 P1-3)
        core.lift_plan_spent = (self._spent or {"time_s": 0.0, "mission_id": None}) if again else None

    def _reckon(self, loop) -> None:
        """The submit's run-time margin for what is placed now (D7)."""
        if loop.mission_budget_of is not None and self.pallet is not None and self.drop is not None:
            loop.mission_time_budget_s = float(loop.mission_budget_of(self.pallet["pose"], self.drop["pose"]))

    def _register(self, loop) -> dict:
        """The placed pallet's own (A) registration on the targets' revision of now."""
        core, pid = loop.core, self.pallet_id
        fields = loop._issue_registration(pid, int(core.targets.revision), tuple(self.pallet["pose"]))  # noqa: SLF001
        self.pallet["register_serial"] = fields["register_serial"]
        if loop.recognition is not None:
            loop.recognition.note_origin(pid, "A", fields["register_serial"], fields["targets_revision"])
        return fields

    def place_drop(self, loop, pose) -> None:
        """The drop put at ``pose`` (None: taken off). The pallet's registration, B / C included, stays: it carries the
        list's new revision, and the start is confirmed again (plan D3)."""
        self.drop = None if pose is None else self._item("drop", pose)
        self.rev += 1
        self._set_drop(loop)
        self._sync_put(loop)
        self._reckon(loop)
        if loop.operator_start is not None:
            loop.operator_start.void("placed")

    def _set_drop(self, loop) -> None:
        tb, was = loop.core.targets, int(loop.core.targets.revision)
        if tb.set_destination(self.drop_id, None if self.drop is None else Pose(*self.drop["pose"])):
            loop.carry_registration(self.pallet_id, was)

    # --- the run ----------------------------------------------------------------------------------------------
    def restore(self, loop) -> None:
        """Before the first tick: the placement the last run on this map left, else S10-A's own (a ``null`` in the file
        is a spot taken off, not one never placed)."""
        saved = self._saved
        if sp.PICK_M in saved and saved[sp.PICK_M] != self.chosen:
            why = self._height_why(saved[sp.PICK_M])
            if why is None:
                self._choose(loop, saved[sp.PICK_M])
            else:
                # what stands there is at a height this run cannot pick from: its spot is not picked from another one
                self._warn_due = f"placements_height_unusable:{saved[sp.PICK_M]:.3f} m: {why}"
                self._kept.pop(sp.PICK_M)
                saved["pallet"] = self._kept["pallet"] = None
        pallet = saved["pallet"] and saved["pallet"]["pose"] if "pallet" in saved else self._site_pose
        if "drop" in saved:
            self.place_drop(loop, saved["drop"] and saved["drop"]["pose"])
        if pallet is None:
            self.place_pallet(loop, None)
        else:
            self.place_pallet(loop, pallet, source="map" if "pallet" in saved else "site")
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
        at = getattr(core, "placed_pallet", None)
        if at is not None:  # kept in odometry: under the correction of now, as the return's own plans read it
            pose = [float(v) for v in compose(tuple(core._applied_now() or (0.0, 0.0, 0.0)),  # noqa: SLF001
                                              tuple(at["pose_odom"]))]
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
        self.put = [p for p in self.put if not self._is_pick(p)]  # carried off from where it had been put
        if pose is not None:
            used = {p["id"] for p in self.put} | self._listed
            self._putting = next(n for n in (f"{self.pallet_id}-{k}" for k in itertools.count(2)) if n not in used)
            self.put = [p for p in self.put if not self._in_drop(p)][-(sp.PUT_MAX - 1):] \
                + [{"id": self._putting, "pose": list(pose)}]
        self.pallet = None
        self.rev += 1
        self._save("pallet")

    def tick(self, loop, t: float) -> None:
        """Once a tick, before ``real_status``: a pallet taken off the forks by hand leaves the map, and after a mission
        the placed spots are what the list says again."""
        if self.pallet is not None and loop.core.targets.pallets[self.pallet_id].state in ("delivered", "unlocated"):
            self._leave()
        if loop.core.commands.status not in loop.MISSION_ACTIVE:
            if self._putting is not None:
                self._deliver(loop)
            self._follow(loop)
        warning = self._warn_due or (None if self._writer is None else self._writer.warning)
        self._warn_due = None
        if warning is not None and warning != self._warned:
            self._warned = warning
            loop.warn(t, warning.split(":", 1)[0], {"detail": warning}, key="placements")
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
                        put=[(p["id"], p["pose"]) for p in self.put if self.under.get(p["id"]) is None])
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
    def view(self, *, start_bypass=()) -> dict:
        depth, width = self.size
        return {"rev": self.rev, "pallet_id": self.pallet_id, "drop_id": self.drop_id, "default_kind": self.kind,
                "kinds": [{"id": self.kind, "label": KIND_TEXT.get(self.kind, self.kind), "depth_m": depth,
                           "width_m": width, "support": self._support("pallet")}],
                "supports": [dict(s) for s in self.supports],
                # D9: the height chosen, this pick's own (the floor for one put down earlier), the highest there is
                "pick_height": {"chosen_m": self.chosen, "now_m": self._raised_now, "max_m": self._max_pick,
                                "off": self._lift_off},
                "pallet": None if self.pallet is None else dict(self.pallet),
                "drop": None if self.drop is None else dict(self.drop),
                # D8: what was put down before; ``under``: the placed item that lies over it
                "put_down": [{**p, "under": self.under.get(p["id"])} for p in self.put],
                # what a start without the camera needs on first (plan D5): the page turns it on, then confirms
                "start_bypass": list(start_bypass), "check": None if self.judge is None else self.judge.check}

    def map_view(self, rear) -> dict:
        """``rear``: the rear-axle pose in the map, or None while the truck's place is not known."""
        return {"pose": None if rear is None else dict(zip(("x_m", "y_m", "yaw_rad"), (float(v) for v in rear), strict=True)),
                "site_map": None if self.site_map is None else dict(self.site_map)}


def make_placement(cfg, *, bundle_root=None, map_id: str | None = None, judge=None, lift_inputs=None,
                   lift_off=None) -> MapPlacement:
    """The run's placement from its S10-A settings and, with a bundle root, the file the last run on this map left."""
    from forklift_core.live import real_autonomy as ra

    saved, warning, writer = {}, None, None
    if bundle_root is not None and map_id:
        saved, warning = sp.read_placements(bundle_root, map_id)
        writer = sp.PlacementWriter(bundle_root, map_id)
    return MapPlacement(pallet_id=cfg.pallet_id, drop_id=cfg.destination_id, kind=cfg.pallet_kind,
                        size=(cfg.pallet_depth_m, cfg.pallet_width_m),
                        pick_surface_m=ra.surface_value(cfg.pallet_surface_m) or 0.0,
                        drop_surface_m=ra.surface_value(cfg.destination_surface_m) or 0.0,
                        drop_pose=cfg.destination, site_pose=cfg.check_pallet_pose, writer=writer, saved=saved,
                        warning=warning, judge=judge, lift_inputs=lift_inputs, lift_off=lift_off)
