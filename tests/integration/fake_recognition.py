"""TEST ONLY: the camera's readings for the operating HIL run with recognition on (C's relook;
docs/design/2026-12-22-c-relook-mission-path.md). Nothing here looks at pixels: ``FakeRing`` hands out frame times, and
the read puts one bundled pallet, fixed in the odometry frame, where the truck's own odometry -- the board model's
encoder counts -- says the lens is. So whether a C reads the pallet depends on where the truck really drove to:

- ``pallet``: its true centre (x, y, yaw) in odom; ``depth_m``: its deck depth;
- ``b_err_deg``: B reads the pallet turned this much less than it is (about its centre), C reads it as it is;
- ``b_off_m``: B reads it this far off, (along its own axis, aside): negative along, the pallet is farther than read;
- ``c_sure_m``: a C whose lens stands farther from the face than this reads it in ``c_far_frames`` of its frames only (the
  truck's camera, 2026-12-23: every frame at 0.52 and 0.66 m, 3 and 0 of 15 at 0.83 m), and says it does not see through
  the openings;
- ``deck``: the camera has the pallet while the forks go in, and steers;
- ``straight``: the file that keeps C's step forward straight (hwday_looks/straight_step) is there;
- ``c_says``: what every C read says of the openings however near (``bundled_decision``'s reasons; ``opening_blocked``
  marks them blocked).

- ``foot_looks``: the first so many C reads near enough see something before the openings (``opening_blocked``), the pallet turned by
  ``foot_turned_deg`` in them (23 looks at a covered front said 32 to 45 deg wrong, 2026-12-29);
- ``thing_looks``: the first so many C reads near enough show a thing in the left pocket, 5 cm in (``blade_way``);

- ``truth``: the mock day's world folder; the pallet and the truck are then where that world has them (``truth_now``,
  ``pallet_now``), not ``pallet`` and the wheels' odometry. Where several stand, each in the picture is read;
- ``drawn``: the camera draws what it sees -- the pallets, the floor and the boxes [x, y, half length, half width, yaw] in the
  pallets' frame that ``seen_now`` has at that moment (truck_scene.World) -- with the truck's own errors of depth (made_camera.py), and the run's own reader reads that; ``foot_looks`` and
  ``thing_looks`` are then drawn too, and none of ``b_err_deg`` ... ``c_says`` counts;
- ``no_depth``: a C's frames carry no depth ahead; else they show the pallet's true face there (``blade_way.ahead_cells``).

Everything after the read (the votes, the C window, the handoff, the plan, the gates) is the run's own."""

from __future__ import annotations

import json
import math
import os
import struct
import time
import types
from collections import Counter
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import truck_errors
import truck_scene
from forklift_core.perception import blade_way as bw

# of several pallets, those the lens has in its picture, seen from their entry side: the bearing of the middle of the face
# (the D435i's colour picture is 69 deg wide), how far, and how much turned
SEEN_RAD, SEEN_M, SEEN_TURN_RAD = math.radians(34.5), 3.5, math.radians(60.0)
BLADES_HALF_M = 0.25  # what stands this near the middle of the forks' way is ahead of them
MS = 1_000_000
PERIOD_NS, TAKE_NS = 33 * MS, 10 * MS  # 30 Hz; a frame's acquisition


def deck_err(lens_m):
    """(m along, rad) the deck read is off on the way in, the face ``lens_m`` before the lens. The truck, 2026-12-28: outside 0.42 m
    it read 10 to 16 mm nearer than inside 0.3 m; which of the two is true is not known (here the near one), nor is any error
    of its angle: ``FK_DECK_DEG`` asks what one would do."""
    return -0.013 * min(max((lens_m - 0.30) / 0.12, 0.0), 1.0), math.radians(float(os.environ.get("FK_DECK_DEG", "0")))


def ahead_cells(surface_x_m=None, depth=True):
    """``blade_way.ahead_cells`` of a frame that sees the floor ahead, and a surface ``surface_x_m`` before base_link's origin
    across the forks' way; ``depth`` False: no depth in any pixel."""
    c = np.zeros((3, bw.AHEAD_X, bw.AHEAD_Y), np.uint16)
    c[1] = 10
    if depth:
        c[2] = 10
        if surface_x_m is not None and 0 <= surface_x_m < bw.AHEAD_X * bw.CELL_M:
            c[0, int(surface_x_m / bw.CELL_M)] = 10
    return c


class FakeRing:
    """The owner's frame ring as ``real_recognition_feed.RingAdapter`` uses it: one camera token, never lost."""

    capacity, gap_ns = 64, 100 * MS
    depth_provisional_bound_ns = None

    def __init__(self, mount_record):
        self.mount_record, self._token = mount_record, ("fake-camera", 1)

    def window(self, t0_ns, t1_ns, n, now_ns, *, provisional_ok=False, min_n=None):
        k = math.ceil(t0_ns / PERIOD_NS)
        frames = []
        while k * PERIOD_NS + TAKE_NS <= min(t1_ns, now_ns) and len(frames) < n:
            frames.append({"t0_ns": k * PERIOD_NS, "t1_ns": k * PERIOD_NS + TAKE_NS})
            k += 1
        if not frames or len(frames) < (n if min_n is None else min_n):
            return None
        return SimpleNamespace(frames=frames, token=self._token, mount_record=self.mount_record)

    def still_valid(self, token, now_ns):
        return tuple(token) == self._token

    def still_valid_bounded(self, token, now_ns, horizon_ns=None):
        return self.still_valid(token, now_ns)

    def commit_if_valid(self, token, now_ns, commit):
        if not self.still_valid(token, now_ns):
            return False
        commit()
        return True


def install(cfg: dict) -> None:
    """The run's feed with these readings instead of ``bundled_decision.read_frame``'s, and no read children."""
    from forklift_core.live import read_pool, real_recognition_feed as feed, real_run
    from forklift_core.live.recognition_worker import base_pose, compose, inverse
    from forklift_core.live.fork_trial import NOMINAL_REAL_FORK
    from forklift_core.perception import bundled_decision as bd

    where: dict = {}
    made = real_run._real_recognition  # noqa: SLF001

    def keep_box(prep, owner, spec_pair, closers, clock, box, record_dir=None, **_):  # no deck to look at here
        where.update(box=box, rear_offset_m=float(prep.rear_offset_m))  # the loop is put in the box later
        got = made(prep, owner, spec_pair, closers, clock, box, record_dir)
        if cfg.get("deck"):
            got[0].setup.deck_look = Deck() if cfg["deck"] is True else DeckAsTheTrucks(cfg["deck"], int(cfg.get("looks_seed") or 0))
        if os.environ.get("FK_GOES_IN_ASIDE"):
            got[0].setup.goes_in_aside = Path(__file__)
        if cfg.get("straight"):
            got[0].setup.straight_step = Path(__file__)
        return got

    class Deck:
        """The camera on the pallet's deck while the forks go in (``feed.DeckLook``), steering: every tick, off as the truck's
        own were (``deck_err``)."""

        n = seen_n = 0

        def step(self, now_ns, face, tip_x_m, odom, rear_x_m, odom_ns):
            ((cx, cy, yaw), *_), rear = places()
            half = float(cfg["depth_m"]) / 2
            near = (cx - half * math.cos(yaw), cy - half * math.sin(yaw), yaw)
            x, y, turn = compose(inverse(rear), near)  # as the truck sees it
            along, more = deck_err(x - where["rear_offset_m"] - where["cam_x"])
            seen = (x + along, y, turn + more)
            side_true, (_, side, off) = compose(inverse(near), rear)[1], inverse(seen)
            self.seen, self.n = (side, math.remainder(off, math.tau)), self.n + 1
            self.seen_n += 1
            return {"why": "", "side_true_m": side_true} if self.n % 10 == 0 else None

        def end(self):
            n, self.n, self.seen = self.n, 0, None
            return {"reads": n} if n else None

        seen = None

    class DeckAsTheTrucks:
        """``feed.DeckLook`` with the deck reads of the truck's seven ways in of 2026-12-28 (``truck_errors.DECK_MID``): the middle of
        the deck, 14.75 cm behind the face, is read aside of where it is as one of the seven had it, centimetre by centimetre (against
        the map), and 1.2 mm from one read to the next; its angle 1 +- 0.5 deg off together (not known which is true; the other sign
        with ``FK_DECK_BIAS_DEG``) and 0.3 deg from one to the next. No read with the tips 20 cm in. ``FK_DECK_OFF_MM``: the camera
        aside of the forks by so much in every way in (supposed; the records cannot tell). One a second for the record (``look``),
        five to steer by; the answer 0.3 s after its frame. ``side``: steered by the deck's middle and the map's angle; ``both``: by
        the camera's side at the tips and its angle."""

        MID_M, BLIND_M = 0.1475, 0.20

        def __init__(self, how, seed):
            from forklift_core.live.real_recognition_feed import DeckLook
            from forklift_core.survey import pallet_align

            self._pa, self.how, self._newest, self.rng = pallet_align, how, DeckLook.newest.fget, np.random.default_rng((seed, 77))
            self.every_ns, self.on, self.seen, self.seen_n = (1000 if how == "look" else 200) * MS, False, None, 0
            self.follow = types.SimpleNamespace(ahead=0.0)  # no reading of the whole pallet beside the deck's
            self.off_m = float(os.environ.get("FK_DECK_OFF_MM", "0")) / 1000

        def step(self, now_ns, face, tip_x_m, odom, rear_x_m, odom_ns):
            odom = tuple(float(v) for v in odom)
            if not self.on:
                self.on, self.n, self._took_ns, self.begun, self.box, self.was, self.mids = True, 0, 0, -10**18, None, odom, []
                self._sight = self._pa.Sight(tip_x_m - rear_x_m)
                ways = sorted(json.loads(truck_errors.DECK_MID.read_text())["ways"].items())
                self.way = [tuple(q) for q in ways[int(self.rng.integers(len(ways)))][1]]
                self.bias = math.radians(self.rng.normal(float(os.environ.get("FK_DECK_BIAS_DEG", "1.0")), 0.5))
            self._sight.rolled(self.was, odom)
            self.was, row = odom, None
            if self.box is None and now_ns - self.begun >= self.every_ns:
                ((cx, cy, yaw), *_), rear = places()
                half = float(cfg["depth_m"]) / 2
                x, side, off = compose(inverse((cx - half * math.cos(yaw), cy - half * math.sin(yaw), yaw)), rear)
                off, deep = math.remainder(off, math.tau), x + self._sight.tip_m
                self.begun = now_ns
                if deep < self.BLIND_M:
                    # the pallet's middle in the truck's frame, left of its middle by so much; the truck is as far to the right
                    err = float(np.interp(100 * deep, *zip(*self.way))) / 1000 + self.off_m + self.rng.normal(0.0, 0.0012)
                    read, ahead = off + self.bias + self.rng.normal(0.0, math.radians(0.3)), self.MID_M - x
                    mid = side + ahead * math.sin(off) - err  # where the truck's middle line passes the deck's middle
                    self.box = now_ns, (x, mid - ahead * math.sin(read), read), odom, mid
            elif self.box is not None and now_ns - self.box[0] >= 300 * MS:
                at, pose, then, mid = self.box
                self.box, self._took_ns, self.n = None, at, self.n + 1
                self._sight.took(self._pa.since(pose, then, odom))
                self.mids = [*self.mids, (pose[0], mid, then)][-7:]
                x, side, off = pose
                tip = side + self._sight.tip_m * math.sin(off)
                row = {"why": "", "tip_m": -x - self._sight.tip_m * math.cos(off), "side_m": -tip, "yaw_deg": -math.degrees(off),
                       "gap_m": 0.04625 - abs(tip), "face": list(self._pa.to_face(pose, rear_x_m))}
                self.seen_n += 1
            self.seen = None
            if self.how != "look" and self._sight.pose is not None:
                _, side, off = self._sight.pose
                if self.how == "side":  # each read's middle of the deck, the axle behind it and on from there by the map's angle
                    off, sides = -math.remainder(float(face[2]), math.tau), []
                    for x, mid, then in self.mids:
                        was = off - math.remainder(odom[2] - then[2], math.tau)
                        sides.append(self._pa.since((x, mid - (self.MID_M - x) * math.sin(was), was), then, odom)[1])
                    side = float(np.median(sides))
                self.seen = side, off
            return row

        @property
        def newest(self):
            return self._newest(self) if self.on else None

        def end(self):
            if not self.on:
                return None
            self.on = False
            return {"reads": self.n, "steered": self.how != "look"}

    def places():
        """The pallets' and the rear axle's places, in one frame."""
        if cfg.get("truth_seed") is not None:  # tests/integration/truck_errors.py: where the model truck really is
            pallet = cfg["pallet"]
            if cfg.get("pallet_file") and os.path.exists(cfg["pallet_file"]):
                pallet = json.loads(Path(cfg["pallet_file"]).read_text())
            elif cfg.get("pushed") and where.get("looked", 0) >= cfg["pushed"][0]:
                along, aside, deg = cfg["pushed"][1:]
                pallet = compose(tuple(pallet), (along, aside, math.radians(deg)))
            return [pallet], where["truth_at"].at(time.monotonic_ns())
        if cfg.get("truth") is None:
            return [cfg["pallet"]], where["box"]["loop"].odom_pose
        at = Path(cfg["truth"])
        all_ = np.frombuffer((at / "pallet_now").read_bytes(), "<f8").reshape(-1, 3)
        return all_.tolist(), struct.unpack("<7d", (at / "truth_now").read_bytes())[1:4]

    def make_read(mount, pool=None, gate=None, ahead=None):
        cam_x = where["cam_x"] = float(mount.transform[0, 3])
        if cfg.get("truth_seed") is not None and "truth_at" not in where:
            where["truth_at"] = truck_errors.Truth(cfg["axis_log"], cfg["truth_seed"] if cfg.get("wheels_err") else None).follow()

        def face(pallet, rear, stage):
            """The middle of its entry face from base_link, as the stage reads it."""
            cx, cy, true_yaw = (float(v) for v in pallet)
            yaw = true_yaw - (math.radians(float(cfg.get("b_err_deg", 0.0))) if stage == "B" else 0.0)
            half = float(cfg["depth_m"]) / 2
            face_odom = (cx - half * math.cos(yaw), cy - half * math.sin(yaw), yaw)
            if stage == "B":
                along, aside = (float(v) for v in cfg.get("b_off_m", (0.0, 0.0)))
                face_odom = compose(face_odom, (along, aside, 0.0))
            return compose(inverse(base_pose(rear, where["rear_offset_m"])), face_odom)

        def seen_here(at):
            x, y, turn = at
            ahead = x - cam_x
            return (ahead > 0.0 and abs(math.atan2(y, ahead)) <= SEEN_RAD and math.hypot(ahead, y) <= SEEN_M
                    and abs(math.remainder(turn, 2 * math.pi)) <= SEEN_TURN_RAD)

        if cfg.get("drawn") and "looker" not in where:
            import made_camera

            where["looker"] = made_camera.Looker(int(os.environ.get("FK_CAMERA_WORKERS", "2")))

        def drawn_read(frames, spec, stage, params, through):
            import made_camera

            pallets, rear = places()
            base = base_pose(tuple(float(v) for v in rear), where["rear_offset_m"])
            at = [compose(inverse(base), tuple(float(v) for v in p)) for p in pallets]
            things = [made_camera.standing(spec, p) for p in at]
            things += [made_camera.block(*compose(inverse(base), (x, y, w))[:2], a, b, w - base[2]) for x, y, a, b, w in truck_scene.seen(cfg["seen_now"])]
            half = float(cfg["depth_m"]) / 2
            faces = [(*compose(p, (-half, 0.0, 0.0))[:2], p[2]) for p in at]
            near = min(range(len(at)), key=lambda i: math.hypot(faces[i][0] - cam_x, faces[i][1]))
            where["looked"] = where.get("looked", 0) + (stage == "C")
            for what, name in (("foot_looks", "foot at an opening"), ("thing_looks", "small box in an opening")):
                if stage == "C" and faces[near][0] - cam_x <= made_camera.NEAR_M and where.get(what, 0) < int(cfg.get(what, 0)):
                    where[what] = where.get(what, 0) + 1
                    things.append(made_camera.before(name, spec, at[near]))
            began, seed = time.monotonic(), int(cfg.get("looks_seed") or 0)
            got = where["looker"].read({"mount": mount, "spec": spec, "stage": stage, "params": params, "through": through, "things": things, "n": len(frames),
                                        "stand": (seed, *(int(round(v * 100)) + 100000 for v in rear)), "seed": (seed, 1, where.setdefault("drew", 0))})
            where["drew"] += 1
            took = time.monotonic() - began
            time.sleep(max(2.0 - took, 0.0))  # the truck's own reading, where this is quicker
            whys = Counter(y for r in got for e in r.entries for y in e.reasons)
            with open(cfg["log"], "a", encoding="utf-8") as f:
                f.write(json.dumps({"stage": stage, "ns": time.monotonic_ns(), "rear_odom": [float(v) for v in rear], "lens_to_face_m": faces[near][0] - cam_x,
                                    "aside_m": faces[near][1], "turned_deg": math.degrees(math.remainder(faces[near][2], math.tau)), "n": len(frames),
                                    "seen": sum(any(math.dist((e.x, e.y), faces[near][:2]) < 0.15 for e in r.entries) for r in got), "took_s": round(took, 2),
                                    "sure": sum(any(e.identity == "confirmed_shape" for e in r.entries) for r in got), "why": dict(whys)}) + "\n")
            return got

        if cfg.get("drawn"):
            return drawn_read

        def read(frames, spec, stage, params, through):
            pallets, rear = places()
            rear = tuple(float(v) for v in rear)
            at = [face(p, rear, stage) for p in pallets]
            if len(at) > 1 or cfg.get("truth") is not None or cfg.get("truth_seed") is not None:
                at = [f for f in at if seen_here(f)]
            own = min(at, key=lambda f: math.hypot(f[0] - cam_x, f[1]), default=None)
            where["looked"] = where.get("looked", 0) + (stage == "C")
            look = None
            if stage == "C" and cfg.get("looks_seed") is not None and at:
                if "looks" not in where:
                    where["looks"] = (truck_errors.WholeLooks if cfg.get("whole") else truck_errors.Looks)(int(cfg["looks_seed"]))
                far = min(math.hypot(f[0] + where["rear_offset_m"], f[1]) for f in at)
                look = where["looks"].draw(far, rear) if cfg.get("whole") else where["looks"].draw(far)
                at = [compose(f, look["off"]) for f in at]
                time.sleep(max(look["seconds"] - 1.0, 0.0))  # (the frames' own second and the rest are the run's)
            entries, rows, foot = [], [], False
            if stage == "C" and own is not None and own[0] - cam_x <= float(cfg.get("c_sure_m", 9.0)) \
                    and where.get("feet", 0) < int(cfg.get("foot_looks", 0)):
                where["feet"], foot = where.get("feet", 0) + 1, True
                at = [compose(f, (0.0, 0.0, math.radians(float(cfg.get("foot_turned_deg", 0.0))))) for f in at]
            for x, y, turn in at:
                lens = x - cam_x
                sure = stage == "B" or lens <= float(cfg.get("c_sure_m", 9.0))
                seen = len(frames) if sure else min(len(frames), int(cfg.get("c_far_frames", 0)))
                if look is not None:
                    seen = min(len(frames), look["votes"])
                asks = None if look is None else look.get("asks")
                says = ["opening_blocked"] if asks == "blocked" or foot else [] if stage == "B" or cfg.get("whole") else [*cfg.get("c_says", ()), *(() if sure else ("opening_unobserved",))]
                rows.append({"lens_to_face_m": lens, "aside_m": y, "seen": seen})
                entries.append((seen, () if look is None else look.get("scatter", ()), bd.Entry(x, y, turn, "unconfirmed" if says else "confirmed_shape", tuple(says), True, lens,
                                               blocked="opening_blocked" in says)))
            with open(cfg["log"], "a", encoding="utf-8") as f:
                f.write(json.dumps({"stage": stage, "ns": time.monotonic_ns(), "rear_odom": rear,
                                    "lens_to_face_m": None if own is None else own[0] - cam_x,
                                    "seen": max((r["seen"] for r in rows), default=0), "n": len(frames), "look": look,
                                    **({"pallets": rows} if len(pallets) > 1 else {})}) + "\n")
            ahead = [f[0] for f in at if len(pallets) == 1 or abs(f[1]) <= BLADES_HALF_M]
            cells = None if stage == "B" else ahead_cells(min(ahead, default=None), not cfg.get("no_depth"))
            low = {}
            if stage == "C" and own is not None and where.get("things", 0) < int(cfg.get("thing_looks", 0)) \
                    and max((r["seen"] for r in rows), default=0) == len(frames):
                where["things"] = where.get("things", 0) + 1
                x, y, _ = compose(own, (0.05, NOMINAL_REAL_FORK["blades"][0][0], 0.0))
                low = {"low": np.random.default_rng(0).uniform(-0.004, 0.004, (30, 2)) + (x, y)}

            def one(e, scatter, k):
                """Frame ``k``'s own: three frames laid over one another gave one value."""
                if not scatter:
                    return e
                x, y, turn = compose((e.x, e.y, e.yaw), scatter[min(k // 3, len(scatter) - 1)])
                return replace(e, x=x, y=y, yaw=turn)

            return feed.Reads([bd.FrameRead(tuple(one(e, w, k) for n, w, e in entries if k < n), ahead=cells, **low)
                               for k in range(len(frames))])

        return read

    read_pool.WORKERS = 0
    feed.make_read = make_read
    real_run._real_recognition = keep_box  # noqa: SLF001
