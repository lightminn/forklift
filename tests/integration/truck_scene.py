"""TEST ONLY: what stands round the model truck, as its LiDAR sees it from where the truck really is (``truck_errors.Truth``), and how
near the truck came to any of it. The room, boxes that stand all along, and people who step before it and go away again."""

from __future__ import annotations

import json
import math
import os
import time

import numpy as np

from truck_errors import LASER_REAR_X, LIDAR_YAW_DEG, comp, inv

TAIL, TIPS, HALF = -0.17, 1.29, 0.36  # the truck's rectangle from the rear axle (test_goto_drive_hil.BODY)
RANGE_SD_M = 0.005  # assumed, not measured: a range's own noise
LOG_LATE_NS = 60_000_000  # the axis log is written some 50 ms behind, so a scan is told that much later
PERSON = (0.2, 0.2)  # half length and half width


def cast(origin, bearings, boxes, far: float) -> np.ndarray:
    """The distance along each beam from its own ``origin`` (n, 2) to the first of the boxes [x, y, half length, half width, yaw]."""
    out = np.full(len(bearings), far)
    for x, y, a, b, w in boxes:
        c, s = math.cos(w), math.sin(w)
        ox, oy = origin[:, 0] - x, origin[:, 1] - y
        px, py = ox * c + oy * s, oy * c - ox * s
        dx, dy = np.cos(bearings - w), np.sin(bearings - w)
        with np.errstate(divide="ignore", invalid="ignore"):
            tx, ty = np.sort([(-a - px) / dx, (a - px) / dx], axis=0), np.sort([(-b - py) / dy, (b - py) / dy], axis=0)
        near, away = np.maximum(tx[0], ty[0]), np.minimum(tx[1], ty[1])
        hit = (near <= away) & (near > 0.0)
        out[hit] = np.minimum(out[hit], near[hit])
    return out


def least_room(pose, boxes, front=TIPS, tail=TAIL, half=HALF) -> float:
    """The least room, m, between the truck's rectangle at ``pose`` (or another's) and the boxes; 0.0 where they touch."""
    got = math.inf
    mine = [comp(pose, (x, y, 0.0))[:2] for x in (tail, front) for y in (-half, half)]
    for x, y, a, b, w in boxes:
        its = [comp((x, y, w), (i, j, 0.0))[:2] for i in (-a, a) for j in (-b, b)]
        apart = []  # two rectangles stand apart along one of their own sides, else they touch
        for turn in (pose[2], pose[2] + math.pi / 2, w, w + math.pi / 2):
            c, s = math.cos(turn), math.sin(turn)
            m, o = [p[0] * c + p[1] * s for p in mine], [p[0] * c + p[1] * s for p in its]
            apart.append(max(min(o) - max(m), min(m) - max(o)))
        if max(apart) <= 0.0:
            return 0.0
        d = math.inf
        for corners, frame, (x0, x1, y0, y1) in ((its, pose, (tail, front, -half, half)), (mine, (x, y, w), (-a, a, -b, b))):
            for px, py in corners:
                c, s = math.cos(frame[2]), math.sin(frame[2])
                u, v = (px - frame[0]) * c + (py - frame[1]) * s, (py - frame[1]) * c - (px - frame[0]) * s
                d = min(d, math.hypot(max(x0 - u, u - x1, 0.0), max(y0 - v, v - y1, 0.0)))
        got = min(got, d)
    return got


def stands(*, room, boxes=(), people=(), put=()) -> list:  # noqa: ARG001
    """What of a scene is on its map: the walls of the room and the boxes."""
    x0, x1, y0, y1 = room
    return [*(list(q) for q in boxes), [(x0 + x1) / 2, y0 - 0.05, (x1 - x0) / 2, 0.05, 0.0], [(x0 + x1) / 2, y1 + 0.05, (x1 - x0) / 2, 0.05, 0.0],
            [x0 - 0.05, (y0 + y1) / 2, 0.05, (y1 - y0) / 2, 0.0], [x1 + 0.05, (y0 + y1) / 2, 0.05, (y1 - y0) / 2, 0.0]]


def seen(path) -> list:
    """What the camera sees now of ``World`` besides the pallets, by the file it keeps (``World.told``)."""
    try:
        with open(path, encoding="utf-8") as f:
            q = json.load(f)
    except OSError:
        return []
    now = time.monotonic_ns()
    return [*q["boxes"], *(box for box, a, z in q["people"] if a <= now <= z)]


BLADES, BLADE_M = (0.0675, 0.1225), 0.346  # a blade's inner and outer edge from the truck's middle line (fork_trial.NOMINAL_REAL_FORK), its length
LEGS = 0.02125, 0.16875, 0.21125  # the middle leg's side, an outer one's inner and outer side, from the pallet's middle line
LEGS_DEEP = 0.1335  # the legs' faces from the pallet's middle, 14 mm behind the deck's edge (config/real/bundled_pallet_measurements.yaml)


def in_pockets(pallet, poses) -> tuple:
    """(the least room, m, a blade had to the legs over the way ``poses``, None where none came between them; how far, m, the tips' middle
    was past the deck's edge at the last of them). Each blade as the rectangle it is; the three legs of a side as one wall, for a blade
    aside between two of them meets the next. Under 0: into a leg by so much."""
    room, back, deep = math.inf, inv(pallet), None
    for p in poses:
        x, y, yaw = comp(back, p)
        deep = x + TIPS * math.cos(yaw) + 0.1475
        for near, far in (BLADES, [-q for q in BLADES]):
            its = [comp((x, y, yaw), (i, j, 0.0))[:2] for i, j in ((TIPS - BLADE_M, near), (TIPS, near), (TIPS, far), (TIPS - BLADE_M, far))]
            ys = [q[1] for q in its if abs(q[0]) <= LEGS_DEEP]
            for (x0, y0), (x1, y1) in zip(its, its[1:] + its[:1]):  # where its sides pass the legs' faces
                ys += [y0 + (e - x0) / (x1 - x0) * (y1 - y0) for e in (-LEGS_DEEP, LEGS_DEEP) if min(x0, x1) < e < max(x0, x1)]
            if not ys:
                continue
            lo, hi = min(ys), max(ys)
            if lo + hi < 0.0:
                lo, hi = -hi, -lo
            if lo < LEGS[2]:  # else beside the pallet
                room = min(room, lo - LEGS[0], LEGS[1] - hi)
    return None if room == math.inf else room, deep


class World:
    """``ScanProducer.world``: the ranges of a scan. ``room``: (x_min, x_max, y_min, y_max), its walls; ``boxes``: what stands there;
    ``put``: stands there too and is on no map; ``people``: [metres driven when one steps out, how far before the truck's end that goes ahead, seconds they stay]. All from the
    truck's start."""

    def __init__(self, truth, *, room, boxes=(), people=(), put=(), seed=0, told=None) -> None:
        self.truth, self.boxes = truth, [*stands(room=room, boxes=boxes), *(list(q) for q in put)]
        self.people, self.there, self.stood = [tuple(p) for p in people], None, []  # stood: [box, from ns, to ns]
        self.rng, self.driven, self.last = np.random.default_rng(seed), 0.0, None
        self.put, self.gone = [list(q) for q in put], []  # gone: what of ``put`` was taken away: [box, when]
        self.told = told  # the file ``seen`` reads, for a camera in the run's own process
        self._tell()

    def _tell(self) -> None:
        if self.told is not None:
            part = f"{self.told}.part"
            with open(part, "w", encoding="utf-8") as f:
                json.dump({"boxes": self.boxes, "people": [] if self.there is None else [self.there]}, f, default=float)
            os.replace(part, self.told)

    def taken_away(self, ahead: float, stays: float) -> None:
        """What was put there is taken away by someone who then stands ``ahead`` before the truck's tips for ``stays`` seconds."""
        now, at = time.monotonic_ns(), self.truth.at(time.monotonic_ns())
        self.there = [[*comp(at, (TIPS + ahead + PERSON[0], 0.0, 0.0))[:2], *PERSON, at[2]], now, now + int(stays * 1e9)]
        self.stood.append(self.there)
        self.boxes, self.gone, self.put = [q for q in self.boxes if q not in self.put], [[q, now] for q in self.put], []
        self._tell()

    def _people(self, now_ns: int) -> list:
        at = self.truth.at(now_ns)
        if self.last is not None:
            dx, dy = at[0] - self.last[0], at[1] - self.last[1]
            step = dx * math.cos(at[2]) + dy * math.sin(at[2])
            self.driven += abs(step)
            if self.people and self.there is None and self.driven >= self.people[0][0] and abs(step) > 0.002:
                _, ahead, stays = self.people.pop(0)
                x = TIPS + ahead + PERSON[0] if step > 0 else TAIL - ahead - PERSON[0]
                self.there = [[*comp(at, (x, 0.0, 0.0))[:2], *PERSON, at[2]], now_ns, now_ns + int(stays * 1e9)]
                self.stood.append(self.there)
                self._tell()
        self.last = at
        if self.there is not None and now_ns > self.there[2]:
            self.there = None
        return [] if self.there is None else [self.there[0]]

    def __call__(self, first_ns: int, span_ns: int, n: int, far: float) -> np.ndarray:
        people = self._people(first_ns)
        boxes = self.boxes + people
        a = -math.pi + 2 * math.pi / n * np.arange(n)
        poses = [self.truth.at(first_ns + int(span_ns * q)) for q in (0.0, 0.25, 0.5, 0.75, 1.0)]
        part = np.linspace(0.0, 1.0, n)
        x, y, yaw = (np.interp(part, (0.0, 0.25, 0.5, 0.75, 1.0), v) for v in (*np.transpose(poses)[:2], np.unwrap(np.transpose(poses)[2])))
        origin = np.stack([x + LASER_REAR_X * np.cos(yaw), y + LASER_REAR_X * np.sin(yaw)], axis=1)
        r = cast(origin, yaw + a + math.radians(LIDAR_YAW_DEG), boxes, math.inf)
        r = r + self.rng.normal(0.0, RANGE_SD_M, n)
        return np.where(r <= far, r, np.inf)

    def waited(self, box, a: int, z: int) -> tuple:
        """For a person there from ``a`` to ``z``: (the seconds the truck stood in that time, and those from their going to the
        truck's next 2 cm, or None)."""
        t = [(ns, p) for ns, p in zip(self.truth.ns, self.truth.poses) if ns >= a - 100_000_000]
        still, at = 0.0, t[0]
        for q in t:
            if q[0] > z:
                break
            if q[0] - at[0] >= 200_000_000:
                still += (q[0] - at[0]) / 1e9 if math.dist(q[1][:2], at[1][:2]) < 0.001 else 0.0
                at = q
        here = self.truth.at(z)
        return round(still, 1), next((round((ns - z) / 1e9, 1) for ns, p in t if ns > z and math.dist(p[:2], here[:2]) > 0.02), None)

    def room_left(self, from_ns=0, load=None) -> dict:
        """The least room to what stands there and to the people while they stood, over all the way driven. ``load``: (from ns, to
        ns, where its middle is from the rear axle, half depth, half width) of what the forks carried."""
        ns, poses = list(self.truth.ns), list(self.truth.poses)
        still, people = math.inf, math.inf
        last = None
        for t, p in zip(ns, poses):
            if t < from_ns or last is not None and math.dist(p[:2], last[:2]) < 0.002 and abs(p[2] - last[2]) < 0.002:
                continue
            last = p
            holds = load is not None and load[0] <= t <= load[1]

            def room(boxes):
                got = least_room(p, boxes)
                return min(got, least_room(comp(p, load[2]), boxes, load[3], -load[3], load[4])) if holds else got

            still = min(still, room([*self.boxes, *(q for q, z in self.gone if t <= z)]))
            for box, a, z in self.stood:
                if a <= t <= z:
                    people = min(people, room([box]))
        waited = [self.waited(box, a, z) for box, a, z in self.stood]
        return {"stood_for_people_s": [q[0] for q in waited], "off_again_s": [q[1] for q in waited], "things_m": round(still, 3), "people_m": None if people == math.inf else round(people, 3), "people": len(self.stood)}
