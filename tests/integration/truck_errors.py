"""TEST ONLY: the truck's own errors, out of its records, on the operating HIL run (docs/plans/2026-12-29-truck-errors-hil.md).

Three things are kept apart, each on or off by itself:

- where the truck really is: the model's axis log integrated (``Truth``), the loose steering link in it, never what the wheels say;
- the SLAM's answers: that place with the LiDAR's mount error (``lidar_yaw_deg``) and the answers' own noise and lateness;
- the camera's reads: the pallet as it stands from where the truck really stands, with the read's own error (``Looks``): a read of the
  record drawn by the seed among those from as far, its votes, its error against its round's middle and the seconds it took."""

from __future__ import annotations

import bisect
import json
import math
import os
import random
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LOOKS = REPO / "docs/validation/assets/2026-12-29-truck-errors/looks_20261228.json"
DECK_MID = LOOKS.with_name("deck_mid_20261228.json")  # the middle of the deck, read aside of where the map has it
FAR_M = 1.75  # rear axle to the entry face: the record's looks from its first stand (1.8-1.9 m) and from the second (1.6 m)
# run_20261228_231039_4982: an answer 0.28 s after its scan (p95 0.36), of which the rig's own way takes 0.18; at a stand 4.4 mm along, 1.5 mm aside, 0.015 deg (medians)
SLAM_AGE_S, SLAM_NOISE = (0.02, 0.18), (0.0044, 0.0015, math.radians(0.015))


# the same run, 72 m: how the truck turned beside what its wheels told -- 3.5 % of the turning, 0.52 deg a metre going back (0.01
# forward), and a part that wanders, 0.30 deg every 0.25 m, 0.32 of it kept from one to the next (bench rd_yawfit, against the SLAM)
WHEELS_TURN, WHEELS_BACK, WANDER, WANDER_M, WANDER_KEPT = 0.035, math.radians(0.52), math.radians(0.30), 0.25, 0.32
# going straight it wanders less: 0.18 deg (rms) where the wheels turned under 0.1 deg in the 0.25 m (24 pieces), 0.27 under 0.3 deg
# (13), 0.32 to 0.41 over it (81) -- the last run of 2026-12-28 by its gyro, which has not what the map itself is off
STRAIGHT = ((math.radians(0.1), math.radians(0.18)), (math.radians(0.3), math.radians(0.27)))


def comp(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


LIDAR_YAW_DEG = 178.8  # how it stood on the truck, by its scans of 2026-12-28
LASER_REAR_X, REAR_TO_BASE = 0.21, 0.34  # config/real/lidar.yaml's mount; base_link ahead of the rear axle


def told(lidar_yaw_deg: float, laser_x: float):
    """Where a truck whose LiDAR is set ``lidar_yaw_deg`` more to the left than it stands says it is, from where it is: the
    laser's own place is right, the heading is off about it."""
    return comp(comp((laser_x, 0.0, 0.0), (0.0, 0.0, math.radians(lidar_yaw_deg))), (-laser_x, 0.0, 0.0))


def true_from_start(lidar_yaw_deg: float, at_map):
    """A place on the map (from the start the run was told, the rear axle's), from where the truck really begins."""
    return comp(told(lidar_yaw_deg, LASER_REAR_X), at_map)


class Beside:
    """How far the truck turns beside what its wheels tell, piece by piece of its way; two of one seed over one way agree."""

    def __init__(self, seed: int) -> None:
        self.rng, self.wander, self.left, self.net = random.Random(2000 + seed), 0.0, 0.0, None
        self.straight = () if os.environ.get("FK_WANDER") == "all" else STRAIGHT

    def __call__(self, d: float, turn: float) -> float:
        self.left -= abs(d)
        if self.left <= 0.0:
            self.left += WANDER_M
            self.wander = WANDER_KEPT * self.wander + self.rng.gauss(0.0, math.sqrt(1.0 - WANDER_KEPT ** 2))
            net, self.net = self.net, 0.0  # as straight as the piece before was
            self.much = WANDER if net is None else next((sd for most, sd in self.straight if abs(net) < most), WANDER)
        self.net += turn
        return WHEELS_TURN * turn + (WHEELS_BACK * d if d < 0 else 0.0) + self.much * self.wander * abs(d) / WANDER_M


class Truth:
    """The rear axle's true place from where the model began, out of its axis log (written some 50 ms behind)."""

    WHEELBASE_M = 0.66  # the model's

    def __init__(self, path, wheels_seed=None) -> None:
        """``wheels_seed``: the truck turns beside what its wheels tell, as the real one does; None: it goes as they tell. Two of
        one log and seed agree."""
        from forklift_core.plant.real_vehicle import load_real_vehicle

        self.radius = load_real_vehicle(REPO / "config/real/vehicle.yaml").wheel_radius_m
        self.path, self.off, self.buf, self.last, self.pose = path, 0, b"", None, (0.0, 0.0, 0.0)
        self.ns, self.poses, self.lock = [0], [self.pose], threading.Lock()
        self.beside = None if wheels_seed is None else Beside(wheels_seed)

    def read(self) -> None:
        try:
            with open(self.path, "rb") as f:
                f.seek(self.off)
                data = f.read()
        except FileNotFoundError:
            return
        self.off += len(data)
        *lines, self.buf = (self.buf + data).split(b"\n")
        for k, line in enumerate(lines):
            q = line.split()
            t, v = int(q[0]), (float(q[5]) * self.radius[0] + float(q[6]) * self.radius[1]) / 2
            if self.last is not None and v:
                d = v * (t - self.last) * 1e-6
                turn = d * math.tan(float(q[9] if len(q) > 9 else q[4])) / self.WHEELBASE_M
                if self.beside is not None:
                    turn += self.beside(d, turn)
                x, y, yaw = self.pose
                self.pose = (x + d * math.cos(yaw + turn / 2), y + d * math.sin(yaw + turn / 2), yaw + turn)
            self.last = t
            if int(q[7]) - self.ns[-1] >= 10_000_000:
                self.ns.append(int(q[7]))
                self.poses.append(self.pose)

    def follow(self, every_s: float = 0.2) -> "Truth":
        """Keep up with the log from now on, a little at a time: read whole at the first look 11 min into a run, it held the
        run's own process for 1.04 s, and the lease ran out in it (UBAI 1190086, 2026-12-30)."""
        def keep():
            while True:
                with self.lock:
                    self.read()
                time.sleep(every_s)

        threading.Thread(target=keep, name="bench-truth", daemon=True).start()
        return self

    def at(self, ns: int):
        """The place at ``ns``, or the newest known where the log is not that far yet."""
        with self.lock:
            self.read()
            return self.poses[max(bisect.bisect_right(self.ns, int(ns)) - 1, 0)]

    def reaches(self, ns: int) -> bool:
        with self.lock:
            self.read()
            return self.ns[-1] >= int(ns)


class Slam:
    """What the SLAM says of the place at a scan's stamp (``FakeBridge.place``): (map pose, seconds the answer is held)."""

    def __init__(self, axis_log, seed: int, *, lidar_yaw_deg=0.0, noise=True, late=True, wheels=True) -> None:
        self.truth, self.rng = Truth(axis_log, seed if wheels else None), random.Random(seed)
        self.noise, self.late, self.first = noise, late, None
        self.off = told(lidar_yaw_deg, LASER_REAR_X - REAR_TO_BASE)

    def __call__(self, start, stamp_ns: int):
        if not self.truth.reaches(stamp_ns):
            time.sleep(0.02)
        base = comp(self.truth.at(stamp_ns), (REAR_TO_BASE, 0.0, 0.0))
        if self.first is None:
            self.first = base
        # the start was found with the same LiDAR: what is told begins there
        place = comp(comp(comp(start, inv(self.off)), comp(inv(self.first), base)), self.off)
        if self.noise:
            place = comp(place, tuple(self.rng.gauss(0.0, s) for s in SLAM_NOISE))
        return place, self.rng.uniform(*SLAM_AGE_S) if self.late else 0.0


class Looks:
    """A camera look's own votes, error and seconds, out of the truck's: one per look, by the seed."""

    def __init__(self, seed: int, table=LOOKS) -> None:
        self.rng = random.Random(1000 + seed)
        rows = json.loads(Path(table).read_text())
        self.far, self.near = ([q for q in rows if (q["rear_to_face_m"] > FAR_M) == far] for far in (True, False))

    def draw(self, rear_to_face_m: float) -> dict:
        q = self.rng.choice(self.far if rear_to_face_m > FAR_M else self.near)
        return {"votes": q["votes"], "seconds": q["seconds"],
                "off": (q.get("x_mm", 0.0) / 1e3, q.get("y_mm", 0.0) / 1e3, math.radians(q.get("yaw_deg", 0.0)))}


class WholeLooks:
    """The reading that fits the whole pallet to 15 frames, three laid over one another at a time (feat/realdata-reads), as it
    read the truck's 93 looks again: a place every time, off by one error for as long as the truck stands there and by a little
    of each look's own. ``read_errors_whole_v2.json`` beside the other table: the middle and the spread (mm, mm, degrees) by the
    lens's distance, and two looks from one stand. ``look_scatter_whole.json``: the 93 looks' own five values about their middle,
    their votes, and whether the openings were blocked; a look here is one of those from as far, drawn by the seed. None of the 93
    was two pallets to the decision. Past 1.2 m from the lens the angles alone are of twelve reads of 2026-12-22 and 23 from five or
    six stands (``look_yaw_beyond.json``, about their middle), the places a nearer look's. The seconds are assumed: 15 frames in 1.05 s and 2 s of reading, from the laptop's times and
    the truck's ratio to it; ``FK_LOOK_S`` another."""

    def __init__(self, seed: int, table=LOOKS.with_name("read_errors_whole_v2.json")) -> None:
        self.rng, self.t, self.stand = random.Random(3000 + seed), json.loads(Path(table).read_text()), None
        rows = json.loads(LOOKS.with_name("look_scatter_whole.json").read_text())
        # the lens stands some 0.9 m ahead of the rear axle, and nothing was read between 0.75 and 0.9 m
        self.looks = {k: [q for q in rows if (q["lens_m"] >= 0.85) == (k == "far")] for k in ("near", "far")}
        self.beyond = json.loads(LOOKS.with_name("look_yaw_beyond.json").read_text())

    def draw(self, rear_to_face_m: float, rear=(0.0, 0.0, 0.0)) -> dict:
        g, k = self.rng.gauss, "far" if rear_to_face_m > FAR_M else "near"
        t = self.t[k]
        if self.stand is None or math.dist(rear[:2], self.stand[0][:2]) > 0.03 or abs(rear[2] - self.stand[0][2]) > 0.02:
            self.stand = (rear, [g(m, s) for m, s in t["error"]])
        own = [g(0.0, s / math.sqrt(2.0)) for s in t["two_looks"]]
        x, y, yaw = (a + b for a, b in zip(self.stand[1], own))
        q = self.rng.choice(self.looks[k])
        if rear_to_face_m - 0.9 > 1.2:
            q = {**q, **self.rng.choice(self.beyond), "look": None, "look_for": None}
        return {"votes": q["votes"], "seconds": float(os.environ.get("FK_LOOK_S", self.t["seconds_assumed"])),
                "asks": "blocked" if q["look_for"] == "blocked" else None, "off": (x / 1e3, y / 1e3, math.radians(yaw)),
                "scatter": [(a / 1e3, b / 1e3, math.radians(c)) for a, b, c in zip(q["ahead_mm"], q["left_mm"], q["yaw_deg"])],
                "of": [q.get("record", q["run"]), q["look"]]}
