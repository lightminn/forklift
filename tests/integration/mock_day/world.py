"""TEST ONLY: the mock day's one world (docs/plans/2026-12-17-mock-day-chain.md 2-1), alive from the survey to the end of
the transport: the MCU model on a pty, the truck's true pose, the room, the pallet and the LiDAR.

The true pose is integrated from the model's own plant (``--axis-log``: wheel rates and steering at every 1 ms tick, the
wheels' own angle when ``--steer-play`` or ``--steer-link`` is on), never from anything the robot computes. The LiDAR
casts the room from that pose (forklift_core.sensors.bench_lidar: where the truck has it, what the body hides, and with
BENCH_LIDAR_VIEW=measured the share of beams that had no value on the truck day), each beam at its own time, and sends the scan adapter's own frames to the two sockets the scan service
feeds (``scan.sock``: the driver's topic; ``scan_sdk.sock``: the patched driver's). The pallet is under the LiDAR's plane
(z 1.05 m) and never in a scan; it goes with the forks while the lift is up with the forks in it.

    python world.py OUT SCAN_DIR [--model-arg ARG ...]
A person sets the next pallet down by writing OUT/put.json ([x, y, yaw], renamed into place; person_two.py): the ones
before stay where the truck left them. {"turn": [x, y, yaw]}: the pallet standing nearest there is put right to it by hand.
The forks take whichever pallet they are in.
OUT gets bench.json (the pty; tools/rehearsal_bench.py's), truth.csv (50 Hz), events.jsonl and ``truth_now`` (the newest
true pose, 7 doubles: monotonic s, x, y, yaw, v, lift, steering), which the person's script reads as a person's eyes, and
``pallet_now`` (3 doubles each: x, y, yaw; first the one at the forks, else the last set down), which with it is what the
camera of MOCK_CAMERA=1 reads.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import secrets
import signal
import struct
import sys
import termios
import threading
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import numpy as np

REPO = Path(__file__).resolve().parents[3]
for p in ("src", "tools", "tests/integration", "tests/fixtures/replay", "ros2/src/forklift_ros/forklift_ros"):
    sys.path.insert(0, str(REPO / p))

import real_scan_adapter as ra  # noqa: E402
import logins  # noqa: E402
import rehearsal_bench  # noqa: E402
import scan_service  # noqa: E402

from forklift_core.live import real_slam_launch  # noqa: E402
from forklift_core.plant.real_vehicle import (  # noqa: E402
    advance_arc,
    load_real_vehicle,
)
from forklift_core.sensors import bench_lidar  # noqa: E402
from forklift_core.sensors.lidar_cfg import load_lidar_config  # noqa: E402

# the room of tests/integration/test_teleop_explore_handoff.py (walls at the zone's edge, two blocks), x0 x1 y0 y1
ROOM = (-1.5, 7.5, -3.0, 3.0)
BLOCKS = [(5.6, 6.0, 1.0, 3.0), (1.5, 2.5, -3.0, -1.9)]
# "scale,1/m": the way the truck really goes against what its wheels say ("1.05,0.02": 0.4 m and 9 degrees after 8 m)
WHEEL_ERROR = tuple(float(v) for v in os.environ.get("MOCK_WHEEL_ERROR", "1,0").split(","))
MAPPED = None  # mock_demo.sbatch: a real room, its map's occupied cells as boxes in the start's frame (a json file, never in the repository)
if os.environ.get("MOCK_ROOM", "").endswith(".json"):
    MAPPED = json.loads(Path(os.environ["MOCK_ROOM"]).read_text())
elif os.environ.get("MOCK_ROOM"):  # "x0,x1,y0,y1;x0,x1,y0,y1;...", the walls and the blocks of a larger one
    ROOM, *BLOCKS = [tuple(float(v) for v in box.split(",")) for box in os.environ["MOCK_ROOM"].split(";")]
# "x0,x1,y0,y1;...": put down by a person once the truck knows where it stands (OUT/blocks_now; person_two.py), in no map
LATE = [tuple(float(v) for v in box.split(",")) for box in os.environ.get("MOCK_LATE", "").split(";") if box]
WALL = 0.2
# its centre; the layout file registers the same place. At 3.6 m a start 7 cm beside and 3 deg off still needs no
# reverse (planner table, 2026-12-17); nearer than 3.0 m a few millimetres do
# "x,y,deg;x,y,deg;...": more of them stand there from the beginning
PALLETS = [tuple(f(float(v)) for f, v in zip((float, float, math.radians), one.split(",")))
           for one in os.environ.get("MOCK_PALLET", "3.6,0,0").split(";")]
PALLET = PALLETS[0]
# where the truck stands when the world comes up, in the map the day before made (x, y, deg)
START = tuple(f(float(v)) for f, v in zip((float, float, math.radians), os.environ.get("MOCK_START", "0,0,0").split(",")))
NOISE_M = 0.01
# the A2M12's own frames (1,108 scans of 2026-12-22, docs/validation/2026-12-24-mock-against-truck.md): a turn of
# 90.3 ms, a sample each 252 us laid on two of the driver's 720 slots, the last sample 1.4 ms before the receipt
SLOTS, SAMPLES, SAMPLE_US, TURN_NS, RECEIPT_NS = 720, 358, 252, 90_300_000, 1_400_000
# MOCK_COVER="X:SECONDS:FROM:TO": once the truck has come to X m, something covers the LiDAR from bearing FROM to TO (deg
# from ahead, left positive) for that long
COVER = [float(v) for v in os.environ["MOCK_COVER"].split(":")] if os.environ.get("MOCK_COVER") else None
# the forks' top (parameters.yaml: centre 0.04, 0.025 thick) meets the top deck (EPAL 6: the opening ends at 0.100)
PLACED_LIFT_M = 0.100 - (0.04 + 0.025 / 2)
BLADE_BOTTOM_M = 0.04 - 0.025 / 2  # with the lift down
FORK_TIP_M, FORK_Y = 1.29, (0.3725 / 2, 0.055 / 2)  # from the rear axle; each fork's centre and half width
HALF_DEPTH = 0.3
BODY_HALF_W = 0.36  # truck_parts: the body's, the widest of the truck
BLOCKS_Y = ((-0.40, -0.30), (-0.0725, 0.0725), (0.30, 0.40))  # across the entry face, as if along the whole depth
if os.environ.get("MOCK_KIND") == "bundled":  # the truck's own pallet by its 45.5 cm face, and the forks set to it
    import yaml

    from forklift_core.live.fork_trial import NOMINAL_REAL_FORK

    _m = yaml.safe_load((REPO / "config/real/bundled_pallet_measurements.yaml").read_text())
    _w, _d = (v / 100 for v in _m["deck_outline_cm"]["value"])
    _y = [v / 100 - _w / 2 for v in _m["front_row_walls_cm"]["value"]]
    HALF_DEPTH, BLOCKS_Y = _d / 2, ((-_w / 2, _y[0]), (_y[1], _y[2]), (_y[3], _w / 2))
    PLACED_LIFT_M = _m["entry_height_cm"]["value"] / 100 - (0.04 + 0.025 / 2)
    FORK_Y = (NOMINAL_REAL_FORK["blades"][0][0], NOMINAL_REAL_FORK["blades"][0][1] / 2)


def job(entry) -> dict:
    """One of MOCK_TWO_SPOTS: [the pallet's place, its drop, a drop tried first] or {"pallet", "drop", "tried", "turn"}.
    ``pallet`` "put": the one the truck put down last, marked where the console has it; ``turn``: turned by a person first, deg."""
    if isinstance(entry, dict):
        return {"tried": None, "turn": 0.0, **entry}
    pallet, drop, *tried = entry
    return {"pallet": pallet, "drop": drop, "tried": tried[0] if tried else None, "turn": 0.0}


JOBS = [job(e) for e in json.loads(os.environ.get("MOCK_TWO_SPOTS", "[]"))]
# what a person put under a drop (person_two.py's spots with a height: x, y, yaw deg, its height, depth, width): the front
# edge in line with the pallet's entry face. The plant has no contact: a pallet let down over one stays at its height
STANDS = [(x + (d / 2 - HALF_DEPTH) * math.cos(math.radians(a)), y + (d / 2 - HALF_DEPTH) * math.sin(math.radians(a)),
           math.radians(a), h, d / 2, w / 2) for x, y, a, h, d, w in (j["drop"] for j in JOBS if len(j["drop"]) > 3)]


def surface_under(xy) -> float:
    """The height of what stands under that point, 0 the floor."""
    for x, y, yaw, h, half_d, half_w in STANDS:
        dx, dy, c, s = xy[0] - x, xy[1] - y, math.cos(yaw), math.sin(yaw)
        if abs(c * dx + s * dy) <= half_d and abs(c * dy - s * dx) <= half_w:
            return h
    return 0.0


def platform_args(args: list, out: Path) -> list:
    """The stands under the truck's lift by drive time: the model's forks come down onto one while ``Truth`` says their
    tips are over it. One height: the highest's."""
    if not STANDS or "--lift-open" not in args or "--lift-platform" in args:
        return []
    return ["--lift-platform", f"{max(s[3] for s in STANDS)}:{out / 'under_the_forks'}"]


LAG_MAX_S = 0.15  # the FIFO's own block is about 55 ms; what carrying a pose on cost is kept (guess_error_m)
TRUTH = struct.Struct("<7d")


def boxes() -> np.ndarray:
    if MAPPED is not None:
        return np.array(MAPPED, dtype=float)
    x0, x1, y0, y1 = ROOM
    return np.array([(x0 - WALL, x1 + WALL, y1, y1 + WALL), (x0 - WALL, x1 + WALL, y0 - WALL, y0),
                     (x1, x1 + WALL, y0, y1), (x0 - WALL, x0, y0, y1), *BLOCKS])


class MappedRoom:
    """The rays through a mapped room's cells: some 2000 boxes one by one take 0.1 s a scan, a walk over its raster a tenth."""

    CELL_M, STEP_M = 0.05, 0.02

    def __init__(self, rects) -> None:
        self.x0, self.y0 = rects[:, 0].min(), rects[:, 2].min()
        k = np.rint((rects - [self.x0, self.x0, self.y0, self.y0]) / self.CELL_M).astype(int)
        self.full = np.zeros((k[:, 1].max() + 1, k[:, 3].max() + 1), bool)
        for a0, a1, b0, b1 in k:
            self.full[a0:a1, b0:b1] = True
        self.full[-1], self.full[:, -1] = False, False  # outside reads the last row or column

    def cast(self, ox, oy, heading, rmax: float) -> np.ndarray:
        way = np.arange(self.STEP_M, rmax, self.STEP_M)
        i = np.floor((ox[:, None] + np.cos(heading)[:, None] * way - self.x0) / self.CELL_M).astype(int)
        j = np.floor((oy[:, None] + np.sin(heading)[:, None] * way - self.y0) / self.CELL_M).astype(int)
        out = (i < 0) | (j < 0) | (i >= self.full.shape[0]) | (j >= self.full.shape[1])
        i[out] = j[out] = -1
        hit = self.full[i, j]
        return np.where(hit.any(axis=1), way[hit.argmax(axis=1)], np.inf)


def fork_gap(rel) -> float | None:
    """The least gap between the forks and the pallet's blocks, and the carriage and its entry face, with the pallet's centre at ``rel`` in the rear-axle
    frame (below 0: they touch); None: the forks are not in the pallet, one passed beside the body included."""
    dx, dy, yaw = rel
    beside = BODY_HALF_W + BLOCKS_Y[-1][1] * math.cos(yaw) + HALF_DEPTH * abs(math.sin(yaw))
    if not dx - HALF_DEPTH < FORK_TIP_M < dx + HALF_DEPTH + 1.0 or abs(dy) > beside or abs(yaw) > 0.8:
        return None
    least = dx - HALF_DEPTH - 0.93  # the entry face to the carriage: below 0 the truck pushes the pallet
    for x in (max(dx - HALF_DEPTH, 0.93), FORK_TIP_M):  # straight edges: the two ends decide
        for centre in (-FORK_Y[0], FORK_Y[0]):
            for edge in (centre - FORK_Y[1], centre + FORK_Y[1]):
                y = -(x - dx) * math.sin(yaw) + (edge - dy) * math.cos(yaw)
                least = min(least, *(max(lo - y, y - hi) for lo, hi in BLOCKS_Y))
    return least


class Truth:
    """The plant's rows integrated on the MCU clock; ``at`` gives the pose at a host time."""

    def __init__(self, fifo: Path, out: Path, link_base_m: float | None = None) -> None:
        self.cfg = load_real_vehicle(REPO / "config/real/vehicle.yaml")
        # with --steer-link the plant rolls its encoders on tan(wheel) / base: the truth turns on the same, never on
        # the steering map's table (Codex A P2-4: at -24 deg the two differ by 0.005 1/m, a bias nobody injected)
        self.link_base_m = link_base_m
        self.fd = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)  # before the model opens it for writing
        self.pose, self.last = START, None
        self.hist: deque = deque(maxlen=2000)  # host ns, x, y, yaw, v, kappa (2 s of 1 ms ticks)
        self.lift = self.steer = self.v = 0.0
        self.lock = threading.Lock()
        self.out = out
        self.csv = open(out / "truth.csv", "w", buffering=1 << 16)  # noqa: SIM115 -- open for the whole day
        self.csv.write("mono_ns,x,y,yaw,v,steer_wheel,steer_motor,lift,mode\n")
        self.events = open(out / "events.jsonl", "a", buffering=1)  # noqa: SIM115
        self.now_fd = os.open(out / "truth_now", os.O_RDWR | os.O_CREAT, 0o644)
        self.pallet_fd = os.open(out / "pallet_now", os.O_RDWR | os.O_CREAT, 0o644)
        self.pallets, self.k, self.grip, self.up = list(PALLETS), 0, None, False  # k: the one at the forks, else the last set down
        self.lag_max_s = 0.0  # the longest a scan's beams ran past the newest plant row: its poses were carried on
        self.gap = None  # the least fork-block gap while the forks are in the pallet, down
        self.guess, self.guess_error_m = None, 0.0  # a scan's last pose carried on, against the row that came later
        self.next_csv, self.under, self.over = 0, out / "under_the_forks", False
        self.ended = False

    def close(self) -> None:
        """After ``run`` has ended: nothing writes any more."""
        self.csv.close()
        self.events.close()
        for fd in (self.fd, self.now_fd, self.pallet_fd):
            os.close(fd)

    def event(self, kind: str, **kw) -> None:
        self.events.write(json.dumps({"event": kind, "mono_ns": time.monotonic_ns(), **kw}) + "\n")

    def run(self) -> None:
        import select

        buf = b""
        while True:
            select.select([self.fd], [], [], 0.2)
            try:
                data = os.read(self.fd, 1 << 16)
            except BlockingIOError:
                continue
            if not data:
                if self.hist:  # the model ended
                    self.ended = True
                    self.csv.flush()
                    return
                time.sleep(0.02)
                continue
            *lines, buf = (buf + data).split(b"\n")
            with self.lock:
                for line in lines:
                    self._row(line.split())

    def _row(self, f) -> None:
        t_us, lift, motor, wl, wr, host = int(f[0]), float(f[3]), float(f[4]), float(f[5]), float(f[6]), int(f[7])
        wheel = float(f[9]) if len(f) > 9 else motor
        r = self.cfg.wheel_radius_m
        self.v = (wl * r[0] + wr * r[1]) / 2 * WHEEL_ERROR[0]
        k = math.tan(wheel) / self.link_base_m if self.link_base_m else self.cfg.steering.curvature(wheel)
        if k is None:  # past the map's end: the end's own curvature
            lo, hi = self.cfg.steering.angle_range
            k = self.cfg.steering.curvature(min(max(wheel, lo), hi))
        k += WHEEL_ERROR[1]
        if self.last is not None:
            self.pose = advance_arc(*self.pose, self.v * (t_us - self.last) * 1e-6, k)
        self.last, self.lift, self.steer = t_us, lift, wheel
        self.hist.append((host, *self.pose, self.v, k))
        if self.guess is not None and host >= self.guess[0]:
            self.guess_error_m = max(self.guess_error_m, math.hypot(self.pose[0] - self.guess[1], self.pose[1] - self.guess[2]))
            self.guess = None
        self._pallet()
        if STANDS and host >= self.next_csv:
            x, y, yaw = self.pose
            over = surface_under((x + FORK_TIP_M * math.cos(yaw), y + FORK_TIP_M * math.sin(yaw))) > 0.0
            if over != self.over:
                self.over = over
                self.under.touch() if over else self.under.unlink(missing_ok=True)
        if host >= self.next_csv:
            self.next_csv = host + 20_000_000
            self._insertion()
            x, y, yaw = self.pose
            self.csv.write(f"{host},{x:.5f},{y:.5f},{yaw:.6f},{self.v:.5f},{wheel:.5f},{motor:.5f},{lift:.5f},"
                           f"{int(f[2])}\n")
            os.pwrite(self.now_fd, TRUTH.pack(host * 1e-9, x, y, yaw, self.v, lift, wheel), 0)
            first = [self.pallet, *(p for i, p in enumerate(self.pallets) if i != self.k)]
            os.pwrite(self.pallet_fd, struct.pack(f"<{3 * len(first)}d", *(v for p in first for v in p)), 0)

    @property
    def pallet(self) -> tuple:
        return self.pallets[self.k]

    def _rel(self, k: int | None = None) -> tuple:
        x, y, yaw = self.pose
        px, py, pyaw = self.pallets[self.k if k is None else k]
        c, s, dx, dy = math.cos(yaw), math.sin(yaw), px - x, py - y
        return dx * c + dy * s, -dx * s + dy * c, math.remainder(pyaw - yaw, 2 * math.pi)

    def _at_forks(self) -> None:
        """``k`` is the pallet the forks are in, or stays: of two (one passed close beside counts), the one they clear."""
        if self.up:
            return
        gaps = [(g, k) for k in range(len(self.pallets)) if (g := fork_gap(self._rel(k))) is not None]
        self.k = max(gaps)[1] if gaps else self.k

    def put(self, ask) -> None:
        """A person sets another pallet down, or turns one that stands there."""
        turn = isinstance(ask, dict)
        pose = tuple(float(v) for v in (ask["turn"] if turn else ask))
        with self.lock:
            k = min(range(len(self.pallets)), key=lambda i: math.dist(self.pallets[i][:2], pose[:2])) if turn else self.k
            if self.up or fork_gap(self._rel()) is not None or fork_gap(self._rel(k)) is not None:
                self.event("put_refused", pallet=self.pallet, truck=self.pose)
                return
            before = self.pallets[k]
            if turn:
                self.pallets[k] = pose
            else:
                self.pallets.append(pose)
                k = len(self.pallets) - 1
            self.k = k
            self.event("turned" if turn else "put", pallet=pose, before=before, truck=self.pose, id=k)

    def _insertion(self) -> None:
        self._at_forks()
        gap = None if self.up else fork_gap(self._rel())
        if gap is not None:
            self.gap = gap if self.gap is None else min(self.gap, gap)
        elif self.gap is not None and not self.up:
            self.event("forks_out", least_gap_m=round(self.gap, 4), pallet=self.pallet)
            self.gap = None

    def _pallet(self) -> None:
        """Lifted past ``PLACED_LIFT_M`` over what the pallet stands on, with it over the forks: it goes with them; down
        again: it stays."""
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        meets = PLACED_LIFT_M + surface_under(self.pallet)
        if self.lift > meets and not self.up:
            self._at_forks()
            self.up = True
            rel = self._rel()
            gap = fork_gap(rel)
            # up with it only past its centre (short of it the pallet tips) and with both forks in its openings
            over = gap is not None and gap >= 0 and rel[0] < FORK_TIP_M
            self.grip = rel if over else None
            self.event("lifted", pallet_in_rear=rel, taken=over, truck=self.pose, gap_m=gap, least_gap_m=self.gap, id=self.k)
            self.gap = None
        elif self.lift <= meets and self.up:
            self.up = False
            self.event("lowered", pallet=self.pallet, surface_m=round(meets - PLACED_LIFT_M, 4), carried=self.grip is not None, truck=self.pose,
                       id=self.k)
            self.grip = None
        if self.grip is not None:
            a, b, th = self.grip
            self.pallets[self.k] = (x + a * c - b * s, y + a * s + b * c, yaw + th)

    def at(self, t_ns: np.ndarray) -> np.ndarray:
        """(n, 3) poses at the host times; past the newest row (the FIFO is ~55 ms behind) the newest motion goes on."""
        with self.lock:
            h = np.array(self.hist)
        out = np.stack([np.interp(t_ns, h[:, 0], h[:, j]) for j in (1, 2, 3)], axis=1)
        x, y, yaw, v, k = h[-1, 1:]
        late = t_ns > h[-1, 0]
        lag = float(t_ns[-1] - h[-1, 0]) * 1e-9
        if lag > self.lag_max_s:
            self.lag_max_s = lag
        if lag > LAG_MAX_S:
            self.event("truth_late", lag_s=round(lag, 3))  # judge.py: the day's scans are not the truth's
        d = v * (t_ns[late] - h[-1, 0]) * 1e-9
        out[late] = np.stack([x + d * np.cos(yaw + k * d / 2), y + d * np.sin(yaw + k * d / 2), yaw + k * d], axis=1)
        if late[-1] and self.guess is None:
            self.guess = (int(t_ns[-1]), float(out[-1, 0]), float(out[-1, 1]))
        return out


class Lidar(threading.Thread):
    def __init__(self, truth: Truth, scan_dir: Path) -> None:
        super().__init__(daemon=True)
        import test_real_run_operating as op

        self.truth, self.rects, self.halt = truth, boxes(), threading.Event()
        self.blocks_now = truth.out / "blocks_now"
        self.lidar = load_lidar_config(REPO / "config/real/lidar.yaml")
        self.view = bench_lidar.bench_view()
        self.room = None if MAPPED is None else MappedRoom(self.rects)
        self.raw, self.sdk = (ra.DatagramSender(str(scan_dir / n)) for n in ("scan.sock", "scan_sdk.sock"))
        facts = op.SDK_FACTS
        self.run_id, self.start_id = op.RUN, secrets.token_hex(8)
        self.stream = ra.SdkStream(self.run_id, {k: facts[k] for k in ("image_id", "usb", "host")})
        why = self.stream.on_info(json.dumps({"format": ra.INFO_FORMAT, "run": self.run_id, "start": self.start_id,
                                              "ranges": "nr1", **{k: facts[k] for k in ("ans_type", "sample_period_us",
                                                                                       "baudrate")}}))
        assert why is None, why
        self.raw_gen, self.rng, self.n, self.late = secrets.randbits(62) + 1, np.random.default_rng(1), 0, 0
        self.covered_ns = None
        assert facts["sample_period_us"] == SAMPLE_US

    def run(self) -> None:
        span_ns = (SAMPLES - 1) * SAMPLE_US * 1000
        due = time.monotonic_ns() + TURN_NS
        while not self.halt.is_set():
            time.sleep(max(0.0, (due - time.monotonic_ns()) * 1e-9))
            self._scan(time.monotonic_ns() - RECEIPT_NS - span_ns, span_ns)
            due += TURN_NS
            if time.monotonic_ns() > due:  # late by a whole turn: the sensor does not catch up
                self.late += 1
                due = time.monotonic_ns() + TURN_NS

    def _cover(self, now_ns: int, x: float, bearing) -> np.ndarray:
        """The slots ``MOCK_COVER`` hides now."""
        if COVER is None or (self.covered_ns is None and x < COVER[0]):
            return np.zeros(len(bearing), dtype=bool)
        if self.covered_ns is None:
            self.covered_ns = now_ns
            self.truth.event("lidar_covered", x=round(float(x), 3), for_s=COVER[1])
        if now_ns - self.covered_ns > COVER[1] * 1e9:
            return np.zeros(len(bearing), dtype=bool)
        return np.remainder(np.degrees(bearing) - COVER[2], 360.0) <= (COVER[3] - COVER[2]) % 360.0

    def _scan(self, first: int, span_ns: int) -> None:
        if LATE and self.blocks_now is not None and self.blocks_now.exists():
            self.rects, self.blocks_now = np.vstack((self.rects, LATE)), None
            self.truth.event("blocks_down", blocks=LATE)
        idx = np.arange(SAMPLES)
        # which slot the turn's first sample falls on differs from turn to turn, as on the truck: no slot is always empty
        shift = self.rng.uniform(0.0, 2.0)
        at = np.minimum(((np.arange(SLOTS) + shift) * SAMPLES / SLOTS).astype(int), SAMPLES - 1)
        poses = self.truth.at(first + idx * SAMPLE_US * 1000)
        mx, my, _mz, myaw = self.lidar.mount
        c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
        step = 2 * math.pi / (SLOTS - 1)  # the driver's: its last slot is +180 deg again
        ang = -math.pi + ((idx + 0.5) * SLOTS / SAMPLES - shift - 0.5) * step  # the middle of the slots it fills
        rays = poses[:, 0] + mx * c - my * s, poses[:, 1] + mx * s + my * c, poses[:, 2] + myaw + ang
        rmax = bench_lidar.SEEN_TO_M if self.view == "measured" else 12.0
        r = bench_lidar.cast(*rays, self.rects, rmax) if self.room is None else self.room.cast(*rays, rmax)
        # hidden or missed: NaN, the driver's word for a slot it has no sample of (+inf: a beam with no return)
        slots = (r + self.rng.normal(0.0, NOISE_M, SAMPLES))[at]
        ang = -math.pi + np.arange(SLOTS) * step
        r = bench_lidar.seen(ang, slots, self.lidar, self.view, self.rng)
        r[self._cover(first, poses[0, 0], ang + myaw)] = np.nan
        recv, pair = ra.clock_pair()
        msg = SimpleNamespace(
            ranges=r.astype(np.float32), intensities=[], angle_min=-math.pi, angle_increment=step,
            time_increment=span_ns * 1e-9 / (SLOTS - 1), scan_time=float(np.float32(span_ns * 1e-9)), range_min=0.05,
            range_max=16.0,  # the host drops a return past it
            header=SimpleNamespace(
                stamp=SimpleNamespace(sec=first // 10**9, nanosec=first % 10**9),
                frame_id=f"laser{ra.SDK_FORMAT_V2}#{self.run_id}.{self.start_id}"))
        out, why = self.stream.on_scan(first, msg.scan_time, recv, pair, frame_id=msg.header.frame_id)
        assert why is None, why
        self.n += 1
        self.sdk.send(ra.make_frame(msg, scan_id=self.n, recv_mono_ns=recv, sys_minus_mono_ns=pair, gen=out["gen"],
                                    stamp_kind=out["stamp_kind"], sdk=out["sdk"]))
        # the driver's own topic: stamped on the system clock before it fetched the scan, every empty slot +inf (upstream
        # has one word for "no return" and "no sample"; the host's reader takes both as unknown)
        msg.ranges = np.where(np.isfinite(r), r, np.inf).astype(np.float32)
        call = first + pair
        msg.header = SimpleNamespace(stamp=SimpleNamespace(sec=call // 10**9, nanosec=call % 10**9), frame_id="laser")
        self.raw.send(ra.make_frame(msg, scan_id=self.n, recv_mono_ns=recv, sys_minus_mono_ns=pair, gen=self.raw_gen,
                                    stamp_kind=ra.SOURCES["raw"][1]))


def drain_between_programs(hold: int) -> None:
    """The truck's USB drops every STATE while no program has the port open (DTR low; real_mcu_link.open_raw); a pty
    keeps them and gives the next program old ones first. So while nobody holds the board's executor lock (read in
    /proc/locks, never taken here), what waits on the pty is dropped."""
    st = os.fstat(hold)
    mine = f"{os.major(st.st_dev):02x}:{os.minor(st.st_dev):02x}:{st.st_ino}"
    with open("/proc/locks") as f:
        if not any(mine in line.split() for line in f):
            termios.tcflush(hold, termios.TCIFLUSH)


def main() -> int:
    ap = argparse.ArgumentParser(description="the mock day's world (TEST ONLY)")
    ap.add_argument("out", type=Path)
    ap.add_argument("scan_dir", type=Path)
    ap.add_argument("--model-arg", action="append", default=[])
    ap.add_argument("--build", type=Path, required=True)
    args = ap.parse_args()
    logins.install()  # the bench's own check of its new pty
    args.out.mkdir(parents=True, exist_ok=True)
    # the scan service's part: it is up before anything else and makes the folder the SLAM launcher puts its socket in
    # (/run/user/<uid>/forklift whatever $XDG_RUNTIME_DIR says), under the truck's umask (mock_*.sbatch)
    scan_service.make_scan_dir(args.scan_dir)
    if not real_slam_launch.sock_root().exists():  # beside the live service (the Jetson) it is that one's, left as it is
        scan_service.make_scan_dir(real_slam_launch.sock_root())
    fifo = args.out / "axis.fifo"
    os.mkfifo(fifo)
    base = None
    if "--steer-link" in args.model_arg:
        base = 0.66  # the MCU model's --steer-link-geometry default
        if "--steer-link-geometry" in args.model_arg:
            base = float(args.model_arg[args.model_arg.index("--steer-link-geometry") + 1].split(":")[1])
    truth = Truth(fifo, args.out, link_base_m=base)
    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    proc, _path, bench = rehearsal_bench.start("drive", args.out, args.build,
                                               ["--axis-log", str(fifo), *args.model_arg, *platform_args(args.model_arg, args.out)],
                                               3 * 3600 * 1000)
    hold = os.open(bench["pts"], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)  # the cable stays in between two programs
    reader = threading.Thread(target=truth.run, daemon=True)
    reader.start()
    while len(truth.hist) < 10 and not stop.is_set() and proc.poll() is None:
        time.sleep(0.05)
    lidar = Lidar(truth, args.scan_dir)
    lidar.start()
    truth.event("world_up", pallets=PALLETS, pts=bench["pts"], model_pid=proc.pid,
                steer_play="--steer-play" in args.model_arg or "--steer-link" in args.model_arg)
    while not stop.wait(0.05) and proc.poll() is None and lidar.is_alive() and reader.is_alive():
        drain_between_programs(hold)
        if (ask := args.out / "put.json").exists():
            truth.put(json.loads(ask.read_text()))
            ask.unlink()
    whole = proc.poll() is None and lidar.is_alive() and reader.is_alive()
    truth.event("world_down", whole=whole, model=proc.poll(), scans=lidar.n, late_scans=lidar.late,
                lidar_alive=lidar.is_alive(), truth_alive=reader.is_alive(), truth_lag_max_s=round(truth.lag_max_s, 4),
                guess_error_max_m=round(truth.guess_error_m, 4),
                raw=[lidar.raw.sent, lidar.raw.dropped], sdk=[lidar.sdk.sent, lidar.sdk.dropped])
    lidar.halt.set()
    os.close(hold)
    if proc.poll() is None:
        proc.terminate()
        proc.wait(timeout=10)
    reader.join(5)
    if reader.is_alive():
        truth.csv.flush()
    else:
        truth.close()
    return 0 if whole else 1


if __name__ == "__main__":
    sys.exit(main())
