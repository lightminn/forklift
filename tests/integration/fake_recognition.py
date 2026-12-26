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
- ``c_aside_m``: C reads it this far aside; ``deck``: the camera then has it where it is while the forks go in, and steers;
- ``c_says``: what every C read says of the openings however near (``bundled_decision``'s reasons; ``opening_blocked``
  marks them blocked).

- ``truth``: the mock day's world folder; the pallet and the truck are then where that world has them (``truth_now``,
  ``pallet_now``), not ``pallet`` and the wheels' odometry;
- ``no_depth``: a C's frames carry no depth ahead; else they show the pallet's true face there (``blade_way.ahead_cells``).

Everything after the read (the votes, the C window, the handoff, the plan, the gates) is the run's own."""

from __future__ import annotations

import json
import math
import struct
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from forklift_core.perception import blade_way as bw

MS = 1_000_000
PERIOD_NS, TAKE_NS = 33 * MS, 10 * MS  # 30 Hz; a frame's acquisition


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
    from forklift_core.perception import bundled_decision as bd

    where: dict = {}
    made = real_run._real_recognition  # noqa: SLF001

    def keep_box(prep, owner, spec_pair, closers, clock, box, record_dir=None, **_):  # no deck to look at here
        where.update(box=box, rear_offset_m=float(prep.rear_offset_m))  # the loop is put in the box later
        got = made(prep, owner, spec_pair, closers, clock, box, record_dir)
        if cfg.get("deck"):
            got[0].setup.deck_look = Deck()
        return got

    class Deck:
        """The camera on the pallet's deck while the forks go in (``feed.DeckLook``), steering: every tick, without error."""

        n = seen_n = 0

        def step(self, now_ns, face, tip_x_m, odom, rear_x_m, odom_ns):
            (cx, cy, yaw), rear = places()
            half = float(cfg["depth_m"]) / 2
            _, side, off = compose(inverse((cx - half * math.cos(yaw), cy - half * math.sin(yaw), yaw)), rear)
            self.seen, self.n = (side, math.remainder(off, math.tau)), self.n + 1
            self.seen_n += 1
            return {"why": "", "side_true_m": side} if self.n % 10 == 0 else None

        def end(self):
            n, self.n, self.seen = self.n, 0, None
            return {"reads": n} if n else None

        seen = None

    def places():
        """The pallet's and the rear axle's places, in one frame."""
        if cfg.get("truth") is None:
            return cfg["pallet"], where["box"]["loop"].odom_pose
        at = Path(cfg["truth"])
        return struct.unpack("<3d", (at / "pallet_now").read_bytes()), struct.unpack("<7d", (at / "truth_now").read_bytes())[1:4]

    def make_read(mount, pool=None, gate=None):
        cam_x = float(mount.transform[0, 3])

        def read(frames, spec, stage, params, through):
            (cx, cy, true_yaw), rear = (tuple(float(v) for v in at) for at in places())
            yaw = true_yaw - (math.radians(float(cfg.get("b_err_deg", 0.0))) if stage == "B" else 0.0)
            half = float(cfg["depth_m"]) / 2
            face_odom = (cx - half * math.cos(yaw), cy - half * math.sin(yaw), yaw)
            if stage == "B":
                along, aside = (float(v) for v in cfg.get("b_off_m", (0.0, 0.0)))
                face_odom = compose(face_odom, (along, aside, 0.0))
            else:
                face_odom = compose(face_odom, (0.0, float(cfg.get("c_aside_m", 0.0)), 0.0))
            x, y, turn = compose(inverse(base_pose(rear, where["rear_offset_m"])), face_odom)
            lens = x - cam_x
            sure = stage == "B" or lens <= float(cfg.get("c_sure_m", 9.0))
            seen = len(frames) if sure else min(len(frames), int(cfg.get("c_far_frames", 0)))
            says = [] if stage == "B" else [*cfg.get("c_says", ()), *(() if sure else ("opening_unobserved",))]
            with open(cfg["log"], "a", encoding="utf-8") as f:
                f.write(json.dumps({"stage": stage, "ns": time.monotonic_ns(), "rear_odom": rear, "lens_to_face_m": lens,
                                    "seen": seen, "n": len(frames)}) + "\n")
            entry = bd.Entry(x, y, turn, "unconfirmed" if says else "confirmed_shape", tuple(says), True, lens,
                             blocked="opening_blocked" in says)
            cells = None if stage == "B" else ahead_cells(x, not cfg.get("no_depth"))
            return feed.Reads([bd.FrameRead((entry,) if k < seen else (), ahead=cells) for k in range(len(frames))])

        return read

    read_pool.WORKERS = 0
    feed.make_read = make_read
    real_run._real_recognition = keep_box  # noqa: SLF001
