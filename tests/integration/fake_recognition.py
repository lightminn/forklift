"""TEST ONLY: the camera's readings for the operating HIL run with recognition on (C's relook;
docs/design/2026-12-22-c-relook-mission-path.md). Nothing here looks at pixels: ``FakeRing`` hands out frame times, and
the read puts one bundled pallet, fixed in the odometry frame, where the truck's own odometry -- the board model's
encoder counts -- says the lens is. So whether a C reads the pallet depends on where the truck really drove to:

- ``pallet``: its true centre (x, y, yaw) in odom; ``depth_m``: its deck depth;
- ``b_err_deg``: B reads the pallet turned this much less than it is (about its centre), C reads it as it is;
- ``c_read_min_m``: a C whose lens stands nearer the face than this reads nothing.

Everything after the read (the votes, the C window, the handoff, the plan, the gates) is the run's own."""

from __future__ import annotations

import json
import math
import time
from types import SimpleNamespace

MS = 1_000_000
PERIOD_NS, TAKE_NS = 33 * MS, 10 * MS  # 30 Hz; a frame's acquisition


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

    def keep_box(prep, owner, spec_pair, closers, clock, box, record_dir=None):
        where.update(box=box, rear_offset_m=float(prep.rear_offset_m))  # the loop is put in the box later
        return made(prep, owner, spec_pair, closers, clock, box, record_dir)

    def make_read(mount, pool=None, gate=None):
        cam_x = float(mount.transform[0, 3])
        cx, cy, true_yaw = (float(v) for v in cfg["pallet"])

        def read(frames, spec, stage, params, through):
            yaw = true_yaw - (math.radians(float(cfg.get("b_err_deg", 0.0))) if stage == "B" else 0.0)
            half = float(cfg["depth_m"]) / 2
            face_odom = (cx - half * math.cos(yaw), cy - half * math.sin(yaw), yaw)
            rear = tuple(float(v) for v in where["box"]["loop"].odom_pose)
            x, y, turn = compose(inverse(base_pose(rear, where["rear_offset_m"])), face_odom)
            lens = x - cam_x
            seen = stage == "B" or lens >= float(cfg.get("c_read_min_m", 0.0))
            with open(cfg["log"], "a", encoding="utf-8") as f:
                f.write(json.dumps({"stage": stage, "ns": time.monotonic_ns(), "rear_odom": rear, "lens_to_face_m": lens,
                                    "seen": seen, "n": len(frames)}) + "\n")
            entry = bd.Entry(x, y, turn, "confirmed_shape", (), True, lens)
            return feed.Reads([bd.FrameRead((entry,) if seen else ()) for _ in frames])

        return read

    read_pool.WORKERS = 0
    feed.make_read = make_read
    real_run._real_recognition = keep_box  # noqa: SLF001
