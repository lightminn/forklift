"""TEST ONLY: a D435i owner hold with the shape ``d435i_owner.hold_d435i`` returns, for the operating HIL run
(tests/integration/test_real_run_operating_imu.py through real_operating_child.py; 5b-2b, design 3).

The face streams level accelerometer samples (gravity on +z, as the shipped ``level_ref``) at 200 Hz with the host's
monotonic clock as the device time while a consumer is attached; a ``lose`` file named in the config makes the owner
report ``device_removed`` the way the real owner does (probe first, then the consumer). Every holder step is logged to
``owner_log`` (one JSON line each) so the test can see the lock, the start, the close and the release.

``real_lock`` takes the real per-serial camera lock (``device_lock.DeviceLock``) for the hold, released after the close,
so ``real_calibrate invalidate-mount`` racing the run is refused as on the vehicle; ``invalidate_before_lock`` runs the
real ``invalidate-mount`` on the run's depth.yaml after prep has read it and before the lock (Codex 5b-2b r1 P2-4)."""

from __future__ import annotations

import json
import os
import threading
import time


class _Log:
    def __init__(self, path):
        self.path = path

    def put(self, event, **kw):
        with open(self.path, "a", encoding="utf-8") as f:
            f.write(json.dumps({"event": event, "ns": time.monotonic_ns(), **kw}) + "\n")


class FakeFace:
    def __init__(self, owner):
        self.owner = owner

    def start(self, on_sample, on_lost=None):
        o = self.owner
        with o.guard:
            if not o.running:
                raise RuntimeError("the owner is not started (its holder starts it)")
            o.consumer = (on_sample, on_lost)
            lost = o.lost
        o.log.put("attached")
        if lost is not None and on_lost is not None:
            on_lost(lost)

    def stop(self):
        o = self.owner
        with o.guard:
            c, o.consumer = o.consumer, None
            lost = o.lost
        o.log.put("detached")
        if lost is not None and c is not None and c[1] is not None:
            c[1](lost)

    def loss_probe(self):
        return self.owner.lost

    def profile_info(self):
        o = self.owner
        return {"actual": {"gyro_hz": 200, "accel_hz": o.hz}, "rate_fallback": None,
                "owner": {"serial": o.serial, "profile_sha256": o.profile, "approvable": o.approvable}}


class FakeOwner:
    def __init__(self, cfg, log):
        self.serial, self.profile = cfg["serial"], cfg["profile"]
        self.approvable, self.hz = bool(cfg.get("approvable", True)), int(cfg.get("hz", 200))
        self.lose_file = cfg.get("lose_file")
        self.lose_burst = int(cfg.get("lose_burst", 0))
        self.log = log
        self.guard = threading.Lock()
        self.consumer = None
        self.running = False
        self.lost = None
        self._halt = threading.Event()
        self._thread = None

    def imu_face(self):
        return FakeFace(self)

    def loss_probe(self):
        return self.lost

    def _lose(self, reason):
        self.lost = self.lost or reason  # the probe first, as the real owner
        self.log.put("lost", reason=reason)
        c = self.consumer
        if c is not None and c[1] is not None:
            c[1](reason)

    def _burst(self):
        """``lose_burst`` samples back to back before the loss, the probe set half way while the callback still
        delivers: the loss lands behind more than one read's worth (IMU_BATCH) with the queue lock busy."""
        c = self.consumer
        for i in range(self.lose_burst):
            if i == self.lose_burst // 2:
                self.lost = "device_removed"
                self.log.put("probe_set")
            if c is not None:
                dev_us = (time.monotonic_ns() // 1000) % (1 << 32)
                c[0]("a", dev_us, dev_us / 1000.0, "hardware_clock", (0.0, 0.0, 9.81))

    def _run(self):
        period = 1.0 / self.hz
        nxt = time.monotonic()
        while not self._halt.is_set():
            if self.lose_file and self.lost is None and os.path.exists(self.lose_file):
                self._burst()
                self._lose("device_removed")
            with self.guard:
                c = self.consumer if self.lost is None else None
                if c is not None:
                    dev_us = (time.monotonic_ns() // 1000) % (1 << 32)
                    c[0]("a", dev_us, dev_us / 1000.0, "hardware_clock", (0.0, 0.0, 9.81))
                    c[0]("g", dev_us, dev_us / 1000.0, "hardware_clock", (0.0, 0.0, 0.0))
            nxt += period
            self._halt.wait(max(0.0, nxt - time.monotonic()))

    def start(self):
        self.running = True
        self._thread = threading.Thread(target=self._run, name="fake-d435i", daemon=True)
        self._thread.start()

    def close(self):
        self._halt.set()
        if self._thread is not None:
            self._thread.join(5)
        self.running = False


class FakeHold:
    def __init__(self, owner, log, lock=None):
        self.owner, self.log, self.lock = owner, log, lock
        self.started = False

    def start(self):
        self.started = True
        self.log.put("started")
        self.owner.start()

    def close(self):
        if self.started:
            self.owner.close()
            self.log.put("closed")
        if self.lock is not None:
            self.lock.release()
        self.log.put("released")


def _invalidate(inv: dict, serial: str, log) -> None:
    import sys
    from pathlib import Path

    tools = str(Path(__file__).resolve().parents[2] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    import real_calibrate as rc

    cfg = Path(inv["cfg"])
    paths = rc.Paths(depth=cfg / "depth.yaml", watch=cfg / "safety_watch.yaml", lidar=cfg / "lidar.yaml",
                     vehicle=cfg / "vehicle.yaml", s10=Path(inv["s10"]), records=Path(inv["records"]))
    log.put("invalidated", code=rc.main(["invalidate-mount", "--serial", serial], paths=paths))


def factory(cfg: dict):
    """``owner_factory(cfgs)`` for ``run_real``: the camera lock (refused when ``busy``), the configs prep kept logged,
    a file appended under the lock when ``mutate_on_lock`` names one (a re-mount between prep and the open)."""
    log = _Log(cfg["owner_log"])

    def make(cfgs):
        if cfg.get("busy"):
            from forklift_core.sensors.device_lock import CameraBusy

            log.put("busy")
            raise CameraBusy(cfg["serial"], 4242)
        if cfg.get("invalidate_before_lock"):
            _invalidate(cfg["invalidate_before_lock"], cfg["serial"], log)
        lock = None
        if cfg.get("real_lock"):
            from forklift_core.sensors.device_lock import DeviceLock

            lock = DeviceLock(cfg["serial"]).acquire()  # CameraBusy propagates as from the real holder
        log.put("locked", approval=None if cfgs.approval is None else cfgs.approval.decision_id,
                accel_hz=cfgs.imu.accel_hz, gap_max_s=cfgs.gap_max_s)
        if cfg.get("mutate_on_lock"):
            with open(cfg["mutate_on_lock"], "a", encoding="utf-8") as f:
                f.write("\n# changed while the run held the camera\n")
        return FakeHold(FakeOwner(cfg, log), log, lock)

    return make
