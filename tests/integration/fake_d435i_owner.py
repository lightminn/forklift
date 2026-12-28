"""TEST ONLY: a D435i owner hold with the shape ``d435i_owner.hold_d435i`` returns, for the operating HIL run
(tests/integration/test_real_run_operating_imu.py through real_operating_child.py; 5b-2b, design 3).

The face streams level accelerometer samples (``gravity``, as the shipped ``level_ref``; ``shake``: one sample's standard
deviation per axis) at 200 Hz with the host's monotonic clock as the device time while a consumer is attached; a ``lose``
file named in the config makes the owner report ``device_removed`` the way the real owner does (probe first, then the consumer). Every holder step is logged to
``owner_log`` (one JSON line each) so the test can see the lock, the start, the close and the release.

``real_lock`` takes the real per-serial camera lock (``device_lock.DeviceLock``) for the hold, released after the close,
so ``real_calibrate invalidate-mount`` racing the run is refused as on the vehicle; ``invalidate_before_lock`` runs the
real ``invalidate-mount`` on the run's depth.yaml after prep has read it and before the lock (Codex 5b-2b r1 P2-4)."""

from __future__ import annotations

import json
import math
import os
import random
import threading
import time
from pathlib import Path

WHEELBASE_M = 0.66  # the model's
ROLLS_MPS = 0.005


class AxisTurn:
    """The model truck's own turn out of its axis log (mcu_model.c: MCU us, ..., the wheels' rad/s, host ns, a mark, the steered
    wheel's own angle where the link is loose)."""

    def __init__(self, path, wheels_seed=None) -> None:
        """``wheels_seed``: the truck turns beside its wheels as ``truck_errors.Truth`` of that seed has it."""
        from forklift_core.plant.real_vehicle import load_real_vehicle
        from truck_errors import Beside

        root = Path(__file__).resolve().parents[2]
        self.radius = load_real_vehicle(root / "config/real/vehicle.yaml").wheel_radius_m
        self.path, self.off, self.buf, self.last = path, 0, b"", None
        self.beside = None if wheels_seed is None else Beside(int(wheels_seed))
        self.now = (0.0, False)
        self.rows = []  # (host ns, heading rad, rolling s), where ``keep``
        self.keep, self.yaw, self.rolled_s = False, 0.0, 0.0

    def read(self) -> tuple[float, bool]:
        """(rad/s, whether it rolls) over the ticks written since the last call; as it was, with none."""
        try:
            with open(self.path, "rb") as f:
                f.seek(self.off)
                data = f.read()
        except FileNotFoundError:
            return self.now
        self.off += len(data)
        *lines, self.buf = (self.buf + data).split(b"\n")
        turned = spent = way = 0.0
        for line in lines:
            q = line.split()
            t, v = int(q[0]), (float(q[5]) * self.radius[0] + float(q[6]) * self.radius[1]) / 2
            if self.last is not None:
                dt = (t - self.last) * 1e-6
                more = v * math.tan(float(q[9] if len(q) > 9 else q[4])) / WHEELBASE_M * dt
                if self.beside is not None and v:
                    more += self.beside(v * dt, more)
                turned, spent, way = turned + more, spent + dt, way + abs(v) * dt
                self.yaw, self.rolled_s = self.yaw + more, self.rolled_s + (dt if abs(v) > ROLLS_MPS else 0.0)
            self.last = t
            if self.keep:
                self.rows.append((int(q[7]), self.yaw, self.rolled_s))
        if spent > 0.0:
            self.now = (turned / spent, way / spent > ROLLS_MPS)
        return self.now


class _Log:
    def __init__(self, path):
        self.path = path
        self._later = []  # lines kept in memory on the control thread, written by the owner's thread (Codex r4 P2)
        self._guard = threading.Lock()

    def later(self, event, ns, **kw):
        with self._guard:
            self._later.append((event, ns, kw))

    def flush(self):
        with self._guard:
            rows, self._later = self._later, []
        for event, ns, kw in rows:
            self.put(event, ns=ns, **kw)

    def put(self, event, ns=None, **kw):
        ns = time.monotonic_ns() if ns is None else ns  # an instant taken by the caller: before it acted
        with open(self.path, "a", encoding="utf-8") as f:
            f.write(json.dumps({"event": event, "ns": ns, **kw}) + "\n")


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
        self.gravity, self.shake = tuple(cfg.get("gravity", (0.0, 0.0, 9.81))), tuple(cfg.get("shake", (0.0, 0.0, 0.0)))
        self.gyro_bias, self.turn, self.axis_log = cfg.get("gyro_bias"), None, cfg.get("axis_log")
        self.gyro_unseen = float(cfg.get("gyro_unseen", 0.0))
        self.gyro_seed = cfg.get("gyro_seed")  # the truck turns beside its wheels (truck_errors.Beside)
        self.lose_file = cfg.get("lose_file")
        self.lose_at = cfg.get("lose_at")  # None: between samples; "cap": after a read's 64th item; "lock": queue lock held
        # "once" or "always" written there: one sample, or every one from then on, received ``late_ms`` after it was taken,
        # as a program held up in its receiving thread has them (the truck 2026-12-28)
        self.late_file, self.late_ms, self._late_ns = cfg.get("late_file"), float(cfg.get("late_ms", 0.0)), 0
        self._cap_armed = False
        self.log = log
        self.guard = threading.Lock()
        self.consumer = None
        self.running = False
        self.lost = None
        self._halt = threading.Event()
        self._thread = None
        self.first_missing: list = []  # #27: see wait_first
        if cfg.get("reads") is not None:  # c-relook HIL: a frame ring for the recognition feed (fake_recognition.py)
            from fake_recognition import FakeRing

            self.ring = FakeRing(cfg["mount_record"])

    def imu_face(self):
        return FakeFace(self)

    def wait_first(self, timeout_s, **_kw):
        """#27: the streams this owner reports silent at the start (the config's ``first_missing``, one list per
        owner made, in order; none = every stream came)."""
        return list(self.first_missing)

    def loss_probe(self):
        return self.lost

    def _lose(self, reason, *, on_control_thread=False):
        ns = time.monotonic_ns()
        self.lost = self.lost or reason  # the probe first, as the real owner
        if on_control_thread:  # no file I/O inside the loop's read: the gate's budget is the run's, not the fake's
            self.log.later("lost", ns, reason=reason)
        else:
            self.log.put("lost", ns=ns, reason=reason)  # the instant before the probe was set
        c = self.consumer
        if c is not None and c[1] is not None:
            c[1](reason)

    def _source(self):
        c = self.consumer
        return getattr(c[0], "__self__", None) if c is not None else None  # ImuSource.on_sample's instance

    def _arm_cap(self):
        """The loss raised inside the loop's next full read, right after its 64th item (IMU_BATCH, the read's cap):
        200 samples queued first, the source's ``samples``/``_take`` wrapped on this instance (TEST ONLY)."""
        src = self._source()
        orig_samples, orig_take = src.samples, src._take  # noqa: SLF001
        count = {"n": 0}

        def samples(upto_ns, limit):
            count["n"] = 0
            return orig_samples(upto_ns, limit)

        def take(*a):
            item = orig_take(*a)
            count["n"] += 1
            if self._cap_armed and count["n"] == 64:
                self._cap_armed = False
                self.log.later("cap_reached", time.monotonic_ns(), items=count["n"])
                self._lose("device_removed", on_control_thread=True)
            return item

        src.samples, src._take = samples, take  # noqa: SLF001
        self._cap_armed = True
        on_sample = self.consumer[0]
        for _ in range(200):
            dev_us = (time.monotonic_ns() // 1000) % (1 << 32)
            on_sample("a", dev_us, dev_us / 1000.0, "hardware_clock", self._accel())

    def _lose_under_lock(self):
        """The probe set while this thread holds the source's queue lock for 600 ms: the loop's reads must answer the
        loss without waiting for it; the consumer's loss call after the release (TEST ONLY)."""
        src = self._source()
        with src._lock:  # noqa: SLF001
            ns = time.monotonic_ns()
            self.lost = "device_removed"
            self.log.put("lost", ns=ns, reason="device_removed", under_lock=True)
            time.sleep(0.6)
        self.log.put("lock_released")
        c = self.consumer
        if c is not None and c[1] is not None:
            c[1]("device_removed")

    def _gyro(self):
        """0 on and on, or with ``gyro_bias`` (rad/s): that about the vertical, the noise of the truck's (0.14 deg/s), the turn
        the model truck really makes (its axis log, written some 50 ms behind) and, rolling, ``gyro_unseen`` (rad/s) more."""
        if self.gyro_bias is None:
            return (0.0, 0.0, 0.0)
        if self.turn is None:
            self.turn = AxisTurn(self.axis_log, self.gyro_seed)
        rate, rolls = self.turn.read()
        w = self.gyro_bias + rate + (self.gyro_unseen if rolls else 0.0)
        g = math.sqrt(sum(v * v for v in self.gravity))
        return tuple(w * v / g + random.gauss(0.0, 0.0025) for v in self.gravity)

    def _accel(self):
        return tuple(random.gauss(g, s) for g, s in zip(self.gravity, self.shake, strict=True))

    def _run(self):
        period = 1.0 / self.hz
        nxt = time.monotonic()
        while not self._halt.is_set():
            self.log.flush()
            if self.lose_file and self.lost is None and not self._cap_armed and os.path.exists(self.lose_file):
                if self.lose_at == "cap":
                    self._arm_cap()
                elif self.lose_at == "lock":
                    self._lose_under_lock()
                else:
                    self._lose("device_removed")
            with self.guard:
                c = self.consumer if self.lost is None else None
                if c is not None:
                    taken = time.monotonic_ns()
                    late = self._late()
                    dev_us = ((time.monotonic_ns() - self._late_ns if late != "once" else taken) // 1000) % (1 << 32)
                    c[0]("a", dev_us, dev_us / 1000.0, "hardware_clock", self._accel())
                    c[0]("g", dev_us, dev_us / 1000.0, "hardware_clock", self._gyro())
            nxt += period
            self._halt.wait(max(0.0, nxt - time.monotonic()))

    def _late(self):
        """The late file seen: this sample waits its ``late_ms`` here."""
        if self.late_file is None or not os.path.exists(self.late_file):
            return None
        with open(self.late_file, encoding="utf-8") as f:
            how = f.read()
        if not how:
            return None
        self.late_file = None
        self.log.later("late", time.monotonic_ns(), how=how)
        time.sleep(self.late_ms / 1000.0)
        self._late_ns = int(self.late_ms * 1e6) if how == "always" else 0
        return how

    def start(self):
        self.running = True
        self._thread = threading.Thread(target=self._run, name="fake-d435i", daemon=True)
        self._thread.start()

    def close(self):
        self._halt.set()
        if self._thread is not None:
            self._thread.join(5)
        self.log.flush()
        self.running = False


class FakeHold:
    def __init__(self, owner, log, lock=None, close_fails=False):
        self.owner, self.log, self.lock = owner, log, lock
        self.started = False
        self.close_fails = close_fails  # PR-c2: a camera that will not close (the run keeps its lock, exit 1)

    def start(self):
        self.started = True
        self.log.put("started")
        self.owner.start()

    def close(self):
        if self.started:
            self.owner.close()
            self.log.put("closed")
        if self.close_fails:
            self.log.put("close_failed")
            raise OSError("fake camera close failure")  # before the release: the lock stays held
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

    if cfg.get("lock_root"):
        from forklift_core.sensors import device_lock

        # the test process's lock directory, as tests/conftest.py sets it there (a tmp root, not in a container)
        device_lock.RUN_USER_ROOT = cfg["lock_root"]
        device_lock.in_container = lambda: False

    def make(cfgs, keep=None):
        if keep is not None:  # #27: rebuilt after a reset on the same serial, under the lock held across it
            log.put("locked", keep=True, serial=keep[0])
            owner = FakeOwner(cfg, log)
            plan = cfg.get("first_missing") or []
            owner.first_missing = plan[made["n"]] if made["n"] < len(plan) else []
            made["n"] += 1
            return FakeHold(owner, log, keep[1], close_fails=bool(cfg.get("close_fails")))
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
        owner = FakeOwner(cfg, log)
        plan = cfg.get("first_missing") or []
        owner.first_missing = plan[made["n"]] if made["n"] < len(plan) else []
        made["n"] += 1
        return FakeHold(owner, log, lock, close_fails=bool(cfg.get("close_fails")))

    made = {"n": 0}

    def reset_device(serial):
        """#27: the hardware reset, logged (``reset_fails``: refused as the real one when the device does not return)."""
        log.put("reset", serial=serial)
        if cfg.get("reset_fails"):
            from d435i_owner import CameraResetFailed

            raise CameraResetFailed(f"camera_reset_failed: {serial} not back within 15 s")
        return {"gone_s": 0.5, "back_s": 3.0}

    make.reset_device = reset_device
    return make
