"""The teleop console's camera picture (teleop console (b), plan docs/plans/2026-12-07-teleop-camera-rgb.md).

The D435i owner's colour callback hands each frame to ``tap`` (an SDK thread): one slot replaced with the latest frame,
no lock, no wait. A daemon worker reads the slot about 10 times a second, makes the JPEG itself (so its failure is this
display's, Codex plan review P2) and puts it in the console's ``MediaStore`` as ``camera_rgb``; the bridge's control
cycle only empties this display's events.

Display only: nothing drives or judges by it. A frame older than ``FRAME_STALE_S`` when the worker reads it is not
put, and the picture is dropped when no new frame came for ``SHOWN_STALE_S``. The owner's loss (the device removed:
the owner's own loss path), the device's frame time or number going back or repeating (a restart, e.g. RSUSB, that
the removal notice did not report -- final as in the owner's ring) or any failure in the worker turns this display off
for the session: the picture dropped, one ``display_off`` event, never a retry. The one exception is the start window
(#45): within ``START_RESET_S`` of the stream's first callback (host time) the device is still starting; a frame
number or time going back there takes the new numbering (``start_reset``), and the same frame again is skipped without
renewing the picture (``start_dup``)."""

from __future__ import annotations

import dataclasses
import math
import queue
import threading
import time
from pathlib import Path

import numpy as np

from console.live.server import encode_jpeg

NAME = "camera_rgb"
PERIOD_S = 0.1          # about 10 frames a second to the console
FRAME_STALE_S = 0.5     # a frame this old when read is not put
SHOWN_STALE_S = 1.0     # no new frame for this long: the picture is dropped
# #45 (Jetson survey teleop 2026-12-07): right after opening, the D435i depth stream's frame number went back 3 -> 1.
# Within this long of the stream's first callback (host monotonic, its entry stamp) the device is still
# starting, and going back there is not a restart. A time, not a frame number: the window must not depend on the fps
# (Codex #45 round 1 P2).
START_RESET_S = 2.0


def device_order(last: tuple | None, dev: tuple, since_first_ns: int) -> str:
    """``(frame number, device ms)`` of the last frame read and of this one, and this frame's host time since the
    stream's first callback -> ``"ok"`` (both went forward), ``"start_dup"`` (the very same frame again, inside the
    start window), ``"start_reset"`` (either went back or repeated, inside it) or ``"restart"`` (the same, past it:
    final)."""
    if last is None or (dev[0] > last[0] and dev[1] > last[1]):
        return "ok"
    if since_first_ns >= START_RESET_S * 1e9:
        return "restart"
    return "start_dup" if dev == last else "start_reset"


class CameraDisplay:
    def __init__(self, store, *, epoch: int, loss_probe=None) -> None:
        """``loss_probe``: the owner's lock-free probe (its loss reason once one was reported, else None)."""
        self.store, self.epoch, self.loss_probe = store, int(epoch), loss_probe
        self._slot: tuple | None = None  # (t1_ns, pixels, frame number, device ms): replaced whole by the tap
        self.off: str | None = None
        self.counts = {"put": 0, "stale": 0, "dropped": 0, "registered": 0, "start_reset": 0,
                       "start_dup": 0}
        # teleop console (e) design 1: ``gated`` (set by the bridge that ticks this display) -- the worker puts only
        # a frame the control cycle registered with the arbiter first (``tick``), under that frame's id
        self.gated = False
        self._released: tuple | None = None  # (frame id, slot tuple): replaced whole by the control thread
        self._ticked_t1: int | None = None
        self._events: queue.SimpleQueue = queue.SimpleQueue()
        self._last_t1: int | None = None
        self._first_t1: int | None = None  # the stream's first callback (tap): the start window (#45) runs from it
        self._fresh_t1: int | None = None  # the last frame read that was not a repeat: the picture's freshness
        self._last_dev: tuple | None = None  # (frame number, device ms) of the last frame read
        self._shown = False
        self._seq = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ---------------------------------------------------------------- the SDK's colour thread
    def tap(self, t1_ns: int, pixels, n=None, ts_ms=None, dom=None) -> None:
        """The owner's colour callback: the slot replaced (the latest wins); the first one also starts the start
        window (#45), so a late first read (a gated display's first tick) does not open it late (Codex #45 r2 P2)."""
        if self._first_t1 is None:
            self._first_t1 = int(t1_ns)
        self._slot = (int(t1_ns), pixels, n, ts_ms)

    # ---------------------------------------------------------------- the control thread
    def tick(self, arbiter) -> None:
        """Teleop console (e) design 1: at the cycle's start, at most one new frame from the slot gets the next id
        (increasing within the session), is registered with the arbiter at its callback entry time (the bridge's
        monotonic clock, never the device's) and only then released to the worker. Never raises into the cycle: a
        failure turns this display off."""
        if self.off is not None:
            return
        try:
            got = self._slot
            if got is None or got[0] == self._ticked_t1:
                return
            self._ticked_t1 = got[0]
            self._seq += 1
            arbiter.register_frame(self._seq, got[0] / 1e9)
            self.counts["registered"] += 1
            self._released = (self._seq, got)
        except Exception as exc:  # noqa: BLE001 -- display only: this display off, never the drive
            self._turn_off(f"{type(exc).__name__}: {exc}")

    def take_events(self) -> list:
        out = []
        while True:
            try:
                out.append(self._events.get_nowait())
            except queue.Empty:
                return out

    # ---------------------------------------------------------------- the worker
    def start(self, period_s: float = PERIOD_S) -> None:
        def loop() -> None:
            while not self._stop.wait(period_s):
                self.step(time.monotonic_ns())

        self._thread = threading.Thread(target=loop, name="teleop-console-camera", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():  # a start that failed left nothing to join
            self._thread.join(timeout=1.0)

    def step(self, now_ns: int) -> None:
        if self.off is not None:
            return
        try:
            lost = None if self.loss_probe is None else self.loss_probe()
            if lost is not None:
                self._turn_off(f"camera_lost: {lost}")
                return
            self._process(int(now_ns))
        except Exception as exc:  # noqa: BLE001 -- display only: any failure turns this display off, never the drive
            self._turn_off(f"{type(exc).__name__}: {exc}")

    def _process(self, now_ns: int) -> None:
        fid = None
        if self.gated:
            rel = self._released
            got = None if rel is None else rel[1]
            fid = None if rel is None else rel[0]
        else:
            got = self._slot
        if got is not None and got[0] != self._last_t1:
            t1, pixels, n, ts_ms = got
            self._last_t1 = t1
            first = t1 if self._first_t1 is None else self._first_t1
            order = "ok"
            if n is not None and ts_ms is not None:
                dev = (int(n), float(ts_ms))
                last = self._last_dev
                order = device_order(last, dev, t1 - first)
                if order == "restart":
                    self._turn_off(f"camera_restart: frame {last[0]} -> {dev[0]}, "
                                   f"device ms {last[1]:.3f} -> {dev[1]:.3f}")
                    return
                if order != "ok":
                    self.counts[order] += 1
                if order != "start_dup":
                    self._last_dev = dev
            if order != "start_dup":  # the same frame again (start window): not put, freshness not renewed
                self._fresh_t1 = t1
                if now_ns - t1 > FRAME_STALE_S * 1e9:
                    self.counts["stale"] += 1
                else:
                    self._put(t1, pixels, now_ns, fid)
        if self._shown and (self._fresh_t1 is None or now_ns - self._fresh_t1 > SHOWN_STALE_S * 1e9):
            self.store.drop(NAME)
            self._shown = False
            self.counts["dropped"] += 1

    def _put(self, t1: int, pixels, now_ns: int, fid: int | None = None) -> None:
        rgb = np.asarray(pixels)
        if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
            raise ValueError(f"colour frame is not rgb8: shape {rgb.shape}, {rgb.dtype}")
        jpeg = encode_jpeg(np.ascontiguousarray(rgb))
        if fid is None:  # ungated (b's own numbering); gated, the id the cycle registered
            self._seq += 1
            fid = self._seq
        h, w = rgb.shape[:2]
        head = {"t": "camera", "session_epoch": self.epoch, "frame_id": fid, "acquired_mono_ns": t1,
                "capture": {"domain": "host_monotonic", "stamp_ns": t1}, "calibration_version": 0,
                "format": "jpeg", "width": int(w), "height": int(h)}
        # the server sends this JPEG as it is, with the age as of each send (media_head)
        self.store.put(NAME, fid, {"jpeg": jpeg, "head": head, "stamp_ns": t1})
        self._shown = True
        self.counts["put"] += 1

    def _turn_off(self, why: str) -> None:
        self.off = why
        try:
            self.store.drop(NAME)
        except Exception:  # noqa: BLE001 -- the store itself failed: nothing more to clear
            pass
        self._shown = False
        self._events.put({"t": "display_off", "what": NAME, "why": why})


# ==================================================================== opening the camera (once, at start)
OPEN_DEADLINE_S = 8.0   # the start waits this long for the camera, then goes on without it (Codex plan review P2)
RESET_EXTRA_S = 30.0    # #27: once the opening thread began a hardware reset, the start waits this much longer
CONFIG = Path(__file__).resolve().parents[1] / "config" / "real"


class CameraUnavailable(Exception):
    """The console starts without the picture; the reason goes to the notes and the record. ``late``: past the
    deadline, what the opening thread may still open (``LateOpen``), closed at the session's end."""

    def __init__(self, why: str, late=None) -> None:
        super().__init__(why)
        self.late = late


class LateOpen:
    """What an opening thread past its deadline opened. That thread never stops a started camera itself -- an SDK stop
    while the truck drives could hold the interpreter lock across control cycles (Codex camera b r2 P2) -- it keeps it
    here, and the session's cleanup closes it after the DISARM. A hold never started is let go by the thread (the
    lock only, no SDK call)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.hold = None
        self._closed = False

    def keep(self, hold) -> None:
        with self._lock:
            closed = self._closed
            if not closed:
                self.hold = hold
        if closed:
            close_quietly(hold)  # the session already ended (after its DISARM): closed now (Codex r3 P3)

    def close(self) -> None:
        with self._lock:
            hold, self.hold, self._closed = self.hold, None, True
        if hold is not None:
            hold.close()


@dataclasses.dataclass
class OpenedCamera:
    display: CameraDisplay
    hold: object          # OwnerHold: closed after the console's media stop
    width: int            # the colour picture's width as sent (the welcome's max_width)
    model: dict | None    # camera_model for the page's overlay, None when it could not be made
    model_why: str | None
    depth: object | None = None   # teleop console (d): the depth display (not started), None when not made
    depth_why: str | None = None
    reset: dict | None = None     # #27: the one hardware reset made at the open (missing, still_missing, timings)


def open_camera(store, *, epoch: int, hold_factory, model_of=None, depth_of=None,
                deadline_s: float = OPEN_DEADLINE_S, reset=None, first_s: float | None = None,
                reset_extra_s: float = RESET_EXTRA_S, clock=time.monotonic) -> OpenedCamera:
    """Lock and start the D435i owner with colour in a thread of its own, the display tapped onto its colour callback
    before the start; wait ``deadline_s`` for it. Past the deadline the start goes on without the picture: that thread
    makes no further SDK call after the one it is in (no start once abandoned), lets a hold never started go, and keeps
    a started one in the error's ``late`` for the session's end. ``model_of(owner)`` -> camera_model; its failure
    leaves the picture on without the overlay. Raises ``CameraUnavailable`` with the reason.

    #27 (lead 2026-12-07): a started owner whose streams have not all delivered within ``first_s`` (and no loss
    reported -- a loss stays the loss path's) has its owner closed with the serial's lock kept, its device
    hardware-reset once (``reset``, ``d435i_owner.reset_device``) and a fresh owner built on that serial
    (``hold_factory(keep=(serial, lock))``), tapped again (``depth_of`` makes a fresh depth display) and started. The
    reset starts only before the deadline -- that check and the reset's mark are one step under the lock -- and while
    the reset call runs the start waits for it (it never overlaps the console's start; capped at twice
    ``reset_extra_s``), then ``reset_extra_s`` more for the fresh owner. What stays silent after it is said in
    ``reset`` (``still_missing``); the pictures that do come are kept (Codex #27 r1 P2-6)."""
    import d435i_owner as d4

    reset = d4.reset_device if reset is None else reset
    first_s = d4.FIRST_SAMPLE_S if first_s is None else float(first_s)
    done = threading.Event()
    lock = threading.Lock()
    box: dict = {"abandoned": False, "resetting": False}
    t_end = clock() + float(deadline_s)
    late = LateOpen()

    def abandoned() -> bool:
        with lock:
            return box["abandoned"]

    def settle(hold) -> None:
        if hold is None:
            return
        if getattr(hold, "started", False):
            late.keep(hold)
        else:
            close_quietly(hold)

    def work() -> None:
        hold, out, reset_info, missing = None, None, None, []
        try:
            hold = hold_factory()
            for attempt in (0, 1):
                if abandoned():
                    settle(hold)
                    return
                owner = hold.owner
                display = CameraDisplay(store, epoch=epoch, loss_probe=owner.loss_probe)
                owner.color_tap = display.tap
                depth, depth_why = None, None
                if depth_of is not None:
                    try:  # teleop console (d): its failure is the depth picture's only (Codex plan review P2)
                        depth = depth_of(owner)
                        owner.depth_tap = depth.tap
                    except Exception as exc:  # noqa: BLE001
                        owner.depth_tap, depth, depth_why = None, None, f"{type(exc).__name__}: {exc}"
                if abandoned():  # past the deadline while being tapped (Codex depth r1 P2): no start once abandoned
                    settle(hold)
                    return
                hold.start()
                missing = owner.wait_first(first_s)
                if owner.loss_probe() is not None:
                    missing = []  # a reported loss: the loss path's (the display turns itself off), never a reset
                if not missing or attempt == 1:
                    break
                if abandoned() or clock() >= t_end:  # past the deadline: no close for a reset either
                    settle(hold)
                    return

                def go(owner):
                    # after the close, one step under the lock (Codex #27 r2 P2-2/P2-4): a deadline passed or a loss
                    # reported meanwhile -> no reset; else the reset is marked before it is issued
                    with lock:
                        if box["abandoned"] or clock() >= t_end:
                            return "past_deadline"
                        if owner.loss_probe() is not None:
                            return f"lost:{owner.loss_probe()}"
                        box["resetting"] = True
                        return None

                def issue_ok():
                    # right before the command goes out (Codex #27 r3 P2-1): a start that gave up sends no reset
                    with lock:
                        if box["abandoned"]:
                            return False
                        box["issued_at"] = clock()
                        return True

                def reset_done():
                    with lock:
                        box["resetting"], box["reset_end"] = False, clock()

                old = hold
                try:
                    hold, info = d4.reset_and_rehold(old, lambda serial, lk: hold_factory(keep=(serial, lk)),
                                                     reset=reset, go=go, reset_done=reset_done, issue_ok=issue_ok)
                except Exception as exc:  # noqa: BLE001 -- the camera stays off, its reason said
                    hold = None
                    if getattr(old, "started", False) and getattr(old, "lock", None) is not None:
                        late.keep(old)  # its close raised: still streaming, closed (and released) at the end
                    if isinstance(exc, d4.ResetSkipped) and str(exc) == "past_deadline":
                        return  # the start went on without the picture; the old owner closed, its lock released
                    raise CameraUnavailable(f"camera_reset:{type(exc).__name__}: {exc}", late=late) from exc
                reset_info = {"missing": list(missing), **info}
            intr = getattr(owner.src, "color_intr", None)
            if not intr:
                raise CameraUnavailable("colour_not_opened")
            if reset_info is not None:
                reset_info["still_missing"] = list(missing)
            model, model_why = None, None
            if model_of is not None:
                try:
                    model = model_of(owner)
                except Exception as exc:  # noqa: BLE001 -- the overlay only: the picture stays on
                    model_why = f"{type(exc).__name__}: {exc}"
            out = OpenedCamera(display, hold, int(intr["width"]), model, model_why, depth, depth_why, reset_info)
        except BaseException as exc:  # noqa: BLE001 -- every failure is a reason; the console starts without it
            if abandoned():
                settle(hold)
                return
            close_quietly(hold)
            out = exc if isinstance(exc, CameraUnavailable) else CameraUnavailable(f"{type(exc).__name__}: {exc}")
        with lock:
            if box["abandoned"]:
                if isinstance(out, OpenedCamera):
                    late.keep(out.hold)
                return
            box["out"] = out
            done.set()

    try:
        threading.Thread(target=work, name="teleop-console-camera-open", daemon=True).start()
    except Exception as exc:  # noqa: BLE001 -- no thread to open it in (Codex camera b r2 P2): without the picture
        raise CameraUnavailable(f"{type(exc).__name__}: {exc}") from exc
    done.wait(deadline_s)
    with lock:
        extend = "out" not in box and (box["resetting"] or "reset_end" in box)
        if "out" not in box and not extend:
            box["abandoned"] = True
            raise CameraUnavailable(f"open_timeout: {deadline_s:g} s", late=late)
    if extend:
        # #27 (Codex r2 P2-2, r3 P2-1/P2-2), by phase: before the command goes out the reset may be given up (past
        # reset_extra_s; issue_ok then refuses it); once issued it is waited for -- never overlapping the console's
        # start -- up to the reset's own bound (beyond it the SDK hangs); after it the fresh owner gets reset_extra_s
        # from the reset's end, no other cap
        t_ext = clock()
        while True:
            done.wait(0.05)
            with lock:
                if "out" in box:
                    break
                now = clock()
                if box["resetting"] and "issued_at" not in box:
                    late_now = now >= t_ext + reset_extra_s
                elif box["resetting"]:
                    late_now = now >= box["issued_at"] + d4.RESET_GONE_S + d4.RESET_BACK_S + reset_extra_s
                else:
                    late_now = now >= box.get("reset_end", t_ext) + reset_extra_s
                if late_now:
                    box["abandoned"] = True
                    raise CameraUnavailable(f"open_timeout: {deadline_s:g} s + {reset_extra_s:g} s after a reset",
                                            late=late)
    out = box["out"]
    if isinstance(out, CameraUnavailable):
        raise out
    return out


def close_quietly(hold) -> None:
    if hold is None:
        return
    try:
        hold.close()
    except Exception:  # noqa: BLE001 -- a close that raised keeps the lock; the process end frees it
        pass


def hold_from_files(config: Path = CONFIG, keep=None):
    """The owner as the operating entry points build it (the same four files), colour on for the picture. ``keep``:
    ``(serial, lock)`` after a #27 reset (``hold_d435i``'s)."""
    import yaml

    from d435i_owner import hold_d435i
    from forklift_core.safety.real_watch import imu_config_from
    from forklift_core.sensors.camera_owner_cfg import camera_owner_from
    from forklift_core.sensors.depth_cfg import depth_config_from
    from forklift_core.sensors.imu_source import imu_source_config_from

    def load(name):
        return yaml.safe_load((config / name).read_text(encoding="utf-8"))

    if not (config / "camera_owner.yaml").exists():
        raise CameraUnavailable("no camera_owner.yaml")  # without it the owner opens no colour
    imu = imu_source_config_from(load("imu.yaml"))
    return hold_d435i(depth_config_from(load("depth.yaml")), camera_owner_from(load("camera_owner.yaml")),
                      accel_hz=imu.accel_hz, gyro_hz=imu.gyro_hz,
                      accel_gap_s=float(imu_config_from(load("safety_watch.yaml")).gap_max_s), colour=True, keep=keep)


# ==================================================================== the page's camera_model (overlay, display only)
_OPTICAL_FROM_LINK = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


def colour_camera_model(intr: dict, extr: dict | None, mount, *, rear_offset_m: float) -> dict:
    """camera_model (contract 3, as ``sim/isaac/live_runtime.live_camera_model``) for the colour picture as sent:
    the colour intrinsics, and the colour camera's camera_link placed from the rear axle on the floor at lift 0.
    ``mount``: the recognition feed's ``Mount`` (base_link <- depth optical, measured or nominal; z from base_link);
    ``extr``: the SDK's depth -> colour extrinsics (column-major rotation, metres), applied when known."""
    m = np.asarray(mount.transform, dtype=float)
    if extr is not None:
        colour_from_depth = np.eye(4)
        colour_from_depth[:3, :3] = np.asarray(extr["rotation"], dtype=float).reshape(3, 3).T  # column-major
        colour_from_depth[:3, 3] = np.asarray(extr["translation"], dtype=float)
        m = m @ np.linalg.inv(colour_from_depth)
    rotation = m[:3, :3] @ _OPTICAL_FROM_LINK
    w = math.sqrt(max(0.0, 1.0 + np.trace(rotation))) / 2.0
    if w < 1e-6:
        raise ValueError("camera mount turned half a turn: not a forward camera")
    q = [(rotation[2, 1] - rotation[1, 2]) / (4 * w), (rotation[0, 2] - rotation[2, 0]) / (4 * w),
         (rotation[1, 0] - rotation[0, 1]) / (4 * w), w]
    t = m[:3, 3]
    z = float(t[2]) + float(mount.base_z_m)
    if mount.rides_lift and getattr(mount, "lift_ref", None) == "lower_stop" and mount.lift_ref_m is not None:
        z -= float(mount.lift_ref_m)  # measured at the lower stop: the page adds the STATE lift reading
    return {"calibration_version": 0, "width": int(intr["width"]), "height": int(intr["height"]),
            "fx": float(intr["fx"]), "fy": float(intr["fy"]), "cx": float(intr["ppx"]), "cy": float(intr["ppy"]),
            "base_from_camera": {
                "frame": "camera_link (x forward, y left, z up) from the rear axle on the floor, lift 0",
                "xyz_m": [float(t[0]) + abs(float(rear_offset_m)), float(t[1]), z],
                "quaternion_xyzw": [float(v) for v in q]},
            "rides_lift": bool(mount.rides_lift)}


def model_from_files(owner, *, vehicle_yaml: Path, lift=None, config: Path = CONFIG) -> dict:
    """camera_model from depth.yaml's mount (checked against the opened serial) and the chassis URDF."""
    import yaml

    from forklift_core.live import real_recognition_feed as feed
    from forklift_core.live.real_depth import base_z_from_urdf
    from forklift_core.live.real_run import chassis_reference
    from forklift_core.plant.real_vehicle import chassis_model_path

    urdf = chassis_model_path(vehicle_yaml).parent / "forklift.urdf"
    _tip, rear, _carriage = chassis_reference(urdf)
    mount = feed.mount_from_depth(yaml.safe_load((config / "depth.yaml").read_text(encoding="utf-8")),
                                  base_z_m=float(base_z_from_urdf(urdf)), opened_serial=owner.serial,
                                  lower_stop_m=feed.lower_stop_reading_m(lift))
    return colour_camera_model(owner.src.color_intr, owner.src.color_extr, mount, rear_offset_m=rear)
