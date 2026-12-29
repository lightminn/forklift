"""The teleop console's depth picture (teleop console (d), plan docs/plans/2026-12-07-teleop-camera-depth.md).

The D435i owner's depth callback hands each frame to ``tap`` (an SDK thread): one slot replaced with the latest frame,
no lock, no wait. A daemon worker reads the slot about 5 times a second, colours it (no return black, ``RANGE_M``
from near to far through a fixed colour table), makes the JPEG and puts it in the console's ``MediaStore`` as
``camera_depth``; the bridge's control cycle only empties this display's events.

Display only: nothing drives or judges by it. The rules are the colour picture's (tools/teleop_camera.CameraDisplay):
a frame older than ``FRAME_STALE_S`` when read is not put, the picture is dropped after ``SHOWN_STALE_S`` without a
new frame, and the owner's loss, the device's frame number or time going back or repeating, or any failure in the
worker turns this display off for the session -- the picture dropped, one ``display_off`` event, never a retry,
except inside the colour picture's start window (#45: the depth stream's number went back 3 -> 1 right after
opening). It is a class of its own (no control-cycle gate): the teleop video mode (e) changes the colour display,
not this one."""

from __future__ import annotations

import queue
import threading
import time

import numpy as np

from console.live.server import encode_jpeg
from teleop_camera import START_RESET_S, device_order  # noqa: F401 -- the colour picture's rule, one copy

NAME = "camera_depth"
PERIOD_S = 0.2          # about 5 pictures a second
FRAME_STALE_S = 0.5
SHOWN_STALE_S = 1.0
RANGE_M = (0.2, 4.0)    # the colour table's near and far ends; nearer or farther takes the end colour


# near (warm) to far (cool), none black: black is kept for no return; the page draws its legend from these
STOPS = ((255, 60, 30), (255, 200, 40), (70, 210, 90), (40, 150, 230), (70, 50, 170))
MAX_HZ = 5


def _lut() -> np.ndarray:
    """256 colours through ``STOPS``, evenly spaced over ``RANGE_M``."""
    stops = np.array(STOPS, float)
    x = np.linspace(0.0, len(stops) - 1, 256)
    i = np.minimum(x.astype(int), len(stops) - 2)
    f = (x - i)[:, None]
    return np.round(stops[i] * (1 - f) + stops[i + 1] * f).astype(np.uint8)


LUT = _lut()


def colour_depth(z16, depth_scale: float) -> np.ndarray:
    """z16 counts x ``depth_scale`` metres -> rgb8 through ``LUT`` over ``RANGE_M``; 0 (no return) black."""
    z = np.asarray(z16)
    if z.ndim != 2 or z.dtype != np.uint16:
        raise ValueError(f"depth frame is not z16: shape {z.shape}, {z.dtype}")
    near, far = RANGE_M
    m = z.astype(np.float32) * float(depth_scale)
    k = np.clip((m - near) / (far - near) * 255.0, 0.0, 255.0).astype(np.uint8)
    rgb = LUT[k]
    rgb[z == 0] = 0
    return rgb


class DepthDisplay:
    def __init__(self, store, *, epoch: int, loss_probe=None) -> None:
        self.store, self.epoch, self.loss_probe = store, int(epoch), loss_probe
        self.forks = self.intrinsics = None  # (forklift_core.live.fork_shown.ForkShown, the owner's depth_intrinsics()): the forks' height
        self._slot: tuple | None = None  # (t1_ns, z16, frame number, device ms, depth scale): replaced whole
        self.off: str | None = None
        self.counts = {"put": 0, "stale": 0, "dropped": 0, "start_reset": 0, "start_dup": 0}
        self._events: queue.SimpleQueue = queue.SimpleQueue()
        self._last_t1: int | None = None
        self._first_t1: int | None = None  # the stream's first callback (tap): the start window (#45) runs from it
        self._fresh_t1: int | None = None  # the last frame read that was not a repeat: the picture's freshness
        self._last_dev: tuple | None = None
        self._shown = False
        self._seq = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ---------------------------------------------------------------- the SDK's depth thread
    def tap(self, t1_ns: int, z16, n=None, ts_ms=None, depth_scale=None) -> None:
        """The owner's depth callback: the slot replaced (the latest wins); the first one also starts the start
        window (#45)."""
        if self._first_t1 is None:
            self._first_t1 = int(t1_ns)
        self._slot = (int(t1_ns), z16, n, ts_ms, depth_scale)

    # ---------------------------------------------------------------- the control thread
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

        self._thread = threading.Thread(target=loop, name="teleop-console-depth", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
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
        got = self._slot
        if got is not None and got[0] != self._last_t1:
            t1, z16, n, ts_ms, scale = got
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
                    self._put(t1, z16, scale, now_ns)
                    self._fork(t1, z16, scale, now_ns)
        if self._shown and (self._fresh_t1 is None or now_ns - self._fresh_t1 > SHOWN_STALE_S * 1e9):
            self.store.drop(NAME)
            self._shown = False
            self.counts["dropped"] += 1

    def _put(self, t1: int, z16, scale, now_ns: int) -> None:
        if scale is None or not float(scale) > 0:
            raise ValueError(f"no depth scale: {scale!r}")
        rgb = colour_depth(z16, float(scale))
        jpeg = encode_jpeg(rgb)
        if self._stop.is_set():  # stopped while encoding past the stop's join (Codex depth r1 P3): nothing more put
            return
        self._seq += 1
        h, w = rgb.shape[:2]
        head = {"t": "depth", "session_epoch": self.epoch, "frame_id": self._seq, "acquired_mono_ns": t1,
                "capture": {"domain": "host_monotonic", "stamp_ns": t1}, "format": "jpeg", "width": int(w),
                "height": int(h), "range_m": [float(RANGE_M[0]), float(RANGE_M[1])]}
        self.store.put(NAME, self._seq, {"head": head, "body": jpeg, "stamp_ns": t1})
        self._shown = True
        self.counts["put"] += 1

    def _fork(self, t1: int, z16, scale, now_ns: int) -> None:
        if self.forks is None:
            return
        try:
            i = self.intrinsics()
            if i is not None:
                self.forks.frame(z16, scale, [float(i[x]) for x in ("fx", "fy", "ppx", "ppy")], t1, now_ns)
        except Exception as exc:  # noqa: BLE001 -- the picture goes on without it
            self.forks = None
            self._events.put({"t": "fork_height_off", "why": f"{type(exc).__name__}: {exc}"})

    def _turn_off(self, why: str) -> None:
        self.off = why
        try:
            self.store.drop(NAME)
        except Exception:  # noqa: BLE001
            pass
        self._shown = False
        self._events.put({"t": "display_off", "what": NAME, "why": why})
