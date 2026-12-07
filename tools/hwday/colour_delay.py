#!/usr/bin/env python3
"""Hardware day row 12a: the D435i colour delay bound (docs/plans/2026-12-07-teleop-video-mode.md design 8).

Run on the Jetson (``bash tools/hwday/jetson_colour_delay.sh``) with the operating colour profile, unchanged, the
truck standing, the camera looking at the Jetson's own screen. The screen shows an 8-bit number as eight large blocks
(white = set, left = most significant). The number is a Gray code that changes every 0.5 s, one block per change, so a
frame caught mid-change reads the old number, the new one or none -- never a third -- and a number repeats only every
256 changes (128 s, longer than any delay this can accept). The monotonic time just before each change is requested
is logged.

A short calibration first (all white, all black, each block alone) finds where each block falls in the picture.

1. First sight. For each change, the first of ``RUN`` consecutive frames (unreadable ones break a run) showing its
   number gives ``t1 - change`` (``t1``: the callback's entry time, the owner's monotonic clock). A number never seen
   counts as missed and is reported, not filled in.
2. Every frame (Codex impl r2 P1-3: the vehicle applies the bound to each frame, not to the first of a showing). Each
   frame's device timestamp ``ts`` (the device's own clock: ``hardware_clock`` only -- librealsense falls back to the
   host's arrival time without metadata, which would measure nothing, Codex impl r3 P1-1) is its capture time plus
   an unknown offset D. A first-sight frame was captured no earlier than its change less one exposure
   (``EXPOSURE_S``), so each correctly paired first sight gives D <= ts_f - change + exposure. The median of those
   within ``WINDOW_S`` is such a bound as long as most of them are paired correctly -- a minimum would follow a single
   misread pair below D (Codex impl r3 P1-2) -- plus the clocks' drift over the window (``DRIFT_PPM``, r3 P2-1); every
   frame's delay is at most ``t1 - ts + that``. A window with fewer than ``MIN_WINDOW`` first sights leaves its frames
   uncovered, and a first-sight offset far below the others there is a mis-paired frame: either way the run is not a
   measurement.

The screen's own latency only makes both larger: a safe upper bound. Writes p50, p99 and max of both, the proposed
``delay_bound_s`` (the larger max rounded up to 10 ms) with the profile fingerprint and whether the owner can approve
it. The operator copies the value into ``config/real/camera_owner.yaml`` with ``basis: measured`` and that day's record
as ``basis_doc`` -- the user's decision, as for every measured value. Pass: both maxima <= 0.25 s (design 2a), at least
95 % of changes seen, every frame covered, an approvable fingerprint; otherwise video teleop stays off."""

from __future__ import annotations

import argparse
import bisect
import datetime as _dt
import json
import sys
import time
from pathlib import Path

import numpy as np

BLOCKS = 8
CYCLE = 1 << BLOCKS    # changes before a number repeats
PERIOD_S = 0.5
FLIPS = 360            # about 3 minutes
HOLD_S = 1.0           # each calibration pattern
SETTLE_S = 0.5         # its frames from this far into the hold
PASS_S = 0.25          # design 2a: the bound leaves the drive 0.25 s of the 0.5 s video age
STRIDE = 2             # every second pixel each way
MIN_CONTRAST = 40.0    # grey levels between a block's white and black
LOW, HIGH = 0.35, 0.65  # a block between these fractions of its black-to-white range is unreadable
TAIL_S = 1.0           # frames still read after the last change
RUN = 2                # a number counts as shown from the first of RUN consecutive frames showing it
MIN_PAIRED = 0.95      # the share of changes that must be seen for a pass (a camera lost mid-run is no bound)
EXPOSURE_S = 0.034     # a frame decoded as the new number began exposing at most this long before the change
WINDOW_S = 10.0        # first-sight offsets used for a frame: within this much host time (clock drift)
MISPAIR_S = 0.1        # a first-sight offset this far below its window's median: a mis-paired frame
MIN_WINDOW = 5         # first sights a frame's window needs (the median stays a bound with a few misread pairs)
DRIFT_PPM = 500        # device against host clock over a window, several times a crystal's (Codex impl r3 P2-1)
DOMAIN = "hardware_clock"  # the only device time domain that is the device's own clock (frame_ring's too)
EXIT_PASS, EXIT_OVER = 0, 4  # anything else: not measured
NS = 1_000_000_000


# ------------------------------------------------------------------------------------------------ the number
def number(k: int) -> int:
    """The number shown at change ``k``: the Gray code of k mod CYCLE."""
    g = k % CYCLE
    return g ^ (g >> 1)


def bits(n: int) -> list[bool]:
    """The blocks, left to right (most significant first)."""
    return [bool((n >> (BLOCKS - 1 - i)) & 1) for i in range(BLOCKS)]


def from_bits(b) -> int:
    return sum(1 << (BLOCKS - 1 - i) for i, on in enumerate(b) if on)


# ------------------------------------------------------------------------------------------------ the picture
def grey(rgb) -> np.ndarray:
    a = np.asarray(rgb, dtype=np.float32)
    if a.ndim == 3:
        a = a[..., :3].mean(axis=2)
    return a[::STRIDE, ::STRIDE]


def masks_from(white, black, singles) -> list[tuple[np.ndarray, float, float]]:
    """Each block's pixels (lit when that block alone is white, not when another one is) and its black and white
    levels there. ``white``/``black``/``singles`` are RGB frames (or their averages). Raises ValueError when a block
    was not seen."""
    w, b = grey(white), grey(black)
    lit = [(grey(s) - b) > 0.5 * np.maximum(w - b, MIN_CONTRAST) for s in singles]
    out = []
    for i, m in enumerate(lit):
        own = m & ~np.logical_or.reduce([lit[j] for j in range(len(lit)) if j != i]) & ((w - b) >= MIN_CONTRAST)
        if not own.any():
            raise ValueError(f"block {i} not seen (aim the camera at the whole screen, check the contrast)")
        out.append((own, float(b[own].mean()), float(w[own].mean())))
    return out


def decode(rgb, masks) -> int | None:
    """The number a frame shows, None when any block is between black and white (mid-change or unlit)."""
    g = grey(rgb)
    out = []
    for m, lo, hi in masks:
        f = (float(g[m].mean()) - lo) / (hi - lo)
        if f < LOW:
            out.append(False)
        elif f > HIGH:
            out.append(True)
        else:
            return None
    return from_bits(out)


# ------------------------------------------------------------------------------------------------ the analysis
def pair(changes: list[tuple[int, int]], frames: list[tuple]) -> dict:
    """``changes``: (monotonic ns just before the change, number), in order; ``frames``: (t1 ns, decoded number or
    None[, ts ns]). Each change pairs with the first frame after it that starts RUN consecutive frames (an unreadable
    one breaks the run, Codex impl r2 P1-1) showing its number, before the same number's next change. ``first``:
    (change index, frame index into the t1-sorted frames)."""
    frames = sorted(frames, key=lambda f: f[0])
    times = [f[0] for f in frames]
    delays, missed, first = [], [], []
    for k, (c, n) in enumerate(changes):
        end = changes[k + CYCLE][0] if k + CYCLE < len(changes) else None
        i = bisect.bisect_right(times, c)
        hit = None
        while i + RUN <= len(frames) and (end is None or frames[i][0] < end):
            if all(frames[i + j][1] == n for j in range(RUN)):
                hit = i
                break
            i += 1
        if hit is None:
            missed.append(k)
        else:
            delays.append(int(frames[hit][0] - c))
            first.append((k, hit))
    return {"delays_ns": delays, "missed": missed, "first": first, "frames": frames,
            "unreadable": sum(1 for f in frames if f[1] is None)}


def frame_bounds(changes, frames, first) -> dict:
    """Every frame's delay bound from the device timestamps (see the module text, step 2). ``frames`` as sorted by
    ``pair`` with ``ts`` (ns) third; ``first`` from ``pair``."""
    if not first:
        return {"bounds_ns": [], "uncovered": len(frames), "mispaired": 0, "why": "no first sight"}
    if any(len(f) < 3 or f[2] is None for f in frames):
        return {"bounds_ns": [], "uncovered": len(frames), "mispaired": 0,
                "why": f"frames without a {DOMAIN} device timestamp"}
    pts = sorted((frames[i][0], frames[i][2] - changes[k][0] + int(EXPOSURE_S * NS)) for k, i in first)
    at = [p[0] for p in pts]
    off = np.array([p[1] for p in pts], dtype=np.int64)
    win = int(WINDOW_S * NS)
    drift = -(-int(WINDOW_S * NS) * DRIFT_PPM // 1_000_000)  # the offset can move this much across a window
    mispaired = 0
    for j, (t, o) in enumerate(pts):
        lo, hi = bisect.bisect_left(at, t - win), bisect.bisect_right(at, t + win)
        if o < np.median(off[lo:hi]) - MISPAIR_S * NS:
            mispaired += 1
    bounds, uncovered = [], 0
    for f in frames:
        lo, hi = bisect.bisect_left(at, f[0] - win), bisect.bisect_right(at, f[0] + win)
        if hi - lo < MIN_WINDOW:
            uncovered += 1
            continue
        d = int(np.ceil(np.median(off[lo:hi])))  # Codex impl r3 P1-2: a median, not the smallest
        bounds.append(int(f[0] - f[2] + d + drift))
    return {"bounds_ns": bounds, "uncovered": uncovered, "mispaired": mispaired, "why": None}


def _stats(ns) -> dict:
    d = np.asarray(ns, dtype=np.float64) / 1e9
    if d.size == 0:
        return {"p50_s": None, "p99_s": None, "max_s": None}
    return {"p50_s": float(np.percentile(d, 50)), "p99_s": float(np.percentile(d, 99)), "max_s": int(max(ns)) / 1e9}


def summary(delays_ns, *, missed, unreadable: int, changes: int, profile_sha256: str | None,
            frames: dict | None = None, approvable: bool = True) -> dict:
    """``frames``: ``frame_bounds``' result (None: the per-frame step did not run -- never a pass)."""
    s = {"changes": int(changes), "paired": len(delays_ns), "missed": len(missed), "unreadable": int(unreadable),
         "profile_sha256": profile_sha256, "approvable": bool(approvable), "pass_max_s": PASS_S,
         "method": "screen flip, docs/plans/2026-12-07-teleop-video-mode.md design 8 (screen latency included: an "
                   "upper bound)", "first_sight": _stats(delays_ns)}
    fb = frames or {"bounds_ns": [], "uncovered": None, "mispaired": None, "why": "not run"}
    s["every_frame"] = {**_stats(fb["bounds_ns"]), "frames": len(fb["bounds_ns"]), "uncovered": fb["uncovered"],
                        "mispaired": fb["mispaired"]}
    maxima = [m for m in (s["first_sight"]["max_s"], s["every_frame"]["max_s"]) if m is not None]
    if not maxima:
        return {**s, "delay_bound_s": None, "pass": False, "why": "no change paired"}
    max_ns = int(round(max(maxima) * NS))
    s["delay_bound_s"] = -(-max_ns // 10_000_000) / 100  # rounded up to 10 ms in whole ns (no float ceiling error)
    why = None
    if len(delays_ns) / max(1, changes) < MIN_PAIRED:  # Codex impl r1 P2-1
        why = f"only {len(delays_ns) / max(1, changes):.0%} of changes paired (needs {MIN_PAIRED:.0%})"
    elif fb["why"] is not None:
        why = f"every-frame bound: {fb['why']}"
    elif fb["uncovered"] or fb["mispaired"]:
        why = f"every-frame bound: {fb['uncovered']} frames uncovered, {fb['mispaired']} mis-paired first sights"
    elif not approvable:  # Codex impl r2 P2-5: the bridge would not turn video on with this fingerprint
        why = "the opened profile's fingerprint is not approvable (unknown SDK, host, image or device)"
    elif max_ns / NS > PASS_S:
        why = f"max {max_ns / NS:.3f} s over {PASS_S} s"
    return {**s, "pass": why is None, "why": why}


def write(s: dict, path: Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(s, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return path


# ------------------------------------------------------------------------------------------------ the run
class Collector:
    """The owner's colour callback (an SDK thread): raw frames kept while calibrating, decoded ones after."""

    def __init__(self) -> None:
        self.raw: list[tuple[int, np.ndarray]] = []
        self.masks = None
        self.frames: list[tuple[int, int | None, int | None]] = []

    def tap(self, t1_ns, pixels, n=None, ts_ms=None, dom=None) -> None:
        if self.masks is None:
            self.raw.append((int(t1_ns), np.array(pixels, copy=True)))
        else:
            # a timestamp in another domain (the host's arrival time) is no device timestamp (Codex impl r3 P1-1)
            ts = None if ts_ms is None or dom != DOMAIN else int(round(float(ts_ms) * 1e6))
            self.frames.append((int(t1_ns), decode(pixels, self.masks), ts))

    def mean_between(self, t0: int, t1: int) -> np.ndarray:
        got = [p.astype(np.float32) for t, p in self.raw if t0 <= t < t1]
        if not got:
            raise RuntimeError("no colour frames during calibration (is the camera streaming?)")
        return np.mean(got, axis=0)


class Screen:
    """The blocks on a full-screen Tk window."""

    def __init__(self) -> None:
        import tkinter as tk

        self.root = tk.Tk()
        self.root.attributes("-fullscreen", True)
        self.root.configure(background="black", cursor="none")
        w, h = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        self.canvas = tk.Canvas(self.root, width=w, height=h, background="black", highlightthickness=0)
        self.canvas.pack()
        gap = w // 60
        bw = (w - (BLOCKS + 1) * gap) // BLOCKS
        self.blocks = [self.canvas.create_rectangle(gap + i * (bw + gap), h // 6, gap + i * (bw + gap) + bw,
                                                    5 * h // 6, fill="black", width=0) for i in range(BLOCKS)]
        self.pump(0.5)

    def show(self, on) -> None:
        for r, lit in zip(self.blocks, on):
            self.canvas.itemconfigure(r, fill="white" if lit else "black")
        self.root.update()

    def pump(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.root.update()
            time.sleep(0.002)

    def close(self) -> None:
        self.root.destroy()


def calibrate(screen: Screen, col: Collector):
    def held(on):
        t = time.monotonic_ns()
        screen.show(on)
        screen.pump(HOLD_S)
        m = col.mean_between(t + int(SETTLE_S * 1e9), t + int(HOLD_S * 1e9))
        col.raw = []  # one hold's frames at a time (about 30 colour frames)
        return m

    white, black = held([True] * BLOCKS), held([False] * BLOCKS)
    singles = [held([j == i for j in range(BLOCKS)]) for i in range(BLOCKS)]
    return masks_from(white, black, singles)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path,
                    default=Path("data/hwday") / _dt.date.today().isoformat() / "colour_delay.json")
    ap.add_argument("--flips", type=int, default=FLIPS)
    args = ap.parse_args(argv)

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # tools/ for the operating camera owner
    from teleop_camera import close_quietly, hold_from_files

    col = Collector()
    hold = hold_from_files()
    try:
        hold.owner.color_tap = col.tap
        hold.start()
        profile = hold.owner.profile_sha256
        approvable = bool(getattr(hold.owner, "approvable", False))
        screen = Screen()
        try:
            col.masks = calibrate(screen, col)
            changes = []
            nxt = time.monotonic()
            for k in range(args.flips):
                screen.pump(max(0.0, nxt - time.monotonic()))
                n = number(k)
                changes.append((time.monotonic_ns(), n))  # just before the change is requested (r3 P1-1)
                screen.show(bits(n))
                nxt += PERIOD_S
            screen.pump(TAIL_S)
        finally:
            screen.close()
    finally:
        close_quietly(hold)
    r = pair(changes, list(col.frames))
    fb = frame_bounds(changes, r["frames"], r["first"])
    s = summary(r["delays_ns"], missed=r["missed"], unreadable=r["unreadable"], changes=len(changes),
                profile_sha256=profile, frames=fb, approvable=approvable)
    print(json.dumps(s, indent=2, ensure_ascii=False))
    print(f"written: {write(s, args.out)}")
    return EXIT_PASS if s["pass"] else EXIT_OVER


if __name__ == "__main__":
    sys.exit(main())
