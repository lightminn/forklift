#!/usr/bin/env python3
"""Hardware day row 12a: the D435i colour delay bound (docs/plans/2026-12-07-teleop-video-mode.md design 8).

Run on the Jetson (``bash tools/hwday/jetson_colour_delay.sh``) with the operating colour profile, unchanged, the
truck standing, the camera looking at the Jetson's own screen. The screen shows a 4-bit number as four large blocks
(white = set, left = most significant). The number is a Gray code that changes every 0.5 s, one block per change, so a
frame caught mid-change reads the old number, the new one or none -- never a third -- and a number repeats only every
16 changes (8 s). The monotonic time just before each change is requested is logged.

A short calibration first (all white, all black, each block alone) finds where each block falls in the picture. Then,
for each change, the first colour callback (its entry time ``t1``, the owner's monotonic clock) whose frame decodes to
that number gives ``t1 - change``. A frame showing an older number, or an unreadable one, is never paired with a newer
change; a number never seen is reported missed, not filled in. The screen's own latency is included, which only makes
the value larger: a safe upper bound.

Writes p50, p99, max and a proposed ``delay_bound_s`` (the max rounded up to 10 ms) with the profile fingerprint. The
operator copies the value into ``config/real/camera_owner.yaml`` with ``basis: measured`` and that day's record as
``basis_doc`` -- the user's decision, as for every measured value. Pass: max <= 0.25 s (design 2a); otherwise video
teleop stays off."""

from __future__ import annotations

import argparse
import bisect
import datetime as _dt
import json
import sys
import time
from pathlib import Path

import numpy as np

PERIOD_S = 0.5
FLIPS = 360            # about 3 minutes
HOLD_S = 1.0           # each calibration pattern
SETTLE_S = 0.5         # its frames from this far into the hold
PASS_S = 0.25          # design 2a: the bound leaves the drive 0.25 s of the 0.5 s video age
STRIDE = 2             # every second pixel each way
MIN_CONTRAST = 40.0    # grey levels between a block's white and black
LOW, HIGH = 0.35, 0.65  # a block between these fractions of its black-to-white range is unreadable
TAIL_S = 1.0           # frames still read after the last change
RUN = 2                # a number counts as shown from the first of RUN readable frames in a row showing it
MIN_PAIRED = 0.95      # the share of changes that must pair for a pass (a camera lost mid-run is no bound)
EXIT_PASS, EXIT_OVER = 0, 4  # anything else: not measured


# ------------------------------------------------------------------------------------------------ the number
def number(k: int) -> int:
    """The number shown at change ``k``: the Gray code of k mod 16."""
    g = k % 16
    return g ^ (g >> 1)


def bits(n: int) -> list[bool]:
    """The four blocks, left to right (most significant first)."""
    return [bool((n >> (3 - i)) & 1) for i in range(4)]


def from_bits(b) -> int:
    return sum(1 << (3 - i) for i, on in enumerate(b) if on)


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
        own = m & ~np.logical_or.reduce([lit[j] for j in range(4) if j != i]) & ((w - b) >= MIN_CONTRAST)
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
def pair(changes: list[tuple[int, int]], frames: list[tuple[int, int | None]]) -> dict:
    """``changes``: (monotonic ns just before the change, number), in order; ``frames``: (t1 ns, decoded number or
    None). Each change pairs with the first frame after it that starts a run of RUN readable frames showing its
    number, before the same number's next change (Codex impl r1 P1-2: one misread frame never makes a short delay;
    a misread can only make it longer)."""
    frames = sorted(frames, key=lambda f: f[0])
    readable = [f for f in frames if f[1] is not None]
    times = [f[0] for f in readable]
    delays, missed = [], []
    for k, (c, n) in enumerate(changes):
        end = changes[k + 16][0] if k + 16 < len(changes) else None
        i = bisect.bisect_right(times, c)
        hit = None
        while i + RUN <= len(readable) and (end is None or readable[i][0] < end):
            if all(readable[i + j][1] == n for j in range(RUN)):
                hit = readable[i][0] - c
                break
            i += 1
        if hit is None:
            missed.append(k)
        else:
            delays.append(int(hit))
    return {"delays_ns": delays, "missed": missed, "unreadable": sum(1 for f in frames if f[1] is None)}


def summary(delays_ns, *, missed, unreadable: int, changes: int, profile_sha256: str | None) -> dict:
    d = np.asarray(delays_ns, dtype=np.float64) / 1e9
    s = {"changes": int(changes), "paired": int(d.size), "missed": len(missed), "unreadable": int(unreadable),
         "profile_sha256": profile_sha256, "pass_max_s": PASS_S, "method": "screen flip, docs/plans/"
         "2026-12-07-teleop-video-mode.md design 8 (screen latency included: an upper bound)"}
    if d.size == 0:
        return {**s, "p50_s": None, "p99_s": None, "max_s": None, "delay_bound_s": None, "pass": False,
                "why": "no change paired"}
    max_ns = int(max(delays_ns))
    bound = -(-max_ns // 10_000_000) / 100  # rounded up to 10 ms, in whole ns steps (no float ceiling error)
    return {**s, "p50_s": float(np.percentile(d, 50)), "p99_s": float(np.percentile(d, 99)), "max_s": max_ns / 1e9,
            "delay_bound_s": bound, **_verdict(max_ns / 1e9, d.size / max(1, changes))}


def _verdict(max_s: float, share: float) -> dict:
    if share < MIN_PAIRED:  # Codex impl r1 P2-1: a few pairs are not the run's bound
        return {"pass": False, "why": f"only {share:.0%} of changes paired (needs {MIN_PAIRED:.0%})"}
    if max_s > PASS_S:
        return {"pass": False, "why": f"max {max_s:.3f} s over {PASS_S} s"}
    return {"pass": True, "why": None}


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
        self.frames: list[tuple[int, int | None]] = []

    def tap(self, t1_ns, pixels, n=None, ts_ms=None) -> None:
        if self.masks is None:
            self.raw.append((int(t1_ns), np.array(pixels, copy=True)))
        else:
            self.frames.append((int(t1_ns), decode(pixels, self.masks)))

    def mean_between(self, t0: int, t1: int) -> np.ndarray:
        got = [p.astype(np.float32) for t, p in self.raw if t0 <= t < t1]
        if not got:
            raise RuntimeError("no colour frames during calibration (is the camera streaming?)")
        return np.mean(got, axis=0)


class Screen:
    """Four blocks on a full-screen Tk window."""

    def __init__(self) -> None:
        import tkinter as tk

        self.root = tk.Tk()
        self.root.attributes("-fullscreen", True)
        self.root.configure(background="black", cursor="none")
        w, h = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        self.canvas = tk.Canvas(self.root, width=w, height=h, background="black", highlightthickness=0)
        self.canvas.pack()
        gap = w // 40
        bw = (w - 5 * gap) // 4
        self.blocks = [self.canvas.create_rectangle(gap + i * (bw + gap), h // 6, gap + i * (bw + gap) + bw,
                                                    5 * h // 6, fill="black", width=0) for i in range(4)]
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

    white, black = held([True] * 4), held([False] * 4)
    singles = [held([j == i for j in range(4)]) for i in range(4)]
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
    s = summary(r["delays_ns"], missed=r["missed"], unreadable=r["unreadable"], changes=len(changes),
                profile_sha256=profile)
    print(json.dumps(s, indent=2, ensure_ascii=False))
    print(f"written: {write(s, args.out)}")
    return EXIT_PASS if s["pass"] else EXIT_OVER


if __name__ == "__main__":
    sys.exit(main())
