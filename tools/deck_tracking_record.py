"""What the deck reader (``perception/deck_tracking.py``) reads on the recorded way in and out of 2026-12-21, against a reference
that is neither the wheels nor the pallet: the truck's turn from the far wall in the colour picture, its way sideways from
the floor's texture with that turn known. The numbers of docs/validation/2026-12-27-insert-deck-tracking.md.

    python tools/deck_tracking_record.py REC LOGS      REC: z16.bin, rgb.bin, frames.jsonl; LOGS: insert_near/deep/out .jsonl

The colour is the camera's own picture, not laid over the depth (device.json says otherwise): it goes by the colour's
intrinsics and the factory's depth-to-colour pose. The reader runs as the truck's: the floor found once, at the stand."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO)]

from forklift_core.geometry import RigidTransform  # noqa: E402
from forklift_core.perception import deck_tracking as dt  # noqa: E402
from forklift_core.perception.scene_dataset import SceneInput  # noqa: E402
from forklift_core.sensors.rgbd import PinholeIntrinsics  # noqa: E402
from forklift_core.survey.pallet_align import carried  # noqa: E402

K = PinholeIntrinsics(640, 480, 388.812, 388.812, 318.654, 238.558, "camera_optical_frame")
KC = (605.98, 605.84, 330.43, 247.19)  # the colour stream's fx, fy, cx, cy
RC = np.array([[0.9999752, 0.0068194, 0.0017525], [-0.0068084, 0.9999574, -0.0062302], [-0.0017949, 0.0062181, 0.9999791]])
TC = np.array([0.014754, -1.1e-5, 1.5e-4])  # depth to colour
LENS_X, REAR_X, TIP_X, TRACK_M = 0.619, 0.34, 0.95, 0.36
MOUNT = RigidTransform("camera_optical_frame", "base_link", np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]]), np.array([LENS_X, 0, 0.27]))
NEAR_STAND = (1.095, -0.0059, math.radians(0.07))  # the standing look's face there (pallet_look.py)
BINS = ((0.45, 0.62), (0.35, 0.45), (0.25, 0.35), (0.13, 0.25))


class Record:
    def __init__(self, rec: Path, logs: Path):
        self.t = np.array([json.loads(x)["wall"] for x in (rec / "frames.jsonl").open()])
        self.z = np.memmap(rec / "z16.bin", "<u2", "r", shape=(len(self.t), 480, 640))
        self.c = np.memmap(rec / "rgb.bin", "u1", "r", shape=(len(self.t), 480, 640, 3))
        self.legs = {}
        for leg in ("deep", "out"):
            for path in logs.glob(f"*insert_{leg}_*.jsonl"):
                rows = [json.loads(x) for x in path.open()]
                ticks = np.array([(r["wall_ms"] / 1000, *r["travel"]) for r in rows if r["e"] == "tick"])
                if len(ticks) and self.t[0] < ticks[0, 0] and ticks[-1, 0] < self.t[-1]:
                    self.legs[leg] = ticks  # of this recording

    def at(self, t):
        return int(np.searchsorted(self.t, t))

    def wheels(self, leg, t):
        a = self.legs[leg]
        return np.interp(t, a[:, 0], a[:, 1]), np.interp(t, a[:, 0], a[:, 2])


def pose_of(f):  # the rear axle on the pallet's frame, and back
    dx, dy, c, s = -REAR_X - f[0], -f[1], math.cos(f[2]), math.sin(f[2])
    return c * dx + s * dy, -s * dx + c * dy, -f[2]


def face_of(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return -REAR_X - p[0] * c - p[1] * s, p[0] * s - p[1] * c, -p[2]


def reads(rec, leg, face, cam):
    """(rows of (s, frame, lens to face, x, y, yaw, y at the tips, width), the face at the end, ms a read)."""
    f, a = dt.DeckFollow(TIP_X), rec.legs[leg]
    pose, was, rows, took = pose_of(face), rec.wheels(leg, a[0, 0] - 1), [], []
    for k in range(rec.at(a[0, 0] - 1), rec.at(a[-1, 0] + 0.5)):
        w = rec.wheels(leg, rec.t[k])
        pose, was = carried(pose, w[0] - was[0], w[1] - was[1], TRACK_M), w
        d = rec.z[k] * 0.001
        d[d == 0] = np.nan
        scene = SceneInput(np.zeros((480, 640, 3), np.uint8), d, K, cam or MOUNT, 0, "device", "replay")
        t0 = time.perf_counter()
        got, at = dt.read_scene(scene, f.expected(rec.t[k], face_of(pose)), refit=cam is None)
        took.append(time.perf_counter() - t0)
        f.took(rec.t[k], got)
        if got.face:
            cam, pose, (x, y, yaw) = at, pose_of(got.face), got.face
            rows.append((rec.t[k], k, x - LENS_X, x, y, yaw, y + (TIP_X - x) * math.tan(yaw), got.wide_m or np.nan))
    return np.array(rows), face_of(pose), float(np.median(took)) * 1e3


# --- the reference -----------------------------------------------------------------------------------------------------
SIFT, WALL = cv2.SIFT_create(3000, contrastThreshold=0.02), cv2.SIFT_create(3000, contrastThreshold=0.015)


def matched(da, db, ratio):
    pairs = [p for p in cv2.BFMatcher().knnMatch(da, db, k=2) if len(p) == 2 and p[0].distance < ratio * p[1].distance]
    return [p[0].queryIdx for p in pairs], [p[0].trainIdx for p in pairs]


def turn(rec, ka, kb):
    """The truck's turn between two frames by the far wall (left positive)."""
    at = []
    for k in (ka, kb):
        mask = np.zeros((480, 640), np.uint8)
        mask[:240, 105:440] = 255
        kp, d = WALL.detectAndCompute(cv2.GaussianBlur(cv2.cvtColor(np.asarray(rec.c[k]), cv2.COLOR_RGB2GRAY), (0, 0), 0.8), mask)
        at.append((np.array([p.pt for p in kp]), d))
    i, j = matched(at[0][1], at[1][1], 0.75)
    m, _ = cv2.estimateAffinePartial2D(at[0][0][i], at[1][0][j], ransacReprojThreshold=1.0)
    c = np.array(KC[2:])
    return math.atan((m[:, :2] @ c + m[:, 2] - c)[0] / KC[0])


def heights(z):
    v, p = (np.arange(480)[:, None] - K.cy) / K.fy, math.radians(2.04)
    return 0.339 - z * (v * math.cos(p) + math.sin(p)), z * (math.cos(p) - v * math.sin(p))


def points(z, keep):
    v, u = np.nonzero(keep)
    d = z[v, u]
    return np.stack(((u - K.cx) / K.fx * d, (v - K.cy) / K.fy * d, d), 1)


def floor_of(rec, k):
    z = rec.z[k] * 0.001
    h, x = heights(z)
    p = points(z, (np.abs(h) < 0.05) & (x > 0.45) & (x < 1.8) & (z > 0))
    keep = np.ones(len(p), bool)
    for tol in (0.03, 0.015, 0.01, 0.008):
        m = p[keep].mean(0)
        n = np.linalg.eigh(np.cov((p[keep] - m).T))[1][:, 0]
        keep = np.abs((p - m) @ n) < tol
    n = RC @ (n if n[1] < 0 else -n)
    ahead = np.array([0, 0, 1.0]) - n[2] * n
    ahead /= np.linalg.norm(ahead)
    return n, -((RC @ m + TC) @ n), np.stack((ahead, np.cross(n, ahead), n))


def floor_marks(rec, k, floor):
    """The floor's texture as places on it from the colour lens, nothing raised in it."""
    n, h, level = floor
    g = cv2.createCLAHE(3, (8, 8)).apply(cv2.GaussianBlur(cv2.cvtColor(np.asarray(rec.c[k]), cv2.COLOR_RGB2GRAY), (0, 0), 1.0))
    z = rec.z[k] * 0.001
    up, x = heights(z)
    p = points(z, (up > 0.05) & (x < 1.7) & (z > 0)) @ RC.T + TC
    mask = np.full((480, 640), 255, np.uint8)
    u, v = (p[:, 0] / p[:, 2] * KC[0] + KC[2]).astype(int), (p[:, 1] / p[:, 2] * KC[1] + KC[3]).astype(int)
    ok = (u >= 0) & (u < 640) & (v > 250) & (v < 480)
    raised = np.zeros((480, 640), np.uint8)
    raised[v[ok], u[ok]] = 1
    mask[cv2.dilate(raised, np.ones((31, 31), np.uint8)) > 0] = 0
    mask[:262] = 0
    kp, d = SIFT.detectAndCompute(g, mask)
    uv = np.array([q.pt for q in kp])
    ray = np.column_stack(((uv[:, 0] - KC[2]) / KC[0], (uv[:, 1] - KC[3]) / KC[1], np.ones(len(uv))))
    far = -h / np.minimum(ray @ n, -1e-6)
    ok = (ray @ n < -0.06) & (far < 5)
    return d[ok], ((ray[ok] * far[ok, None]) @ level.T)[:, :2]


def walked(rec, leg, step_m):
    """The lens on the floor along the leg: rows of (s, x, y, turn), from the leg's first frame."""
    a = rec.legs[leg]
    ks, last = [], None
    for k in range(rec.at(a[0, 0] - 0.7), rec.at(a[-1, 0] + 0.8)):
        w = sum(rec.wheels(leg, rec.t[k])) / 2
        if last is None or abs(w - last) >= step_m:
            ks.append(k)
            last = w
    floor = floor_of(rec, ks[0])
    marks, x, y, yaw, out = [floor_marks(rec, k, floor) for k in ks], 0.0, 0.0, 0.0, [(rec.t[ks[0]], 0.0, 0.0, 0.0)]
    for j in range(1, len(ks)):
        i, m = matched(marks[j - 1][0], marks[j][0], 0.85)
        pa, pb, now = marks[j - 1][1][i], marks[j][1][m], turn(rec, ks[0], ks[j])
        c, s = math.cos(now - yaw), math.sin(now - yaw)
        d, r = pa - pb @ np.array([[c, s], [-s, c]]), np.hypot(*pb.T)
        sd = np.column_stack((np.maximum(0.004, 0.0016 * r ** 2 / 0.34), np.maximum(0.002, 0.0016 * r)))
        best = max(((np.abs(d - q) < 3 * sd).all(1) for q in d), key=np.sum)
        for _ in range(4):
            t = np.average(d[best], axis=0, weights=1 / sd[best] ** 2)
            best = (np.abs(d - t) < 3 * sd).all(1)
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, yaw = x + c * t[0] - s * t[1], y + s * t[0] + c * t[1], now
        out.append((rec.t[ks[j]], x, y, yaw))
    return np.array(out)


def scatter(a):
    """Frame to frame: each against a parabola through the four either side."""
    n = np.arange(9) - 4
    off = [a[i + 4] - np.polyval(np.polyfit(np.delete(n, 4), np.delete(a[i:i + 9], 4), 2), 0) for i in range(len(a) - 8)]
    return 1.4826 * float(np.median(np.abs(off)))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("rec", type=Path)
    ap.add_argument("logs", type=Path)
    a = ap.parse_args(argv)
    cv2.setNumThreads(1)
    rec = Record(a.rec, a.logs)
    with ThreadPoolExecutor(6) as ex:
        ways = {(leg, m): ex.submit(walked, rec, leg, m) for leg in rec.legs for m in (0.025, 0.035, 0.05)}
        ways = {k: f.result() for k, f in ways.items()}
    face, cam = NEAR_STAND, None
    for leg in ("deep", "out"):
        rows, face, ms = reads(rec, leg, face, cam)
        moving = rows[np.abs([sum(rec.wheels(leg, t)) / 2 for t in rows[:, 0]]) > 0.01]
        print(f"{leg}: {len(rows)} reads, the lens {rows[:, 2].min():.3f} to {rows[:, 2].max():.3f} m before the face, {ms:.0f} ms a read, width "
              f"{np.nanmedian(rows[:, 7]) * 1e3:.0f} mm; frame to frame at the tips {scatter(moving[:, 6]) * 1e3:.1f} mm, turn {math.degrees(scatter(moving[:, 5])):.2f} deg")
        seen = []
        for t, _, lens, _, y, yaw, _, _ in rows:
            here = np.mean([[np.interp(t, w[:, 0], w[:, i]) for i in (1, 2, 3)] for (n, _), w in ways.items() if n == leg], 0)
            mx, my = lens + 0.1475 * math.cos(yaw), y + 0.1475 * math.sin(yaw)  # the deck's middle from the lens
            c, s = math.cos(here[2]), math.sin(here[2])
            seen.append((lens, here[0] + c * mx - s * my, here[1] + s * mx + c * my, math.degrees(yaw + here[2])))
        seen = np.array(seen)
        for lo, hi in BINS:  # it stands still: what these differ by is the reads' (and the reference's)
            g = seen[(seen[:, 0] >= lo) & (seen[:, 0] < hi)]
            if len(g) > 2:
                print(f"  lens to face {lo:.2f}-{hi:.2f} m, {len(g)} reads: the pallet's middle on the floor x {np.median(g[:, 1]) * 1e3:.0f} y {np.median(g[:, 2]) * 1e3:.1f} "
                      f"(sd {g[:, 2].std() * 1e3:.1f}) mm, turned {np.median(g[:, 3]):.2f} (sd {g[:, 3].std():.2f}) deg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
