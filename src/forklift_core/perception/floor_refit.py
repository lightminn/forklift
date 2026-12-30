"""The floor taken again from the frame itself, ahead of the camera, before anything is proposed from it.

The reader splits the points by the stated mount's floor (``geometric_proposals``) and then looks for the pallet's own
floor within 3 cm of it (``bundled_recognition.local_floor``): a stated floor 2 cm or 2 deg off reads nothing. Here the
camera's height and tilt are corrected first (plan docs/plans/2026-12-21-recognition-start-over-refusal.md 2.1). Its place
along and across the truck and its heading stay the mount's."""
from __future__ import annotations

import dataclasses
import math

import numpy as np

from forklift_core.perception import fast

ZONE_X_M = (0.30, 1.40)      # ahead of the lens
ZONE_HALF_Y_M = 0.40
ZONE_HALF_Z_M = 0.20         # about the stated floor
# the largest difference taken: the truck day's lens stood 0.34 m over the floor against the nominal mount's 0.27
# (its lift not read), and 2 cm and 2 deg at the pallet are already 4.8 cm
HEIGHT_MAX_M = 0.12
TILT_MAX_DEG = 8.0
INLIER_M = 0.006
BELOW_M, BELOW_SHARE = 0.012, 0.03  # more than this share of the points further below the plane: it is no floor (a deck)
MIN_POINTS, MIN_SHARE = 800, 0.15
SAMPLE, TRIALS = 6000, 200


@dataclasses.dataclass(frozen=True)
class FloorRefit:
    """What the frame's own floor says of the stated mount; ``found`` False: no floor, read by the stated one."""
    found: bool
    height_m: float = 0.0        # the lens over its floor, less the stated height
    tilt_deg: float = 0.0


def refit(scene) -> tuple:
    """(``scene`` with the camera's height and tilt over the frame's own floor, FloorRefit); the scene itself when no
    floor is found. Deterministic: the same frame gives the same floor."""
    none = scene, FloorRefit(False)
    tf, k = scene.base_from_optical, scene.intrinsics
    rot, t = np.asarray(tf.rotation, float), np.asarray(tf.translation_m, float)
    depth = np.asarray(scene.depth_m, float)
    if (fast_ := fast.kernels()) is not None:
        q = fast_.zone(np.ascontiguousarray(depth), k.fx, k.fy, k.cx, k.cy, np.ascontiguousarray(rot), t, *ZONE_X_M, ZONE_HALF_Y_M,
                       -ZONE_HALF_Z_M, ZONE_HALF_Z_M)
    else:
        v, u = np.nonzero(np.isfinite(depth) & (depth > 0))
        if len(v) < MIN_POINTS:
            return none
        z = depth[v, u]
        p = np.column_stack(((u - k.cx) / k.fx * z, (v - k.cy) / k.fy * z, z))
        b = p @ rot.T + t
        ahead = b[:, 0] - t[0]
        q = p[(ahead > ZONE_X_M[0]) & (ahead < ZONE_X_M[1]) & (np.abs(b[:, 1] - t[1]) < ZONE_HALF_Y_M)
              & (np.abs(b[:, 2]) < ZONE_HALF_Z_M)]
    if len(q) < MIN_POINTS:
        return none
    rng = np.random.default_rng(0)
    if len(q) > SAMPLE:
        q = q[rng.choice(len(q), SAMPLE, replace=False)]
    up0 = rot[2]                 # base_link's up, in the camera's axes
    cos_max = math.cos(math.radians(TILT_MAX_DEG))
    best, keep = 0, None
    for tri in q[rng.integers(0, len(q), (TRIALS, 3))]:
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        size = float(np.linalg.norm(n))
        if size < 1e-6:
            continue
        n = n / size if n @ up0 > 0 else -n / size
        height = -float(n @ tri[0])
        if n @ up0 < cos_max or abs(height - t[2]) > HEIGHT_MAX_M:
            continue
        over = q @ n + height
        inside = np.abs(over) < INLIER_M
        count = int(inside.sum())
        if count > best and float((over < -BELOW_M).mean()) < BELOW_SHARE:
            best, keep = count, inside
    if keep is None or best < MIN_SHARE * len(q):
        return none
    on = q[keep]
    mid = on.mean(axis=0)
    n = np.linalg.eigh((on - mid).T @ (on - mid))[1][:, 0]
    n = n if n @ up0 > 0 else -n
    height = -float(n @ mid)
    tilt = math.degrees(math.acos(min(1.0, float(n @ up0))))
    if abs(height - t[2]) > HEIGHT_MAX_M or tilt > TILT_MAX_DEG:
        return none
    if float(((q @ n + height) < -BELOW_M).mean()) >= BELOW_SHARE:  # the plane as refined: still nothing below it
        return none
    fwd = rot[0] - (rot[0] @ n) * n   # the heading kept
    fwd /= np.linalg.norm(fwd)
    new = dataclasses.replace(tf, rotation=np.stack((fwd, np.cross(n, fwd), n)),
                              translation_m=np.array([t[0], t[1], height]))
    return dataclasses.replace(scene, base_from_optical=new), FloorRefit(True, height - float(t[2]), tilt)


__all__ = ["FloorRefit", "refit"]
