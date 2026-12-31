"""Whether a replan returned the path the truck is already on (docs/plans/2026-12-07-real-blocked-replan.md D3).

The Isaac runner's rule (``sim/isaac/run_transport.py`` ``same_path``, which keeps its own copy) as a pure function the
plan worker runs beside a blocked replan's leg (``same_as`` in the job), off the control tick: the real hooks have no
same-path hook."""

from types import SimpleNamespace

import numpy as np

def reverse_within_end(path, tail_m: float) -> bool:
    """A reverse piece of ``path`` ends within ``tail_m`` of its end (equal included), by the sum of the planar lengths
    from sample to sample -- the tracker's ``remaining_to_goal_m``. ``directions[i]`` is the piece ``i-1 -> i``'s."""
    poses, dirs = path.poses, getattr(path, "directions", None)
    if dirs is None:
        return False
    left = 0.0
    for i in range(len(poses) - 1, 0, -1):
        if int(dirs[i]) < 0:
            return left <= float(tail_m) + 1e-9
        left += float(np.hypot(float(poses[i][0]) - float(poses[i - 1][0]), float(poses[i][1]) - float(poses[i - 1][1])))
    return False


def same_path(new, current, remaining_m: float, tol_m: float = 0.01, yaw_tol_rad: float = 0.02) -> bool:
    """True when ``new`` is the path the truck is on: every new pose lies within ``tol_m`` of the current path's
    remaining part (``remaining_m`` from its end), measured to its segments, not its samples, with the heading within
    ``yaw_tol_rad`` and the lengths within 2 ``tol_m``. Only a near-identical path: a 2.5 cm detour already misses the
    cells that block the old one."""
    a = np.asarray(new.poses, dtype=float)
    b = np.asarray(current.poses, dtype=float)
    if len(a) < 2 or len(b) < 2:
        return False
    seg = np.hypot(*np.diff(b[:, :2], axis=0).T)
    from_end = np.concatenate((np.cumsum(seg[::-1])[::-1], [0.0]))
    keep = from_end <= remaining_m + 2 * tol_m
    first = max(int(np.argmax(keep)) - 1, 0)  # the segment the truck is on
    b = b[first:]
    length = float(np.sum(np.hypot(*np.diff(a[:, :2], axis=0).T)))
    if len(b) < 2 or abs(length - remaining_m) > 2 * tol_m:
        return False
    p0, p1 = b[:-1, :2], b[1:, :2]
    v = p1 - p0
    vv = np.maximum(np.sum(v * v, axis=1), 1e-12)
    rel = a[:, None, :2] - p0[None]
    u = np.clip(np.sum(rel * v[None], axis=2) / vv[None], 0.0, 1.0)
    near = p0[None] + u[..., None] * v[None]
    d = np.hypot(*(a[:, None, :2] - near).transpose(2, 0, 1))
    # the heading where on the segment the pose is, not at the segment's start: 5 cm on, a turn of 0.4 1/m and tighter is past
    # ``yaw_tol_rad`` already, and no such path was the same as itself (2026-12-31). A turn on the spot has no length: the
    # heading nearest to the pose's of those it goes through
    turn = np.arctan2(np.sin(b[1:, 2] - b[:-1, 2]), np.cos(b[1:, 2] - b[:-1, 2]))
    off = a[:, None, 2] - b[None, :-1, 2]
    off = np.arctan2(np.sin(off), np.cos(off))
    on_spot = np.clip(off / np.where(np.abs(turn) < 1e-9, 1.0, turn)[None], 0.0, 1.0)
    dyaw = off - np.where((np.sum(v * v, axis=1) < 1e-12)[None], on_spot, u) * turn[None]
    dyaw = np.abs(np.arctan2(np.sin(dyaw), np.cos(dyaw)))
    return bool(np.all(np.any((d <= tol_m) & (dyaw <= yaw_tol_rad), axis=1)))


def same_as_answer(result, same_as: dict | None) -> dict:
    """The worker's part of a blocked replan's answer (Codex impl r1-r2 P2-2: all against all is too slow for the
    control tick): ``same_path`` judged on the current path's poses and remaining length the job was asked with; nothing
    without ``same_as`` or without a path."""
    if same_as is None or not getattr(result, "success", False):
        return {}
    current = SimpleNamespace(poses=same_as["poses"])
    return {"same_path": same_path(result, current, float(same_as["remaining_m"]))}
