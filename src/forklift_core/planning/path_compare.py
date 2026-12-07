"""Whether a replan returned the path the truck is already on (docs/plans/2026-12-07-real-blocked-replan.md D3).

The Isaac runner's rule (``sim/isaac/run_transport.py`` ``same_path``, which keeps its own copy) as a pure function the
mission core calls directly: the real hooks have no same-path hook."""

import numpy as np

WINDOW_M = 0.10  # the arc-length window a new pose is matched in, beyond the first segment and 2 tol_m
WINDOW_MAX_SEGMENTS = 64  # the window's segments at most (a cost bound: a pose matched nowhere reads as different)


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
    # each new pose is measured only to the remaining segments within WINDOW_M of its own arc length (Codex impl r1 P2-2:
    # all against all took 72-151 ms on two 1000-point paths in the control tick); the lengths already agree within
    # 2 tol_m, so a pose of the same path lies there -- one whose nearest segment is outside reads as a different path
    seg_b = np.hypot(*np.diff(b[:, :2], axis=0).T)
    s_b = np.concatenate(([0.0], np.cumsum(seg_b)))
    s_a = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(a[:, :2], axis=0).T))))
    slack = WINDOW_M + float(seg_b[0]) + 2 * tol_m  # the truck stands somewhere on the first remaining segment
    n_seg = len(seg_b)
    lo = np.searchsorted(s_b[1:], s_a - slack, side="left")
    hi = np.minimum(np.searchsorted(s_b[:-1], s_a + slack, side="right"), n_seg)
    lo = np.minimum(lo, hi - 1)
    width = int(min(max(int(np.max(hi - lo)), 1), WINDOW_MAX_SEGMENTS))
    idx = lo[:, None] + np.arange(width)[None]
    valid = idx < hi[:, None]
    idx = np.clip(idx, 0, n_seg - 1)
    p0 = b[idx, :2]
    v = b[idx + 1, :2] - p0
    vv = np.maximum(np.sum(v * v, axis=2), 1e-12)
    rel = a[:, None, :2] - p0
    u = np.clip(np.sum(rel * v, axis=2) / vv, 0.0, 1.0)
    near = p0 + u[..., None] * v
    d = np.hypot(*(a[:, None, :2] - near).transpose(2, 0, 1))
    d = np.where(valid, d, np.inf)
    k = np.argmin(d, axis=1)
    rows = np.arange(len(a))
    yaw_b = b[idx[rows, k], 2]
    dyaw = np.abs(np.arctan2(np.sin(a[:, 2] - yaw_b), np.cos(a[:, 2] - yaw_b)))
    return bool(np.all(d[rows, k] <= tol_m) and np.all(dyaw <= yaw_tol_rad))
