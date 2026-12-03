"""The real survey's site fit and mark check (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 6-7, PR-C2c).

Every pose here is the rear axle ``(x, y, yaw)`` -- a mark's error is not mixed with the chassis offset when the truck
turns. The graph side of a mark is its forced node carried by the odometry to the mark (``G_node ∘ O_node⁻¹ ∘ O_mark``,
base_link) taken back to the rear axle; the tape side is the site record's.

- ``site_fit``: one rigid transform ``site ← graph`` fitted on the start and the three marks by position only (their
  layout fixes the rotation; no weight mixes metres and radians), applied to the odometry's start for the final mapping.
  The transform itself is the start's placement error: past ``PLACE_TOL_M`` or ``PLACE_TOL_RAD`` the survey is to be
  made again from the start mark (the operating start tolerance).
- ``mark_check_loo``: per mark, a fit on the others (start + the other two) and the left-out mark's error -- a fit on
  the same points would absorb one mark's error into the residuals (Codex plan review 2 P2).
- ``direct_check``: the final graph against the tape with no fit -- a final map turned about the start passes every
  leave-one-out fit (Codex plan review 3 P2).
Both checks: ``CHECK_TOL_M`` and ``CHECK_TOL_RAD`` (provisional, lead decision).
"""

from __future__ import annotations

import math

PLACE_TOL_M = 0.10
PLACE_TOL_RAD = math.radians(5.0)
CHECK_TOL_M = 0.10
CHECK_TOL_RAD = math.radians(3.0)
_DEGENERATE_M2 = 1e-6  # the points' spread about their centroid below which no rotation is defined


def compose(a, b) -> tuple:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], math.tau))


def invert(a) -> tuple:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2])


def fit_rigid_xy(src, dst) -> tuple:
    """``(x, y, yaw)`` minimising Σ |T(src_i) − dst_i|² over positions (2-D Kabsch). ValueError for fewer than two
    points or points with no spread."""
    src, dst = [tuple(map(float, p[:2])) for p in src], [tuple(map(float, p[:2])) for p in dst]
    if len(src) != len(dst) or len(src) < 2:
        raise ValueError("a rigid fit needs two or more point pairs")
    n = len(src)
    sx, sy = sum(p[0] for p in src) / n, sum(p[1] for p in src) / n
    dx, dy = sum(p[0] for p in dst) / n, sum(p[1] for p in dst) / n
    a = b = spread = 0.0
    for (px, py), (qx, qy) in zip(src, dst, strict=True):
        px, py, qx, qy = px - sx, py - sy, qx - dx, qy - dy
        a += px * qx + py * qy
        b += px * qy - py * qx
        spread += px * px + py * py
    if spread < _DEGENERATE_M2:
        raise ValueError("the points have no spread: the rotation is not defined")
    yaw = math.atan2(b, a)
    c, s = math.cos(yaw), math.sin(yaw)
    return (dx - (c * sx - s * sy), dy - (s * sx + c * sy), yaw)


def mark_rear(g_node, o_node, o_mark, *, rear_offset_m: float) -> tuple:
    """The mark's rear-axle pose in the graph: the forced node's graph pose carried by the odometry from the node to
    the mark (all base_link), then back by the chassis offset."""
    base = compose(g_node, compose(invert(o_node), o_mark))
    return (base[0] - rear_offset_m * math.cos(base[2]), base[1] - rear_offset_m * math.sin(base[2]), base[2])


def _error(a, b) -> tuple:
    return math.dist(a[:2], b[:2]), abs(math.remainder(a[2] - b[2], math.tau))


def _keys(graph: dict, tape: dict) -> list:
    missing = [k for k in tape if k not in graph]
    if missing:
        raise ValueError(f"no graph pose for {missing}")
    return list(tape)


def site_fit(graph: dict, tape: dict) -> dict:
    """The transform ``site ← graph`` on every tape point's position, and whether the start was placed within the
    operating start tolerance (the transform's own size)."""
    keys = _keys(graph, tape)
    t = fit_rigid_xy([graph[k] for k in keys], [tape[k] for k in keys])
    residual = {k: round(_error(compose(t, graph[k]), tape[k])[0], 6) for k in keys}
    ok = math.hypot(t[0], t[1]) <= PLACE_TOL_M and abs(t[2]) <= PLACE_TOL_RAD
    return {"transform": list(t), "residual_m": residual, "limits": {"m": PLACE_TOL_M, "rad": PLACE_TOL_RAD},
            "ok": bool(ok)}


def mark_check_loo(graph: dict, tape: dict, *, start: str = "start") -> dict:
    """Leave-one-out over the marks (every tape key but ``start``): fit on the rest, measure the one left out."""
    keys = _keys(graph, tape)
    marks = {}
    for k in keys:
        if k == start:
            continue
        rest = [j for j in keys if j != k]
        t = fit_rigid_xy([graph[j] for j in rest], [tape[j] for j in rest])
        d, dyaw = _error(compose(t, graph[k]), tape[k])
        marks[k] = {"position_m": d, "yaw_rad": dyaw}
    return _verdict("graph_pose_loo", marks)


def direct_check(graph: dict, tape: dict) -> dict:
    """The final graph's start and marks against the tape as they are (no fit)."""
    keys = _keys(graph, tape)
    points = {}
    for k in keys:
        d, dyaw = _error(graph[k], tape[k])
        points[k] = {"position_m": d, "yaw_rad": dyaw}
    return _verdict("graph_pose_direct", points)


def _verdict(method: str, points: dict) -> dict:
    worst = max(points, key=lambda k: (points[k]["position_m"], points[k]["yaw_rad"]))
    pos = max(p["position_m"] for p in points.values())
    yaw = max(p["yaw_rad"] for p in points.values())
    return {"method": method, "marks": points, "worst": worst, "position_max_m": pos, "yaw_max_rad": yaw,
            "limits": {"m": CHECK_TOL_M, "rad": CHECK_TOL_RAD},
            "ok": bool(pos <= CHECK_TOL_M and yaw <= CHECK_TOL_RAD)}


__all__ = ["CHECK_TOL_M", "CHECK_TOL_RAD", "PLACE_TOL_M", "PLACE_TOL_RAD", "compose", "direct_check",
           "fit_rigid_xy", "invert", "mark_check_loo", "mark_rear", "site_fit"]
