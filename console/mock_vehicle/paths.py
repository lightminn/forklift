"""Hermite path legs for the mock mission (display and playback only)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from console.mock_vehicle.world import Pose


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Leg:
    points: list[tuple[float, float, float, float, float]]  # x, y, yaw, s, curvature
    direction: int
    speed_mps: float
    s_m: float = 0.0
    index: int = field(default=0)

    @property
    def length_m(self) -> float:
        return self.points[-1][3]


def hermite_leg(p0: Pose, p1: Pose, direction: int, speed_mps: float) -> Leg:
    d = math.hypot(p1.x_m - p0.x_m, p1.y_m - p0.y_m)
    k = max(1.1 * d, 0.4)
    t0 = (math.cos(p0.yaw_rad) * direction * k, math.sin(p0.yaw_rad) * direction * k)
    t1 = (math.cos(p1.yaw_rad) * direction * k, math.sin(p1.yaw_rad) * direction * k)
    n = max(16, math.ceil(d / 0.04))
    xy = []
    for i in range(n + 1):
        t = i / n
        a, b, c, e = (
            2 * t**3 - 3 * t**2 + 1,
            t**3 - 2 * t**2 + t,
            -2 * t**3 + 3 * t**2,
            t**3 - t**2,
        )
        xy.append(
            (
                a * p0.x_m + b * t0[0] + c * p1.x_m + e * t1[0],
                a * p0.y_m + b * t0[1] + c * p1.y_m + e * t1[1],
            )
        )
    pts = [(xy[0][0], xy[0][1], p0.yaw_rad, 0.0, 0.0)]
    s = 0.0
    for i in range(1, len(xy)):
        (x0, y0), (x1, y1) = xy[i - 1], xy[i]
        ds = math.hypot(x1 - x0, y1 - y0)
        s += ds
        yaw = _wrap(math.atan2(y1 - y0, x1 - x0) + (math.pi if direction < 0 else 0.0))
        if i == len(xy) - 1:
            yaw = p1.yaw_rad
        kappa = _wrap(yaw - pts[-1][2]) / max(ds, 1e-9) * direction
        pts.append((x1, y1, yaw, s, kappa))
    return Leg(points=pts, direction=direction, speed_mps=speed_mps)


FLIP_RAD = math.pi / 2  # a leg whose yaw jumps more than this between points loops: not driven
MIN_AHEAD_M = 0.8  # a back-off leaves the goal at least this far ahead (in the leg's direction)


def flips(leg: Leg) -> bool:
    """The Hermite looped: its yaw jumps more than FLIP_RAD between two points (the truck would spin on the spot)."""
    return any(abs(_wrap(b[2] - a[2])) > FLIP_RAD for a, b in zip(leg.points, leg.points[1:], strict=False))


def line_leg(p0: Pose, p1: Pose, direction: int, speed_mps: float) -> Leg:
    """A straight leg from p0 to p1 at p0's heading (no turn): the back-off before a reach, and the stand-in for a
    residual-motion rebuild that loops (a few centimetres)."""
    d = math.hypot(p1.x_m - p0.x_m, p1.y_m - p0.y_m)
    n = max(2, math.ceil(d / 0.04))
    pts = [(p0.x_m + (p1.x_m - p0.x_m) * i / n, p0.y_m + (p1.y_m - p0.y_m) * i / n, p0.yaw_rad, d * i / n, 0.0)
           for i in range(n + 1)]
    return Leg(points=pts, direction=direction, speed_mps=speed_mps)


def reach(p0: Pose, p1: Pose, direction: int, speed_mps: float, ok=None) -> list[Leg] | None:
    """Legs from p0 to p1 driven ``direction``, or None when there is none (a display mock, not a planner -- the real
    planner's case C). ``ok(legs)``: the legs are clear (the caller's obstacle check; None: all clear).

    1. One Hermite when p1 lies ahead that way and it does not loop (as before: a blocked one waits on the
       permission and the resume's path recheck, as every blocked leg of the mock).
    2. Else (p1 behind, or a loop: the goal too close for the turn) a straight leg the other way along p0's heading
       so that p1 is MIN_AHEAD_M ahead (+0.3 / 0.8 / 1.5 m), then the Hermite -- the first pair that does not loop and
       is clear (a back-off is only taken where it can be driven).
    3. Else the plain Hermite (p1 behind) if it does not loop (what the mock always drove).
    None otherwise: no straight stand-in, which would end facing the wrong way."""
    ok = ok or (lambda legs: True)
    c, s = math.cos(p0.yaw_rad), math.sin(p0.yaw_rad)
    ahead = ((p1.x_m - p0.x_m) * c + (p1.y_m - p0.y_m) * s) * direction
    plain = hermite_leg(p0, p1, direction, speed_mps)
    if ahead > 0.0 and not flips(plain):
        return [plain]
    for extra in (0.3, 0.8, 1.5):
        back = max(MIN_AHEAD_M - ahead, 0.0) + extra
        mid = Pose(p0.x_m - direction * back * c, p0.y_m - direction * back * s, p0.yaw_rad)
        legs = [line_leg(p0, mid, -direction, speed_mps), hermite_leg(mid, p1, direction, speed_mps)]
        if not flips(legs[1]) and ok(legs):
            return legs
    if not flips(plain):
        return [plain]
    return None


def advance(leg: Leg, ds_m: float) -> Pose:
    leg.s_m = min(leg.length_m, leg.s_m + max(ds_m, 0.0))
    pts = leg.points
    while leg.index < len(pts) - 2 and pts[leg.index + 1][3] < leg.s_m:
        leg.index += 1
    a, b = pts[leg.index], pts[min(leg.index + 1, len(pts) - 1)]
    u = (leg.s_m - a[3]) / (b[3] - a[3]) if b[3] > a[3] else 1.0
    return Pose(
        a[0] + (b[0] - a[0]) * u,
        a[1] + (b[1] - a[1]) * u,
        a[2] + _wrap(b[2] - a[2]) * u,
    )


def curvature_at(leg: Leg) -> float:
    return leg.points[min(leg.index + 1, len(leg.points) - 1)][4]
