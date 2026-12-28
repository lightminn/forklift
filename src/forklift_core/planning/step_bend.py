"""The short way on from the stand before the pallet to where the camera reads it, steered
(docs/plans/2026-12-28-steered-step.md).

The truck stands a little beside the pallet's axis, or a little turned. On its last 0.27 m, which was driven straight,
two bends and a short straight take most of that out. The straight brings the wheels back to the middle, so that the
way in does not begin with them turned."""
from __future__ import annotations

import math

import numpy as np

BEND_MAX_INV_M = 0.3  # (lead 2026-12-28)
TAIL_M = 0.05  # straight, at the end
LEAST_M = 0.15  # a shorter step is driven straight: too little way to turn on
LOOKAHEAD_M = 0.15  # the follower's: its 0.28 m looks past both bends
STEP_M = 0.01
_TRIES = 17  # curvatures tried for each bend


def _arc(kappa, s):
    turn = kappa * s
    flat = np.abs(turn) < 1e-9
    k = np.where(flat, 1.0, kappa)
    return np.where(flat, s, np.sin(turn) / k), np.where(flat, 0.0, (1.0 - np.cos(turn)) / k), turn


def pick(face, length_m: float, *, depth_m: float, room_m: float, centre_m: float, seat: tuple) -> tuple | None:
    """The two curvatures after which the truck stands best in line to go straight in: ``face`` is the pallet's (x, y, yaw
    into it) from the rear axle. In line, as the line-up asks: beside the blades, ``depth_m`` in, ``room_m`` is there to lose
    to what the truck's axis is off at the face and to its angle (``fork_trial.insert_gap_m``); and the pallet, its centre
    ``centre_m`` behind the face, comes to lie within ``seat`` (m aside, rad) on the forks (``cargo.on_the_seat``). The
    largest of the three shares used up is made the smallest. None: too short a way, or no room at all."""
    if not length_m >= LEAST_M or not room_m > 0.0:
        return None
    one = np.linspace(-BEND_MAX_INV_M, BEND_MAX_INV_M, _TRIES)
    a, b = (g.ravel() for g in np.meshgrid(one, one, indexing="ij"))
    half = (length_m - TAIL_M) / 2
    x1, y1, t1 = _arc(a, half)
    x2, y2, t2 = _arc(b, half)
    c, s, turn = np.cos(t1), np.sin(t1), t1 + t2
    x = x1 + c * x2 - s * y2 + TAIL_M * np.cos(turn) - face[0]
    y = y1 + s * x2 + c * y2 + TAIL_M * np.sin(turn) - face[1]
    cf, sf = math.cos(face[2]), math.sin(face[2])
    tan = np.tan(turn - face[2])
    off = (-sf * x + cf * y) - tan * (cf * x + sf * y)
    used = np.maximum((np.abs(off) + depth_m * np.abs(tan)) / room_m,
                      np.maximum(np.abs(tan) / seat[1], np.abs(off + centre_m * tan) / seat[0]))
    cost = used + 1e-2 * (np.abs(a) + np.abs(b))  # the least bent of equals
    i = int(np.argmin(cost))
    return float(a[i]), float(b[i])


def way(start, bend, length_m: float) -> tuple:
    """(poses, curvatures) of the step from ``start``; entry i is the piece that arrives at i, as a plan's."""
    half = (length_m - TAIL_M) / 2
    poses, kappas = [tuple(float(v) for v in start)], []
    for kappa, piece in ((bend[0], half), (bend[1], half), (0.0, TAIL_M)):
        n = max(1, round(piece / STEP_M))
        dx, dy, turn = (float(v) for v in _arc(np.float64(kappa), piece / n))
        for _ in range(n):
            x, y, yaw = poses[-1]
            c, s = math.cos(yaw), math.sin(yaw)
            poses.append((x + c * dx - s * dy, y + s * dx + c * dy, yaw + turn))
            kappas.append(float(kappa))
    return np.array(poses), np.array([kappas[0], *kappas])


__all__ = ["BEND_MAX_INV_M", "LEAST_M", "LOOKAHEAD_M", "TAIL_M", "pick", "way"]
