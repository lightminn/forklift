"""The insert that follows the SLAM to its end (docs/plans/2026-12-17-insert-follow-slam.md): its numbers and the forks' side
against the pallet. ``MissionCore.docking_follows_slam`` says when; nothing here asks what kind of mission it is."""

from __future__ import annotations

import math

INSERT_LOOKAHEAD_M = 0.60  # the insert's follower: at 0.28 a correction that leans for seconds swings the forks
# a correction that moves the truck's pose more than this at once waits for a second answer: the mock days' largest step
# between two scans was 13 mm and 0.33 deg, the bundled pallet's margin is 45 mm
JUMP_LIMIT = (0.02, math.radians(1.0))
JUMP_WAIT_S = 3.0  # standing for answers that agree, at most
SIDE_ANSWERS = 3  # processed answers in a row with the forks outside the margin, standing from the first
# the same by the camera (``pallet_align.Sight``, the middle of its last seven reads): three or four wrong reads in a row keep that
# middle outside for four answers at most, the good ones coming again; the fifth is the pallet's
SIGHT_ANSWERS = 5


def fork_side_m(rear, pallet, *, tip_m: float, pallet_depth_m: float) -> tuple[float, float]:
    """The fork centre line's side off the pallet's axis (m, left of the way in positive): at the tips, and where it
    crosses the entry face. ``rear`` and ``pallet`` (its centre) are map poses; the pallet may be entered from either
    side along its axis."""
    (rx, ry, ryaw), (px, py, pyaw) = rear, pallet
    off = math.remainder(ryaw - pyaw, math.tau)
    if abs(off) > math.pi / 2:  # the pallet's axis named from its other end
        pyaw += math.pi
        off = math.remainder(ryaw - pyaw, math.tau)
    c, s = math.cos(pyaw), math.sin(pyaw)
    along, side = c * (rx - px) + s * (ry - py), -s * (rx - px) + c * (ry - py)
    return side + tip_m * math.sin(off), side + (-pallet_depth_m / 2 - along) * math.tan(off)


def bend_to_middle(side_m: float, off_rad: float, left_m: float, tip_m: float, k_most: float) -> float:
    """1/m: the bend that, held over the ``left_m`` still to drive, ends with the forks' tips at the pallet's middle: it moves
    them by k * left * (tip + left / 2). A follower of the way brings the rear axle to it, and the tips past."""
    left = max(0.10, left_m)
    end = side_m + (tip_m + left) * math.sin(off_rad)
    return max(-k_most, min(k_most, -end / (left * (tip_m + left / 2.0))))


def rear_as_seen(rear, pallet, side_m: float, off_rad: float):
    """``rear`` (a map pose) kept along the pallet's axis, its side of it (left of the way in positive) and heading off the way
    in those given: where a follower that drives to the pallet on the map is told the truck is by the camera."""
    (rx, ry, ryaw), (px, py, pyaw) = rear, pallet
    if abs(math.remainder(ryaw - pyaw, math.tau)) > math.pi / 2:
        pyaw += math.pi
    c, s = math.cos(pyaw), math.sin(pyaw)
    along = c * (rx - px) + s * (ry - py)
    return px + c * along - s * side_m, py + s * along + c * side_m, ryaw + math.remainder(pyaw + off_rad - ryaw, math.tau)


def face_from_rear(rear, pallet, pallet_depth_m: float) -> tuple[float, float, float]:
    """The entry face's centre and the way in, seen from the rear axle (its own frame): ``rear`` and ``pallet`` (its centre) as
    ``fork_side_m``'s."""
    (rx, ry, ryaw), (px, py, pyaw) = rear, pallet
    if abs(math.remainder(ryaw - pyaw, math.tau)) > math.pi / 2:
        pyaw += math.pi
    dx, dy = px - pallet_depth_m / 2 * math.cos(pyaw) - rx, py - pallet_depth_m / 2 * math.sin(pyaw) - ry
    c, s = math.cos(ryaw), math.sin(ryaw)
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(pyaw - ryaw, math.tau)
