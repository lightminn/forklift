"""Where to stand to see a pallet for B (docs/plans/2026-12-17-pallet-pick-range.md 4): values the console draws beside
the map, never a refusal -- the observation itself checks what the camera measured.

Poses are (x, y, yaw) in the map; a pallet's is its centre and the insertion yaw."""

from __future__ import annotations

import math

# The depth image's half width: 640 x 480 of the D435i is about +-39.7 deg, 848 x 480 +-44.6; the narrower one less a
# small edge, so a deck edge counted as seen is seen in either profile.
VIEW_HALF_DEG = 37.0
# the face's turn off the view: the synthetic sweep found 92/95 pallets below it and 19/65 above, at any distance
# (validation 2026-12-17): the guide says so, the observation is not refused
OBLIQUE_DEG = 30.0
# where the guide stands the truck for a pallet picked by hand: B takes 1.5-2.0 m, and the D435i captures of 2026-10-16
# read 5/6 windows at 1.5 m against 2/6 at 2.0 m; 0.1 m inside the near end for the pick's and the truck's own error
PICK_OBSERVE_M = 1.60
STATES = ("ok", "too_near", "too_far", "out_of_view", "oblique")


def observe_stand(centre, *, deck_depth_m: float, observe_m: float, camera_xy, rear_offset_m: float) -> tuple:
    """The rear-axle pose whose lens is ``observe_m`` before the pallet's front face, square to it."""
    cx, cy, yaw = (float(v) for v in centre)
    back = float(deck_depth_m) / 2 + float(observe_m) + float(camera_xy[0]) + float(rear_offset_m)
    lat = float(camera_xy[1])
    c, s = math.cos(yaw), math.sin(yaw)
    return cx - back * c + lat * s, cy - back * s - lat * c, yaw


def observe_guide(rear, centre, *, deck_depth_m: float, deck_width_m: float, observe_m: float, near_m: float,
                  far_m: float, oblique_deg: float, camera_xy, rear_offset_m: float) -> dict:
    """How the truck at ``rear`` sees a pallet at ``centre``: ``state`` (the first that holds: ``oblique`` -- the face
    turned past ``oblique_deg`` from the view, its back included; ``out_of_view`` -- a front deck edge outside the
    image; ``too_near`` / ``too_far`` against B's distances; ``ok``), the lens to face distance along the insertion,
    the stand it is best seen from and the way there in the truck's own axes."""
    x, y, yaw = (float(v) for v in rear)
    px, py, pyaw = (float(v) for v in centre)
    c, s = math.cos(yaw), math.sin(yaw)
    ahead, side = float(camera_xy[0]) + float(rear_offset_m), float(camera_xy[1])
    lx, ly = x + ahead * c - side * s, y + ahead * s + side * c
    n, t = (math.cos(pyaw), math.sin(pyaw)), (-math.sin(pyaw), math.cos(pyaw))
    fx, fy = px - n[0] * deck_depth_m / 2, py - n[1] * deck_depth_m / 2
    lens_face = (fx - lx) * n[0] + (fy - ly) * n[1]
    view = []
    for k in (-0.5, 0.0, 0.5):  # the front deck edge's ends and middle, in the camera's axes
        dx, dy = fx + k * deck_width_m * t[0] - lx, fy + k * deck_width_m * t[1] - ly
        view.append(math.atan2(-s * dx + c * dy, c * dx + s * dy))
    sight = math.atan2(fy - ly, fx - lx)
    turned = abs(math.degrees(math.remainder(pyaw - sight, math.tau)))
    if turned > oblique_deg or lens_face <= 0.0:
        state = "oblique"
    elif max(abs(v) for v in view) > math.radians(VIEW_HALF_DEG):
        state = "out_of_view"
    elif lens_face < near_m:
        state = "too_near"
    elif lens_face > far_m:
        state = "too_far"
    else:
        state = "ok"
    sx, sy, syaw = observe_stand(centre, deck_depth_m=deck_depth_m, observe_m=observe_m, camera_xy=camera_xy,
                                 rear_offset_m=rear_offset_m)
    dx, dy = sx - x, sy - y
    return {"state": state, "lens_face_m": round(lens_face, 3), "stand": [sx, sy, syaw],
            "move": {"forward_m": round(c * dx + s * dy, 3), "left_m": round(-s * dx + c * dy, 3),
                     "turn_deg": round(math.degrees(math.remainder(syaw - yaw, math.tau)), 1)}}


__all__ = ["OBLIQUE_DEG", "PICK_OBSERVE_M", "STATES", "VIEW_HALF_DEG", "observe_guide", "observe_stand"]
