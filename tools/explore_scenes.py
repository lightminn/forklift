"""Scene files for the autonomous survey's Isaac check (plan docs/plans/2026-10-27-autonomous-survey-and-relocalization.md
A-v6 6.6, PR-2a): a walled room about the size of the real survey floor (9 x 6 m inside, the zone 8 x 5 m inset 0.5 m)
in the empty south hall, with walls and blocks above the LiDAR plane that hide part of the zone from the start.

The A-v6 assumption is that nothing below the LiDAR (1.05 m) stands in the zone, so the room holds no pallet: the
session's one pallet (a session needs one) and its destination stand outside the south wall, which hides them. The
walls are visuals only, no static props -- the real truck has no prior map, and the explorer maps the room from its
scans. The runner's scene start is the site origin: the zone is ``ZONE_SITE`` in the frame of the start's rear axle.

    python tools/explore_scenes.py --output <dir>        # writes explore_wall.json, explore_crate.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

FORMAT = "riibotics_isaac_session_v1"  # sim/isaac/scene_file.py SESSION_FORMAT
PALLET = "epal6"
START = (-3.0, 0.0, 0.0)  # the scene start (rear axle) in the hall frame; its far wall stays inside hall x <= 4.7
ROOM_SITE = (-1.5, 7.5, -3.0, 3.0)  # the room's inside faces in the site frame (9 x 6 m)
ZONE_SITE = (-1.0, 7.0, -2.5, 2.5)  # the explorer's zone (plan 6.3's widened default), 0.5 m inside the walls
WALL_H_M, WALL_T_M = 1.3, 0.08
WALL_COLOUR, BLOCK_COLOUR = (0.62, 0.62, 0.66), (0.55, 0.42, 0.30)
# what hides part of the zone from the start, (x_min, x_max, y_min, y_max) in the site frame; the CPU test runs the
# explorer on the same boxes (tests/unit/survey/test_explore.py)
BLOCKS_SITE = {
    "explore_wall": ((3.4, 3.6, -0.4, 3.0),),  # a partition from the north wall, a 2.6 m way round it to the south
    "explore_crate": ((2.2, 3.2, -0.6, 0.6), (5.0, 5.4, 0.8, 1.2)),  # a crate ahead, a pillar beyond it
    # two partitions from opposite walls, 2.7 m apart (PR-2b, lead 2026-12-10: a room that needs several legs; on the
    # CPU four goto legs and complete) -- run in Isaac only when explore_crate there takes fewer than three legs
    "explore_slalom": ((1.9, 2.1, 0.0, 3.0), (4.6, 4.8, -3.0, 0.0)),
}
OUTSIDE_PALLET_SITE = (3.0, -4.0, 0.0)  # behind the south wall
OUTSIDE_DESTINATION_SITE = (5.0, -4.0, 0.0)


def to_hall(x: float, y: float) -> tuple[float, float]:
    return x + START[0], y + START[1]


def _box(kind: str, x0: float, x1: float, y0: float, y1: float, height: float, colour) -> dict:
    x, y = to_hall((x0 + x1) / 2, (y0 + y1) / 2)
    return {"kind": kind, "x_m": round(x, 4), "y_m": round(y, 4), "length_m": round(x1 - x0, 4),
            "width_m": round(y1 - y0, 4), "yaw_rad": 0.0, "height_m": height, "colour": list(colour)}


def room_walls() -> list[dict]:
    x0, x1, y0, y1 = ROOM_SITE
    t = WALL_T_M
    return [_box("wall", x0 - t, x1 + t, y1, y1 + t, WALL_H_M, WALL_COLOUR),
            _box("wall", x0 - t, x1 + t, y0 - t, y0, WALL_H_M, WALL_COLOUR),
            _box("wall", x0 - t, x0, y0, y1, WALL_H_M, WALL_COLOUR),
            _box("wall", x1, x1 + t, y0, y1, WALL_H_M, WALL_COLOUR)]


def _site(pose) -> dict:
    x, y = to_hall(pose[0], pose[1])
    return {"x_m": round(x, 4), "y_m": round(y, 4), "yaw_rad": float(pose[2])}


def scene_record(name: str) -> dict:
    pallet, dest = _site(OUTSIDE_PALLET_SITE), _site(OUTSIDE_DESTINATION_SITE)
    zone = {"x_min_m": pallet["x_m"] - 0.25, "x_max_m": pallet["x_m"] + 0.25, "y_min_m": pallet["y_m"] - 0.25,
            "y_max_m": pallet["y_m"] + 0.25, "yaw_centre_rad": 0.0, "yaw_half_rad": 0.2094}
    x0, x1, y0, y1 = ROOM_SITE
    bx0, by0 = to_hall(x0 - 0.5, OUTSIDE_PALLET_SITE[1] - 1.0)
    bx1, by1 = to_hall(x1 + 0.2, y1 + 0.5)
    visuals = room_walls() + [_box("wall", *b, WALL_H_M, BLOCK_COLOUR) for b in BLOCKS_SITE[name]]
    return {"format": FORMAT, "name": name, "pallet": PALLET,
            "start_rear": {"x_m": START[0], "y_m": START[1], "yaw_rad": START[2]},
            "bounds": {"x_min_m": round(bx0, 4), "x_max_m": round(bx1, 4), "y_min_m": round(by0, 4),
                       "y_max_m": round(by1, 4)},
            "static_props": [],
            "pallets": [{"pallet_id": "P-1", "nominal": pallet, "truth": pallet, "zone": zone,
                         "observation_waypoints": [[pallet["x_m"] - 3.0, pallet["y_m"], 0.0]]}],
            "destinations": [{"destination_id": "D-1", **dest}],
            "sequence": [["P-1", "D-1"]],
            "visuals": visuals,
            "views": {"quarter_target": [round(to_hall(3.0, 0.0)[0], 2), 0.0, 0.2],
                      "quarter_eye": [round(START[0] - 3.5, 2), 4.5, 4.2]},
            "source": {"tool": "tools/explore_scenes.py", "room_site": list(ROOM_SITE), "zone_site": list(ZONE_SITE),
                       "blocks_site": [list(b) for b in BLOCKS_SITE[name]], "start_hall": list(START)}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    for name in BLOCKS_SITE:
        path = args.output / f"{name}.json"
        path.write_text(json.dumps(scene_record(name), indent=1) + "\n")
        print("scene", path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
