#!/usr/bin/env python3
"""A scene file's copy with boxes the survey map never saw (docs/plans/2026-11-30-slam-localization-accuracy.md 2.1, the
change arm O): each box goes into ``visuals`` as a ``wall`` (Isaac draws it as a colliding cube, so the PhysX LiDAR cast
meets it -- sim/isaac/scene.py add_scene_boxes), and, when it stands inside the planner's ``bounds``, into
``static_props`` too so the planner avoids it (the arm asks about localization, not about a mission blocked by a box).
Everything else of the scene is kept as it was; ``source.variant`` names the original's sha256 and the boxes.

    python tools/slam_scene_variant.py SCENE.json BOXES.json OUT.json   # OUT in its own folder, the same file name
      BOXES: {"boxes": [{"x_m": .., "y_m": .., "length_m": .., "width_m": .., "height_m": .., "yaw_rad": 0}, ...]}
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
from pathlib import Path

BOX_COLOUR = [0.45, 0.33, 0.2]
PROP_URI = "riibotics:block"  # a plain block in the planner's props (the scene generator's block asset name)


def inside(bounds: dict, box: dict) -> bool:
    hx, hy = box["length_m"] / 2, box["width_m"] / 2  # axis-aligned boxes only (yaw 0), checked below
    return (bounds["x_min_m"] < box["x_m"] + hx and box["x_m"] - hx < bounds["x_max_m"]
            and bounds["y_min_m"] < box["y_m"] + hy and box["y_m"] - hy < bounds["y_max_m"])


def variant(record: dict, boxes: list, original_sha256: str) -> dict:
    out = copy.deepcopy(record)
    for b in boxes:
        if b.get("yaw_rad", 0.0) != 0.0:
            raise ValueError("boxes are axis-aligned (yaw 0)")
        if b["height_m"] <= 1.15:
            raise ValueError(f"box height {b['height_m']} m does not reach above the LiDAR band (1.15 m)")
        rect = {k: float(b[k]) for k in ("x_m", "y_m", "length_m", "width_m")}
        out["visuals"].append({"kind": "wall", **rect, "yaw_rad": 0.0, "height_m": float(b["height_m"]),
                               "colour": BOX_COLOUR})
        if inside(record["bounds"], b):
            out["static_props"].append({"asset": {"uri": PROP_URI, "length_m": rect["length_m"],
                                                  "width_m": rect["width_m"], "height_m": float(b["height_m"])},
                                        "rectangle": {**rect, "yaw_rad": 0.0}})
    out.setdefault("source", {})["variant"] = {"original_sha256": original_sha256, "boxes": boxes,
                                               "plan": "docs/plans/2026-11-30-slam-localization-accuracy.md 2.1"}
    return out  # the name stays: tools and scene requirements key on it (write the copy to its own folder)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("scene", type=Path)
    ap.add_argument("boxes", type=Path)
    ap.add_argument("out", type=Path)
    a = ap.parse_args(argv)
    raw = a.scene.read_bytes()
    out = variant(json.loads(raw), json.loads(a.boxes.read_text())["boxes"], hashlib.sha256(raw).hexdigest())
    a.out.write_text(json.dumps(out, indent=1) + "\n")
    print(f"{a.out} {hashlib.sha256(a.out.read_bytes()).hexdigest()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
