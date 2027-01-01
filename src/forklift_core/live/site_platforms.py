"""The low platforms a person drew on a map: what the LiDAR passes over and the truck goes round.

``$SLAM_BUNDLE_ROOT/platforms/<map_id>.json``: one file per map, since the poses mean nothing on another. An item has the
shape of a support in ``site_placements`` (id, pose of its middle in map coordinates, ``surface_m``, depth along the yaw,
width across it; ``measured``: the camera put it there, not a hand), in a file of its own: the operating run writes its placements file whole and would take away what the
page drew meanwhile. The hub alone writes here (``put``, ``remove``); whoever plans a way reads.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

from forklift_core.live.site_placements import placements_path

KIND = "site_platforms/1"
FOLDER = "platforms"
MOST = 100
MOST_M = 100.0  # a size beyond this is a slip of the keys, not a platform
_SIZES = ("surface_m", "depth_m", "width_m")
SIDES = ("front", "back", "left", "right")  # the front where its yaw comes in, as platforms.js EDGES


def platforms_path(root, map_id: str) -> Path:
    return Path(root) / FOLDER / placements_path(root, map_id).name  # the same rule for a map's name


def _number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def checked(value) -> dict:
    if not isinstance(value, dict):
        raise ValueError("a platform is not an object")
    if not isinstance(value.get("id"), str) or not 0 < len(value["id"]) <= 64:
        raise ValueError("a platform has no id")
    pose = value.get("pose")
    if not (isinstance(pose, (list, tuple)) and len(pose) == 3 and all(_number(v) and abs(v) <= 1e4 for v in pose)):
        raise ValueError("a platform's pose is not [x, y, yaw]")
    for key in _SIZES:
        if not _number(value.get(key)) or not 0.0 < value[key] <= MOST_M:
            raise ValueError(f"a platform's {key} is not above 0 and within {MOST_M:g} m")
    unseen = value.get("unseen") or []  # the sides a scan (tools/hwday/platform_scan.py) could not see: they are where it guesses them
    if not isinstance(unseen, (list, tuple)) or any(k not in SIDES for k in unseen):
        raise ValueError("a platform's unseen is no list of its sides")
    return {"id": value["id"], "pose": [float(v) for v in pose], **{key: float(value[key]) for key in _SIZES},
            **({"unseen": [k for k in SIDES if k in unseen]} if unseen else {}), **({"measured": True} if value.get("measured") is True else {}), **({"kept_off": True} if value.get("kept_off") is True else {})}


def read_platforms(root, map_id: str) -> tuple[list[dict], str | None]:
    """(platforms, warning): none and no warning without a file; none and the reason where it cannot be read."""
    try:
        body = json.loads(platforms_path(root, map_id).read_bytes().decode("utf-8"))
        if not isinstance(body, dict) or body.get("kind") != KIND or body.get("map_id") != map_id:
            raise ValueError(f"not a {KIND} file of this map")
        if not isinstance(body.get("platforms"), list):
            raise ValueError("no list of platforms")
        return [checked(p) for p in body["platforms"]], None
    except FileNotFoundError:
        return [], None
    except (OSError, ValueError, OverflowError, RecursionError) as err:
        return [], f"platforms_unreadable:{err}"


def _write(root, map_id: str, platforms: list[dict]) -> None:
    path = platforms_path(root, map_id)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(json.dumps({"kind": KIND, "map_id": map_id, "platforms": platforms}, indent=1) + "\n")
        handle.flush()
        os.fsync(handle.fileno())  # the truck's power is cut by a switch
    os.replace(tmp, path)


def _kept(root, map_id: str) -> list[dict]:
    """What to change. A file that cannot be read is set aside, not written over."""
    platforms, warning = read_platforms(root, map_id)
    if warning is not None:
        path = platforms_path(root, map_id)
        os.replace(path, path.with_name(path.name + ".unreadable"))
    return platforms


def put(root, map_id: str, platform) -> None:
    """One platform added, or the one of its id changed."""
    new = checked(platform)
    kept = _kept(root, map_id)
    if all(p["id"] != new["id"] for p in kept):
        if len(kept) >= MOST:
            raise ValueError(f"more than {MOST} platforms")
        kept.append(new)
    _write(root, map_id, [new if p["id"] == new["id"] else p for p in kept])


def remove(root, map_id: str, platform_id) -> None:
    kept = _kept(root, map_id)
    if any(p["id"] == platform_id for p in kept):
        _write(root, map_id, [p for p in kept if p["id"] != platform_id])


SCANNED = 4  # rectangles of one platform at most (perception/platform_map.py), and what is kept off round the point touched


def scan_ids(platform_id: str) -> list[str]:
    return [platform_id, *(f"{platform_id}-{k}" for k in range(2, SCANNED + 1))]


def scanned(platform_id: str, said: dict, last: bool) -> list[dict]:
    """The platforms of a line of platform_scan.py: while it goes round, all it keeps off (``kept_off``: its size holds what may go on
    past a side not seen); at the end (``last``) what it saw, and a way over the map keeps off that much more (goto_drive.map_for)."""
    seen = said["seen"]
    rows = [(*r[:5], r[5]) for r in seen] if last else [(*b, seen[k][5] if k < len(seen) else SIDES) for k, b in enumerate(said["off"])]
    return [checked({"id": i, "pose": r[:3], "surface_m": said["surface_m"], "depth_m": r[3], "width_m": r[4], "unseen": r[5], "kept_off": not last, "measured": last})
            for i, r in zip(scan_ids(platform_id), rows, strict=False)]


def swap(root, map_id: str, ids, platforms: list[dict]) -> None:
    """Those of ``ids`` taken away and ``platforms`` there instead, in one writing."""
    new = [checked(p) for p in platforms]
    kept = [p for p in _kept(root, map_id) if p["id"] not in ids]
    if len(kept) + len(new) > MOST:
        raise ValueError(f"more than {MOST} platforms")
    _write(root, map_id, [*kept, *new])
