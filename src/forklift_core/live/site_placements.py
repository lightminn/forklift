"""What was placed on the site's map, kept for the next run (docs/plans/2026-12-17-map-placement.md D2).

``$SLAM_BUNDLE_ROOT/placements/<map_id>.json``: the pallet and the drop last placed on that map, map coordinates, apart
from S10-A (whose bytes the registration binds). One file per map, since the poses mean nothing on another; the same map
registered again finds its own. An item the file does not name was never placed here (S10-A's pose, if any, holds); one
it names as ``null`` was cleared (S10-A's does not come back).

Advice for the operator, not a binding: a file that cannot be read or written is a warning and the run goes on. The
control loop only hands the newest state over (``put``); a writer thread replaces the file.
"""

from __future__ import annotations

import copy
import json
import math
import os
import re
import threading
from pathlib import Path

KIND = "site_placements/1"
FOLDER = "placements"
ITEMS = ("pallet", "drop")
PUT = "put_down"  # where earlier missions put pallets that are still there: [{"id", "pose"}], none when absent
_MAP_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]*")
# docs/plans/2026-12-17-raised-drop.md 2, 3: the drop's surface, the two supports' sizes as typed, and the supports that
# stand on the site whatever is on them
DROP_M, SIZES, STANDS = "drop_surface_m", "support_sizes", "supports"
_TEXTS = {"pallet": ("id", "kind", "support"), "drop": ("id", "support"), PUT: ("id",), STANDS: ("id",)}
PUT_MAX = 50
PICK_M = "pick_surface_m"  # the chosen pick surface (m above the floor), absent until one was chosen (D9)
_KEYS = {*ITEMS, PUT, PICK_M, DROP_M, SIZES, STANDS}


def placements_path(root, map_id: str) -> Path:
    if not isinstance(map_id, str) or _MAP_ID.fullmatch(map_id) is None:
        raise ValueError(f"map_id {map_id!r} does not name a file")
    return Path(root) / FOLDER / f"{map_id}.json"


def _height(name: str, v) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0.0:
        raise ValueError(f"{name} is not a height")
    return float(v)


def _size(name: str, v) -> list:
    if not (isinstance(v, (list, tuple)) and len(v) == 2 and all(
            isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) and x > 0.0 for x in v)):
        raise ValueError(f"{name} has no depth and width")
    return [float(x) for x in v]


def _checked(item: str, value) -> dict | None:
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError(f"{item} is not an object")
    out = {}
    for key in _TEXTS[item]:
        if not isinstance(value.get(key), str) or not value[key]:
            raise ValueError(f"{item}.{key} is not a name")
        out[key] = value[key]
    if value.get("by") is not None:  # "forks": registered on the truck's forks (an older file has none)
        if value["by"] != "forks" or item != "pallet":
            raise ValueError(f"{item}.by {value['by']!r}")
        out["by"] = "forks"
    if value.get("no_camera") is not None:  # to be taken from its spot alone (an older file has none)
        if value["no_camera"] is not True or item != "pallet":
            raise ValueError(f"{item}.no_camera {value['no_camera']!r}")
        out["no_camera"] = True
    if item in (PUT, STANDS) and "surface_m" in value:  # absent: on the floor, as in an older file
        out["surface_m"] = _height(f"{item}.surface_m", value["surface_m"])
    if item == STANDS:
        out["depth_m"], out["width_m"] = _size(item, (value.get("depth_m"), value.get("width_m")))
        if not out.get("surface_m"):
            raise ValueError(f"{item}.surface_m is not above the floor")
    pose = value.get("pose")
    if not (isinstance(pose, (list, tuple)) and len(pose) == 3 and all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pose)):
        raise ValueError(f"{item}.pose is not [x, y, yaw]")
    return {**out, "pose": [float(v) for v in pose]}


def _checked_items(items: dict) -> dict:
    unknown = set(items) - _KEYS
    if unknown:
        raise ValueError(f"unknown items {sorted(unknown)}")
    put = items.get(PUT, [])
    if not isinstance(put, list) or len(put) > PUT_MAX or any(p is None for p in put):
        raise ValueError(f"{PUT} is not a list of pallets")
    stands, sizes = items.get(STANDS, []), items.get(SIZES, {})
    if not isinstance(stands, list) or any(p is None for p in stands):
        raise ValueError(f"{STANDS} is not a list of supports")
    if not isinstance(sizes, dict) or set(sizes) - set(ITEMS):
        raise ValueError(f"{SIZES} is not of the pallet and the drop")
    return {**{k: _checked(k, items[k]) for k in ITEMS if k in items},
            **{k: _height(k, items[k]) for k in (PICK_M, DROP_M) if k in items},
            **({SIZES: {k: _size(k, v) for k, v in sizes.items()}} if sizes else {}),
            **({STANDS: [_checked(STANDS, p) for p in stands]} if stands else {}),
            **({PUT: [_checked(PUT, p) for p in put]} if put else {})}


def read_placements(root, map_id: str) -> tuple[dict, str | None]:
    """(items, warning). ``items`` holds only what was placed or cleared here; an unreadable file is all never-placed,
    with the reason."""
    try:
        raw = placements_path(root, map_id).read_bytes()
    except FileNotFoundError:
        return {}, None
    except (OSError, ValueError) as err:
        return {}, f"placements_unreadable:{err}"
    try:
        body = json.loads(raw.decode("utf-8"))
        if not isinstance(body, dict) or body.get("kind") != KIND:
            raise ValueError(f"not a {KIND} file")
        if body.get("map_id") != map_id:
            raise ValueError(f"made on the map {body.get('map_id')!r}")
        return _checked_items({k: body[k] for k in _KEYS if k in body}), None
    except (ValueError, OverflowError, RecursionError) as err:  # JSON and UTF-8 errors are ValueErrors too
        return {}, f"placements_unreadable:{err}"


def write_placements(root, map_id: str, items: dict) -> None:
    path = placements_path(root, map_id)
    body = {"kind": KIND, "map_id": map_id, **_checked_items(items)}
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(body, indent=1, ensure_ascii=False) + "\n")
        handle.flush()
        os.fsync(handle.fileno())  # the truck's power is cut by a switch
    os.replace(tmp, path)


class PlacementWriter:
    """The newest state written by a thread of its own; states put while one is being written are skipped but the last."""

    def __init__(self, root, map_id: str, *, write=write_placements):
        self._args, self._write = (root, map_id), write
        self._cond = threading.Condition()
        self._next: dict | None = None
        self._busy = self._closed = False
        self.warning: str | None = None  # the last write's failure; None once one succeeds
        self._thread: threading.Thread | None = None  # started by the first state: a run that places nothing has none

    def put(self, items: dict) -> None:
        with self._cond:
            if self._closed:
                return
            self._next = copy.deepcopy(items)
            if self._thread is None:
                thread = threading.Thread(target=self._run, name="site-placements", daemon=True)
                try:
                    thread.start()
                except RuntimeError as err:  # no thread to be had: said as a failed write, tried again with the next state
                    self.warning = f"placements_not_saved:{err}"
                    return
                self._thread = thread
            self._cond.notify_all()

    def _run(self) -> None:
        while True:
            with self._cond:
                self._cond.wait_for(lambda: self._next is not None or self._closed)
                if self._next is None:
                    return
                items, self._next, self._busy = self._next, None, True
            try:
                self._write(*self._args, items)
                warning = None
            except Exception as err:  # noqa: BLE001 -- the run goes on without the file, and says so
                warning = f"placements_not_saved:{err}"
            with self._cond:
                self.warning, self._busy = warning, False
                self._cond.notify_all()

    def flush(self, timeout_s: float = 2.0) -> bool:
        """Whether everything put so far is written (or has failed) within ``timeout_s``."""
        with self._cond:
            return self._cond.wait_for(lambda: self._next is None and not self._busy, timeout_s)

    def close(self, timeout_s: float = 2.0) -> bool:
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        if self._thread is None:
            return True
        self._thread.join(timeout_s)
        return not self._thread.is_alive()


__all__ = ["FOLDER", "ITEMS", "KIND", "PlacementWriter", "placements_path", "read_placements", "write_placements"]
