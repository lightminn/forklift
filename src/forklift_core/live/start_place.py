"""Where the truck stands when an operating run comes up (docs/plans/2026-12-25-operating-start-place.md).

The run used to begin at the survey's start, wherever the truck was. Now, before its loop is made, it matches a few
standing scans with the whole registered map (``survey.goto.localize_map``, as driving to a spot does):

- **one place fits**: the run starts there;
- **another place fits too**, however much worse (the room may have changed at the truck's own one): the place the last
  console left (``last_place.json``) decides, and only while the board's wheel counts say that the truck has not rolled
  since. Else nothing is assumed, not the survey's start either: the person picks on the map;
- **none fits**: the run comes up at the survey's start as before, held until a person says where the truck is.

``last_place.json`` in the bundle root is a candidate and never more: the teleop bridge and an ending operating run
write it, and so does the person's pick, which the next start of the run takes up."""

from __future__ import annotations

import json
import math
import os
import tempfile
import threading
import time
from pathlib import Path

NAME = "last_place.json"
FORMAT = "last_place/1"
ROLLED_COUNTS_M = 0.02  # a wheel turned this much since: the truck was moved (its own play and the counts' noise are under)
LOOK_RANGE_M, LOOK_AGREE_M = 14.0, 0.06  # tools/goto_drive.py's, whose looks were checked on the truck
FRESH_LOOKS = 3  # stands tried again when the truck rolled meanwhile
SCANS_WAIT_S = 4.0
KNOWN_M, KNOWN_RAD = 1.0, math.radians(20.0)  # of where the truck was left last: known by more than its scans


def _pose(v):
    if (isinstance(v, (list, tuple)) and len(v) == 3
            and all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v)):
        return tuple(float(x) for x in v)
    return None


def board_of(state) -> dict | None:
    """What of a STATE tells whether the truck rolled: the boot and the wheels' counts."""
    if state is None:
        return None
    return {"boot_id": int(state.boot_id), "counts": [int(state.wheel_count_left), int(state.wheel_count_right)]}


def write_place(root, *, map_id: str, pose, board: dict | None, by: str) -> bool:
    """The rear axle's place on the map as ``by`` ("teleop", "operating", "person") leaves it, written whole. False when it
    could not be: the next start then looks at the whole map without it."""
    at = _pose(pose)
    if at is None or not map_id:
        return False
    tmp = None
    try:
        fd, tmp = tempfile.mkstemp(prefix=NAME + ".", dir=str(root))
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({"format": FORMAT, "map_id": str(map_id), "pose": list(at), "board": board, "by": str(by),
                       "wall": time.time()}, f)
        os.replace(tmp, Path(root) / NAME)
        return True
    except (OSError, TypeError, ValueError):
        if tmp is not None:
            Path(tmp).unlink(missing_ok=True)
        return False


def leave_drive(root, bridge) -> bool:
    """The driving page's bridge at its end: the place its client knows the truck to stand at, if it does."""
    at = None if bridge.goto is None else bridge.goto.place_now()
    return at is not None and write_place(root, map_id=bridge.goto.map_id, pose=at, board=board_of(bridge.host.state), by="teleop")


def read_place(root, map_id: str) -> dict | None:
    """The place left on this map, or None (none, another map's, or not readable)."""
    try:
        d = json.loads((Path(root) / NAME).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(d, dict) or d.get("format") != FORMAT or d.get("map_id") != map_id or _pose(d.get("pose")) is None:
        return None
    return {**d, "pose": _pose(d["pose"])}


def forget_place(root) -> None:
    (Path(root) / NAME).unlink(missing_ok=True)


def rolled(left: dict | None, now: dict | None, metres_per_count) -> bool:
    """Whether the truck may have rolled between two boards' words. True too when they cannot tell (another boot)."""
    from forklift_core.mcu_link.messages import wheel_count_delta

    try:
        if left["boot_id"] != now["boot_id"]:
            return True
        return any(abs(wheel_count_delta(int(a), int(b)) * m) > ROLLED_COUNTS_M
                   for a, b, m in zip(now["counts"], left["counts"], metres_per_count, strict=True))
    except (KeyError, TypeError, ValueError):
        return True


def look_matcher(dmap, footprint, mount):
    """The standing matcher of driving to a spot, on this map."""
    from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher, prepare

    prepare()
    m = StandingMatcher(footprint, mount, StandingMatchConfig(range_max_m=LOOK_RANGE_M, agree_m=LOOK_AGREE_M,
                                                              max_iterations=80))
    m.preset(dmap.wall_points())
    m.fit()
    return m


def scan_of(layer_scan):
    """A layer scan as the matcher takes one, without the truck's own beams."""
    import numpy as np

    a = np.asarray(layer_scan.angles_rad, dtype=float)
    r = np.array(layer_scan.ranges_m, dtype=float)
    r[~np.asarray(layer_scan.valid, dtype=bool) | np.asarray(layer_scan.self_hit, dtype=bool)] = np.nan
    return r, float(a[0]), float(a[1] - a[0])


def find_place(dmap, footprint, mount, scans, *, start, left: dict | None, rolled_since: bool, yaw_step_rad: float,
               cancel=None) -> dict:
    """``{"status": "found" | "choose" | "none", "pose", "seed", "candidates", "why", "search"}`` for the standing
    ``scans`` ``[(ranges, angle_min, step), ...]``. ``start``: the survey's; ``left``: ``read_place``'s."""
    from forklift_core.survey import goto as G

    out = {"status": "none", "pose": None, "seed": None, "candidates": [], "why": None, "search": None}
    m = look_matcher(dmap, footprint, mount)
    if len(m.rear_points(scans)) < 10:
        return {**out, "why": "too_few_points"}
    said = left is not None and left.get("by") == "person" and not rolled_since
    if said:  # a person pointed at it on the map, and the truck has stood since: the best fit round there is it
        got = G.localize_shown(m, dmap, left["pose"], scans=scans, driven_m=0.0)
        if got.result is not None:  # of the places alike round it, the one they meant is the nearest
            near = min([_pose(got.result.rear), *(_pose(p) for p in got.rivals)],
                       key=lambda p: math.dist(p[:2], left["pose"][:2]) + abs(math.remainder(p[2] - left["pose"][2], math.tau)))
            return {**out, "status": "found", "pose": near, "seed": "person"}
        # nothing fits round it (the room has changed, say): their word all the same, for this one start; the SLAM's own
        # scans judge it before anything moves
        return {**out, "status": "found", "pose": left["pose"], "seed": "person_unmatched"}
    named = ([] if left is None else [("left", left["pose"])]) + [("start", tuple(float(v) for v in start))]
    got, status = G.localize_map(m, G.MapSearch(dmap, mount, yaw_step_rad), named, scans=scans, driven_m=0.0,
                                 cancel=cancel)
    out["search"] = status
    if status == "cancelled":
        return {**out, "why": "stopped"}
    if got.result is None:
        return {**out, "why": "no_fit"}
    at = _pose(got.result.rear)
    # a place that fits clearly worse is no rival while driving to a spot. Here it may be the truck's own with something
    # moved since the survey (Codex start-place P1-2). The survey's start is no better known than another place: that the
    # map was begun there says nothing of where the truck is now (lead 2026-12-25)
    others = sorted(got.tried, key=lambda nr: -G.share_of(nr[1]))
    places = [at]
    for p in [*got.rivals, *(G.fits_at(r) for _n, r in others)]:
        if p is not None and not any(G.same_place(p, q) for q in places):
            places.append(_pose(p))
    out.update(pose=at, seed=got.seed)
    stood = left is not None and not rolled_since
    if stood and G.same_place(at, left["pose"]):
        return {**out, "status": "found"}  # the scans fit where it was left, and it has not rolled since
    if stood:  # it has not rolled, yet the scans fit elsewhere better: one of the two is wrong
        why = "left_elsewhere"
        places.append(left["pose"])
    elif len(places) > 1:
        why = "several_fit"
    elif status != "ok":  # the whole map was not gone through: another place may fit as well
        why = f"search_{status}"
    else:
        return {**out, "status": "found"}
    return {**out, "status": "choose", "candidates": [list(p) for p in places], "why": why}


def known(got: dict, left: dict | None) -> bool:
    """Whether a found place is known by more than its scans: a person said so, or it is near where the truck was left last, moved
    by hand or not (lead 2026-12-27; docs/plans/2026-12-27-start-check-hidden.md)."""
    if got["status"] != "found" or got["pose"] is None:
        return False
    if str(got["seed"]).startswith("person"):
        return True
    return left is not None and math.dist(got["pose"][:2], left["pose"][:2]) <= KNOWN_M and abs(
        math.remainder(got["pose"][2] - left["pose"][2], math.tau)) <= KNOWN_RAD


def look_now(prep, *, read_board, board, read_scans, now_s, left: dict | None, look_config, stopped=lambda: False,
             scans_wait_s: float = SCANS_WAIT_S) -> dict:
    """``find_place`` from where the truck stands now, the board read all the while. ``read_board()`` takes in what the
    board sent, ``board()`` is its newest ``board_of``, ``read_scans()`` gives the layer scans that came since,
    ``now_s()`` the run's clock (the scans' own). A truck that rolled meanwhile is looked at again."""
    from forklift_core.survey.goto import DriveMap, look_settings

    grid, lidar = prep.map_grid, prep.lidar
    n, yaw_step = look_settings(look_config)
    metres = [2 * math.pi * float(r) / float(c)
              for r, c in zip(prep.vehicle.wheel_radius_m, prep.vehicle.counts_per_wheel_rev, strict=True)]
    dmap = DriveMap(grid.data, tuple(grid.origin), float(grid.resolution_m), tuple(prep.cfg.bounds), prep.map_id)
    x, y, _z, yaw = (float(v) for v in lidar.mount)
    began, out = time.monotonic(), None
    for turn in range(FRESH_LOOKS):
        since, at, scans = now_s(), board(), []
        end = time.monotonic() + scans_wait_s
        while len(scans) < n and time.monotonic() < end and not stopped():
            read_board()
            scans += [scan_of(s) for s in read_scans() if float(s.first_s) >= since]
            time.sleep(0.005)
        if not scans or stopped():
            out = {"status": "none", "pose": None, "seed": None, "candidates": [], "search": None,
                   "why": "stopped" if stopped() else "no_scans"}
            break
        got: dict = {}

        def work(at=at, scans=scans[:n], got=got):
            try:
                got["out"] = find_place(dmap, prep.geometry.unloaded_footprint, (x, y, yaw), scans,
                                        start=prep.cfg.start_rear, left=left,
                                        rolled_since=rolled(None if left is None else left.get("board"), at, metres),
                                        yaw_step_rad=yaw_step, cancel=stopped)
            except Exception as err:  # noqa: BLE001 -- no place found is no failed start: the person says where
                got["out"] = {"status": "none", "pose": None, "seed": None, "candidates": [], "search": None,
                              "why": f"error:{type(err).__name__}:{err}"[:200]}

        thread = threading.Thread(target=work, name="start-place", daemon=True)
        thread.start()
        while thread.is_alive():
            read_board()
            read_scans()  # the socket is kept empty: the run's own source starts on fresh ones
            thread.join(0.005)
        out = got["out"]
        if not rolled(at, board(), metres):
            break
        out = {**out, "status": "none", "pose": None, "candidates": [], "why": "rolled"}
    return {**out, "looks": turn + 1, "took_s": round(time.monotonic() - began, 2),
            "left": None if left is None else {"pose": list(left["pose"]), "by": left.get("by")}}


def at_start(pose, start, tol_m: float, tol_rad: float) -> bool:
    return (math.hypot(pose[0] - start[0], pose[1] - start[1]) <= tol_m
            and abs(math.remainder(pose[2] - start[2], math.tau)) <= tol_rad)


__all__ = ["FRESH_LOOKS", "NAME", "SCANS_WAIT_S", "at_start", "board_of", "find_place", "forget_place", "leave_drive", "look_matcher",
           "look_now", "read_place", "rolled", "scan_of", "write_place"]
