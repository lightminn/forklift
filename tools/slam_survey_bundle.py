"""The SLAM map bundle of a survey epoch and the survey's checks (SLAM localization plan
docs/plans/2026-10-20-slam-localization-session.md L2, S2, V2').

deploy/console/slam_survey.sbatch runs one epoch of the live runner in mapping mode, has slam_toolbox write its pose
graph once the runner closed its socket, and reads the graph back in a fresh container (tools/slam_bundle_container.sh:
the graph's nodes and karto grid by tools/slam_graph_dump.cpp, the /map slam_toolbox publishes from it with no scan
sent). This writes, from those:

- ``<out>/``: ``map.posegraph``, ``map.data`` (copied), ``grid.npz`` (the read-back /map: ``data`` int8 -1/0/100,
  ``origin`` [x, y, yaw], ``resolution_m``) and ``manifest.json`` (``map_id`` = SHA-256 over the three files' names
  and SHA-256, the run's scene/URDF/source hashes and arguments, seeds, slam_toolbox version, node and edge counts,
  the last processed scan, the survey's stamps, every input file the run's arguments name, hashed). No bundle is
  written unless the finalize, received and nodes checks pass.
- ``--report``: the checks, each with its numbers and ``ok``:
  ``finalize`` (the session ended, the bridge container and its verdict clean, the graph written, the read-back /map
  settled and the same as the karto grid of the dumped graph, resolution and origin too), ``received`` (every scan the
  bridge answered processed reached the runner), ``nodes`` (the graph's scans are the epoch's processed scans, by
  stamp), ``world`` (V2': every node's corrected base pose against the Isaac truth at its stamp, unaligned),
  ``start`` (map <- world is the identity: the first node's odometric pose is the truth), ``coverage`` (every path
  point of the reference run within the radius of a node), ``cost`` (the survey's keyframe processing seconds, recorded only),
  ``moving`` (what can move and reach the LiDAR plane besides the truck and the carried pallet; not run is a fail).

    python tools/slam_survey_bundle.py --epoch OUT/epoch_1 --readback OUT/readback --slam-params YAML \\
        --image IMAGE_ID [--reference-run RUN] [--rigid-bodies RIGID.json] --out OUT/bundle --report REPORT.json
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from forklift_core.live.spool import load_list, load_slam_log  # noqa: E402
from forklift_core.safety.pallet_permit import obb_overlap  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import survey_tour  # noqa: E402

# Provisional (plan section 5: Claude's proposals, to be changed only in the plan's table with a reason).
WORLD_POSITION_MAX_M = 0.10
WORLD_YAW_MAX_RAD = 0.03
COVERAGE_RADIUS_M = 3.0
SURVEY_KEYFRAME_MAX_S = 0.3  # counted, not judged (L2 v2.5)
START_POSITION_MAX_M = 0.01
START_YAW_MAX_RAD = 0.005
LIDAR_PLANE_M = 1.05  # the laser's height above base_link (laser_xyz_yaw), the base on the floor
STAMP_TOLERANCE_S = 1e-6
BUNDLE_FILES = ("map.posegraph", "map.data", "grid.npz")
# the autonomous survey's verdict (plan 2026-10-27 A-v6 6.6, PR-2b): its own field, report.ok unchanged
EXPLORE_OBSERVED_MIN = 0.80  # of the truth's reachable free cells in the zone, read off the final bundle grid
EXPLORE_ENDS = ("complete", "partial")  # the explorer's ends that came home on its own
EXPLORE_CELL_M = 0.05  # the truth raster for the observed share and the overlap samples
# run arguments that name a file but are this run's own output or socket, not an input to hash
NOT_INPUTS = ("output", "live_port_file", "slam_feedback", "slam_map_dir", "live_web_root")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def map_id(hashes: dict) -> str:
    """The bundle's identity: SHA-256 over ``name sha256`` lines of its three files, in name order."""
    text = "".join(f"{name} {hashes[name]}\n" for name in sorted(hashes))
    return hashlib.sha256(text.encode()).hexdigest()


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def yaw_of(quaternion_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = np.asarray(quaternion_wxyz, float).T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rows_at(stamps: np.ndarray, table: np.ndarray, tolerance_s: float) -> np.ndarray:
    """Index in ``table`` of each stamp (nearest, within ``tolerance_s``), else -1."""
    order = np.argsort(table)
    ordered = table[order]
    right = np.clip(np.searchsorted(ordered, stamps), 0, len(ordered) - 1)
    left = np.clip(right - 1, 0, len(ordered) - 1)
    nearest = np.where(np.abs(ordered[left] - stamps) < np.abs(ordered[right] - stamps), left, right)
    return np.where(np.abs(ordered[nearest] - stamps) <= tolerance_s, order[nearest], -1)


def read_nodes(path: Path) -> dict:
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    return {key: np.asarray([float(r[key]) for r in rows]) for key in
            ("unique_id", "state_id", "stamp_s", "x", "y", "yaw", "odom_x", "odom_y", "odom_yaw")}


def read_records(bridge: Path) -> list:
    """The bridge's reply records: ``records.jsonl`` (a persistent bridge) or ``bridge_records.json``."""
    if (bridge / "records.jsonl").exists():
        return [json.loads(line) for line in (bridge / "records.jsonl").read_text().splitlines() if line]
    return json.loads((bridge / "bridge_records.json").read_text())


def karto_to_map(cells: np.ndarray) -> np.ndarray:
    """karto GridStates (0 unknown, 100 occupied, 255 free) as /map values (slam_toolbox toNavMap)."""
    out = np.full(cells.shape, -1, dtype=np.int8)
    out[cells == 100] = 100
    out[cells == 255] = 0
    return out


def world_check(nodes: dict, joint_stamps: np.ndarray, base_pose_world: np.ndarray, tolerance_s: float) -> dict:
    """V2': each node's corrected base pose against the truth at its stamp, no alignment."""
    rows = rows_at(nodes["stamp_s"], joint_stamps, tolerance_s)
    paired = rows >= 0
    truth = base_pose_world[rows[paired]]
    dx = nodes["x"][paired] - truth[:, 0]
    dy = nodes["y"][paired] - truth[:, 1]
    position = np.hypot(dx, dy)
    yaw = np.abs(wrap(nodes["yaw"][paired] - yaw_of(truth[:, 3:7])))
    out = {"nodes": int(len(rows)), "paired": int(paired.sum()),
           "position_max_m": float(position.max()) if len(position) else None,
           "position_rmse_m": float(np.sqrt(np.mean(position**2))) if len(position) else None,
           "yaw_max_rad": float(yaw.max()) if len(yaw) else None,
           "worst_node_stamp_s": float(nodes["stamp_s"][paired][int(np.argmax(position))]) if len(position) else None,
           "limits": {"position_max_m": WORLD_POSITION_MAX_M, "yaw_max_rad": WORLD_YAW_MAX_RAD}}
    out["ok"] = bool(len(rows) and paired.all() and out["position_max_m"] <= WORLD_POSITION_MAX_M
                     and out["yaw_max_rad"] <= WORLD_YAW_MAX_RAD)
    return out


def start_check(nodes: dict, joint_stamps: np.ndarray, base_pose_world: np.ndarray, tolerance_s: float) -> dict:
    """map <- world is the identity: the first node's odometric pose (the runner's odometry starts at the world
    start, run_transport slam_start) is the truth there."""
    first = int(np.argmin(nodes["stamp_s"]))
    row = int(rows_at(nodes["stamp_s"][first:first + 1], joint_stamps, tolerance_s)[0])
    if row < 0:
        return {"ok": False, "reason": "no truth at the first node's stamp"}
    truth = base_pose_world[row]
    position = math.hypot(nodes["odom_x"][first] - truth[0], nodes["odom_y"][first] - truth[1])
    yaw = abs(float(wrap(nodes["odom_yaw"][first] - yaw_of(truth[None, 3:7])[0])))
    return {"ok": position <= START_POSITION_MAX_M and yaw <= START_YAW_MAX_RAD, "stamp_s": float(nodes["stamp_s"][first]),
            "odom_position_error_m": position, "odom_yaw_error_rad": yaw,
            "limits": {"position_m": START_POSITION_MAX_M, "yaw_rad": START_YAW_MAX_RAD}}


def coverage_check(path_xy: np.ndarray, node_xy: np.ndarray, radius_m: float, chunk: int = 4096) -> dict:
    """Every path point within ``radius_m`` of a node (the LiDAR sees all round, so no heading condition)."""
    nearest = np.empty(len(path_xy))
    for start in range(0, len(path_xy), chunk):
        part = path_xy[start:start + chunk]
        d2 = ((part[:, None, :] - node_xy[None, :, :]) ** 2).sum(axis=2)
        nearest[start:start + chunk] = np.sqrt(d2.min(axis=1))
    worst = int(np.argmax(nearest)) if len(nearest) else None
    return {"ok": bool(len(nearest) and nearest.max() <= radius_m), "points": int(len(nearest)),
            "farthest_m": float(nearest.max()) if len(nearest) else None,
            "farthest_point": path_xy[worst].tolist() if worst is not None else None,
            "outside": int((nearest > radius_m).sum()), "radius_m": radius_m}


def known_fraction(cells: np.ndarray, grid: dict | None) -> float | None:
    """The share of ``cells`` whose grid cell the survey's map observed (free or occupied, not unknown) -- nearness to
    a node is not observation (agy v2.5 review); recorded, not judged."""
    if grid is None or not len(cells):
        return None
    res, (ox, oy) = float(grid["resolution_m"]), (float(grid["origin"][0]), float(grid["origin"][1]))
    data = np.asarray(grid["data"])
    ix = np.floor((cells[:, 0] - ox) / res).astype(int)
    iy = np.floor((cells[:, 1] - oy) / res).astype(int)
    inside = (ix >= 0) & (iy >= 0) & (ix < data.shape[1]) & (iy < data.shape[0])
    known = np.zeros(len(cells), bool)
    known[inside] = data[iy[inside], ix[inside]] != -1
    return float(known.mean())


def _rects(scene: dict) -> list:
    """The scene's walls (walls, partitions, blocks: kind wall, the solid boxes Isaac makes; a floor patch is drawn only)
    as (cx, cy, half length, half width, yaw) in the world frame: the truth the truck must not touch and the LiDAR
    cannot see through."""
    return [(float(v["x_m"]), float(v["y_m"]), float(v["length_m"]) / 2, float(v["width_m"]) / 2, float(v["yaw_rad"]))
            for v in scene.get("visuals") or [] if v.get("kind") == "wall"]


def _in_rects(x: np.ndarray, y: np.ndarray, rects: list) -> np.ndarray:
    inside = np.zeros(np.shape(x), bool)
    for cx, cy, hl, hw, yaw in rects:
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = (x - cx) * c + (y - cy) * s, -(x - cx) * s + (y - cy) * c
        inside |= (np.abs(u) <= hl) & (np.abs(v) <= hw)
    return inside


def zone_world(zone_site, start) -> np.ndarray:
    """The zone's corners in the world frame: the site frame is the scene start's rear axle (its heading +x)."""
    x0, x1, y0, y1 = zone_site
    c, s = math.cos(start[2]), math.sin(start[2])
    corners = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], float)
    return np.column_stack((start[0] + c * corners[:, 0] - s * corners[:, 1],
                            start[1] + s * corners[:, 0] + c * corners[:, 1]))


def reachable_cells(zone_site, start, rects, cell_m: float = EXPLORE_CELL_M) -> np.ndarray:
    """The truth's reachable free cells of the zone (world frame centres): cells of the zone outside every visual,
    4-connected to the start's rear axle -- the denominator of the observed share (plan 6.6)."""
    x0, x1, y0, y1 = zone_site
    xs, ys = np.arange(x0 + cell_m / 2, x1, cell_m), np.arange(y0 + cell_m / 2, y1, cell_m)
    sx, sy = np.meshgrid(xs, ys, indexing="ij")
    c, s = math.cos(start[2]), math.sin(start[2])
    wx, wy = start[0] + c * sx - s * sy, start[1] + s * sx + c * sy
    free = ~_in_rects(wx, wy, rects)
    seed = (int(np.clip(round((0.0 - x0) / cell_m - 0.5), 0, len(xs) - 1)),
            int(np.clip(round((0.0 - y0) / cell_m - 0.5), 0, len(ys) - 1)))
    reach = np.zeros_like(free)
    if free[seed]:
        reach[seed] = True
        stack = [seed]
        while stack:
            i, j = stack.pop()
            for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= a < free.shape[0] and 0 <= b < free.shape[1] and free[a, b] and not reach[a, b]:
                    reach[a, b] = True
                    stack.append((a, b))
    return np.column_stack((wx[reach], wy[reach]))


def footprint_corners(rear: np.ndarray, footprint) -> tuple:
    """The truck footprint's corners (ahead, behind, half width from the rear axle) at each rear-axle pose, world
    frame: (x, y), each shaped (poses, 4)."""
    ahead, behind, half = footprint
    cu, cv = np.array([ahead, ahead, -behind, -behind]), np.array([half, -half, half, -half])
    c, s = np.cos(rear[:, 2:3]), np.sin(rear[:, 2:3])
    return rear[:, 0:1] + c * cu - s * cv, rear[:, 1:2] + s * cu + c * cv


def explore_check(probe: dict, scene: dict, zone_site, footprint, base_pose_world: np.ndarray, rear_axle_x_in_base_m: float,
                  grid: dict | None, world: dict | None, start_check_: dict | None = None, scene_sha256: str | None = None,
                  run_scene_sha256: str | None = None, sample_every: int = 10) -> dict:
    """The autonomous survey's verdict (plan 6.6): the explorer's end complete or partial and home, V2' (the world
    check), no truth overlap of the truck with the scene's walls and blocks, the truth footprint inside the zone, at
    least one automatic leg, and the final bundle grid observing >= 80 % of the truth's reachable free cells."""
    ex = probe.get("explore") or {}
    events = ex.get("events") or []
    legs = ex.get("legs") or []
    start = (float(scene["start_rear"]["x_m"]), float(scene["start_rear"]["y_m"]), float(scene["start_rear"]["yaw_rad"]))
    rects = _rects(scene)
    out: dict = {"end": ex.get("end"), "home": bool(events) and events[-1].get("event") == "home",
                 "auto_legs": sum(1 for leg in legs if leg.get("kind") == "goto"),
                 "world_ok": bool(world and world.get("ok")),
                 # the grid is read in world coordinates: map <- world must be the identity (start_check)
                 "start_ok": bool(start_check_ and start_check_.get("ok")),
                 # the truth walls must be the scene the runner ran (its recorded SHA-256)
                 "scene_sha256": scene_sha256, "run_scene_sha256": run_scene_sha256,
                 "scene_matches_run": bool(scene_sha256) and scene_sha256 == run_scene_sha256}
    base = np.asarray(base_pose_world, float)[::sample_every]
    if len(base):
        yaw = yaw_of(base[:, 3:7])
        rear = np.column_stack((base[:, 0] + rear_axle_x_in_base_m * np.cos(yaw),
                                base[:, 1] + rear_axle_x_in_base_m * np.sin(yaw), yaw))
        cx, cy = footprint_corners(rear, footprint)
        ahead, behind, half = footprint
        mid = (ahead - behind) / 2  # the footprint's centre ahead of the rear axle
        centres = np.column_stack((rear[:, 0] + mid * np.cos(rear[:, 2]), rear[:, 1] + mid * np.sin(rear[:, 2])))
        touching = np.zeros(len(rear), bool)
        for wx, wy, hl, hw, wyaw in rects:  # the two boxes by their separating axes (closed), not sample points
            touching |= obb_overlap(centres, ((ahead + behind) / 2, half), rear[:, 2], (wx, wy), (hl, hw), wyaw)
        z = zone_world(zone_site, start)
        c, s = math.cos(start[2]), math.sin(start[2])
        u = c * (cx - start[0]) + s * (cy - start[1])
        v = -s * (cx - start[0]) + c * (cy - start[1])
        x0, x1, y0, y1 = zone_site
        outside = ((u < x0) | (u > x1) | (v < y0) | (v > y1)).any(axis=1)
        home_err = math.hypot(rear[-1, 0] - start[0], rear[-1, 1] - start[1])
        out.update({"poses": int(len(rear)), "overlap_poses": int(touching.sum()), "zone_exit_poses": int(outside.sum()),
                    "zone_world": z.round(4).tolist(), "truth_home_error_m": round(home_err, 3)})
    else:
        out.update({"poses": 0, "overlap_poses": None, "zone_exit_poses": None})
    cells = reachable_cells(zone_site, start, rects)
    out["reachable_cells"] = int(len(cells))
    out["observed"] = known_fraction(cells, grid)
    out["limits"] = {"observed_min": EXPLORE_OBSERVED_MIN, "ends": list(EXPLORE_ENDS), "auto_legs_min": 1}
    out["ok"] = bool(out["end"] in EXPLORE_ENDS and out["home"] and out["world_ok"] and out["start_ok"]
                     and out["scene_matches_run"] and out["poses"]
                     and out["overlap_poses"] == 0 and out["zone_exit_poses"] == 0 and out["auto_legs"] >= 1
                     and out["observed"] is not None and out["observed"] >= EXPLORE_OBSERVED_MIN)
    return out


LOOK_MOVED_M = 0.5  # an accepted look counts toward the switch condition after this much path since the last one
LOOK_STAMP_TOLERANCE_S = 0.05  # a look's stamp to the truth's step: the truck stands through it (recorded, not judged)


def look_pose_error(probe: dict, scene: dict, joint_stamps: np.ndarray, base_pose_world: np.ndarray,
                    rear_axle_x_in_base_m: float, tolerance_s: float = LOOK_STAMP_TOLERANCE_S) -> dict:
    """Recorded, not judged (plan 2026-10-27 A-v6 6.7, PR-4c): each standing look's rear axle as the explorer placed
    it (the probe's ``looks[].site`` at ``looks[].stamp_s``, moved to the world by the scene's start) against the
    truth's rear axle at that stamp; for the standing-look match's accepted looks, the truth error before (the
    believed pose) and after (the matched one) -- how many it made worse by more than 5 cm or 1 degree, and of those
    taken after the truck drove 0.5 m or more since the last accepted one (a second look where it stands is no new
    evidence, Codex PR-4c r2 P2-7) how many there were and how many reduced the error by 2 cm or more. The truth's final
    rear axle against the start too (position and heading)."""
    start = (float(scene["start_rear"]["x_m"]), float(scene["start_rear"]["y_m"]), float(scene["start_rear"]["yaw_rad"]))
    c0, s0 = math.cos(start[2]), math.sin(start[2])

    def world(site):
        return (start[0] + c0 * site[0] - s0 * site[1], start[1] + s0 * site[0] + c0 * site[1], start[2] + site[2])

    base = np.asarray(base_pose_world, float)
    stamps = np.asarray(joint_stamps, float)
    yaw = yaw_of(base[:, 3:7])
    rear = np.column_stack((base[:, 0] + rear_axle_x_in_base_m * np.cos(yaw),
                            base[:, 1] + rear_axle_x_in_base_m * np.sin(yaw), yaw))

    def err(site, row):
        w = world(site)
        return (math.hypot(w[0] - rear[row, 0], w[1] - rear[row, 1]),
                abs(math.remainder(w[2] - rear[row, 2], 2 * math.pi)))

    looks = [lk for lk in ((probe.get("explore") or {}).get("looks") or []) if lk.get("standing") and lk.get("site")]
    out: dict = {"looks": len(looks), "tolerance_s": tolerance_s}
    if not looks or not len(stamps):
        return {**out, "paired": 0}
    rows = rows_at(np.asarray([math.nan if lk.get("stamp_s") is None else float(lk["stamp_s"]) for lk in looks]),
                   stamps, tolerance_s)
    pos, ang, before_after = [], [], []
    for lk, row in zip(looks, rows, strict=True):
        if row < 0:
            continue
        e = err(lk["site"], int(row))
        pos.append(e[0])
        ang.append(e[1])
        m = lk.get("match") or {}
        if m.get("status") == "accepted" and m.get("believed_site"):
            before_after.append((err(m["believed_site"], int(row)), e,
                                 float(m.get("path_since_accept_m") or 0.0) >= LOOK_MOVED_M))
    out.update(paired=len(pos), unpaired=int(len(looks) - len(pos)))
    if pos:
        out.update(position_max_m=round(max(pos), 4), position_median_m=round(float(np.median(pos)), 4),
                   yaw_max_rad=round(max(ang), 5), position_last_m=round(pos[-1], 4))
    out["accepted"] = len(before_after)
    out["accepted_moved"] = sum(1 for *_, moved in before_after if moved)
    out["reduced"] = sum(1 for (bp, _by), (ap, _ay), moved in before_after if moved and bp - ap >= 0.02)
    out["worsened"] = sum(1 for (bp, by), (ap, ay), _m in before_after if ap - bp > 0.05 or ay - by > math.radians(1.0))
    home = rear[-1]
    out["truth_home"] = {"position_m": round(math.hypot(home[0] - start[0], home[1] - start[1]), 4),
                         "yaw_rad": round(abs(math.remainder(home[2] - start[2], 2 * math.pi)), 5)}
    return out


def judged_coverage(result: dict, nodes: dict, tour_config: dict, reference_runs: list, tour_path: Path | None,
                    grid: dict | None = None) -> dict:
    """L2 v2.5: the judged region (aisle bands, work approaches, observation poses, home) fully within reach of the
    final nodes, in the rear-axle frame; the placeable estimate's uncovered part reported, not judged; the tour the
    survey drove planned on this very scene. A tour file planned with a margin carries the judged cells it was
    planned for: the region rebuilt here must be those very cells (``judged_matches_tour``, gyro plan 4.6 -- a
    reference run left out or a changed tour config would otherwise judge another region, Codex P2)."""
    rx, ry = survey_tour.base_to_rear(nodes["x"], nodes["y"], nodes["yaw"], result["arguments"]["rear_axle_offset_m"])
    sites = np.column_stack((rx, ry))
    aisles = [tuple(map(tuple, a)) for a in tour_config["aisles"]]
    judged = survey_tour.judged_region(result, aisles, survey_tour.observation_poses(reference_runs))
    out = {"judged": survey_tour.region_coverage(judged, sites), "judged_known_fraction": known_fraction(judged, grid),
           "unsurveyed_estimate": survey_tour.region_coverage(survey_tour.placeable_estimate(result), sites),
           "observation_poses": len(survey_tour.observation_poses(reference_runs))}
    scene = survey_tour.scenario_sha256(result)
    if tour_path is not None:
        with np.load(tour_path) as tour:
            planned_on = str(tour["scenario_sha256"]) if "scenario_sha256" in tour.files else None
            planned_cells = np.asarray(tour["judged"]) if "judged" in tour.files else None
            if "judged_source" in tour.files:
                out["tour_judged_source"] = json.loads(str(tour["judged_source"]))
        out["tour_scene_matches"] = planned_on == scene
        out["tour_sha256"] = sha256(tour_path)
        if planned_cells is not None:
            out["judged_matches_tour"] = bool(planned_cells.shape == judged.shape and np.array_equal(planned_cells, judged))
    out["ok"] = bool(out["judged"]["ok"] and out.get("tour_scene_matches", True) and out.get("judged_matches_tour", True))
    return out


def coverage_report(result: dict, nodes: dict, tour_config: dict | None, reference_run: Path | None,
                    tour_path: Path | None, grid: dict | None) -> dict:
    """The survey's coverage verdict. The factory hall: the judged region of the tour config. A ``--layout scene``
    survey (a CT-2 scene file, live-default plan S3): the judged region is the hall's, so the verdict is the reference
    run's own path -- a run of the same scene -- within reach of the final nodes (base frame, as its truth is)."""
    if (result.get("arguments") or {}).get("layout") == "scene":
        if reference_run is None:
            return {"ok": False, "basis": "reference_path",
                    "reason": "a scene-file survey is judged by a reference run of the same scene; none given"}
        try:
            check = coverage_check(path_points(reference_run), np.column_stack((nodes["x"], nodes["y"])),
                                   COVERAGE_RADIUS_M)
        except (OSError, ValueError) as exc:
            return {"ok": False, "basis": "reference_path", "reference": str(reference_run), "reason": str(exc)}
        return {"basis": "reference_path", "reference": str(reference_run), **check}
    if tour_config is None:
        return {"ok": False, "reason": "no tour config: the judged region is not defined"}
    return judged_coverage(result, nodes, tour_config, [reference_run] if reference_run else [], tour_path, grid)


def path_points(run: Path) -> np.ndarray:
    """Every physics step's base position of a run (Isaac truth; a spooled log is refused when incomplete)."""
    return np.asarray(load_slam_log(run)["base_pose_world"], float)[:, :2]


def cost_check(records: list) -> dict:
    wall = np.asarray([r["wall_s"] for r in records if r.get("status") == "processed"], float)
    if not len(wall):
        return {"ok": False, "processed": 0}
    tail = wall[-max(1, len(wall) // 10):]
    # L2 v2.5: recorded, not judged (the deployment cost is V1' and V5's); ok says only that the survey processed any
    return {"ok": True, "processed": int(len(wall)),
            "mean_s": float(wall.mean()), "p99_s": float(np.percentile(wall, 99)), "max_s": float(wall.max()),
            "last10_mean_s": float(tail.mean()), "over_0_3_s": int((wall > SURVEY_KEYFRAME_MAX_S).sum())}


def moving_check(rigid: dict | None, arguments: dict) -> dict:
    """What can move in the survey's stage and reach the LiDAR plane, other than the truck and the carried pallet:
    rigid bodies (kinematic ones too: a script can drive them) as tall as the plane or of unknown height, any prim
    with a time-sampled attribute (tools/list_rigid_bodies.py), and obstacles the runner spawns (--new-obstacles). The runner's own scripted moves
    are the truck, the pallet, the cameras and the path and destination markers, none a collider. Not run (no list)
    is no pass."""
    if rigid is None:
        return {"ok": False, "reason": "no rigid body list (tools/list_rigid_bodies.py did not run or failed)"}
    allowed = ("/World/Forklift", "/World/Pallet")
    bodies = [r for r in rigid["rigid_bodies"] if r["root"] not in allowed]
    animated = [r for r in rigid.get("time_varying", []) if r["root"] not in allowed]
    # An animated prim fails whatever its default-time bound says (it is no height over time, Codex S2 round 2); a
    # body whose height cannot be told fails too.
    reaching = animated + [r for r in bodies if r["z_max_m"] is None or r["z_max_m"] >= LIDAR_PLANE_M]
    movers = bodies + animated
    spawned = arguments.get("new_obstacles")
    return {"ok": not reaching and not spawned, "roots": sorted({r["root"] for r in rigid["rigid_bodies"]}),
            "others": len(movers), "reaching_lidar_plane": reaching, "new_obstacles": spawned,
            "pallet_z_max_m": max((r["z_max_m"] for r in rigid["rigid_bodies"]
                                   if r["root"] == "/World/Pallet" and r["z_max_m"] is not None), default=None)}


STAGE_KEYS = ("scene_sha256", "forklift_urdf_sha256", "pallet_urdf_sha256", "script_sha256", "prism_colliders",
              "low_obstacles_removed")


def stage_provenance(result: dict) -> dict:
    """What the runner's stage is built from: the base scene's files, the URDFs, the runner script, the scene builder
    (sim/isaac/scene.py), the factory layout, the prism colliders, the dropped low props and the scenario itself."""
    src = result.get("source_sha256") or {}
    base = (result.get("arguments") or {}).get("base_scene")
    name = Path(base).name if base else None
    # scene_sha256 hashes every USD file beside the base scene; the one opened is the argument (Codex v2.5 round 4 P2-2)
    return {**{k: result.get(k) for k in STAGE_KEYS},
            "base_scene_file": name,
            "base_scene_file_sha256": (result.get("scene_sha256") or {}).get(name) if name else None,
            "scene_builder_sha256": src.get("sim/isaac/scene.py") if isinstance(src, dict) else None,
            "layout_sha256": (result.get("factory") or {}).get("layout_sha256"),
            "scenario_sha256": survey_tour.scenario_sha256(result) if "scenario" in result else None}


def rigid_provenance(rigid: dict | None, run: Path, result: dict, reference_run: Path | None) -> dict:
    """The rigid body list is evidence for this epoch's stage only when it was taken from this epoch's scene.usda, or
    from a reference run's whose stage provenance equals this epoch's (Codex v2.5 round 3 P2-4)."""
    if rigid is None:
        return {"ok": False, "reason": "no list"}
    listed = Path(rigid.get("scene", "")).resolve()
    if listed == (run / "scene.usda").resolve():
        return {"ok": True, "source": "this epoch"}
    if reference_run is None or listed != (reference_run / "scene.usda").resolve():
        return {"ok": False, "reason": f"listed {listed}, not this epoch's nor the given reference run's"}
    ref = json.loads((reference_run / "result.json").read_text())
    mine, theirs = stage_provenance(result), stage_provenance(ref)
    differ = sorted(k for k in mine if mine[k] != theirs[k])
    return {"ok": not differ and all(v is not None for v in mine.values()), "source": str(reference_run),
            "differ": differ, "missing": sorted(k for k, v in mine.items() if v is None)}


def received_check(records: list, runner_records: list) -> dict:
    """Every scan the bridge answered processed reached the runner (L2's finalize order: the replies all received,
    nothing in flight when the graph is written). A reply lost to the runner's closing socket is still in the graph,
    but then the order was not kept."""
    bridge = {r["scan_id"] for r in records if r.get("status") == "processed"}
    runner = {r["scan_id"] for r in runner_records if r.get("status") == "processed"}
    missing = sorted(bridge - runner)
    return {"ok": not missing, "bridge_processed": len(bridge), "runner_processed": len(runner),
            "not_received": missing[:20], "not_received_count": len(missing)}


def input_hashes(arguments: dict, root: Path) -> dict:
    """SHA-256 of every input file the run's arguments name (relative paths from the snapshot root)."""
    out = {}
    for key, value in sorted(arguments.items()):
        if key in NOT_INPUTS or not isinstance(value, str) or "://" in value:
            continue
        path = Path(value) if Path(value).is_absolute() else root / value
        if path.is_file():
            out[key] = {"path": value, "sha256": sha256(path)}
    return out


def finalize_check(epoch: Path, readback: Path) -> tuple[dict, np.ndarray | None]:
    bridge = epoch / "bridge"
    out: dict = {}
    exit_file = epoch / "run" / "exit_code"
    out["runner_exit"] = json.loads(exit_file.read_text()) if exit_file.exists() else None
    container = epoch / "bridge_container_exit"
    out["bridge_container_exit"] = container.read_text().strip() if container.exists() else None
    status = json.loads((bridge / "bridge_status.json").read_text()) if (bridge / "bridge_status.json").exists() else None
    out["bridge_status"] = status
    serialize = (bridge / "serialize.log").read_text() if (bridge / "serialize.log").exists() else ""
    out["serialized"] = "result=0" in serialize and "serialize exit 0" in serialize
    files = {name: bridge / "bundle" / name for name in ("map.posegraph", "map.data")}
    out["graph_files"] = {name: path.stat().st_size if path.exists() else None for name, path in files.items()}
    grab = json.loads((readback / "map_grab.json").read_text()) if (readback / "map_grab.json").exists() else None
    out["map_grab"] = grab
    graph = json.loads((readback / "dump" / "graph.json").read_text()) if (readback / "dump" / "graph.json").exists() else None
    out["graph"] = graph
    grid = None
    same = None
    if grab and grab.get("settled") and (readback / "map.npz").exists() and graph and "width" in graph:
        with np.load(readback / "map.npz") as m:
            grid = {"data": m["data"].copy(), "origin": m["origin"].copy(), "resolution_m": float(m["resolution_m"])}
        cells = np.fromfile(readback / "dump" / "grid.u8", dtype=np.uint8).reshape(graph["height"], graph["width"])
        same = bool(cells.shape == grid["data"].shape and np.array_equal(karto_to_map(cells), grid["data"])
                    and np.allclose(graph["origin"], grid["origin"][:2], rtol=0.0, atol=1e-9)
                    and abs(float(grid["origin"][2])) <= 1e-12
                    and abs(float(graph["resolution_m"]) - grid["resolution_m"]) <= 1e-9)
    out["readback_grid_is_the_graphs"] = same
    out["ok"] = bool(
        out["runner_exit"] is not None and out["runner_exit"].get("code") == 0
        and out["bridge_container_exit"] == "0"
        and status is not None and status.get("ok") and not status.get("pending")
        and not status.get("records_dropped") and not status.get("records_unsettled")
        and out["serialized"] and all(out["graph_files"].values()) and same)
    return out, grid


def nodes_check(nodes: dict, records: list) -> dict:
    processed = [r for r in records if r.get("status") == "processed"]
    stamps = np.asarray([r["stamp_s"] for r in processed], float)
    rows = rows_at(nodes["stamp_s"], stamps, STAMP_TOLERANCE_S) if len(stamps) else np.full(len(nodes["stamp_s"]), -1)
    last = processed[-1] if processed else None
    return {"ok": bool(len(nodes["stamp_s"]) == len(processed) and (rows >= 0).all()
                       and len(set(rows.tolist())) == len(rows)),
            "graph_scans": int(len(nodes["stamp_s"])), "processed": len(processed),
            "graph_scans_not_processed": int((rows < 0).sum()),
            "last_processed": {"scan_id": last["scan_id"], "stamp_s": last["stamp_s"]} if last else None,
            "first_stamp_s": float(stamps.min()) if len(stamps) else None,
            "last_stamp_s": float(stamps.max()) if len(stamps) else None}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--epoch", type=Path, required=True)
    ap.add_argument("--readback", type=Path, required=True)
    ap.add_argument("--slam-params", type=Path, required=True, help="the mapping params the survey ran with")
    ap.add_argument("--image", default=None, help="the ros2-dev image id the survey ran in")
    ap.add_argument("--reference-run", type=Path, default=None,
                    help="a run directory of operational missions (its path is checked for coverage); the survey's "
                         "own path otherwise")
    ap.add_argument("--rigid-bodies", type=Path, default=None, help="tools/list_rigid_bodies.py's output")
    ap.add_argument("--tour-config", type=Path, default=None, help="config/slam_survey_tour.yaml (its aisles)")
    ap.add_argument("--tour-path", type=Path, default=None, help="the tour the survey drove (tools/survey_tour.py)")
    ap.add_argument("--rigid-reference-run", type=Path, default=None,
                    help="the run whose scene.usda was listed when this epoch exported none (its stage must match)")
    ap.add_argument("--probe", type=Path, default=None,
                    help="the console probe's report: with --tour-path the tour must have arrived")
    ap.add_argument("--explore-probe", type=Path, default=None,
                    help="the console probe's report of an autonomous survey (EXPLORE=on): writes explore_check")
    ap.add_argument("--scene-file", type=Path, default=None, help="the survey's scene file (with --explore-probe)")
    ap.add_argument("--explore-zone", type=float, nargs=4, default=(-1.0, 7.0, -2.5, 2.5),
                    metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"), help="the explorer's zone in the site frame")
    ap.add_argument("--explore-footprint", type=float, nargs=3, default=(1.29, 0.17, 0.36),
                    metavar=("AHEAD", "BEHIND", "HALF_WIDTH"), help="the explorer's footprint about the rear axle")
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1],
                    help="the snapshot the run ran from (its relative argument paths)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--report", type=Path, required=True)
    args = ap.parse_args(argv)
    if args.explore_probe is not None and args.scene_file is None:
        ap.error("--explore-probe needs --scene-file (the truth walls, the start)")

    report: dict = {"epoch": str(args.epoch), "readback": str(args.readback)}
    finalize, grid = finalize_check(args.epoch, args.readback)
    report["finalize"] = finalize
    run = args.epoch / "run"
    records = read_records(args.epoch / "bridge")
    report["cost"] = cost_check(records)
    result = json.loads((run / "result.json").read_text()) if (run / "result.json").exists() else {}
    arguments = result.get("arguments") or {}
    try:
        report["received"] = received_check(records, load_list(run / "spool", "slam.records"))
    except (OSError, ValueError) as exc:
        report["received"] = {"ok": False, "reason": str(exc)}
    nodes_csv = args.readback / "dump" / "nodes.csv"
    nodes = read_nodes(nodes_csv) if nodes_csv.exists() else None
    if nodes is not None:
        report["nodes"] = nodes_check(nodes, records)
        try:
            log = load_slam_log(run)
        except (OSError, ValueError) as exc:  # the truth itself incomplete: neither check can pass
            report["world"] = report["start"] = {"ok": False, "reason": str(exc)}
        else:
            joint_stamps = np.asarray(log["joint_stamps_s"], float)
            base = np.asarray(log["base_pose_world"], float)
            tolerance = 0.5 * float(np.median(np.diff(joint_stamps)))  # half a physics step
            report["world"] = world_check(nodes, joint_stamps, base, tolerance)
            report["start"] = start_check(nodes, joint_stamps, base, tolerance)
        tour_config = yaml.safe_load(args.tour_config.read_text()) if args.tour_config is not None else None
        report["coverage"] = coverage_report(result, nodes, tour_config, args.reference_run, args.tour_path, grid)
        if args.reference_run is not None:
            # the operational path of a reference run, recorded beside the verdict (base frame, as its truth is)
            try:
                report["reference_path"] = {"reference": str(args.reference_run), **coverage_check(
                    path_points(args.reference_run), np.column_stack((nodes["x"], nodes["y"])), COVERAGE_RADIUS_M)}
            except (OSError, ValueError) as exc:
                report["reference_path"] = {"reference": str(args.reference_run), "reason": str(exc)}
    if args.tour_path is not None:
        probe = json.loads(args.probe.read_text()) if args.probe and args.probe.exists() else {}
        tour = probe.get("tour") or {}
        report["tour"] = {"ok": tour.get("end") == "arrived", "end": tour.get("end"), "progress_m": tour.get("progress_m"),
                          "events": [e for e in tour.get("events") or [] if e.get("event") != "departed"][-20:],
                          "play_warmup": tour.get("play_warmup")}
        # sim real defects 3.4 (Codex curvature review 1 P2): the tour's half play must be the run's
        with np.load(args.tour_path) as tour_file_:
            tour_h_ = float(tour_file_["steer_half_play_rad"]) if "steer_half_play_rad" in tour_file_.files else 0.0
        report["tour"]["half_play"] = survey_tour.half_play_match(tour_h_, arguments)
        report["tour"]["ok"] = bool(report["tour"]["ok"] and report["tour"]["half_play"]["ok"])
    rigid = json.loads(args.rigid_bodies.read_text()) if args.rigid_bodies and args.rigid_bodies.exists() else None
    report["moving"] = moving_check(rigid, arguments)
    report["moving"]["provenance"] = rigid_provenance(rigid, run, result, args.rigid_reference_run)
    report["moving"]["ok"] = bool(report["moving"]["ok"] and report["moving"]["provenance"]["ok"])

    written = False
    if finalize["ok"] and report["received"]["ok"] and nodes is not None and report["nodes"]["ok"]:
        args.out.mkdir(parents=True, exist_ok=True)
        for name in ("map.posegraph", "map.data"):
            shutil.copyfile(args.epoch / "bridge" / "bundle" / name, args.out / name)
        np.savez_compressed(args.out / "grid.npz", **grid)
        hashes = {name: sha256(args.out / name) for name in BUNDLE_FILES}
        version = args.readback / "slam_toolbox_version.txt"
        manifest = {
            "format": "slam_map_bundle/1",
            "map_id": map_id(hashes),
            "files": hashes,
            "map_from_world": [0.0, 0.0, 0.0],
            "map_from_world_check": report["start"],
            "grid": {"shape": list(grid["data"].shape), "origin": grid["origin"].tolist(),
                     "resolution_m": grid["resolution_m"], "source": "readback /map (slam_bundle_container.sh)"},
            "graph": {"scans": finalize["graph"]["scans"], "vertices": finalize["graph"]["vertices"],
                      "edges": finalize["graph"]["edges"]},
            "last_processed": report["nodes"]["last_processed"],
            "survey_stamps_s": [report["nodes"]["first_stamp_s"], report["nodes"]["last_stamp_s"]],
            "seed": result.get("seed"),
            "run": {key: result.get(key) for key in ("scene_sha256", "forklift_urdf_sha256", "pallet_urdf_sha256",
                                                     "pallet_geometry_sha256", "script_sha256", "source_sha256",
                                                     "scene_built_from_urdf_sha256", "arguments")},
            "inputs": input_hashes(arguments, args.root),
            "factory": {key: (result.get("factory") or {}).get(key) for key in ("layout_version", "layout_sha256")},
            "settings_synthetic": result.get("settings_synthetic"),
            "lidar_synthetic": result.get("lidar_synthetic"),
            "noise": {key: arguments.get(key) for key in sorted(arguments) if "noise" in key},
            "slam_params_sha256": sha256(args.slam_params),
            "slam_toolbox_version": version.read_text().strip() if version.exists() else None,
            "image": args.image,
            "survey": str(args.epoch),
        }
        (args.out / "manifest.json").write_text(json.dumps(manifest, indent=1))
        report["map_id"] = manifest["map_id"]
        written = True
    report["bundle_written"] = written
    if args.explore_probe is not None:
        try:
            probe = json.loads(args.explore_probe.read_text())
            raw = args.scene_file.read_bytes()
            scene = json.loads(raw)
            log = load_slam_log(run)
            report["explore_check"] = explore_check(
                probe, scene, tuple(args.explore_zone), tuple(args.explore_footprint), np.asarray(log["base_pose_world"], float),
                float(arguments["rear_axle_offset_m"]), grid if written else None, report.get("world"), report.get("start"),
                hashlib.sha256(raw).hexdigest(), (result.get("scene_layout") or {}).get("sha256"))
            # recorded beside the verdict, not part of it (PR-4c: the pose the explorer worked in against the truth)
            report["explore_check"]["look_pose_error"] = look_pose_error(
                probe, scene, np.asarray(log["joint_stamps_s"], float), np.asarray(log["base_pose_world"], float),
                float(arguments["rear_axle_offset_m"]))
        except (OSError, ValueError, KeyError) as exc:
            report["explore_check"] = {"ok": False, "reason": f"{type(exc).__name__}: {exc}"}
    report["ok"] = bool(written and all(report[k]["ok"] for k in ("world", "start", "coverage", "cost", "moving"))
                        and (report.get("tour") or {"ok": True})["ok"])
    args.report.write_text(json.dumps(report, indent=1))
    print(json.dumps({k: (v.get("ok") if isinstance(v, dict) else v) for k, v in report.items()}))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
