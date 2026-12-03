#!/usr/bin/env python3
"""The real survey build's mapping run, without a mask (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-5,
PR-C2b): a survey folder's record (and its supplement) mapped by slam_toolbox through the mapping bridge
(``forklift_ros.isaac_slam_bridge`` with ``keyframe_gate every``), its pose graph read back in a fresh container and
written as a map bundle. The site fit, the mark check, the start localization check and the ``site_survey/1``
report (2.2 steps 6-9) and the people mask (2.3) come in the next PRs; until then the bundle's frame is the odometry's,
placed on the site start (``frame: odometry_from_site_start_unfitted``) and it is not registered.

    real_survey_build.py laser --vehicle V --lidar L
        the bridge's ``laser_xyz_yaw`` (base_link <- laser) from the settings, as ``x,y,z,yaw``
    real_survey_build.py drive SOCKET SURVEY_DIR OUT --vehicle V --lidar L
        the choice (``live.survey_build.SurveyInputs``) to the bridge one scan at a time, each reply in
        ``OUT/sends.jsonl``, the verdict in ``OUT/drive.json``; exit 0 when ok
    real_survey_build.py bundle SURVEY_DIR --drive OUT --bridge DIR --container-exit FILE --readback DIR
        --slam-params YAML --image ID --vehicle V --lidar L --out BUNDLE --report REPORT
        the bundle (three files + ``manifest.json``) when the run finished clean and the read-back graph's nodes are
        the processed scans (every forced node among them); exit 0 when the report is ok

``deploy/slurm/real_survey_build.sbatch`` runs the three in order on ws1 (the ROS image) -- on the Jetson the teleop
bridge will start them (PR-D).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))
import slam_survey_bundle as ssb  # noqa: E402

FORCED = ("start", "end")  # with every mark_<k>
SUPPLEMENT = "survey_sup1.jsonl"


def _forced(role: str) -> bool:
    return role in FORCED or role.startswith("mark_")


@dataclass(frozen=True)
class Settings:
    vehicle: object  # RealVehicleConfig
    params: object  # EncoderSpeedParams (the build ignores the speed bounds)
    lidar_cfg: object
    rear_offset_m: float
    laser_xyz_yaw: tuple
    lidar_sha256: str
    chassis_sha256: str
    calibration_id: str


def load_settings(vehicle: Path, lidar: Path) -> Settings:
    """The vehicle settings, their chassis model and URDF, and the lidar file -- each read once, so the hashes
    compared with the record's header and the values the build uses are one version (as the registry reads them)."""
    from forklift_core.live.real_run import bridge_laser_xyz_yaw, chassis_reference
    from forklift_core.live.real_teleop import EncoderSpeedParams
    from forklift_core.plant.real_vehicle import real_vehicle_from_mapping
    from forklift_core.sensors.lidar_cfg import lidar_config_from

    vpath = Path(vehicle).resolve()
    vdata = yaml.safe_load(vpath.read_bytes().decode("utf-8"))
    if not isinstance(vdata, dict) or not isinstance(vdata.get("chassis_model"), str):
        raise ValueError(f"{vehicle}: the vehicle settings must name their chassis_model file")
    chassis_path = (vpath.parent / vdata["chassis_model"]).resolve()
    chassis = yaml.safe_load(chassis_path.read_bytes().decode("utf-8"))
    cfg = real_vehicle_from_mapping(vdata, chassis)
    urdf = (chassis_path.parent / "forklift.urdf").read_bytes()
    _tip, rear_offset, _carriage = chassis_reference(urdf)
    lidar_bytes = Path(lidar).read_bytes()
    lidar_cfg = lidar_config_from(yaml.safe_load(lidar_bytes.decode("utf-8")))
    params = EncoderSpeedParams(radius_m=tuple(cfg.wheel_radius_m), counts_per_rev=tuple(cfg.counts_per_wheel_rev),
                                track_m=cfg.track_m, kappa_max=max(abs(k) for k in cfg.steering.curvature_range),
                                axle_accel_mps2=0.5, max_age_s=0.1, dt_min_s=0.02, dt_max_s=0.2)
    laser = tuple(float(v) for v in bridge_laser_xyz_yaw(lidar_cfg, float(rear_offset)))
    return Settings(cfg, params, lidar_cfg, float(rear_offset), laser, hashlib.sha256(lidar_bytes).hexdigest(),
                    hashlib.sha256(urdf).hexdigest(), cfg.calibration_id)


def laser_arg(settings: Settings) -> str:
    return ",".join(repr(float(v)) for v in settings.laser_xyz_yaw)


def survey_paths(folder: Path) -> list:
    """The folder's survey record, then its supplement if there is one (2.3-6: at most one)."""
    folder = Path(folder)
    out = [folder / "survey.jsonl"]
    if (folder / SUPPLEMENT).exists():
        out.append(folder / SUPPLEMENT)
    return out


def _head(path: Path) -> dict:
    with open(path, encoding="utf-8") as f:
        head = json.loads(f.readline())
    if not isinstance(head, dict) or head.get("t") != "header":
        raise ValueError(f"{path}: the first row is not the header")
    return head


def settings_problems(paths, settings: Settings) -> list:
    """``(record, settings_<what>)`` for each setting a record's header names differently from the build's."""
    out = []
    for n, path in enumerate(paths):
        head = _head(path)
        got = {"lidar_file": (head.get("lidar") or {}).get("sha256"),
               "chassis_urdf": (head.get("chassis_urdf") or {}).get("sha256"),
               "vehicle_calibration": ((head.get("config") or {}).get("vehicle") or {}).get("calibration_id")}
        want = {"lidar_file": settings.lidar_sha256, "chassis_urdf": settings.chassis_sha256,
                "vehicle_calibration": settings.calibration_id}
        out += [(n, f"settings_{k}") for k in want if got[k] != want[k]]
    return out


def make_inputs(paths, settings: Settings, origin_rear=(0.0, 0.0, 0.0)):
    """The choice's inputs: the main record placed on the site start (the site frame's origin, ``start_rear`` [0, 0,
    0] by the site record's own rule)."""
    from forklift_core.live.survey_build import SurveyInputs

    return SurveyInputs(list(paths), vehicle=settings.vehicle, params=settings.params, lidar_cfg=settings.lidar_cfg,
                        origin_rear=origin_rear, rear_offset_m=settings.rear_offset_m)


def drive(inputs, exchange, out: Path) -> dict:
    """Every scan of ``inputs.sends()`` through ``exchange`` (``SlamLinkClient.exchange``: one reply per scan, a
    ``failed`` one raised), in order, each reply a row of ``out/sends.jsonl``. Ends at the first failure. ``ok``: every
    scan answered, each expected one ``processed`` and each start-up drop ``skipped``, and no problem from the choice
    (its read and its sends, plus ``<role>_not_processed`` for a forced node slam_toolbox did not process)."""
    from forklift_core.localization.slam_link import SlamLinkFailure

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    replies: Counter = Counter()
    forced, unexpected = [], []
    failed = None
    sent = 0
    complete = True
    with open(out / "sends.jsonl", "w", encoding="utf-8") as rows:
        for s in inputs.sends():
            sent += 1
            row = {"scan_id": s.scan.scan_id, "stamp_s": s.scan.stamp_s, "record": s.candidate.n,
                   "roles": list(s.roles), "expect_pose": s.expect_pose, "measured": s.candidate.measured,
                   "odom": list(s.candidate.base), "rear": list(s.candidate.rear)}
            try:
                reply = exchange(s.scan)
            except SlamLinkFailure as exc:
                failed = {"scan_id": s.scan.scan_id, "reason": exc.reason if exc.reason is not None else str(exc)}
                rows.write(json.dumps({**row, "status": "failed", "reason": failed["reason"]}) + "\n")
                complete = False
                break
            replies[reply.status] += 1
            rows.write(json.dumps({**row, "status": reply.status, "reason": reply.reason,
                                   "slam_wall_s": reply.slam_wall_s}) + "\n")
            if reply.status != ("processed" if s.expect_pose else "skipped"):
                unexpected.append(s.scan.scan_id)
            for role in s.roles:
                if _forced(role):
                    forced.append({"role": role, "record": s.candidate.n, "scan_id": s.scan.scan_id,
                                   "stamp_s": s.scan.stamp_s, "status": reply.status})
    problems = [list(p) for p in inputs.problems]
    problems += [[f["record"], f"{f['role']}_not_processed"] for f in forced if f["status"] != "processed"]
    result = {"ok": bool(complete and not problems and not unexpected), "complete": complete, "sent": sent,
              "replies": dict(sorted(replies.items())), "unexpected_status": unexpected, "failed": failed,
              "problems": problems, "counts": dict(sorted(inputs.counts.items())), "forced": forced}
    (out / "drive.json").write_text(json.dumps(result, indent=1))
    return result


def _finalize(drive_dir: Path, bridge: Path, container_exit: Path, readback: Path) -> tuple[dict, dict | None]:
    """The simulated survey's finalize check (``slam_survey_bundle.finalize_check``) with the drive in place of the
    runner: the drive answered to its end, the bridge container exited 0 with a clean status, the graph was written,
    and the read-back /map settled and is the dumped graph's karto grid (resolution, origin, yaw 0)."""
    out: dict = {}
    d = json.loads((drive_dir / "drive.json").read_text()) if (drive_dir / "drive.json").exists() else None
    out["drive_complete"] = bool(d and d.get("complete"))
    out["bridge_container_exit"] = container_exit.read_text().strip() if container_exit.exists() else None
    status = json.loads((bridge / "bridge_status.json").read_text()) if (bridge / "bridge_status.json").exists() else None
    out["bridge_status"] = status
    serialize = (bridge / "serialize.log").read_text() if (bridge / "serialize.log").exists() else ""
    out["serialized"] = "result=0" in serialize and "serialize exit 0" in serialize
    files = {name: bridge / "bundle" / name for name in ("map.posegraph", "map.data")}
    out["graph_files"] = {name: p.stat().st_size if p.exists() else None for name, p in files.items()}
    grab = json.loads((readback / "map_grab.json").read_text()) if (readback / "map_grab.json").exists() else None
    out["map_grab"] = grab
    gpath = readback / "dump" / "graph.json"
    graph = json.loads(gpath.read_text()) if gpath.exists() else None
    out["graph"] = graph
    grid, same = None, None
    if grab and grab.get("settled") and (readback / "map.npz").exists() and graph and "width" in graph:
        with np.load(readback / "map.npz") as m:
            grid = {"data": m["data"].copy(), "origin": m["origin"].copy(), "resolution_m": float(m["resolution_m"])}
        cells = np.fromfile(readback / "dump" / "grid.u8", dtype=np.uint8).reshape(graph["height"], graph["width"])
        same = bool(cells.shape == grid["data"].shape and np.array_equal(ssb.karto_to_map(cells), grid["data"])
                    and np.allclose(graph["origin"], grid["origin"][:2], rtol=0.0, atol=1e-9)
                    and abs(float(grid["origin"][2])) <= 1e-12
                    and abs(float(graph["resolution_m"]) - grid["resolution_m"]) <= 1e-9)
    out["readback_grid_is_the_graphs"] = same
    out["ok"] = bool(out["drive_complete"] and out["bridge_container_exit"] == "0"
                     and status is not None and status.get("ok") and not status.get("pending")
                     and not status.get("records_dropped") and not status.get("records_unsettled")
                     and out["serialized"] and all(out["graph_files"].values()) and same)
    return out, grid


def _forced_nodes(nodes: dict, rows: list) -> dict:
    """Each forced node's scan in the read-back graph, by stamp (plan 2.2-4: a forced scan the graph does not hold
    fails its mark), with its graph pose (base_link, the map frame) and the odometry it was sent with."""
    stamps = np.asarray(nodes["stamp_s"], float)
    found, missing = {}, []
    for r in rows:
        for role in r["roles"]:
            if not _forced(role):
                continue
            key = role if r["record"] == 0 else f"sup{r['record']}_{role}"
            hit = np.flatnonzero(np.abs(stamps - float(r["stamp_s"])) <= ssb.STAMP_TOLERANCE_S)
            if r["status"] != "processed" or len(hit) != 1:
                missing.append(key)
                continue
            i = int(hit[0])
            found[key] = {"scan_id": r["scan_id"], "stamp_s": r["stamp_s"], "node": int(nodes["unique_id"][i]),
                          "graph_pose": [float(nodes["x"][i]), float(nodes["y"][i]), float(nodes["yaw"][i])],
                          "odom": r["odom"]}
    return {"ok": not missing, "nodes": found, "missing": missing}


def bundle(*, survey: Path, drive_dir: Path, bridge_dir: Path, container_exit: Path, readback: Path, slam_params: Path,
           image: str | None, settings: Settings, out: Path) -> dict:
    """The report; the bundle in ``out`` only when the run finished clean and its graph is whole (``finalize``, and
    the nodes are the processed scans). The report is ok when, besides, the drive was ok and every forced node is in
    the graph."""
    report: dict = {"survey": str(survey), "frame": "odometry_from_site_start_unfitted"}
    finalize, grid = _finalize(Path(drive_dir), Path(bridge_dir), Path(container_exit), Path(readback))
    report["finalize"] = finalize
    drive_rep = json.loads((Path(drive_dir) / "drive.json").read_text()) if (Path(drive_dir) / "drive.json").exists() \
        else {"ok": False}
    report["drive"] = {k: drive_rep.get(k) for k in ("ok", "complete", "sent", "replies", "failed", "problems")}
    rows = [json.loads(x) for x in (Path(drive_dir) / "sends.jsonl").read_text().splitlines()] \
        if (Path(drive_dir) / "sends.jsonl").exists() else []
    nodes_csv = Path(readback) / "dump" / "nodes.csv"
    nodes = ssb.read_nodes(nodes_csv) if nodes_csv.exists() else None
    report["nodes"] = ssb.nodes_check(nodes, rows) if nodes is not None else {"ok": False, "reason": "no nodes.csv"}
    report["forced"] = _forced_nodes(nodes, rows) if nodes is not None else {"ok": False, "nodes": {}, "missing": []}
    written = False
    out = Path(out)
    if finalize["ok"] and report["nodes"]["ok"]:
        out.mkdir(parents=True, exist_ok=True)
        for name in ("map.posegraph", "map.data"):
            shutil.copyfile(Path(bridge_dir) / "bundle" / name, out / name)
        np.savez_compressed(out / "grid.npz", **grid)
        hashes = {name: ssb.sha256(out / name) for name in ssb.BUNDLE_FILES}
        version = Path(readback) / "slam_toolbox_version.txt"
        manifest = {
            "format": "slam_map_bundle/1",
            "map_id": ssb.map_id(hashes),
            "files": hashes,
            "frame": report["frame"],
            "grid": {"shape": list(grid["data"].shape), "origin": grid["origin"].tolist(),
                     "resolution_m": grid["resolution_m"], "source": "readback /map (slam_bundle_container.sh)"},
            "graph": {k: finalize["graph"][k] for k in ("scans", "vertices", "edges")},
            "last_processed": report["nodes"]["last_processed"],
            "survey_stamps_s": [report["nodes"]["first_stamp_s"], report["nodes"]["last_stamp_s"]],
            "survey": {"folder": str(survey),
                       "records": [{"name": p.name, "sha256": ssb.sha256(p)} for p in survey_paths(survey)]},
            "settings": {"lidar_sha256": settings.lidar_sha256, "chassis_sha256": settings.chassis_sha256,
                         "calibration_id": settings.calibration_id, "laser_xyz_yaw": list(settings.laser_xyz_yaw)},
            "forced_nodes": report["forced"]["nodes"],
            "slam_params_sha256": ssb.sha256(Path(slam_params)),
            "slam_toolbox_version": version.read_text().strip() if version.exists() else None,
            "image": image,
        }
        (out / "manifest.json").write_text(json.dumps(manifest, indent=1))
        report["map_id"] = manifest["map_id"]
        written = True
    report["bundle_written"] = written
    report["ok"] = bool(written and drive_rep.get("ok") and report["forced"]["ok"])
    return report


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("laser", "drive", "bundle"):
        p = sub.add_parser(name)
        p.add_argument("--vehicle", type=Path, default=ROOT / "config" / "real" / "vehicle.yaml")
        p.add_argument("--lidar", type=Path, default=ROOT / "config" / "real" / "lidar.yaml")
        if name == "drive":
            p.add_argument("socket")
            p.add_argument("survey", type=Path)
            p.add_argument("out", type=Path)
            p.add_argument("--wait-s", type=float, default=600.0, help="how long to wait for the bridge's socket")
        if name == "bundle":
            p.add_argument("survey", type=Path)
            for key in ("drive", "bridge", "container-exit", "readback", "slam-params", "out", "report"):
                p.add_argument(f"--{key}", type=Path, required=True)
            p.add_argument("--image", default=None)
    a = ap.parse_args(argv)
    settings = load_settings(a.vehicle, a.lidar)
    if a.cmd == "laser":
        print(laser_arg(settings))
        return 0
    paths = survey_paths(a.survey)
    if a.cmd == "drive":
        import time

        from forklift_core.localization import slam_link

        bad = settings_problems(paths, settings)
        if bad:
            a.out.mkdir(parents=True, exist_ok=True)
            result = {"ok": False, "complete": False, "sent": 0, "problems": [list(p) for p in bad]}
            (a.out / "drive.json").write_text(json.dumps(result, indent=1))
            print(json.dumps(result))
            return 2
        inputs = make_inputs(paths, settings)
        deadline = time.monotonic() + a.wait_s
        while not Path(a.socket).exists():
            if time.monotonic() > deadline:
                raise SystemExit(f"no bridge socket {a.socket} within {a.wait_s} s")
            time.sleep(1.0)
        client = slam_link.SlamLinkClient(a.socket, timeout_s=120.0)
        try:
            result = drive(inputs, client.exchange, a.out)
        finally:
            client.close()  # the bridge ends on it and slam_toolbox writes its graph (SLAM_SERIALIZE)
        print(json.dumps({k: result[k] for k in ("ok", "complete", "sent", "replies", "failed", "problems")}))
        return 0 if result["ok"] else 1
    report = bundle(survey=a.survey, drive_dir=a.drive, bridge_dir=a.bridge, container_exit=a.container_exit,
                    readback=a.readback, slam_params=a.slam_params, image=a.image, settings=settings, out=a.out)
    a.report.write_text(json.dumps(report, indent=1))
    print(json.dumps({k: (v.get("ok") if isinstance(v, dict) else v) for k, v in report.items()}))
    return 0 if report["ok"] else 1


__all__ = ["Settings", "bundle", "drive", "laser_arg", "load_settings", "make_inputs", "settings_problems",
           "survey_paths"]

if __name__ == "__main__":
    raise SystemExit(main())
