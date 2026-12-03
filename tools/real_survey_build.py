#!/usr/bin/env python3
"""The real survey build's mapping run, without a mask (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-5,
PR-C2b): a survey folder's record (and its supplement) mapped by slam_toolbox through the mapping bridge
(``forklift_ros.isaac_slam_bridge`` with ``keyframe_gate every``), its pose graph read back in a fresh container and
written as a map bundle. The site fit, the mark check, the start localization check and the ``site_survey/1``
report (2.2 steps 6-9) and the people mask (2.3) come in the next PRs; until then the bundle's frame is the odometry's,
placed on the site start (``frame: odometry_from_site_start_unfitted``) and it is not registered.

    real_survey_build.py laser --vehicle V --lidar L
        the bridge's ``laser_xyz_yaw`` (base_link <- laser) from the settings, as ``x,y,z,yaw``
    real_survey_build.py check SURVEY_DIR --laser X,Y,Z,YAW --vehicle V --lidar L
        the records closed cleanly (``.ok`` and footer) under the settings, and the bridge's laser is the settings';
        exit 0 when so, 2 otherwise -- run before the bridge's container is started
    real_survey_build.py drive SOCKET SURVEY_DIR OUT --laser X,Y,Z,YAW --vehicle V --lidar L
        the records copied to ``OUT/records`` and the same check on the copies, then the choice (``live.survey_build.SurveyInputs``) to the bridge one scan at a time, each
        reply in ``OUT/sends.jsonl``, the verdict in ``OUT/drive.json`` (with the records' hashes and the settings it
        was made with); exit 0 when ok
    real_survey_build.py bundle SURVEY_DIR --drive OUT --bridge DIR --container-exit FILE --readback DIR
        --slam-params YAML --image ID --vehicle V --lidar L --out BUNDLE --report REPORT
        the bundle (three files + ``manifest.json``) when the run finished clean and the read-back graph's nodes are
        the processed scans (every forced node among them) and the records and settings are still the drive's;
        ``BUNDLE`` and ``REPORT`` must not exist (a candidate is never replaced; exit 2); exit 0 when the report
        is ok

``deploy/slurm/real_survey_build.sbatch`` runs the three in order on ws1 (the ROS image) -- on the Jetson the teleop
bridge will start them (PR-D).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import sys
import tempfile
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


def settings_view(settings: Settings) -> dict:
    """What the drive and the bundle record of the settings (compared between the two)."""
    return {"lidar_sha256": settings.lidar_sha256, "chassis_sha256": settings.chassis_sha256,
            "calibration_id": settings.calibration_id, "laser_xyz_yaw": [float(v) for v in settings.laser_xyz_yaw]}


def check_records(paths, settings: Settings) -> tuple[list, list]:
    """``(problems, records)``: ``(record, record_incomplete)`` for a record its ``.ok`` does not name or whose footer
    is not clean (a failed sync, a dropped row: plan 2.1), ``(record, settings_<what>)`` for each setting its header
    names differently from the build's; ``records`` the clean ones' ``{name, sha256}``."""
    from forklift_core.live.survey_record import clean_record

    problems, records = [], []
    for n, path in enumerate(paths):
        clean = clean_record(path)
        if clean is None:
            problems.append((n, "record_incomplete"))
            continue
        head, _footer, digest = clean
        records.append({"name": Path(path).name, "sha256": digest})
        got = {"lidar_file": (head.get("lidar") or {}).get("sha256"),
               "chassis_urdf": (head.get("chassis_urdf") or {}).get("sha256"),
               "vehicle_calibration": ((head.get("config") or {}).get("vehicle") or {}).get("calibration_id")}
        want = {"lidar_file": settings.lidar_sha256, "chassis_urdf": settings.chassis_sha256,
                "vehicle_calibration": settings.calibration_id}
        problems += [(n, f"settings_{k}") for k in want if got[k] != want[k]]
    return problems, records


def stage_records(paths, dest: Path) -> list:
    """Each record and its ``.ok`` copied into ``dest`` (made here, so it must not exist): the drive hashes and sends
    the copies, so the hashes it records are of the bytes it sent, whatever happens to the survey folder meanwhile."""
    dest = Path(dest)
    dest.mkdir(parents=True)
    out = []
    for path in paths:
        path = Path(path)
        shutil.copyfile(path, dest / path.name)
        ok = Path(str(path) + ".ok")
        if ok.exists():
            shutil.copyfile(ok, dest / ok.name)
        out.append(dest / path.name)
    return out


def _laser_is_the_settings(laser: str, settings: Settings) -> bool:
    try:
        got = tuple(float(v) for v in laser.split(","))
    except ValueError:
        return False
    return got == tuple(float(v) for v in settings.laser_xyz_yaw)


def make_inputs(paths, settings: Settings, origin_rear=(0.0, 0.0, 0.0)):
    """The choice's inputs: the main record placed on the site start (the site frame's origin, ``start_rear`` [0, 0,
    0] by the site record's own rule)."""
    from forklift_core.live.survey_build import SurveyInputs

    return SurveyInputs(list(paths), vehicle=settings.vehicle, params=settings.params, lidar_cfg=settings.lidar_cfg,
                        origin_rear=origin_rear, rear_offset_m=settings.rear_offset_m)


def _has_supplement(inputs) -> bool:
    return len(inputs.records) > 1 or any(n > 0 for n, _ in inputs.problems)


def drive(inputs, exchange, out: Path, *, records=None, settings: Settings | None = None) -> dict:
    """Every scan of ``inputs.sends()`` through ``exchange`` (``SlamLinkClient.exchange``: one reply per scan, a
    ``failed`` one raised), in order, each reply a row of ``out/sends.jsonl``. Ends at the first failure. ``ok``: every
    scan answered, each expected one ``processed`` and each start-up drop ``skipped``, and no problem from the choice
    (its read and its sends, plus ``<role>_not_processed`` for a forced node slam_toolbox did not process). The main
    record's end problems (``END_PROBLEMS``, ``end_not_processed``) block a supplement only (plan 2.2-4): without one
    they are reported in ``end_problems`` and the drive stays ok. ``records`` (``check_records``) and ``settings`` are
    written with the verdict, so the bundle maps what the drive sent."""
    from forklift_core.live.survey_build import END_PROBLEMS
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
    end_problems = []
    if not _has_supplement(inputs):
        end_problems = [p for p in problems if p[0] == 0 and p[1] in (*END_PROBLEMS, "end_not_processed")]
        problems = [p for p in problems if p not in end_problems]
    result = {"ok": bool(complete and not problems and not unexpected), "complete": complete, "sent": sent,
              "replies": dict(sorted(replies.items())), "unexpected_status": unexpected, "failed": failed,
              "problems": problems, "end_problems": end_problems, "counts": dict(sorted(inputs.counts.items())),
              "forced": forced, "records": list(records or []),
              "settings": settings_view(settings) if settings is not None else None}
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


def _forced_nodes(nodes: dict, rows: list, *, main_end_optional: bool = False) -> dict:
    """Each forced node's scan in the read-back graph, by stamp (plan 2.2-4: a forced scan the graph does not hold
    fails its mark), with its graph pose (base_link, the map frame) and the odometry it was sent with. The main
    record's end is left out of ``missing`` when it is optional (no supplement to place on it)."""
    stamps = np.asarray(nodes["stamp_s"], float)
    found, missing = {}, []
    for r in rows:
        for role in r["roles"]:
            if not _forced(role):
                continue
            key = role if r["record"] == 0 else f"sup{r['record']}_{role}"
            hit = np.flatnonzero(np.abs(stamps - float(r["stamp_s"])) <= ssb.STAMP_TOLERANCE_S)
            if r["status"] != "processed" or len(hit) != 1:
                if not (main_end_optional and key == "end"):
                    missing.append(key)
                continue
            i = int(hit[0])
            found[key] = {"scan_id": r["scan_id"], "stamp_s": r["stamp_s"], "node": int(nodes["unique_id"][i]),
                          "graph_pose": [float(nodes["x"][i]), float(nodes["y"][i]), float(nodes["yaw"][i])],
                          "odom": r["odom"]}
    return {"ok": not missing, "nodes": found, "missing": missing}


def _write_new(dest: Path, text: str) -> Path:
    """``text`` in a file of its own beside ``dest``, written, synced and closed (an error here leaves nothing)."""
    fd, name = tempfile.mkstemp(prefix=f".{dest.name}.", dir=dest.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
    except BaseException:
        Path(name).unlink(missing_ok=True)
        raise
    return Path(name)


def bundle(*, survey: Path, drive_dir: Path, bridge_dir: Path, container_exit: Path, readback: Path, slam_params: Path,
           image: str | None, settings: Settings, out: Path, report_out: Path | None = None) -> dict:
    """The report; the bundle in ``out`` only when the run finished clean and its graph is whole (``finalize``, and
    the nodes are the processed scans), the survey's records and the settings are those the drive sent with, and
    ``out`` does not exist yet (written beside it and renamed: it appears whole or not at all). The report is ok when,
    besides, the drive was ok and every forced node is in the graph; the manifest carries that verdict too, so a
    bundle always says what it is. ``report_out``: the report, written whole before the bundle is published and then
    linked there without replacing anything (``report_written`` false when a file took the name meanwhile) -- a
    failure before the publication leaves neither."""
    out, drive_dir = Path(out), Path(drive_dir)
    report: dict = {"survey": str(survey), "frame": "odometry_from_site_start_unfitted", "out_exists": out.exists()}
    finalize, grid = _finalize(drive_dir, Path(bridge_dir), Path(container_exit), Path(readback))
    report["finalize"] = finalize
    drive_rep = json.loads((drive_dir / "drive.json").read_text()) if (drive_dir / "drive.json").exists() \
        else {"ok": False}
    report["drive"] = {k: drive_rep.get(k)
                       for k in ("ok", "complete", "sent", "replies", "failed", "problems", "end_problems")}
    problems, records = check_records(survey_paths(survey), settings)
    report["records_changed"] = bool(problems or records != drive_rep.get("records"))
    report["settings_changed"] = settings_view(settings) != drive_rep.get("settings")
    rows = [json.loads(x) for x in (drive_dir / "sends.jsonl").read_text().splitlines()] \
        if (drive_dir / "sends.jsonl").exists() else []
    nodes_csv = Path(readback) / "dump" / "nodes.csv"
    nodes = ssb.read_nodes(nodes_csv) if nodes_csv.exists() else None
    report["nodes"] = ssb.nodes_check(nodes, rows) if nodes is not None else {"ok": False, "reason": "no nodes.csv"}
    optional = len(drive_rep.get("records") or []) <= 1
    report["forced"] = _forced_nodes(nodes, rows, main_end_optional=optional) if nodes is not None \
        else {"ok": False, "nodes": {}, "missing": []}
    publish = (finalize["ok"] and report["nodes"]["ok"] and not report["out_exists"] and not report["records_changed"]
               and not report["settings_changed"])
    verdict = {"ok": bool(drive_rep.get("ok") and report["forced"]["ok"]), "drive_ok": bool(drive_rep.get("ok")),
               "forced_missing": report["forced"].get("missing", []),
               "end_problems": drive_rep.get("end_problems") or []}
    report["bundle_written"], report["ok"] = False, False
    tmp_bundle = tmp_report = None
    try:
        if publish:
            out.parent.mkdir(parents=True, exist_ok=True)
            tmp_bundle = Path(tempfile.mkdtemp(prefix=f".{out.name}.", dir=out.parent))
            manifest = _write_bundle(tmp_bundle, bridge_dir=Path(bridge_dir), readback=Path(readback), grid=grid,
                                     report=report, finalize=finalize, survey=Path(survey), records=records,
                                     settings=settings, slam_params=Path(slam_params), image=image, verdict=verdict)
            report["map_id"], report["bundle_written"], report["ok"] = manifest["map_id"], True, verdict["ok"]
        if report_out is not None:
            report_out = Path(report_out)
            report_out.parent.mkdir(parents=True, exist_ok=True)
            tmp_report = _write_new(report_out, json.dumps(report, indent=1))
        if tmp_bundle is not None:
            os.rename(tmp_bundle, out)  # an empty folder made meanwhile would be replaced; one with files refuses it
            tmp_bundle = None
        if tmp_report is not None:
            try:
                os.link(tmp_report, report_out)  # never replaces
                report["report_written"] = True
            except FileExistsError:
                report["report_written"] = False
    finally:
        if tmp_bundle is not None:
            shutil.rmtree(tmp_bundle, ignore_errors=True)
        if tmp_report is not None:
            tmp_report.unlink(missing_ok=True)
    return report


def _write_bundle(out: Path, *, bridge_dir: Path, readback: Path, grid: dict, report: dict, finalize: dict,
                  survey: Path, records: list, settings: Settings, slam_params: Path, image: str | None,
                  verdict: dict) -> dict:
    for name in ("map.posegraph", "map.data"):
        shutil.copyfile(bridge_dir / "bundle" / name, out / name)
    np.savez_compressed(out / "grid.npz", **grid)
    hashes = {name: ssb.sha256(out / name) for name in ssb.BUNDLE_FILES}
    version = readback / "slam_toolbox_version.txt"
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
        "survey": {"folder": str(survey), "records": records},
        "settings": settings_view(settings),
        "forced_nodes": report["forced"]["nodes"],
        "slam_params_sha256": ssb.sha256(slam_params),
        "slam_toolbox_version": version.read_text().strip() if version.exists() else None,
        "image": image,
        "build": verdict,
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1))
    return manifest


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("laser", "check", "drive", "bundle"):
        p = sub.add_parser(name)
        p.add_argument("--vehicle", type=Path, default=ROOT / "config" / "real" / "vehicle.yaml")
        p.add_argument("--lidar", type=Path, default=ROOT / "config" / "real" / "lidar.yaml")
        if name == "drive":
            p.add_argument("socket")
        if name in ("check", "drive"):
            p.add_argument("survey", type=Path)
            p.add_argument("--laser", required=True, help="the laser_xyz_yaw the bridge was started with")
        if name == "drive":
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
    if a.cmd in ("check", "drive"):
        # every refusal before the drive connects is exit 2: the batch then stops the bridge at once
        inputs, bad, records = None, [], []
        try:
            if a.cmd == "drive":
                a.out.mkdir(parents=True, exist_ok=True)
                paths = stage_records(paths, a.out / "records")
            bad, records = check_records(paths, settings)
        except OSError as exc:
            bad = [(0, "records_unreadable", f"{type(exc).__name__}: {exc}")]
        if not _laser_is_the_settings(a.laser, settings):
            bad = [*bad, (0, "laser_not_the_settings")]
        if not bad and a.cmd == "drive":
            try:
                inputs = make_inputs(paths, settings)
            except Exception as exc:  # noqa: BLE001 -- reported, and the batch must not wait on the bridge
                bad = [(0, "inputs_unreadable", f"{type(exc).__name__}: {exc}")]
        if bad or a.cmd == "check":
            result = {"ok": not bad, "complete": False, "sent": 0, "problems": [list(p) for p in bad],
                      "records": records, "settings": settings_view(settings)}
            if a.cmd == "drive":
                (a.out / "drive.json").write_text(json.dumps(result, indent=1))
            print(json.dumps({k: result[k] for k in ("ok", "problems", "records")}))
            return 2 if bad else 0
    if a.cmd == "drive":
        import time

        from forklift_core.localization import slam_link

        deadline = time.monotonic() + a.wait_s
        while not Path(a.socket).exists():
            if time.monotonic() > deadline:
                raise SystemExit(f"no bridge socket {a.socket} within {a.wait_s} s")
            time.sleep(1.0)
        client = slam_link.SlamLinkClient(a.socket, timeout_s=120.0)
        try:
            result = drive(inputs, client.exchange, a.out, records=records, settings=settings)
        finally:
            client.close()  # the bridge ends on it and slam_toolbox writes its graph (SLAM_SERIALIZE)
        print(json.dumps({k: result[k] for k in ("ok", "complete", "sent", "replies", "failed", "problems",
                                             "end_problems")}))
        return 0 if result["ok"] else 1
    if a.report.exists():
        print(f"report {a.report} exists: not replaced")
        return 2
    if a.report.resolve().is_relative_to(a.out.resolve()):
        print(f"report {a.report} must not be inside the bundle {a.out}")
        return 2
    report = bundle(survey=a.survey, drive_dir=a.drive, bridge_dir=a.bridge, container_exit=a.container_exit,
                    readback=a.readback, slam_params=a.slam_params, image=a.image, settings=settings, out=a.out,
                    report_out=a.report)
    if not report.get("report_written"):
        print(f"report {a.report} appeared meanwhile: not replaced (a bundle written carries its verdict)")
        return 2
    print(json.dumps({k: (v.get("ok") if isinstance(v, dict) else v) for k, v in report.items()}))
    return 0 if report["ok"] else 1


__all__ = ["Settings", "bundle", "check_records", "drive", "laser_arg", "load_settings", "make_inputs",
           "settings_view", "stage_records", "survey_paths"]

if __name__ == "__main__":
    raise SystemExit(main())
