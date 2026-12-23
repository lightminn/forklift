#!/usr/bin/env python3
"""The real survey build (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-9, 2.7): a survey folder's record (and
its supplement) mapped by slam_toolbox through the mapping bridge (``forklift_ros.isaac_slam_bridge`` with
``keyframe_gate every``), its pose graph read back in a fresh container and written as a map bundle; mapped twice
(the taped start, then the start the marks' fit places), the final map checked on its marks and its start, the L4 start
check run on it with the operating code, the people mask and the erase check (2.3, C3c) made, and the
``site_survey/1`` report written with its judgement (docs/plans/2026-12-05-survey-map-warn-not-refuse.md: a failed
quality check bound to this build is a warning, no map or a changed input a refusal with its fix). ``all`` does every
step on one reserved ``b<k>/`` with copies of the settings (``deploy/survey/real_survey_build.sh`` runs the container
steps).

    real_survey_build.py all SURVEY_DIR --site-layout YAML [--vehicle V --lidar L --layer YAML --slam-params YAML]
        exit 0 every check passed, 1 no map or warnings only, 2 another refusal, 3 the environment, 5 warnings only
        and a supplement drive possible; the last line ``{ok, reason, report, build, registrable, refusals,
        warnings, fix, hint}``

    real_survey_build.py laser --vehicle V --lidar L
        the bridge's ``laser_xyz_yaw`` (base_link <- laser) from the settings, as ``x,y,z,yaw``
    real_survey_build.py check SURVEY_DIR --laser X,Y,Z,YAW --vehicle V --lidar L
        the records closed cleanly (``.ok`` and footer) under the settings, the bridge's laser is the settings', and
        the folder's site record is the record's with each of its marks named once (``check_site``);
        exit 0 when so, 2 otherwise -- run before the bridge's container is started
    real_survey_build.py drive SOCKET SURVEY_DIR OUT --laser X,Y,Z,YAW --pass-id TOKEN --vehicle V --lidar L
        [--fit FIT --first-report REPORT]
        the records copied to ``OUT/records`` and the same check on the copies, then the choice
        (``live.survey_build.SurveyInputs``) to the bridge one scan at a time, each reply in ``OUT/sends.jsonl``, the
        verdict in ``OUT/drive.json`` (with the records' hashes, the settings it was made with and the pass token);
        exit 0 when ok. TOKEN: the pass's, the same value given as ``SLAM_PASS_ID`` to that pass's bridge and read-back
        containers -- ``bundle`` refuses a pass whose three do not agree. With ``--fit`` (a second mapping) the start is the fit's ``origin_rear``; a fit
        past the start tolerance drives on (a warning in the report), one not usable (``usable_fit``) or not made from
        these records, settings, site record and that first report is refused (exit 2)
    real_survey_build.py fit REPORT --survey SURVEY_DIR --out FIT --vehicle V --lidar L
        plan 2.2-6 on a good first build's report of this survey: the rigid fit of the forced marks (rear axle) on the
        folder's site record (each mark by the id its press named), the placement verdict and the start for the
        second mapping; exit 0 when ok, 1 when the placement is past the start tolerance, 2 when refused
    real_survey_build.py site-check REPORT --survey SURVEY_DIR --fit FIT --out CHECK --vehicle V --lidar L
        plan 2.2-7 on the second build's report (placed with FIT): the marks leave-one-out and directly, the start at
        the operating start tolerance; exit 0 when ok, 1 when a check fails, 2 when refused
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
import csv
import dataclasses
import hashlib
import io
import json
import math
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
import real_survey_erase as rse  # noqa: E402

from forklift_core.live import real_slam_launch, survey_erase, survey_site  # noqa: E402
from forklift_core.localization.start_reloc import base_from_rear  # noqa: E402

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
    chassis: dict | None = None  # the chassis model's parameters (bundle 5b: the no-return policy's nominal body)


def load_settings(vehicle: Path, lidar: Path) -> Settings:
    """The vehicle settings, their chassis model and URDF, and the lidar file -- each read once, so the hashes
    compared with the record's header and the values the build uses are one version (as the registry reads them)."""
    from forklift_core.live.real_run import bridge_laser_xyz_yaw, chassis_reference
    from forklift_core.live.survey_build import odom_params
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
    params = odom_params(cfg)
    laser = tuple(float(v) for v in bridge_laser_xyz_yaw(lidar_cfg, float(rear_offset)))
    return Settings(cfg, params, lidar_cfg, float(rear_offset), laser, hashlib.sha256(lidar_bytes).hexdigest(),
                    hashlib.sha256(urdf).hexdigest(), cfg.calibration_id, chassis=chassis)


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
    names differently from the build's, ``(record, record_buttons)`` unless it has one ``survey_start`` and one
    ``survey_end`` row, the start first, ``(1, <why>)`` for a supplement that is not its survey's pair
    (``survey_record.pair_problem``, the registration's rule: Codex C3c-2b sketch round 2 P2-5); ``records`` the
    clean ones' ``{name, sha256}``. Each record is read once: the hash, header and buttons judged are those bytes."""
    from forklift_core.live.survey_record import button_ns, clean_record_buttons, pair_problem

    problems, records, seen = [], [], {}
    for n, path in enumerate(paths):
        clean = clean_record_buttons(path)
        if clean is None:
            problems.append((n, "record_incomplete"))
            continue
        head, _footer, digest, buttons = clean
        seen[n] = (head, buttons)
        records.append({"name": Path(path).name, "sha256": digest})
        got = {"lidar_file": (head.get("lidar") or {}).get("sha256"),
               "chassis_urdf": (head.get("chassis_urdf") or {}).get("sha256"),
               "vehicle_calibration": ((head.get("config") or {}).get("vehicle") or {}).get("calibration_id")}
        want = {"lidar_file": settings.lidar_sha256, "chassis_urdf": settings.chassis_sha256,
                "vehicle_calibration": settings.calibration_id}
        problems += [(n, f"settings_{k}") for k in want if got[k] != want[k]]
        start, end = button_ns(buttons, "survey_start"), button_ns(buttons, "survey_end")
        if start is None or end is None or not start < end:
            # one start and one end button each, the start first: the replay and the registration read these rows
            # (Codex C3c-2b-1 code round 2 P2-2: two survey_end rows passed the build and failed the registration)
            problems.append((n, "record_buttons"))
    if len(paths) > 1 and 0 in seen and 1 in seen:
        why = pair_problem(seen[0][0], button_ns(seen[0][1], "survey_end"), seen[1][0],
                           button_ns(seen[1][1], "survey_start"))
        if why is not None:
            problems.append((1, why))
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


def make_inputs(paths, settings: Settings, origin_rear=(0.0, 0.0, 0.0), send_all=None):
    """The choice's inputs: the main record placed on the site start (the site frame's origin, ``start_rear`` [0, 0,
    0] by the site record's own rule). ``send_all``: ``(record, stamp_ns)`` keys of supplement scans sent whatever the
    gate says (``select.json``'s, plan 2.3-6)."""
    from forklift_core.live.survey_build import SurveyInputs

    hook = None
    if send_all is not None:
        keys = {(int(n), int(t)) for n, t in send_all}

        def hook(c):
            return (c.n, c.stamp_ns) in keys
    return SurveyInputs(list(paths), vehicle=settings.vehicle, params=settings.params, lidar_cfg=settings.lidar_cfg,
                        origin_rear=origin_rear, rear_offset_m=settings.rear_offset_m, send_all=hook)


def _has_supplement(inputs) -> bool:
    return len(inputs.records) > 1 or any(n > 0 for n, _ in inputs.problems)


def fit_records_ok(fit_records, records) -> bool:
    """A fit is made from the main record alone (the first pass maps it alone, plan 2.3-6) and places a build of that
    record, or of that record and its supplement (Codex C3c-2b sketch round 2 P2-1): ``fit_records`` exactly one
    ``survey.jsonl``, ``records`` that one or that one and one ``survey_sup1.jsonl``."""
    if not (isinstance(fit_records, list) and len(fit_records) == 1 and isinstance(fit_records[0], dict)
            and fit_records[0].get("name") == "survey.jsonl" and isinstance(records, list)):
        return False
    return records == fit_records or (len(records) == 2 and records[0] == fit_records[0]
                                      and isinstance(records[1], dict) and records[1].get("name") == SUPPLEMENT)


def _finite3(v) -> bool:
    return isinstance(v, list) and len(v) == 3 and all(
        isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v)


def usable_fit(fit, start_rear) -> bool:
    """A fit the later passes may place a build with (warn-not-refuse plan 2.3), whether or not it is ``ok`` (a
    placement past the start tolerance is a warning in the report): no ``problems``, a finite transform and start, and
    the start the transform applied to the taped start ``start_rear`` of the same site record bytes -- mask uses the
    transform, drive and select the start (Codex plan round 2 P2-4)."""
    if not isinstance(fit, dict) or fit.get("problems") != [] or not isinstance(fit.get("problems"), list):
        return False
    t, origin = fit.get("transform"), fit.get("origin_rear")
    if not (_finite3(t) and _finite3(origin)):
        return False
    want = survey_site.compose(tuple(float(v) for v in t), tuple(float(v) for v in start_rear))
    return all(abs(float(a) - float(b)) <= 1e-9 for a, b in zip(origin, want, strict=True))


def _site_record_of(path: Path, data: bytes | None = None):
    from forklift_core.live.site_record import load_site_record

    path = Path(path)
    return load_site_record(path, path.read_bytes() if data is None else data)


def read_fit(path: Path, *, records, settings: Settings, first_report: Path,
             site_record: Path) -> tuple[dict | None, str | None]:
    """A fit (``fit``'s output) for the second mapping: what the drive and the final report name of it, or the reason
    it is not used -- unreadable or without what it was made from, not usable (``usable_fit`` on ``site_record``'s
    taped start; a fit past the start tolerance is used, with a warning in the report), made from other records,
    settings or site record than these (Codex C2c review 1 P2), or not from ``first_report`` (review 2 P2: another
    first build of the same record and settings)."""
    try:
        raw = Path(path).read_bytes()
        fit = json.loads(raw)
        origin = [float(v) for v in fit["origin_rear"]]
        view = {"origin_rear": origin, "sha256": hashlib.sha256(raw).hexdigest(),
                **{k: fit[k] for k in ("report_sha256", "first_map_id", "site_record_sha256", "marks")}}
        record = _site_record_of(site_record)
    except (OSError, ValueError, KeyError, TypeError):
        return None, "fit_unreadable"
    if not usable_fit(fit, record.start_rear):
        return None, "fit_not_usable"
    if not fit_records_ok(fit.get("records"), records) or fit.get("settings") != settings_view(settings) \
            or fit.get("site_record_sha256") != record.sha256:
        return None, "fit_not_this_survey"
    try:
        first_raw = Path(first_report).read_bytes()
        first_map = json.loads(first_raw).get("map_id")
    except (OSError, ValueError, AttributeError):
        return None, "fit_not_this_first_build"
    if hashlib.sha256(first_raw).hexdigest() != fit["report_sha256"] or not first_map \
            or first_map != fit["first_map_id"]:
        return None, "fit_not_this_first_build"
    return view, None


def drive(inputs, exchange, out: Path, *, records=None, settings: Settings | None = None, fit=None,
          pass_id: str | None = None, masker=None, mask_sha256: str | None = None, send_all: dict | None = None) -> dict:
    """Every scan of ``inputs.sends()`` through ``exchange`` (``SlamLinkClient.exchange``: one reply per scan, a
    ``failed`` one raised), in order, each reply a row of ``out/sends.jsonl``. Ends at the first failure. ``ok``: every
    scan answered, each expected one ``processed`` and each start-up drop ``skipped``, and no problem from the choice
    (its read and its sends, plus ``<role>_not_processed`` for a forced node slam_toolbox did not process). The main
    record's end problems (``END_PROBLEMS``, ``end_not_processed``) block a supplement only (plan 2.2-4): without one
    they are reported in ``end_problems`` and the drive stays ok. ``records`` (``check_records``) and ``settings`` are
    written with the verdict, so the bundle maps what the drive sent; ``fit`` (``read_fit``) names the start the
    odometry was placed on in a second mapping; ``pass_id`` the token the pass's containers name too. ``masker``
    (``real_survey_erase.load_masker``, the final mapping): each scan's beams ending in the mask go as NaN, every row
    names them (``nan_beams``) and ``drive.json`` the mask (C3c-2 D5). ``laser``: the first sent scan's range limits,
    the Karto laser slam_toolbox made (the erase check's). ``send_all``: the ``select.json`` the inputs' chosen
    supplement scans came from (``{sha256, keys}``), named in ``drive.json`` (Codex C3c-2b sketch round 3 item 6)."""
    from forklift_core.live.survey_build import END_PROBLEMS
    from forklift_core.localization.slam_link import SlamLinkFailure

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    replies: Counter = Counter()
    forced, unexpected = [], []
    failed = None
    sent = 0
    complete = True
    digest = hashlib.sha256()  # the bytes written, as they are written: the bundle binds the rows to it
    laser = None
    masked = {"scans_with_nan": 0, "beams": 0}

    with open(out / "sends.jsonl", "wb") as handle:
        def put(row):
            line = (json.dumps(row) + "\n").encode()
            handle.write(line)
            digest.update(line)

        for s in inputs.sends():
            sent += 1
            row = {"scan_id": s.scan.scan_id, "stamp_s": s.scan.stamp_s, "record": s.candidate.n,
                   "roles": list(s.roles), "expect_pose": s.expect_pose, "measured": s.candidate.measured,
                   "odom": list(s.candidate.base), "rear": list(s.candidate.rear)}
            if "start" in s.roles and s.candidate.n == 0 and inputs.start_base is not None:
                row["start_odom"] = list(inputs.start_base)  # this scan is of after the truck drove on from the T
            scan = s.scan
            if laser is None:
                laser = {"range_min_m": float(scan.range_min_m), "range_max_m": float(scan.range_max_m)}
            if masker is not None:
                try:
                    nan = masker.beams(scan, s.candidate.n)
                except rse.Refused as exc:
                    failed = {"scan_id": scan.scan_id, "reason": f"mask: {exc}"}
                    put({**row, "status": "failed", "reason": failed["reason"]})
                    complete = False
                    break
                row["nan_beams"] = nan
                if nan:
                    ranges = np.array(scan.ranges_m, float, copy=True)
                    ranges[nan] = np.nan
                    scan = dataclasses.replace(scan, ranges_m=ranges)
                    masked["scans_with_nan"] += 1
                    masked["beams"] += len(nan)
            try:
                reply = exchange(scan)
            except SlamLinkFailure as exc:
                failed = {"scan_id": s.scan.scan_id, "reason": exc.reason if exc.reason is not None else str(exc)}
                put({**row, "status": "failed", "reason": failed["reason"]})
                complete = False
                break
            replies[reply.status] += 1
            put({**row, "status": reply.status, "reason": reply.reason, "slam_wall_s": reply.slam_wall_s})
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
              "settings": settings_view(settings) if settings is not None else None, "fit": fit,
              "pass_id": pass_id, "sends_sha256": digest.hexdigest(), "laser": laser,
              "mask": None if masker is None else {"sha256": mask_sha256, **masked}, "send_all": send_all,
              "fallback": None if masker is None else masker.fallback_info}
    (out / "drive.json").write_text(json.dumps(result, indent=1))
    return result


class NotDurable(OSError):
    """A synced write that could not be synced: what was published may not survive a power cut (exit 3)."""


def _sync(path: Path, *, published: bool = False) -> None:
    """fsync ``path`` (a file or a folder). ``published``: a failure is ``NotDurable`` (``report_not_durable``)."""
    try:
        fd = os.open(path, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    except OSError as exc:
        if published:
            raise NotDurable(exc.errno, f"report_not_durable: {path}: {exc.strerror or exc}") from exc
        raise


def _listing(path: Path) -> dict:
    """A ``sha256sum`` listing by file name (the containers write absolute paths in their own mounts)."""
    out = {}
    try:
        text = Path(path).read_text()
    except OSError:
        return out
    for line in text.splitlines():
        if line.strip():
            digest, name = line.split(maxsplit=1)
            out[Path(name.strip().lstrip("*")).name] = digest
    return out


def _read_bytes(path: Path) -> bytes | None:
    try:
        return Path(path).read_bytes()
    except OSError:
        return None


def _sha_bytes(raw: bytes | None) -> str | None:
    return None if raw is None else hashlib.sha256(raw).hexdigest()


def _nodes_from(raw: bytes) -> dict:
    """``ssb.read_nodes`` on bytes already read and hashed."""
    rows = list(csv.DictReader(io.StringIO(raw.decode())))
    return {key: np.asarray([float(r[key]) for r in rows]) for key in
            ("unique_id", "state_id", "stamp_s", "x", "y", "yaw", "odom_x", "odom_y", "odom_yaw")}


def _finalize(drive_dir: Path, bridge: Path, container_exit: Path, readback: Path) -> tuple[dict, dict | None]:
    """The simulated survey's finalize check (``slam_survey_bundle.finalize_check``) with the drive in place of the
    runner: the drive answered to its end, the bridge container exited 0 with a clean status, the graph was written,
    and the read-back /map settled and is the dumped graph's karto grid (resolution, origin, yaw 0). The dump is read
    once and must be what the read-back container listed right after the dumper (``dump_sha256.txt``, C3c-2 Codex
    round 4): ``dump_changed`` names a file that is not."""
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
    listed = _listing(readback / "dump_sha256.txt")
    raw = {name: _read_bytes(readback / "dump" / name) for name in ("graph.json", "grid.u8")}
    out["dump_changed"] = [n for n, b in raw.items() if b is None or listed.get(n) != _sha_bytes(b)]
    # a changed dump is not parsed (Codex C3c-2 code round 1 P3: a broken graph.json ended the step in a traceback)
    graph = json.loads(raw["graph.json"]) if "graph.json" not in out["dump_changed"] else None
    out["graph"] = graph
    grid, same = None, None
    npz = _read_bytes(readback / "map.npz")
    if grab and grab.get("settled") and npz is not None and graph and "width" in graph \
            and raw["grid.u8"] is not None:
        with np.load(io.BytesIO(npz)) as m:
            grid = {"data": m["data"].copy(), "origin": m["origin"].copy(), "resolution_m": float(m["resolution_m"])}
        cells = np.frombuffer(raw["grid.u8"], dtype=np.uint8).reshape(graph["height"], graph["width"])
        same = bool(cells.shape == grid["data"].shape and np.array_equal(ssb.karto_to_map(cells), grid["data"])
                    and np.allclose(graph["origin"], grid["origin"][:2], rtol=0.0, atol=1e-9)
                    and abs(float(grid["origin"][2])) <= 1e-12
                    and abs(float(graph["resolution_m"]) - grid["resolution_m"]) <= 1e-9)
    out["readback_grid_is_the_graphs"] = same
    out["ok"] = bool(out["drive_complete"] and out["bridge_container_exit"] == "0"
                     and status is not None and status.get("ok") and not status.get("pending")
                     and not status.get("records_dropped") and not status.get("records_unsettled")
                     and out["serialized"] and all(out["graph_files"].values()) and same
                     and not out["dump_changed"])
    return out, grid


ODOM_MATCH_M = 1e-4  # a node's odometry is the pose this pass sent (the ws1 C2b run: 0.0 on all 18 nodes)
ODOM_MATCH_RAD = 1e-4


def _token(path: Path) -> str | None:
    try:
        return Path(path).read_text().strip() or None
    except OSError:
        return None


def _graph_is_this_pass(nodes: dict, rows: list, bridge_dir: Path, readback: Path, pass_id: str | None) -> dict:
    """The read-back is of this pass's graph (Codex C2c reviews 2-3 P2): every node's odometry is the pose this drive
    sent with its scan (two passes of one record share the stamps, not the start; matched by stamp as ``nodes_check``
    does, nanoseconds kept), finite; the files the read-back loaded (``input_sha256.txt``, slam_bundle_container.sh)
    are the files the bundle copies; and the bridge container that wrote the graph, the drive and the read-back name
    this pass's token (``pass_id``: with no correction two passes send the same odometry)."""
    processed = [r for r in rows if r.get("status") == "processed"]
    stamps = np.asarray(nodes["stamp_s"], float)
    table = np.asarray([float(r["stamp_s"]) for r in processed], float)
    at = ssb.rows_at(stamps, table, ssb.STAMP_TOLERANCE_S) if len(table) else np.full(len(stamps), -1)
    unmatched = int((at < 0).sum())
    finite = True
    worst_m = worst_rad = 0.0
    for i, j in enumerate(at):
        if j < 0:
            continue
        o = [float(v) for v in processed[j]["odom"]]
        got = [float(nodes["odom_x"][i]), float(nodes["odom_y"][i]), float(nodes["odom_yaw"][i])]
        if not all(np.isfinite([*o, *got])):
            finite = False
            continue
        worst_m = max(worst_m, float(np.hypot(got[0] - o[0], got[1] - o[1])))
        worst_rad = max(worst_rad, abs(float(np.remainder(got[2] - o[2] + np.pi, 2 * np.pi) - np.pi)))
    loaded = _listing(Path(readback) / "input_sha256.txt")
    files = {name: hashlib.sha256((Path(bridge_dir) / "bundle" / name).read_bytes()).hexdigest()
             if (Path(bridge_dir) / "bundle" / name).exists() else None for name in ("map.posegraph", "map.data")}
    same_files = bool(loaded) and all(files[k] is not None and loaded.get(k) == files[k] for k in files)
    tokens = {"drive": pass_id, "bridge": _token(Path(bridge_dir) / "pass_id"),
              "readback": _token(Path(readback) / "pass_id")}
    same_pass = bool(pass_id) and len(set(tokens.values())) == 1
    return {"ok": bool(unmatched == 0 and finite and worst_m <= ODOM_MATCH_M and worst_rad <= ODOM_MATCH_RAD
                       and same_files and same_pass),
            "odom_worst_m": worst_m, "odom_worst_rad": worst_rad, "odom_finite": finite, "unmatched": unmatched,
            "readback_loaded_the_bundle_files": same_files, "pass_id": tokens}


def _forced_nodes(nodes: dict, rows: list, *, main_end_optional: bool = False) -> dict:
    """Each forced node's scan in the read-back graph, by stamp (plan 2.2-4: a forced scan the graph does not hold
    fails its mark), with its graph pose (base_link, the map frame) and the odometry it was sent with. The main
    record's end is left out of ``missing`` when it is optional (no supplement to place on it)."""
    from forklift_core.localization.slam_pose import compose, invert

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
            pose, odom = [float(nodes["x"][i]), float(nodes["y"][i]), float(nodes["yaw"][i])], r["odom"]
            found[key] = {"scan_id": r["scan_id"], "stamp_s": r["stamp_s"], "node": int(nodes["unique_id"][i]),
                          "graph_pose": pose, "odom": odom}
            if role == "start" and r.get("start_odom") is not None:
                # the T is where the truck stood at the button, the way driven since back from the node (Codex)
                found[key].update(graph_pose=[float(v) for v in compose(pose, compose(invert(odom), r["start_odom"]))],
                                  odom=r["start_odom"], node_pose=pose, node_odom=odom)
    return {"ok": not missing, "nodes": found, "missing": missing}


def record_mark_ids(path: Path) -> dict:
    """``mark_<k>`` -> the site record's mark the k-th press named. ValueError unless the presses are indexed 1, 2, ...
    in order, each naming a mark (Codex C2c review 2 P3: a repeated index would hide a row; an old record has no
    ids)."""
    out = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            if '"survey_mark"' not in line:
                continue
            row = json.loads(line)
            if row.get("t") != "survey_mark":
                continue
            k = row.get("index")
            if k != len(out) + 1:
                raise ValueError(f"the presses are indexed {[*range(1, len(out) + 1), k]}, not 1, 2, ... in order")
            if not isinstance(row.get("id"), str):
                raise ValueError(f"press {k} names no mark (a record made before the presses named them)")
            out[f"mark_{k}"] = row["id"]
    return out


def check_site(folder: Path) -> list:
    """The survey folder's site side, before any container (Codex C2c review 2 P3): its ``site_record.yaml`` loads, is
    the one the main record was made with (the header's hash). Marks it cannot use are the fit's warning."""
    from forklift_core.live.site_record import load_site_record

    folder = Path(folder)
    try:
        site_bytes = (folder / "site_record.yaml").read_bytes()
        record = load_site_record(folder / "site_record.yaml", site_bytes)
        head = _head(folder / "survey.jsonl")
    except (OSError, ValueError) as exc:
        return [(0, "site_record_unreadable", f"{type(exc).__name__}: {exc}")]
    problems = []
    if (head.get("survey") or {}).get("site_record_sha256") != record.sha256:
        problems.append((0, "site_record_changed"))
    return problems


def marks_misnamed(record, mark_ids: dict) -> str | None:
    """Why the pressed marks place nothing: they do not name each of the site record's marks once."""
    named, known = [str(v) for v in mark_ids.values()], [m.id for m in record.marks]
    if named and sorted(named) != sorted(known):
        return f"the presses name {named}, not each of the site record's marks {sorted(known)} once"
    return None


def survey_marks(path: Path, record, forced: dict | None = None) -> tuple[dict, dict, str | None]:
    """``(ids, tape, unused)``: the presses' names, the tape side of the fit, and why its marks are left out (None:
    they are not) -- misnamed or unnamed presses, or, with ``forced`` (a pass's forced nodes), a mark without one."""
    try:
        ids = record_mark_ids(path)
    except ValueError as exc:
        return {}, tape_points(record, {}), str(exc)
    unused = marks_misnamed(record, ids)
    tape = tape_points(record, ids)
    lost = [] if forced is None else [k for k in tape if k != survey_site.START and k not in forced]
    if lost:  # a leave-one-out needs all three: a fit on two has nothing to check it
        return ids, tape_points(record, {}), f"no still scan at {', '.join(str(ids[k]) for k in lost)}"
    return ids, tape, unused


def tape_points(record, mark_ids: dict) -> dict:
    """The fit's tape side (rear axle): the site record's start, and for each ``mark_<k>`` the site record's mark its
    press named (Codex C2c review 1 P2: the operator names the mark at the press, so the visiting order is free).
    The start alone when none was pressed (an autonomous survey from the start T), or when the presses do not name each
    of the record's marks once (keep-going audit B4: a map was refused for it; ``marks_unused`` says why): the fit and
    the site check then say ``no_marks`` and warn."""
    by_id = {m.id: tuple(float(v) for v in m.pose) for m in record.marks}
    out = {survey_site.START: tuple(float(v) for v in record.start_rear)}
    if marks_misnamed(record, mark_ids):
        return out
    for key in sorted(mark_ids, key=lambda k: int(k.split("_")[1])):
        out[key] = by_id[mark_ids[key]]
    return out


def graph_points(forced: dict, rear_offset_m: float, keys) -> dict:
    """The forced nodes' graph poses at the rear axle, by the tape's names. A mark's pose is defined at its forced scan
    (``O_mark = O_node``): that scan's first-beam span lies inside the mark's still window (``choose``), and the
    window's first sample would add nothing the tape can check. ValueError naming a key the graph does not hold."""
    missing = [k for k in keys if k not in forced]
    if missing:
        raise ValueError(f"no forced node for {missing}")
    return {k: survey_site.mark_rear(forced[k]["graph_pose"], forced[k]["odom"], forced[k]["odom"],
                                     rear_offset_m=rear_offset_m) for k in keys}


def site_fit_report(report: dict, report_sha256: str, survey: Path, settings: Settings) -> dict:
    """Plan 2.2-6 on a first build's report: the fit of the forced marks on the survey folder's site record, and the
    start (rear axle) the second mapping places the odometry on -- the fitted transform applied to the taped start.
    Made only from a good first build of this survey (Codex C2c review 1 P2): the report ok with its bundle, itself
    unfitted, its records and settings still the folder's and these, the folder's site record the one the main record
    was made with. ``problems`` lists what refused it (no ``origin_rear`` then); ``marks_unused``: why its marks place
    nothing (``survey_marks``; the map then stays on the start as driven)."""
    from forklift_core.live.site_record import load_site_record

    survey = Path(survey)
    problems = []
    if not (report.get("ok") is True and report.get("bundle_written") is True):
        problems.append(["first_build_not_ok"])
    if report.get("fit") is not None or report.get("frame") != "odometry_from_site_start_unfitted":
        problems.append(["not_a_first_build"])
    bad, records = check_records(survey_paths(survey), settings)
    if bad or records != report.get("records"):
        problems.append(["records_changed"])
    if settings_view(settings) != report.get("settings"):
        problems.append(["settings_changed"])
    out = {"ok": False, "problems": problems, "report_sha256": report_sha256, "records": records,
           "settings": settings_view(settings)}
    site_path = survey / "site_record.yaml"
    try:
        site_bytes = site_path.read_bytes()
        record = load_site_record(site_path, site_bytes)
        head = _head(survey / "survey.jsonl")
    except (OSError, ValueError) as exc:
        problems.append(["site_record_unreadable", f"{type(exc).__name__}: {exc}"])
        return out
    out.update(site=record.site, site_record_sha256=record.sha256)
    if (head.get("survey") or {}).get("site_record_sha256") != record.sha256:
        problems.append(["site_record_changed"])
    forced = (report.get("forced") or {}).get("nodes") or {}
    ids, tape, out["marks_unused"] = survey_marks(survey / "survey.jsonl", record, forced)
    out["marks"] = ids
    try:
        graph = graph_points(forced, settings.rear_offset_m, keys=tuple(tape))
    except (KeyError, TypeError, ValueError) as exc:
        problems.append(["forced_nodes", str(exc)])
        return out
    if problems:
        return out
    fit = survey_site.site_fit(graph, tape)
    origin = survey_site.compose(fit["transform"], tape[survey_site.START])
    out.update(fit, origin_rear=list(origin), first_map_id=report.get("map_id"))
    return out


def site_check_report(report: dict, survey: Path, fit_raw: bytes, settings: Settings) -> dict:
    """Plan 2.2-7 on a second build's report: its marks leave-one-out and directly against the folder's site record
    (0.10 m / 3 deg), its start against the site record's at the operating start tolerance (Codex C2c review 1 P2:
    the start is not a mark -- it is the fitted start, checked as the registration will). Made only on a good second
    build placed with this fit, of the records and settings the fit was made from. ``problems`` lists what refused
    it."""
    from forklift_core.live.site_record import load_site_record

    survey = Path(survey)
    problems = []
    fit = json.loads(fit_raw)
    fit_sha = hashlib.sha256(fit_raw).hexdigest()
    if not (report.get("ok") is True and report.get("bundle_written") is True):
        problems.append(["final_build_not_ok"])
    if report.get("frame") != "site_fitted" or (report.get("fit") or {}).get("sha256") != fit_sha:
        problems.append(["not_this_fit"])
    bad, records = check_records(survey_paths(survey), settings)
    if bad or records != report.get("records") or not fit_records_ok(fit.get("records"), records):
        problems.append(["records_changed"])
    if not (settings_view(settings) == report.get("settings") == fit.get("settings")):
        problems.append(["settings_changed"])
    out = {"ok": False, "problems": problems, "map_id": report.get("map_id"), "fit_sha256": fit_sha}
    try:
        site_bytes = (survey / "site_record.yaml").read_bytes()
        record = load_site_record(survey / "site_record.yaml", site_bytes)
    except (OSError, ValueError) as exc:
        problems.append(["site_record_unreadable", f"{type(exc).__name__}: {exc}"])
        return out
    head = _head(survey / "survey.jsonl")
    if record.sha256 != fit.get("site_record_sha256") or \
            (head.get("survey") or {}).get("site_record_sha256") != record.sha256:
        problems.append(["site_record_changed"])
    out.update(site=record.site, site_record_sha256=record.sha256)
    try:
        forced = (report.get("forced") or {}).get("nodes") or {}
        ids, tape, out["marks_unused"] = survey_marks(survey / "survey.jsonl", record, forced)
        out["marks"] = ids
        graph = graph_points(forced, settings.rear_offset_m, keys=tuple(tape))
    except (KeyError, TypeError, ValueError) as exc:
        problems.append(["forced_nodes", str(exc)])
        return out
    if problems:
        return out
    loo = survey_site.mark_check_loo(graph, tape)
    direct = survey_site.direct_check(graph, tape)
    for check in (loo, direct):
        for k, m in check["marks"].items():
            m.update(id=ids[k], node=forced[k].get("node"), stamp_s=forced[k].get("stamp_s"))
    start = survey_site.start_check(graph[survey_site.START], tape[survey_site.START])
    start["node"] = forced[survey_site.START].get("node")
    out.update(loo=loo, direct=direct, start=start, ok=bool(loo["ok"] and direct["ok"] and start["ok"]))
    return out


def _sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


INPUTS_MANIFEST = "inputs.json"  # beside inputs/: what copy_inputs copied (plan 2.7-2)
INPUT_KINDS = ("vehicle", "chassis", "urdf", "lidar", "layer", "slam_params")


def input_block(inputs_dir: Path, image: str | None) -> dict:
    """The report's ``inputs``: ``files`` ({relative path: sha256 or None}) and ``changed`` of the build's copies under ``inputs_dir`` (repository-relative
    paths, plan 2.7-2) against the list ``copy_inputs`` wrote beside it: ``changed`` names each listed copy that is
    gone or no longer the bytes copied, each file there that was never listed, and each copy whose repository original
    is gone or now differs (``input_changed``: the operating file was edited during the build). No readable list, or
    one without every kind: ``[inputs.json]``. ``kinds`` names each kind's copy; ``bridge_image`` the build's image."""
    base = Path(inputs_dir)
    try:
        manifest = json.loads((base.parent / INPUTS_MANIFEST).read_text())
        listed, kinds = dict(manifest["files"]), dict(manifest["kinds"])
        layout = dict(manifest["site_layout"])
    except (OSError, ValueError, KeyError, TypeError):
        return {"files": {}, "changed": [INPUTS_MANIFEST], "kinds": {}, "bridge_image": image}
    if set(kinds) != set(INPUT_KINDS) or not set(kinds.values()) <= set(listed):
        return {"files": {}, "changed": [INPUTS_MANIFEST], "kinds": {}, "bridge_image": image}
    present = {p.relative_to(base).as_posix() for p in base.rglob("*") if p.is_file()} if base.is_dir() else set()
    files, changed = {}, []
    for rel in sorted(set(listed) | present):
        f, orig = base / rel, ROOT / rel
        got = _sha(f) if f.is_file() else None
        files[rel] = got
        if got is None or listed.get(rel) != got or not orig.is_file() or _sha(orig) != got:
            changed.append(rel)
    # the site layout (Codex C3a round 4 P2): its copy beside inputs/ and the file it was copied from
    copy, src = base.parent / "site_layout.yaml", Path(str(layout.get("source")))
    if not copy.is_file() or _sha(copy) != layout.get("sha256") or not src.is_file() or _sha(src) != layout.get(
            "sha256"):
        changed.append("site_layout.yaml")
    return {"files": files, "changed": changed, "kinds": kinds, "bridge_image": image,
            "site_layout_sha256": layout.get("sha256"), "dir": str(base.resolve())}


def _same_map(block: dict, map_id) -> bool:
    return isinstance(block, dict) and map_id is not None and block.get("map_id") == map_id


def site_survey_report(*, survey: Path, final_raw: bytes, fit_raw: bytes, site_check: dict, l4: dict,
                       erase: dict | None, inputs: dict, settings: Settings, layout_path: Path,
                       l4_container=None, build_k: int | None = None) -> dict:
    """Plan 2.2-9 / 2.7-5: the ``site_survey/1`` report of one build -- the final (site-fitted) build's report, its fit,
    the site check, the L4 start check and the erase check on the final bundle, bound to the survey folder's records
    (``raw``, their hashes now; the build's copies must be those), the settings and the site layout the build used.
    ``ok`` only when every one of them passed on this map (``reasons`` names each that did not); ``erase`` None is
    ``not_run`` (before C3c no report is registrable). ``supplement_possible`` (the console's [보충 주행]): a main
    drive only, its ``.ok`` there, its end still taken and its end node within the start tolerance of the taped start,
    and the erase check's ``person_suspected`` the only reason; the erase check must name the layout's fixed objects.
    The records are copied once and every check, hash and scan summary reads the copy; a record replaced meanwhile is
    ``records_changed``. An erase block is taken only with its evidence re-read now as build ``build_k``'s
    (``real_survey_erase.erase_evidence_problem``, C3c-2 D7). A supplement build (two records) never offers another
    supplement; ``supplement_end_ok`` shows the end condition alone."""
    survey = Path(survey)
    with tempfile.TemporaryDirectory(prefix="site_survey_") as snap:
        # every reading below is of one copy of the records: the hashes published in ``raw`` are of the bytes checked
        staged = stage_records(survey_paths(survey), Path(snap) / "raw")
        layout_copy = Path(snap) / "site_layout.yaml"  # the layout parsed is the layout hashed (round 5 P2)
        shutil.copyfile(layout_path, layout_copy)
        out = _site_survey_report(survey=survey, staged=staged, final_raw=final_raw, fit_raw=fit_raw,
                                  site_check=site_check, l4=l4, erase=erase, inputs=inputs, settings=settings,
                                  layout_path=layout_copy, l4_container=l4_container, build_k=build_k)
        if _snapshot(survey_paths(survey)) != _snapshot(staged):
            if "records_changed" not in out["reasons"]:
                out["reasons"].insert(0, "records_changed")  # replaced while the report was written
            out["ok"] = False
            out["supplement_possible"] = False
    return finalize_judgement(out)  # after the last change check (Codex plan round 1 P2-5)


def finalize_judgement(report: dict) -> dict:
    """``registrable``, ``refusals`` and ``warnings`` of the shared judgement (``real_site.survey_judgement``, the
    report against its own map), and ``ok`` only with no reason, refusal or warning (warn-not-refuse plan 2.3)."""
    from forklift_core.live import real_site as rs

    refusals, warnings = rs.survey_judgement(report, report.get("map_id"))
    refusals = [r for r in refusals if r["what"] != "map_id"]  # a report without a map says so in its blocks
    report.update(registrable=not refusals, refusals=refusals, warnings=warnings)
    report["ok"] = bool(report["ok"] and not report["reasons"] and not refusals and not warnings)
    if not report["registrable"]:
        report["supplement_possible"] = False
    return report


NO_JUDGEMENT = {"registrable": False, "refusals": [], "warnings": [], "fix": None, "hint": None}


def judgement_line(report: dict) -> dict:
    """The result line's view of a report's judgement: ``fix`` and ``hint`` of the refusal one line shows."""
    from forklift_core.live import real_site as rs

    first = rs.refusal_first(report.get("refusals") or [])
    return {"registrable": bool(report.get("registrable")), "refusals": list(report.get("refusals") or []),
            "warnings": [w["what"] for w in report.get("warnings") or []],
            "fix": None if first is None else first["fix"], "hint": None if first is None else rs.FIX_HINT[first["fix"]]}


def _snapshot(paths) -> list:
    """``[(name, sha256)]`` of each record and its ``.ok`` (None when it is not there)."""
    out = []
    for path in paths:
        ok = Path(str(path) + ".ok")
        out += [(Path(path).name, _sha(path) if Path(path).is_file() else None),
                (ok.name, _sha(ok) if ok.is_file() else None)]
    return out


L4_TOKEN_LABEL = "forklift.l4_token"


# The L4 bridge container's whole command (Codex C3a round 9 P1: parsing parts of a shell script misses comments and
# --param): the runner takes it from `real_survey_build.py l4-script` and the report requires the container's
# Config.Cmd to be ["bash", "-c", L4_BRIDGE_SCRIPT] byte for byte. Each path is one of the mounts checked; the laser
# comes from the container's LASER variable and the bridge compares it with the client's hello.
L4_BRIDGE_SCRIPT = real_slam_launch.BRIDGE_SCRIPT  # the operating launcher runs the same bytes


# the code an L4 verdict depends on: the client (survey_l4, real_run, the layer), the bridge and its core, the
# localization keys -- every Python file of forklift_core and forklift_ros and the two tools
CODE_TREES = real_slam_launch.CODE_TREES  # one definition, the operating launcher compares with it too
CODE_FILES = real_slam_launch.CODE_FILES
code_sha256 = real_slam_launch.code_sha256


def l4_container_record(build: Path):
    """``b<k>``'s bridge container record for the report: None only when L4 stopped at its pre-check (no record and
    none of the folders the runner makes just before starting the bridge); a record there but unreadable, or missing
    beside those folders (``docker inspect`` failed), is ``{}`` -- a bridge that started, never bound (Codex code
    rounds 3-4 P1)."""
    cpath = Path(build) / "l4_container.json"
    if cpath.exists():
        return _read_container(cpath) or {}
    return {} if any((Path(build) / d).exists() for d in ("l4_bridge", "l4_sock", "l4_pycache")) else None


def _read_container(path: Path):
    """A ``docker inspect`` record, or None when it cannot be read (Codex C3a round 11 P2: a truncated file is an
    unbound L4, not a stopped report)."""
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def _bridge_command_is_the_runner_s(config: dict) -> bool:
    """The container ran ``bash -c L4_BRIDGE_SCRIPT`` with no entrypoint of the image's in front of it (Codex C3a round
    10 P1: an entrypoint could load another overlay; the runner starts it with ``--entrypoint ""``)."""
    return list(config.get("Cmd") or []) == ["bash", "-c", L4_BRIDGE_SCRIPT] and not config.get("Entrypoint")


L4_GRAPH = "/bundle/map"  # slam_map.MapBundle.graph_prefix of the bundle mounted at /bundle


# the runner's L4 bridge mounts, all of them (Codex C3a round 12 P1: another mount under /workspace could shadow the
# bridge's code)
L4_MOUNTS = ("/workspace", "/bundle", "/params/slam.yaml", "/run/slam", "/out")


def json_object(raw, what: str) -> dict:
    """One step file's JSON, which must be an object: ``ValueError`` naming the file otherwise (Codex code round 2
    P2: a list or a number is no step result, and never reaches ``.get``)."""
    out = json.loads(raw)
    if not isinstance(out, dict):
        raise ValueError(f"{what}: not a JSON object")
    return out


def _precheck_without_bridge(l4: dict, inputs: dict, container) -> bool:
    """The runner's first l4 call, before any bridge: a pre-check with no socket and no bridge token, run from its own
    empty bytecode cache ``b<k>/l4_pre_pycache`` (the bridge's client uses ``l4_pycache``), and no bridge container
    record beside it (the runner writes ``l4_container.json`` only after starting the bridge). Only such a block is
    bound without the bridge container (Codex code rounds 1-3 P1: a run's block relabelled ``precheck`` is not)."""
    base = inputs.get("dir")
    return (container is None and l4.get("stage") == "precheck" and l4.get("socket") is None
            and l4.get("bridge_token") is None
            and base is not None and l4.get("client_pycache_prefix") == str(Path(base).parent / "l4_pre_pycache"))


def _container_bound(l4: dict, container, inputs: dict, start_pose) -> bool:
    """The L4 pass came from the bridge container the build's runner started (Codex C3a round 5 P1: the client cannot
    see what the bridge read): ``container`` is that container's ``docker inspect`` record, its label the token the
    l4 command was given, its image the build's, its SLAM parameters the build's copy and its bundle the one L4 read.
    A record of the wrong shape is not bound (round 12 P2)."""
    try:
        return _container_bound_checked(l4, container, inputs, start_pose)
    except (AttributeError, TypeError, ValueError, KeyError):
        return False


def _container_bound_checked(l4: dict, container, inputs: dict, start_pose) -> bool:
    if isinstance(container, list) and len(container) == 1:
        container = container[0]
    if not isinstance(container, dict) or not l4.get("bridge_token"):
        return False
    labels = (container.get("Config") or {}).get("Labels") or {}
    listed = container.get("Mounts") or []
    if not isinstance(listed, list) or not all(isinstance(m, dict) for m in listed):
        return False
    mounts = {m.get("Destination"): m.get("Source") for m in listed}
    if len(listed) != len(L4_MOUNTS) or set(mounts) != set(L4_MOUNTS):
        return False
    kinds, base = inputs.get("kinds") or {}, inputs.get("dir")
    if base is None or kinds.get("slam_params") is None:
        return False
    params, build = str(Path(base) / kinds["slam_params"]), Path(base).parent
    # round 7 P1: the socket and output folders are this build's own (made by the runner with mkdir), the bridge was
    # started on the mounted paths, and its instance files are read against values computed here
    return (labels.get(L4_TOKEN_LABEL) == l4["bridge_token"] and container.get("Image") == inputs.get("bridge_image")
            and mounts.get("/params/slam.yaml") == params
            and mounts.get("/workspace") == str(ROOT)  # round 11 P1: the bridge's code is this checkout's
            and l4.get("bundle") is not None and mounts.get("/bundle") == str(Path(l4["bundle"]).resolve())
            and l4.get("socket") == str(build / "l4_sock" / "slam.sock")
            and l4.get("client_pycache_prefix") == str(build / "l4_pycache")
            and mounts.get("/run/slam") == str(build / "l4_sock") and mounts.get("/out") == str(build / "l4_bridge")
            and _bridge_command_is_the_runner_s(container.get("Config") or {})
            and _bridge_read(build / "l4_bridge", Path(params), start_pose))


# the keys real_slam_bridge.instance_params puts over the mapping parameters for its own instance
INSTANCE_KEYS = ("scan_topic", "map_name", "transform_publish_period", "use_sim_time")


def _bridge_read(out_dir: Path, params_copy: Path, start_pose) -> bool:
    """Codex C3a rounds 6-7 P1: what the answering bridge read. The bridge writes each instance's parameters to its
    output folder (``params_<k>.yaml``: the mapping parameters it was given, under its graph and start pose); each
    must be the build's SLAM parameter copy as the localization keys put it on the graph at ``/bundle/map``, apart
    from the instance's own keys, and the first instance's start pose must be L4's start (computed here, not read
    from the file)."""
    import math
    import re

    from slam_localization_params import localization_params

    try:
        files = sorted(Path(out_dir).glob("params_*.yaml"))
        if not files or any(re.fullmatch(r"params_[1-9][0-9]*\.yaml", f.name) is None for f in files) \
                or not (Path(out_dir) / "params_1.yaml").is_file():
            return False  # round 8 P2: only the bridge's own instance files, the first one there
        files.sort(key=lambda f: int(f.stem.split("_")[1]))
        mapping = yaml.safe_load(params_copy.read_text())
        for n, f in enumerate(files):
            got = yaml.safe_load(f.read_text())["/**"]["ros__parameters"]
            pose = [float(v) for v in got["map_start_pose"]]
            if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
                return False
            if n == 0 and any(abs(a - float(b)) > 1e-9 for a, b in zip(pose, start_pose, strict=True)):
                return False
            want = localization_params(mapping, L4_GRAPH, pose)["slam_toolbox"]["ros__parameters"]
            if {k: v for k, v in got.items() if k not in INSTANCE_KEYS} != \
                    {k: v for k, v in want.items() if k not in INSTANCE_KEYS}:
                return False
    except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError, yaml.YAMLError):
        return False
    return True


def _settings_are_the_copies(settings: Settings, inputs: dict) -> bool:
    """The settings read back from the build's copies (vehicle, chassis, URDF, lidar) are the ones judged with."""
    kinds, base = inputs.get("kinds") or {}, inputs.get("dir")
    try:
        copy = load_settings(Path(base) / kinds["vehicle"], Path(base) / kinds["lidar"])
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
        return False
    return (settings_view(copy) == settings_view(settings) and copy.calibration_id == settings.calibration_id
            and copy.params == settings.params and copy.rear_offset_m == settings.rear_offset_m)


def l4_lidar_config(settings: Settings, layer_raw: dict):
    """The lidar config the L4 judges with: the operating run's no-return policy by the one rule (bundle 5b) on the
    settings' chassis model and the layer file -- no chassis model, no policy."""
    from forklift_core.sensors.lidar_cfg import run_no_return_policy

    if settings.chassis is None:
        return settings.lidar_cfg
    return run_no_return_policy(settings.lidar_cfg, chassis=settings.chassis, layer_cfg=layer_raw)


def l4_no_return_head(settings: Settings, layer: Path) -> dict | None:
    """The no-return policy head an L4 on these settings and this layer file reports (None: the layer unreadable)."""
    from forklift_core.sensors.lidar_cfg import policy_head

    try:
        return policy_head(l4_lidar_config(settings, yaml.safe_load(Path(layer).read_text())))
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
        return None


def _l4_bound(l4: dict, *, record_sha: str, inputs: dict, settings: Settings) -> bool:
    """The L4 block was run on this build's main record, its layer and SLAM parameter copies, its bridge image and its
    laser, its lidar file, chassis and vehicle calibration (Codex C3a rounds 3-4 P1: ``verdict`` and ``map_id``
    alone admit another record's pass on the same map; the laser alone another self mask's)."""
    files, kinds = inputs.get("files") or {}, inputs.get("kinds") or {}
    want = {"record_sha256": record_sha, "layer_sha256": files.get(kinds.get("layer")),
            "slam_params_sha256": files.get(kinds.get("slam_params")), "image": inputs.get("bridge_image"),
            "laser_xyz_yaw": [float(v) for v in settings.laser_xyz_yaw], "lidar_sha256": settings.lidar_sha256,
            "chassis_sha256": settings.chassis_sha256, "calibration_id": settings.calibration_id,
            "code_sha256": code_sha256(),
            # bundle 5b (Codex impl r1 P2-3): the policy from this build's chassis model and layer copy -- the URDF
            # hash does not hold the outline the mount ring is judged against
            "no_return": None if kinds.get("layer") is None or inputs.get("dir") is None else l4_no_return_head(
                settings, Path(inputs["dir"]) / kinds["layer"])}
    return all(v is not None for v in want.values()) and all(l4.get(k) == v for k, v in want.items())


SUPPLEMENT_BUILDS = True  # C3c-2b-2: ``all`` builds a supplement folder (plan 2.9); a main-only report may offer one


def _site_survey_report(*, survey: Path, staged: list, final_raw: bytes, fit_raw: bytes, site_check: dict, l4: dict,
                        erase: dict | None, inputs: dict, settings: Settings, layout_path: Path,
                        l4_container=None, build_k: int | None = None) -> dict:
    from forklift_core.live import site_record as sr
    from forklift_core.live.real_site import JUDGEMENT, REAL_ENCODER_MODEL, SITE_REPORT_KIND
    from forklift_core.live.survey_scans import iter_rows, scan_summary

    final = json.loads(final_raw)
    fit = json.loads(fit_raw)
    fit_sha = hashlib.sha256(fit_raw).hexdigest()
    map_id = final.get("map_id") if final.get("bundle_written") is True else None
    reasons: list = []
    if not (final.get("ok") is True and final.get("bundle_written") is True and final.get("frame") == "site_fitted"
            and (final.get("fit") or {}).get("sha256") == fit_sha):
        reasons.append("final_build_not_ok")
    build_problems = list(dict.fromkeys(str(w) for w in [
        *(final.get("problems") or []), *(["marks_unused"] if fit.get("marks_unused") or site_check.get("marks_unused") else [])]))
    if build_problems:
        reasons.append("survey_problems")  # the drive's own, the map made in spite of them (keep-going audit B1)
    if fit.get("ok") is not True:
        reasons.append("fit_not_ok")  # the start placed past the operating start tolerance (2.2-6)
    paths = staged
    bad, records = check_records(paths, settings)
    other = [b for b in bad if not str(b[1]).startswith("settings_")]
    if other or records != final.get("records") or not fit_records_ok(fit.get("records"), records):
        reasons.append("records_changed")
    if len(other) != len(bad):  # a record made under other settings: rebuilding on these never helps (plan 1.1)
        reasons.append("records_settings_mismatch")
    if not (settings_view(settings) == final.get("settings") == fit.get("settings")):
        reasons.append("settings_changed")
    files, kinds = inputs.get("files") or {}, inputs.get("kinds") or {}
    if (files.get(kinds.get("lidar")) != settings.lidar_sha256
            or files.get(kinds.get("urdf")) != settings.chassis_sha256):
        reasons.append("settings_not_the_copies")  # Codex C3a round 6 P2: judged on other settings than kept
    elif not _settings_are_the_copies(settings, inputs):
        reasons.append("settings_not_the_copies")  # round 7 P2: the vehicle calibration too
    changed = list(inputs.get("changed") or [])
    if changed:
        reasons.append("input_changed")
    record = sr.load_site_record(survey / "site_record.yaml")
    layout = sr.load_site_layout(layout_path)
    sr.check_pair(record, layout)
    if _sha(layout_path) != inputs.get("site_layout_sha256"):
        reasons.append("site_layout_changed")  # not the layout the build copied
    head = _head(paths[0])
    if (head.get("survey") or {}).get("site_record_sha256") != record.sha256 \
            or fit.get("site_record_sha256") != record.sha256:
        reasons.append("site_record_changed")
    raw = []
    for n, path in enumerate(paths):
        raw.append({"kind": "survey" if n == 0 else "survey_sup", "path": path.name, "sha256": _sha(path)})
        ok = Path(str(path) + ".ok")
        if ok.is_file():
            raw.append({"kind": "ok", "path": ok.name, "sha256": _sha(ok)})
    scans = scan_summary([iter_rows(p) for p in paths], settings.lidar_cfg)
    if not scans.get("accepted"):
        reasons.append("no_scans")
    loo, direct = site_check.get("loo") or {}, site_check.get("direct") or {}
    check = {"points": loo.get("points"), "method": loo.get("method"),
             "position_max_m": max((c["position_max_m"] for c in (loo, direct) if "position_max_m" in c),
                                   default=None),
             "yaw_max_rad": max((c["yaw_max_rad"] for c in (loo, direct) if "yaw_max_rad" in c), default=None),
             "limits": loo.get("limits"), "map_id": site_check.get("map_id"), "fit_sha256": site_check.get("fit_sha256"),
             "problems": site_check.get("problems"), "loo": loo, "direct": direct, "start": site_check.get("start")}
    if site_check.get("problems") != [] or site_check.get("fit_sha256") != fit_sha:
        reasons.append("site_check_unbound")  # not judged on this fit: no verdict to warn with (plan 1.1)
    elif site_check.get("ok") is not True:
        reasons.append("site_check_not_ok")
    fixed_sha = sr.fixed_objects_sha256(layout)
    unbound = None if erase is None else survey_erase.erase_block_problem(erase)  # Codex C3c round 1 P1, 2 P2
    if erase is not None and unbound is None:  # C3c-2 D7: the evidence is this build's, read again now
        sp = kinds.get("slam_params")  # the build's copies select read (a supplement build, Codex round 4 P2-2)
        unbound = "erase_unbound" if build_k is None else rse.erase_evidence_problem(
            erase, survey, build_k, fit_raw, final_raw,
            copies=None if not sp else {f"inputs/{sp}", "site_layout.yaml"})
    if unbound:  # a block of the wrong form is not taken at all: not its verdict, map, layout or reasons
        given = erase.get("reasons") if isinstance(erase, dict) else None
        unknown = sorted({r for r in given if isinstance(r, str)} - survey_erase.ERASE_REASONS) \
            if isinstance(given, list) else []
        erase = {"verdict": "unbound", "map_id": None}
        if unknown:  # named for the judgement (Codex code round 2 P2): a new reason is refused by its name
            erase["unknown_reasons"] = unknown
    ran = erase is not None and not unbound
    erase = {"verdict": "not_run", "map_id": None} if erase is None else erase
    # the L4 block is bound to this build whatever its verdict (Codex plan round 3 P1-1): a pre-check by its inputs, a
    # run by its inputs and its bridge
    l4_bound = _l4_bound(l4, record_sha=_sha(paths[0]), inputs=inputs, settings=settings)
    if not _precheck_without_bridge(l4, inputs, l4_container):
        l4_bound = l4_bound and _container_bound(
            l4, l4_container, inputs, base_from_rear(tuple(float(v) for v in record.start_rear), settings.rear_offset_m))
    if not l4_bound:
        reasons.append("l4_inputs_mismatch")
    if l4.get("verdict") != "pass":
        reasons.append("l4_not_passed")
    if unbound:
        reasons.append(unbound)  # an inconsistent block: its verdict and reasons are not taken
    elif not ran:
        reasons.append("erase_not_run")  # the standalone report: no erase check, so no grid binding either
    elif erase.get("verdict") != "pass":
        reasons.append("erase_not_passed")
    if not all(_same_map(b, map_id) for b in (check, l4, *((erase,) if ran else ()))):  # a check not run has no map
        reasons.append("check_map_mismatch")
    if ran and erase.get("fixed_objects_sha256") != fixed_sha:
        reasons.append("check_layout_mismatch")  # the erase check judged against another fixed-object list
    erase_reasons = list(erase.get("reasons") or [])
    forced = (final.get("forced") or {}).get("nodes") or {}
    start = forced.get(survey_site.START, {}).get("graph_pose")
    end_ok = False
    if "end" in forced and not (final.get("drive") or {}).get("end_problems"):
        end = graph_points(forced, settings.rear_offset_m, keys=("end",))["end"]
        end_ok = survey_site.start_check(end, tuple(float(v) for v in record.start_rear))["ok"]
    supplement_possible = bool(SUPPLEMENT_BUILDS and len(paths) == 1 and Path(str(paths[0]) + ".ok").is_file()
                               and end_ok and [r for r in reasons if r != "survey_problems"] == ["erase_not_passed"] and erase_reasons == ["person_suspected"])
    return {"kind": SITE_REPORT_KIND, "judgement": JUDGEMENT, "ok": not reasons, "reasons": reasons,
            "site": record.site, "site_record_sha256": record.sha256, "map_id": map_id,
            "encoder_model": REAL_ENCODER_MODEL, "start_pose": None if start is None else [float(v) for v in start],
            "zone": [float(v) for v in record.zone], "fixed_objects_sha256": fixed_sha,
            "config_sha256": {"lidar": settings.lidar_sha256, "chassis": settings.chassis_sha256},
            "vehicle_calibration_id": settings.calibration_id, "raw": raw, "scan_source": scans,
            "site_check": check, "l4": l4, "erase": erase,
            "build_problems": build_problems,
            "fit": {"sha256": fit_sha, "ok": fit.get("ok"), "transform": fit.get("transform"),
                    "origin_rear": fit.get("origin_rear"), "first_map_id": fit.get("first_map_id"),
                    "limits": fit.get("limits")},
            "final_build_sha256": hashlib.sha256(final_raw).hexdigest(), "inputs": inputs,
            "supplement_possible": supplement_possible, "supplement_end_ok": bool(end_ok)}


def l4_check(*, record: Path, site_record: Path, bundle: Path, layer: Path, settings: Settings, socket_path=None,
             wait_s: float = 120.0, image: str | None = None, slam_params: Path | None = None,
             bridge_token: str | None = None, code_before: str | None = None) -> dict:
    """Plan 2.7-4: the offline L4 start check of one survey record on the final bundle. Without ``socket_path`` only
    the pre-check (before any bridge): its verdict block, or None to go on. With it, the pre-check again and then the
    run against the real-mode bridge listening there (``forklift_ros.real_slam_bridge`` on ``bundle`` with this
    build's ``laser_xyz_yaw`` and ``slam_params``). The block names the map it read and the bridge's inputs."""
    code_start = code_sha256()
    with tempfile.TemporaryDirectory(prefix="l4_") as snap:
        copy = Path(snap) / Path(record).name
        shutil.copyfile(record, copy)  # one read: the hash below is of the bytes replayed (Codex C3a round 4 P1)
        out = _l4_check(record=copy, site_record=site_record, bundle=bundle, layer=layer, settings=settings,
                        socket_path=socket_path, wait_s=wait_s, image=image, slam_params=slam_params)
    if out is not None:
        out["bridge_token"] = bridge_token  # the label of the bridge container the runner started
        # round 16 P1: the bytecode cache this client read (the runner gives it an empty folder of its own; the bridge's
        # is in its fresh container's /tmp), so no old .pyc of a same-size, same-second source stands in for it
        out["client_pycache_prefix"] = sys.pycache_prefix
        # round 14 P1: the code hash the runner took before starting the bridge, this check's at its start and at its
        # end must agree, so the bridge (loaded first) and the client ran one version; otherwise none is recorded
        if socket_path is not None:
            seen = {code_before, code_start, out.get("code_sha256"), code_sha256()}  # round 15: the middle one too
            out["code_sha256"] = code_start if len(seen) == 1 else None
    return out


def _l4_check(*, record: Path, site_record: Path, bundle: Path, layer: Path, settings: Settings, socket_path,
              wait_s: float, image: str | None, slam_params: Path | None) -> dict:
    import socket
    import time

    from forklift_core.live import survey_l4
    from forklift_core.live.real_run import real_layer_cfg
    from forklift_core.live.site_record import load_site_record

    manifest = json.loads((Path(bundle) / "manifest.json").read_text())
    rec = load_site_record(site_record)
    from forklift_core.sensors.lidar_cfg import policy_head

    layer_raw = yaml.safe_load(Path(layer).read_text())
    # bundle 5b: the operating run's no-return policy, by the one rule (the L4 judges what the operating layer takes)
    lidar_cfg = l4_lidar_config(settings, layer_raw)
    lcfg = real_layer_cfg(layer_raw, lidar_cfg)
    extra = {"map_id": manifest.get("map_id"), "bundle": str(Path(bundle).resolve()), "record_sha256": _sha(record),
             "socket": None if socket_path is None else str(Path(socket_path).resolve()),
             "lidar_sha256": settings.lidar_sha256, "chassis_sha256": settings.chassis_sha256,
             "calibration_id": settings.calibration_id, "code_sha256": code_sha256(),
             "layer_sha256": _sha(layer), "slam_params_sha256": None if slam_params is None else _sha(slam_params),
             "image": image, "laser_xyz_yaw": [float(v) for v in settings.laser_xyz_yaw],
             "start_rear": [float(v) for v in rec.start_rear], "no_return": policy_head(lidar_cfg)}
    inputs = survey_l4.l4_inputs(record, vehicle=settings.vehicle, params=settings.params,
                                 lidar_cfg=lidar_cfg, layer_cfg=lcfg)
    pre = survey_l4.precheck(inputs)
    if pre is not None:
        return {**pre, **extra}
    if socket_path is None:
        return None
    deadline = time.monotonic() + float(wait_s)
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        while True:
            try:
                sock.connect(str(socket_path))
                break
            except (FileNotFoundError, ConnectionRefusedError):
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.5)
        out = survey_l4.run(inputs, sock, map_id=manifest.get("map_id"), start_rear=rec.start_rear,
                            rear_offset_m=settings.rear_offset_m, base_from_laser=settings.laser_xyz_yaw)
    finally:
        sock.close()
    return {**out, **extra}


SLAM_PARAMS = ROOT / "ros2" / "src" / "forklift_bringup" / "config" / "slam_toolbox_real_survey.yaml"
LAYER = ROOT / "config" / "real" / "obstacle_layer_real.yaml"
RUNNER = ROOT / "deploy" / "survey" / "real_survey_build.sh"


def reserve_build(folder: Path) -> tuple[int, Path]:
    """Plan 2.7-1: the next build number k of the survey folder, taken by making ``b<k>/`` (a k someone else made
    meanwhile is skipped)."""
    k = 1
    while True:
        path = Path(folder) / f"b{k}"
        try:
            path.mkdir()
            return k, path
        except FileExistsError:
            k += 1


def copy_inputs(build: Path, *, vehicle: Path, lidar: Path, layer: Path, slam_params: Path,
                site_layout: Path) -> dict:
    """Plan 2.7-2: the settings copied once under ``build/inputs/`` at their repository-relative paths (bytes as they
    are, so the hashes are the operating files'), with the chassis parameters the vehicle settings name and the URDF
    beside them (``vehicle.yaml``'s relative path then still points at the copy); the site layout as
    ``build/site_layout.yaml``. Every step reads the copies. ValueError for a settings file outside the repository."""
    inputs = Path(build) / "inputs"
    vpath = Path(vehicle).resolve()
    vbytes = vpath.read_bytes()  # read once: these bytes are checked and copied (Codex C3a round 5 P2)
    ref = yaml.safe_load(vbytes.decode("utf-8"))["chassis_model"]
    if not isinstance(ref, str) or Path(ref).is_absolute():  # round 4 P2: the copy would still read the original
        raise ValueError(f"input_chassis_absolute: {ref}")
    chassis = (vpath.parent / ref).resolve()
    out = {}
    for key, src in (("vehicle", vpath), ("chassis", chassis), ("urdf", chassis.parent / "forklift.urdf"),
                     ("lidar", Path(lidar).resolve()), ("layer", Path(layer).resolve()),
                     ("slam_params", Path(slam_params).resolve())):
        if not src.is_relative_to(ROOT):
            raise ValueError(f"input_outside_repo: {key} {src}")
        dest = inputs / src.relative_to(ROOT)
        dest.parent.mkdir(parents=True, exist_ok=True)
        if key == "vehicle":
            dest.write_bytes(vbytes)
        else:
            shutil.copyfile(src, dest)
        out[key] = dest
    if (out["vehicle"].parent / ref).resolve() != out["chassis"].resolve():
        raise ValueError(f"input_chassis_outside_copy: {ref}")
    rels = {key: dest.relative_to(inputs).as_posix() for key, dest in out.items()}
    out["site_layout"] = Path(build) / "site_layout.yaml"
    shutil.copyfile(site_layout, out["site_layout"])
    layout = {"source": str(Path(site_layout).resolve()), "sha256": _sha(out["site_layout"])}
    tmp = _write_new(Path(build) / INPUTS_MANIFEST, json.dumps(
        {"kinds": rels, "files": {rel: _sha(inputs / rel) for rel in rels.values()}, "site_layout": layout},
        indent=1))
    os.replace(tmp, Path(build) / INPUTS_MANIFEST)
    return out


def build_all(folder: Path, **kw) -> tuple[int, dict]:
    """``_build_all`` with the judgement on every line (warn-not-refuse plan 2.3): a line without a report is
    ``registrable: false`` with the reason it stopped."""
    try:
        rc, line = _build_all(folder, **kw)
    except (OSError, ValueError, AttributeError, TypeError, KeyError) as exc:  # Codex code rounds 1-3 P2: a step
        # file the steps left unreadable or of the wrong shape inside still gets a line
        return 3, {**NO_JUDGEMENT, "ok": False, "reason": f"environment: {type(exc).__name__}: {exc}", "report": None,
                   "build": None}
    return rc, {**NO_JUDGEMENT, **line}


def _build_all(folder: Path, *, site_layout: Path, vehicle: Path, lidar: Path, layer: Path = LAYER,
               slam_params: Path = SLAM_PARAMS, runner: Path = RUNNER, env: dict | None = None,
               manual: Path | None = None, no_auto_erase: bool = False, erase=None) -> tuple[int, dict]:
    """Plan 2.7-2 ``all``: reserve ``b<k>/``, copy the inputs, run the mapping steps on the copies (``runner``: the
    first mapping, the fit, the final mapping into ``<name>b<k>/`` beside the folder, its site check and the L4 start
    check), then write ``site_survey_b<k>.json`` from what they left. The survey's records, their ``.ok`` and the site
    record are copied once to ``b<k>/survey/`` at the start and every step reads that copy (plan 2.7-2); the report
    compares the folder with what the build read. ``(exit, line)`` (plan 2.7-3): ``report_exit``, or 2 the survey or
    its inputs refused and 3 the environment before a report.

    C3c-2a: ``manual`` (a ``survey_mask_edit/1``) is read once and checked before ``b<k>/`` is reserved (a rectangle
    meeting the zone: ``mask_inside_zone``), its bytes copied to ``b<k>/mask_edit.json`` for the runner's mask step;
    ``no_auto_erase`` leaves the auto entries out. A folder with its supplement record (plan 2.9) also gets
    ``b<k>/survey_main/``, the main record's copy for the main-only passes. After
    the runner the erase check (``erase``: ``real_survey_erase.erase_check`` with the build's paths) runs on the final
    bundle and its block, written to ``b<k>/erase.json``, goes in the report; a mask touching the zone (runner 4) is
    exit 2 with ``b<k>/mask_refusal.json``; inputs the erase check finds changed are exit 3. The folder is synced after
    each file is linked (``report_not_durable``: exit 3)."""
    import subprocess

    folder = Path(folder).resolve()
    if not (folder / "survey.jsonl").is_file() or not (folder / "site_record.yaml").is_file():
        return 2, {"ok": False, "reason": f"input_refused: not a survey folder {folder}", "report": None,
                   "build": None}
    from forklift_core.live.survey_record import finish_cut

    try:
        finish_cut(folder)  # a record cut short is ended where it stopped (the report says record_cut)
    except ValueError as exc:
        return 2, {"ok": False, "reason": f"input_refused: {exc}", "report": None, "build": None}
    edit_raw = None
    if manual is not None:
        from forklift_core.live import site_record as sr

        try:
            edit_raw = Path(manual).read_bytes()
            zone = sr.load_site_record(folder / "site_record.yaml").zone
        except (OSError, ValueError) as exc:
            return 2, {"ok": False, "reason": f"input_refused: {type(exc).__name__}: {exc}", "report": None,
                       "build": None}
        _edit, why = rse.read_mask_edit(edit_raw, zone=zone, k=1 << 30)  # the build is checked again once reserved
        if why:
            return 2, {"ok": False, "reason": why, "report": None, "build": None}
    try:
        k, build = reserve_build(folder)
    except OSError as exc:  # Codex C3a round 5 P2: the folder reads but takes no b<k>/
        return 3, {"ok": False, "reason": f"environment: cannot reserve a build: {type(exc).__name__}: {exc}",
                   "report": None, "build": None}
    line = {"ok": False, "reason": None, "report": None, "build": str(build)}
    try:
        copies = copy_inputs(build, vehicle=vehicle, lidar=lidar, layer=layer, slam_params=slam_params,
                             site_layout=site_layout)
        settings = load_settings(copies["vehicle"], copies["lidar"])
        from forklift_core.live import site_record as sr

        snap = build / "survey"
        staged = stage_records(survey_paths(folder), snap)
        shutil.copyfile(folder / "site_record.yaml", snap / "site_record.yaml")
        record = sr.load_site_record(snap / "site_record.yaml")
        sr.check_pair(record, sr.load_site_layout(copies["site_layout"]))
    except (OSError, ValueError, KeyError) as exc:
        line["reason"] = f"input_refused: {type(exc).__name__}: {exc}"
        return 2, line
    if len(staged) > 1:
        # the main-only passes (first, fit, main) read the main record's copy, made from this snapshot, never the
        # folder again (plan 2.9, Codex C3c-2b sketch round 2 P2-1); a record refused is an input refusal, not the
        # environment (Codex C3c-2b-2 code round 1 P2-4)
        bad, _records = check_records(staged, settings)
        if bad:
            line["reason"] = f"input_refused: {json.dumps([list(b) for b in bad])}"
            return 2, line
        try:
            (build / "survey_main").mkdir()
            for n in ("survey.jsonl", "survey.jsonl.ok", "site_record.yaml"):
                shutil.copyfile(snap / n, build / "survey_main" / n)
        except OSError as exc:
            line["reason"] = f"environment: cannot copy the main record: {type(exc).__name__}: {exc}"
            return 3, line
    if edit_raw is not None:
        _edit, why = rse.read_mask_edit(edit_raw, zone=record.zone, k=k)
        if why:
            line["reason"] = why
            return 2, line
        try:
            _publish(build / "mask_edit.json", edit_raw)
        except NotDurable as exc:
            line["reason"] = f"environment: report_not_durable: {exc}"
            return 3, line
    final_bundle = folder.parent / f"{folder.name}b{k}"
    run_env = {**os.environ, **(env or {}), "VEHICLE": str(copies["vehicle"]), "LIDAR": str(copies["lidar"]),
               "LAYER": str(copies["layer"]), "PARAMS": str(copies["slam_params"]),
               "LAYOUT": str(copies["site_layout"]),
               "NO_AUTO_ERASE": "1" if no_auto_erase else ""}
    rc = subprocess.run(["bash", str(runner), str(build), str(snap), str(final_bundle)], env=run_env, stdout=sys.stderr,
                        check=False).returncode
    if rc == 4:  # plan 2.3-3: the mask (its dilation) touches the zone -- refused, the cells named
        line.update(reason="mask_inside_zone", refusal=str(build / "mask_refusal.json"))
        return 2, line
    if rc in (2, 3):
        line["reason"] = (build / "runner_reason").read_text().strip() if (build / "runner_reason").exists() \
            else ("refused" if rc == 2 else "environment")
        return rc, line
    if rc == 1 and (build / "runner_reason").exists():
        # a verdict with its reason (select: supplement_end_not_at_start -- survey again), before the parts check
        # (Codex C3c-2b sketch round 3 item 3)
        line["reason"] = (build / "runner_reason").read_text().strip()
        return 1, line
    parts = {n: build / f for n, f in (("final", "final/build_report.json"), ("fit", "fit.json"),
                                        ("site_check", "site_check.json"), ("l4", "l4.json"))}
    missing = [n for n, p in parts.items() if not p.exists()]
    if missing:
        line["reason"] = f"build_incomplete: {','.join(missing)}"
        return 1, line
    image = (build / "image_id").read_text().strip() if (build / "image_id").exists() else None
    container = l4_container_record(build)
    final_raw, fit_raw = parts["final"].read_bytes(), parts["fit"].read_bytes()
    json_object(fit_raw, "fit")
    site_check = json_object(parts["site_check"].read_text(), "site_check")
    l4 = json_object(parts["l4"].read_text(), "l4")
    block = None
    if json_object(final_raw, "final").get("bundle_written") is True:  # plan 2.3-4 on the final bundle (C3c-2 D6)
        check = erase if erase is not None else rse.erase_check
        try:
            block = check(build, final_bundle=final_bundle, settings=settings, slam_params=copies["slam_params"],
                          layout_path=copies["site_layout"], make_inputs=make_inputs)
        except rse.Refused as exc:
            line["reason"] = f"{exc.reason}: {exc}"
            return 3, line
        if block is not None:
            try:
                _publish(build / "erase.json", json.dumps(block, indent=1).encode())
            except NotDurable as exc:
                line["reason"] = f"environment: report_not_durable: {exc}"
                return 3, line
    report = site_survey_report(
        survey=folder, final_raw=final_raw, fit_raw=fit_raw, site_check=site_check, l4=l4,
        erase=block, inputs=input_block(build / "inputs", image), settings=settings,
        layout_path=copies["site_layout"], l4_container=container, build_k=k)
    out = folder / f"site_survey_b{k}.json"
    try:
        _publish(out, json.dumps(report, indent=1).encode())  # b<k> is this build's alone: nobody else writes it
    except NotDurable as exc:
        line.update(reason=f"environment: report_not_durable: {exc}", report=str(out))
        return 3, line
    line.update(ok=report["ok"], reason=None if report["ok"] else ",".join(report["reasons"]), report=str(out),
                **judgement_line(report))
    return report_exit(report), line


def mask_build(build: Path, *, settings: Settings, slam_params: Path, no_auto: bool) -> tuple[int, dict]:
    """C3c-2 D3: ``b<k>/mask.json`` from the first pass and the fit (``auto``: the 0.25 s samples of every scan, plan
    2.3-1) and ``b<k>/mask_edit.json`` when the build has one (hand rectangles on earlier builds' final maps), each
    file read once and bound to the hashes it was made with. A chain's dilated cells touching the zone write
    ``b<k>/mask_refusal.json`` instead: exit 4. ``(exit, line)``: 0 written, 2 an input refused, 3 not durable."""
    build = Path(build).resolve()
    survey, k = build.parent, int(build.name[1:])
    try:
        for name in ("mask.json", "mask_refusal.json"):
            if (build / name).exists():
                raise rse.Refused("mask_exists", str(build / name))
        params = rse.karto_params(slam_params)
        res = params["resolution"]
        first = rse.read_pass(build / "first")
        rep = first.report
        if not (rep.get("ok") is True and rep.get("bundle_written") is True
                and rep.get("frame") == "odometry_from_site_start_unfitted"):
            raise rse.Refused("first_build_not_ok", str(build / "first"))
        fbundle = rse.read_bundle(build / "first" / "bundle", rep.get("map_id"))
        fit_raw = (build / "fit.json").read_bytes()
        fit = json.loads(fit_raw)
        site = _site_record_of(build / "survey" / "site_record.yaml")  # one read: its start and its zone
        if not (usable_fit(fit, site.start_rear) and fit.get("site_record_sha256") == site.sha256
                and fit.get("report_sha256") == first.report_sha256 and fit.get("first_map_id") == fbundle.map_id):
            raise rse.Refused("fit_not_this_first_build", str(build / "fit.json"))
        F = tuple(float(v) for v in fit["transform"])
        zone = tuple(float(v) for v in site.zone)
        # the auto entries replay the first pass's records (the main record alone); a hand rectangle's source is
        # checked against the build's whole survey snapshot, both records with a supplement (Codex C3c-2b sketch
        # round 2 P2-3)
        replay = {r["name"]: r["sha256"] for r in rep.get("records") or []}
        bad, snapshot = check_records(survey_paths(build / "survey"), settings)
        if bad:
            raise rse.Refused("records_changed", json.dumps([list(p) for p in bad]))
        current = {r["name"]: r["sha256"] for r in snapshot}
        entries, chains = [], {}
        if not no_auto:
            grid = fbundle.karto_grid(res)
            raws = {}
            for name, digest in replay.items():
                raws[name] = (build / "survey" / name).read_bytes()
                if hashlib.sha256(raws[name]).hexdigest() != digest:
                    raise rse.Refused("records_changed", name)
            lim = first.drive.get("laser") or {}
            laser = survey_erase.laser_model(lim["range_min_m"], lim["range_max_m"], params["max_laser_range"])
            chain = rse.Chain.of("first", first.rows, first.nodes, origin=(0.0, 0.0, 0.0), P=F)
            lx, ly, _z, lyaw = (float(v) for v in settings.laser_xyz_yaw)
            with rse.record_snapshot(raws) as paths:  # the bytes hashed (Codex C3c-2 code round 1 P2-2)
                scans = rse.laser_scans(rse.sample_scans(make_inputs(paths, settings)), chain, (lx, ly, lyaw))
            counts = survey_erase.recount(grid, scans, laser)
            entries += rse.auto_entries(fbundle.values, grid, counts, F, zone=zone, res=res, map_id=fbundle.map_id)
        edit_raw = (build / "mask_edit.json").read_bytes() if (build / "mask_edit.json").exists() else None
        if edit_raw is not None:
            edit, why = rse.read_mask_edit(edit_raw, zone=zone, k=k)
            if why:
                raise rse.Refused(why.split(":")[0], why)
            map_ids = {}
            for j in sorted({r["build"] for r in edit["rects"]}):
                src = survey / f"b{j}"
                data = rse.read_pass(src / "final", reason="mask_source_mismatch")
                jr, fit_j = data.report, src / "fit.json"
                origin = (jr.get("fit") or {}).get("origin_rear")
                if not (jr.get("bundle_written") is True and jr.get("frame") == "site_fitted" and origin is not None
                        and isinstance(jr.get("map_id"), str)):
                    raise rse.Refused("mask_source_mismatch", f"b{j} has no site-fitted final bundle")
                # the map the rectangle was drawn on is still there (Codex C3c-2 code round 1 P3)
                rse.read_bundle(survey.parent / f"{survey.name}b{j}", jr["map_id"], reason="mask_source_mismatch")
                files = rse.chain_files(survey, f"b{j}/final", data, fit=fit_j)
                if files[f"b{j}/fit.json"] != jr["fit"].get("sha256"):
                    raise rse.Refused("mask_source_mismatch", f"b{j}/fit.json is not its final's fit")
                # Codex C3c round 5: per record -- every record b<j> mapped is this build's, by name and hash
                theirs = jr.get("records") or []
                if not theirs or any(current.get(r.get("name")) != r.get("sha256") for r in theirs):
                    raise rse.Refused("mask_source_mismatch", f"b{j} mapped other records")
                map_ids[j] = jr["map_id"]
                chains[f"b{j}"] = {"folder": f"b{j}/final", "origin": [float(v) for v in origin],
                                   "P": [0.0, 0.0, 0.0], "map_id": jr["map_id"], "files": files}
            entries += rse.manual_entries(edit, res, map_ids)
        if any(e["chain"] == "first" for e in entries):
            chains["first"] = {"folder": f"b{k}/first", "origin": [0.0, 0.0, 0.0], "P": list(F),
                               "map_id": fbundle.map_id, "files": rse.chain_files(survey, f"b{k}/first", first)}
        header = {"no_auto_erase": bool(no_auto), "first_report_sha256": first.report_sha256,
                  "fit_sha256": hashlib.sha256(fit_raw).hexdigest(), "first_map_id": fbundle.map_id,
                  "slam_params_sha256": params["sha256"], "max_laser_range": params["max_laser_range"],
                  "mask_edit_sha256": None if edit_raw is None else hashlib.sha256(edit_raw).hexdigest()}
        mask, refusal = rse.assemble(k, entries, zone=zone, res=res, chains=chains, header=header)
    except rse.Refused as exc:
        return 2, {"ok": False, "reason": exc.reason, "error": str(exc)}
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        return 2, {"ok": False, "reason": "mask_inputs_unreadable", "error": f"{type(exc).__name__}: {exc}"}
    out = build / ("mask.json" if refusal is None else "mask_refusal.json")
    raw = json.dumps(mask if refusal is None else refusal, indent=1).encode()
    tmp = _write_new(out, raw.decode())
    try:
        os.link(tmp, out)
    except FileExistsError:
        return 2, {"ok": False, "reason": "mask_exists", "error": str(out)}
    finally:
        tmp.unlink(missing_ok=True)
    try:
        _sync(build, published=True)
    except NotDurable as exc:
        return 3, {"ok": False, "reason": "environment: report_not_durable", "error": str(exc)}
    if refusal is not None:
        return 4, {"ok": False, "reason": "mask_inside_zone", "refusal": str(out),
                   "touching": len(refusal["touching"])}
    return 0, {"ok": True, "mask": str(out), "empty": mask["empty"], "entries": len(mask["entries"]),
               "chains": sorted(mask["chains"]), "sha256": hashlib.sha256(raw).hexdigest()}


SELECT_KIND = rse.SELECT_KIND
SELECT_RADIUS_M = 3.0  # plan 2.3-6: a supplement scan within 3 m of a suspect's centre is sent whatever the gate says


def supplement_keys(cands, end_graph, end_odom, centres, radius_m: float = SELECT_RADIUS_M) -> list:
    """``[record, stamp_ns]`` of the supplement candidates (record > 0) whose site pose for the choice --
    ``G_end o O_end^-1 o base`` (the main end node's graph pose, its sent odometry, the candidate's sent odometry:
    Codex C3c rounds, agreement 1) -- lies within ``radius_m`` of a suspect's centre. The sends keep their own
    odometry (plan 2.3-6); this pose only chooses."""
    T = survey_site.compose(tuple(end_graph), survey_site.invert(tuple(end_odom)))
    out = []
    for c in cands:
        if c.n < 1:
            continue
        x, y, _ = survey_site.compose(T, tuple(c.base))
        if any(np.hypot(x - cx, y - cy) <= radius_m for cx, cy in centres):
            out.append([int(c.n), int(c.stamp_ns)])
    return out


def main_end_problem(drive: dict, rows: list, nodes: dict, settings: Settings,
                     start_rear) -> tuple[str | None, dict | None]:
    """The main pass's end node, the node a supplement is placed on (plan 2.3-6, Codex C3c-2b sketch rounds 2-3
    P2-2), judged on the pass files its report bound (``rse.read_pass``: Codex C3c-2b-1 code round 1 P2-3): the
    drive's one forced ``end`` of record 0, processed, no end problem; the main record's last processed row is that
    scan with the ``end`` role; one read-back node at its stamp; and that node's graph pose (rear axle) on the site
    record's start at the operating start tolerance (``survey_site.start_check``, the report's ``supplement_end_ok``).
    ``(None, end)`` or ``("supplement_end_not_at_start", end or None)``."""
    why = "supplement_end_not_at_start"
    ends = [f for f in drive.get("forced") or [] if f.get("role") == "end" and f.get("record") == 0]
    if drive.get("end_problems") or len(ends) != 1 or ends[0].get("status") != "processed":
        return why, None
    last = [r for r in rows if r.get("record") == 0 and r.get("status") == "processed"]
    if not last or "end" not in (last[-1].get("roles") or []) or last[-1].get("scan_id") != ends[0].get("scan_id") \
            or last[-1].get("stamp_s") != ends[0].get("stamp_s"):
        return why, None
    forced = _forced_nodes(nodes, rows)["nodes"]
    end = forced.get("end")
    if end is None or end.get("scan_id") != ends[0]["scan_id"]:
        return why, None
    rear = graph_points(forced, settings.rear_offset_m, keys=("end",))["end"]
    check = survey_site.start_check(rear, tuple(float(v) for v in start_rear))
    view = {k: end[k] for k in ("scan_id", "stamp_s", "graph_pose", "odom")}
    view["check"] = check
    return (None if check["ok"] else why), view


def select_build(build: Path, *, settings: Settings, slam_params: Path, layout_path: Path) -> tuple[int, dict]:
    """``select BUILD`` (plan 2.3-6, Codex C3c-2b sketch round 1 D1-4): after the main pass (the main record alone,
    fitted and masked), the suspects of its own map (``survey_erase.suspects`` on its own grid, not exempt) and the
    supplement scans within 3 m of one (``supplement_keys``) into ``BUILD/select.json``, with what they were read
    from: the main pass's report hash, map and bundle files, the fit and the two records. The control and final passes
    send those keys (``drive --send-all``). Exit 0 with the file's hash; 1 ``supplement_end_not_at_start`` (survey
    again: nothing to place the supplement on); 2 an input refusal (nothing written); 3 the file not written durably."""
    from forklift_core.live import site_record as sr

    build = Path(build).resolve()
    out = build / "select.json"
    read: dict = {}  # path from the build folder -> sha256 of the bytes this step read (select.json's inputs)

    def take(path: Path) -> bytes:
        p = Path(path).resolve()  # a relative path is the same file (Codex C3c-2b-1 code round 2 P2-1)
        if build not in p.parents:
            raise rse.Refused("select_input_outside_build", f"{path}: select reads the build's own copies")
        raw = p.read_bytes()
        read[str(p.relative_to(build))] = hashlib.sha256(raw).hexdigest()
        return raw

    try:
        if out.exists():
            raise rse.Refused("select_exists", str(out))
        paths = survey_paths(build / "survey")
        if len(paths) != 2:
            raise rse.Refused("select_no_supplement", str(build / "survey"))
        bad, records = check_records(paths, settings)
        if bad:
            raise rse.Refused("records_changed", json.dumps([list(p) for p in bad]))
        fit_raw = take(build / "fit.json")
        fit = json.loads(fit_raw)
        fit_sha = hashlib.sha256(fit_raw).hexdigest()
        record = sr.load_site_record(build / "survey" / "site_record.yaml",
                                     data=take(build / "survey" / "site_record.yaml"))
        if not (usable_fit(fit, record.start_rear) and fit.get("site_record_sha256") == record.sha256
                and fit_records_ok(fit.get("records"), records) and fit.get("settings") == settings_view(settings)):
            raise rse.Refused("fit_not_this_survey", str(build / "fit.json"))
        mask_sha = hashlib.sha256(take(build / "mask.json")).hexdigest()
        main = rse.read_pass(build / "main")
        rep = main.report
        # the main map's suspects bound what the supplement may clear: its pass is this build's main record on this
        # fit with this build's mask (Codex C3c-2b-1 code round 1 P2-1)
        if not (rep.get("ok") is True and rep.get("bundle_written") is True and rep.get("frame") == "site_fitted"
                and (rep.get("fit") or {}).get("sha256") == fit_sha and rep.get("records") == records[:1]
                and rep.get("settings") == settings_view(settings) and rep.get("mask_sha256") == mask_sha
                and (main.drive.get("mask") or {}).get("sha256") == mask_sha
                and (main.drive.get("fit") or {}).get("sha256") == fit_sha and main.drive.get("records") == records[:1]):
            raise rse.Refused("main_build_not_ok", str(build / "main"))
        why, end = main_end_problem(main.drive, main.rows, main.nodes, settings, record.start_rear)
        if why is not None:
            return 1, {"ok": False, "reason": why, "end": end}
        bnd = rse.read_bundle(build / "main" / "bundle", rep.get("map_id"))
        res = rse.karto_params(slam_params, take(slam_params))["resolution"]
        zone = tuple(float(v) for v in record.zone)
        objects = list(sr.load_site_layout(layout_path, data=take(layout_path)).fixed_objects)
        grid = bnd.karto_grid(res)
        lat = survey_erase.Lattice.around(grid, zone)
        found = survey_erase.suspects(survey_erase.on_lattice(bnd.values, grid, lat),
                                      survey_erase.zone_cells(lat, zone), lat, objects)
        suspects = [f for f in found if f["exempt"] is None]
        # the candidates from the bytes check_records hashed, never the folder again (Codex C3c-2b-1 code round 1
        # P2-2: a record swapped between the hash and the replay would choose keys from other scans)
        raws = {}
        for r, path in zip(records, paths, strict=True):
            raws[r["name"]] = Path(path).read_bytes()
            if hashlib.sha256(raws[r["name"]]).hexdigest() != r["sha256"]:
                raise rse.Refused("records_changed", r["name"])
        with rse.record_snapshot(raws) as snap:
            inputs = make_inputs(snap, settings, origin_rear=fit["origin_rear"])
            keys = supplement_keys(inputs.candidates(), end["graph_pose"], end["odom"],
                                   [f["centre"] for f in suspects])
    except rse.Refused as exc:
        return 2, {"ok": False, "reason": exc.reason, "detail": str(exc)}
    except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError) as exc:
        return 2, {"ok": False, "reason": "select_unreadable", "detail": f"{type(exc).__name__}: {exc}"}
    data = {"kind": SELECT_KIND, "build": int(build.name[1:]), "records": records, "fit_sha256": fit_sha,
            "mask_sha256": mask_sha,
            "main": {"report_sha256": main.report_sha256, "map_id": bnd.map_id, "bundle": bnd.files,
                     "pass_files": main.files},
            "inputs": dict(sorted(read.items())), "end": end, "radius_m": SELECT_RADIUS_M, "suspects": suspects,
            "keys": keys}
    raw = json.dumps(data, indent=1).encode()
    try:
        _publish(out, raw)
    except FileExistsError as exc:  # another select published first (Codex C3c-2b-1 code round 1 P2-5)
        return 2, {"ok": False, "reason": "select_exists", "detail": str(exc)}
    except OSError as exc:  # NotDurable included: not a verdict on the drive
        return 3, {"ok": False, "reason": "select_not_written", "detail": f"{type(exc).__name__}: {exc}"}
    return 0, {"ok": True, "select": str(out), "suspects": len(suspects), "keys": len(keys),
               "sha256": hashlib.sha256(raw).hexdigest()}


NO_MAP = ("final_build_not_ok", "no_scans")


def _input_unreadable(exc: Exception) -> int:
    """The ``report`` command's line for a step file or settings file it cannot read: a refusal with its fix, exit 2."""
    from forklift_core.live import real_site as rs

    line = {**NO_JUDGEMENT, "refusals": [{"what": "input_unreadable", "fix": "rebuild"}], "fix": "rebuild",
            "hint": rs.FIX_HINT["rebuild"]}
    print(json.dumps({**line, "ok": False, "reason": f"input_unreadable: {type(exc).__name__}: {exc}",
                      "report": None}))
    return 2


def report_exit(report: dict) -> int:
    """Warn-not-refuse plan 2.3: 0 every check passed; 1 no map (``registrable`` false), or warnings only
    (``registrable`` true); 2 a refusal other than no map (an input changed, a check not bound to this build or not
    run: the line's ``fix``); 5 warnings only and a supplement drive possible."""
    if report.get("ok"):
        return 0
    whats = [r["what"] for r in report.get("refusals") or []]
    if any(w in NO_MAP for w in whats):
        return 1  # the checks after a missing map refuse as a consequence: the map is what to fix
    if whats:
        return 2
    return 5 if report.get("supplement_possible") and report.get("registrable") else 1


def _publish(dest: Path, raw: bytes) -> None:
    """``raw`` as ``dest``, whole or not at all and never over a file there (written, synced, linked), then its folder
    synced (``NotDurable``: it may not survive a power cut)."""
    tmp = _write_new(dest, raw.decode())
    try:
        os.link(tmp, dest)
    finally:
        tmp.unlink(missing_ok=True)
    _sync(dest.parent, published=True)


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


def _problem_names(drive: dict, missing: list) -> list:
    """The names of what went wrong in a pass's drive, each once (the end's stay out: they matter to a supplement)."""
    names = [str(p[1]) for p in drive.get("problems") or []]
    names += ["unexpected_status"] if drive.get("unexpected_status") else []
    return list(dict.fromkeys(names + [f"{k}_not_in_the_graph" for k in missing]))


def bundle(*, survey: Path, drive_dir: Path, bridge_dir: Path, container_exit: Path, readback: Path, slam_params: Path,
           image: str | None, settings: Settings, out: Path, report_out: Path | None = None) -> dict:
    """The report; the bundle in ``out`` only when the run finished clean and its graph is whole (``finalize``, and
    the nodes are the processed scans), the survey's records and the settings are those the drive sent with, and
    ``out`` does not exist yet (written beside it and renamed: it appears whole or not at all). The report is ok when,
    besides, the start's node is in the graph and a supplement could be placed;
    ``problems`` names what went wrong in the drive, for the site report to warn with; the manifest carries that verdict too, so a
    bundle always says what it is. ``report_out``: the report, written whole before the bundle is published and then
    linked there without replacing anything (``report_written`` false when a file took the name meanwhile) -- a
    failure before the publication leaves neither.

    The pass's own files are read once and bound where they were made (C3c-2 Codex rounds 3-4): the rows to the
    digest the drive took as it wrote them, the nodes to the read-back container's listing -- otherwise
    ``pass_files_changed``, no bundle -- and their hashes go in the report and the manifest (``pass_files``, keyed by
    the path from the pass folder) for the erase check to read back. The graph files are hashed again as copied into
    the bundle and published only when they are the files the read-back loaded (``graph_not_the_readbacks``). Each
    bundle file and its folder are synced before the rename, the parent after it, the report's folder after the link;
    a sync failing after either is ``NotDurable``."""
    out, drive_dir = Path(out), Path(drive_dir)
    report: dict = {"survey": str(survey), "frame": "odometry_from_site_start_unfitted", "fit": None,
                    "out_exists": out.exists()}
    finalize, grid = _finalize(drive_dir, Path(bridge_dir), Path(container_exit), Path(readback))
    report["finalize"] = finalize
    base = drive_dir.parent
    key = {name: os.path.relpath(path, base) for name, path in (
        ("sends", drive_dir / "sends.jsonl"), ("drive", drive_dir / "drive.json"),
        ("nodes", Path(readback) / "dump" / "nodes.csv"))}
    raw = {name: _read_bytes(base / rel) for name, rel in key.items()}
    drive_rep = json.loads(raw["drive"]) if raw["drive"] is not None else {"ok": False}
    report["drive"] = {k: drive_rep.get(k)
                       for k in ("ok", "complete", "sent", "replies", "failed", "problems", "end_problems")}
    problems, records = check_records(survey_paths(survey), settings)
    report["records_changed"] = bool(problems or records != drive_rep.get("records"))
    report["settings_changed"] = settings_view(settings) != drive_rep.get("settings")
    report["records"], report["settings"] = records, settings_view(settings)
    if drive_rep.get("fit") is not None:  # a second mapping: the odometry placed on the fitted start
        report["fit"], report["frame"] = drive_rep["fit"], "site_fitted"
    report["pass_files"] = {key[name]: _sha_bytes(raw[name]) for name in ("sends", "drive", "nodes")}
    report["pass_files_changed"] = [key[name] for name, made in (
        ("sends", drive_rep.get("sends_sha256")),
        ("nodes", _listing(Path(readback) / "dump_sha256.txt").get("nodes.csv")))
        if raw[name] is None or made is None or _sha_bytes(raw[name]) != made]
    report["mask_sha256"] = (drive_rep.get("mask") or {}).get("sha256")
    report["graph_not_the_readbacks"] = []
    changed = set(report["pass_files_changed"])  # a changed file is not parsed (Codex C3c-2 code round 1 P3)
    rows = [json.loads(x) for x in raw["sends"].decode().splitlines()] \
        if raw["sends"] is not None and key["sends"] not in changed else []
    nodes = _nodes_from(raw["nodes"]) if raw["nodes"] is not None and key["nodes"] not in changed else None
    report["nodes"] = ssb.nodes_check(nodes, rows) if nodes is not None else {"ok": False, "reason": "no nodes.csv"}
    report["this_pass"] = _graph_is_this_pass(nodes, rows, Path(bridge_dir), Path(readback), drive_rep.get("pass_id")) \
        if nodes is not None else {"ok": False}
    optional = len(drive_rep.get("records") or []) <= 1
    report["forced"] = _forced_nodes(nodes, rows, main_end_optional=optional) if nodes is not None \
        else {"ok": False, "nodes": {}, "missing": []}
    publish = (finalize["ok"] and report["nodes"]["ok"] and report["this_pass"]["ok"] and not report["out_exists"]
               and not report["records_changed"] and not report["settings_changed"]
               and not report["pass_files_changed"])
    # keep-going audit B1: a survey of one record whose map came out is used with its problems told -- a single STATE
    # gap in the whole drive failed it; without the start's node nothing places the map. A supplement that could not be
    # placed on the main record is none (that record's map is there already); its other problems are told as the main's.
    missing = list(report["forced"].get("missing", []))
    report["problems"] = _problem_names(drive_rep, missing)
    clean = bool(drive_rep.get("ok") and report["forced"]["ok"])
    joined = "supplement_unjoinable" not in report["problems"]
    verdict = {"ok": bool(clean or (joined and drive_rep.get("complete") and survey_site.START in report["forced"]["nodes"])),
               "problems": report["problems"], "drive_ok": bool(drive_rep.get("ok")),
               "forced_missing": missing,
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
            loaded = _listing(Path(readback) / "input_sha256.txt")
            report["graph_not_the_readbacks"] = [n for n in ("map.posegraph", "map.data")
                                                 if loaded.get(n) is None or manifest["files"][n] != loaded[n]]
            if report["graph_not_the_readbacks"]:
                shutil.rmtree(tmp_bundle, ignore_errors=True)
                tmp_bundle = None
            else:
                report["map_id"], report["bundle_written"], report["ok"] = manifest["map_id"], True, verdict["ok"]
        if report_out is not None:
            report_out = Path(report_out)
            report_out.parent.mkdir(parents=True, exist_ok=True)
            tmp_report = _write_new(report_out, json.dumps(report, indent=1))
        if tmp_bundle is not None:
            os.rename(tmp_bundle, out)  # an empty folder made meanwhile would be replaced; one with files refuses it
            tmp_bundle = None
            _sync(out.parent, published=True)
        if tmp_report is not None:
            try:
                os.link(tmp_report, report_out)  # never replaces
                report["report_written"] = True
            except FileExistsError:
                report["report_written"] = False
            if report["report_written"]:
                _sync(report_out.parent, published=True)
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
        "fit": report["fit"],  # a second mapping's: the fit and the first build it came from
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
        "pass_files": report["pass_files"],
        "mask_sha256": report["mask_sha256"],
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1))
    for name in (*ssb.BUNDLE_FILES, "manifest.json"):
        _sync(out / name)
    _sync(out)
    return manifest


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("laser", "check", "drive", "bundle", "fit", "site-check", "report", "l4", "all", "l4-script",
                 "code-sha256", "mask", "mask-empty", "recount-check", "select", "image", "scan-losses"):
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
            p.add_argument("--fit", type=Path, default=None, help="a second mapping: the fit whose start it uses")
            p.add_argument("--first-report", type=Path, default=None, help="with --fit: the first build it was made from")
            p.add_argument("--pass-id", default=None, help="the pass's token (SLAM_PASS_ID of its containers)")
            p.add_argument("--mask", type=Path, default=None, help="with --fit: the build's mask.json (the final)")
            p.add_argument("--slam-params", type=Path, default=None, help="with --mask: the mapping parameters")
            p.add_argument("--mask-sha256", default=None, help="with --mask: the hash the mask step printed")
            p.add_argument("--send-all", type=Path, default=None,
                           help="with --fit: the build's select.json (both records: the supplement scans it chose)")
            p.add_argument("--send-all-sha256", default=None, help="with --send-all: the hash the select step printed")
            p.add_argument("--fallback-pass", type=Path, default=None,
                           help="with --mask: the build's control pass, placing the records a mask chain did not map")
        if name == "scan-losses":  # the field sheet's line after a survey: how often the lidar lost a scan (no build)
            p.add_argument("survey", type=Path, help="the survey folder <name>_s<n>/")
        if name == "image":  # the runner's default image: the operating launcher's for this machine
            p.add_argument("--machine", default=None, help="uname -m to answer for (default: this machine)")
        if name == "mask":
            p.add_argument("build", type=Path, help="the build folder b<k> (its first pass, fit and survey copy)")
            p.add_argument("--slam-params", type=Path, required=True)
            p.add_argument("--no-auto-erase", action="store_true", help="hand rectangles only")
        if name == "select":
            p.add_argument("build", type=Path, help="the build folder b<k> after its main pass")
            p.add_argument("--slam-params", type=Path, required=True)
            p.add_argument("--site-layout", type=Path, required=True)
        if name == "mask-empty":
            p.add_argument("mask_file", type=Path)
            p.add_argument("--sha256", required=True, help="the hash the mask step printed")
        if name == "recount-check":  # a ws1 diagnostic, not part of `all`
            p.add_argument("build", type=Path, help="a finished build folder b<k>")
            p.add_argument("--slam-params", type=Path, required=True)
        if name == "bundle":
            p.add_argument("survey", type=Path)
            for key in ("drive", "bridge", "container-exit", "readback", "slam-params", "out", "report"):
                p.add_argument(f"--{key}", type=Path, required=True)
            p.add_argument("--image", default=None)
        if name in ("fit", "site-check"):
            p.add_argument("report", type=Path)
            p.add_argument("--survey", type=Path, required=True)
            p.add_argument("--out", type=Path, required=True)
        if name == "site-check":
            p.add_argument("--fit", type=Path, required=True)
        if name == "report":
            p.add_argument("--survey", type=Path, required=True)
            for key in ("final-report", "fit", "site-check", "l4", "inputs", "site-layout", "out"):
                p.add_argument(f"--{key}", type=Path, required=True)
            p.add_argument("--l4-container", type=Path, default=None,
                           help="docker inspect of the L4 bridge container (none: the L4 pass is not bound)")
            p.add_argument("--image", default=None, help="the bridge image id the build ran on")
        if name == "all":
            p.add_argument("survey", type=Path, help="the survey folder <name>_s<n>/ under the bundle root")
            p.add_argument("--site-layout", type=Path, required=True)
            p.add_argument("--layer", type=Path, default=LAYER)
            p.add_argument("--slam-params", type=Path, default=SLAM_PARAMS)
            p.add_argument("--runner", type=Path, default=RUNNER)
            p.add_argument("--manual", type=Path, default=None, help="a survey_mask_edit/1: hand mask rectangles")
            p.add_argument("--no-auto-erase", action="store_true", help="hand rectangles only")
        if name == "l4":
            for key in ("record", "site-record", "bundle", "layer", "out"):
                p.add_argument(f"--{key}", type=Path, required=True)
            p.add_argument("--socket", type=Path, default=None, help="the bridge's socket; none: the pre-check only")
            p.add_argument("--wait-s", type=float, default=120.0, help="how long to wait for the bridge's socket")
            p.add_argument("--image", default=None, help="the bridge image id")
            p.add_argument("--slam-params", type=Path, default=None, help="the bridge's mapping_params file")
            p.add_argument("--bridge-token", default=None, help="the label of the bridge container the runner started")
            p.add_argument("--code-sha256", default=None, help="`code-sha256` taken before the bridge started")
    a = ap.parse_args(argv)
    if a.cmd == "drive" and a.mask is not None and (a.fit is None or a.slam_params is None):
        ap.error("--mask goes with --fit, --first-report and --slam-params (the final mapping)")
    if a.cmd == "drive" and (a.fit is None) != (a.first_report is None):
        ap.error("--fit and --first-report go together")
    if a.cmd == "image":  # Jetson plan 2.1: the build, its L4 container and the live run on one image id
        print(real_slam_launch.default_image(ROOT, a.machine))
        return 0
    if a.cmd == "code-sha256":  # the judged code's hash, taken by the runner before it starts the L4 bridge
        got = code_sha256()
        print(got or "")
        return 0 if got else 3
    if a.cmd == "mask-empty":  # 0 empty, 1 not (the runner's control pass), 3 unreadable
        try:
            raw = a.mask_file.read_bytes()
            m = json.loads(raw)
            empty = m["empty"] if m.get("kind") == rse.MASK_KIND else None
            if hashlib.sha256(raw).hexdigest() != a.sha256:  # not the mask published (Codex C3c-2 code r2 P2-1)
                empty = None
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            empty = None
        print(json.dumps({"empty": empty}))
        return 3 if not isinstance(empty, bool) else (0 if empty else 1)
    if a.cmd == "l4-script":  # the L4 bridge container's command, as the report checks it
        sys.stdout.write(L4_BRIDGE_SCRIPT)
        return 0
    if a.cmd == "all":  # the settings are read from the build's copies, not from here
        rc, line = build_all(a.survey, site_layout=a.site_layout, vehicle=a.vehicle, lidar=a.lidar, layer=a.layer,
                             slam_params=a.slam_params, runner=a.runner, manual=a.manual,
                             no_auto_erase=a.no_auto_erase)
        print(json.dumps(line))
        return rc
    if a.cmd == "report":  # the build's copies, not the command line's settings (Codex C3a round 7 P2)
        try:
            kinds = input_block(a.inputs, None).get("kinds") or {}
        except (OSError, ValueError, AttributeError, TypeError, KeyError) as exc:  # Codex code round 4 P2
            return _input_unreadable(exc)
        try:
            settings = load_settings(Path(a.inputs) / kinds["vehicle"], Path(a.inputs) / kinds["lidar"])
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):  # no usable copies: input_changed
            try:
                settings = load_settings(a.vehicle, a.lidar)
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:  # Codex code round 2 P2
                return _input_unreadable(exc)
    else:
        settings = load_settings(a.vehicle, a.lidar)
    if a.cmd == "laser":
        print(laser_arg(settings))
        return 0
    if a.cmd == "scan-losses":
        from forklift_core.live.survey_scans import iter_rows, scan_losses

        print(json.dumps(scan_losses([iter_rows(p) for p in survey_paths(a.survey)], settings.lidar_cfg)))
        return 0
    if a.cmd == "recount-check":
        b = a.build.resolve()
        out = rse.recount_diagnostic(b, final_bundle=b.parent.parent / f"{b.parent.name}{b.name}", settings=settings,
                                     slam_params=a.slam_params, make_inputs=make_inputs)
        print(json.dumps(out, indent=1))
        return 0
    if a.cmd == "select":
        rc, line = select_build(a.build, settings=settings, slam_params=a.slam_params, layout_path=a.site_layout)
        print(json.dumps(line))
        return rc
    if a.cmd == "mask":
        rc, line = mask_build(a.build, settings=settings, slam_params=a.slam_params, no_auto=a.no_auto_erase)
        print(json.dumps(line))
        return rc
    if a.cmd == "fit":
        if a.out.exists():
            print(f"fit {a.out} exists: not replaced")
            return 2
        raw = a.report.read_bytes()
        result = site_fit_report(json.loads(raw), hashlib.sha256(raw).hexdigest(), a.survey, settings)
        a.out.write_text(json.dumps(result, indent=1))
        print(json.dumps({k: result.get(k) for k in ("ok", "problems", "transform", "origin_rear")}))
        return 2 if result["problems"] else (0 if result["ok"] else 1)
    if a.cmd == "site-check":
        if a.out.exists():
            print(f"site check {a.out} exists: not replaced")
            return 2
        result = site_check_report(json.loads(a.report.read_text()), a.survey, a.fit.read_bytes(), settings)
        a.out.write_text(json.dumps(result, indent=1))
        print(json.dumps({k: (v.get("ok") if isinstance(v, dict) else v) for k, v in result.items()
                          if k in ("ok", "problems", "loo", "direct", "start")}))
        return 2 if result["problems"] else (0 if result["ok"] else 1)
    if a.cmd == "l4":
        # exit 0: passed (or, the pre-check alone, go on to the bridge: no file); 1: a verdict other than pass,
        # written; 2: the output exists; 3: no bridge socket in time
        if a.out.exists():
            print(json.dumps({"ok": False, "reason": "l4_exists", "out": str(a.out)}))
            return 2
        try:
            block = l4_check(record=a.record, site_record=a.site_record, bundle=a.bundle, layer=a.layer,
                             settings=settings, socket_path=a.socket, wait_s=a.wait_s, image=a.image,
                             slam_params=a.slam_params, bridge_token=a.bridge_token, code_before=a.code_sha256)
        except (FileNotFoundError, ConnectionRefusedError) as exc:
            print(json.dumps({"ok": False, "reason": "no_bridge", "error": f"{type(exc).__name__}: {exc}"}))
            return 3
        if block is None:
            print(json.dumps({"ok": True, "precheck": "go"}))
            return 0
        tmp = _write_new(a.out, json.dumps(block, indent=1))
        try:
            os.link(tmp, a.out)
        except FileExistsError:
            print(json.dumps({"ok": False, "reason": "l4_exists", "out": str(a.out)}))
            return 2
        finally:
            tmp.unlink(missing_ok=True)
        print(json.dumps({k: block.get(k) for k in ("verdict", "reason", "stage", "map_id", "eligible")}))
        return 0 if block["verdict"] == "pass" else 1
    if a.cmd == "report":
        if a.out.exists():
            print(json.dumps({**NO_JUDGEMENT, "ok": False, "reason": "report_exists", "report": str(a.out)}))
            return 2
        try:
            final_raw, fit_raw = a.final_report.read_bytes(), a.fit.read_bytes()
            json_object(final_raw, "final"), json_object(fit_raw, "fit")
            site_check = json_object(a.site_check.read_text(), "site_check")
            l4 = json_object(a.l4.read_text(), "l4")
        except (OSError, ValueError) as exc:  # Codex code round 1 P2: the line is still a judgement line
            return _input_unreadable(exc)
        try:
            inputs = input_block(a.inputs, a.image)
            result = site_survey_report(
                survey=a.survey, final_raw=final_raw, fit_raw=fit_raw, site_check=site_check, l4=l4,
                erase=None, inputs=inputs, settings=settings,  # only `all` makes an erase block (C3c-2)
                layout_path=a.site_layout,
                # without a record given, the build's own trace decides as in `all` (Codex code round 5 P2)
                l4_container=l4_container_record(Path(a.inputs).parent) if a.l4_container is None
                else (_read_container(a.l4_container) or {}))
        except (OSError, ValueError, AttributeError, TypeError, KeyError) as exc:  # round 3 P2: a file gone or a
            return _input_unreadable(exc)  # value of the wrong shape inside a step file
        tmp = _write_new(a.out, json.dumps(result, indent=1))
        try:
            os.link(tmp, a.out)  # never over a report that appeared meanwhile
        except FileExistsError:
            print(json.dumps({**NO_JUDGEMENT, "ok": False, "reason": "report_exists", "report": str(a.out)}))
            return 2
        finally:
            tmp.unlink(missing_ok=True)
        print(json.dumps({"ok": result["ok"], "reasons": result["reasons"], "report": str(a.out),
                          "map_id": result["map_id"], "supplement_possible": result["supplement_possible"],
                          **judgement_line(result)}))
        return report_exit(result)
    paths = survey_paths(a.survey)
    if a.cmd in ("check", "drive"):
        # every refusal before the drive connects is exit 2: the batch then stops the bridge at once
        inputs, bad, records, fit = None, [], [], None
        try:
            if a.cmd == "drive":
                a.out.mkdir(parents=True, exist_ok=True)
                paths = stage_records(paths, a.out / "records")
            bad, records = check_records(paths, settings)
        except OSError as exc:
            bad = [(0, "records_unreadable", f"{type(exc).__name__}: {exc}")]
        if not _laser_is_the_settings(a.laser, settings):
            bad = [*bad, (0, "laser_not_the_settings")]
        bad = [*bad, *check_site(a.survey)]
        if a.cmd == "drive" and a.fit is not None and not bad:
            fit, why = read_fit(a.fit, records=records, settings=settings, first_report=a.first_report,
                                site_record=a.survey / "site_record.yaml")
            if why:
                bad = [*bad, (0, why)]
        send_all = keys = None
        if a.cmd == "drive" and a.send_all is not None and not bad:
            why = None
            try:
                sel_raw = a.send_all.read_bytes()
                sel = json.loads(sel_raw)
                sel_sha = hashlib.sha256(sel_raw).hexdigest()
                if fit is None or not a.send_all_sha256 or sel_sha != a.send_all_sha256:
                    why = "the file is not the one the select step printed (or no --fit)"
                elif not isinstance(sel, dict) or sel.get("kind") != SELECT_KIND or sel.get("records") != records \
                        or len(records) != 2 or sel.get("fit_sha256") != fit["sha256"]:
                    why = "made of other records or another fit"
                elif not (isinstance(sel.get("keys"), list) and all(
                        isinstance(k, list) and len(k) == 2 and all(type(v) is int for v in k) and k[0] >= 1
                        for k in sel["keys"])):
                    why = "its keys are not [record >= 1, stamp_ns] integer pairs"
                else:
                    keys = [(n, t) for n, t in sel["keys"]]
                    send_all = {"sha256": sel_sha, "keys": len(keys)}
            except (OSError, ValueError, KeyError, TypeError) as exc:
                why = f"{type(exc).__name__}: {exc}"
            if why is not None:
                bad = [*bad, (0, "select_not_this_build", why)]
        masker = mask_sha = None
        if a.cmd == "drive" and a.mask is not None and not bad:
            try:
                from forklift_core.live import site_record as sr

                zone = tuple(float(v) for v in sr.load_site_record(a.survey / "site_record.yaml").zone)
                fit_raw = a.fit.read_bytes()  # the transform of the fit read_fit verified, by its hash
                if hashlib.sha256(fit_raw).hexdigest() != fit["sha256"]:
                    raise rse.Refused("mask_not_this_build", f"{a.fit} changed")
                if not a.mask_sha256:
                    raise rse.Refused("mask_not_this_build", "no --mask-sha256 (the hash the mask step printed)")
                masker, mask_sha = rse.load_masker(a.mask, first_report_sha256=fit["report_sha256"],
                                                   fit_sha256=fit["sha256"], slam_params=a.slam_params,
                                                   laser_xyz_yaw=settings.laser_xyz_yaw, origin_cur=fit["origin_rear"],
                                                   zone=zone, mask_sha256=a.mask_sha256,
                                                   transform=json.loads(fit_raw)["transform"], records=records,
                                                   fallback_pass=a.fallback_pass,
                                                   send_all_sha256=(send_all or {}).get("sha256"))
            except (OSError, ValueError, yaml.YAMLError) as exc:
                bad = [*bad, (0, "mask_unreadable", f"{type(exc).__name__}: {exc}")]
            except rse.Refused as exc:
                bad = [*bad, (0, exc.reason, str(exc))]
        if not bad and a.cmd == "drive":
            try:
                inputs = make_inputs(paths, settings, origin_rear=fit["origin_rear"] if fit else (0.0, 0.0, 0.0),
                                     send_all=keys)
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
            result = drive(inputs, client.exchange, a.out, records=records, settings=settings, fit=fit,
                           pass_id=a.pass_id, masker=masker, mask_sha256=mask_sha, send_all=send_all)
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
    try:
        report = bundle(survey=a.survey, drive_dir=a.drive, bridge_dir=a.bridge, container_exit=a.container_exit,
                        readback=a.readback, slam_params=a.slam_params, image=a.image, settings=settings, out=a.out,
                        report_out=a.report)
    except NotDurable as exc:
        print(json.dumps({"ok": False, "environment": "report_not_durable", "error": str(exc)}))
        return 3
    except OSError as exc:  # before anything was published (a temporary file or bundle not written or synced)
        print(json.dumps({"ok": False, "environment": "bundle_not_written", "error": f"{type(exc).__name__}: {exc}"}))
        return 3
    if not report.get("report_written"):
        print(f"report {a.report} appeared meanwhile: not replaced (a bundle written carries its verdict)")
        return 2
    print(json.dumps({k: (v.get("sha256") if k == "fit" else v.get("ok")) if isinstance(v, dict) else v
                      for k, v in report.items()}))  # a fit has no verdict of its own: name it
    changed = report_files_changed(report)
    if changed:  # the build's own files changed under it: the environment, not a failed check (Codex C3c-2 code r1 P3)
        print(json.dumps({"ok": False, "environment": "pass_files_changed", "files": changed}))
        return 3
    return 0 if report["ok"] else 1


def report_files_changed(report: dict) -> list:
    """The pass files a bundle step found changed after they were made: the rows and nodes (``pass_files_changed``),
    the dump (``finalize.dump_changed``), the graph copies (``graph_not_the_readbacks``)."""
    return [*report.get("pass_files_changed", []),
            *[f"readback/dump/{n}" for n in (report.get("finalize") or {}).get("dump_changed", [])],
            *[f"bridge/bundle/{n}" for n in report.get("graph_not_the_readbacks", [])]]


__all__ = ["NO_MAP", "Settings", "finalize_judgement", "judgement_line", "usable_fit", "build_all", "mask_build", "code_sha256", "bundle", "check_records", "copy_inputs", "drive", "graph_points", "input_block", "l4_check", "laser_arg", "load_settings",
           "make_inputs", "check_site", "read_fit", "record_mark_ids", "report_exit", "settings_view", "site_check_report", "site_fit_report",
           "reserve_build", "site_survey_report", "stage_records",
           "survey_paths", "tape_points"]

if __name__ == "__main__":
    raise SystemExit(main())
