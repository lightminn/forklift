#!/usr/bin/env python3
"""The survey map bundle registry (live-default plan docs/plans/2026-10-26-slam-localization-default.md D1/D2).

``config/slam_map_bundles.yaml`` lists the accepted survey bundles, one per scene file (by content) and odometry model:
the bundle's folder name under the launcher's ``SLAM_BUNDLE_ROOT`` (no host path in the repository), its full map id
(the supervisor holds the folder to it), its start pose as map <- base_link (the survey's truth base pose at its first
node: map <- world is the identity the survey's start check confirmed) and the survey's V2' figures. Only a survey
whose checks all passed (``survey_report.json`` ok, the world check included) enters it (D5).

Each row also says whether the truck can be relocalized at that start (``start_relocalizable``, with the Isaac smoke
that showed it in ``start_reloc_evidence``: run and date; lead 2026-10-31, start relocalization plan 7.1 (a)): the
operator console relocalizes by default only on a row marked yes. A new row, and a new survey that replaces one, is
"no" until ``mark`` says otherwise; a yes needs its evidence.

    python tools/slam_bundle_registry.py add REGISTRY --name NAME --bundle DIR --report SURVEY_REPORT
        --survey-run RUN --nodes NODES_CSV
    python tools/slam_bundle_registry.py mark REGISTRY --name NAME --relocalizable yes|no --evidence TEXT
    python tools/slam_bundle_registry.py lookup REGISTRY --scene-file FILE --encoder-model MODEL
        (prints "folder map_id x,y,yaw yes|no"; exit 3 when the registry has none, any other failure 1)

Real-site rows (docs/design/2026-11-25-real-sources-pr7.md 6.1 item 5, PR 7c-2a; the real survey's rules,
docs/plans/2026-12-03-real-survey-map.md 2.6) sit in the same list. They have no ``scene_sha256``: they are found by
``(site_record_sha256, encoder_model)``, the hash of the site record the registration command reads itself. One site
survey report binds the row together (``site_survey/1``, below): the site record's hash, the bundle's ``map_id``, the
sensor and odometry settings' hashes, the survey drive's own record, the start pose in the map, the three-mark site
check (observed figures against limits fixed beforehand), the field it checked (``zone``) and the fixed objects it
judged against. The registered start must agree with the S10-A taped start within the start tolerance, compared at the
rear axle as the live loop compares its start (the report's base_link start taken to the rear axle by the chassis's
offset); the S10-A settings must name the same map and their ``bounds`` must be the report's ``zone`` (and the site
record's); the site layout's fixed objects must be the ones the build judged. The command also checks the bundle's
files against its manifest (``load_bundle``), the raw records against their listed hashes, and the lidar and chassis
hashes against the files it reads; the report lives under the bundle root and the row keeps its path relative to that
root. A new site row is not relocalizable at its start.

The survey drive is one teleop survey record (``survey.jsonl``, plan 2.1) with its ``.ok``, and at most one supplement
(``survey_sup1.jsonl``, plan 2.3-6) with its own: the observation run and the teleop bridge lock the same device, so the
old form -- a teleop record without scans beside an observation record -- could never be made, and a record without
scans cannot be mapped again (lead decision 2026-12-03). Its scans are judged again here, frame by frame through one
fresh feed (``live/survey_scans.scan_summary``), and must be the report's ``scan_source``.

    python tools/slam_bundle_registry.py add-site REGISTRY --name NAME --bundle DIR --report SITE_REPORT
        --site-record SITE_RECORD --site-layout SITE_LAYOUT --s10a S10A_YAML --vehicle VEHICLE_YAML --lidar LIDAR_YAML
    python tools/slam_bundle_registry.py lookup-site REGISTRY --site-record SITE_RECORD --encoder-model MODEL
        (prints as lookup)

``add``, ``add-site`` and ``mark`` hold one lock (``REGISTRY.lock``, ``flock``) from reading the registry to replacing
it (a temporary file renamed over it): two registrations never write over each other.

The real truck's operating registry (``$SLAM_BUNDLE_ROOT/site_registry.yaml``, real survey plan 2.7-1) says
``operating: true`` at its top and is written only by ``tools/real_survey_register.py`` (candidate check on a copy,
journal, pointer): ``add``, ``add-site`` and ``mark`` refuse it (``operating_registry``, Codex C3 round 4 P2). The
registration tool checks its candidate with ``candidate_site_row``, add-site's own checks.

The site survey report (JSON, written by the survey build, never by this tool)::

    {"kind": "site_survey/1", "ok": true, "site": "<name>", "site_record_sha256": "<64 hex>",
     "map_id": "<the bundle's>", "encoder_model": "<model>", "start_pose": [x, y, yaw],   # map <- base_link
     "zone": [x_min, x_max, y_min, y_max],                           # the site record's, = S10-A bounds
     "fixed_objects_sha256": "<64 hex>",                             # site_record.fixed_objects_sha256(layout)
     "config_sha256": {"lidar": "<64 hex>", "chassis": "<64 hex>"},   # lidar.yaml, the chassis URDF
     "vehicle_calibration_id": "<16 hex>",                           # load_real_vehicle(...).calibration_id
     "raw": [{"kind": "survey" | "survey_sup" | "ok", "path": "<file>", "sha256": "<64 hex>"}, ...],
            # paths relative to the report's folder, each once: one survey record, at most one supplement, each with
            # its .ok; kinds are checked against the files' own headers
     "scan_source": {...},                                           # survey_scans.scan_summary of those records
     "site_check": {"points": 3, "position_max_m": m, "yaw_max_rad": r,
                    "limits": {"position_m": m, "yaw_rad": r}, "map_id": "<the map it read>"},
     "l4": {"verdict": "pass" | "fail" | "unjudged", "map_id": "<the map it read>", ...},
     "erase": {"verdict": "pass" | "fail" | "not_run", "map_id": "<the map it read>", ...}}

``add-site`` and the operating C6 both read the report with the shared judgement (``real_site.survey_judgement``,
docs/plans/2026-12-05-survey-map-warn-not-refuse.md): a quality verdict bound to this build that failed is a warning
the row carries (``warnings``); no map, a changed input, a check not bound to this build or not run refuses.
"""

from __future__ import annotations

import argparse
import contextlib
import fcntl
import hashlib
import json
import math
import os
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml

SCENE_INPUT = "scene_file"
SITE_REPORT_KIND = "site_survey/1"
# the three floor marks (real survey plan 2.6, lead 2026-12-03: three marks fit the three degrees of freedom and
# check them leaving one out; fewer marks to tape and measure by hand -- PR 7 design 6.1 item 5 had five)
SITE_CHECK_POINTS = 3
# The registered start against the S10-A taped start, compared at the rear axle as the live loop compares its start
# (real_loop._off_start): the loop's START_TOL_M / START_TOL_RAD, provisional until bench 7 (Codex 7c-2a round 1).
NONE = 3  # lookup: no row (an error exits 1, so the launcher can tell the two apart)


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def start_pose(base_pose_row) -> list[float]:
    """map <- base_link from a truth base pose row (x, y, z, qw, qx, qy, qz)."""
    row = np.asarray(base_pose_row, float)
    w, x, y, z = row[3:7]
    return [float(row[0]), float(row[1]), float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))]


def entry(manifest: dict, report: dict, *, folder: str, start, name: str) -> dict:
    """The registry row of an accepted survey bundle (ValueError when the survey was not accepted or has no scene)."""
    world = report.get("world") or {}
    if not report.get("map_id") or report["map_id"] != manifest.get("map_id"):  # the writer always records it
        raise ValueError(f"{name}: the report's map_id {str(report.get('map_id'))[:12]} is not the bundle's "
                         f"{str(manifest.get('map_id'))[:12]}")
    if not (report.get("ok") is True and world.get("ok") is True):
        raise ValueError(f"{name}: the survey was not accepted (report ok {report.get('ok')}, world ok {world.get('ok')})")
    scene = (manifest.get("inputs") or {}).get(SCENE_INPUT) or {}
    if not scene.get("sha256"):
        raise ValueError(f"{name}: the bundle names no scene file (a factory survey is not registered here)")
    arguments = (manifest.get("run") or {}).get("arguments") or {}
    if arguments.get("odometry_heading", "steering") != "steering" or arguments.get("gyro_model") is not None:
        # gyro plan v5 A5 (Codex P2): the registry keys rows by scene and encoder model only, and the console runs the
        # steering heading; a gyro survey's bundle would replace the steering row of its scene
        raise ValueError(f"{name}: a gyro-heading survey (C-a comparison) is not an operating bundle")
    model = arguments.get("encoder_model")
    return {"name": name, "scene_sha256": scene["sha256"], "scene": Path(scene.get("path", "")).name,
            "encoder_model": model, "folder": folder, "map_id": manifest["map_id"],
            "start_pose": [float(v) for v in start],
            "v2": {"position_max_m": float(world["position_max_m"]), "yaw_max_rad": float(world["yaw_max_rad"])},
            "start_relocalizable": False, "start_reloc_evidence": None}


def start_relocalizable(row: dict) -> bool:
    """The row's mark: a row written before the mark is no; a mark that is not a bool, or a yes without its evidence,
    does not read (ValueError)."""
    mark = row.get("start_relocalizable", False)
    if not isinstance(mark, bool):
        raise ValueError(f"{row.get('name')}: start_relocalizable is {mark!r}, not true or false")
    if mark and not str(row.get("start_reloc_evidence") or "").strip():
        raise ValueError(f"{row.get('name')}: start_relocalizable is true without its evidence")
    return mark


def mark(book: dict, name: str, relocalizable: bool, evidence: str | None) -> dict:
    """The registry with row ``name`` marked (a copy); a yes needs its evidence (the smoke's run and date)."""
    if relocalizable and not str(evidence or "").strip():
        raise ValueError(f"{name}: marking a start relocalizable needs its evidence (the Isaac smoke's run and date)")
    rows = book.get("bundles") or []
    if sum(r["name"] == name for r in rows) != 1:
        raise ValueError(f"no registry row named {name} (or more than one)")
    return {**book, "bundles": [{**r, "start_relocalizable": bool(relocalizable),
                                 "start_reloc_evidence": str(evidence).strip() if evidence else None}
                                if r["name"] == name else r for r in rows]}


def check_sources(report: dict, survey_run: Path, nodes_csv: Path) -> None:
    """The survey run and read-back nodes the start pose is computed from are the report's own (ValueError else)."""
    if Path(survey_run).resolve() != (Path(report["epoch"]) / "run").resolve():
        raise ValueError(f"the survey run {survey_run} is not the report's ({report['epoch']}/run)")
    if Path(nodes_csv).resolve() != (Path(report["readback"]) / "dump" / "nodes.csv").resolve():
        raise ValueError(f"the nodes {nodes_csv} are not the report's read-back ({report['readback']})")


def is_site(row: dict) -> bool:
    """A real-site row (no scene file: keyed by its site record)."""
    return "site_record_sha256" in row


def _key(row: dict) -> tuple:
    return ("site", row["site_record_sha256"], row["encoder_model"]) if is_site(row) else (
        "scene", row["scene_sha256"], row["encoder_model"])


def put(book: dict, row: dict) -> dict:
    """The registry with ``row`` in place of any row of the same kind, key and model (scene rows by the scene file,
    site rows by the site record)."""
    kept = [r for r in book.get("bundles") or [] if _key(r) != _key(row)]
    return {**book, "bundles": kept + [row]}


def lookup_site(book: dict, site_record_sha256: str, encoder_model: str) -> dict | None:
    rows = [r for r in book.get("bundles") or [] if is_site(r) and r["site_record_sha256"] == site_record_sha256
            and r["encoder_model"] == encoder_model]
    if len(rows) > 1:
        raise ValueError(f"two registry rows for site record {site_record_sha256[:12]} and {encoder_model}")
    return rows[0] if rows else None


def _hex64(v) -> bool:
    return isinstance(v, str) and len(v) == 64 and all(c in "0123456789abcdef" for c in v)


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def _same4(a, b) -> bool:
    try:
        a, b = [float(v) for v in a], [float(v) for v in b]
    except (TypeError, ValueError):
        return False
    return len(a) == len(b) == 4 and all(math.isfinite(v) for v in a + b) and all(
        abs(x - y) <= 1e-9 for x, y in zip(a, b, strict=True))


def site_entry(manifest: dict, report: dict, *, name: str, folder: str, report_name: str, report_sha256: str,
               site_record_sha256: str, s10a_map_id, s10a_start_rear, rear_offset_m: float, tol_m: float,
               tol_rad: float, s10a_bounds, site_zone, fixed_objects_sha256: str) -> dict:
    """The registry row of a real site survey (ValueError naming the first problem). ``site_record_sha256`` is the
    hash of the site record file itself; ``s10a_start_rear`` the S10-A taped start (rear axle), compared with the
    report's base_link start taken to the rear axle by ``rear_offset_m``. ``s10a_bounds`` and ``site_zone`` (the site
    record's) must be the report's ``zone``, and ``fixed_objects_sha256`` (the site layout's now) the report's. The
    report's files are checked apart (``check_site_sources``). The row's ``warnings`` (warn-not-refuse plan 2.4):
    the report's quality failures (``survey``) and the start off the tape (``registry``); a report the shared judgement
    refuses is a ValueError naming the reason and the way to fix it."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from forklift_core.live import real_site as rs  # noqa: PLC0415

    if report.get("kind") != SITE_REPORT_KIND:
        raise ValueError(f"{name}: the report is not a {SITE_REPORT_KIND} report (kind {report.get('kind')!r})")
    if report.get("site_record_sha256") != site_record_sha256:
        raise ValueError(f"{name}: the site record {site_record_sha256[:12]} is not the report's "
                         f"{str(report.get('site_record_sha256'))[:12]}")
    if not manifest.get("map_id") or report.get("map_id") != manifest["map_id"]:
        raise ValueError(f"{name}: the report's map_id {str(report.get('map_id'))[:12]} is not the bundle's "
                         f"{str(manifest.get('map_id'))[:12]}")
    if s10a_map_id != manifest["map_id"]:
        raise ValueError(f"{name}: the S10-A settings name map {str(s10a_map_id)[:12]}, not the bundle's "
                         f"{manifest['map_id'][:12]}")
    refusals, warnings = rs.survey_judgement(report, manifest["map_id"])
    if refusals:
        first = rs.refusal_first(refusals)
        raise ValueError(f"{name}: report_not_accepted:{first['what']}:fix={first['fix']} -- "
                         f"{', '.join(r['what'] for r in refusals)} ({rs.FIX_HINT[first['fix']]})")
    model = report.get("encoder_model")
    bundle_model = ((manifest.get("run") or {}).get("arguments") or {}).get("encoder_model")
    if not (isinstance(model, str) and model.strip()) or (bundle_model is not None and bundle_model != model):
        raise ValueError(f"{name}: the report's encoder model {model!r} is not the bundle's {bundle_model!r}")
    cfg = report.get("config_sha256") or {}
    if not (_hex64(cfg.get("lidar")) and _hex64(cfg.get("chassis"))):
        raise ValueError(f"{name}: the report has no lidar and chassis settings hashes")
    raw = report.get("raw")
    if not raw or not all(isinstance(r, dict) and r.get("path") and _hex64(r.get("sha256")) for r in raw):
        raise ValueError(f"{name}: the report lists no survey records with their hashes")
    start = report.get("start_pose")
    if not (isinstance(start, list) and len(start) == 3 and all(_finite(v) for v in start)):
        raise ValueError(f"{name}: the report's start_pose is not three finite numbers")
    tape = [float(v) for v in s10a_start_rear]
    x, y, yaw = (float(v) for v in start)
    rear = (x - rear_offset_m * math.cos(yaw), y - rear_offset_m * math.sin(yaw), yaw)  # start_reloc.rear_from_base
    d = math.hypot(rear[0] - tape[0], rear[1] - tape[1])
    dyaw = abs(math.remainder(rear[2] - tape[2], math.tau))
    if d > tol_m or dyaw > tol_rad:  # the map opens; relocalization and the mission's start check judge the truck
        rs.merge_warnings(warnings, [{"what": "start", "source": "registry", "start_m": d, "start_rad": dyaw,
                                      "tol_m": float(tol_m), "tol_rad": float(tol_rad)}])
    zone = report.get("zone")
    if not _same4(zone, site_zone):
        raise ValueError(f"{name}: the report's zone {zone} is not the site record's {list(site_zone)}")
    if not _same4(zone, s10a_bounds):
        raise ValueError(f"{name}: bounds_mismatch -- the S10-A bounds {list(s10a_bounds)} are not the surveyed zone "
                         f"{zone} (plan 2.6: the field the build checked)")
    if not _hex64(report.get("fixed_objects_sha256")) or report["fixed_objects_sha256"] != fixed_objects_sha256:
        raise ValueError(f"{name}: the site layout's fixed objects are not the ones the build judged people against "
                         "(edit them, build again)")
    chk = report.get("site_check") or {}
    lim = chk.get("limits") or {}
    unmarked = rs.no_marks(chk)  # a survey without marks: registered with the judgement's ``marks_missing``
    if not unmarked and not (isinstance(chk.get("points"), int) and chk["points"] >= SITE_CHECK_POINTS):
        raise ValueError(f"{name}: the site check has {chk.get('points')!r} marks, not {SITE_CHECK_POINTS}")
    if not all(_finite(v) and v > 0 for v in (lim.get("position_m"), lim.get("yaw_rad"))):
        raise ValueError(f"{name}: the site check's limits are not set (position_m, yaw_rad)")
    obs = (chk.get("position_max_m"), chk.get("yaw_max_rad"))
    if not unmarked and not all(_finite(v) and v >= 0 for v in obs):
        raise ValueError(f"{name}: the site check's observed figures are missing")
    # figures over the limits: the report's site_check_not_ok warning carries them (warn-not-refuse plan 2.4)
    return {"name": name, "site": str(report.get("site") or name), "site_record_sha256": site_record_sha256,
            "survey_report": {"path": report_name, "sha256": report_sha256}, "encoder_model": model,
            "folder": folder, "map_id": manifest["map_id"], "start_pose": [float(v) for v in start],
            "v2": dict(zip(("position_max_m", "yaw_max_rad"), (None, None) if unmarked else map(float, obs), strict=True)),
            "site_check_limits": {"position_m": float(lim["position_m"]), "yaw_rad": float(lim["yaw_rad"])},
            "zone": [float(v) for v in zone], "start_relocalizable": False, "start_reloc_evidence": None,
            "warnings": warnings}


OBSERVE_SCHEMA = "observe_record/1"  # tools/real_observe.py's record header
TELEOP_SCHEMA = "teleop_bridge_record/1"  # tools/teleop_bridge.py's record header


def _header(path: Path) -> dict:
    with open(path, encoding="utf-8") as f:
        try:
            row = json.loads(f.readline())
        except ValueError:
            return {}
    return row if isinstance(row, dict) and row.get("t") == "header" else {}


def _int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _kind_of(path: Path) -> str | None:
    """A survey file's kind by its own content (never by the report's tag, Codex 7c-2a round 3): ``survey`` (a teleop
    survey record), ``survey_sup`` (its supplement), ``teleop`` (a teleop record without a survey: the old form),
    ``observe`` or ``ok``."""
    if path.name.endswith(".ok"):
        return "ok"
    return _kind_of_head(_header(path))


def _kind_of_head(head: dict) -> str | None:
    schema = head.get("schema")
    if schema == TELEOP_SCHEMA and isinstance(head.get("survey"), dict):
        return "survey_sup" if head["survey"].get("supplement") is not None else "survey"
    return {OBSERVE_SCHEMA: "observe", TELEOP_SCHEMA: "teleop"}.get(schema)


class _Pass:
    """One read of a survey record: its rows, in order, for the scan summary and the checks, and its sha256 of those
    same bytes (one read: the hash and the rows are the same file, Codex 7c-2a round 5 P3)."""

    def __init__(self, path: Path) -> None:
        self.path, self.h = path, hashlib.sha256()
        self.kinds: dict = {}
        self.marks: list = []
        self.head: dict = {}  # the header of the bytes hashed (Codex code re-review P2)
        self.start_ns = self.end_ns = None  # the survey_start / survey_end buttons
        self.last = None

    def rows(self):
        with open(self.path, "rb") as f:
            for n, raw in enumerate(f, 1):
                self.h.update(raw)
                if not raw.strip():
                    continue
                try:
                    row = json.loads(raw)
                except ValueError:
                    raise ValueError(f"the survey record {self.path.name} has a row that does not parse (row {n})") \
                        from None
                if not isinstance(row, dict):
                    raise ValueError(f"the survey record {self.path.name} has a row that is not an object")
                t = row.get("t")
                if self.last is None and t == "header":
                    self.head = row
                self.kinds[t] = self.kinds.get(t, 0) + 1
                if t == "survey_mark":
                    self.marks.append(row.get("index"))
                elif t == "survey_start":
                    self.start_ns = row.get("host_ns")
                elif t == "survey_end":
                    self.end_ns = row.get("host_ns")
                self.last = row
                yield row


PAIR_TEXT = {
    "survey_is_a_supplement": "the survey record is marked a supplement",
    "supplement_not_marked": "the supplement record is not marked survey.supplement 1",
    "supplement_other_survey": "the supplement belongs to another survey (its survey name or drive differs)",
    "supplement_other_settings": "the supplement was made with other settings than its survey (site record, vehicle "
                                 "calibration, lidar file or chassis URDF)",
    "supplement_other_boot": "the supplement was recorded on another boot than its survey",
    # the supplement follows its survey on the same boot: the build feeds them in that order (Codex re-review 5)
    "supplement_before_end": "the supplement's survey_start is not after its survey's survey_end",
}


# blocks of lidar.yaml that only say how the obstacle layer judges a scan: the build sends SLAM the record's own ranges,
# so no part of a map is drawn with them
NOT_IN_THE_MAP = ("no_return",)


def survey_lidar_sha256(report: dict, report_dir: Path, now: bytes) -> str:
    """The lidar file hash a survey's records and report must carry to be registered with the file ``now``: its own,
    or the survey's where the copy the build kept (``b<k>/inputs/``) says the same but for ``NOT_IN_THE_MAP`` (lead
    2026-12-24: a change of those does not ask for the room to be surveyed again; the run's own check warns
    ``config_changed``)."""
    sha = hashlib.sha256(now).hexdigest()
    was = (report.get("config_sha256") or {}).get("lidar")
    if was == sha:
        return sha
    try:
        inputs = report["inputs"]
        kept = (Path(report_dir) / Path(inputs["dir"]).parent.name / "inputs" / inputs["kinds"]["lidar"]).read_bytes()
        if hashlib.sha256(kept).hexdigest() != was:
            return sha
        a, b = ({k: v for k, v in yaml.safe_load(raw.decode("utf-8")).items() if k not in NOT_IN_THE_MAP}
                for raw in (kept, now))
    except (OSError, KeyError, TypeError, AttributeError, UnicodeDecodeError, yaml.YAMLError):
        return sha
    return was if a == b else sha


def check_site_sources(report: dict, report_dir: Path, *, lidar_sha256: str, chassis_sha256: str,
                       calibration_id: str, site_record_sha256: str, lidar_cfg) -> None:
    """The report binds one real survey drive (real survey plan 2.6, after design 6.1 item 5 and Codex 7c-2a rounds
    1-5). Its raw records are files under the report's folder (relative paths, each listed once) with the hashes it
    lists, each file's kind read from the file and the kind the report gives: exactly one survey record, at most one
    supplement (beside it, ``survey_sup1.jsonl``, on the same boot), each with its own ``.ok`` listed and naming its
    hash (``survey_record.survey_complete``: written only after a clean close); no other file. Neither is synthetic, a
    refusal or another vehicle calibration's, another site record's or another lidar file's. The main record has
    ``survey_start``, marks 1-3 (or not all, when the report used none) and ``survey_end``; the supplement a start and an end and no mark. The records' scans,
    judged again through one fresh feed, are the report's ``scan_source`` and the feed accepted at least one. The
    report's lidar and chassis hashes and its vehicle calibration are those of the files this registration reads.
    ValueError naming the first problem."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from forklift_core.live import real_site as rs  # noqa: PLC0415
    from forklift_core.live.survey_record import MARKS, footer_clean, pair_problem  # noqa: PLC0415
    from forklift_core.live.survey_scans import scan_summary  # noqa: PLC0415
    from forklift_core.live.synthetic import (  # noqa: PLC0415
        SyntheticRefused,
        refuse_or_mark,
    )

    raw = report.get("raw") or []
    base = Path(report_dir).resolve()
    seen: dict = {}  # resolved path -> (kind, listed sha256)
    for r in raw:
        text = str(r.get("path", ""))
        if not text or text.startswith("/") or any(part in ("", ".", "..") for part in text.split("/")):
            # one plain spelling, under the folder: ``..`` would pass the link check below through a normalised path
            # (Codex code re-review P2)
            raise ValueError(f"the survey record path {text!r} is not a plain path under the report's folder")
        rel = Path(text)
        f = (base / rel).resolve()
        if rel.is_absolute() or base not in f.parents:
            raise ValueError(f"the survey record {rel} is not under the report's folder")
        if f != base / rel:
            # a link: the report could no longer find its raw record once the link changes (plan 2.6, Codex code
            # review P2)
            raise ValueError(f"the survey record {rel} is reached through a link, not kept under the report's folder")
        if f in seen:
            raise ValueError(f"the survey record {rel} is listed twice")
        if not f.is_file():
            raise ValueError(f"the survey record {rel} is not there")
        kind = _kind_of(f)
        if kind in ("teleop", "observe"):
            raise ValueError(f"the record {rel} is a {kind} record: a site survey is one teleop survey record with its "
                             "scans (survey.jsonl), the old observation + teleop form is not taken")
        if kind is None or kind != r.get("kind"):
            raise ValueError(f"the survey record {rel} is a {kind} record by its content, not {r.get('kind')!r}")
        seen[f] = (kind, r.get("sha256"))
    mains = [f for f, (k, _) in seen.items() if k == "survey"]
    sups = [f for f, (k, _) in seen.items() if k == "survey_sup"]
    oks = [f for f, (k, _) in seen.items() if k == "ok"]
    if len(mains) != 1:
        raise ValueError(f"the report needs one survey record, not {len(mains)}")
    main = mains[0]
    if len(sups) > 1:
        raise ValueError("a survey has one supplement at most")
    if sups and (sups[0].parent != main.parent or sups[0].name != "survey_sup1.jsonl"):
        raise ValueError("the supplement is not its survey folder's survey_sup1.jsonl")
    records = [main] + sups
    if sorted(oks) != sorted(Path(str(f) + ".ok") for f in records):
        raise ValueError("each survey record needs its own .ok listed, and nothing else")
    passes = [_Pass(f) for f in records]
    summary = scan_summary([p.rows() for p in passes], lidar_cfg)
    # scan_summary read every record through (each pass hashed all of its bytes); the header checks below are on the
    # header of those same bytes, not on an earlier read of a file that may since have changed (Codex code re-review P2)
    heads = [p.head for p in passes]
    for f, head in zip(records, heads, strict=True):
        if _kind_of_head(head) != seen[f][0]:
            raise ValueError(f"the survey record {f.name} changed while it was read (its header is another kind)")
        try:
            refuse_or_mark([head], allow=False)
        except SyntheticRefused as exc:
            raise ValueError(f"the survey record {f.name} is a rehearsal's: it is never registered as a site "
                             "(made on the model MCU, not on the truck)") from exc
        if ((head.get("config") or {}).get("vehicle") or {}).get("calibration_id") != calibration_id:
            raise ValueError(f"the survey record {f.name} names another vehicle calibration")
        if (head.get("survey") or {}).get("site_record_sha256") != site_record_sha256:
            raise ValueError(f"the survey record {f.name} was made with another site record")
        if (head.get("lidar") or {}).get("sha256") != lidar_sha256:
            raise ValueError(f"the survey record {f.name} was made with another lidar file")
        if (head.get("chassis_urdf") or {}).get("sha256") != chassis_sha256:
            raise ValueError(f"the survey record {f.name} was driven with another chassis URDF")
    for p in passes:
        digest = p.h.hexdigest()
        name = p.path.name
        if digest != seen[p.path][1]:
            raise ValueError(f"the survey record {name} differs from the report's hash")
        ok = Path(str(p.path) + ".ok").read_bytes()  # one read: its hash and what it names (Codex re-review 3 P2)
        if seen[Path(str(p.path) + ".ok")][1] != hashlib.sha256(ok).hexdigest():
            raise ValueError(f"the marker {name}.ok differs from the report's hash")
        # judged on this one read (the record is not read again whole, Codex code review P2)
        if ok.decode("utf-8", "replace").strip() != digest or not footer_clean(p.last, bool(p.kinds.get("survey_end"))):
            raise ValueError(f"the survey record {name} did not end cleanly (its .ok, survey_end, a clean footer)")
        if p.kinds.get("refused"):
            raise ValueError(f"the survey record {name} was refused (no survey drive in it)")
        if p.kinds.get("survey_start") != 1 or p.kinds.get("survey_end") != 1:
            raise ValueError(f"the survey record {name} needs one survey_start and one survey_end")
        if not (_int(p.start_ns) and _int(p.end_ns) and p.start_ns < p.end_ns):
            # a window the wrong way round holds no survey (Codex code re-review 4 P2)
            raise ValueError(f"the survey record {name}'s survey_end is not after its survey_start")
        want = list(range(1, MARKS + 1)) if p.path == main else []
        # a main drive without its three marks: only with a report that used none of them (its site check says so and
        # the row warns ``marks_missing``; lead 2026-12-24)
        if p.marks != want and not (p.path == main and rs.no_marks(report.get("site_check") or {})):
            raise ValueError(f"the survey record {name} has marks {p.marks}, not {want}")
    if sups:
        # after each record's own checks (one survey_start and one survey_end each), so the pair is judged on the rows
        # the build judges (Codex C3c-2b-1 code round 1 P2-4) and with the build's rule (survey_record.pair_problem,
        # sketch round 2 P2-5): a second survey's supplement copied beside the first agrees on site, settings and
        # boot, not on name, drive or start
        why = pair_problem(heads[0], passes[0].end_ns, heads[1], passes[1].start_ns)
        if why is not None:
            raise ValueError(PAIR_TEXT.get(why, why))
    if summary.get("accepted", 0) < 1:
        raise ValueError("the survey records hold no scan the feed accepts")
    if summary.get("synthetic_frames"):
        raise ValueError(f"the survey records hold {summary['synthetic_frames']} frames a rehearsal sender marked "
                         "synthetic")
    in_window = summary.get("slam_input_in_window") or []
    if len(in_window) != len(passes) or min(in_window) < 1:
        # the receiver records from the bridge's start: frames before [survey start] are no survey (Codex re-review 4);
        # each record on its own scans (re-review 5)
        raise ValueError(f"each survey record needs a scan SLAM takes between its survey_start and survey_end "
                         f"(per record: {in_window})")
    if (summary.get("slam_input") or {}).get("ok", 0) < 1:
        # a raw-socket stream: the feed accepts it, SLAM takes none (no SDK acquisition time; Codex code review P2)
        raise ValueError(f"the survey records hold no scan SLAM takes (slam_input {summary.get('slam_input')}): the "
                         "survey socket must carry the SDK stream")
    if json.dumps(summary, sort_keys=True) != json.dumps(report.get("scan_source"), sort_keys=True):
        raise ValueError("the report's scan_source is not what the survey records' scans give")
    cfg = report.get("config_sha256") or {}
    if cfg.get("lidar") != lidar_sha256:
        raise ValueError("the report's lidar settings hash is not the lidar settings given here")
    if cfg.get("chassis") != chassis_sha256:
        raise ValueError("the report's chassis hash is not the chassis model this registration reads")
    if report.get("vehicle_calibration_id") != calibration_id:
        # the odometry: the URDF alone does not carry the gears and counts (Codex 7c-2a round 2)
        raise ValueError("the report's vehicle calibration is not the vehicle settings given here")


def report_path(report: Path, bundle: Path) -> str:
    """The report's path relative to the bundle root (the bundle folder's parent, the launcher's SLAM_BUNDLE_ROOT): no
    host path in the repository, and the row finds its report again (Codex 7c-2a round 1 P3)."""
    root, f = Path(bundle).resolve().parent, Path(report).resolve()
    if root not in f.parents:
        raise ValueError(f"the report {report} is not under the bundle root {root}")
    return str(f.relative_to(root))


def lookup(book: dict, scene_sha256: str, encoder_model: str) -> dict | None:
    """An Isaac scene row (site rows have no scene file and are never found here; a scene row without its
    ``scene_sha256`` is an error, as before -- never read as no row, Codex 7c-2a round 1)."""
    rows = [r for r in book.get("bundles") or [] if not is_site(r) and r["scene_sha256"] == scene_sha256
            and r["encoder_model"] == encoder_model]
    if len(rows) > 1:
        raise ValueError(f"two registry rows for scene {scene_sha256[:12]} and {encoder_model}")
    return rows[0] if rows else None


def read(path: Path, *, missing_ok: bool = False) -> dict:
    """The registry; a file that is not there is empty only for ``add`` (``missing_ok``), an error for a lookup."""
    if not Path(path).exists():
        if missing_ok:
            return {"bundles": []}
        raise FileNotFoundError(f"no SLAM bundle registry at {path}")
    return yaml.safe_load(Path(path).read_text()) or {"bundles": []}


class ReplacedNotSynced(OSError):
    """``durable_write``: the file was renamed into place but its folder could not be synced -- the new file is what
    readers see now (the registration tool counts the registry as replaced: exit 7, Codex C3b round 1 P2)."""


def sync_dir(path: Path) -> None:
    """fsync a folder (a rename or a new name in it reaches the disk)."""
    fd = os.open(str(path), os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def durable_write(path: Path, data: bytes) -> None:
    """``path`` replaced whole by ``data``: a temporary file beside it, synced, renamed over it, the folder synced (a
    reader sees the old file or the new one, never half; after a power cut the new one if this returned -- real survey
    plan 2.7-2, Codex C3 round 3 P2). An OSError before the rename leaves ``path`` as it was (no temporary file left);
    ``ReplacedNotSynced`` after it."""
    path = Path(path)
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        with contextlib.suppress(OSError):
            os.unlink(tmp)
        raise
    try:
        sync_dir(path.parent)
    except OSError as err:
        raise ReplacedNotSynced(f"{path} replaced, its folder not synced: {err}") from err


def dump(book: dict) -> bytes:
    """The registry's bytes as ``write`` puts them on disk."""
    header = ("# Accepted survey map bundles (docs/plans/2026-10-26-slam-localization-default.md D1), written by\n"
              "# tools/slam_bundle_registry.py add: folder is under the launcher's SLAM_BUNDLE_ROOT.\n")
    return (header + yaml.safe_dump(book, sort_keys=False)).encode("utf-8")


def write(path: Path, book: dict) -> None:
    """The registry replaced whole (``durable_write``)."""
    durable_write(path, dump(book))


def refuse_operating(book: dict, path) -> None:
    """``add``, ``add-site`` and ``mark`` never write the operating registry (plan 2.7-2)."""
    if isinstance(book, dict) and book.get("operating") is True:
        raise ValueError(f"operating_registry: {path} is the real operating registry; register with "
                         "tools/real_survey_register.py (candidate check, journal, pointer)")


@contextlib.contextmanager
def locked(path: Path):
    """The registry's lock (``<registry>.lock``, ``flock``): ``add``, ``add-site`` and ``mark`` hold it from reading the
    registry to replacing it, so one never writes over another's row (real survey plan 2.6, Codex plan round 5)."""
    lock = Path(str(path) + ".lock")
    with open(lock, "a") as f:
        fcntl.flock(f.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(f.fileno(), fcntl.LOCK_UN)


def _survey_start(run: Path, nodes_csv: Path) -> list[float]:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import slam_survey_bundle as sb  # noqa: PLC0415

    from forklift_core.live.spool import load_slam_log  # noqa: PLC0415

    nodes = sb.read_nodes(nodes_csv)
    log = load_slam_log(run)
    stamps = np.asarray(log["joint_stamps_s"], float)
    first = int(np.argmin(nodes["stamp_s"]))
    row = int(sb.rows_at(nodes["stamp_s"][first:first + 1], stamps, 0.5 * float(np.median(np.diff(stamps))))[0])
    if row < 0:
        raise ValueError("no truth at the survey's first node")
    return start_pose(np.asarray(log["base_pose_world"], float)[row])


def _site_files(site_record: Path, site_layout: Path, record_bytes: bytes, layout_bytes: bytes | None = None) -> dict:
    """The site record (its zone, parsed from ``record_bytes``: the bytes hashed -- Codex code review P2) and the site
    layout (its fixed objects' hash; from ``layout_bytes`` when the caller read them), each read by its loader."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from forklift_core.live import site_record as sr  # noqa: PLC0415

    rec = sr.load_site_record(site_record, data=record_bytes)
    layout = sr.load_site_layout(site_layout, data=layout_bytes)
    sr.check_pair(rec, layout)
    return {"site_zone": tuple(rec.zone), "fixed_objects_sha256": sr.fixed_objects_sha256(layout)}


def _s10a_start(s10a: Path, vehicle: Path) -> dict:
    """The S10-A settings' map id and taped start (rear axle), the chassis model's rear axle offset, the registered
    start's tolerance (the live loop's ``START_TOL_M``/``START_TOL_RAD``), the chassis URDF's hash and the vehicle's
    calibration id."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from forklift_core.live.real_autonomy import load_s10a  # noqa: PLC0415
    from forklift_core.live.real_loop import START_TOL_M, START_TOL_RAD  # noqa: PLC0415
    from forklift_core.live.real_run import chassis_reference  # noqa: PLC0415
    from forklift_core.plant.real_vehicle import (
        real_vehicle_from_mapping,  # noqa: PLC0415
    )

    cfg = load_s10a(s10a)
    # each file read once: the vehicle settings name the chassis model whose URDF is hashed and whose parameters the
    # calibration id is made from -- never one version's model with another's gears (Codex code re-review 3-4 P2)
    vpath = Path(vehicle).resolve()
    vdata = yaml.safe_load(vpath.read_bytes().decode("utf-8"))
    if not isinstance(vdata, dict) or not isinstance(vdata.get("chassis_model"), str):
        raise ValueError(f"{vehicle}: the vehicle settings must name their chassis_model file")
    chassis_path = (vpath.parent / vdata["chassis_model"]).resolve()
    chassis = yaml.safe_load(chassis_path.read_bytes().decode("utf-8"))
    calibration_id = real_vehicle_from_mapping(vdata, chassis).calibration_id
    urdf_bytes = (chassis_path.parent / "forklift.urdf").read_bytes()
    _tip, rear_offset, _carriage = chassis_reference(urdf_bytes)
    rear = tuple(float(v) for v in cfg.start_rear)
    if len(rear) != 3 or not all(math.isfinite(v) for v in rear):
        raise ValueError(f"{s10a}: start_rear is not three finite numbers")
    return {"s10a_map_id": cfg.map_id, "s10a_start_rear": rear, "s10a_bounds": tuple(cfg.bounds),
            "rear_offset_m": float(rear_offset),
            "tol_m": START_TOL_M, "tol_rad": START_TOL_RAD, "chassis_sha256": hashlib.sha256(urdf_bytes).hexdigest(),
            "calibration_id": calibration_id}


def _lidar_cfg(data: bytes):
    """The lidar configuration from the bytes hashed (``lidar_cfg.lidar_config_from``)."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from forklift_core.sensors.lidar_cfg import lidar_config_from  # noqa: PLC0415

    return lidar_config_from(yaml.safe_load(data.decode("utf-8")))


def _verify_bundle(folder: Path, map_id) -> None:
    """The bundle's files are its manifest's and its map is the report's (slam_map.load_bundle, Codex 7c-2a round 1:
    a manifest left over from another bundle must not carry other files in)."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from forklift_core.localization.slam_map import load_bundle  # noqa: PLC0415

    if not map_id:
        raise ValueError("the report names no map_id")
    load_bundle(folder, expected_map_id=map_id)


def candidate_site_row(*, name: str, bundle: Path, report: Path, site_record: Path, layout_bytes: bytes, s10a: Path,
                       vehicle: Path, lidar: Path, site_layout: Path | None = None) -> dict:
    """The registry row of a real site survey with every check ``add-site`` makes before it writes (ValueError naming
    the first problem): the bundle against its manifest and the report's map, the S10-A start and settings, the raw
    records and the scan source, the site record's zone and the layout's fixed objects (``layout_bytes``: the bytes
    the caller read once; ``site_layout`` only names them). The registration tool checks its candidate with it (real
    survey plan 2.7-2, Codex C3 round 5 P1)."""
    report = Path(report).resolve()  # one path for the sources and the row (Codex 7c-2a round 2 P3)
    report_bytes = report.read_bytes()  # one read for the checks and the row's hash (round 3 P3)
    body = json.loads(report_bytes)
    _verify_bundle(bundle, body.get("map_id"))
    start = _s10a_start(s10a, vehicle)
    record_bytes = Path(site_record).read_bytes()  # one read: the row's hash and the zone are these bytes
    record_sha = hashlib.sha256(record_bytes).hexdigest()
    lidar_bytes = Path(lidar).read_bytes()  # one read: its hash and the configuration the scans are judged on
    check_site_sources(body, report.parent, lidar_sha256=survey_lidar_sha256(body, report.parent, lidar_bytes),
                       chassis_sha256=start.pop("chassis_sha256"), calibration_id=start.pop("calibration_id"),
                       site_record_sha256=record_sha, lidar_cfg=_lidar_cfg(lidar_bytes))
    return site_entry(json.loads((Path(bundle) / "manifest.json").read_text()), body, name=name,
                      folder=Path(bundle).name, report_name=report_path(report, bundle),
                      report_sha256=hashlib.sha256(report_bytes).hexdigest(), site_record_sha256=record_sha, **start,
                      **_site_files(site_record, site_layout or Path("site_layout.yaml"), record_bytes, layout_bytes))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    add = sub.add_parser("add")
    add.add_argument("registry", type=Path)
    add.add_argument("--name", required=True)
    add.add_argument("--bundle", type=Path, required=True)
    add.add_argument("--report", type=Path, required=True)
    add.add_argument("--survey-run", type=Path, required=True)
    add.add_argument("--nodes", type=Path, required=True, help="the survey's read-back nodes.csv")
    mk = sub.add_parser("mark")
    mk.add_argument("registry", type=Path)
    mk.add_argument("--name", required=True)
    mk.add_argument("--relocalizable", choices=("yes", "no"), required=True)
    mk.add_argument("--evidence", default=None, help="the Isaac smoke that showed it: run and date")
    site = sub.add_parser("add-site", help="register a real site survey's bundle (design 6.1 item 5)")
    site.add_argument("registry", type=Path)
    site.add_argument("--name", required=True)
    site.add_argument("--bundle", type=Path, required=True)
    site.add_argument("--report", type=Path, required=True, help="the site survey report (site_survey/1)")
    site.add_argument("--site-record", type=Path, required=True, help="the site record itself (hashed here)")
    site.add_argument("--site-layout", type=Path, required=True,
                      help="the site layout (its fixed objects must be the ones the build judged)")
    site.add_argument("--s10a", type=Path, required=True, help="the S10-A settings (its start_rear and map_id)")
    site.add_argument("--vehicle", type=Path, required=True, help="config/real/vehicle.yaml (the rear axle offset)")
    site.add_argument("--lidar", type=Path, required=True, help="config/real/lidar.yaml (its hash is the report's)")
    lsite = sub.add_parser("lookup-site")
    lsite.add_argument("registry", type=Path)
    lsite.add_argument("--site-record", type=Path, required=True)
    lsite.add_argument("--encoder-model", required=True)
    look = sub.add_parser("lookup")
    look.add_argument("registry", type=Path)
    look.add_argument("--scene-file", type=Path, required=True)
    look.add_argument("--encoder-model", required=True)
    a = ap.parse_args(argv)
    # one registry whatever name it is given by: the lock and the replace are the real file's, never a link's (a link
    # would get its own lock and be replaced by a plain file -- Codex code review P2)
    a.registry = Path(os.path.realpath(a.registry))
    if a.cmd == "add":
        manifest = json.loads((a.bundle / "manifest.json").read_text())
        report = json.loads(a.report.read_text())
        check_sources(report, a.survey_run, a.nodes)
        row = entry(manifest, report, folder=a.bundle.name, start=_survey_start(a.survey_run, a.nodes), name=a.name)
        with locked(a.registry):
            book = read(a.registry, missing_ok=True)
            refuse_operating(book, a.registry)
            write(a.registry, put(book, row))
        print(json.dumps(row))
        return 0
    if a.cmd == "add-site":
        row = candidate_site_row(name=a.name, bundle=a.bundle, report=a.report, site_record=a.site_record,
                                 layout_bytes=a.site_layout.read_bytes(), site_layout=a.site_layout, s10a=a.s10a,
                                 vehicle=a.vehicle, lidar=a.lidar)
        with locked(a.registry):
            book = read(a.registry, missing_ok=True)
            refuse_operating(book, a.registry)
            write(a.registry, put(book, row))
        print(json.dumps(row))
        return 0
    if a.cmd == "lookup-site":
        row = lookup_site(read(a.registry), sha256(a.site_record), a.encoder_model)
        if row is None:
            return NONE
        print(row["folder"], row["map_id"], ",".join(repr(float(v)) for v in row["start_pose"]),
              "yes" if start_relocalizable(row) else "no")
        return 0
    if a.cmd == "mark":
        with locked(a.registry):
            book = read(a.registry)
            refuse_operating(book, a.registry)
            write(a.registry, mark(book, a.name, a.relocalizable == "yes", a.evidence))
        return 0
    row = lookup(read(a.registry), sha256(a.scene_file), a.encoder_model)
    if row is None:
        return NONE
    print(row["folder"], row["map_id"], ",".join(repr(float(v)) for v in row["start_pose"]),
          "yes" if start_relocalizable(row) else "no")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
