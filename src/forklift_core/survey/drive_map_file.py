"""The ``drive_map/1`` file of drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D7): what a survey build left,
judged by its report (never by the build's exit code), written for the teleop bridge's ``--drive-map`` and checked
against that report each time it is read.

- ``judge_build(folder, k, read_bundle)``: the build ``b<k>`` of the survey folder ``<root>/<name>_s<n>``. Its report
  ``site_survey_b<k>.json`` and its bundle ``<root>/<name>_s<n>b<k>/`` (read through ``read_bundle``, the page's own
  bundle reader, so a map the console cannot draw is no map) are judged by ``real_site.survey_judgement``: a refusal
  stops the drive mode, a warning is shown with it (the warn-not-refuse rule of the survey). The zone and the start
  come from the report; the end from the final build report the report binds by ``final_build_sha256``, left out when
  the build has none or its drive names an end problem.
- ``write_drive_map(result, path)``: the file, written whole and renamed into place; ``bundle`` and ``report`` relative
  to it.
- ``report_problem(meta, path)``: the file's report still the bytes it names, and its map id, zone and start the
  report's (a file with a widened zone, or bound to another build, is refused -- the build may have erased obstacles
  outside the zone it was made for).
- ``drive_area(meta, path, data, origin, res)``: where the truck may be sent on that map: all of it, the cells the
  build erased outside the survey zone named (docs/plans/2026-12-22-drive-area-whole-map.md). The file is unchanged:
  its zone stays the report's, and what was erased is read from the report and the build's own ``mask.json``, bound by
  it. ``report_area`` is the same from a report alone, ``area_id`` the one id of an area.
"""

from __future__ import annotations

import contextlib
import hashlib
import json
import math
import os
import re
import tempfile
from pathlib import Path

import numpy as np

FORMAT = "drive_map/1"
FILE = "drive_map.json"


MASK_KIND = "survey_mask/1"  # tools/real_survey_erase.py's
AREA_ZONE_ONLY = "drive_area_zone_only"  # the warning: what the build erased is not known, the survey zone it is
AREA_MARGIN = "drive_area_margin"  # the warning: which cells it emptied is not known, the mask's are grown by
MARGIN_M = 0.10


def _finite_list(v, n: int) -> bool:
    return isinstance(v, list) and len(v) == n and all(
        isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v)


def _refusal(what: str, fix: str = "rebuild") -> dict:
    return {"what": what, "fix": fix}


def judge_build(folder, k: int, read_bundle) -> dict:
    """``{drivable, folder, build, bundle, map_id, report, report_sha256, zone, start_pose, end_pose, refusals,
    warnings}`` of build ``k`` of the survey ``folder``. ``read_bundle(path) -> (map_id, ...)`` raises on a bundle
    that does not read."""
    from forklift_core.live import real_site

    folder = Path(folder)
    out = {"drivable": False, "folder": folder.name, "build": int(k), "bundle": None, "map_id": None, "report": None,
           "report_sha256": None, "zone": None, "start_pose": None, "end_pose": None, "refusals": [], "warnings": []}
    report_path = folder / f"site_survey_b{k}.json"
    try:
        raw = report_path.read_bytes()
        report = json.loads(raw.decode("utf-8"))
    except (OSError, UnicodeDecodeError, ValueError):
        out["refusals"] = [_refusal("no_report")]
        return out
    out.update(report=str(report_path), report_sha256=hashlib.sha256(raw).hexdigest())
    if not isinstance(report, dict):  # a report that is not an object (Codex E r2 P2-7)
        out["refusals"] = [_refusal("report_unreadable")]
        return out
    bundle = folder.parent / f"{folder.name}b{k}"
    try:
        map_id = read_bundle(bundle)[0]
    except Exception as err:  # noqa: BLE001 -- any reader refusal is "no map", with its words
        out["refusals"] = [_refusal("no_map"), _refusal(f"bundle:{err}")]
        return out
    out.update(bundle=str(bundle), map_id=map_id)
    refusals, warnings = real_site.survey_judgement(report, map_id)
    refusals = list(refusals)
    zone, start = report.get("zone"), report.get("start_pose")
    if not (_finite_list(zone, 4) and zone[0] < zone[1] and zone[2] < zone[3]):
        refusals.append(_refusal("zone_unreadable"))
        zone = None  # never published as it was: an infinity breaks the hub's JSON (Codex E r3 P2-8)
    if not _finite_list(start, 3):
        refusals.append(_refusal("start_pose_missing"))
        start = None
    out.update(zone=zone, start_pose=start, end_pose=_end_pose(folder, k, report),
               refusals=refusals, warnings=list(warnings), drivable=not refusals)
    got = _erased(report_path, report)
    if not refusals and (got is None or got["margin"]):
        out["warnings"].append({"what": AREA_ZONE_ONLY if got is None else AREA_MARGIN, "source": "drive_map"})
    return out


def _sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def _erased(report_path: Path, report: dict) -> dict | None:
    """What the build erased, None when the report binds no readable mask: ``squares`` [((n, 2) centres in the map's
    frame, side)] -- the mask's dilated cells -- with one of

    - ``cells``: (n, 2) (row, col) of the final grid, the ones the erase check found emptied (its ``removed``);
    - a build from before it wrote those: where its supplement could clear and what it cleared besides, as squares, and
      ``margin``: the mask's cells grown by MARGIN_M. A cell is emptied only where a masked beam ended, so it lies by
      the mask but for the graph's move since (ws1 24624: 5-12 mm; lab1_s1 2026-12-22: 1 of 139 cells, next to it)."""
    m = re.fullmatch(r"site_survey_b([0-9]+)\.json", report_path.name)
    if m is None:
        return None
    k = int(m.group(1))
    try:
        erase = report["erase"]
        evidence = erase["evidence"]
        raw = (report_path.parent / f"b{k}" / "mask.json").read_bytes()
        if _sha256(raw) != evidence["mask_sha256"]:
            return None
        mask = json.loads(raw.decode("utf-8"))
        res = float(mask["res"])
        if mask["kind"] != MASK_KIND or mask["build"] != k or not 0.0 < res < 1.0:
            return None
        named = [np.asarray(c, dtype=np.int64).reshape(-1, 2) for c in mask["dilated"].values()]
    except (OSError, UnicodeDecodeError, ValueError, KeyError, TypeError, AttributeError, OverflowError):
        return None
    xy = (np.concatenate(named) if named else np.zeros((0, 2), np.int64)) * res
    out = {"squares": [(xy, res)], "cells": None, "margin": False}
    with contextlib.suppress(ValueError, TypeError, OverflowError):
        if isinstance(erase.get("removed"), list):
            out["cells"] = np.asarray(erase["removed"], dtype=np.int64).reshape(-1, 2)
            return out
    with contextlib.suppress(ValueError, TypeError, KeyError):
        near = [p for f in erase.get("suspects_before") or [] for p in f["cells"]]
        for points, side in ((near, 3 * res), (erase.get("supplement_cleared_other") or [], res)):
            out["squares"].append((np.asarray(points, dtype=float).reshape(-1, 2), side))
    if len(xy):
        out["margin"], out["squares"][0] = True, (xy, res + 2 * MARGIN_M)
    return out


def drive_area(meta: dict, path, data, origin, res: float) -> tuple:
    """``(zone, erased)`` for a DriveMap of the file's bundle grid (``report_area`` of the report it names); the survey
    zone and None when that report is not the one bound."""
    zone = tuple(float(v) for v in meta["zone"])
    report_path = Path(str(meta.get("report") or ""))
    if not report_path.is_absolute():
        report_path = Path(path).resolve().parent / report_path
    try:
        raw = report_path.read_bytes()
        report = json.loads(raw.decode("utf-8"))
    except (OSError, UnicodeDecodeError, ValueError):
        return zone, None
    if _sha256(raw) != meta.get("report_sha256") or not isinstance(report, dict):
        return zone, None
    return report_area(report_path, report, zone, data, origin, res)


def report_area(report_path, report: dict, zone, data, origin, res: float) -> tuple:
    """``(zone, erased)``: the whole grid and the (rows, cols) bool of its cells the build erased something from
    (``_erased``), those with their centre in the survey zone left out (they stay as the map has them); the survey zone
    and None when what was erased is not known."""
    zone = tuple(float(v) for v in zone)
    got = _erased(Path(report_path), report)
    if got is None:
        return zone, None
    h, w = np.asarray(data).shape
    ox, oy, r = float(origin[0]), float(origin[1]), float(res)
    erased = np.zeros((h, w), dtype=bool)
    for xy, side in got["squares"]:  # every cell one overlaps
        lo = np.floor((xy - side / 2 - (ox, oy)) / r + 1e-6).astype(np.int64)
        hi = np.ceil((xy + side / 2 - (ox, oy)) / r - 1e-6).astype(np.int64)
        for (c0, r0), (c1, r1) in zip(lo, hi, strict=True):
            erased[max(r0, 0):max(r1, 0), max(c0, 0):max(c1, 0)] = True
    cells = got["cells"]
    if cells is not None:
        cells = cells[((cells >= 0) & (cells < (h, w))).all(axis=1)]
        erased[cells[:, 0], cells[:, 1]] = True
    cx, cy = ox + (np.arange(w) + 0.5) * r, oy + (np.arange(h) + 0.5) * r
    erased[np.ix_((cy >= zone[2]) & (cy <= zone[3]), (cx >= zone[0]) & (cx <= zone[1]))] = False
    return (ox, ox + w * r, oy, oy + h * r), erased


def area_id(map_id: str, zone, erased) -> str:
    """One id for where the truck may be sent on a map: the bridge's permit, its goto client's plan and the page's
    picture each read the area from the files, and the bridge takes only what has its own."""
    h = hashlib.sha256(json.dumps([str(map_id), [float(v) for v in zone], erased is not None]).encode())
    if erased is not None:
        h.update(np.packbits(np.asarray(erased, dtype=bool)).tobytes())
    return h.hexdigest()


def _end_pose(folder: Path, k: int, report: dict):
    """The survey's last node (map <- base_link) from the final build report bound to ``report``, or None."""
    try:
        raw = (folder / f"b{k}" / "final" / "build_report.json").read_bytes()
        if hashlib.sha256(raw).hexdigest() != report.get("final_build_sha256"):
            return None
        final = json.loads(raw.decode("utf-8"))
        if (final.get("drive") or {}).get("end_problems"):
            return None
        pose = final["forced"]["nodes"]["end"]["graph_pose"]
    except (OSError, UnicodeDecodeError, ValueError, KeyError, TypeError, AttributeError):
        return None
    return [float(v) for v in pose] if _finite_list(pose, 3) else None


def write_drive_map(result: dict, path) -> dict:
    """The ``drive_map/1`` of a drivable ``judge_build`` result at ``path`` (whole, synced, renamed); returns it."""
    if not result.get("drivable"):
        raise ValueError("the build is not drivable")
    path = Path(path)
    base = path.resolve().parent
    meta = {"format": FORMAT, "bundle": os.path.relpath(result["bundle"], base),
            "report": os.path.relpath(result["report"], base), "report_sha256": result["report_sha256"],
            "map_id": result["map_id"], "zone": [float(v) for v in result["zone"]],
            "start_pose": [float(v) for v in result["start_pose"]], "warnings": result.get("warnings") or [],
            "folder": result["folder"], "build": result["build"]}
    if result.get("end_pose") is not None:
        meta["end_pose"] = [float(v) for v in result["end_pose"]]
    data = json.dumps(meta, indent=1).encode()
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".", dir=base)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise
    return meta


def report_problem(meta: dict, path) -> str | None:
    """None when the file's report is the bytes ``report_sha256`` names, still drivable by ``survey_judgement``, and
    its map id, zone, start and (when the file has one) end are the file's -- the end read again from the final
    build report the report binds (Codex E r2 P2-5); else what differs."""
    from forklift_core.live import real_site
    rel = meta.get("report")
    if not isinstance(rel, str) or not isinstance(meta.get("report_sha256"), str):
        return "no_report_binding"
    p = Path(rel)
    if not p.is_absolute():
        p = Path(path).resolve().parent / p
    try:
        raw = p.read_bytes()
    except OSError:
        return "report_missing"
    if hashlib.sha256(raw).hexdigest() != meta["report_sha256"]:
        return "report_changed"
    try:
        report = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, ValueError):
        return "report_unreadable"
    if not isinstance(report, dict) or report.get("map_id") != meta.get("map_id"):
        return "map_id_not_the_report"
    for key, what in (("zone", "zone_not_the_report"), ("start_pose", "start_not_the_report")):
        try:
            same = [float(v) for v in meta.get(key) or []] == [float(v) for v in report.get(key) or []]
        except (TypeError, ValueError):
            same = False
        if not same:
            return what
    refusals, _warnings = real_site.survey_judgement(report, meta.get("map_id"))
    if refusals:
        return f"report_refused:{refusals[0]['what']}"
    if meta.get("end_pose") is not None:
        m = re.fullmatch(r"site_survey_b([0-9]+)\.json", p.name)
        end = None if m is None else _end_pose(p.parent, int(m.group(1)), report)
        try:
            same = end is not None and [float(v) for v in meta["end_pose"]] == end
        except (TypeError, ValueError):
            same = False
        if not same:
            return "end_not_the_report"
    return None
