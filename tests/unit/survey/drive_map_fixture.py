"""A survey folder after a build, as tools/real_survey_build.py leaves it (drive-to-spot plan D7): the report
``site_survey_b<k>.json`` (a judgement-2 report whose checks passed, as tests/unit/live/test_survey_judgement.py's),
the final build report it binds and the bundle beside the folder. The bundle reader is a stand-in: these tests are
about the judgement and the file, not the bundle's bytes."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

from forklift_core.live import real_site as rs

MAP = "a" * 64
FIT = "b" * 64
ZONE = [-0.5, 3.5, -1.0, 1.5]
START = [0.34, 0.0, 0.0]
END = [0.9, 0.2, 0.1]


def report(map_id: str = MAP, **over) -> dict:
    """A judgement-2 report whose every check passed on ``map_id`` (every block bound to it)."""
    erase = {"verdict": "pass", "reasons": [], "map_id": map_id, "fixed_objects_sha256": "c" * 64,
             "evidence": {"mask_sha256": "d" * 64, "final_map_id": map_id, "inputs": {"mask.json": "e" * 64},
                          "two_percent": {"kind": "first_fit", "map_id": "f" * 64}, "alignment": None,
                          "supplement": None}}
    out = {"kind": rs.SITE_REPORT_KIND, "judgement": 2, "ok": True, "reasons": [], "map_id": map_id,
           "fixed_objects_sha256": "c" * 64, "zone": list(ZONE), "start_pose": list(START),
           "fit": {"sha256": FIT, "ok": True, "transform": [0.01, 0.0, 0.0], "origin_rear": [0.0, 0.0, 0.0],
                   "limits": {"position_m": 0.10, "yaw_rad": 0.0873}},
           "site_check": {"map_id": map_id, "fit_sha256": FIT, "problems": [], "position_max_m": 0.02,
                          "yaw_max_rad": 0.01, "limits": {"position_m": 0.10, "yaw_rad": 0.0524},
                          "loo": {"ok": True, "position_max_m": 0.02, "yaw_max_rad": 0.01},
                          "direct": {"ok": True, "position_max_m": 0.015, "yaw_max_rad": 0.005},
                          "start": {"ok": True, "position_m": 0.01, "yaw_rad": 0.0,
                                    "limits": {"position_m": 0.10, "yaw_rad": 0.0873}}},
           "l4": {"verdict": "pass", "stage": "run", "reason": None, "map_id": map_id},
           "erase": erase}
    out.update(over)
    return out


def make_build(root: Path, name: str = "room_s1", k: int = 1, *, rep: dict | None = None, end=END,
               end_problems=None, bundle: bool = True, erased=((),), removed=()) -> Path:
    """The survey folder ``root/name`` with build ``k`` done; returns the folder. ``erased``: the (i, j) site cells
    the build's mask took out, a list for each of its chains (none by default), None for a build that left no mask.
    ``removed``: the (row, col) cells of the final grid the erase check found emptied, None for a build from before it
    wrote them."""
    folder = root / name
    (folder / f"b{k}" / "final").mkdir(parents=True, exist_ok=True)
    final = {"bundle_written": True, "drive": {"end_problems": end_problems or []},
             "forced": {"nodes": {} if end is None else {"end": {"graph_pose": list(end)}}}}
    final_raw = json.dumps(final).encode()
    (folder / f"b{k}" / "final" / "build_report.json").write_bytes(final_raw)
    r = report() if rep is None else rep
    if erased is not None:
        write_mask(folder, k, r, erased, removed)
    r.setdefault("final_build_sha256", hashlib.sha256(final_raw).hexdigest())
    (folder / f"site_survey_b{k}.json").write_text(json.dumps(r, indent=1))
    if bundle:
        b = root / f"{name}b{k}"
        b.mkdir(exist_ok=True)
        (b / "manifest.json").write_text(json.dumps({"map_id": r.get("map_id", MAP)}))
    return folder


def write_mask(folder: Path, k: int, rep: dict, erased, removed=()) -> None:
    """``b<k>/mask.json`` with the site cells ``erased`` of each chain, bound by the report ``rep``, and what the
    erase check says was emptied (``make_build``'s ``removed``)."""
    raw = json.dumps({"kind": "survey_mask/1", "build": k, "res": 0.05, "zone": list(rep["zone"]),
                      "dilated": {f"c{n}": [list(c) for c in cells] for n, cells in enumerate(erased)},
                      "empty": not any(erased)}).encode()
    (Path(folder) / f"b{k}").mkdir(exist_ok=True)
    (Path(folder) / f"b{k}" / "mask.json").write_bytes(raw)
    rep["erase"]["evidence"]["mask_sha256"] = hashlib.sha256(raw).hexdigest()
    if removed is not None:
        rep["erase"]["removed"] = [list(c) for c in removed]


def read_bundle(folder):
    """The stand-in bundle reader: the manifest's map id, or the reader's refusal."""
    try:
        return (json.loads((Path(folder) / "manifest.json").read_text())["map_id"],)
    except (OSError, ValueError, KeyError) as err:
        raise ValueError(f"bundle_file_missing:{type(err).__name__}") from err


def bind(meta: dict, folder: Path, erased=None) -> dict:
    """``meta`` (a drive_map/1 written by a test; its map id a 64-hex id) bound to a judgement-2 report whose checks
    passed, with its map id, zone and start, as the hub binds a real one (no end: none is bound)."""
    rep = report(map_id=meta["map_id"], zone=meta["zone"], start_pose=meta["start_pose"])
    if erased is not None:  # with its mask: the whole map to drive on (drive_map_file.drive_area)
        write_mask(folder, 1, rep, erased)
    raw = json.dumps(rep).encode()
    (Path(folder) / "site_survey_b1.json").write_bytes(raw)
    return {**meta, "report": "site_survey_b1.json", "report_sha256": hashlib.sha256(raw).hexdigest()}
